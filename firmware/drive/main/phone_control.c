#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#include "driver/uart.h"
#include "esp_log.h"

#define PORT UART_NUM_2
// 1 = robot won't drive unless the tray heartbeat is arriving
// set to 0 while testing without the tray connected
#define REQUIRE_TRAY 0

// when the phone last pinged us
static volatile TickType_t last_ping = 0;

// shared between the web handlers (they write) and the drive task (it reads)
// volatile so the compiler always rereads them instead of using an old copy
static volatile bool running = false;
static volatile int speed = 100;

// the webpage the phone sees: one slider and two buttons
// fetch() makes the phone quietly visit a url on the esp32
static const char *PAGE =
    "<html><head><meta name='viewport' content='width=device-width'></head><body>"
    "<h1>No-Spill Server</h1>"
    "<p>Speed: <span id='v'>100</span> mm/s</p>"
    "<input type='range' min='0' max='300' value='100' "
    "oninput=\"document.getElementById('v').innerText=this.value\" "
    "onchange=\"fetch('/speed?v='+this.value)\">"
    "<p><button style='font-size:30px' onclick=\"fetch('/start')\">START</button></p>"
    "<p><button style='font-size:30px' onclick=\"fetch('/stop')\">STOP</button></p>"
    "<script>setInterval(()=>fetch('/ping'),500)</script>"
    "</body></html>";

// runs when the phone visits "/", sends back the webpage
static esp_err_t page_get(httpd_req_t *req)
{
    httpd_resp_sendstr(req, PAGE);
    return ESP_OK;
}

// runs when START is pressed
static esp_err_t start_get(httpd_req_t *req)
{
    running = true;
    // every request needs a reply, even if it's just "ok"
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

// runs when STOP is pressed
static esp_err_t stop_get(httpd_req_t *req)
{
    running = false;
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

// runs when the slider moves, url looks like /speed?v=120
static esp_err_t speed_get(httpd_req_t *req)
{
    char query[32]; // everything after the ?, so "v=120"
    char value[8];  // just the number, so "120"

    // pull out the part after ?, then pull out the value of v
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "v", value, sizeof(value)) == ESP_OK)
    {
        // turn the text "120" into the number 120
        int s = atoi(value);
        // keep it between 0 and 300 just in case
        if (s < 0)
        {
            s = 0;
        }
        if (s > 300)
        {
            s = 300;
        }
        speed = s;
    }
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

// runs every 500 ms while the page is open, proves the phone is still there
static esp_err_t ping_get(httpd_req_t *req)
{
    last_ping = xTaskGetTickCount();
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

// makes the esp32 its own wifi network that the phone joins
static void wifi_start(void)
{
    // wifi stores settings in flash, so flash storage has to be set up first
    nvs_flash_init();
    // starts the networking stack
    esp_netif_init();
    // background loop that wifi uses to report what's happening
    esp_event_loop_create_default();
    // sets up the esp32 as an access point (its own network, not joining one)
    esp_netif_create_default_wifi_ap();

    // starts the wifi driver with default settings
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&init);

    // setup for the network, describes what the phone will see
    wifi_config_t cfg = {
        .ap = {
            .ssid = "NoSpill",              // network name
            .ssid_len = 7,                  // length of the name
            .password = "nospill149",       // must be at least 8 characters
            .channel = 1,                   // wifi channel
            .max_connection = 2,            // max phones at once
            .authmode = WIFI_AUTH_WPA2_PSK, // password protected
        },
    };

    // act as an access point, push the settings above, turn it on
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &cfg);
    esp_wifi_start();
}

// starts the web server and connects each url to its handler
static void web_start(void)
{
    // default server settings, server is filled in by httpd_start
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    httpd_start(&server, &config);

    // each one says: when the phone visits this url, run this function
    httpd_uri_t page = {.uri = "/", .method = HTTP_GET, .handler = page_get};
    httpd_uri_t start = {.uri = "/start", .method = HTTP_GET, .handler = start_get};
    httpd_uri_t stop = {.uri = "/stop", .method = HTTP_GET, .handler = stop_get};
    httpd_uri_t spd = {.uri = "/speed", .method = HTTP_GET, .handler = speed_get};
    httpd_uri_t ping = {.uri = "/ping", .method = HTTP_GET, .handler = ping_get};

    // register them with the server
    httpd_register_uri_handler(server, &ping);
    httpd_register_uri_handler(server, &page);
    httpd_register_uri_handler(server, &start);
    httpd_register_uri_handler(server, &stop);
    httpd_register_uri_handler(server, &spd);
}

// same packet as kobuki_drive in main.c, but sends it just once
static void send_kobuki(int16_t sp, int16_t radius)
{
    uint8_t data[10] = {0xAA, 0x55, 6, 0x01, 0x04};
    data[5] = sp & 0xFF;
    data[6] = (sp >> 8) & 0xFF;
    data[7] = radius & 0xFF;
    data[8] = (radius >> 8) & 0xFF;
    int checksum = 0;
    for (int i = 2; i < 9; i++)
    {
        checksum ^= data[i];
    }
    data[9] = checksum;
    uart_write_bytes(PORT, data, 10);
}
int motion_tick(int target, bool urgent);
bool tray_alive(void);
static void drive_task(void *arg)
{
    while (1)
    {
        // phone lost if no ping in 1.5 s
        bool phone_lost = (xTaskGetTickCount() - last_ping) > pdMS_TO_TICKS(1500);
        // tray lost if its heartbeat stopped (only if we require it)
        bool tray_lost = REQUIRE_TRAY && !tray_alive();
        bool urgent = phone_lost || tray_lost;

        // something went wrong while driving: stop and stay stopped
        if (urgent && running)
        {
            running = false;
            ESP_LOGW("SAFE", "emergency stop (phone lost %d, tray lost %d)", phone_lost, tray_lost);
        }

        // ask motion.c what speed to send this tick
        int target = running ? speed : 0;
        send_kobuki(motion_tick(target, urgent), 0);

        // kobuki stops if it doesn't hear from us, so resend every 100 ms
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// called from app_main, starts wifi, web server, and drive task
void phone_control_start(void)
{
    wifi_start();
    web_start();
    xTaskCreate(drive_task, "drive", 3072, NULL, 5, NULL);
    ESP_LOGI("PHONE", "join wifi NoSpill (pw nospill149), open 192.168.4.1");
}