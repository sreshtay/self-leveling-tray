// phone web app, wifi, and the drive loop that sends speed to the kobuki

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
#define REQUIRE_TRAY 1 // 1 means no driving without the tray heartbeat

static volatile TickType_t last_ping = 0;

// written by the web handlers, read by the drive task
static volatile bool running = false;
static volatile int speed = 100;
static volatile bool square_mode = false;

// the page the phone sees, fetch() quietly visits a url on the esp32
static const char *PAGE =
    "<html><head><meta name='viewport' content='width=device-width'></head><body>"
    "<h1>No-Spill Server</h1>"
    "<p>Speed: <span id='v'>100</span> mm/s</p>"
    "<input type='range' min='0' max='300' value='100' "
    "oninput=\"document.getElementById('v').innerText=this.value\" "
    "onchange=\"fetch('/speed?v='+this.value)\">"
    "<p><button style='font-size:30px' onclick=\"fetch('/start')\">START</button></p>"
    "<p><button style='font-size:30px' onclick=\"fetch('/stop')\">STOP</button></p>"
    "<p><button style='font-size:30px' onclick=\"fetch('/square')\">SQUARE</button></p>"
    "<script>setInterval(()=>fetch('/ping'),500)</script>"
    "</body></html>";

static esp_err_t page_get(httpd_req_t *req)
{
    httpd_resp_sendstr(req, PAGE);
    return ESP_OK;
}

static esp_err_t start_get(httpd_req_t *req)
{
    square_mode = false;
    running = true;
    // every request needs a reply
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

static esp_err_t stop_get(httpd_req_t *req)
{
    running = false;
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

// url looks like /speed?v=120
static esp_err_t speed_get(httpd_req_t *req)
{
    char query[32];
    char value[8];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "v", value, sizeof(value)) == ESP_OK)
    {
        int s = atoi(value);
        // keep it between 0 and 300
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

// phone pings every 500 ms to show it's still connected
static esp_err_t ping_get(httpd_req_t *req)
{
    last_ping = xTaskGetTickCount();
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

static esp_err_t square_get(httpd_req_t *req)
{
    square_mode = true;
    running = true;
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

// esp32 makes its own wifi network for the phone to join
static void wifi_start(void)
{
    nvs_flash_init();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&init);

    wifi_config_t cfg = {
        .ap = {
            .ssid = "NoSpill",
            .ssid_len = 7,
            .password = "nospill149", // at least 8 characters
            .channel = 1,
            .max_connection = 2,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &cfg);
    esp_wifi_start();
}

// starts the server and connects each url to its handler
static void web_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server = NULL;
    httpd_start(&server, &config);

    httpd_uri_t page = {.uri = "/", .method = HTTP_GET, .handler = page_get};
    httpd_uri_t start = {.uri = "/start", .method = HTTP_GET, .handler = start_get};
    httpd_uri_t stop = {.uri = "/stop", .method = HTTP_GET, .handler = stop_get};
    httpd_uri_t spd = {.uri = "/speed", .method = HTTP_GET, .handler = speed_get};
    httpd_uri_t ping = {.uri = "/ping", .method = HTTP_GET, .handler = ping_get};
    httpd_uri_t sq = {.uri = "/square", .method = HTTP_GET, .handler = square_get};

    httpd_register_uri_handler(server, &ping);
    httpd_register_uri_handler(server, &page);
    httpd_register_uri_handler(server, &start);
    httpd_register_uri_handler(server, &stop);
    httpd_register_uri_handler(server, &spd);
    httpd_register_uri_handler(server, &sq);
}

// sends one speed and radius packet to the kobuki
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
int kobuki_heading(void);
bool kobuki_heading_ok(void);
int kobuki_steer_radius(int target_heading);
void square_start(void);
bool square_done(void);
bool square_tick(int slider_speed, int *speed_out, int *radius_out);

static void drive_task(void *arg)
{
    int hold_heading = 0;
    bool was_running = false;

    while (1)
    {
        // lost if no ping in 1.5 s or no tray heartbeat
        bool phone_lost = (xTaskGetTickCount() - last_ping) > pdMS_TO_TICKS(1500);
        bool tray_lost = REQUIRE_TRAY && !tray_alive();
        bool urgent = phone_lost || tray_lost;

        // stop and stay stopped
        if (urgent && running)
        {
            running = false;
            ESP_LOGW("SAFE", "emergency stop (phone lost %d, tray lost %d)", phone_lost, tray_lost);
        }

        // just started, remember which way we're facing
        if (running && !was_running)
        {
            hold_heading = kobuki_heading();
            if (square_mode)
            {
                square_start();
            }
        }
        was_running = running;

        int radius = 0;
        int out;

        if (running && square_mode)
        {
            int sq_speed;
            bool through_motion = square_tick(speed, &sq_speed, &radius);
            // straight and stopping ramp through motion, turning goes direct
            out = through_motion ? motion_tick(sq_speed, urgent) : sq_speed;
            if (square_done())
            {
                running = false;
            }
        }
        else
        {
            // steer back toward the held heading
            if (running && kobuki_heading_ok())
            {
                radius = kobuki_steer_radius(hold_heading);
            }
            int target = running ? speed : 0;
            out = motion_tick(target, urgent);
        }

        send_kobuki(out, radius);

        // kobuki stops if it doesn't hear from us, so resend every 100 ms
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void phone_control_start(void)
{
    wifi_start();
    web_start();
    xTaskCreate(drive_task, "drive", 4096, NULL, 5, NULL);
    ESP_LOGI("PHONE", "join wifi NoSpill (pw nospill149), open 192.168.4.1");
}