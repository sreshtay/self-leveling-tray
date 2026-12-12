#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include <stdbool.h>

// tells the drive board the tray is alive, every 50 ms
static void tray_heartbeat_task(void *arg)
{
    while (1)
    {
        twai_message_t msg = {0};
        msg.identifier = 0x101;
        msg.data_length_code = 0; // no data, just "I'm alive"
        twai_transmit(&msg, pdMS_TO_TICKS(10));
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_main(void)
{
    gpio_reset_pin(GPIO_NUM_27);
    gpio_set_direction(GPIO_NUM_27, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_27, 0);

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_25, GPIO_NUM_26, TWAI_MODE_NORMAL);
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    twai_driver_install(&g, &t, &f);
    twai_start();
    xTaskCreate(tray_heartbeat_task, "tray_hb", 3072, NULL, 5, NULL);

    bool connected = false;

    while (1)
    {
        twai_message_t msg;
        if (twai_receive(&msg, pdMS_TO_TICKS(200)) == ESP_OK)
        {
            if (msg.identifier == 0x100)
            {
                if (!connected)
                {
                    connected = true;
                    ESP_LOGI("TRAY", "drive board connected");
                }
                if (msg.data[0] % 20 == 0)
                    ESP_LOGI("TRAY", "heartbeat %u", msg.data[0]);
            }
        }
        else if (connected)
        {
            connected = false;
            ESP_LOGW("TRAY", "drive heartbeat LOST");
        }
    }
}