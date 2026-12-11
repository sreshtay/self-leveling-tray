#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "driver/gpio.h"
#include "esp_log.h"

static void heartbeat_task(void *arg)
{
    int counter = 0;

    while (1)
    {
        counter += 1;

        twai_message_t msg = {0};
        msg.identifier = 0x100;
        msg.data_length_code = 4;
        msg.data[0] = 0;
        msg.data[1] = 1;
        msg.data[2] = 2;
        msg.data[3] = 3;

        twai_status_info_t s = {0};

        TickType_t wait = (pdMS_TO_TICKS(10));

        esp_err_t transmit_check = twai_transmit(&msg, wait);

        if (transmit_check == ESP_OK)
        {
            if (counter % 20 == 0)
            {
                ESP_LOGI("CAN", "heartbeat %d sent", counter);
            }
        }
        else
        {
            ESP_LOGW("CAN", "send failed");
        }
        twai_get_status_info(&s);
        if (s.state == TWAI_STATE_BUS_OFF)
        {
            twai_initiate_recovery();
        }
        if (s.state == TWAI_STATE_STOPPED)
        {
            twai_start();
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void can_heartbeat_start(void)
{
    gpio_reset_pin(GPIO_NUM_27);
    gpio_set_direction(GPIO_NUM_27, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_27, 0);

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_25, GPIO_NUM_26, TWAI_MODE_NORMAL);
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    twai_driver_install(&g, &t, &f);
    twai_start();
    xTaskCreate(heartbeat_task, "heartbeat", 3072, NULL, 5, NULL);
}