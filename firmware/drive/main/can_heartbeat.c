#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <stdbool.h>

#define TRAY_ID 0x101

// when we last heard from the tray, 0 means never
static volatile TickType_t last_tray = 0;

static void heartbeat_task(void *arg)
{
    int counter = 0;

    while (1)
    {
        counter += 1;

        twai_message_t msg = {0};
        msg.identifier = 0x100;
        msg.data_length_code = 1;
        msg.data[0] = counter & 0xFF;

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

// runs forever, listens to CAN and notes when the tray's heartbeat arrives
static void receive_task(void *arg)
{
    while (1)
    {
        twai_message_t msg;
        // wait up to 100 ms for any message, this also lets other tasks run
        if (twai_receive(&msg, pdMS_TO_TICKS(100)) == ESP_OK)
        {
            if (msg.identifier == TRAY_ID)
            {
                last_tray = xTaskGetTickCount();
            }
        }
    }
}

// true if the tray's heartbeat arrived in the last 300 ms
bool tray_alive(void)
{
    if (last_tray == 0)
    {
        return false; // never heard from it
    }
    return (xTaskGetTickCount() - last_tray) < pdMS_TO_TICKS(300);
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
    xTaskCreate(receive_task, "can_rx", 3072, NULL, 5, NULL);
}