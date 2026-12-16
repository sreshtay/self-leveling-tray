// Front distance sensor on the drive board.
// obstacle_ahead() is true while something is closer than STOP_MM.
// Wiring: SDA 21, SCL 22, XSHUT 32, 3V3 and GND.
#include <stdbool.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "VL53L4CD_api.h"
#include "obstacle.h"

#define PIN_SDA 21
#define PIN_SCL 22
#define PIN_XSHUT GPIO_NUM_32
#define TOF_ADDR7 0x30
// 1 = also stop if the sensor is missing or stops answering
#define REQUIRE_TOF 0
#define STALE_MS 500

extern i2c_master_bus_handle_t tof_bus; // defined in platform.c

static volatile bool blocked = false;
static volatile TickType_t last_good = 0;
static volatile bool started = false;

static void tof_task(void *arg)
{
    i2c_master_bus_config_t bus = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus, &tof_bus));

    gpio_reset_pin(PIN_XSHUT);
    gpio_set_level(PIN_XSHUT, 0);
    gpio_set_direction(PIN_XSHUT, GPIO_MODE_OUTPUT_OD);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(PIN_XSHUT, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    Dev_t dev = TOF_ADDR7 << 1;
    uint16_t id = 0;
    if (VL53L4CD_SetI2CAddress(0x52, dev) || VL53L4CD_GetSensorId(dev, &id) ||
        id != 0xEBAA || VL53L4CD_SensorInit(dev) ||
        VL53L4CD_SetRangeTiming(dev, 50, 0) || VL53L4CD_StartRanging(dev))
    {
        ESP_LOGE("TOF", "front sensor failed (id 0x%04X), check wiring", id);
        vTaskDelete(NULL);
    }
    ESP_LOGI("TOF", "front sensor ready");
    started = true;

    while (1)
    {
        uint8_t ready = 0;
        for (int t = 0; t < 20 && !ready; t++)
        {
            VL53L4CD_CheckForDataReady(dev, &ready);
            if (!ready) vTaskDelay(pdMS_TO_TICKS(10));
        }
        if (!ready) continue;

        VL53L4CD_ResultsData_t r;
        VL53L4CD_GetResult(dev, &r);
        VL53L4CD_ClearInterrupt(dev);
        if (r.range_status == 0) last_good = xTaskGetTickCount();
        blocked = obstacle_update(r.distance_mm, r.range_status);
    }
}

void obstacle_sense_start(void)
{
    xTaskCreate(tof_task, "tof", 4096, NULL, 4, NULL);
}

bool obstacle_ahead(void)
{
    if (blocked) return true;
    if (REQUIRE_TOF)
        return !started || (xTaskGetTickCount() - last_good) > pdMS_TO_TICKS(STALE_MS);
    return false;
}
