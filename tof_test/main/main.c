#include <stdio.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "VL53L4CD_api.h"
#include "obstacle.h"

#define PIN_SDA 21
#define PIN_SCL 22

extern i2c_master_bus_handle_t tof_bus;

static const gpio_num_t xshut[3] = { GPIO_NUM_32, GPIO_NUM_33, GPIO_NUM_14 };
static const uint8_t addr7[3]    = { 0x30, 0x31, 0x32 };
static const char *name[3]       = { "A", "B", "C" };

void app_main(void)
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

    // Hold all three sensors off
    for (int i = 0; i < 3; i++) {
        gpio_reset_pin(xshut[i]);
        gpio_set_level(xshut[i], 0);
        gpio_set_direction(xshut[i], GPIO_MODE_OUTPUT_OD);
    }
    vTaskDelay(pdMS_TO_TICKS(100));

    // Wake one at a time and move it off the shared default address
    bool ok[3] = {false};
    for (int i = 0; i < 3; i++) {
        gpio_set_level(xshut[i], 1);       // release; carrier pulls it high
        vTaskDelay(pdMS_TO_TICKS(20));

        Dev_t dev = addr7[i] << 1;
        uint16_t id = 0;
        if (VL53L4CD_SetI2CAddress(0x52, dev) || VL53L4CD_GetSensorId(dev, &id)
            || id != 0xEBAA || VL53L4CD_SensorInit(dev)
            || VL53L4CD_SetRangeTiming(dev, 50, 0)
            || VL53L4CD_StartRanging(dev)) {
            printf("Sensor %s FAILED (id=0x%04X). Check its wiring.\n", name[i], id);
            gpio_set_level(xshut[i], 0);   // keep it off the bus
            continue;
        }
        ok[i] = true;
        printf("Sensor %s ready at 0x%02X\n", name[i], addr7[i]);
    }

    while (1) {
        for (int i = 0; i < 3; i++) {
            if (!ok[i]) { printf("%s: --      ", name[i]); continue; }

            Dev_t dev = addr7[i] << 1;
            uint8_t ready = 0;
            for (int t = 0; t < 20 && !ready; t++) {
                VL53L4CD_CheckForDataReady(dev, &ready);
                if (!ready) vTaskDelay(pdMS_TO_TICKS(10));
            }
            if (!ready) { printf("%s: timeout ", name[i]); continue; }

            VL53L4CD_ResultsData_t r;
            VL53L4CD_GetResult(dev, &r);
            VL53L4CD_ClearInterrupt(dev);
            printf("%s: %4u mm (st %u)   ", name[i],
                   (unsigned)r.distance_mm, (unsigned)r.range_status);
            if (i == 0 && obstacle_update(r.distance_mm, r.range_status)) {                        // sensor A, the front one
                printf("OBSTACLE at %u mm ", (unsigned)r.distance_mm);
}
        }
        printf("\n");
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
