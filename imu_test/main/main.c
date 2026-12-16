// #include <stdio.h>
// #include <stdbool.h>
// #include <math.h>
// #include "driver/i2c_master.h"
// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"

// #define PIN_SDA 21
// #define PIN_SCL 22
// #define DT      0.01f   // 100 Hz
// #define ALPHA   0.98f   // how much to trust the gyro
// #define LEVEL_OFFSET 0.0f // pitch the IMU read when mounted and truely level

// static i2c_master_bus_handle_t bus;
// static i2c_master_dev_handle_t imu;
// static bool is_lsm;

// static void write_reg(uint8_t reg, uint8_t val)
// {
//     uint8_t b[2] = { reg, val };
//     ESP_ERROR_CHECK(i2c_master_transmit(imu, b, 2, 100));
// }

// static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t n)
// {
//     return i2c_master_transmit_receive(imu, &reg, 1, buf, n, 100);
// }

// // Look for either IMU at its possible addresses
// static bool find_imu(void)
// {
//     const uint8_t addrs[] = { 0x6A, 0x6B, 0x68, 0x69 };
//     for (int i = 0; i < 4; i++) {
//         if (i2c_master_probe(bus, addrs[i], 100) != ESP_OK) continue;
//         i2c_device_config_t cfg = {
//             .dev_addr_length = I2C_ADDR_BIT_LEN_7,
//             .device_address = addrs[i],
//             .scl_speed_hz = 400000,
//         };
//         ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &cfg, &imu));
//         is_lsm = addrs[i] >= 0x6A;
//         uint8_t id = 0;
//         read_regs(is_lsm ? 0x0F : 0x75, &id, 1);   // WHO_AM_I
//         printf("Found %s at 0x%02X, WHO_AM_I = 0x%02X\n",
//                is_lsm ? "LSM6DSOX" : "MPU-9250", addrs[i], id);
//         return true;
//     }
//     return false;
// }

// static void configure_imu(void)
// {
//     if (is_lsm) {
//         write_reg(0x12, 0x44);  // safe multi-byte reads
//         write_reg(0x10, 0x50);  // accel 208 Hz, +/-2 g
//         write_reg(0x11, 0x50);  // gyro 208 Hz, 250 deg/s
//     } else {
//         write_reg(0x6B, 0x01);  // wake up
//         vTaskDelay(pdMS_TO_TICKS(100));
//         write_reg(0x1A, 0x03);  // gyro low-pass filter
//         write_reg(0x1B, 0x00);  // 250 deg/s
//         write_reg(0x1C, 0x00);  // +/-2 g
//         write_reg(0x1D, 0x03);  // accel low-pass filter
//     }
//     vTaskDelay(pdMS_TO_TICKS(100));
// }

// static int16_t le(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }
// static int16_t be(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

// // accel in g, gyro in deg/s
// static bool read_imu(float a[3], float g[3])
// {
//     uint8_t d[14];
//     if (read_regs(is_lsm ? 0x22 : 0x3B, d, is_lsm ? 12 : 14) != ESP_OK)
//         return false;
//     for (int i = 0; i < 3; i++) {
//         if (is_lsm) {
//             g[i] = le(d + 2 * i) * 0.00875f;
//             a[i] = le(d + 6 + 2 * i) * 0.000061f;
//         } else {
//             a[i] = be(d + 2 * i) / 16384.0f;
//             g[i] = be(d + 8 + 2 * i) / 131.0f;
//         }
//     }
//     return true;
// }

// void app_main(void)
// {
//     i2c_master_bus_config_t cfg = {
//         .i2c_port = I2C_NUM_0,
//         .sda_io_num = PIN_SDA,
//         .scl_io_num = PIN_SCL,
//         .clk_source = I2C_CLK_SRC_DEFAULT,
//         .glitch_ignore_cnt = 7,
//         .flags.enable_internal_pullup = true,
//     };
//     ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));

//     while (!find_imu()) {
//         printf("No IMU found. Check wiring.\n");
//         vTaskDelay(pdMS_TO_TICKS(1000));
//     }
//     configure_imu();

//     // Average the gyro while still to remove its offset
//     printf("Keep the IMU still...\n");
//     float a[3], g[3], bias = 0;
//     int n = 0;
//     while (n < 200) {
//         if (read_imu(a, g)) { bias += g[1]; n++; }
//         vTaskDelay(pdMS_TO_TICKS(10));
//     }
//     bias /= n;

//     float pitch = 0;
//     bool started = false;
//     int count = 0;
//     TickType_t last = xTaskGetTickCount();
//     while (1) {
//         vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
//         if (!read_imu(a, g)) { printf("IMU read failed\n"); continue; }

//         // Positive pitch = X axis tipped up
//         float acc_pitch = atan2f(a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 57.29578f;
//         float rate = -(g[1] - bias);
//         if (!started) { pitch = acc_pitch; started = true; }
//         else pitch = ALPHA * (pitch + rate * DT) + (1 - ALPHA) * acc_pitch;

//         if (++count % 10 == 0)   // print 10 times a second
//             printf("accel %5.2f %5.2f %5.2f  gyro %7.2f %7.2f %7.2f  pitch - lEVEL_OFFSET %6.1f\n",
//                    a[0], a[1], a[2], g[0], g[1], g[2], pitch);
//     }
// }



// Example: start the IMU and print the pitch 10 times a second.
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"

void app_main(void) {
    if (imu_start() != ESP_OK) {
        printf("IMU failed to start\n");
        return;
    }
    printf("Using %s\n", imu_name());
    while (1) {
        printf("pitch %6.2f deg   rate %6.2f dps   ok %d\n",
               imu_pitch_deg(), imu_pitch_rate_dps(), imu_ok());
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}