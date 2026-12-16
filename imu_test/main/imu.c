#include <stdio.h>
#include <stdbool.h>
#include <math.h>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "imu.h"
#include "imu_math.h"

#define PIN_SDA 21
#define PIN_SCL 22
#define DT      0.01f        // 100 Hz
#define ALPHA   0.98f        // how much to trust the gyro (time constant about 0.5 s)
#define CAL_SAMPLES 200      // 200 samples at 10 ms = 2 s of keeping still
#define STALE_MS 100         // imu_ok() turns false after this long with no reading

// Pitch the IMU reads when it is mounted and the tray is truly level.
// Measure it once with the tray flat and put the number here.
#define LEVEL_OFFSET_DEG 0.0f

static const char *TAG = "imu";

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;
static bool is_lsm;
static float gyro_bias;      // offset of the pitch-axis gyro, degrees per second

// written by the IMU task, read by anyone through the functions at the bottom
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static float pitch_out = 0, rate_out = 0;
static TickType_t last_ok = 0;

static esp_err_t write_reg(uint8_t reg, uint8_t val) {
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(dev, b, 2, 100);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t n) {
    return i2c_master_transmit_receive(dev, &reg, 1, buf, n, 100);
}

static int16_t le(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }  // LSM6DSOX
static int16_t be(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }  // MPU-9250

// Look for either IMU at its possible addresses
static bool find_imu(void) {
    const uint8_t addrs[] = { 0x6A, 0x6B, 0x68, 0x69 };
    for (int i = 0; i < 4; i++) {
        if (i2c_master_probe(bus, addrs[i], 100) != ESP_OK) continue;
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK) return false;
        is_lsm = addrs[i] >= 0x6A;
        uint8_t id = 0;
        read_regs(is_lsm ? 0x0F : 0x75, &id, 1);          // WHO_AM_I
        ESP_LOGI(TAG, "found %s at 0x%02X, WHO_AM_I = 0x%02X", imu_name(), addrs[i], id);
        return true;
    }
    return false;
}

static bool configure_imu(void) {
    esp_err_t e = ESP_OK;
    if (is_lsm) {
        e |= write_reg(0x12, 0x44);   // CTRL3_C: safe multi-byte reads
        e |= write_reg(0x10, 0x50);   // CTRL1_XL: accel 208 Hz, +/-2 g
        e |= write_reg(0x11, 0x50);   // CTRL2_G: gyro 208 Hz, 250 deg/s
    } else {
        e |= write_reg(0x6B, 0x01);   // wake up
        vTaskDelay(pdMS_TO_TICKS(100));
        e |= write_reg(0x1A, 0x03);   // gyro low-pass filter
        e |= write_reg(0x1B, 0x00);   // 250 deg/s
        e |= write_reg(0x1C, 0x00);   // +/-2 g
        e |= write_reg(0x1D, 0x03);   // accel low-pass filter
    }
    vTaskDelay(pdMS_TO_TICKS(100));
    return e == ESP_OK;
}

// accel in g, gyro in deg/s
static bool read_imu(float a[3], float g[3]) {
    uint8_t d[14];
    if (read_regs(is_lsm ? 0x22 : 0x3B, d, is_lsm ? 12 : 14) != ESP_OK) return false;
    for (int i = 0; i < 3; i++) {
        if (is_lsm) {
            g[i] = le(d + 2 * i) * 0.00875f;
            a[i] = le(d + 6 + 2 * i) * 0.000061f;
        } else {
            a[i] = be(d + 2 * i) / 16384.0f;
            g[i] = be(d + 8 + 2 * i) / 131.0f;
        }
    }
    return true;
}

static void imu_task(void *arg) {
    float pitch = *(float *)arg;          // starting angle from imu_start()
    float a[3], g[3];
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
        if (!read_imu(a, g)) continue;    // keep the last angle if one read fails

        float acc_pitch = pitch_from_accel(a[0], a[1], a[2]);
        float rate = -(g[1] - gyro_bias); // minus: the gyro Y axis turns the other way
        pitch = pitch_filter(pitch, rate, acc_pitch, DT, ALPHA);

        portENTER_CRITICAL(&lock);
        pitch_out = pitch - LEVEL_OFFSET_DEG;
        rate_out = rate;
        last_ok = xTaskGetTickCount();
        portEXIT_CRITICAL(&lock);
    }
}

esp_err_t imu_start(void) {
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&cfg, &bus);
    if (err != ESP_OK) return err;

    if (!find_imu()) { ESP_LOGE(TAG, "no IMU found, check wiring"); return ESP_FAIL; }
    if (!configure_imu()) { ESP_LOGE(TAG, "could not configure the IMU"); return ESP_FAIL; }

    // Average the gyro while still to remove its offset
    ESP_LOGI(TAG, "keep the IMU still...");
    float a[3], g[3], sum = 0, acc_sum = 0;
    int n = 0, tries = 0;
    while (n < CAL_SAMPLES && tries++ < CAL_SAMPLES * 5) {
        if (read_imu(a, g)) {
            sum += g[1];
            acc_sum += pitch_from_accel(a[0], a[1], a[2]);
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (n < CAL_SAMPLES) { ESP_LOGE(TAG, "too many failed reads"); return ESP_FAIL; }
    gyro_bias = sum / n;
    if (fabsf(gyro_bias) > 2.0f) {
        ESP_LOGW(TAG, "gyro offset %.2f dps is large, was the IMU moving?", gyro_bias);
    }

    static float start_pitch;
    start_pitch = acc_sum / n;            // start the filter at the accelerometer angle
    portENTER_CRITICAL(&lock);
    pitch_out = start_pitch - LEVEL_OFFSET_DEG;
    last_ok = xTaskGetTickCount();
    portEXIT_CRITICAL(&lock);

    ESP_LOGI(TAG, "gyro offset %.3f dps, starting pitch %.2f deg", gyro_bias, start_pitch);
    xTaskCreate(imu_task, "imu", 4096, &start_pitch, 6, NULL);
    return ESP_OK;
}

float imu_pitch_deg(void) {
    portENTER_CRITICAL(&lock);
    float v = pitch_out;
    portEXIT_CRITICAL(&lock);
    return v;
}

float imu_pitch_rate_dps(void) {
    portENTER_CRITICAL(&lock);
    float v = rate_out;
    portEXIT_CRITICAL(&lock);
    return v;
}

bool imu_ok(void) {
    portENTER_CRITICAL(&lock);
    TickType_t t = last_ok;
    portEXIT_CRITICAL(&lock);
    return t != 0 && (xTaskGetTickCount() - t) < pdMS_TO_TICKS(STALE_MS);
}

const char *imu_name(void) {
    return is_lsm ? "LSM6DSOX" : "MPU-9250";
}