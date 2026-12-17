// reads an MPU-9250 or LSM6DSOX and works out tilt, pitch and roll in degrees
// the same file is used on both boards

#include <stdbool.h>
#include <math.h>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

#define PIN_SDA 21
#define PIN_SCL 22
#define PERIOD_MS 10    // 100 Hz
#define TAU 0.2f        // filter time constant in s, how long before the accelerometer corrects gyro drift
#define CAL_SAMPLES 200 // 2 s of samples to calibrate
#define STILL_DPS 0.5f  // gyro wobble allowed while calibrating, more means it's moving
#define ACC_TOL 0.05f   // only trust the accelerometer when it reads within 5% of 1 g
#define TURN_DPS 15.0f  // spinning faster than this makes the accelerometer read fake tilt
#define MAX_FAILS 20    // failed reads in a row before the imu counts as lost
#define RAD_TO_DEG 57.29578f

static i2c_master_bus_handle_t bus;
static i2c_master_dev_handle_t dev;
static bool is_lsm = false;

// set by imu_start
static bool zero_at_boot = false;
static int pitch_sign = 1;
static int roll_sign = 1;
static bool swap_xy = false;

// tilt in the sensor's own frame, before signs and offsets
static volatile float pitch = 0;
static volatile float roll = 0;
static float pitch0 = 0; // reading at boot when zero_at_boot is on
static float roll0 = 0;
static volatile bool ready = false;
static volatile bool trust_accel = true;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = {reg, val};
    return i2c_master_transmit(dev, b, 2, 100);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(dev, &reg, 1, buf, n, 100);
}

// looks for an LSM6DSOX (0x6A, 0x6B) or MPU-9250 (0x68, 0x69)
static bool find_imu(void)
{
    const uint8_t addrs[] = {0x6A, 0x6B, 0x68, 0x69};
    for (int i = 0; i < 4; i++)
    {
        if (i2c_master_probe(bus, addrs[i], 100) != ESP_OK)
        {
            continue;
        }
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addrs[i],
            .scl_speed_hz = 400000,
        };
        if (i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK)
        {
            return false;
        }
        is_lsm = addrs[i] >= 0x6A;
        ESP_LOGI("IMU", "found %s at 0x%02X", is_lsm ? "LSM6DSOX" : "MPU-9250", addrs[i]);
        return true;
    }
    return false;
}

static void configure_imu(void)
{
    if (is_lsm)
    {
        write_reg(0x12, 0x44); // safe multi-byte reads
        write_reg(0x10, 0x50); // accel 208 Hz, +/-2 g
        write_reg(0x11, 0x50); // gyro 208 Hz, 250 deg/s
    }
    else
    {
        write_reg(0x6B, 0x01); // wake up, use the gyro clock
        vTaskDelay(pdMS_TO_TICKS(100));
        write_reg(0x19, 0x09); // 100 Hz sample rate
        write_reg(0x1A, 0x03); // gyro low-pass filter, 41 Hz
        write_reg(0x1B, 0x00); // 250 deg/s
        write_reg(0x1C, 0x00); // +/-2 g
        write_reg(0x1D, 0x03); // accel low-pass filter, 45 Hz
    }
    vTaskDelay(pdMS_TO_TICKS(100));
}

static int16_t le(const uint8_t *p)
{
    return (int16_t)((p[1] << 8) | p[0]);
}

static int16_t be(const uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

// accel in g, gyro in deg/s
static bool read_imu(float a[3], float g[3])
{
    uint8_t d[14];
    if (read_regs(is_lsm ? 0x22 : 0x3B, d, is_lsm ? 12 : 14) != ESP_OK)
    {
        return false;
    }
    for (int i = 0; i < 3; i++)
    {
        if (is_lsm)
        {
            g[i] = le(d + 2 * i) * 0.00875f;
            a[i] = le(d + 6 + 2 * i) * 0.000061f;
        }
        else
        {
            a[i] = be(d + 2 * i) / 16384.0f;
            g[i] = be(d + 8 + 2 * i) / 131.0f;
        }
    }
    return true;
}

// tilt from gravity alone, f is the forward axis and s the sideways axis
static void accel_tilt(const float a[3], int f, int s, float *p, float *r)
{
    *p = atan2f(a[f], sqrtf(a[s] * a[s] + a[2] * a[2])) * RAD_TO_DEG;
    *r = atan2f(a[s], sqrtf(a[f] * a[f] + a[2] * a[2])) * RAD_TO_DEG;
}

static void imu_task(void *arg)
{
    while (!find_imu())
    {
        ESP_LOGW("IMU", "no imu found, check wiring");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    configure_imu();

    int f = swap_xy ? 1 : 0; // forward axis
    int s = swap_xy ? 0 : 1; // sideways axis
    float a[3], g[3];
    float bias[3] = {0, 0, 0};
    float acc_mean[3] = {0, 0, 0};

    // calibrate, keeps retrying until the board is actually still
    while (1)
    {
        ESP_LOGI("IMU", "calibrating, keep still");
        float sum[3] = {0, 0, 0};
        float sq[3] = {0, 0, 0};
        float asum[3] = {0, 0, 0};
        int n = 0;
        while (n < CAL_SAMPLES)
        {
            if (read_imu(a, g))
            {
                for (int i = 0; i < 3; i++)
                {
                    sum[i] += g[i];
                    sq[i] += g[i] * g[i];
                    asum[i] += a[i];
                }
                n++;
            }
            vTaskDelay(pdMS_TO_TICKS(PERIOD_MS));
        }
        bool still = true;
        for (int i = 0; i < 3; i++)
        {
            bias[i] = sum[i] / n;
            acc_mean[i] = asum[i] / n;
            float var = sq[i] / n - bias[i] * bias[i];
            if (var > STILL_DPS * STILL_DPS)
            {
                still = false;
            }
        }
        if (still)
        {
            break;
        }
        ESP_LOGW("IMU", "moved during calibration, trying again");
    }

    // start the filter from the averaged accelerometer, not one noisy sample
    float p0, r0;
    accel_tilt(acc_mean, f, s, &p0, &r0);
    pitch = p0;
    roll = r0;
    if (zero_at_boot)
    {
        // whatever it reads now counts as level
        pitch0 = p0;
        roll0 = r0;
    }
    ready = true;
    ESP_LOGI("IMU", "ready, boot tilt pitch %.2f roll %.2f", p0, r0);

    int fails = 0;
    int count = 0;
    int64_t last_us = esp_timer_get_time();
    // what gravity reads as on this imu, cheap ones are off by a few percent
    float g1 = sqrtf(acc_mean[0] * acc_mean[0] + acc_mean[1] * acc_mean[1] + acc_mean[2] * acc_mean[2]);
    TickType_t last = xTaskGetTickCount();
    while (1)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));

        if (!read_imu(a, g))
        {
            if (++fails >= MAX_FAILS && ready)
            {
                ready = false;
                ESP_LOGW("IMU", "lost, check wiring");
            }
            continue;
        }
        if (fails >= MAX_FAILS)
        {
            ESP_LOGI("IMU", "back");
        }
        fails = 0;
        ready = true;

        // real time since the last read, not the assumed 10 ms
        int64_t now_us = esp_timer_get_time();
        float dt = (now_us - last_us) / 1000000.0f;
        last_us = now_us;
        if (dt <= 0 || dt > 0.1f)
        {
            dt = PERIOD_MS / 1000.0f;
        }

        float gx = g[0] - bias[0];
        float gy = g[1] - bias[1];
        float gz = g[2] - bias[2];
        // x axis tipping up shows as negative y rotation, y axis tipping up as positive x rotation
        float pitch_rate = swap_xy ? gx : -gy;
        float roll_rate = swap_xy ? -gy : gx;

        // gyro first, smooth but drifts
        pitch += pitch_rate * dt;
        roll += roll_rate * dt;

        // accelerometer pulls it back, only when it's reading pure gravity
        float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        bool clean = trust_accel && fabsf(mag - g1) < ACC_TOL * g1 && fabsf(gz) < TURN_DPS;
        if (clean)
        {
            float ap, ar;
            accel_tilt(a, f, s, &ap, &ar);
            float k = dt / (TAU + dt);
            pitch += k * (ap - pitch);
            roll += k * (ar - roll);
        }

        // print once a second
        if (++count % 100 == 0)
        {
            ESP_LOGI("IMU", "pitch %.2f, roll %.2f%s", pitch_sign * (pitch - pitch0), roll_sign * (roll - roll0), clean ? "" : " (gyro only)");
        }
    }
}

// zero_at_boot makes the boot position count as level, use it on the robot not the tray
// signs flip an axis, swap_xy swaps pitch and roll if the imu is turned 90 degrees
void imu_start(bool zero, int p_sign, int r_sign, bool swap)
{
    zero_at_boot = zero;
    pitch_sign = p_sign;
    roll_sign = r_sign;
    swap_xy = swap;

    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&cfg, &bus);
    xTaskCreate(imu_task, "imu", 8192, NULL, 6, NULL);
}

// positive pitch = front up
float imu_pitch(void)
{
    return pitch_sign * (pitch - pitch0);
}

// positive roll = left side up
float imu_roll(void)
{
    return roll_sign * (roll - roll0);
}

bool imu_ready(void)
{
    return ready;
}

// turn off the accelerometer correction while something else is pushing on it
void imu_trust_accel(bool trust)
{
    trust_accel = trust;
}