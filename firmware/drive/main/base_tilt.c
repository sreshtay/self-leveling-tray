// reads the robot's imu and sends its tilt to the tray over CAN every 20 ms

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "esp_log.h"

#define TILT_ID 0x060
#define PERIOD_MS 20
#define CALM_MS 300   // wait this long after a speed change before trusting the accelerometer again
#define PITCH_SIGN -1 // flip to -1 if tipping the front up reads negative
#define ROLL_SIGN 1   // flip to -1 if tipping the left side up reads negative
#define SWAP_XY true  // true if pitch and roll come out swapped

void imu_start(bool zero, int p_sign, int r_sign, bool swap);
float imu_pitch(void);
float imu_roll(void);
bool imu_ready(void);
void imu_trust_accel(bool trust);
bool motion_ramping(void);

// 8 bytes, low byte first
// 0-1 pitch, 2-3 roll (hundredths of a degree), 4 imu ok, 5 counter, 6-7 spare
static void tilt_task(void *arg)
{
    uint8_t counter = 0;
    int count = 0;
    TickType_t calm_since = xTaskGetTickCount();
    TickType_t last = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));

        // speeding up or braking makes the accelerometer read fake tilt, so use only the gyro then
        TickType_t now = xTaskGetTickCount();
        if (motion_ramping())
        {
            calm_since = now;
        }
        imu_trust_accel((now - calm_since) > pdMS_TO_TICKS(CALM_MS));

        int16_t p = (int16_t)(imu_pitch() * 100);
        int16_t r = (int16_t)(imu_roll() * 100);

        twai_message_t msg = {0};
        msg.identifier = TILT_ID;
        msg.data_length_code = 8;
        msg.data[0] = p & 0xFF;
        msg.data[1] = (p >> 8) & 0xFF;
        msg.data[2] = r & 0xFF;
        msg.data[3] = (r >> 8) & 0xFF;
        msg.data[4] = imu_ready() ? 1 : 0;
        msg.data[5] = counter++;
        twai_transmit(&msg, pdMS_TO_TICKS(5));

        // print once a second
        if (++count % 50 == 0)
        {
            ESP_LOGI("TILT", "robot pitch %.2f, roll %.2f, imu %s", p / 100.0f, r / 100.0f, imu_ready() ? "ok" : "not ready");
        }
    }
}

// call after can_heartbeat_start, CAN has to be running first
// the robot must be still and on flat ground at boot, that's what counts as level
void base_tilt_start(void)
{
    imu_start(true, PITCH_SIGN, ROLL_SIGN, SWAP_XY);
    xTaskCreate(tilt_task, "tilt", 4096, NULL, 5, NULL);
}