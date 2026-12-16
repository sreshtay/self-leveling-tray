// ramps speed toward the target and warns the tray before each change

#include "freertos/FreeRTOS.h"
#include "driver/twai.h"
#include "esp_log.h"
#include <stdbool.h>

#define ACCEL 200     // normal acceleration in mm/s^2
#define STEP 20       // speed change per 100 ms tick
#define WARN_ID 0x050 // CAN id for motion warnings
#define EMERGENCY_ACCEL 600
#define EMERGENCY_STEP 60

static int current = 0;      // speed being sent now
static int last_target = 0;  // target from the last tick
static int wait_ticks = 0;   // ticks left before ramping starts
static bool ramping = false; // true until current reaches the target

// packs acceleration and start time into 8 bytes, low byte first
static void send_warning(int16_t ax, int16_t ay, int16_t az, uint16_t start_ms)
{
    twai_message_t msg = {0};
    msg.identifier = WARN_ID;
    msg.data_length_code = 8;
    msg.data[0] = ax & 0xFF;
    msg.data[1] = (ax >> 8) & 0xFF;
    msg.data[2] = ay & 0xFF;
    msg.data[3] = (ay >> 8) & 0xFF;
    msg.data[4] = az & 0xFF;
    msg.data[5] = (az >> 8) & 0xFF;
    msg.data[6] = start_ms & 0xFF;
    msg.data[7] = (start_ms >> 8) & 0xFF;

    if (twai_transmit(&msg, pdMS_TO_TICKS(10)) != ESP_OK)
    {
        ESP_LOGW("MOTION", "warning send failure");
    }
    else
    {
        ESP_LOGI("MOTION", "warn ax %d, warn ay %d", ax, ay);
    }
}

// called every 100 ms, returns the speed to send this tick
// urgent brakes hard with no waiting
int motion_tick(int target, bool urgent)
{
    int accel = urgent ? EMERGENCY_ACCEL : ACCEL;
    int step = urgent ? EMERGENCY_STEP : STEP;

    // target changed, so warn the tray once
    if (target != last_target)
    {
        int ax;
        if (target > current)
        {
            ax = accel;
        }
        else
        {
            ax = -accel;
        }

        // starts in 200 ms, or right away if urgent
        send_warning(ax, 0, 0, urgent ? 0 : 200);
        wait_ticks = urgent ? 0 : 2;
        last_target = target;
        ramping = true;
    }

    if (urgent)
    {
        wait_ticks = 0;
    }

    // hold speed while the tray gets ready
    if (wait_ticks > 0)
    {
        wait_ticks--;
        return current;
    }

    // one step closer without going past the target
    if (current < target)
    {
        current += step;
        if (current > target)
        {
            current = target;
        }
    }
    else if (current > target)
    {
        current -= step;
        if (current < target)
        {
            current = target;
        }
    }

    // ramp finished, tell the tray acceleration is back to 0
    if (ramping && current == target)
    {
        send_warning(0, 0, 0, 0);
        ramping = false;
    }

    return current;
}

int motion_current(void)
{
    return current;
}

// true while speeding up or slowing down
bool motion_ramping(void)
{
    return ramping;
}