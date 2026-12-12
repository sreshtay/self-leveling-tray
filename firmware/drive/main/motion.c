// this file is for sending the proper speed to reach the acceleration necessary

#include "freertos/FreeRTOS.h"
#include "driver/twai.h"
#include "esp_log.h"
#include <stdbool.h>

#define ACCEL 200
#define STEP 20
#define WARN_ID 0x050
#define EMERGENCY_ACCEL 600
#define EMERGENCY_STEP 60

static int current = 0;
static int last_target = 0;
static int wait_ticks = 0;

static void send_warning(int16_t ax, int16_t ay, int16_t az, uint16_t start_ms)
{
    twai_message_t msg = {0};
    msg.identifier = WARN_ID;
    msg.data_length_code = 8;
    // two bytes for acceleration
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

// called every 100 ms by drive_task with the speed we want, slowly gets there
// urgent = true means something went wrong, brake hard with no waiting
// returns the speed to actually send to the kobuki this tick
int motion_tick(int target, bool urgent)
{
    // emergency brakes harder
    int accel = urgent ? EMERGENCY_ACCEL : ACCEL;
    int step = urgent ? EMERGENCY_STEP : STEP;

    // did the target change since last tick, button pressed or slider moved
    if (target != last_target)
    {
        // speeding up or braking
        int ax;
        if (target > current)
        {
            ax = accel; // speeding up, positive acceleration
        }
        else
        {
            ax = -accel; // braking, negative acceleration
        }

        // tell the tray what's coming and when it starts, now if urgent
        send_warning(ax, 0, 0, urgent ? 0 : 200);

        // give the tray 2 ticks (200 ms) to get ready, none if urgent
        wait_ticks = urgent ? 0 : 2;

        // remember this target so we only warn once per change
        last_target = target;
    }

    // emergencies never wait
    if (urgent)
    {
        wait_ticks = 0;
    }

    // if still giving the tray time then keep the same speed for now
    if (wait_ticks > 0)
    {
        wait_ticks--;
        return current;
    }

    // move one step closer to the target
    if (current < target)
    {
        current += step;
        // don't go past the target
        if (current > target)
        {
            current = target;
        }
    }
    else if (current > target)
    {
        current -= step;
        // don't go past the target
        if (current < target)
        {
            current = target;
        }
    }
    // if current == target, nothing to do

    // this is the speed drive_task sends to the kobuki
    return current;
}