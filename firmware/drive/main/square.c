// drives a square, straight then stop then turn 90, lap after lap
// each side aims at an absolute heading so turn errors don't add up

#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "esp_log.h"

#define SIDE_MM 1000   // side length in mm
#define ACCEL 200      // same as motion.c, for braking distance
#define TURN_DONE 100  // within 1 degree counts as done turning
#define TURN_MAX 100   // fastest spin speed
#define TURN_MIN 20    // slowest spin speed that still moves
#define TURN_K 30      // spin = error / TURN_K
#define SETTLE_TICKS 3 // 300 ms pause before turning

#define SQ_STRAIGHT 0
#define SQ_STOP 1
#define SQ_TURN 2
#define SQ_DONE 3

int kobuki_heading(void);
int kobuki_distance_mm(void);
int kobuki_steer_radius(int target_heading);
int wrap_angle(int a);
int motion_current(void);

static int state = SQ_DONE;
static int side = 0;          // side 0 to 3
static int start_heading = 0; // heading when the square started
static int side_start_mm = 0; // distance when this side started
static int settle = 0;        // pause ticks left

// start, start + 90, start + 180, start + 270
static int side_heading(int s)
{
    return wrap_angle(start_heading + 9000 * s);
}

void square_start(void)
{
    start_heading = kobuki_heading();
    side = 0;
    side_start_mm = kobuki_distance_mm();
    state = SQ_STRAIGHT;
    ESP_LOGI("SQUARE", "start, heading %d", start_heading / 100);
}

bool square_done(void)
{
    return state == SQ_DONE;
}

// called every 100 ms, fills in speed and radius
// returns true to ramp through motion_tick, false to send directly
bool square_tick(int slider_speed, int *speed_out, int *radius_out)
{
    if (state == SQ_STRAIGHT)
    {
        int traveled = kobuki_distance_mm() - side_start_mm;
        // distance still rolled after braking starts, 200 ms wait + ramp down
        int v = motion_current();
        int stop_dist = v * 200 / 1000 + v * v / (2 * ACCEL);

        *radius_out = kobuki_steer_radius(side_heading(side));

        // brake early enough to stop at the corner
        if (traveled + stop_dist >= SIDE_MM)
        {
            state = SQ_STOP;
            settle = SETTLE_TICKS;
            *speed_out = 0;
        }
        else
        {
            *speed_out = slider_speed;
        }
        return true;
    }

    if (state == SQ_STOP)
    {
        *speed_out = 0;
        *radius_out = kobuki_steer_radius(side_heading(side));
        // once stopped, pause then turn
        if (motion_current() == 0)
        {
            if (settle > 0)
            {
                settle--;
            }
            else
            {
                state = SQ_TURN;
            }
        }
        return true;
    }

    if (state == SQ_TURN)
    {
        int error = wrap_angle(side_heading(side + 1) - kobuki_heading());

        // corner done
        if (error > -TURN_DONE && error < TURN_DONE)
        {
            side++;
            // start the next lap
            if (side == 4)
            {
                side = 0;
                ESP_LOGI("SQUARE", "lap done");
            }
            state = SQ_STRAIGHT;
            side_start_mm = kobuki_distance_mm();
            *speed_out = 0;
            *radius_out = 0;
            return false;
        }

        // fast when far, slow when close, capped by the slider and 150
        int spin = error / TURN_K;
        int max_spin = slider_speed < 150 ? slider_speed : 150;
        if (spin > max_spin)
        {
            spin = max_spin;
        }
        if (spin < -max_spin)
        {
            spin = -max_spin;
        }
        if (spin > 0 && spin < TURN_MIN)
        {
            spin = TURN_MIN;
        }
        if (spin < 0 && spin > -TURN_MIN)
        {
            spin = -TURN_MIN;
        }

        // radius 1 spins in place, positive turns left
        *speed_out = spin;
        *radius_out = 1;
        return false;
    }

    *speed_out = 0;
    *radius_out = 0;
    return true;
}