// keeps the tray level
// feedforward cancels the robot's tilt and leans into warned speed changes
// feedback from the tray imu fixes whatever is left

#include <stdbool.h>
#include <math.h>
#include <iot_servo.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

// servos
#define BOTTOM_SERVO_PIN 32 // sideways servo (roll)
#define TOP_SERVO_PIN 33    // front-back servo (pitch)
#define BOT_FLAT 120.0f     // bottom servo angle when the tray is flat
#define TOP_FLAT 59.0f      // top servo angle when the tray is flat
#define PITCH_SERVO_SIGN 1  // flip to -1 if raising the command tips the front down
#define ROLL_SERVO_SIGN 1   // flip to -1 if raising the command tips the left side down
#define PITCH_GAIN 1.0f     // servo degrees per tray degree, change if the linkage isn't 1 to 1
#define ROLL_GAIN 1.0f

// tray imu orientation
#define TRAY_PITCH_SIGN -1 // flip to -1 if tipping the tray front up reads negative
#define TRAY_ROLL_SIGN 1   // flip to -1 if tipping the left side up reads negative
#define TRAY_SWAP_XY false // true if pitch and roll come out swapped

// control
#define USE_BASE 1          // 0 to ignore the robot imu and use the tray imu alone
#define USE_ROLL 0          // 0 holds the bottom servo flat, 1 lets it level sideways too
#define MAX_TILT 30.0f      // never tilt more than this from flat, degrees
#define MAX_RATE 180.0f     // fastest the tray is allowed to move, degrees per second
#define KP 0.0f             // how hard the tray imu corrects right away
#define KI 0.0f             // slowly removes leftover error
#define BASE_TIMEOUT_MS 100 // robot tilt older than this is ignored
#define G 9810.0f           // gravity in mm/s^2
#define PERIOD_MS 50        // 20 Hz, each servo write takes about one PWM period

void imu_start(bool zero, int p_sign, int r_sign, bool swap);
float imu_pitch(void);
float imu_roll(void);
bool imu_ready(void);
void imu_trust_accel(bool trust);

static servo_handle_t servo_bot;
static servo_handle_t servo_top;

// warned tilt, from 0x050
static volatile float ff_pitch = 0;
static volatile float ff_roll = 0;
static volatile float next_pitch = 0;
static volatile float next_roll = 0;
static volatile TickType_t apply_at = 0;
static volatile bool pending = false;

// robot tilt, from 0x060
static volatile float base_pitch = 0;
static volatile float base_roll = 0;
static volatile bool base_ok = false;
static volatile TickType_t base_tick = 0;

static float clamp(float v, float lim)
{
    if (v > lim)
    {
        return lim;
    }
    if (v < -lim)
    {
        return -lim;
    }
    return v;
}

// moves cur toward goal by at most step
static float slew(float cur, float goal, float step)
{
    if (goal > cur + step)
    {
        return cur + step;
    }
    if (goal < cur - step)
    {
        return cur - step;
    }
    return goal;
}

// called when a 0x050 warning arrives, ax and ay in mm/s^2
// tilting by atan(a / g) makes gravity + acceleration point straight into the tray
void level_warning(int ax, int ay, int start_ms)
{
    // speeding up forward pushes things backward, so tip the front down
    next_pitch = -atanf(ax / G) * 57.29578f;
    // accelerating left pushes things right, so tip the left side down
    next_roll = -atanf(ay / G) * 57.29578f;
    apply_at = xTaskGetTickCount() + pdMS_TO_TICKS(start_ms);
    pending = true;
}

// called when a 0x060 arrives, robot tilt in degrees
void level_base(float pitch, float roll, bool ok)
{
    base_pitch = pitch;
    base_roll = roll;
    base_ok = ok;
    base_tick = xTaskGetTickCount();
}

// one axis of the controller, returns the tray angle to command relative to the robot
// target = tilt wanted relative to the world, base = robot tilt, meas = tray tilt from its imu
static float control(float target, float base, bool have_base, float meas, bool have_meas, float *integ, float dt)
{
    // feedforward, cancel the robot's tilt right away
    float u = target - (have_base ? base : 0);

    // feedback, tray imu says how far off the tray really is
    if (have_meas)
    {
        float err = target - meas;
        float out = u + KP * err + *integ;
        // anti-windup, stop growing the integral while the output is maxed in that direction
        if (fabsf(out) < MAX_TILT || (out > 0) != (err > 0))
        {
            *integ = clamp(*integ + KI * err * dt, MAX_TILT);
        }
        u += KP * err + *integ;
    }
    return clamp(u, MAX_TILT);
}

// only sends a new angle when it changed, each write blocks for about 20 ms
static void write_servo(servo_handle_t s, float angle, float *last)
{
    if (fabsf(angle - *last) >= 0.2f)
    {
        iot_servo_write_angle(s, angle);
        *last = angle;
    }
}

static void level_task(void *arg)
{
    float integ_pitch = 0;
    float integ_roll = 0;
    float out_pitch = 0;
    float out_roll = 0;
    float last_top = -1000;
    float last_bot = -1000;
    float dt = PERIOD_MS / 1000.0f;
    float step = MAX_RATE * dt;
    int count = 0;
    TickType_t last = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));
        TickType_t now = xTaskGetTickCount();

        // start the warned tilt once its start time arrives
        if (pending && (int32_t)(now - apply_at) >= 0)
        {
            ff_pitch = next_pitch;
            ff_roll = next_roll;
            pending = false;
        }

        // during a speed change the tray accelerometer reads fake tilt, so use only its gyro
        bool warned = pending || ff_pitch != 0 || ff_roll != 0;
        imu_trust_accel(!warned);

        bool have_base = USE_BASE && base_ok && (now - base_tick) < pdMS_TO_TICKS(BASE_TIMEOUT_MS);
        bool have_meas = imu_ready();

        float cmd_pitch = control(ff_pitch, base_pitch, have_base, imu_pitch(), have_meas, &integ_pitch, dt);
        float cmd_roll = control(ff_roll, base_roll, have_base, imu_roll(), have_meas, &integ_roll, dt);

        // no sudden jumps
        out_pitch = slew(out_pitch, cmd_pitch, step);
        out_roll = slew(out_roll, cmd_roll, step);

        write_servo(servo_top, TOP_FLAT + PITCH_SERVO_SIGN * PITCH_GAIN * out_pitch, &last_top);
        // bottom servo stays flat until roll is turned on
        if (USE_ROLL)
        {
            write_servo(servo_bot, BOT_FLAT + ROLL_SERVO_SIGN * ROLL_GAIN * out_roll, &last_bot);
        }
        else
        {
            write_servo(servo_bot, BOT_FLAT, &last_bot);
        }

        // print once a second
        if (++count % 20 == 0)
        {
            ESP_LOGI("LEVEL", "tray %.2f %.2f | robot %.2f %.2f%s | warned %.2f %.2f | cmd %.2f %.2f",
                     imu_pitch(), imu_roll(), base_pitch, base_roll, have_base ? "" : " (none)",
                     ff_pitch, ff_roll, out_pitch, out_roll);
        }
    }
}

void level_start(void)
{
    // tray imu, gravity is level so no zeroing at boot
    imu_start(false, TRAY_PITCH_SIGN, TRAY_ROLL_SIGN, TRAY_SWAP_XY);

    servo_config_t bot_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_0, BOTTOM_SERVO_PIN);
    iot_servo_new(&bot_cfg, &servo_bot);
    servo_config_t top_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_1, TOP_SERVO_PIN);
    iot_servo_new(&top_cfg, &servo_top);

    // start flat
    iot_servo_write_angle(servo_bot, BOT_FLAT);
    iot_servo_write_angle(servo_top, TOP_FLAT);

    xTaskCreate(level_task, "level", 4096, NULL, 5, NULL);
}