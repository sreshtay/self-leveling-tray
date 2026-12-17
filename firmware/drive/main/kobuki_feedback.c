// reads kobuki gyro heading and encoders, steers back to straight

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"

#define PORT UART_NUM_2
#define BASIC_ID 0x01     // encoder sub-payload
#define INERTIAL_ID 0x04  // gyro sub-payload
#define TICKS_PER_M 11724 // encoder ticks per meter
#define DEADBAND 20       // within 0.2 degree counts as straight
#define K 150000          // steering strength, smaller is stronger
#define MIN_RADIUS 500    // tightest steering radius in mm

// heading in hundredths of a degree
static volatile int16_t heading = 0;
static volatile bool heading_ok = false;

// left + right ticks since boot
static volatile int32_t ticks_sum = 0;
static uint16_t prev_left = 0;
static uint16_t prev_right = 0;
static bool have_encoders = false;

// pull heading and encoders out of the payload
static void parse_payload(uint8_t *p, int len)
{
    int i = 0;
    while (i + 1 < len)
    {
        uint8_t id = p[i];
        uint8_t sub_len = p[i + 1];
        uint8_t *d = &p[i + 2];

        if (id == INERTIAL_ID && sub_len >= 2 && i + 3 < len)
        {
            heading = (int16_t)(d[0] | (d[1] << 8));
            heading_ok = true;
        }

        if (id == BASIC_ID && sub_len >= 9 && i + 10 < len)
        {
            uint16_t left = d[5] | (d[6] << 8);
            uint16_t right = d[7] | (d[8] << 8);
            // skip the first reading since there's nothing to compare to
            if (have_encoders)
            {
                // int16 cast handles wrap past 65535
                int16_t dl = (int16_t)(left - prev_left);
                int16_t dr = (int16_t)(right - prev_right);
                ticks_sum += dl + dr;
            }
            prev_left = left;
            prev_right = right;
            have_encoders = true;
        }

        i += 2 + sub_len;
    }
}

// rebuilds packets one byte at a time, AA 55 length payload checksum
static void feedback_task(void *arg)
{
    uint8_t payload[256];
    int state = 0;
    int len = 0;
    int count = 0;
    uint8_t cs = 0;
    int packets = 0;

    while (1)
    {
        uint8_t b;
        if (uart_read_bytes(PORT, &b, 1, pdMS_TO_TICKS(100)) != 1)
        {
            continue;
        }

        if (state == 0)
        {
            if (b == 0xAA)
            {
                state = 1;
            }
        }
        else if (state == 1)
        {
            state = (b == 0x55) ? 2 : 0;
        }
        else if (state == 2)
        {
            len = b;
            cs = b;
            count = 0;
            state = (len > 0) ? 3 : 0;
        }
        else if (state == 3)
        {
            payload[count] = b;
            cs ^= b;
            count++;
            if (count == len)
            {
                state = 4;
            }
        }
        // only use the packet if the checksum matches
        else if (state == 4)
        {
            if (cs == b)
            {
                parse_payload(payload, len);
                packets++;
                // print about once a second
                if (packets % 50 == 0)
                {
                    ESP_LOGI("KOBUKI", "heading %d deg, distance %d mm", heading / 100, (int)((int64_t)ticks_sum * 1000 / (2 * TICKS_PER_M)));
                }
            }
            state = 0;
        }
    }
}

void kobuki_feedback_start(void)
{
    xTaskCreate(feedback_task, "feedback", 4096, NULL, 5, NULL);
}

int kobuki_heading(void)
{
    return heading;
}

bool kobuki_heading_ok(void)
{
    return heading_ok;
}

// distance driven forward in mm, spinning in place cancels out
int kobuki_distance_mm(void)
{
    return (int)((int64_t)ticks_sum * 1000 / (2 * TICKS_PER_M));
}

// keeps angles in -18000 to 18000 so it never turns the long way
int wrap_angle(int a)
{
    while (a > 18000)
    {
        a -= 36000;
    }
    while (a < -18000)
    {
        a += 36000;
    }
    return a;
}

// proportional steering, returns 0 for straight
int kobuki_steer_radius(int target_heading)
{
    int error = wrap_angle(target_heading - heading);

    if (error > -DEADBAND && error < DEADBAND)
    {
        return 0;
    }

    // bigger error gives a smaller radius, positive turns left
    int radius = K / error;

    // limit how sharp it steers
    if (radius > 0 && radius < MIN_RADIUS)
    {
        radius = MIN_RADIUS;
    }
    if (radius < 0 && radius > -MIN_RADIUS)
    {
        radius = -MIN_RADIUS;
    }
    return radius;
}