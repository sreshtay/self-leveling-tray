// Pure math for the IMU (no hardware), so it can be tested on a laptop.
#pragma once
#include <math.h>

#define RAD2DEG 57.29578f

// Pitch from the accelerometer (g). Positive = X axis tipped up.
static inline float pitch_from_accel(float ax, float ay, float az) {
    return atan2f(ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
}

// Complementary filter: the gyro handles fast changes, the accelerometer
// pulls the angle back to the long-term average so it does not drift.
static inline float pitch_filter(float pitch, float rate_dps, float acc_pitch,
                                 float dt, float alpha) {
    return alpha * (pitch + rate_dps * dt) + (1.0f - alpha) * acc_pitch;
}