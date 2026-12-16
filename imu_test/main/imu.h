// IMU module for the tray (LSM6DSOX) and the robot (MPU-9250). The same file works
// on both boards: it finds whichever chip is wired to I2C and keeps a filtered
// pitch angle up to date from a 100 Hz task.
#pragma once
#include <stdbool.h>
#include "esp_err.h"

// Finds the IMU, averages the gyro for 2 s while the board is still, then starts the
// 100 Hz sampling task. Returns ESP_OK once the IMU is running.
esp_err_t imu_start(void);

float imu_pitch_deg(void);        // filtered pitch in degrees, positive = X axis tipped up
float imu_pitch_rate_dps(void);   // gyro rate about the pitch axis, degrees per second
bool imu_ok(void);                // false if there has been no good reading for 100 ms
const char *imu_name(void);       // "LSM6DSOX" or "MPU-9250"