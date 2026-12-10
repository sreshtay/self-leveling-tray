#ifndef CAN_MESSAGES_H
#define CAN_MESSAGES_H

#include <stdint.h>

#define CAN_ID_HEARTBEAT_DRIVE 0x100
#define CAN_ID_HEARTBEAT_TRAY 0x101
#define CAN_ID_MOTION_WARNING 0x200
#define CAN_ID_ROBOT_TELEMETRY 0x201

typedef enum {
    WARN_NONE = 0, 
    WARN_ACCEL_SOON = 1, 
    WARN_BRAK_SOON = 2, 
    WARN_RAMP_AHEAD = 3
} motion_warning_type_t;

typedef struct __attribute__((packed)) {
    uint8_t warning_type;
    int16_t expected_Accel_cm_s2;
    uint16_t time_to_event_ms;
} can_motion_warning_t;

typedef struct __attribute__((packed)) {
    int16_t current_speed_mm_s;
    int16_t pitch_deg_x100;
} can_telemetry_t;

#endif