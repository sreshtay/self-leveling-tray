/*

FUNCTION: basic writing to servos

*/
#include <stdio.h>
#include <stdbool.h>
#include <iot_servo.h>

#include "driver/gpio.h"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define DEFAULT_LED_PIN 13   
#define BOTTOM_SERVO_PIN 32
#define TOP_SERVO_PIN 33

#define PERIOD_MS 50

typedef struct {
    bool led_on;
    servo_handle_t servo_bot;
    servo_handle_t servo_top;
    float bot_angle;
    float top_angle;
    float direction;
    float goal_bot_angle;
    float goal_top_angle;


    // reading CAN variables
    bool warning;
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t start_ms;
} self_t;

static void startup(self_t *self) {
    // reading from CAN
    gpio_reset_pin(GPIO_NUM_27);
    gpio_set_direction(GPIO_NUM_27, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_NUM_27, 0);

    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_25, GPIO_NUM_26, TWAI_MODE_NORMAL);
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    twai_driver_install(&g, &t, &f);
    twai_start();

    // servo setup
    gpio_reset_pin(DEFAULT_LED_PIN);
    servo_config_t bot_servo_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_0, BOTTOM_SERVO_PIN);
    iot_servo_new(&bot_servo_cfg, &self->servo_bot);
    servo_config_t top_servo_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_1, TOP_SERVO_PIN);
    iot_servo_new(&top_servo_cfg, &self->servo_top);
    gpio_set_direction(DEFAULT_LED_PIN, GPIO_MODE_OUTPUT);
    self->bot_angle = 120;
    self->top_angle = 50; // flat angle
    self->direction = 0.2; // speed of movement
}

static void on_timer(self_t *self) {
    // get acceleration
    twai_message_t msg;
    while (twai_receive(&msg, pdMS_TO_TICKS(10)) == ESP_OK) {
        if (msg.identifier == 0x050 && msg.data_length_code == 8) {
            self->warning = true;
            self->ax = (msg.data[1] << 8) | msg.data[0];
            self->ay = (msg.data[3] << 8) | msg.data[2];
            self->az = (msg.data[5] << 8) | msg.data[4];
            self->start_ms = (msg.data[7] << 8) | msg.data[6];
        } else {
            self->warning = false;
        }
    }
    // printf("Robot Accel: %d, %d, %d\n", self->ax, self->ay, self->az);

    twai_message_t heartbeat = {0};
    heartbeat.identifier = 0x101;
    heartbeat.data_length_code = 0; 
    twai_transmit(&heartbeat, pdMS_TO_TICKS(10));


    // adjust servos
    if (self->top_angle >=65) {
        self->direction = -0.2;
    }
     if (self->top_angle <= 55) {
        self->direction = 0.2;
    }
    // self->bot_angle = self->bot_angle + self->direction;
    // self->top_angle = self->top_angle + self->direction;

    iot_servo_write_angle(self->servo_bot, self->bot_angle);
    iot_servo_write_angle(self->servo_top, self->top_angle);
    printf("Servo Angle: %f\n", self->top_angle);
    printf("Servo Bot Angle: %f\n", self->bot_angle);

}

static void blink(void *arg) {
    static self_t self = { .led_on = false };
    startup(&self);
    TickType_t last = xTaskGetTickCount();
    while (1) {
        on_timer(&self);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));
    } 
}

void app_main(void) {
    xTaskCreate(blink, "blink", 2048, NULL, 5, NULL);
   
}
