/*

FUNCTION: basic writing to servos

*/
#include <stdio.h>
#include <stdbool.h>
#include <iot_servo.h>

#include "driver/gpio.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define DEFAULT_LED_PIN 13   
#define BOTTOM_SERVO_PIN 25
#define TOP_SERVO_PIN 26

#define PERIOD_MS 50

typedef struct {
    bool led_on;
    servo_handle_t servo_bot;
    servo_handle_t servo_top;
    float bot_angle;
    float top_angle;
    float direction;


} self_t;

static void startup(self_t *self) {
    gpio_reset_pin(DEFAULT_LED_PIN);
    servo_config_t bot_servo_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_0, BOTTOM_SERVO_PIN);
    iot_servo_new(&bot_servo_cfg, &self->servo_bot);
    servo_config_t top_servo_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_1, TOP_SERVO_PIN);
    iot_servo_new(&top_servo_cfg, &self->servo_top);
    gpio_set_direction(DEFAULT_LED_PIN, GPIO_MODE_OUTPUT);
    self->bot_angle = 105;
    self->top_angle = 105;
    self->direction = 0.2;
}

static void on_timer(self_t *self) {
    // self->led_on = !self->led_on;
    // printf("LED State: %d\n", self->led_on);
    // gpio_set_level(DEFAULT_LED_PIN, self->led_on);
        if (self->bot_angle >= 115) {
        self->direction = -0.2;
    }
     if (self->bot_angle <= 105) {
            self->direction = 0.2;
    }
    self->bot_angle = self->bot_angle + self->direction;
    self->top_angle = self->top_angle + self->direction;

    iot_servo_write_angle(self->servo_bot, self->bot_angle);
    iot_servo_write_angle(self->servo_top, self->top_angle);
    printf("Servo Angle: %f\n", self->bot_angle);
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
