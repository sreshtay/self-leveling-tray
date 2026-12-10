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
#define SERVO_PIN 25
#define PERIOD_MS 50

typedef struct {
    bool led_on;
    servo_handle_t servo;
    float angle;
    uint32_t direction;


} self_t;

static void startup(self_t *self) {
    gpio_reset_pin(DEFAULT_LED_PIN);
    servo_config_t servo_cfg = SERVO_CONFIG_DEFAULT(LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_CHANNEL_0, SERVO_PIN);
    iot_servo_new(&servo_cfg, &self->servo);
    gpio_set_direction(DEFAULT_LED_PIN, GPIO_MODE_OUTPUT);
    self->angle = iot_servo_read_angle(self->servo, &self->angle);
    self->direction = 1;
}

static void on_timer(self_t *self) {
    // self->led_on = !self->led_on;
    // printf("LED State: %d\n", self->led_on);
    // gpio_set_level(DEFAULT_LED_PIN, self->led_on);
    if (self->angle >= 150) {
        self->direction = -1;
    }
     if (self->angle <= 50) {
        self->direction = 1;
    }
    self->angle = self->angle + self->direction;
    iot_servo_write_angle(self->servo, self->angle);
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
