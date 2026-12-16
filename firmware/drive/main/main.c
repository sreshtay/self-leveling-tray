#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"

#define PORT UART_NUM_2

void kobuki_init(void)
{
    // setup for UART, describes how the UART should behave
    uart_config_t cfg = {
        .baud_rate = 115200,                   // bits per second
        .data_bits = UART_DATA_8_BITS,         // bits per byte
        .parity = UART_PARITY_DISABLE,         // no parity bit
        .stop_bits = UART_STOP_BITS_1,         // 1 stop bit
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, // no extra handshake wires
        .source_clk = UART_SCLK_DEFAULT,       // default clock
    };

    // installing uart driver
    uart_driver_install(PORT, 1024, 0, 0, NULL, 0);

    // pushes the struct settings above to that uart
    uart_param_config(PORT, &cfg);

    // choosing which pins for UART, on the esp32, UART 2 is pins 16 and 17
    uart_set_pin(PORT, 17, 16, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void kobuki_drive(int16_t speed, int16_t radius, int seconds)
{
    // send info, returns amount sent. data is an array, will send length amount, sends from port num
    uint8_t data[10] = {0xAA, 0x55, 6, 0x01, 0x04};
    data[5] = speed & 0xFF;
    data[6] = (speed >> 8) & 0xFF;
    data[7] = radius & 0xFF;
    data[8] = (radius >> 8) & 0xFF;
    int checksum = 0;
    for (int i = 2; i < 9; i++)
    {
        checksum ^= data[i];
    }
    data[9] = checksum;
    for (int t = 0; t < seconds * 1000; t += 100)
    {
        uart_write_bytes(PORT, data, 10);
        vTaskDelay(pdMS_TO_TICKS(100));
        // ignore what kobuki sends for now
        uart_flush_input(PORT);
    }
}

void can_heartbeat_start(void);
void phone_control_start(void);
void kobuki_feedback_start(void);
void base_tilt_start(void);

void app_main(void)
{
    kobuki_init();
    kobuki_feedback_start();
    can_heartbeat_start();
    base_tilt_start();
    phone_control_start();
    //  speed 100 is 100 mm / s
    // while (1)
    //{
    //    kobuki_drive(100, 0, 5);
    //    kobuki_drive(50, 1, 3.6);
    //}
}