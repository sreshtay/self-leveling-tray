// I2C glue between ST's VL53L4CD driver and ESP-IDF.
// Replaces ST's blank platform.c. Keep ST's platform.h.
// "dev" is the 8-bit address ST uses (7-bit address << 1).
#include "platform.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_TIMEOUT_MS 100

i2c_master_bus_handle_t tof_bus;          // created in main.c
static i2c_master_dev_handle_t devs[128]; // one per 7-bit address

static i2c_master_dev_handle_t handle_for(Dev_t dev)
{
    uint8_t addr = (dev >> 1) & 0x7F;
    if (devs[addr] == NULL) {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addr,
            .scl_speed_hz = 100000,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(tof_bus, &cfg, &devs[addr]));
    }
    return devs[addr];
}

static uint8_t rd(Dev_t dev, uint16_t reg, uint8_t *buf, size_t n)
{
    uint8_t r[2] = { reg >> 8, reg & 0xFF };
    return i2c_master_transmit_receive(handle_for(dev), r, 2, buf, n,
                                       I2C_TIMEOUT_MS) == ESP_OK ? 0 : 255;
}

static uint8_t wr(Dev_t dev, uint16_t reg, uint32_t value, int n)
{
    uint8_t buf[6] = { reg >> 8, reg & 0xFF };
    for (int i = 0; i < n; i++)            // big-endian
        buf[2 + i] = value >> (8 * (n - 1 - i));
    return i2c_master_transmit(handle_for(dev), buf, 2 + n,
                               I2C_TIMEOUT_MS) == ESP_OK ? 0 : 255;
}

uint8_t VL53L4CD_RdByte(Dev_t dev, uint16_t reg, uint8_t *v)
{
    return rd(dev, reg, v, 1);
}

uint8_t VL53L4CD_RdWord(Dev_t dev, uint16_t reg, uint16_t *v)
{
    uint8_t b[2] = {0};
    uint8_t s = rd(dev, reg, b, 2);
    *v = (b[0] << 8) | b[1];
    return s;
}

uint8_t VL53L4CD_RdDWord(Dev_t dev, uint16_t reg, uint32_t *v)
{
    uint8_t b[4] = {0};
    uint8_t s = rd(dev, reg, b, 4);
    *v = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | (b[2] << 8) | b[3];
    return s;
}

uint8_t VL53L4CD_WrByte(Dev_t dev, uint16_t reg, uint8_t v)   { return wr(dev, reg, v, 1); }
uint8_t VL53L4CD_WrWord(Dev_t dev, uint16_t reg, uint16_t v)  { return wr(dev, reg, v, 2); }
uint8_t VL53L4CD_WrDWord(Dev_t dev, uint16_t reg, uint32_t v) { return wr(dev, reg, v, 4); }

uint8_t VL53L4CD_WaitMs(Dev_t dev, uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);     // +1 so short waits are not zero
    return 0;
}
