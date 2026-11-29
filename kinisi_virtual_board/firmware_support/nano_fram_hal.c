/* Run the production private-bus driver against the Nano's U603. The public
 * I2C2 slave uses different HAL declarations in i2c_hal.c. */
#define HAL_I2C_Init sim_private_i2c_init
#define HAL_GPIO_Init sim_private_gpio_init
#define HAL_Delay sim_private_delay
#include <hw_temperature.c>
#include "fram_device.h"
#include "hw_clock.h"

static uint16_t private_af_pins;
static uint32_t delay_ms;

void sim_private_gpio_init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio) {
    if (port == GPIOB) {
        private_af_pins &= ~gpio->Pin;
        if (gpio->Mode == GPIO_MODE_AF_OD && gpio->Alternate == GPIO_AF4_I2C1)
            private_af_pins |= gpio->Pin;
    }
}

uint32_t HAL_GetTick(void) { return (uint32_t)(hw_clock_microseconds() / 1000) + delay_ms; }
void sim_private_delay(uint32_t duration) { delay_ms += duration; }
void test_i2c_clock_enable(void) {}

HAL_StatusTypeDef sim_private_i2c_init(I2C_HandleTypeDef *handle) {
    const uint16_t pins = GPIO_PIN_8 | GPIO_PIN_9;
    return handle->Instance == I2C1 && (private_af_pins & pins) == pins &&
           handle->Init.AddressingMode == I2C_ADDRESSINGMODE_7BIT ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *handle) {
    return handle->Instance == I2C1 ? HAL_OK : HAL_ERROR;
}

static bool selects_u603(I2C_HandleTypeDef *handle, uint16_t device, uint16_t width) {
    return handle->Instance == I2C1 && device == (0x50u << 1) && width == I2C_MEMADD_SIZE_16BIT;
}

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *handle, uint16_t device,
        uint16_t offset, uint16_t width, uint8_t *data, uint16_t length, uint32_t timeout) {
    return selects_u603(handle, device, width) && sim_fram_device_read(offset, data, length)
        ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *handle, uint16_t device,
        uint16_t offset, uint16_t width, uint8_t *data, uint16_t length, uint32_t timeout) {
    return selects_u603(handle, device, width) && sim_fram_device_write(offset, data, length)
        ? HAL_OK : HAL_ERROR;
}
