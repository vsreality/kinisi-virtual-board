/* Use the production GPIO table and driver with the native HAL register bank. */
#include <hw_gpio.c>

GPIO_TypeDef unused_ports[2];  /* GPIOF/G clock comparisons in the STM32 driver. */
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin) {
    HAL_GPIO_WritePin(port, pin, (port->ODR & pin) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

#ifdef _WIN32
__declspec(dllexport)
#endif
uint32_t sim_gpio_output_latch(unsigned bank) {
    return bank < 5 ? test_ports[bank].ODR : 0;
}
