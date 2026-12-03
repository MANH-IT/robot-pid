#include "stm32f1xx_hal.h"

#include <string.h>

uint32_t harness_uart_index;
uint32_t harness_tick_ms;
uint32_t harness_irq_disabled;
uint8_t harness_gpio_level[3][16];
uint32_t harness_tim_counter[4];
uint32_t harness_compare_count;
uint32_t harness_moe_count;
uint32_t harness_gpio_read_count;
uint32_t harness_gpio_hook_on_read;
void (*harness_gpio_hook)(void);

typedef struct {
    TIM_HandleTypeDef *handle;
    uint32_t channel;
    uint32_t value;
} CompareEntry;

static CompareEntry compare_log[64];

uint32_t HAL_GetTick(void)
{
    return harness_tick_ms;
}

uint32_t __get_PRIMASK(void)
{
    return harness_irq_disabled;
}

void __disable_irq(void)
{
    harness_irq_disabled = 1u;
}

void __enable_irq(void)
{
    harness_irq_disabled = 0u;
}

static uint32_t port_index(GPIO_TypeDef *port)
{
    if (port == GPIOA) return 0u;
    if (port == GPIOB) return 1u;
    if (port == GPIOC) return 2u;
    return 0u;
}

static uint32_t pin_index(uint16_t pin)
{
    uint32_t i;
    for (i = 0u; i < 16u; i++) {
        if (pin == (uint16_t)(1u << i)) return i;
    }
    return 0u;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, uint32_t state)
{
    harness_gpio_level[port_index(port)][pin_index(pin)] = (uint8_t)state;
}

uint32_t HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    uint32_t value = harness_gpio_level[port_index(port)][pin_index(pin)];
    harness_gpio_read_count++;
    if (harness_gpio_hook != NULL && harness_gpio_read_count == harness_gpio_hook_on_read) {
        harness_gpio_hook();
    }
    return value;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    return HAL_OK;
}

static uint32_t tim_index(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) return 0u;
    if (htim->Instance == TIM2) return 1u;
    if (htim->Instance == TIM3) return 2u;
    return 3u;
}

void harness_tim_set_counter(TIM_HandleTypeDef *htim, uint32_t value)
{
    harness_tim_counter[tim_index(htim)] = (uint16_t)value;
}

uint32_t harness_tim_get_counter(TIM_HandleTypeDef *htim)
{
    return (uint16_t)harness_tim_counter[tim_index(htim)];
}

void harness_compare_store(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value)
{
    if (harness_compare_count < 64u) {
        compare_log[harness_compare_count].handle = htim;
        compare_log[harness_compare_count].channel = channel;
        compare_log[harness_compare_count].value = value;
    }
    harness_compare_count++;
}

void harness_moe_enable(TIM_HandleTypeDef *htim)
{
    (void)htim;
    harness_moe_count++;
}

uint32_t harness_compare_channel(uint32_t index)
{
    return compare_log[index].channel;
}

uint32_t harness_compare_value(uint32_t index)
{
    return compare_log[index].value;
}

void harness_reset(void)
{
    harness_uart_index = 0u;
    harness_tick_ms = 0u;
    harness_irq_disabled = 0u;
    harness_compare_count = 0u;
    harness_moe_count = 0u;
    harness_gpio_read_count = 0u;
    harness_gpio_hook_on_read = 0u;
    harness_gpio_hook = NULL;
    memset(harness_gpio_level, 0, sizeof(harness_gpio_level));
    memset(harness_tim_counter, 0, sizeof(harness_tim_counter));
    memset(compare_log, 0, sizeof(compare_log));
}
