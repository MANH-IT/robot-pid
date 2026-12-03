#ifndef STM32F1XX_HAL_H
#define STM32F1XX_HAL_H

#include <stddef.h>
#include <stdint.h>

typedef int HAL_StatusTypeDef;
#define HAL_OK 0

typedef struct {
    volatile uint32_t id;
} GPIO_TypeDef;

#define GPIOA ((GPIO_TypeDef *)0x40010800u)
#define GPIOB ((GPIO_TypeDef *)0x40010C00u)
#define GPIOC ((GPIO_TypeDef *)0x40011000u)

#define GPIO_PIN_0 0x0001u
#define GPIO_PIN_1 0x0002u
#define GPIO_PIN_2 0x0004u
#define GPIO_PIN_3 0x0008u
#define GPIO_PIN_4 0x0010u
#define GPIO_PIN_5 0x0020u
#define GPIO_PIN_6 0x0040u
#define GPIO_PIN_7 0x0080u
#define GPIO_PIN_8 0x0100u
#define GPIO_PIN_9 0x0200u
#define GPIO_PIN_10 0x0400u
#define GPIO_PIN_11 0x0800u
#define GPIO_PIN_12 0x1000u
#define GPIO_PIN_13 0x2000u
#define GPIO_PIN_14 0x4000u
#define GPIO_PIN_15 0x8000u
#define GPIO_PIN_SET 1u
#define GPIO_PIN_RESET 0u

typedef struct {
    volatile uint32_t dummy;
} TIM_TypeDef;

#define TIM1 ((TIM_TypeDef *)0x40012C00u)
#define TIM2 ((TIM_TypeDef *)0x40000000u)
#define TIM3 ((TIM_TypeDef *)0x40000400u)
#define TIM4 ((TIM_TypeDef *)0x40000800u)

typedef struct {
    TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

#define TIM_CHANNEL_ALL 0u
#define TIM_CHANNEL_1 1u
#define TIM_CHANNEL_2 2u
#define TIM_CHANNEL_3 3u
#define TIM_CHANNEL_4 4u

extern uint32_t harness_uart_index;
extern uint32_t harness_tick_ms;
extern uint8_t harness_gpio_level[3][16];
extern uint32_t harness_tim_counter[4];
extern uint32_t harness_compare_count;
extern uint32_t harness_moe_count;

typedef struct {
    volatile uint32_t SR;
    volatile uint32_t slot[256];
} USART_TypeDef;

#define USART2 ((USART_TypeDef *)0x40004400u)
#define UART_FLAG_TXE 0x0080u
#define DR slot[harness_uart_index++]
#define __HAL_UART_GET_FLAG(handle, flag) (((handle)->Instance->SR & (flag)) != 0u)

typedef struct {
    USART_TypeDef *Instance;
} UART_HandleTypeDef;

uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, uint32_t state);
uint32_t HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channel);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
void harness_tim_set_counter(TIM_HandleTypeDef *htim, uint32_t value);
uint32_t harness_tim_get_counter(TIM_HandleTypeDef *htim);
void harness_compare_store(TIM_HandleTypeDef *htim, uint32_t channel, uint32_t value);
void harness_moe_enable(TIM_HandleTypeDef *htim);
void harness_reset(void);
uint32_t harness_compare_channel(uint32_t index);
uint32_t harness_compare_value(uint32_t index);
extern uint32_t harness_gpio_read_count;
extern uint32_t harness_gpio_hook_on_read;
extern void (*harness_gpio_hook)(void);

#define __HAL_TIM_SET_COUNTER(htim, value) harness_tim_set_counter((htim), (uint32_t)(value))
#define __HAL_TIM_GET_COUNTER(htim) harness_tim_get_counter(htim)
#define __HAL_TIM_SET_COMPARE(htim, channel, value) harness_compare_store((htim), (channel), (value))
#define __HAL_TIM_MOE_ENABLE(htim) harness_moe_enable(htim)

#endif
