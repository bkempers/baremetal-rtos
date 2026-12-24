#include "hal_irq.h"

#include "stm32h7rsxx_ll_bus.h"
#include "stm32h7rsxx_ll_system.h"
#include "stm32h7rsxx_ll_exti.h"

static struct { irq_callback cb; void *ctx; } irq_callbacks[GPIO_PIN_COUNT];

void hal_irq_enable(irq_num irq)
{ 
    NVIC_EnableIRQ((IRQn_Type)irq);
}

void hal_irq_disable(irq_num irq)
{
    NVIC_DisableIRQ((IRQn_Type)irq);
}

void hal_irq_clear_pending(irq_num irq)
{ 
    NVIC_ClearPendingIRQ((IRQn_Type)irq); 
}

void hal_irq_set_priority(irq_num irq, irq_priority priority)
{
    NVIC_SetPriority((IRQn_Type)irq, (uint32_t)priority);
}

uint32_t hal_irq_lock(void)
{
    uint32_t state = __get_PRIMASK();
    __disable_irq();
    return state;
}

void hal_irq_unlock(uint32_t state) 
{ 
    __set_PRIMASK(state); 
}

irq_num hal_irq_gpio_get(const gpio_pin_t *obj)
{
    return (irq_num)(EXTI0_IRQn + (int)obj->pin);
}

bool hal_irq_gpio_attach(const irq_gpio_config_t *config)
{
    uint32_t line  = 1uL << config->gpio.pin;
    uint32_t shift = (config->gpio.pin % 4u) * 4u;

    irq_callbacks[config->gpio.pin].cb  = config->callback;
    irq_callbacks[config->gpio.pin].ctx = config->ctx;

    /* connect the port to the line (GPIO_PORT_A is 1, the mux code is 0) */
    LL_APB4_GRP1_EnableClock(LL_APB4_GRP1_PERIPH_SBS);
    MODIFY_REG(SBS->EXTICR[config->gpio.pin / 4u], 0xFuL << shift, (uint32_t)(config->gpio.port - GPIO_PORT_A) << shift);

    if (config->trigger & IRQ_TRIGGER_RISING) 
    {
        LL_EXTI_EnableRisingTrig_0_31(line);
    }
    
    if (config->trigger & IRQ_TRIGGER_FALLING)
    {
        LL_EXTI_EnableFallingTrig_0_31(line);
    }

    LL_EXTI_ClearFlag_0_31(line);
    LL_EXTI_EnableIT_0_31(line);
    hal_irq_set_priority(hal_irq_gpio_get(&config->gpio), config->priority);
}

/* */
static void dispatch(gpio_pin pin)
{
    LL_EXTI_ClearFlag_0_31(1uL << pin);
    __DSB();
    if (irq_callbacks[pin].cb) 
    {
        irq_callbacks[pin].cb(pin, irq_callbacks[pin].ctx);
    }
}

void EXTI0_IRQHandler(void) { dispatch(GPIO_PIN_0); }
void EXTI1_IRQHandler(void) { dispatch(GPIO_PIN_1); }
void EXTI2_IRQHandler(void) { dispatch(GPIO_PIN_2); }
void EXTI3_IRQHandler(void) { dispatch(GPIO_PIN_3); }
void EXTI4_IRQHandler(void) { dispatch(GPIO_PIN_4); }
void EXTI5_IRQHandler(void) { dispatch(GPIO_PIN_5); }
void EXTI6_IRQHandler(void) { dispatch(GPIO_PIN_6); }
void EXTI7_IRQHandler(void) { dispatch(GPIO_PIN_7); }
void EXTI8_IRQHandler(void) { dispatch(GPIO_PIN_8); }
void EXTI9_IRQHandler(void) { dispatch(GPIO_PIN_9); }
void EXTI10_IRQHandler(void) { dispatch(GPIO_PIN_10); }
void EXTI11_IRQHandler(void) { dispatch(GPIO_PIN_11); }
void EXTI12_IRQHandler(void) { dispatch(GPIO_PIN_12); }
void EXTI13_IRQHandler(void) { dispatch(GPIO_PIN_13); }

