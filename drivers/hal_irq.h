#ifndef HAL_IRQ_H
#define HAL_IRQ_H

#include <stdint.h>
#include <stdbool.h>

#include "hal_gpio.h"

typedef int16_t irq_num;

typedef enum {
    IRQ_PRIO_HIGHEST = 2,
    IRQ_PRIO_HIGH = 5,
    IRQ_PRIO_MED = 8,
    IRQ_PRIO_LOW = 12
} irq_priority;

typedef enum {
    IRQ_TRIGGER_RISING = 1,
    IRQ_TRIGGER_FALLING = 2,
    IRQ_TRIGGER_BOTH = 3
} irq_trigger;

void hal_irq_enable(irq_num irq);
void hal_irq_disable(irq_num irq);
void hal_irq_set_priority(irq_num irq, irq_priority priority);
void hal_irq_clear_pending(irq_num irq);

uint32_t hal_irq_lock(void);
void hal_irq_unlock(uint32_t state);

typedef void (*irq_callback)(gpio_pin pin, void *ctx);

typedef struct {
    gpio_pin_t gpio;
    irq_trigger trigger;
    irq_priority priority;
    irq_callback callback;
    void *ctx;
} irq_gpio_config_t;

irq_num hal_irq_gpio_get(const gpio_pin_t *obj);
bool hal_irq_gpio_attach(const irq_gpio_config_t *config);

#endif // HAL_IRQ_H
