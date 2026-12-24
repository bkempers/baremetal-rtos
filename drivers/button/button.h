#ifndef BUTTON_H
#define BUTTON_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#include "hal.h"
#include "hal_gpio.h"
#include "hal_irq.h"

#define BUTTON_DEBOUNCE_MS 20u
#define BUTTON_LONG_PRESS_MS 750u
#define BUTTON_DOUBLE_GAP_MS 300u

typedef struct {
    gpio_config_t gpio;
} button_obj;

typedef enum {
    BUTTON_NONE = 0,
    BUTTON_PRESS,
    BUTTON_DOUBLE_PRESS,
    BUTTON_LONG_PRESS,
} BUTTON_EVENT;

int button_init(const button_obj *button, size_t count);

/* blocking */
BUTTON_EVENT button_pressed(uint8_t id);

#endif // BUTTON_H
