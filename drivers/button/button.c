#include "button.h"

#define BUTTON_MAX 4u

typedef struct {
    uint32_t pressed_time;
    bool state;
    bool pending;
    bool long_sent;
    volatile bool edge;
} button_state_t;
static button_state_t button_state[BUTTON_MAX];

static const button_obj *button_table;
static size_t button_count;

static const button_obj *button_get(uint8_t id)
{
    if (button_table == NULL || (size_t)id >= button_count || button_table[id].gpio.pin.port == GPIO_PORT_NONE) {
        return NULL;
    }
    return &button_table[id];
}

static void button_isr(gpio_pin_t pin, void *ctx)
{
    (void)pin;

    button_state_t *state = ctx;
    state->edge = true;
}

int button_init(const button_obj *buttons, size_t count)
{
    if (buttons == NULL || count == 0) {
        return -1;
    }

    button_table = buttons;
    button_count = count;

    for (size_t i = 0; i < count; i++) {
        if (buttons[i].gpio.pin.port != GPIO_PORT_NONE) {
            hal_gpio_init(&buttons[i].gpio);

            button_state[i].edge = true; /* read the pin one time at startup */

            const gpio_pin_t *pin = &buttons->gpio.pin;
            irq_gpio_config_t gpio_irq = {
                .gpio = buttons[i].gpio.pin,
                .trigger = IRQ_TRIGGER_BOTH,
                .priority = IRQ_PRIO_LOW,
                .callback = (irq_callback)(pin->pin, button_isr),
                .ctx = &button_state[i]
            };
            hal_irq_gpio_attach(&gpio_irq);
            hal_irq_enable(hal_irq_gpio_get(&buttons[i].gpio.pin));
        }
    }

    return 0;
}

BUTTON_EVENT button_pressed(uint8_t id)
{
    const button_obj *button = button_get(id);
    if (button == NULL) {
        return BUTTON_NONE;
    }

    gpio_pin_t obj = button->gpio.pin;
    uint32_t now = hal_time_ms();

    // long press check
    if (button_state[id].state && !button_state[id].long_sent &&
        (uint32_t) (now - button_state[id].pressed_time >= BUTTON_LONG_PRESS_MS)) {
        button_state[id].long_sent = true;
        button_state[id].pending = false;
        return BUTTON_LONG_PRESS;
    }

    // double press check
    if (button_state[id].pending && !button_state[id].state &&
        (uint32_t) (now - button_state[id].pressed_time >= BUTTON_DOUBLE_GAP_MS)) {
        button_state[id].pending = false;
        return BUTTON_PRESS;
    }

    // debounce check
    if ((uint32_t) (now - button_state[id].pressed_time) < BUTTON_DEBOUNCE_MS) {
        return BUTTON_NONE;
    }

    if (!button_state[id].state && !button_state[id].pending && !button_state[id].edge) {
        return BUTTON_NONE; /* idle, and no new edge */
    }

    button_state[id].edge = false;      /* clear BEFORE the read */
    bool pressed = (hal_gpio_read_input(&obj) == GPIO_PIN_RESET);
    if (pressed == button_state[id].state) {
        return BUTTON_NONE;
    }

    button_state[id].pressed_time = now;
    button_state[id].state = pressed;

    if (!pressed) {
        if (button_state[id].long_sent) {
            button_state[id].long_sent = false;
        }
        return BUTTON_NONE;
    }

    button_state[id].long_sent = false;
    bool pressed_twice = button_state[id].pending;
    button_state[id].pending = !pressed_twice;

    return pressed_twice ? BUTTON_DOUBLE_PRESS : BUTTON_NONE;
}
