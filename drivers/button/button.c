#include "button.h"

#define BUTTON_MAX 4u

static struct {
    uint32_t pressed_time;
    uint32_t last_pressed;
    bool state;
    bool pending;
    bool long_sent;
} button_state[BUTTON_MAX];

static const button_obj *button_table;
static size_t button_count;

static const button_obj *button_get(uint8_t id)
{
    if (button_table == NULL || (size_t)id >= button_count || button_table[id].gpio.pin.port == GPIO_PORT_NONE) {
        return NULL;
    }
    return &button_table[id];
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
        (uint32_t) (now - button_state[id].pressed_time) >= BUTTON_DOUBLE_GAP_MS) {
        button_state[id].pending = false;
        return BUTTON_PRESS;
    }

    // debounce check
    if ((uint32_t) (now - button_state[id].pressed_time) < BUTTON_DEBOUNCE_MS) {
        return BUTTON_NONE;
    }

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
    bool pressed_twice = (uint32_t) (now - button_state[id].last_pressed) < BUTTON_DOUBLE_GAP_MS;
    button_state[id].last_pressed = now;
    button_state[id].pending = !pressed_twice;

    return pressed ? BUTTON_DOUBLE_PRESS : BUTTON_NONE;
}
