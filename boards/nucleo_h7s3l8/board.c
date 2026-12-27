#include "board.h"

#include "arch.h"
#include "hal.h"
#include "hal_clock.h"
#include "hal_rtc.h"
#include "hal_gpio.h"
#include "hal_usart.h"
#include "button.h"
#include "led.h"
#include "console.h"

#include "stm32h7rs_clock.h"

static const led_obj board_led_cfg[BOARD_LED_COUNT] = {
    [BOARD_LED_GREEN] = {
        .gpio = {
            .pin = {.port = GPIO_PORT_D, .pin = LED1_PIN},
            .mode = GPIO_MODE_OUTPUT_PP,
            .speed = GPIO_SPEED_FREQ_LOW,
            .pull = GPIO_NOPULL_UP,
            .alternate = 0,
        },
        .active = GPIO_PIN_SET,
    },
    [BOARD_LED_YELLOW] = {
        .gpio = {
            .pin = {.port = GPIO_PORT_D, .pin = LED2_PIN},
            .mode = GPIO_MODE_OUTPUT_PP,
            .speed = GPIO_SPEED_FREQ_LOW,
            .pull = GPIO_NOPULL_UP,
            .alternate = 0,
        },
        .active = GPIO_PIN_SET,
    },
    [BOARD_LED_RED] = {
        .gpio = {
            .pin = {.port = GPIO_PORT_B, .pin = LED3_PIN},
            .mode = GPIO_MODE_OUTPUT_PP,
            .speed = GPIO_SPEED_FREQ_LOW,
            .pull = GPIO_NOPULL_UP,
            .alternate = 0,
        },
        .active = GPIO_PIN_SET,
    },
};

static const button_obj board_button_cfg[BOARD_BUTTON_COUNT] = {
    [BOARD_USER_BUTTON] = {
        .gpio = {
            .pin = { .port = GPIO_PORT_C, .pin = BUTTON_PIN },
            .mode = GPIO_MODE_INPUT,
            .speed = GPIO_SPEED_FREQ_LOW,
            .pull = GPIO_PULL_UP,
            .alternate = 0,
        },
    },
};

/* HSI at 64MHz */
static const struct clock_cfg board_clock_cfg = {
    .sysclk_source = RCC_SYSCLKSOURCE_HSI,

    .subsys = {
        [RCC_CLKSOURCE_SYS]  = {
            .source = RCC_CLKSOURCE_SYS,  
            .divider = LL_RCC_SYSCLK_DIV_1
        },
        [RCC_CLKSOURCE_HCLK] = {
            .source = RCC_CLKSOURCE_HCLK, 
            .divider = LL_RCC_AHB_DIV_1
        },
        [RCC_CLKSOURCE_APB1] = {
            .source = RCC_CLKSOURCE_APB1, 
            .divider = LL_RCC_APB1_DIV_1
        },
        [RCC_CLKSOURCE_APB2] = {
            .source = RCC_CLKSOURCE_APB2, 
            .divider = LL_RCC_APB2_DIV_1
        },
        [RCC_CLKSOURCE_APB4] = {
            .source = RCC_CLKSOURCE_APB4, 
            .divider = LL_RCC_APB4_DIV_1
        },
        [RCC_CLKSOURCE_APB5] = {
            .source = RCC_CLKSOURCE_APB5, 
            .divider = LL_RCC_APB5_DIV_1
        },
    },
};

static const struct rtc_clock_source board_rtc_cfg = {
    .source = RTC_CLKSOURCE_LSI
};

static const usart_config board_console_cfg = {
    .id = USART_3,
    .baudrate = 115200,
    .wordlen = USART_WORDLEN_8,
    .parity = USART_PARITY_NONE,
    .stopbits = USART_STOPBITS_1,
    .mode = USART_MODE_TX_RX,
    .tx_pin = {
        .pin = { .port = GPIO_PORT_D, .pin = GPIO_PIN_8},
        .mode = GPIO_MODE_ALT_FUNC_PP,
        .speed = GPIO_SPEED_FREQ_HIGH,
        .pull = GPIO_NOPULL_UP,
        .alternate = ((uint8_t) 0x07) // AF7
    },
    .rx_pin = {
        .pin = { .port = GPIO_PORT_D, .pin = GPIO_PIN_9},
        .mode = GPIO_MODE_ALT_FUNC_PP,
        .speed = GPIO_SPEED_FREQ_HIGH,
        .pull = GPIO_PULL_UP,
        .alternate = ((uint8_t) 0x07) // AF7
    }
};

void board_clock_init(void)
{
    hal_clock_init(&board_clock_cfg);
}

void board_rtc_init(void)
{
    hal_rtc_init(&board_rtc_cfg);
}

void board_console_init(void)
{
    console_init(&board_console_cfg);
}

int board_init(void)
{
    arch_init(); /* FPU on before any float runs */

    board_clock_init();
    board_rtc_init();
    board_console_init();

    if (button_init(board_button_cfg, BOARD_BUTTON_COUNT) != 0) {
        return -1;
    }

    if (led_init(board_led_cfg, BOARD_LED_COUNT) != 0) {
        return -1;
    }

    return 0;
}

/* Strong override of the __weak default in chip/stm32h7rs/system.c. */
void system_error_handle(void)
{
    /* clock_init() calls this, which is before led_init() has registered the
     * table, so drive the pin directly instead of going through led_set(). */
    static const gpio_config_t red = {
        .pin       = {.port = GPIO_PORT_B, .pin = LED3_PIN},
        .mode      = GPIO_MODE_OUTPUT_PP,
        .speed     = GPIO_SPEED_FREQ_LOW,
        .pull      = GPIO_NOPULL_UP,
        .alternate = 0,
    };
    gpio_pin_t pin = red.pin;

    hal_gpio_init(&red);
    hal_gpio_write(&pin, GPIO_PIN_SET);

    arch_halt();
}
