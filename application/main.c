#include <stdint.h>
#include <stdio.h>

#include <arch.h>
#include <board.h>
#include <led.h>
#include <button.h>
#include <console.h>

#include <datetime.h>

#include <kernel.h>

// Each task gets its own stack
KERNEL_STACK_DEFINE(button_stack, 128);
KERNEL_STACK_DEFINE(led_stack, 128);
KERNEL_STACK_DEFINE(console_stack, 256);
// KERNEL_STACK_DEFINE(bme680_stack,  256);

static void led_cycle(void)
{
    led_toggle(BOARD_LED_GREEN);
    kernel_delay_ms(100);
    led_toggle(BOARD_LED_YELLOW);
    kernel_delay_ms(100);
    led_toggle(BOARD_LED_RED);
    kernel_delay_ms(100);
}

static void button_task(void)
{
    while(1) {
        BUTTON_EVENT event = button_pressed(BOARD_USER_BUTTON);
        if (event == BUTTON_LONG_PRESS) {
            led_cycle(); // on

            led_cycle(); // off
        } else if (event == BUTTON_DOUBLE_PRESS) {
            for (int i = 0; i < 10; i ++) {
                led_toggle(BOARD_LED_RED);
                kernel_delay_ms(50);
            }
        }

        kernel_delay_ms(10);
    }
}

static void led_task(void)
{
    while (1) {
        led_cycle();

        kernel_delay_ms(100);
    }
}

static void console_task(void) {
    while (1) {
        console_process();
        kernel_delay_ms(25);
    }
}

static void realtime_clock_task(void) {
    struct datetime_t time = {0};
    while(1) {
        hal_rtc_read(&time);

        // print date/time format: mm-dd-yy - hh:mm:ss
        PRINT_INFO("TIME: %.2d-%.2d-%.2d - %.2d:%.2d:%.2d",
                time.mon,
                time.day,
                time.year,
                time.hour,
                time.min,
                time.sec);

    }
    // static volatile bool alarm_fired;
    //
    // static void on_alarm(void *ctx)
    // {
    //     (void)ctx;              /* not used here */
    //     alarm_fired = true;
    // }
    //
    // hal_rtc_configure_alarm(&alarm, on_alarm, NULL);
}

// static void bme680_task(void) {
//     while (1) {
//         BME680_Read_Trigger();
//         kernel_delay_ms(1000);
//     }
// }

int main(void)
{
    if (board_init() != 0) {
        arch_halt();
    }

    kernel_init();

    kernel_add_thread(button_task, button_stack, 128, "button_task");
    // kernel_add_thread(led_task, led_stack, 128, "led_task");
    kernel_add_thread(console_task, console_stack, 256, "console_task");
    
    // kernel_add_thread(bme680_task,  bme680_stack,  256);

    kernel_launch();
}
