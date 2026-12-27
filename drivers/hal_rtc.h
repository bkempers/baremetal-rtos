#ifndef HAL_RTC_H
#define HAL_RTC_H

#include <stdint.h>

#include "datetime.h"

#include "hal_gpio.h"
#include "hal_clock.h"
#include "hal_irq.h"

struct rtc_clock_source;
typedef void (*rtc_alarm_callback)(void *ctx);

void hal_rtc_init(const struct rtc_clock_source *clock);
void hal_rtc_configure_time(const struct datetime_t *time);
void hal_rtc_configure_alarm(const struct datetime_t *alarm, rtc_alarm_callback cb, void *ctx);
void hal_rtc_read(struct datetime_t *time);

#endif // HAL_RTC_H
