#ifndef HAL_RTC_H
#define HAL_RTC_H

#include <stdint.h>

#include "hal_gpio.h"
#include "hal_clock.h"

struct rtc_clock_source;

void hal_rtc_init(struct rtc_clock_source *clock);
void hal_rtc_configure_date_time(void);
void hal_rtc_configure_alarm(void);
void hal_rtc_read(void);

#endif // HAL_RTC_H
