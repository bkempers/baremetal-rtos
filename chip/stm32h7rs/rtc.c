#include "hal_rtc.h"
#include "stm32h7rs_clock.h"

#include "stm32h7rsxx_ll_bus.h"
#include "stm32h7rsxx_ll_cortex.h"
#include "stm32h7rsxx_ll_pwr.h"
#include "stm32h7rsxx_ll_rtc.h"

#include "stm32h7rsxx_ll_bus.h"
#include "stm32h7rsxx_ll_system.h"
#include "stm32h7rsxx_ll_exti.h"

// https://github.com/STMicroelectronics/STM32CubeH7/blob/master/Projects/NUCLEO-H743ZI/Examples_LL/RTC/RTC_Alarm/Src/main.c

static rtc_alarm_callback alarm_cb;
static void *alarm_ctx;

/* ck_apre=LSIFreq/(ASYNC prediv + 1) with LSIFreq=32 kHz RC */
#define RTC_ASYNCH_PREDIV          ((uint32_t)0x7F)
/* ck_spre=ck_apre/(SYNC prediv + 1) = 1 Hz */
#define RTC_SYNCH_PREDIV           ((uint32_t)0x00F9)

#define RTC_TIMEOUT_VALUE ((uint32_t)1000)  // 1 s

static uint32_t wait_for_sync_rtc(void)
{
    uint32_t timeout = RTC_TIMEOUT_VALUE;

    /* Clear RSF flag */
    LL_RTC_ClearFlag_RS(RTC);

    /* Wait the registers to be synchronised */
    while(LL_RTC_IsActiveFlag_RS(RTC) != 1)
    {
        // TODO: timeout check
    }
    return 0; // no_error
}

static uint32_t enter_rtc_init_mode(void)
{
    uint32_t timeout = RTC_TIMEOUT_VALUE;
    LL_RTC_EnableInitMode(RTC);
  
    /* Check if the Initialization mode is set */
    while (LL_RTC_IsActiveFlag_INIT(RTC) != 1)
    {
        // TODO: timeout check
    }

    return 0; //no_error
}

static uint32_t exit_rtc_init_mode(void)
{
    LL_RTC_DisableInitMode(RTC);

    /* Wait for synchro */
    return (wait_for_sync_rtc());
}

void hal_rtc_init(const struct rtc_clock_source *clock)
{
    LL_PWR_EnableBkUpAccess();

    /* Configure RTC clock source */
    switch (clock->source)
    {
        case RTC_CLKSOURCE_LSE:
        {
            if (LL_RCC_LSE_IsReady() == 0) {
                LL_RCC_ForceBackupDomainReset();
                LL_RCC_ReleaseBackupDomainReset();
                LL_RCC_LSE_Enable();

                uint32_t timeout = RTC_TIMEOUT_VALUE;
                while (LL_RCC_LSE_IsReady() != 1) {
                    // TODO: timeout check
                }

                LL_RCC_SetRTCClockSource(LL_RCC_RTC_CLKSOURCE_LSE);
    
                /* Enable RTC Clock */ 
                LL_RCC_EnableRTC();                
            }

            break;
        }
        case RTC_CLKSOURCE_LSI:
        {
            LL_RCC_LSI_Enable();

            uint32_t timeout = RTC_TIMEOUT_VALUE;
            while (LL_RCC_LSI_IsReady() != 1) {
                // TODO: timeout check
            }

            LL_RCC_ForceBackupDomainReset();
            LL_RCC_ReleaseBackupDomainReset();
            LL_RCC_SetRTCClockSource(LL_RCC_RTC_CLKSOURCE_LSI);

            /* Enable RTC Clock */
            LL_RCC_EnableRTC();

            break;
        }
        case RTC_CLKSOURCE_HSE:
        default:
            break;
    }

    /* Disable RTC registers write protection */
    LL_RTC_DisableWriteProtection(RTC);

    /* Enter in initialization mode */
    if (enter_rtc_init_mode() != 0)   
    {
        /* Initialization Error */
    }

    /* Configure RTC */
    /* Configure RTC prescaler and RTC data registers */
    /* Set Hour Format */
    LL_RTC_SetHourFormat(RTC, LL_RTC_HOURFORMAT_AMPM);
    /* Set Asynch Prediv (value according to source clock) */
    LL_RTC_SetAsynchPrescaler(RTC, RTC_ASYNCH_PREDIV);
    /* Set Synch Prediv (value according to source clock) */
    LL_RTC_SetSynchPrescaler(RTC, RTC_SYNCH_PREDIV);

    /* Exit of initialization mode */
    exit_rtc_init_mode();

    /* Enable RTC registers write protection */
    LL_RTC_EnableWriteProtection(RTC);
}

void hal_rtc_configure_time(const struct datetime_t *time)
{
    LL_RTC_DisableWriteProtection(RTC);
    
    if (enter_rtc_init_mode() != 0)   
    {
        /* Initialization Error */
    }

    /* Note: __LL_RTC_CONVERT_BIN2BCD helper macro can be used if user wants to*/
    /*       provide directly the decimal value:                               */
    /*       LL_RTC_DATE_Config(RTC, LL_RTC_WEEKDAY_MONDAY,                    */
    /*                          __LL_RTC_CONVERT_BIN2BCD(31), (...))           */

    // set date: week day, day, month, year
    LL_RTC_DATE_Config(RTC, (uint8_t)time->wday, time->day, time->mon, time->year);

    // set the time: AM/PM, hour, minute, second
    uint32_t formatted_hour = 0;
    uint32_t time_format = LL_RTC_TIME_FORMAT_AM_OR_24;
    if (time->hour > 12) {
        formatted_hour = (uint32_t)time->hour - 12;
        time_format = LL_RTC_TIME_FORMAT_PM;
    }

    LL_RTC_TIME_Config(RTC, time_format, formatted_hour, (uint32_t)time->min, (uint32_t)time->sec);

    if (exit_rtc_init_mode() != 0)
    {
        // error
    }

    LL_RTC_EnableWriteProtection(RTC);
}

void hal_rtc_configure_alarm(const struct datetime_t *alarm, rtc_alarm_callback cb, void *ctx)
{
    LL_RTC_DisableWriteProtection(RTC);
    
    if (enter_rtc_init_mode() != 0)   
    {
        /* Initialization Error */
    }

    // set the time: AM/PM, hour, minute, second
    uint32_t formatted_hour = 0;
    uint32_t time_format = LL_RTC_TIME_FORMAT_AM_OR_24;
    if (alarm->hour > 12) {
        formatted_hour = (uint32_t)alarm->hour - 12;
        time_format = LL_RTC_TIME_FORMAT_PM;
    }

    LL_RTC_ALMA_ConfigTime(RTC, time_format, formatted_hour, (uint32_t)alarm->min, (uint32_t)alarm->sec);
    LL_RTC_ALMA_SetMask(RTC, LL_RTC_ALMA_MASK_DATEWEEKDAY);

    /* Note: following interfaces may be used but not needed as default values are used.*/
    /* LL_RTC_ALMA_SetSubSecond(RTC, 0x00);
     LL_RTC_ALMA_SetSubSecondMask(RTC, 0);
     LL_RTC_ALMA_DisableWeekday(RTC);
     LL_RTC_ALMA_SetDay(RTC, 0x01); */

    // setup alarm callback
    alarm_cb  = cb;
    alarm_ctx = ctx;

    /* Enable Alarm*/
    LL_RTC_ALMA_Enable(RTC);

    /* Clear the Alarm interrupt pending bit */
    LL_RTC_ClearFlag_ALRA(RTC);

    /* Enable IT Alarm */
    LL_RTC_EnableIT_ALRA(RTC);

    /* RTC Alarm Interrupt Configuration: EXTI configuration */
    LL_EXTI_EnableIT_0_31(LL_EXTI_LINE_17);
    LL_EXTI_EnableRisingTrig_0_31(LL_EXTI_LINE_17);

    /* Configure the NVIC for RTC Alarm */
    hal_irq_set_priority(RTC_IRQn, IRQ_PRIO_MED);
    hal_irq_enable(RTC_IRQn);

    if (exit_rtc_init_mode() != 0)
    {
        // error
    }

    LL_RTC_EnableWriteProtection(RTC);
}

/* Note: need to convert in decimal value in using __LL_RTC_CONVERT_BCD2BIN helper macro */
void hal_rtc_read(struct datetime_t *time)
{
    time->sec = __LL_RTC_CONVERT_BCD2BIN(LL_RTC_TIME_GetSecond(RTC));
    time->min = __LL_RTC_CONVERT_BCD2BIN(LL_RTC_TIME_GetMinute(RTC));
    time->hour = __LL_RTC_CONVERT_BCD2BIN(LL_RTC_TIME_GetHour(RTC));
    time->day = __LL_RTC_CONVERT_BCD2BIN(LL_RTC_DATE_GetDay(RTC));
    time->mon = __LL_RTC_CONVERT_BCD2BIN(LL_RTC_DATE_GetMonth(RTC));
    time->year = __LL_RTC_CONVERT_BCD2BIN(LL_RTC_DATE_GetYear(RTC));
}

void RTC_Alarm_IRQHandler(void)
{
    /* Get the Alarm interrupt source enable status */
    if(LL_RTC_IsEnabledIT_ALRA(RTC) != 0)
    {
        /* Get the pending status of the Alarm Interrupt */
        if(LL_RTC_IsActiveFlag_ALRA(RTC) != 0)
        {
            /* Alarm callback */ 
            if (alarm_cb) {
                alarm_cb(alarm_ctx);
            }

            /* Clear the Alarm interrupt pending bit */
            LL_RTC_ClearFlag_ALRA(RTC);
        }
    }
    /* Clear the EXTI's Flag for RTC Alarm */
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_17);
}
