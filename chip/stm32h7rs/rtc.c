#include "hal_rtc.h"
#include "stm32h7rs_clock.h"

#include "stm32h7rsxx_ll_bus.h"
#include "stm32h7rsxx_ll_cortex.h"
#include "stm32h7rsxx_ll_pwr.h"
#include "stm32h7rsxx_ll_rtc.h"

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

void hal_rtc_init(struct rtc_clock_source *clock)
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

    /* Set OutPut */
    /* Reset value is LL_RTC_ALARMOUT_DISABLE */
    /* LL_RTC_SetAlarmOutEvent(RTC, LL_RTC_ALARMOUT_DISABLE); */
    /* Set OutPutPolarity */
    /* Reset value is LL_RTC_OUTPUTPOLARITY_PIN_HIGH */
    /* LL_RTC_SetOutputPolarity(RTC, LL_RTC_OUTPUTPOLARITY_PIN_HIGH);*/
    /* Set OutPutType */
    /* Reset value is LL_RTC_ALARM_OUTPUTTYPE_OPENDRAIN */
    /* LL_RTC_SetAlarmOutputType(RTC, LL_RTC_ALARM_OUTPUTTYPE_OPENDRAIN); */

    /* Exit of initialization mode */
    exit_rtc_init_mode();

    /* Enable RTC registers write protection */
    LL_RTC_EnableWriteProtection(RTC);
}
