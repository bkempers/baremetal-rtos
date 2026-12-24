#include <stdint.h>

#define ISR_VECTOR_SIZE_WORDS 172

/* Initial MSP comes from the linker, so it can never disagree with where the
 * stack was actually reserved. The old hardcoded 0x20008000 pointed at DTCM
 * while linker.ld puts RAM (and _estack) at 0x24000000. */
extern uint32_t _estack;

void Reset_Handler(void);

// Default handler
void Default_Handler(void)
{
    while (1)
        ;
}

// Macro for weak handlers
#define VECTOR_HANDLER(name)                                                                                                                         \
    __attribute__((weak)) void name(void)                                                                                                            \
    {                                                                                                                                                \
        Default_Handler();                                                                                                                           \
    }

// Cortex-M system exceptions
VECTOR_HANDLER(NMI_Handler)
VECTOR_HANDLER(HardFault_Handler)
VECTOR_HANDLER(MemManage_Handler)
VECTOR_HANDLER(BusFault_Handler)
VECTOR_HANDLER(UsageFault_Handler)
VECTOR_HANDLER(SVCall_Handler)
VECTOR_HANDLER(DebugMonitor_Handler)
VECTOR_HANDLER(PendSV_Handler)
VECTOR_HANDLER(SysTick_Handler)

// STM32H7S3L8HX interrupt handlers
VECTOR_HANDLER(PVD_AVD_IRQHandler)
VECTOR_HANDLER(DTS_IRQHandler)
VECTOR_HANDLER(IWDG_IRQHandler)
VECTOR_HANDLER(WWDG_IRQHandler)
VECTOR_HANDLER(RCC_IRQHandler)
VECTOR_HANDLER(FLASH_IRQHandler)
VECTOR_HANDLER(ECC_FPU_IRQHandler)
VECTOR_HANDLER(FPU_IRQHandler)
VECTOR_HANDLER(TAMP_IRQHandler)
VECTOR_HANDLER(EXTI0_IRQHandler)
VECTOR_HANDLER(EXTI1_IRQHandler)
VECTOR_HANDLER(EXTI2_IRQHandler)
VECTOR_HANDLER(EXTI3_IRQHandler)
VECTOR_HANDLER(EXTI4_IRQHandler)
VECTOR_HANDLER(EXTI5_IRQHandler)
VECTOR_HANDLER(EXTI6_IRQHandler)
VECTOR_HANDLER(EXTI7_IRQHandler)
VECTOR_HANDLER(EXTI8_IRQHandler)
VECTOR_HANDLER(EXTI9_IRQHandler)
VECTOR_HANDLER(EXTI10_IRQHandler)
VECTOR_HANDLER(EXTI11_IRQHandler)
VECTOR_HANDLER(EXTI12_IRQHandler)
VECTOR_HANDLER(EXTI13_IRQHandler)
VECTOR_HANDLER(EXTI14_IRQHandler)
VECTOR_HANDLER(EXTI15_IRQHandler)
VECTOR_HANDLER(RTC_IRQHandler)
VECTOR_HANDLER(SAES_IRQHandler)
VECTOR_HANDLER(CRYP_IRQHandler)
VECTOR_HANDLER(PKA_IRQHandler)
VECTOR_HANDLER(HASH_IRQHandler)
VECTOR_HANDLER(RNG_IRQHandler)
VECTOR_HANDLER(ADC1_2_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH0_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH1_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH2_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH3_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH4_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH5_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH6_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH7_IRQHandler)
VECTOR_HANDLER(TIM1_BRK_IRQHandler)
VECTOR_HANDLER(TIM1_UP_IRQHandler)
VECTOR_HANDLER(TIM1_TRG_COM_IRQHandler)
VECTOR_HANDLER(TIM1_CC_IRQHandler)
VECTOR_HANDLER(TIM2_IRQHandler)
VECTOR_HANDLER(TIM3_IRQHandler)
VECTOR_HANDLER(TIM4_IRQHandler)
VECTOR_HANDLER(TIM5_IRQHandler)
VECTOR_HANDLER(TIM6_IRQHandler)
VECTOR_HANDLER(TIM7_IRQHandler)
VECTOR_HANDLER(TIM9_IRQHandler)
VECTOR_HANDLER(SPI1_IRQHandler)
VECTOR_HANDLER(SPI2_IRQHandler)
VECTOR_HANDLER(SPI3_IRQHandler)
VECTOR_HANDLER(SPI4_IRQHandler)
VECTOR_HANDLER(SPI5_IRQHandler)
VECTOR_HANDLER(SPI6_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH0_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH1_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH2_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH3_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH4_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH5_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH6_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH7_IRQHandler)
VECTOR_HANDLER(SAI1_A_IRQHandler)
VECTOR_HANDLER(SAI1_B_IRQHandler)
VECTOR_HANDLER(SAI2_A_IRQHandler)
VECTOR_HANDLER(SAI2_B_IRQHandler)
VECTOR_HANDLER(I2C1_EV_IRQHandler)
VECTOR_HANDLER(I2C1_ER_IRQHandler)
VECTOR_HANDLER(I2C2_EV_IRQHandler)
VECTOR_HANDLER(I2C2_ER_IRQHandler)
VECTOR_HANDLER(I2C3_EV_IRQHandler)
VECTOR_HANDLER(I2C3_ER_IRQHandler)
VECTOR_HANDLER(USART1_IRQHandler)
VECTOR_HANDLER(USART2_IRQHandler)
VECTOR_HANDLER(USART3_IRQHandler)
VECTOR_HANDLER(UART4_IRQHandler)
VECTOR_HANDLER(UART5_IRQHandler)
VECTOR_HANDLER(UART7_IRQHandler)
VECTOR_HANDLER(UART8_IRQHandler)
VECTOR_HANDLER(I3C1_EV_IRQHandler)
VECTOR_HANDLER(I3C1_ER_IRQHandler)
VECTOR_HANDLER(OTG_HS_IRQHandler)
VECTOR_HANDLER(ETH_IRQHandler)
VECTOR_HANDLER(CORDIC_IRQHandler)
VECTOR_HANDLER(GFXTIM_IRQHandler)
VECTOR_HANDLER(DCMIPP_IRQHandler)
VECTOR_HANDLER(LTDC_IRQHandler)
VECTOR_HANDLER(LTDC_ER_IRQHandler)
VECTOR_HANDLER(DMA2D_IRQHandler)
VECTOR_HANDLER(JPEG_IRQHandler)
VECTOR_HANDLER(GFXMMU_IRQHandler)
VECTOR_HANDLER(I3C1_WKUP_IRQHandler)
VECTOR_HANDLER(MCE1_IRQHandler)
VECTOR_HANDLER(MCE2_IRQHandler)
VECTOR_HANDLER(MCE3_IRQHandler)
VECTOR_HANDLER(OSPI1_IRQHandler)
VECTOR_HANDLER(OSPI2_IRQHandler)
VECTOR_HANDLER(FMC_IRQHandler)
VECTOR_HANDLER(SDMMC1_IRQHandler)
VECTOR_HANDLER(SDMMC2_IRQHandler)
VECTOR_HANDLER(OTG_FS_IRQHandler)
VECTOR_HANDLER(TIM12_IRQHandler)
VECTOR_HANDLER(TIM13_IRQHandler)
VECTOR_HANDLER(TIM14_IRQHandler)
VECTOR_HANDLER(TIM15_IRQHandler)
VECTOR_HANDLER(TIM16_IRQHandler)
VECTOR_HANDLER(TIM17_IRQHandler)
VECTOR_HANDLER(LPTIM1_IRQHandler)
VECTOR_HANDLER(LPTIM2_IRQHandler)
VECTOR_HANDLER(LPTIM3_IRQHandler)
VECTOR_HANDLER(LPTIM4_IRQHandler)
VECTOR_HANDLER(LPTIM5_IRQHandler)
VECTOR_HANDLER(SPDIF_RX_IRQHandler)
VECTOR_HANDLER(MDIOS_IRQHandler)
VECTOR_HANDLER(ADF1_FLT0_IRQHandler)
VECTOR_HANDLER(CRS_IRQHandler)
VECTOR_HANDLER(UCPD1_IRQHandler)
VECTOR_HANDLER(CEC_IRQHandler)
VECTOR_HANDLER(PSSI_IRQHandler)
VECTOR_HANDLER(LPUART1_IRQHandler)
VECTOR_HANDLER(WAKEUP_PIN_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH8_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH9_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH10_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH11_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH12_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH13_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH14_IRQHandler)
VECTOR_HANDLER(GPDMA1_CH15_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH8_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH9_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH10_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH11_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH12_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH13_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH14_IRQHandler)
VECTOR_HANDLER(HPDMA1_CH15_IRQHandler)
VECTOR_HANDLER(GPU2D_IRQHandler)
VECTOR_HANDLER(GPU2D_ER_IRQHandler)
VECTOR_HANDLER(TCACHE_IRQHandler)
VECTOR_HANDLER(FDCAN1_IT0_IRQHandler)
VECTOR_HANDLER(FDCAN1_IT1_IRQHandler)
VECTOR_HANDLER(FDCAN2_IT0_IRQHandler)
VECTOR_HANDLER(FDCAN2_IT1_IRQHandler)

// clang-format off
uint32_t g_pfnVectors[ISR_VECTOR_SIZE_WORDS] __attribute__((section(".isr_vector"))) = {
    (uint32_t) &_estack,
    // Cortex-M system exceptions
    (uint32_t) &Reset_Handler, 
    (uint32_t) &NMI_Handler,
    (uint32_t) &HardFault_Handler,
    (uint32_t) &MemManage_Handler,
    (uint32_t) &BusFault_Handler,
    (uint32_t) &UsageFault_Handler,
    0,
    0,
    0,
    0,
    (uint32_t) &SVCall_Handler,
    (uint32_t) &DebugMonitor_Handler,
    0,
    (uint32_t) &PendSV_Handler,
    (uint32_t) &SysTick_Handler,

    // STM32H7S3L8HX interrupt handlers
    (uint32_t) &PVD_AVD_IRQHandler,
    0, 
    (uint32_t) &DTS_IRQHandler, 
    (uint32_t) &IWDG_IRQHandler, 
    (uint32_t) &WWDG_IRQHandler, 
    (uint32_t) &RCC_IRQHandler, 
    0,
    0, 
    (uint32_t) &FLASH_IRQHandler, 
    (uint32_t) &ECC_FPU_IRQHandler, 
    (uint32_t) &FPU_IRQHandler, 
    0, 
    0, 
    (uint32_t) &TAMP_IRQHandler, 
    0, 
    0,
    (uint32_t) &EXTI0_IRQHandler, 
    (uint32_t) &EXTI1_IRQHandler, 
    (uint32_t) &EXTI2_IRQHandler, 
    (uint32_t) &EXTI3_IRQHandler, 
    (uint32_t) &EXTI4_IRQHandler,
    (uint32_t) &EXTI5_IRQHandler, 
    (uint32_t) &EXTI6_IRQHandler, 
    (uint32_t) &EXTI7_IRQHandler, 
    (uint32_t) &EXTI8_IRQHandler, 
    (uint32_t) &EXTI9_IRQHandler,
    (uint32_t) &EXTI10_IRQHandler, 
    (uint32_t) &EXTI11_IRQHandler, 
    (uint32_t) &EXTI12_IRQHandler, 
    (uint32_t) &EXTI13_IRQHandler,
    (uint32_t) &EXTI14_IRQHandler, 
    (uint32_t) &EXTI15_IRQHandler, 
    (uint32_t) &RTC_IRQHandler, 
    (uint32_t) &SAES_IRQHandler, 
    (uint32_t) &CRYP_IRQHandler,
    (uint32_t) &PKA_IRQHandler, 
    (uint32_t) &HASH_IRQHandler, 
    (uint32_t) &RNG_IRQHandler,
    (uint32_t) &ADC1_2_IRQHandler, 
    (uint32_t) &GPDMA1_CH0_IRQHandler,
    (uint32_t) &GPDMA1_CH1_IRQHandler, 
    (uint32_t) &GPDMA1_CH2_IRQHandler, 
    (uint32_t) &GPDMA1_CH3_IRQHandler, 
    (uint32_t) &GPDMA1_CH4_IRQHandler,
    (uint32_t) &GPDMA1_CH5_IRQHandler, 
    (uint32_t) &GPDMA1_CH6_IRQHandler, 
    (uint32_t) &GPDMA1_CH7_IRQHandler, 
    (uint32_t) &TIM1_BRK_IRQHandler,
    (uint32_t) &TIM1_UP_IRQHandler, 
    (uint32_t) &TIM1_TRG_COM_IRQHandler, 
    (uint32_t) &TIM1_CC_IRQHandler, 
    (uint32_t) &TIM2_IRQHandler,
    (uint32_t) &TIM3_IRQHandler, 
    (uint32_t) &TIM4_IRQHandler, 
    (uint32_t) &TIM5_IRQHandler, 
    (uint32_t) &TIM6_IRQHandler, 
    (uint32_t) &TIM7_IRQHandler,
    (uint32_t) &TIM9_IRQHandler, 
    (uint32_t) &SPI1_IRQHandler, 
    (uint32_t) &SPI2_IRQHandler, 
    (uint32_t) &SPI3_IRQHandler, 
    (uint32_t) &SPI4_IRQHandler,
    (uint32_t) &SPI5_IRQHandler, 
    (uint32_t) &SPI6_IRQHandler, 
    (uint32_t) &HPDMA1_CH0_IRQHandler, 
    (uint32_t) &HPDMA1_CH1_IRQHandler,
    (uint32_t) &HPDMA1_CH2_IRQHandler, 
    (uint32_t) &HPDMA1_CH3_IRQHandler, 
    (uint32_t) &HPDMA1_CH4_IRQHandler, 
    (uint32_t) &HPDMA1_CH5_IRQHandler,
    (uint32_t) &HPDMA1_CH6_IRQHandler, 
    (uint32_t) &HPDMA1_CH7_IRQHandler, 
    (uint32_t) &SAI1_A_IRQHandler, 
    (uint32_t) &SAI1_B_IRQHandler,
    (uint32_t) &SAI2_A_IRQHandler, 
    (uint32_t) &SAI2_B_IRQHandler, 
    (uint32_t) &I2C1_EV_IRQHandler, 
    (uint32_t) &I2C1_ER_IRQHandler,
    (uint32_t) &I2C2_EV_IRQHandler, 
    (uint32_t) &I2C2_ER_IRQHandler, 
    (uint32_t) &I2C3_EV_IRQHandler, 
    (uint32_t) &I2C3_ER_IRQHandler,
    (uint32_t) &USART1_IRQHandler, 
    (uint32_t) &USART2_IRQHandler, 
    (uint32_t) &USART3_IRQHandler, 
    (uint32_t) &UART4_IRQHandler,
    (uint32_t) &UART5_IRQHandler, 
    (uint32_t) &UART7_IRQHandler, 
    (uint32_t) &UART8_IRQHandler, 
    (uint32_t) &I3C1_EV_IRQHandler,
    (uint32_t) &I3C1_ER_IRQHandler, 
    (uint32_t) &OTG_HS_IRQHandler, 
    (uint32_t) &ETH_IRQHandler, 
    (uint32_t) &CORDIC_IRQHandler,
    (uint32_t) &GFXTIM_IRQHandler, 
    (uint32_t) &DCMIPP_IRQHandler, 
    (uint32_t) &LTDC_IRQHandler, 
    (uint32_t) &LTDC_ER_IRQHandler,
    (uint32_t) &DMA2D_IRQHandler, 
    (uint32_t) &JPEG_IRQHandler, 
    (uint32_t) &GFXMMU_IRQHandler, 
    (uint32_t) &I3C1_WKUP_IRQHandler,
    (uint32_t) &MCE1_IRQHandler, 
    (uint32_t) &MCE2_IRQHandler, 
    (uint32_t) &MCE3_IRQHandler, 
    (uint32_t) &OSPI1_IRQHandler, 
    (uint32_t) &OSPI2_IRQHandler,
    (uint32_t) &FMC_IRQHandler, 
    (uint32_t) &SDMMC1_IRQHandler, 
    (uint32_t) &SDMMC2_IRQHandler, 
    0, 
    0, 
    (uint32_t) &OTG_FS_IRQHandler,
    (uint32_t) &TIM12_IRQHandler, 
    (uint32_t) &TIM13_IRQHandler, 
    (uint32_t) &TIM14_IRQHandler, 
    (uint32_t) &TIM15_IRQHandler, 
    (uint32_t) &TIM16_IRQHandler,
    (uint32_t) &TIM17_IRQHandler, 
    (uint32_t) &LPTIM1_IRQHandler, 
    (uint32_t) &LPTIM2_IRQHandler, 
    (uint32_t) &LPTIM3_IRQHandler,
    (uint32_t) &LPTIM4_IRQHandler, 
    (uint32_t) &LPTIM5_IRQHandler, 
    (uint32_t) &SPDIF_RX_IRQHandler, 
    (uint32_t) &MDIOS_IRQHandler,
    (uint32_t) &ADF1_FLT0_IRQHandler, 
    (uint32_t) &CRS_IRQHandler, 
    (uint32_t) &UCPD1_IRQHandler, 
    (uint32_t) &CEC_IRQHandler, 
    (uint32_t) &PSSI_IRQHandler,
    (uint32_t) &LPUART1_IRQHandler,
    (uint32_t) &WAKEUP_PIN_IRQHandler,
    (uint32_t) &GPDMA1_CH8_IRQHandler, 
    (uint32_t) &GPDMA1_CH9_IRQHandler,
    (uint32_t) &GPDMA1_CH10_IRQHandler, 
    (uint32_t) &GPDMA1_CH11_IRQHandler, 
    (uint32_t) &GPDMA1_CH12_IRQHandler, 
    (uint32_t) &GPDMA1_CH13_IRQHandler,
    (uint32_t) &GPDMA1_CH14_IRQHandler, 
    (uint32_t) &GPDMA1_CH15_IRQHandler, 
    (uint32_t) &HPDMA1_CH8_IRQHandler, 
    (uint32_t) &HPDMA1_CH9_IRQHandler,
    (uint32_t) &HPDMA1_CH10_IRQHandler, 
    (uint32_t) &HPDMA1_CH11_IRQHandler, 
    (uint32_t) &HPDMA1_CH12_IRQHandler, 
    (uint32_t) &HPDMA1_CH13_IRQHandler,
    (uint32_t) &HPDMA1_CH14_IRQHandler, 
    (uint32_t) &HPDMA1_CH15_IRQHandler, 
    (uint32_t) &GPU2D_IRQHandler, 
    (uint32_t) &GPU2D_ER_IRQHandler,
    (uint32_t) &TCACHE_IRQHandler, 
    (uint32_t) &FDCAN1_IT0_IRQHandler, 
    (uint32_t) &FDCAN1_IT1_IRQHandler, 
    (uint32_t) &FDCAN2_IT0_IRQHandler,
    (uint32_t) &FDCAN2_IT1_IRQHandler};
// clang-format on

extern uint32_t _etext, _sdata, _edata, _sbss, _ebss, _sidata;
int             main(void);

/* ST's system_stm32h7rsxx.c. Declared here rather than including
 * system_stm32h7rsxx.h so startup.c stays free of CMSIS headers. */
void SystemInit(void);

void Reset_Handler(void)
{
    /* Sets SCB->VTOR from &g_pfnVectors and enables the FPU. Touches no RAM,
     * so it is safe ahead of the .data copy below. */
    SystemInit();

    // Copy .data from FLASH to RAM
    uint32_t data_size  = (uint32_t) &_edata - (uint32_t) &_sdata;
    uint8_t *flash_data = (uint8_t *) &_sidata; // Source in FLASH
    uint8_t *sram_data  = (uint8_t *) &_sdata;  // Destination in RAM

    for (uint32_t i = 0; i < data_size; i++) {
        sram_data[i] = flash_data[i]; // Copy byte by byte
    }

    // Zero out uninitialized data in .bss
    uint32_t bss_size = (uint32_t) &_ebss - (uint32_t) &_sbss;
    uint8_t *bss      = (uint8_t *) &_sbss;

    for (uint32_t i = 0; i < bss_size; i++) {
        bss[i] = 0; // Zero byte by byte
    }

    main();
}
