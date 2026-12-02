#include "samg55_regs.h"
#include <stdint.h>

extern uint32_t _estack;
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss;

extern int main(void);

void Reset_Handler(void);
void Default_Handler(void);

void NMI_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)     __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)    __attribute__((weak, alias("Default_Handler")));

void PIOA_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void PIOB_Handler(void)       __attribute__((weak, alias("Default_Handler")));
void TC0_Handler(void)        __attribute__((weak, alias("Default_Handler")));
void UDP_Handler(void)        __attribute__((weak, alias("Default_Handler")));

__attribute__((section(".isr_vector"), used))
const uint32_t g_isr_vector[16 + 50] = {
    (uint32_t)&_estack,
    (uint32_t)Reset_Handler,
    (uint32_t)NMI_Handler,
    (uint32_t)HardFault_Handler,
    (uint32_t)MemManage_Handler,
    (uint32_t)BusFault_Handler,
    (uint32_t)UsageFault_Handler,
    0, 0, 0, 0,
    (uint32_t)SVC_Handler,
    (uint32_t)DebugMon_Handler,
    0,
    (uint32_t)PendSV_Handler,
    (uint32_t)SysTick_Handler,
    [16 + ID_PIOA] = (uint32_t)PIOA_Handler,
    [16 + ID_PIOB] = (uint32_t)PIOB_Handler,
    [16 + ID_TC0]  = (uint32_t)TC0_Handler,
    [16 + ID_UDP]  = (uint32_t)UDP_Handler,
};

void Reset_Handler(void) {
    /* Quiesce any active IRQs/SysTick inherited from Watchman Bootloader */
    __asm volatile ("cpsid i");
    SYST_CSR = 0u;
    NVIC_ICER(0) = 0xFFFFFFFFu;
    NVIC_ICER(1) = 0xFFFFFFFFu;
    NVIC_ICPR(0) = 0xFFFFFFFFu;
    NVIC_ICPR(1) = 0xFFFFFFFFu;

    /* Relocate vector table to Watchman application start (0x00412000) */
    SCB_VTOR = (uint32_t)g_isr_vector;

    /* Enable Cortex-M4F Hardware FPU (CP10 & CP11 full access) */
    SCB_CPACR |= (0xFu << 20);
    __asm volatile ("dsb\nisb\n");

    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) *dst++ = *src++;

    dst = &_sbss;
    while (dst < &_ebss) *dst++ = 0u;

    __asm volatile ("cpsie i");
    (void)main();
    while (1) { __asm volatile ("wfi"); }
}

/* Every fault / unexpected IRQ lands here: pass the active stack frame to hal_fault_entry(),
 * which records PC/LR/CFSR in GPBR and resets. Three such resets in a row (or three watchdog
 * resets) make hal_system_init() fall back to the Watchman bootloader. */
__attribute__((naked)) void Default_Handler(void) {
    __asm volatile (
        "tst   lr, #4      \n"
        "ite   eq          \n"
        "mrseq r0, msp     \n"
        "mrsne r0, psp     \n"
        "b     hal_fault_entry \n"
    );
}
