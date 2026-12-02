#include "hal.h"


static volatile uint32_t g_ms_ticks = 0;
hal_clock_boot_t g_clock_boot;
static volatile uint32_t g_tc0_ovf  = 0;

void SysTick_Handler(void) { g_ms_ticks++; }

void TC0_Handler(void) {
    uint32_t sr = TC0_CH(0)->SR;
    if (sr & (1u << 0)) g_tc0_ovf++;
}

void hal_clock_init(void) {
    hal_wdt_feed();
    g_clock_boot.mckr    = PMC->MCKR;
    g_clock_boot.pllar   = PMC->CKGR_PLLAR;
    g_clock_boot.pllbr   = PMC->CKGR_PLLBR;
    g_clock_boot.usb     = PMC->USB;
    g_clock_boot.pmc_sr  = PMC->SR;
    g_clock_boot.supc_sr = SUPC->SR;
    g_clock_boot.flags   = 0u;
    EFC->FMR = (5u << 8) | (1u << 24);

    /* If Watchman Bootloader already locked PLLA & selected MCK=PLLA, keep it! */
    if ((PMC->MCKR & 0x03u) != 2u || (PMC->SR & (1u << 1)) == 0u) {
        g_clock_boot.flags |= 0x01u;
        if ((SUPC->SR & (1u << 7)) == 0u) {
            g_clock_boot.flags |= 0x04u;
            SUPC->CR = (0xA5u << 24) | (1u << 3);
            for (volatile uint32_t i = 0; i < 200000u; i++) {
                if (SUPC->SR & (1u << 7)) break;
            }
        }
        PMC->CKGR_PLLAR = 0u;
        PMC->CKGR_PLLAR = (3661u << 16) | (0x3Fu << 8) | 1u;
        while ((PMC->SR & (1u << 1)) == 0u) { hal_wdt_feed(); }
        PMC->MCKR = (PMC->MCKR & ~0x70u);
        while ((PMC->SR & (1u << 3)) == 0u) {}
        PMC->MCKR = (PMC->MCKR & ~0x03u) | 2u;
        while ((PMC->SR & (1u << 3)) == 0u) {}
    }

    /* Ensure PLLB = 48 MHz is locked for USB UDP */
    if ((PMC->SR & (1u << 2)) == 0u) {
        g_clock_boot.flags |= 0x02u;
        PMC->CKGR_PLLBR = 0u;
        PMC->CKGR_PLLBR = (1464u << 16) | (0x3Fu << 8) | 1u;
        while ((PMC->SR & (1u << 2)) == 0u) { hal_wdt_feed(); }
    }
    PMC->USB  = (1u << 0); /* USBS = PLLB, USBDIV = 0 */
    PMC->SCER = (1u << 7); /* UDP 48 MHz clock */

    SYST_RVR = (BOARD_MCK_HZ / 1000u) - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 0x07u;

    PMC->PCER0 = (1u << ID_TC0);
    TC0_CH(0)->CCR = (1u << 1);
    TC0_CH(0)->CMR = 0u;
    TC0_CH(0)->IER = (1u << 0);
    nvic_enable_irq(ID_TC0);
    TC0_CH(0)->CCR = (1u << 0) | (1u << 2);
}

uint32_t hal_millis(void) { return g_ms_ticks; }

uint64_t hal_ticks48(void) {
    /* 16-bit TC0 at 60 MHz extended by the overflow ISR. If CV has wrapped but TC0_Handler has
     * not run yet (IRQ entry latency, or called with the IRQ blocked), the overflow count is
     * one short and time would jump back 1.09 ms: detect that via the NVIC pending bit. */
    uint32_t hi1, lo, pend, hi2;
    do {
        hi1  = g_tc0_ovf;
        lo   = TC0_CH(0)->CV & 0xFFFFu;
        pend = NVIC_ISPR(ID_TC0 >> 5) & (1u << (ID_TC0 & 31u));
        hi2  = g_tc0_ovf;
    } while (hi1 != hi2);
    if (pend && lo < 0x8000u) hi1++;
    uint64_t ticks60 = ((uint64_t)hi1 << 16) | (uint64_t)lo;
    return (ticks60 * 4ull) / 5ull;
}

void hal_delay_us(uint32_t us) {
    uint64_t end = hal_ticks48() + (uint64_t)us * 48ull;
    while (hal_ticks48() < end) { __asm volatile ("nop"); }
}

void hal_delay_ms(uint32_t ms) {
    uint32_t start = hal_millis();
    while ((hal_millis() - start) < ms) { hal_wdt_feed(); }
}
