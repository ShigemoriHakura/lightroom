#include "hal.h"

/*
 * System supervision for the Tracker 3.0 application:
 *   - watchdog configuration and feeding
 *   - reset cause capture
 *   - crash-loop guard: repeated unexpected resets fall back to the Watchman bootloader
 *   - fault records kept in GPBR so they survive the reset and can be read over USB
 *
 * On this board a watchdog reset is reported by RSTC as an NRST (user) reset, so the reset
 * type alone cannot tell a crash from a deliberate reset. Instead GPBR4 carries a RUNNING
 * flag that is set at boot and cleared only on intentional reboots: finding it still set at
 * the next boot means the previous run ended unexpectedly (watchdog, fault, lock-up).
 *
 * GPBR0..3 carry the Watchman bootloader request. GPBR6/7 do not retain writes on this part.
 *   GPBR4 = 0xA7 << 24 | fault summary << 16 | flags << 8 | crash_count
 *           fault summary: bits0-5 BFSR, bit6 any MMFSR, bit7 any UFSR
 *   GPBR5 = PC of the last fault
 */

#define WATCHMAN_BL_REQUEST_MAGIC 0xECAABAC0u
#define GPBR4_MAGIC               0xA7u
#define GPBR4_FLAG_FAULT          (1u << 8)    /* fault handler ran right before the reset */
#define GPBR4_FLAG_RUNNING        (1u << 9)    /* application was running, no clean reboot */
#define RSTC_KEY                  (0xA5u << 24)

hal_sys_info_t g_sys;

static uint32_t gpbr4_read(void) {
    uint32_t v = SAM_GPBR(4);
    if ((v >> 24) != GPBR4_MAGIC) v = (uint32_t)GPBR4_MAGIC << 24;
    return v;
}

static void gpbr4_write(uint32_t fault_summary, uint32_t flags, uint32_t count) {
    SAM_GPBR(4) = ((uint32_t)GPBR4_MAGIC << 24) | ((fault_summary & 0xFFu) << 16) |
                  ((flags & 0xFFu) << 8) | (count & 0xFFu);
}

void hal_wdt_feed(void) { WDT->CR = (0xA5u << 24) | 1u; }

static void hal_wdt_init(uint32_t timeout_ms) {
    /* WDT_MR is write-once after a reset. If the bootloader already wrote it, this write is
     * ignored and the read-back below tells us what is really active. SLCK / 128 = 256 Hz. */
    uint32_t wdv = (timeout_ms * 256u + 999u) / 1000u;
    if (wdv < 2u) wdv = 2u;
    if (wdv > 0xFFFu) wdv = 0xFFFu;
    uint32_t want = WDT_MR_WDV(wdv) | WDT_MR_WDD(0xFFFu) | WDT_MR_WDRSTEN |
                    WDT_MR_WDDBGHLT | WDT_MR_WDIDLEHLT;
    uint32_t before = WDT->MR;
    WDT->MR = want;
    hal_wdt_feed();
    g_sys.wdt_mr = WDT->MR;
    g_sys.wdt_flags = 0u;
    if ((g_sys.wdt_mr & 0x3FFFFFFFu) == (want & 0x3FFFFFFFu)) g_sys.wdt_flags |= HAL_WDT_OURS;
    if ((g_sys.wdt_mr & WDT_MR_WDDIS) == 0u) g_sys.wdt_flags |= HAL_WDT_ENABLED;
    if (before != g_sys.wdt_mr && !(g_sys.wdt_flags & HAL_WDT_OURS)) g_sys.wdt_flags |= HAL_WDT_CHANGED;
    g_sys.wdt_timeout_ms = (uint16_t)(((g_sys.wdt_mr & 0xFFFu) * 1000u) / 256u);
}

void hal_system_init(uint32_t wdt_timeout_ms) {
    uint32_t sr = RSTC->SR;
    g_sys.reset_type = (uint8_t)RSTC_RSTTYP(sr);
    uint32_t g4 = gpbr4_read();
    g_sys.gpbr4_boot = g4;
    g_sys.last_fault_pc   = SAM_GPBR(5);
    g_sys.last_fault_cfsr = (g4 >> 16) & 0xFFu;
    g_sys.last_fault_lr   = 0u;

    uint32_t count = g4 & 0xFFu;
    bool faulted    = (g4 & GPBR4_FLAG_FAULT) != 0u;
    bool unexpected = (g4 & GPBR4_FLAG_RUNNING) != 0u;
    if (faulted || unexpected || g_sys.reset_type == RSTC_TYPE_WDT) {
        if (count < 0xFFu) count++;
    } else if (g_sys.reset_type == RSTC_TYPE_GENERAL) {
        count = 0u;
    }
    g_sys.crash_count = (uint8_t)count;
    g_sys.boot_flags = (uint8_t)((faulted ? 1u : 0u) | (unexpected ? 2u : 0u));
    gpbr4_write(g_sys.last_fault_cfsr, GPBR4_FLAG_RUNNING >> 8, count);

    hal_wdt_init(wdt_timeout_ms);

    if (count >= HAL_CRASH_LOOP_LIMIT) {
        /* Keep the counter so the next application start (after an update) sees it, but drop
         * below the limit so a healthy image is not sent straight back to the bootloader. */
        g_sys.crash_count = HAL_CRASH_LOOP_LIMIT - 1u;
        hal_reboot_to_bootloader();
    }
}

void hal_system_mark_healthy(void) {
    if (g_sys.crash_count == 0u) return;
    g_sys.crash_count = 0u;
    gpbr4_write(g_sys.last_fault_cfsr, GPBR4_FLAG_RUNNING >> 8, 0u);
}

/* Intentional reboot: keep the counter and fault record, drop RUNNING. */
static void mark_clean_exit(void) {
    gpbr4_write(g_sys.last_fault_cfsr, 0u, g_sys.crash_count);
}

void hal_reboot_to_bootloader(void) {
    __asm volatile ("cpsid i");
    mark_clean_exit();
    SAM_GPBR(0) = WATCHMAN_BL_REQUEST_MAGIC;
    SAM_GPBR(1) = 1u;
    SAM_GPBR(2) = WATCHMAN_BL_REQUEST_MAGIC;
    SAM_GPBR(3) = 3u;
    __asm volatile ("dsb");
    RSTC->CR = RSTC_KEY | 0x05u;
    for (;;) {}
}

void hal_reboot(void) {
    __asm volatile ("cpsid i");
    mark_clean_exit();
    __asm volatile ("dsb");
    RSTC->CR = RSTC_KEY | 0x05u;
    for (;;) {}
}

/* Called from the fault vectors with the exception stack frame. Records PC/LR/CFSR and
 * resets immediately; hal_system_init() counts it towards the crash-loop limit. */
__attribute__((used, noreturn)) void hal_fault_entry(const uint32_t *frame) {
    __asm volatile ("cpsid i");
    uint32_t g4 = gpbr4_read();
    uint32_t cfsr = SCB_CFSR;
    uint32_t summary = ((cfsr >> 8) & 0x3Fu) | ((cfsr & 0xFFu) ? 0x40u : 0u) | ((cfsr >> 16) ? 0x80u : 0u);
    SAM_GPBR(5) = frame ? frame[6] : 0u;
    gpbr4_write(summary, (GPBR4_FLAG_FAULT | GPBR4_FLAG_RUNNING) >> 8, g4 & 0xFFu);
    __asm volatile ("dsb");
    RSTC->CR = RSTC_KEY | 0x05u;
    for (;;) {}
}
