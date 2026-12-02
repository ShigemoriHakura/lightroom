#ifndef LIGHTROOM_SAMG55_HAL_H
#define LIGHTROOM_SAMG55_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "samg55_regs.h"
#include "board_tracker3.h"
#include "lr_types.h"

/* Clock & Timebase */
void     hal_clock_init(void);
uint32_t hal_millis(void);
uint64_t hal_ticks48(void);     /* Monotonic 48 MHz hardware/derived timestamp */
void     hal_delay_us(uint32_t us);
void     hal_delay_ms(uint32_t ms);

/* System supervision: watchdog, reset cause, crash-loop guard (hal_system.c) */
#define HAL_CRASH_LOOP_LIMIT  3u   /* consecutive unexpected resets before falling back to the bootloader */
#define HAL_WDT_OURS          0x01u /* our WDT_MR write was accepted */
#define HAL_WDT_ENABLED       0x02u /* watchdog is running (WDDIS clear) */
#define HAL_WDT_CHANGED       0x04u /* bootloader had already locked a different WDT_MR */
typedef struct {
    uint8_t  reset_type;      /* RSTC_TYPE_* of the last reset */
    uint8_t  crash_count;     /* consecutive WDT/fault resets */
    uint8_t  boot_flags;      /* previous run: bit0 faulted, bit1 ended without a clean reboot */
    uint8_t  wdt_flags;       /* HAL_WDT_* */
    uint16_t wdt_timeout_ms;  /* active watchdog period */
    uint32_t wdt_mr;          /* WDT_MR read back */
    uint32_t gpbr4_boot;
    uint32_t last_fault_pc, last_fault_cfsr, last_fault_lr; /* cfsr = 8-bit summary, lr unused */
} hal_sys_info_t;
extern hal_sys_info_t g_sys;

void     hal_system_init(uint32_t wdt_timeout_ms); /* call first in main() */
void     hal_system_mark_healthy(void);            /* clears the crash-loop counter */
void     hal_wdt_feed(void);
void     hal_reboot_to_bootloader(void) __attribute__((noreturn));
void     hal_reboot(void) __attribute__((noreturn));

/* Clock registers as handed over by the bootloader, captured at the start of hal_clock_init(). */
typedef struct {
    uint32_t mckr, pllar, pllbr, usb, pmc_sr, supc_sr;
    uint8_t  flags; /* bit0 reprogrammed PLLA/MCK, bit1 reprogrammed PLLB, bit2 switched SLCK to crystal */
} hal_clock_boot_t;
extern hal_clock_boot_t g_clock_boot;

/* PIO */
typedef enum { PIO_PERIPH_A = 0, PIO_PERIPH_B = 1 } pio_periph_t;
void hal_pio_init(void);
void hal_pio_set_output(uint8_t pin, bool high);
void hal_pio_set_input(uint8_t pin, bool pullup);
void hal_pio_set_periph(uint8_t pin, pio_periph_t periph);
void hal_pio_write(uint8_t pin, bool high);
bool hal_pio_read(uint8_t pin);

/* Debug UART (FLEXCOM0 @ 460800) */
void hal_uart_init(uint32_t baud);
void hal_uart_putc(char c);
void hal_uart_puts(const char *s);
void hal_uart_printf(const char *fmt, ...);

/* SPI Master (FLEXCOM3 = SPI3, FLEXCOM5 = SPI5) */
void hal_spi_init(sam_spi_t *spi, uint32_t flexcom_base, uint32_t periph_id, uint32_t hz, uint8_t mode);
void hal_spi_set_speed(sam_spi_t *spi, uint32_t hz, uint8_t mode);
void hal_spi_transfer(sam_spi_t *spi, uint8_t cs_pin, const uint8_t *tx, uint8_t *rx, size_t len);
void hal_spi_tx_raw(sam_spi_t *spi, const uint8_t *tx, size_t len); /* without toggling CS */

/* TWI / I2C Master (FLEXCOM2 = TWI2) */
void hal_twi2_init(uint32_t hz);
bool hal_twi2_write_reg(uint8_t addr7, uint8_t reg, uint8_t val);
bool hal_twi2_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out);
/* LP5562 RGB LED driver: init as the stock led_driver_lp5562.c (currents from the stock default
 * led_driver_current_* = 20 %), colours in direct-PWM mode. */
bool hal_led_init(void);
bool hal_led_set(uint32_t rgb);                 /* 0x00RRGGBB */
void hal_led_set_rgb(uint8_t r, uint8_t g, uint8_t b);
/* BQ27520 StateOfCharge (%, command 0x20); false if the gauge does not answer */
bool hal_gauge_read_soc(uint8_t *pct);
/* BQ24297 REG08 system status: [7:6] VBUS_STAT, [5:4] CHRG_STAT (3 = done), [2] PG_STAT */
bool hal_charger_read_status(uint8_t *reg08);
/* BQ27520 Voltage() in mV; false if the gauge does not answer */
bool hal_gauge_read_mv(uint16_t *mv);
/* Stock power-off on battery (sub_4360BC): BQ24297 I2C watchdog off (REG05[5:4] = 0), then
 * BATFET_DISABLE (REG07[5] = 1) cuts the battery. The button (QON) or VBUS turns it back on. */
bool hal_power_off(void);

/* BQ24297 charger, as the stock battery manager (bq2429x reset sub_42A148, parameters sub_417D80,
 * input limit sub_417F6C). Without it the charger stays at its 100 mA input limit and the
 * tracker drains the battery even on USB; its 40 s I2C watchdog also resets everything. */
typedef struct {
    uint16_t voltage_mv, recharge_mv, current_ma, current_usb_ma, current_ac_ma, term_ma, sys_min_mv;
} hal_charge_config_t;
const hal_charge_config_t *hal_flash_charge_config(void);
bool hal_charger_init(const hal_charge_config_t *cfg);
/* call about once per second: kicks the watchdog, re-applies the config after a watchdog
 * fault, sets the input current limit for the detected source. reg08/reg09 are the status. */
bool hal_charger_service(const hal_charge_config_t *cfg, uint8_t *reg08, uint8_t *reg09);
uint8_t hal_battery_read_pct(void);

/* Flash, Watchman Partition Table, Zlib stored_conf JSON, Base Pose Persistence */
typedef struct {
    uint32_t type;
    char     name[12];
    uint32_t id_hash;
    uint32_t offset;
    uint32_t addr;
    uint32_t max_len;
    uint32_t used_len;
    uint32_t crc;
} watchman_part_t;

bool hal_flash_find_partition(const char *name, watchman_part_t *out);
bool hal_flash_load_stored_conf(lr_device_model_t *out_dev, const uint8_t **raw_zlib_out, uint32_t *raw_len_out);
const char *hal_flash_stored_serial(void);
uint16_t    hal_flash_bwd_config(void);      /* firmware_config.bwd_config (TS4231), default 0x392B */ /* "LHR-XXXXXXXX" from stored_conf, NULL if absent */
bool hal_flash_save_base_poses(const lr_base_station_t stations[LR_MAX_BASES]);
bool hal_flash_load_base_poses(lr_base_station_t stations[LR_MAX_BASES]);

/* Compact RFC1950 zlib inflater */
typedef void (*zlib_out_cb)(const uint8_t *chunk, size_t len, void *ctx);
bool lr_zlib_inflate_stream(const uint8_t *src, size_t src_len, zlib_out_cb cb, void *ctx, size_t *out_total);

#endif /* LIGHTROOM_SAMG55_HAL_H */
