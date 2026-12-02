#include "hal.h"

void hal_twi2_init(uint32_t hz) {
    PMC->PCER0 = (1u << ID_FLEXCOM2);
    hal_pio_set_periph(PIN_TWI2_SCL, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_TWI2_SDA, PIO_PERIPH_A);

    FLEXCOM_MR(FLEXCOM2_BASE) = FLEXCOM_MR_TWI;
    TWI2->CR = (1u << 7); /* SWRST */
    TWI2->CR = (1u << 2) | (1u << 5); /* MSEN | SVDIS */

    uint32_t ckdiv = 0;
    uint32_t cldiv = (BOARD_MCK_HZ / (2u * hz)) - 4u;
    while (cldiv > 255u && ckdiv < 7u) { cldiv >>= 1; ckdiv++; }
    TWI2->CWGR = (ckdiv << 16) | ((cldiv & 0xFFu) << 8) | (cldiv & 0xFFu);
}

static bool twi_wait(uint32_t mask) {
    uint32_t timeout = 50000u;
    while (timeout--) {
        uint32_t sr = TWI2->SR;
        if (sr & (1u << 8)) return false; /* NACK */
        if (sr & mask) return true;
    }
    return false;
}

bool hal_twi2_write_reg(uint8_t addr7, uint8_t reg, uint8_t val) {
    TWI2->MMR = ((uint32_t)addr7 << 16) | (1u << 8); /* 1-byte IADR, write */
    TWI2->IADR = reg;
    TWI2->THR = val;
    if (!twi_wait(1u << 2)) return false; /* TXRDY */
    TWI2->CR = (1u << 1); /* STOP */
    return twi_wait(1u << 0); /* TXCOMP */
}

bool hal_twi2_read_reg(uint8_t addr7, uint8_t reg, uint8_t *out) {
    TWI2->MMR = ((uint32_t)addr7 << 16) | (1u << 12) | (1u << 8); /* MREAD | 1-byte IADR */
    TWI2->IADR = reg;
    TWI2->CR = (1u << 0) | (1u << 1); /* START | STOP (single byte read) */
    if (!twi_wait(1u << 1)) return false; /* RXRDY */
    *out = (uint8_t)(TWI2->RHR & 0xFFu);
    return twi_wait(1u << 0); /* TXCOMP */
}

/* LP5562 registers */
#define LP_ENABLE   0x00u   /* bit6 CHIP_EN */
#define LP_B_PWM    0x02u
#define LP_G_PWM    0x03u
#define LP_R_PWM    0x04u
#define LP_B_CUR    0x05u
#define LP_G_CUR    0x06u
#define LP_R_CUR    0x07u
#define LP_CONFIG   0x08u   /* [1:0] 01 = internal clock */
#define LP_RESET    0x0Du   /* write 0xFF */
#define LP_W_PWM    0x0Eu
#define LP_W_CUR    0x0Fu
#define LP_LED_MAP  0x70u   /* 0 = all outputs under I2C (direct PWM) control */
#define LP_CURRENT  51u     /* stock led_driver_current_* default 20 % of 255 -> 5.1 mA */

static bool g_led_ready;

bool hal_led_init(void) {
    g_led_ready = false;
    (void)hal_twi2_write_reg(I2C_ADDR_LP5562, LP_RESET, 0xFFu);   /* may NACK while resetting */
    hal_delay_ms(1u);
    if (!hal_twi2_write_reg(I2C_ADDR_LP5562, LP_ENABLE, 0x40u)) return false;
    hal_delay_ms(1u);                                              /* > 500 us start-up after CHIP_EN */
    bool ok = hal_twi2_write_reg(I2C_ADDR_LP5562, LP_CONFIG, 0x01u) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_LED_MAP, 0x00u) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_R_CUR, LP_CURRENT) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_G_CUR, LP_CURRENT) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_B_CUR, LP_CURRENT) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_W_CUR, LP_CURRENT) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_W_PWM, 0u);
    g_led_ready = ok;
    return ok;
}

bool hal_led_set(uint32_t rgb) {
    if (!g_led_ready && !hal_led_init()) return false;
    bool ok = hal_twi2_write_reg(I2C_ADDR_LP5562, LP_R_PWM, (uint8_t)(rgb >> 16)) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_G_PWM, (uint8_t)(rgb >> 8)) &&
              hal_twi2_write_reg(I2C_ADDR_LP5562, LP_B_PWM, (uint8_t)rgb);
    if (!ok) g_led_ready = false;   /* re-init next time (driver reset / bus glitch) */
    return ok;
}

void hal_led_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    (void)hal_led_set(((uint32_t)r << 16) | ((uint32_t)g << 8) | b);
}

bool hal_gauge_read_soc(uint8_t *pct) {
    uint8_t soc = 0u;
    if (!hal_twi2_read_reg(I2C_ADDR_BQ27520, 0x20u, &soc) || soc > 100u) return false;   /* StateOfCharge (stock bq27xxx table index 12) */
    *pct = soc;
    return true;
}

bool hal_charger_read_status(uint8_t *reg08) {
    return hal_twi2_read_reg(I2C_ADDR_BQ24297, 0x08u, reg08);
}

bool hal_gauge_read_mv(uint16_t *mv) {
    uint8_t lo = 0u, hi = 0u;
    if (!hal_twi2_read_reg(I2C_ADDR_BQ27520, 0x08u, &lo) || !hal_twi2_read_reg(I2C_ADDR_BQ27520, 0x09u, &hi)) return false;
    *mv = (uint16_t)(lo | ((uint16_t)hi << 8));
    return true;
}

static bool charger_update(uint8_t reg, uint8_t mask, uint8_t val) {
    uint8_t v;
    if (!hal_twi2_read_reg(I2C_ADDR_BQ24297, reg, &v)) return false;
    v = (uint8_t)((v & (uint8_t)~mask) | (val & mask));
    return hal_twi2_write_reg(I2C_ADDR_BQ24297, reg, v);
}

/* REG00 IINLIM codes: 100, 150, 500, 900, 1000, 1500, 2000, 3000 mA */
static uint8_t iinlim_code(uint16_t ma) {
    static const uint16_t t[8] = { 100, 150, 500, 900, 1000, 1500, 2000, 3000 };
    uint8_t c = 0u;
    for (uint8_t i = 0; i < 8u; i++) if (t[i] <= ma) c = i;
    return c;
}

static bool charger_apply(const hal_charge_config_t *cfg, uint16_t charge_ma) {
    bool ok = true;
    /* REG04: VREG = 3504 mV + 16 mV steps in [7:2]; [0] VRECHG (0 = 100 mV, 1 = 300 mV) */
    uint16_t v = cfg->voltage_mv;
    if (v >= 3504u && v <= 4400u) ok &= charger_update(0x04u, 0xFCu, (uint8_t)(((v - 3504u) / 16u) << 2));
    ok &= charger_update(0x04u, 0x01u, cfg->recharge_mv == 300u ? 1u : 0u);
    /* REG02: ICHG = 512 mA + 64 mA steps in [7:2] */
    uint16_t i = charge_ma < 512u ? 512u : (charge_ma > 3008u ? 3008u : charge_ma);
    ok &= charger_update(0x02u, 0xFDu, (uint8_t)(((i - 512u) / 64u) << 2));
    /* REG03: ITERM = 128 mA + 128 mA steps in [3:0] */
    uint16_t t = cfg->term_ma < 128u ? 128u : cfg->term_ma;
    ok &= charger_update(0x03u, 0x0Fu, (uint8_t)((t - 128u) / 128u));
    /* REG01: SYS_MIN = 3.0 V + [3:1] x 100 mV */
    uint16_t s = cfg->sys_min_mv;
    if (s >= 3000u && s <= 3700u) ok &= charger_update(0x01u, 0x0Eu, (uint8_t)(((s - 3000u) / 100u) << 1));
    return ok;
}

bool hal_charger_init(const hal_charge_config_t *cfg) {
    bool ok = charger_update(0x05u, 0x30u, 0x00u);        /* watchdog off while configuring */
    ok &= charger_update(0x05u, 0x30u, 0x10u);            /* watchdog 40 s, kicked by service */
    ok &= charger_update(0x01u, 0x40u, 0x40u);            /* WD timer reset */
    ok &= charger_update(0x00u, 0x80u, 0x00u);            /* leave HIZ */
    ok &= charger_apply(cfg, cfg->current_ma);
    return ok;
}

bool hal_charger_service(const hal_charge_config_t *cfg, uint8_t *reg08, uint8_t *reg09) {
    uint8_t st = 0u, flt = 0u, r0 = 0u;
    if (!hal_twi2_read_reg(I2C_ADDR_BQ24297, 0x08u, &st)) return false;
    (void)hal_twi2_read_reg(I2C_ADDR_BQ24297, 0x09u, &flt);
    if (flt & 0x80u) (void)hal_charger_init(cfg);         /* watchdog expired: registers were reset */
    (void)charger_update(0x01u, 0x40u, 0x40u);            /* kick the watchdog */
    uint8_t vbus = (uint8_t)(st >> 6);
    uint16_t want = 0u, ichg = cfg->current_ma;
    if (vbus == 1u || vbus == 3u) { want = 500u; ichg = cfg->current_usb_ma; }   /* USB host */
    else if (vbus == 2u)          { ichg = cfg->current_ac_ma; }               /* adapter: detected limit */
    if (want && hal_twi2_read_reg(I2C_ADDR_BQ24297, 0x00u, &r0) && (r0 & 0x07u) < iinlim_code(want)) {
        (void)charger_update(0x00u, 0x87u, iinlim_code(want));             /* also leaves HIZ */
    }
    static uint16_t last_ichg;
    if (ichg != last_ichg) { last_ichg = ichg; (void)charger_apply(cfg, ichg); }
    if (reg08) *reg08 = st;
    if (reg09) *reg09 = flt;
    return true;
}

bool hal_power_off(void) {
    hal_led_set(0u);
    if (!charger_update(0x05u, 0x30u, 0x00u)) return false;   /* WATCHDOG timer disabled */
    hal_delay_ms(250u);
    return charger_update(0x07u, 0x20u, 0x20u);                /* BATFET_DISABLE */
}

uint8_t hal_battery_read_pct(void) {
    uint8_t soc = 100u;
    return hal_gauge_read_soc(&soc) ? soc : 100u;
}
