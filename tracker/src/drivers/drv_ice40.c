#include "drivers.h"
#include "hal.h"
#include <string.h>

/* Verified Valve iCE40 SPI5 Register Map (from Watchman v3 fpga_driver.c / fpga_task.c) */
#define FPGA_REG_VERSION       0x10u
#define FPGA_REG_PROTOCOL      0x11u
#define FPGA_REG_CAPABILITIES  0x12u  /* bit 3 = demod support available */
#define FPGA_REG_STATUS        0x13u
#define FPGA_REG_VARIANT       0x18u
#define FPGA_REG_FIFO_STATUS   0x22u
#define FPGA_REG_DEMOD_FIFO    0x38u  /* 6 x uint16 (12 bytes) per LH2 demod event */
#define FPGA_REG_GPIO_IN       0x50u
#define FPGA_REG_GPIO_OUT      0x51u

static bool g_cdone = false;

static void ice40_stream_cb(const uint8_t *chunk, size_t len, void *ctx) {
    (void)ctx;
    hal_spi_tx_raw(SPI5, chunk, len);
    hal_wdt_feed();
}

static bool ice40_load_bitstream(void) {
    uint32_t img_addr = FLASH_ICE40_IMG_ADDR;
    uint32_t img_len  = FLASH_ICE40_IMG_MAX;
    watchman_part_t part;
    if (hal_flash_find_partition("ice40_image", &part) && part.addr >= FLASH_BASE_ADDR) {
        img_addr = part.addr;
        img_len  = (part.used_len > 0u && part.used_len <= part.max_len) ? part.used_len : part.max_len;
    }

    const uint8_t *img = (const uint8_t *)img_addr;
    bool is_zlib = (img[0] == 0x78u);

    /* Power on FPGA core & put iCE40 into SPI slave config mode */
    hal_pio_write(PIN_FPGA_CORE_PWR_EN, true);
    hal_delay_ms(5);
    hal_pio_write(PIN_FPGA_RESET, false);
    hal_pio_write(PIN_ICE40_CRESET, false);
    hal_pio_write(PIN_FPGA_NCS, false); /* SS low during CRESET rising -> SPI slave config */
    hal_delay_us(500);
    hal_pio_write(PIN_ICE40_CRESET, true);
    hal_delay_ms(2); /* >= 1.2 ms internal CRAM clear time */

    /* Send 8 dummy clocks with CS high per Lattice TN1248, then CS low for bitstream */
    uint8_t dummy = 0x00u;
    hal_pio_write(PIN_FPGA_NCS, true);
    hal_spi_tx_raw(SPI5, &dummy, 1u);
    hal_pio_write(PIN_FPGA_NCS, false);

    bool ok = true;
    if (is_zlib) {
        size_t total = 0;
        ok = lr_zlib_inflate_stream(img, img_len, ice40_stream_cb, NULL, &total);
    } else {
        /* Raw uncompressed iCE40HX8K bitstream (~135 KB) */
        hal_spi_tx_raw(SPI5, img, img_len);
    }

    /* Release CS and send >= 100 trailing clocks so CDONE asserts and user I/O wakes */
    hal_pio_write(PIN_FPGA_NCS, true);
    uint8_t trail[20];
    memset(trail, 0, sizeof(trail));
    hal_spi_tx_raw(SPI5, trail, sizeof(trail));

    hal_delay_ms(2);
    bool cdone = false;
    for (int i = 0; i < 20 && !cdone; i++) { cdone = hal_pio_read(PIN_ICE40_CDONE); if (!cdone) hal_delay_ms(1); }
    g_cdone = cdone;
    hal_pio_write(PIN_FPGA_RESET, true);
    hal_delay_ms(2);
    return ok && cdone;
}

bool ice40_read_reg(uint8_t reg, uint16_t *words, size_t nwords) {
    if (!words || nwords == 0u || nwords > 64u) return false;
    uint8_t tx[2 + 128];
    uint8_t rx[2 + 128];
    size_t total = 2u + nwords * 2u;
    memset(tx, 0, total);
    tx[0] = (uint8_t)(reg | 0x80u); /* bit 7 = read (verified @ 0x0042ac44) */
    tx[1] = 0x00u;                  /* 1 dummy byte */
    hal_spi_transfer(SPI5, PIN_FPGA_NCS, tx, rx, total);
    for (size_t i = 0; i < nwords; i++) {
        /* Big-endian 16-bit swap (verified @ 0x0042ac7c) */
        words[i] = ((uint16_t)rx[2u + 2u * i] << 8) | (uint16_t)rx[3u + 2u * i];
    }
    return true;
}

bool ice40_write_regs(uint8_t reg, const uint16_t *words, size_t nwords) {
    if (!words || nwords == 0u || nwords > 16u) return false;
    uint8_t tx[2 + 32];
    tx[0] = (uint8_t)(reg & 0x7Fu);
    tx[1] = 0x00u;
    for (size_t i = 0; i < nwords; i++) { tx[2 + 2 * i] = (uint8_t)(words[i] >> 8); tx[3 + 2 * i] = (uint8_t)words[i]; }
    hal_spi_transfer(SPI5, PIN_FPGA_NCS, tx, NULL, 2u + 2u * nwords);
    return true;
}

bool ice40_write_reg(uint8_t reg, uint16_t val) {
    uint8_t tx[4];
    tx[0] = (uint8_t)(reg & 0x7Fu);
    tx[1] = 0x00u;
    tx[2] = (uint8_t)(val >> 8);
    tx[3] = (uint8_t)(val & 0xFFu);
    hal_spi_transfer(SPI5, PIN_FPGA_NCS, tx, NULL, sizeof(tx));
    return true;
}

bool ice40_init(ice40_state_t *st) {
    memset(st, 0, sizeof(*st));

    /* Configure SPI5 pins & FPGA control pins */
    hal_pio_set_periph(PIN_SPI5_MISO, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI5_MOSI, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI5_SCLK, PIO_PERIPH_A);
    hal_pio_set_output(PIN_FPGA_NCS, true);
    hal_pio_set_output(PIN_FPGA_CORE_PWR_EN, false);
    hal_pio_set_output(PIN_FPGA_RESET, false);
    hal_pio_set_output(PIN_ICE40_CRESET, false);
    hal_pio_set_input(PIN_ICE40_CDONE, false);
    hal_pio_set_input(PIN_FPGA_DREADY, false);
    hal_pio_set_input(PIN_FPGA_DEMOD_RDY, false);

    hal_spi_init(SPI5, FLEXCOM5_BASE, ID_FLEXCOM5, BOARD_FPGA_SPI_HZ, 0u);

    st->configured = ice40_load_bitstream();
    st->cdone = g_cdone;
    if (!st->configured) return false;

    uint16_t ver = 0, proto = 0, cap = 0;
    if (ice40_read_reg(FPGA_REG_VERSION, &ver, 1u))       st->version = ver;
    if (ice40_read_reg(FPGA_REG_PROTOCOL, &proto, 1u))    st->protocol = (uint8_t)(proto & 0xFFu);
    if (ice40_read_reg(FPGA_REG_CAPABILITIES, &cap, 1u))  st->demod_supported = ((cap >> 3) & 1u) != 0u;
    return true;
}

/*
 * Pulse FIFO ("payload flags" protocol 3, stock parser @ 0x419c68). The FIFO is read with a
 * command-less burst clocked by 0xFF dummies (= read of the FIFO port) while the fpga_data ready
 * line (PB9) is high. Records are 10 bytes = 5 x u16 big-endian:
 *   h0: bit15 = no-data flag, bit14 = levels[31:16] follow, bit13 = levels[15:0] follow,
 *       bit12 = extra word follows, bits11..0 = timestamp[27:16]
 *   h1: timestamp[15:0]   (28-bit 48 MHz FPGA clock)
 *   then optional levels hi, levels lo, extra.
 * A record with data is a snapshot of all 32 sensor lines; edges are found by comparing
 * snapshots, and rising/falling pairs become pulses.
 */
#define ICE40_REC_BYTES   10u
#define ICE40_REC_BATCH   6u

static uint32_t g_levels = 0u;
static bool     g_levels_init = false;
static uint32_t g_rise_t[32];
static uint32_t g_rise_valid = 0u;
uint32_t g_ice40_records = 0u, g_ice40_edges = 0u, g_ice40_overlong = 0u;

int ice40_poll_pulses(ice40_state_t *st, ice40_pulse_t *out, int max_out) {
    if (!st->configured || max_out <= 0 || !hal_pio_read(PIN_FPGA_DREADY)) return 0;
    int count = 0;
    for (int round = 0; round < 4 && count < max_out && hal_pio_read(PIN_FPGA_DREADY); round++) {
        uint8_t tx[ICE40_REC_BYTES * ICE40_REC_BATCH], rx[ICE40_REC_BYTES * ICE40_REC_BATCH];
        memset(tx, 0xFF, sizeof(tx));
        hal_spi_transfer(SPI5, PIN_FPGA_NCS, tx, rx, sizeof(rx));
        bool any = false;
        for (uint32_t r = 0; r < ICE40_REC_BATCH; r++) {
            const uint8_t *p = &rx[r * ICE40_REC_BYTES];
            uint16_t h[5];
            for (int k = 0; k < 5; k++) h[k] = (uint16_t)((uint16_t)p[2 * k] << 8 | p[2 * k + 1]);
            uint32_t ts = ((uint32_t)(h[0] & 0x0FFFu) << 16) | h[1];
            bool nodata = (h[0] & 0x8000u) != 0u;
            uint32_t lv = g_levels, mask = 0u;
            int idx = 2;
            if (h[0] & 0x4000u) { lv = (lv & 0x0000FFFFu) | ((uint32_t)h[idx++] << 16); mask |= 0xFFFF0000u; }
            if (h[0] & 0x2000u) { lv = (lv & 0xFFFF0000u) | h[idx++]; mask |= 0x0000FFFFu; }
            if (nodata || mask == 0u) continue;
            g_ice40_records++;
            any = true;
            if (!g_levels_init) { g_levels = lv; g_levels_init = true; continue; }
            uint32_t changed = (lv ^ g_levels) & mask;
            g_levels = lv;
            uint32_t rise = changed & lv, fall = changed & ~lv;
            while (rise) {
                int i = __builtin_ctz(rise); rise &= rise - 1u;
                g_rise_t[i] = ts; g_rise_valid |= 1u << i; g_ice40_edges++;
            }
            while (fall) {
                int i = __builtin_ctz(fall); fall &= fall - 1u;
                g_ice40_edges++;
                if (!(g_rise_valid & (1u << i))) continue;
                g_rise_valid &= ~(1u << i);
                uint32_t w = (ts - g_rise_t[i]) & 0x0FFFFFFFu;
                if (w > 0xFFFFu) { g_ice40_overlong++; continue; }
                if (count < max_out) {
                    out[count].port        = (uint8_t)i;
                    out[count].width_ticks = (uint16_t)w;
                    out[count].ts24        = g_rise_t[i] & 0x00FFFFFFu;
                    count++;
                    st->pulse_packets++;
                }
            }
        }
        if (!any) break;
    }
    return count;
}

/* Optical front-end setup, mirroring the stock FPGA driver (fpga_driver @ 0x42d760 and the
 * lighthouse edge processor config @ 0x42f378) for the Tracker 3.0 TS4231 sensors (variant 6). */
void ice40_configure_optical(ice40_state_t *st, uint16_t bwd_config) {
    if (!st->configured) return;
    uint16_t v = 0;
    (void)ice40_read_reg(0x22u, &v, 1u);
    v = (uint16_t)((v & 0xFEF0u) | 0x000Fu);           /* channel enables, run bit (8) still clear */
    (void)ice40_write_reg(0x22u, v);
    uint16_t sens = 0;
    (void)ice40_read_reg(0x23u, &sens, 1u);
    /* keep bits 0-2,4-7,10; edge_is_end (3) = 0, active_high (8) = 0, bit9 = 0,
     * variant 6 (TS4231) -> bit11, bit13 = LH2 BMC demodulator enable (stock runs 0x2C00;
     * without it reg 0x38 stays empty and PA26 never rises), bits 12,14,15 = 0 */
    sens = (uint16_t)((sens & 0x04F7u) | 0x2800u);
    (void)ice40_write_reg(0x23u, sens);
    (void)ice40_write_reg(0x24u, 0x0000u);              /* sensor_pulse_off_beg | end << 8 */
    (void)ice40_write_reg(0x21u, 0xFFFFu);              /* sensor_enable[15:0] */
    (void)ice40_write_reg(0x20u, 0xFFFFu);              /* sensor_enable[31:16] */
    (void)ice40_write_reg(0x2Cu, 0x0000u);              /* sensor_env_on_pin_a */
    (void)ice40_write_reg(0x2Bu, 0x0000u);
    (void)ice40_write_reg(0x2Au, bwd_config);           /* TS4231 configuration word */
    /* FPGA GPIO3 = stock board pin 0x84 (logical pin 16, flags 0x0A): output, driven low at
     * init (sub_417354 -> sub_4310DC). The status LED stays dark while this pin floats high.
     * Level register 0x35, direction register 0x33 (stock runs 0x33 = 0x0008). */
    (void)ice40_read_reg(0x35u, &v, 1u);
    (void)ice40_write_reg(0x35u, (uint16_t)(v & ~0x0008u));
    (void)ice40_read_reg(0x33u, &v, 1u);
    (void)ice40_write_reg(0x33u, (uint16_t)(v | 0x0008u));
    /* resume (fpga_task @ 0x419d1c): set the run bit */
    (void)ice40_read_reg(0x22u, &v, 1u);
    (void)ice40_write_reg(0x22u, (uint16_t)(v | 0x0100u));
    g_levels_init = false;
    g_rise_valid = 0u;
}

/* Demod ready gate: 0xFF = no pin, poll the FIFO register directly and rely on the valid
 * mask (0 = empty slot). Any other value is an IOPORT pin number that must be high. */
uint8_t g_ice40_demod_gate = 0xFFu;
uint32_t g_ice40_demod_reads = 0u, g_ice40_demod_empty = 0u, g_ice40_demod_dead = 0u;

int ice40_poll_demod(ice40_state_t *st, ice40_demod_t *out, int max_out) {
    if (!st->configured || !st->demod_supported || max_out <= 0) return 0;
    if (g_ice40_demod_gate != 0xFFu && !hal_pio_read(g_ice40_demod_gate)) return 0;

    /* Record layout (stock fpga_task @ 0x419de4, 6 x u16 big-endian per record):
     *   w0 = (u16[0] << 16) | u16[1]: [23:0]=ts24, [28:24]=port, [29]=half_clock
     *   w1 = (u16[2] << 16) | u16[3]: 32-bit demodulated LFSR bits
     *   w2 = (u16[4] << 16) | u16[5]: 32-bit valid mask (0 = empty) */
    int count = 0;
    for (int round = 0; round < 4 && count < max_out; round++) {
        int batch = max_out - count;
        if (batch > 4) batch = 4;
        uint16_t words[24];
        if (!ice40_read_reg(FPGA_REG_DEMOD_FIFO, words, (size_t)(batch * 6))) break;
        g_ice40_demod_reads++;
        int got = 0;
        for (int i = 0; i < batch; i++) {
            const uint16_t *w = &words[i * 6];
            if (w[0] == 0xDEADu && w[4] == 0xDEADu) { g_ice40_demod_dead++; continue; }
            if (w[0] == 0xFFFFu && w[1] == 0xFFFFu && w[4] == 0xFFFFu) { g_ice40_demod_dead++; continue; } /* FPGA not answering */
            uint32_t w2 = ((uint32_t)w[4] << 16) | (uint32_t)w[5];
            if (w2 == 0u) continue;
            uint32_t w0 = ((uint32_t)w[0] << 16) | (uint32_t)w[1];
            uint32_t w1 = ((uint32_t)w[2] << 16) | (uint32_t)w[3];
            out[count].port       = (uint8_t)((w0 >> 24) & 0x1Fu);
            out[count].half_clock = (uint8_t)((w0 >> 29) & 1u);
            out[count].ts24       = w0 & 0x00FFFFFFu;
            out[count].lfsr_bits  = w1;
            out[count].valid_mask = w2;
            count++;
            got++;
            st->demod_packets++;
        }
        if (got == 0) { g_ice40_demod_empty++; break; }
        if (got < batch) break;
    }
    return count;
}
