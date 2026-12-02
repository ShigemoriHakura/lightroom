#include "hal.h"
#include "drivers.h"
#include "lr_engine.h"
#include "timebase.h"
#include "led_policy.h"
#include <string.h>
#include <math.h>

/*
 * Lightroom Tracker 3.0 application (Watchman v3 / ATSAMG55, loaded by the stock bootloader).
 *
 * Data path:  iCE40 (LH1 pulses / LH2 demod) + IMU  ->  common 48 MHz timeline  ->  lr_engine
 *             (OOTX, base calibration, pose bootstrap, 6DOF EKF)  ->  USB HID 0x2A / 0x2B
 *             plus the original Watchman raw reports 0x20 / 0x25 / 0x27 (output mode DUAL/RAW).
 *
 * Supervision: hardware watchdog (fed only from this loop), crash-loop guard -> bootloader,
 * bootloader entry via Feature 0xFF 0x90 / 0x8E, Feature 0x1A cmd 0xFE, or a 3 s button hold.
 */

#define APP_WDT_TIMEOUT_MS    3000u
#define APP_HEALTHY_AFTER_MS  10000u
#define APP_POSE_PERIOD_MS    5u     /* 200 Hz 6DOF output */
#define APP_BASE_PERIOD_MS    500u
#define APP_STATUS_PERIOD_MS  500u
#define APP_POWER_POLL_MS     1000u
#define APP_LED_PERIOD_MS     20u
#define APP_BUTTON_BL_MS      3000u   /* hold: power off on battery, bootloader on VBUS */
#define STATUS_LAYOUT_VERSION 1u

extern uint8_t  g_ice40_demod_gate;
extern uint32_t g_ice40_demod_reads, g_ice40_demod_empty, g_ice40_demod_dead;

static uint16_t          g_acc_counts_per_g = 0u;
static lr_engine_t       g_engine;
static ice40_state_t     g_fpga;
static imu_state_t       g_imu;
static radio_spi_state_t g_radio;
static lr_diag_t         g_diag;
static timebase_t        g_tb;
static uint32_t          g_acq_overflow;   /* ring entries dropped (process stage behind) */
static uint32_t          g_demod_no_env;   /* LH2 demod records without a matching envelope */
static uint32_t          g_env_wide;       /* ... whose envelope was too wide to time the sweep */

static watchman_imu_report_t g_imu_rep;
static watchman_lh1_report_t g_lh1_rep;
static uint8_t               g_lh1_rep_idx = 0;
static watchman_lh2_report_t g_lh2_rep;
static uint8_t               g_lh2_rep_idx = 0;

/* Run-time statistics exported through Feature 0x1E */
static struct {
    uint8_t  conf_ok;
    uint8_t  boot_stage;
    uint16_t loop_max_us;        /* worst main-loop iteration in the last window */
    uint16_t loop_max_us_win;
    uint16_t engine_max_us;      /* worst single engine call (solver work) in the last window */
    uint16_t engine_max_us_win;
    uint16_t imu_rate_hz;
    uint32_t imu_count_win;
    uint32_t usb_drops;
    uint32_t base_saves;
    uint8_t  base_save_ok;
    uint32_t base_autosaves;
    uint32_t base_save_ms;     /* duration of the last flash save (interrupts are off) */
    uint32_t base_last_save_ms;
    uint8_t  battery_pct;
    uint8_t  charger_reg08;
    uint8_t  charger_reg09;
    uint16_t battery_mv;
    uint32_t power_off_tries;
} g_stat;

static inline double tl_sec(uint64_t t48) { return (double)t48 / (double)WATCHMAN_TICK_HZ; }

static inline uint16_t us_since(uint64_t t0) {
    uint64_t d = (hal_ticks48() - t0) / 48u;
    return (d > 0xFFFFu) ? 0xFFFFu : (uint16_t)d;
}

/* Slow-call profile per engine entry point (0 IMU, 1 LH1 pulse, 2 LH2 demod): worst call in
 * ms and number of calls over 5 ms since boot. Read with debug command 0x19. */
static uint16_t g_slow_max_ms[3], g_slow_count[3];
static uint32_t g_cost_us[3], g_cost_n[3];      /* total engine time / calls per input kind */

static void note_engine_time(uint64_t t0, int kind) {
    uint64_t d = (hal_ticks48() - t0) / 48u;
    uint16_t us = (d > 0xFFFFu) ? 0xFFFFu : (uint16_t)d;
    if (us > g_stat.engine_max_us_win) g_stat.engine_max_us_win = us;
    uint32_t ms = (uint32_t)(d / 1000u);
    if (ms > g_slow_max_ms[kind]) g_slow_max_ms[kind] = (uint16_t)(ms > 0xFFFFu ? 0xFFFFu : ms);
    if (d > 5000u && g_slow_count[kind] < 0xFFFFu) g_slow_count[kind]++;
    g_cost_us[kind] += (uint32_t)d;
    g_cost_n[kind]++;
}

static void send_ep(uint8_t ep, const void *rep, uint16_t len, uint32_t *counter) {
    if (usb_hid_send_ep(ep, rep, len)) { if (counter) (*counter)++; }
    else if (usb_hid_configured()) g_stat.usb_drops++;
}

static void flush_watchman_lh1(void) {
    if (g_lh1_rep_idx == 0u) return;
    while (g_lh1_rep_idx < 9u) {
        g_lh1_rep.pulses[g_lh1_rep_idx].sensor_id = 0xFFu;
        g_lh1_rep.pulses[g_lh1_rep_idx].length_ticks = 0u;
        g_lh1_rep.pulses[g_lh1_rep_idx].timestamp_48mhz = 0u;
        g_lh1_rep_idx++;
    }
    g_lh1_rep.report_id = WATCHMAN_IN_LH1_PULSE;
    send_ep(2u, &g_lh1_rep, sizeof(g_lh1_rep), &g_diag.ep2_tx_cnt);
    g_lh1_rep_idx = 0u;
}

static void flush_watchman_lh2(void) {
    if (g_lh2_rep_idx == 0u) return;
    while (g_lh2_rep_idx < 4u) {
        memset(&g_lh2_rep.recs[g_lh2_rep_idx], 0, sizeof(g_lh2_rep.recs[0]));
        g_lh2_rep.recs[g_lh2_rep_idx].sensor_id = 0xFFu;
        g_lh2_rep_idx++;
    }
    g_lh2_rep.report_id = WATCHMAN_IN_LH2_DEMOD;
    send_ep(2u, &g_lh2_rep, sizeof(g_lh2_rep), &g_diag.ep2_tx_cnt);
    g_lh2_rep_idx = 0u;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

/* Feature 0x1E layout v1 (report byte offsets):
 *   1 layout   2 reset type (0 power-on,1 backup,2 WDT,3 software,4 NRST)   3 crash count
 *   4 boot flags (bit0 previous run faulted)   5 WDT flags (bit0 ours, bit1 enabled, bit2 locked by BL)
 *   6-7 WDT timeout ms   8-11 WDT_MR   12-15 last fault PC   16-19 last fault CFSR   20-23 last fault LR
 *   24 boot stage   25 conf ok   26 sensors   27 IMU type   28 IMU WHO_AM_I   29 FPGA flags (bit0 configured,
 *      bit1 CDONE, bit2 demod)   30-31 FPGA version   32-35 uptime ms   36-39 IMU samples
 *   40-43 LH1 pulses   44-47 LH2 demod records   48-51 LH1 angles   52-55 LH2 angles
 *   56-57 loop max us   58-59 engine max us   60-61 IMU rate Hz   62 calibrated bases
 *   63 bit0 EKF tracking, bit1 IMU ok, bit2 base save ok, bits4-5 output mode */
void usb_hid_fill_status(uint8_t rep[64]) {
    rep[1] = STATUS_LAYOUT_VERSION;
    rep[2] = g_sys.reset_type;
    rep[3] = g_sys.crash_count;
    rep[4] = g_sys.boot_flags;
    rep[5] = g_sys.wdt_flags;
    put16(&rep[6], g_sys.wdt_timeout_ms);
    put32(&rep[8], g_sys.wdt_mr);
    put32(&rep[12], g_sys.last_fault_pc);
    put32(&rep[16], g_sys.last_fault_cfsr);
    put32(&rep[20], g_sys.last_fault_lr);
    rep[24] = g_stat.boot_stage;
    rep[25] = g_stat.conf_ok;
    rep[26] = g_engine.dev.num_sensors;
    rep[27] = (uint8_t)g_imu.type;
    rep[28] = g_imu.who_am_i;
    rep[29] = (uint8_t)((g_fpga.configured ? 1u : 0u) | (g_fpga.cdone ? 2u : 0u) | (g_fpga.demod_supported ? 4u : 0u));
    put16(&rep[30], g_fpga.version);
    put32(&rep[32], hal_millis());
    put32(&rep[36], g_imu.sample_count);
    put32(&rep[40], g_fpga.pulse_packets);
    put32(&rep[44], g_fpga.demod_packets);
    put32(&rep[48], g_engine.total_lh1_angles);
    put32(&rep[52], g_engine.total_lh2_angles);
    put16(&rep[56], g_stat.loop_max_us);
    put16(&rep[58], g_stat.engine_max_us);
    put16(&rep[60], g_stat.imu_rate_hz);
    rep[62] = lr_engine_calibrated_base_count(&g_engine);
    rep[63] = (uint8_t)((g_engine.ekf.initialized ? 1u : 0u) | (g_imu.ok ? 2u : 0u) |
                        (g_stat.base_save_ok ? 4u : 0u) | (((uint8_t)g_engine.output_mode & 3u) << 4));
}

/* Pin activity monitor (Feature 0x1F): edges per PA0..31 / PB0..15 in the last window,
 * used to find FPGA ready lines and other active signals.
 *   1 layout(1)  2-5 PIOA level  6-9 PIOB level  10-41 PA edges (u8, saturating)
 *   42-57 PB0..15 edges  58-59 FPGA GPIO input (reg 0x34)  60-61 accel counts per g (0 = not yet
 *   calibrated)  62-63 loop samples/64 per window */
static uint8_t  g_pin_edges[48], g_pin_edges_win[48];
static uint32_t g_pin_prev_a, g_pin_prev_b, g_pin_samples, g_pin_samples_win;
static uint16_t g_fpga_gpio_in;

static void pin_monitor_sample(void) {
    uint32_t a = PIOA->PDSR, b = PIOB->PDSR & 0xFFFFu;
    uint32_t ca = a ^ g_pin_prev_a, cb = b ^ g_pin_prev_b;
    g_pin_prev_a = a; g_pin_prev_b = b;
    while (ca) { int i = __builtin_ctz(ca); ca &= ca - 1u; if (g_pin_edges_win[i] < 255u) g_pin_edges_win[i]++; }
    while (cb) { int i = __builtin_ctz(cb); cb &= cb - 1u; if (g_pin_edges_win[32 + i] < 255u) g_pin_edges_win[32 + i]++; }
    g_pin_samples_win++;
}

static void pin_monitor_roll(void) {
    memcpy(g_pin_edges, g_pin_edges_win, sizeof(g_pin_edges));
    memset(g_pin_edges_win, 0, sizeof(g_pin_edges_win));
    g_pin_samples = g_pin_samples_win; g_pin_samples_win = 0u;
    if (g_fpga.configured) { uint16_t v = 0; if (ice40_read_reg(0x34u, &v, 1u)) g_fpga_gpio_in = v; }
}

void usb_hid_fill_pins(uint8_t rep[64]) {
    rep[1] = 1u;
    put32(&rep[2], g_pin_prev_a);
    put32(&rep[6], g_pin_prev_b);
    memcpy(&rep[10], g_pin_edges, 48u);
    put16(&rep[58], g_fpga_gpio_in);
    put16(&rep[60], g_acc_counts_per_g);
    put16(&rep[62], (uint16_t)(g_pin_samples / 64u));
}

/* Debug commands via Feature 0x1A (byte1 = cmd, byte2 = p0, bytes 3..4 = value LE):
 *   0x10 p0: demod gate pin (0xFF = poll FIFO without a ready pin)
 *   0x11 p0 = reg, value: write FPGA register
 *   0x12 p0 = first reg: dump 29 FPGA registers into Feature 0x1D
 *   0x13 p0 = first reg: same from the boot snapshot (last word = snapshot state)
 *   0x14 p0 = reg: one 28-word burst read    0x15 p0 = reg: 29 single reads of the same reg
 *   0x1E: hang the main loop (watchdog test)  0x1F: provoke a bus fault (fault handler test)
 * FPGA access runs in the main loop (never from the USB ISR). */
static volatile uint8_t  g_dbg_cmd = 0u, g_dbg_reg = 0u;
static volatile uint16_t g_dbg_val = 0u;
static uint8_t  g_dbg_dump_base = 0x10u;
static uint16_t g_dbg_dump[29];
static uint32_t g_dbg_seq = 0u;

void app_debug_command(uint8_t cmd, uint8_t p0, uint16_t val) {
    if (cmd == 0x10u) { g_ice40_demod_gate = p0; return; }
    if (g_dbg_cmd != 0u) return;     /* previous command still pending */
    g_dbg_reg = p0;
    g_dbg_val = val;
    g_dbg_cmd = cmd;
}

/* FPGA register snapshot taken at boot before the bitstream is reloaded: if the previous
 * firmware left the FPGA powered and configured, this shows its register setup. */
static uint16_t g_boot_fpga[64];
static uint8_t  g_boot_fpga_valid = 0u;

static void snapshot_boot_fpga(void) {
    hal_pio_set_periph(PIN_SPI5_MISO, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI5_MOSI, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI5_SCLK, PIO_PERIPH_A);
    hal_pio_set_output(PIN_FPGA_NCS, true);
    hal_pio_set_input(PIN_ICE40_CDONE, false);
    hal_delay_us(50u);
    g_boot_fpga_valid = hal_pio_read(PIN_ICE40_CDONE) ? 1u : 0u;
    if (!g_boot_fpga_valid) return;
    hal_spi_init(SPI5, FLEXCOM5_BASE, ID_FLEXCOM5, 1000000u, 0u);
    for (uint8_t i = 0; i < 64u; i++) (void)ice40_read_reg((uint8_t)(0x10u + i), &g_boot_fpga[i], 1u);
    if (g_boot_fpga[0] == 0u || g_boot_fpga[0] == 0xFFFFu) g_boot_fpga_valid = 2u; /* CDONE but no answer */
}

/* Angle jitter statistics (debug commands 0x1B reset / 0x1C read): Welford mean / variance per
 * (sensor, plane) of one base channel, to judge the optical measurement with the tracker still. */
static struct { uint32_t n; double mean, m2, width; } g_ang[LR_MAX_SENSORS][2];
static uint8_t  g_ang_channel = 0xFFu;
static uint16_t g_cur_env_width;     /* envelope width of the demod record being processed */

static void angle_stats_hook(void *ctx, const lr_angle_obs_t *o) {
    (void)ctx;
    if (g_ang_channel == 0xFFu) g_ang_channel = o->channel;
    if (o->channel != g_ang_channel) return;
    typeof(g_ang[0][0]) *a = &g_ang[o->sensor][o->axis & 1u];
    a->n++;
    double d = (double)o->angle - a->mean;
    a->mean += d / (double)a->n;
    a->m2 += d * ((double)o->angle - a->mean);
    a->width += ((double)g_cur_env_width - a->width) / (double)a->n;
}

static void debug_service(void) {
    uint8_t cmd = g_dbg_cmd;
    if (cmd == 0u) return;
    if (cmd == 0x1Eu) { for (;;) {} }                          /* test: hang -> watchdog reset */
    if (cmd == 0x1Fu) { *(volatile uint32_t *)0xFFFFFFF0u = 0u; } /* test: bus fault -> fault record */
    if (cmd >= 0x20u && cmd <= 0x22u) {  /* TWI2 (charger / gauge / LED): 0x20 scan, 0x21 read 16 regs
                                            of addr p0 from reg val, 0x22 write val>>8 to reg val&0xFF */
        memset(g_dbg_dump, 0, sizeof(g_dbg_dump));
        if (cmd == 0x20u) {
            for (uint8_t a = 0x08u; a < 0x78u; a++) {
                uint8_t v;
                if (hal_twi2_read_reg(a, 0x00u, &v)) g_dbg_dump[a >> 4] |= (uint16_t)(1u << (a & 15u));
            }
        } else if (cmd == 0x21u) {
            for (int i = 0; i < 16; i++) {
                uint8_t v = 0u;
                bool ok = hal_twi2_read_reg(g_dbg_reg, (uint8_t)(g_dbg_val + i), &v);
                g_dbg_dump[i] = (uint16_t)(v | (ok ? 0x100u : 0u));
            }
        } else {
            g_dbg_dump[0] = hal_twi2_write_reg(g_dbg_reg, (uint8_t)(g_dbg_val & 0xFFu), (uint8_t)(g_dbg_val >> 8)) ? 1u : 0u;
        }
        g_dbg_dump_base = cmd;
        g_dbg_seq++;
        g_dbg_cmd = 0u;
        return;
    }
    if (cmd == 0x1Bu) {                 /* reset angle statistics; p0 = channel (0xFF = first seen) */
        memset(g_ang, 0, sizeof(g_ang));
        g_ang_channel = g_dbg_reg;
        g_dbg_cmd = 0u;
        return;
    }
    if (cmd == 0x1Cu && g_dbg_reg != 0u) {  /* angle means, page p0 >= 1: 7 entries of
                                         * [sensor << 8 | plane] [mean f32] [width f32 ticks] */
        g_dbg_dump_base = 0x1Cu;
        memset(g_dbg_dump, 0xFF, sizeof(g_dbg_dump));
        int idx = 0, first = (g_dbg_reg - 1) * 5, out = 0;
        for (int i = 0; i < (int)LR_MAX_SENSORS && out < 5; i++) {
            for (int k = 0; k < 2 && out < 5; k++) {
                if (g_ang[i][k].n < 10u) continue;
                if (idx++ < first) continue;
                float m = (float)g_ang[i][k].mean, w = (float)g_ang[i][k].width;
                uint32_t mu, wu;
                memcpy(&mu, &m, 4); memcpy(&wu, &w, 4);
                uint16_t *e = &g_dbg_dump[out * 5];
                e[0] = (uint16_t)((i << 8) | k);
                e[1] = (uint16_t)mu; e[2] = (uint16_t)(mu >> 16);
                e[3] = (uint16_t)wu; e[4] = (uint16_t)(wu >> 16);
                out++;
            }
        }
        g_dbg_seq++;
        g_dbg_cmd = 0u;
        return;
    }
    if (cmd == 0x1Du) {                 /* OOTX calibration of LH2 channel p0 (0-based): 14 x f32
                                         * (phase, tilt, curve, gib_phase, gib_mag, ogee_phase, ogee_mag) x 2 */
        const lr_base_cal_t *c = &g_engine.stations[g_dbg_reg % LR_MAX_BASES].cal;
        g_dbg_dump_base = 0x1Du;
        for (int a = 0; a < 2; a++) {
            const float f[7] = { c->axis[a].phase, c->axis[a].tilt, c->axis[a].curve, c->axis[a].gib_phase,
                                 c->axis[a].gib_mag, c->axis[a].ogee_phase, c->axis[a].ogee_mag };
            for (int j = 0; j < 7; j++) {
                uint32_t u; memcpy(&u, &f[j], 4);
                g_dbg_dump[2 * (7 * a + j)] = (uint16_t)u;
                g_dbg_dump[2 * (7 * a + j) + 1] = (uint16_t)(u >> 16);
            }
        }
        g_dbg_seq++;
        g_dbg_cmd = 0u;
        return;
    }
    if (cmd == 0x1Cu) {                 /* angle statistics: [0] channel [1] pairs [2] median std urad
                                         * [3..28] (sensor << 9 | plane << 8 | min(std/10urad,255)) */
        uint16_t sd[2 * LR_MAX_SENSORS];
        int np = 0;
        g_dbg_dump_base = 0x1Cu;
        memset(g_dbg_dump, 0, sizeof(g_dbg_dump));
        for (int i = 0; i < (int)LR_MAX_SENSORS; i++) {
            for (int k = 0; k < 2; k++) {
                if (g_ang[i][k].n < 10u) continue;
                double v = sqrt(g_ang[i][k].m2 / (double)(g_ang[i][k].n - 1u)) * 1e6;
                uint16_t u = (uint16_t)(v > 65535.0 ? 65535.0 : v);
                if (np < 26) {
                    uint16_t q = (uint16_t)((u / 10u) > 255u ? 255u : (u / 10u));
                    g_dbg_dump[3 + np] = (uint16_t)((i << 9) | (k << 8) | q);
                }
                sd[np++] = u;
            }
        }
        for (int i = 1; i < np; i++) { uint16_t x = sd[i]; int j = i - 1; while (j >= 0 && sd[j] > x) { sd[j + 1] = sd[j]; j--; } sd[j + 1] = x; }
        g_dbg_dump[0] = g_ang_channel;
        g_dbg_dump[1] = (uint16_t)np;
        g_dbg_dump[2] = np ? sd[np / 2] : 0u;
        g_dbg_seq++;
        g_dbg_cmd = 0u;
        return;
    }
    if (cmd == 0x1Au) {                 /* station table: per slot state | ootx% << 8; [18] base solves */
        g_dbg_dump_base = 0x1Au;
        for (int i = 0; i < (int)LR_MAX_BASES; i++) {
            const lr_base_station_t *st = &g_engine.stations[i];
            uint8_t pct = (i < (int)LR_MAX_LH2_CHANNELS) ? lr_ootx_progress_pct(&g_engine.lh2.ch[i].ootx)
                                                         : lr_ootx_progress_pct(&g_engine.lh1.base[i - LR_FIRST_LH1_SLOT].ootx);
            g_dbg_dump[i] = (uint16_t)((st->has_cal ? 1u : 0u) | (st->has_pose ? 2u : 0u) | (st->active ? 4u : 0u) |
                                       ((uint16_t)pct << 8));
        }
        g_dbg_dump[18] = (uint16_t)g_engine.total_base_solves;
        g_dbg_dump[19] = (uint16_t)g_engine.total_relationships;
        g_dbg_dump[20] = (uint16_t)g_engine.total_base_moves;
        g_dbg_dump[21] = (uint16_t)g_engine.misattributions;
        g_dbg_dump[22] = (uint16_t)g_engine.base_bumps;
        g_dbg_dump[23] = (uint16_t)g_engine.tracking_resets;
        g_dbg_dump[24] = (uint16_t)g_engine.inconsistent_events;
        g_dbg_dump[25] = (uint16_t)((g_engine.db_dirty ? 1u : 0u) | (g_stat.base_save_ok ? 2u : 0u));
        g_dbg_dump[26] = (uint16_t)(g_stat.base_saves + g_stat.base_autosaves);
        g_dbg_dump[27] = (uint16_t)g_stat.base_save_ms;
        uint32_t suspect = 0u;
        for (int i = 0; i < (int)LR_MAX_BASES; i++) if (g_engine.suspect[i]) suspect |= 1u << i;
        g_dbg_dump[28] = (uint16_t)suspect;
        g_dbg_seq++;
        g_dbg_cmd = 0u;
        return;
    }
    if (cmd == 0x19u) {                 /* solver profile: per-call cost in 1/100 us + slow calls */
        static volatile float sink;
        (void)sink;
        lr_base_cal_t cal;
        memset(&cal, 0, sizeof(cal));
        cal.axis[0].tilt = 0.01f; cal.axis[0].gib_mag = 0.002f; cal.axis[0].ogee_mag = 0.001f;
        lr_vec3_t p = lr_v3(0.3f, 0.2f, -2.0f);
        uint64_t t0 = hal_ticks48();
        for (int i = 0; i < 200; i++) { p.x += 1e-4f; sink = lr_reproject_angle(&cal, 0, p); }
        uint64_t t1 = hal_ticks48();
        for (int i = 0; i < 200; i++) { p.x += 1e-4f; sink = lr_reproject_gradient(&cal, 0, p).x; }
        uint64_t t2 = hal_ticks48();
        for (int i = 0; i < 200; i++) { p.x += 1e-4f; sink = sinf(p.x) + atan2f(p.y, p.x); }
        uint64_t t3 = hal_ticks48();
        g_dbg_dump_base = 0x19u;
        g_dbg_dump[0] = (uint16_t)((t1 - t0) * 100u / 48u / 200u);
        g_dbg_dump[1] = (uint16_t)((t2 - t1) * 100u / 48u / 200u);
        g_dbg_dump[2] = (uint16_t)((t3 - t2) * 100u / 48u / 200u);
        for (int k = 0; k < 3; k++) { g_dbg_dump[4 + 2 * k] = g_slow_max_ms[k]; g_dbg_dump[5 + 2 * k] = g_slow_count[k]; }
        g_dbg_dump[10] = (uint16_t)g_acq_overflow;
        g_dbg_dump[11] = (uint16_t)(g_acq_overflow >> 16);
        g_dbg_dump[12] = (uint16_t)g_engine.ekf.gap_resets;
        g_dbg_dump[13] = (uint16_t)g_tb.resyncs;
        g_dbg_dump[14] = (uint16_t)g_demod_no_env;
        g_dbg_dump[15] = (uint16_t)(g_demod_no_env >> 16);
        g_dbg_dump[16] = (uint16_t)g_env_wide;
        g_dbg_dump[17] = (uint16_t)(g_env_wide >> 16);
        for (int k = 0; k < 3; k++) {          /* mean engine cost per call, 1/10 us; then reset */
            g_dbg_dump[18 + k] = (uint16_t)(g_cost_n[k] ? (g_cost_us[k] * 10u) / g_cost_n[k] : 0u);
            g_dbg_dump[21 + k] = (uint16_t)(g_cost_us[k] / 1000u);   /* ms total since last read */
            g_cost_us[k] = g_cost_n[k] = 0u;
        }
        g_dbg_seq++;
        g_dbg_cmd = 0u;
        return;
    }
    if (g_fpga.configured) {
        if (cmd == 0x11u) {
            (void)ice40_write_reg(g_dbg_reg, g_dbg_val);
        } else if (cmd == 0x13u) {
            g_dbg_dump_base = g_dbg_reg;
            for (uint8_t i = 0; i < 29u; i++) {
                uint8_t r = (uint8_t)(g_dbg_reg + i);
                g_dbg_dump[i] = (r >= 0x10u && r < 0x50u) ? g_boot_fpga[r - 0x10u] : 0u;
            }
            g_dbg_dump[28] = g_boot_fpga_valid;
        } else if (cmd == 0x14u) {          /* one burst of 28 words from reg p0 */
            g_dbg_dump_base = g_dbg_reg;
            (void)ice40_read_reg(g_dbg_reg, g_dbg_dump, 28u);
        } else if (cmd == 0x15u) {          /* 29 single reads of reg p0 (FIFO drain) */
            g_dbg_dump_base = g_dbg_reg;
            for (uint8_t i = 0; i < 29u; i++) (void)ice40_read_reg(g_dbg_reg, &g_dbg_dump[i], 1u);
        } else if (cmd == 0x16u) {          /* raw FIFO read: 56 bytes clocked with 0xFF (stock DMA read) */
            uint8_t tx[56], rx[56];
            memset(tx, 0xFF, sizeof(tx));
            g_dbg_dump_base = hal_pio_read(PIN_FPGA_DREADY) ? 1u : 0u;
            hal_spi_transfer(SPI5, PIN_FPGA_NCS, tx, rx, sizeof(rx));
            memcpy(g_dbg_dump, rx, sizeof(rx));
            g_dbg_dump[28] = (uint16_t)((hal_pio_read(PIN_FPGA_DREADY) ? 1u : 0u) | (hal_pio_read(PIN_FPGA_DEMOD_RDY) ? 2u : 0u));
        } else if (cmd == 0x17u) {          /* pin mode: val 0 out-low, 1 out-high, 2 in pull-down, 3 in pull-up, 4 in floating */
            uint8_t pin = g_dbg_reg;
            sam_pio_t *pio = (pin < 32u) ? PIOA : PIOB;
            uint32_t m = 1u << (pin & 31u);
            switch (g_dbg_val) {
                case 0: hal_pio_set_output(pin, false); break;
                case 1: hal_pio_set_output(pin, true); break;
                case 2: pio->ODR = m; pio->PUDR = m; pio->PPDER = m; pio->PER = m; break;
                case 3: pio->ODR = m; pio->PPDDR = m; pio->PUER = m; pio->PER = m; break;
                default: pio->ODR = m; pio->PPDDR = m; pio->PUDR = m; pio->PER = m; break;
            }
        } else if (cmd == 0x18u) {          /* write 8 schedule slots {val, 0xFFFF, 0xFFFF} to reg p0 */
            uint16_t w3[3] = { g_dbg_val, 0xFFFFu, 0xFFFFu };
            for (int i = 0; i < 8; i++) (void)ice40_write_regs(g_dbg_reg, w3, 3u);
        } else if (cmd == 0x12u) {
            g_dbg_dump_base = g_dbg_reg;
            for (uint8_t i = 0; i < 29u; i++) (void)ice40_read_reg((uint8_t)(g_dbg_reg + i), &g_dbg_dump[i], 1u);
        }
    }
    g_dbg_seq++;
    g_dbg_cmd = 0u;
}

/* Feature 0x1D: 1 base reg, 2-3 command seq, 4..61 = 29 x u16 register values */
void usb_hid_fill_aux(uint8_t rep[64]) {
    rep[1] = g_dbg_dump_base;
    put16(&rep[2], (uint16_t)g_dbg_seq);
    for (int i = 0; i < 29; i++) put16(&rep[4 + 2 * i], g_dbg_dump[i]);
}

/* Accelerometer scale from gravity: the Tracker 3.0 MPU-6500 reads ~5195 counts/g at its
 * +-8 g setting (stock firmware reports the same raw values), not the nominal 4096. While the
 * tracker is still, average |acc| over IMU_CAL_SAMPLES and set acc_lsb so that |a| = g. */
#define IMU_CAL_SAMPLES   1000u
#define IMU_CAL_GYRO_MAX  60      /* counts (~0.06 rad/s at +-2000 dps) */
static float    g_acc_sum = 0.0f;
static uint32_t g_acc_n = 0u;

static void imu_gravity_cal(const watchman_imu_sample_t *s) {
    if (g_acc_counts_per_g != 0u) return;
    for (int k = 0; k < 3; k++) {
        int g = s->gyro[k];
        if (g > IMU_CAL_GYRO_MAX || g < -IMU_CAL_GYRO_MAX) { g_acc_sum = 0.0f; g_acc_n = 0u; return; }
    }
    float ax = s->acc[0], ay = s->acc[1], az = s->acc[2];
    g_acc_sum += sqrtf(ax * ax + ay * ay + az * az);
    if (++g_acc_n < IMU_CAL_SAMPLES) return;
    float mean = g_acc_sum / (float)g_acc_n;
    if (mean > 3000.0f && mean < 17000.0f) {
        g_acc_counts_per_g = (uint16_t)(mean + 0.5f);
        g_engine.dev.acc_lsb = LR_GRAVITY / mean;
    } else {
        g_acc_sum = 0.0f; g_acc_n = 0u;
    }
}

/* ---- Acquisition rings -----------------------------------------------------------------
 * The hardware FIFOs (iCE40 pulse / demod FIFOs, IMU data register) are drained into these
 * rings by acquire(), which runs every main-loop pass and also from inside long solver calls
 * (lr_solver_yield_hook), so a base-pose search lasting hundreds of ms loses no light or IMU
 * data. Timestamps are put on the common timeline at acquisition time (the 24-bit FPGA
 * counter is unwrapped against "now"); the rings keep the low 32 bits (89 s range) and the
 * process stage restores the full value. Nothing here touches the engine. */
#define ACQ_IMU_N    256u    /* 256 ms at 1 kHz */
#define ACQ_PULSE_N  512u
#define ACQ_DEMOD_N  1024u   /* ~0.4 s of LH2 hits */

typedef struct { uint32_t t; watchman_imu_sample_t s; } acq_imu_t;
typedef struct { uint32_t t; uint16_t width; uint8_t port; } acq_pulse_t;
typedef struct { uint32_t t; uint32_t bits; uint32_t mask; uint8_t port; uint8_t half; } acq_demod_t;

static acq_imu_t   g_acq_imu[ACQ_IMU_N];
static acq_pulse_t g_acq_pulse[ACQ_PULSE_N];
static acq_demod_t g_acq_demod[ACQ_DEMOD_N];
static volatile uint16_t g_imu_w, g_imu_r, g_pulse_w, g_pulse_r, g_demod_w, g_demod_r;
static bool     g_in_acquire;

static inline uint16_t ring_next(uint16_t i, uint16_t n) { return (uint16_t)((i + 1u) % n); }

/* Rebuild a full timeline value from its low 32 bits (within +-2^31 ticks = 44 s of ref). */
static inline uint64_t acq_t64(uint32_t t32, uint64_t ref) {
    return (uint64_t)((int64_t)ref - (int64_t)(int32_t)((uint32_t)ref - t32));
}

static void acquire_imu(void) {
    watchman_imu_sample_t s;
    uint64_t mcu_t48;
    if (!imu_poll_sample(&g_imu, &s, &mcu_t48)) return;
    uint64_t t = timebase_from_mcu(&g_tb, mcu_t48);
    s.timestamp_48mhz = (uint32_t)t;
    g_stat.imu_count_win++;
    uint16_t nw = ring_next(g_imu_w, ACQ_IMU_N);
    if (nw == g_imu_r) { g_acq_overflow++; return; }
    g_acq_imu[g_imu_w].t = (uint32_t)t;
    g_acq_imu[g_imu_w].s = s;
    g_imu_w = nw;
}

static void acquire_optical(void) {
    /* Pin-less demod polling: read the FIFO at most every 100 us. */
    static uint64_t last_demod_poll = 0u;
    ice40_pulse_t pulses[8];
    int np = ice40_poll_pulses(&g_fpga, pulses, 8);
    uint64_t now = hal_ticks48();
    for (int i = 0; i < np; i++) {
        uint16_t nw = ring_next(g_pulse_w, ACQ_PULSE_N);
        if (nw == g_pulse_r) { g_acq_overflow++; break; }
        g_acq_pulse[g_pulse_w].t     = (uint32_t)timebase_fpga(&g_tb, pulses[i].ts24, now);
        g_acq_pulse[g_pulse_w].width = pulses[i].width_ticks;
        g_acq_pulse[g_pulse_w].port  = pulses[i].port;
        g_pulse_w = nw;
    }

    if (g_ice40_demod_gate == 0xFFu && (now - last_demod_poll) < 4800u) return;
    last_demod_poll = now;
    for (int round = 0; round < 4; round++) {
        ice40_demod_t demods[4];
        int nd = ice40_poll_demod(&g_fpga, demods, 4);
        now = hal_ticks48();
        for (int i = 0; i < nd; i++) {
            uint16_t nw = ring_next(g_demod_w, ACQ_DEMOD_N);
            if (nw == g_demod_r) { g_acq_overflow++; break; }
            acq_demod_t *d = &g_acq_demod[g_demod_w];
            d->t    = (uint32_t)timebase_fpga(&g_tb, demods[i].ts24, now);
            d->bits = demods[i].lfsr_bits;
            d->mask = demods[i].valid_mask;
            d->port = demods[i].port;
            d->half = demods[i].half_clock;
            g_demod_w = nw;
        }
        if (nd < 4) break;
    }
}

static uint64_t g_last_acquire;

static void acquire(void) {
    if (g_in_acquire) return;
    g_in_acquire = true;
    g_last_acquire = hal_ticks48();
    acquire_imu();
    acquire_optical();
    g_in_acquire = false;
}

/* The IMU has no FIFO here (one DATA_RDY sample at 1 kHz), so long processing passes must keep
 * acquiring: at most every ACQUIRE_PERIOD_TICKS. */
#define ACQUIRE_PERIOD_TICKS (48u * 400u)
static inline void acquire_if_due(void) {
    if ((hal_ticks48() - g_last_acquire) >= ACQUIRE_PERIOD_TICKS) acquire();
}

/* Called from the solver's long loops: keep the watchdog and the hardware FIFOs serviced. */
static void solver_yield(void) {
    hal_wdt_feed();
    acquire_if_due();
}

/* ---- Process stage: rings -> engine and raw Watchman reports ---------------------------- */
#define PROCESS_BUDGET_TICKS (48u * 2000u)   /* hand control back to the loop after ~2 ms */
#define DEMOD_HOLD_TICKS     (48u * 1500u)   /* wait for the envelope of a demod window */

static void process_imu_one(bool send_raw, uint64_t ref) {
    acq_imu_t *a = &g_acq_imu[g_imu_r];
    uint64_t t = acq_t64(a->t, ref);
    imu_gravity_cal(&a->s);
    uint64_t t0 = hal_ticks48();
    lr_engine_feed_imu_raw(&g_engine, tl_sec(t), a->s.acc, a->s.gyro);
    note_engine_time(t0, 0);
    if (send_raw) {
        /* Same as the stock firmware: a ring of the 3 newest samples, slot = seq % 3,
         * one report per new sample. */
        g_imu_rep.report_id = WATCHMAN_IN_WIRED_IMU;
        g_imu_rep.samples[a->s.seq % 3u] = a->s;
        send_ep(1u, &g_imu_rep, sizeof(g_imu_rep), &g_diag.ep1_tx_cnt);
    }
    g_imu_r = ring_next(g_imu_r, ACQ_IMU_N);
}

/* Last light envelope per FPGA port (rising edge on the timeline, width in 48 MHz ticks): the
 * LH2 sweep time is the centre of the envelope a demod window lies in. */
static uint64_t g_env_rise[32];
static uint16_t g_env_width[32];
#define ENV_WIDE_FACTOR 1.6f
static float    g_env_width_ema;
static uint32_t g_env_width_n;

static void process_pulse_one(bool send_raw, uint64_t ref) {
    acq_pulse_t *a = &g_acq_pulse[g_pulse_r];
    uint64_t t = acq_t64(a->t, ref);
    if (a->port < 32u) { g_env_rise[a->port] = t; g_env_width[a->port] = a->width; }
    uint64_t t0 = hal_ticks48();
    lr_engine_feed_lh1_pulse(&g_engine, a->port, (int64_t)t, a->width);
    note_engine_time(t0, 1);
    if (send_raw) {
        g_lh1_rep.pulses[g_lh1_rep_idx].sensor_id       = a->port;
        g_lh1_rep.pulses[g_lh1_rep_idx].length_ticks    = a->width;
        g_lh1_rep.pulses[g_lh1_rep_idx].timestamp_48mhz = (uint32_t)t;
        if (++g_lh1_rep_idx >= 9u) flush_watchman_lh1();
    }
    g_pulse_r = ring_next(g_pulse_r, ACQ_PULSE_N);
}

static void process_demod_one(bool send_raw, uint64_t ref) {
    acq_demod_t *a = &g_acq_demod[g_demod_r];
    uint64_t t = acq_t64(a->t, ref);
    int64_t sweep96 = -1;
    if (a->port < 32u) {
        uint64_t rise = g_env_rise[a->port];
        uint16_t w = g_env_width[a->port];
        if (w != 0u && t >= rise && (t - rise) <= (uint64_t)w + 8u) {
            /* Envelopes much wider than usual are a reflection merged with the direct hit (or
             * grazing light): their centre is off by up to several mrad, so they only give a
             * sync. Reference = running mean of the accepted widths. */
            bool wide = (g_env_width_n >= 200u) && ((float)w > ENV_WIDE_FACTOR * g_env_width_ema);
            if (!wide) {
                sweep96 = (int64_t)(2u * rise) + (int64_t)w;   /* centre, in 96 MHz ticks */
                g_env_width_ema += ((float)w - g_env_width_ema) / (g_env_width_n < 200u ? (float)(g_env_width_n + 1u) : 200.0f);
                g_env_width_n++;
            } else {
                g_env_wide++;
            }
        } else {
            g_demod_no_env++;
        }
    }
    g_cur_env_width = (a->port < 32u) ? g_env_width[a->port] : 0u;
    uint64_t t0 = hal_ticks48();
    lr_engine_feed_lh2_demod(&g_engine, a->port, a->half, (int64_t)t, a->bits, a->mask, sweep96);
    note_engine_time(t0, 2);
    if (send_raw) {
        watchman_lh2_wire_rec_t *r = &g_lh2_rep.recs[g_lh2_rep_idx++];
        r->sensor_id       = (uint8_t)(a->port | (a->half ? 0x80u : 0u));
        r->timestamp_48mhz = (uint32_t)t;
        r->lfsr_bits       = a->bits;
        r->valid_mask      = a->mask;
        if (g_lh2_rep_idx >= 4u) flush_watchman_lh2();
    }
    g_demod_r = ring_next(g_demod_r, ACQ_DEMOD_N);
}

static uint16_t ring_used(uint16_t r, uint16_t w, uint16_t n) { return (uint16_t)((w + n - r) % n); }

/* Feed the engine in timestamp order across the three rings (the EKF only accepts slightly
 * back-dated measurements), for at most PROCESS_BUDGET_TICKS per main-loop pass. */
static void process(bool send_raw) {
    /* Reference for restoring 64-bit times: the current timeline value; ring entries are
     * at most a few hundred ms away from it. */
    uint64_t ref = timebase_peek(&g_tb, hal_ticks48());
    uint64_t deadline = hal_ticks48() + PROCESS_BUDGET_TICKS;
    while (hal_ticks48() < deadline) {
        acquire_if_due();
        int pick = -1;
        int64_t best = 0;
        if (g_imu_r != g_imu_w)     { best = (int64_t)acq_t64(g_acq_imu[g_imu_r].t, ref); pick = 0; }
        if (g_pulse_r != g_pulse_w) {
            int64_t t = (int64_t)acq_t64(g_acq_pulse[g_pulse_r].t, ref);
            if (pick < 0 || t < best) { best = t; pick = 1; }
        }
        /* A demod window is read out before its envelope ends (the pulse FIFO reports the
         * envelope at its falling edge): hold demod records DEMOD_HOLD_TICKS so the envelope
         * is known, unless the ring is filling up. */
        if (g_demod_r != g_demod_w) {
            int64_t t = (int64_t)acq_t64(g_acq_demod[g_demod_r].t, ref);
            bool ripe = ((int64_t)ref - t) >= (int64_t)DEMOD_HOLD_TICKS ||
                        ring_used(g_demod_r, g_demod_w, ACQ_DEMOD_N) > (ACQ_DEMOD_N * 3u) / 4u;
            if (ripe && (pick < 0 || t < best)) { best = t; pick = 2; }
        }
        if (pick < 0) break;
        if (pick == 0)      process_imu_one(send_raw, ref);
        else if (pick == 1) process_pulse_one(send_raw, ref);
        else                process_demod_one(send_raw, ref);
    }
    if (send_raw) { flush_watchman_lh1(); flush_watchman_lh2(); }
}

#define APP_BASE_SAVE_SETTLE_S 3.0      /* no base pose change for this long */
#define APP_BASE_SAVE_MIN_MS   30000u   /* and at most one automatic save per 30 s */

static void save_stations(uint32_t now_ms) {
    static lr_base_station_t snap[LR_MAX_BASES];
    lr_engine_export_stations(&g_engine, snap);    /* persisted poses, pending ones committed */
    uint64_t t0 = hal_ticks48();
    bool ok = hal_flash_save_base_poses(snap);
    g_stat.base_save_ms = (uint32_t)((hal_ticks48() - t0) / 48000u);
    g_stat.base_save_ok = ok ? 1u : 0u;
    g_stat.base_last_save_ms = now_ms;
    if (ok) g_engine.db_dirty = false;
}

static led_inputs_t g_led_in;

/* Battery / charger state for the LED policy and the pose report (stock battery_manager polls ~1 s). */
#define APP_AUTO_OFF_PCT      5u      /* stock batt_percentage_auto_off */
#define APP_AUTO_OFF_MV       3600u   /* stock battery_mv_minimum (readings <= 2000 mV are ignored) */
#define APP_AUTO_OFF_POLLS    3u      /* consecutive low readings before powering off */

static void power_off(void) {
    if (g_engine.db_dirty) save_stations(hal_millis());   /* keep the universe */
    g_stat.power_off_tries++;
    (void)hal_power_off();
    hal_delay_ms(500u);
    /* still alive (VBUS came back, or the charger refused): carry on, the next poll retries */
    led_policy_init();   /* the LED was switched off behind the policy's back */
}

static void poll_power(void) {
    static uint8_t low_polls;
    uint8_t soc, st;
    uint16_t mv = 0u;
    g_led_in.battery_ok = hal_gauge_read_soc(&soc);
    if (g_led_in.battery_ok) g_led_in.battery_pct = soc;
    bool mv_ok = hal_gauge_read_mv(&mv);
    if (mv_ok) g_stat.battery_mv = mv;
    uint8_t flt = 0u;
    if (hal_charger_service(hal_flash_charge_config(), &st, &flt)) {
        g_stat.charger_reg09 = flt;
        g_led_in.vbus        = (st & 0x04u) != 0u;            /* PG_STAT */
        g_led_in.charge_done = ((st >> 4) & 3u) == 3u;        /* CHRG_STAT: charge termination done */
        g_stat.charger_reg08 = st;
    }
    g_stat.battery_pct = g_led_in.battery_ok ? g_led_in.battery_pct : 100u;

    /* stock power_policy_default.c sub_417580 / battery check sub_429598: off on battery when the
       gauge reports <= 5 % or the cell is below 3.6 V */
    bool low = (g_led_in.battery_ok && g_led_in.battery_pct <= APP_AUTO_OFF_PCT) ||
               (mv_ok && mv > 2000u && mv < APP_AUTO_OFF_MV);
    if (low && !g_led_in.vbus) {
        if (++low_polls >= APP_AUTO_OFF_POLLS) { low_polls = 0u; power_off(); }
    } else {
        low_polls = 0u;
    }
}

static void update_led(uint32_t now_ms) {
    g_led_in.hw_fault       = !g_imu.ok || !g_fpga.configured;
    g_led_in.host_connected = usb_hid_configured();
    led_policy_update(&g_led_in, now_ms);
}

int main(void) {
    hal_system_init(APP_WDT_TIMEOUT_MS);  /* reset cause, WDT, crash-loop guard */
    memset(&g_diag, 0, sizeof(g_diag));
    g_stat.boot_stage = g_diag.boot_stage = 1u;
    hal_clock_init();
    hal_pio_init();
    hal_uart_init(BOARD_UART_BAUD);
    hal_twi2_init(400000u);
    timebase_init(&g_tb);

    hal_pio_set_input(PIN_SYS_BUTTON, true);
    hal_pio_set_input(PIN_USB_VBUS_INT, false);
    hal_pio_set_output(PIN_HAPTIC_ENABLE, false);
    hal_pio_set_output(PIN_HAPTIC_PWM, true);   /* stock Tracker board table: GPIO out, default high */
    led_policy_init();
    /* charger first: at the 100 mA default input limit the rest of the boot drains the battery */
    (void)hal_charger_init(hal_flash_charge_config());
    (void)hal_charger_service(hal_flash_charge_config(), NULL, NULL);   /* 500 mA on a USB host */

    memcpy(g_diag.stored_head, (const void *)FLASH_STORED_CONF_ADDR, 12u);
    memcpy(g_diag.desc_head,   (const void *)FLASH_DESCRIPTORS_ADDR, 12u);

    /* 1. Factory model (sensor geometry, IMU calibration, serial) from stored_conf */
    g_stat.boot_stage = g_diag.boot_stage = 2u;
    lr_device_model_t dev_model;
    const uint8_t *conf_zlib = NULL;
    uint32_t       conf_len  = 0u;
    bool conf_ok = hal_flash_load_stored_conf(&dev_model, &conf_zlib, &conf_len);
    (void)hal_charger_init(hal_flash_charge_config());   /* now with this unit's charge parameters */
    g_stat.conf_ok = g_diag.conf_ok = conf_ok ? 1u : 0u;
    g_diag.num_sensors = dev_model.num_sensors;
    g_diag.conf_len    = conf_len;

    /* 2. Solver engine, with base poses persisted by an earlier session */
    lr_engine_init(&g_engine, &dev_model);
    lr_solver_yield_hook = solver_yield;   /* base-pose search can run for >1 s */
    g_engine.angle_hook = angle_stats_hook;
    if (hal_flash_load_base_poses(g_engine.stations)) lr_engine_stations_loaded(&g_engine);

    /* 3. USB first, so the bootloader request works even if later init stalls. The real
     *    serial lets SteamVR / lighthouse_watchman_update find the device. */
    g_stat.boot_stage = g_diag.boot_stage = 3u;
    usb_hid_set_serial(hal_flash_stored_serial());
    usb_hid_set_diag(&g_diag);
    usb_hid_init(&g_engine, conf_zlib, conf_len, 538u);
    hal_wdt_feed();

    /* 4. iCE40 optical FPGA (bitstream from ice40_image), also powers the sensor rail */
    g_stat.boot_stage = g_diag.boot_stage = 4u;
    snapshot_boot_fpga();
    bool fpga_ok = ice40_init(&g_fpga);
    ice40_configure_optical(&g_fpga, hal_flash_bwd_config());
    g_diag.fpga_ok    = fpga_ok ? 1u : 0u;
    g_diag.fpga_ver   = g_fpga.version;
    g_diag.fpga_proto = g_fpga.protocol;
    g_diag.fpga_demod = g_fpga.demod_supported ? 1u : 0u;
    hal_wdt_feed();

    /* 5. IMU (after the FPGA rail is up) and the nRF52 bridge */
    g_stat.boot_stage = g_diag.boot_stage = 5u;
    hal_delay_ms(20u);
    bool imu_ok = imu_init(&g_imu);
    g_diag.imu_ok   = imu_ok ? 1u : 0u;
    g_diag.imu_type = (uint8_t)g_imu.type;
    g_diag.imu_id   = g_imu.chip_id;
    radio_spi_init(&g_radio);
    hal_wdt_feed();

    g_stat.boot_stage = g_diag.boot_stage = 6u;
    uint32_t last_pose_ms = 0u, last_base_ms = 0u, last_stat_ms = 0u;
    uint32_t btn_hold_start = 0u, last_power_ms = 0u, last_led_ms = 0u;
    bool     off_on_release = false;
    poll_power();
    uint8_t  base_cursor = 0u;
    uint64_t loop_t0 = hal_ticks48();
    bool     healthy = false;

    for (;;) {
        hal_wdt_feed();
        uint32_t now_ms = hal_millis();
        g_diag.uptime_ms   = now_ms;
        g_diag.imu_samples = g_imu.sample_count;
        g_diag.pulse_pkts  = g_fpga.pulse_packets;
        g_diag.demod_pkts  = g_fpga.demod_packets;

        uint16_t loop_us = us_since(loop_t0);
        loop_t0 = hal_ticks48();
        if (loop_us > g_stat.loop_max_us_win) g_stat.loop_max_us_win = loop_us;

        usb_hid_poll();
        if (usb_hid_reboot_requested()) {
            hal_delay_ms(20u);           /* let the SET_REPORT status stage complete */
            hal_reboot_to_bootloader();
        }
        if (!hal_pio_read(PIN_SYS_BUTTON)) {
            if (btn_hold_start == 0u) { btn_hold_start = now_ms ? now_ms : 1u; led_policy_button(now_ms); }
            else if ((now_ms - btn_hold_start) >= APP_BUTTON_BL_MS) {
                /* stock power_off_button_press_ms = 3000: off on battery; on external power keep
                   the recovery path into the bootloader */
                if (g_led_in.vbus) hal_reboot_to_bootloader();
                off_on_release = true;
                hal_led_set(0u);
            }
        } else {
            btn_hold_start = 0u;
            if (off_on_release) { off_on_release = false; power_off(); }   /* QON released first */
        }
        if (!healthy && now_ms >= APP_HEALTHY_AFTER_MS) {
            healthy = true;
            hal_system_mark_healthy();
        }
        if (usb_hid_take_save_request()) {
            g_stat.base_saves++;
            save_stations(now_ms);
        } else if (g_engine.db_dirty && (g_engine.last_imu_t - g_engine.db_change_t) >= APP_BASE_SAVE_SETTLE_S &&
                   (g_stat.base_autosaves == 0u || (now_ms - g_stat.base_last_save_ms) >= APP_BASE_SAVE_MIN_MS)) {
            /* SteamVR writes the universe DB whenever it is dirty; flash wear needs a rate limit */
            g_stat.base_autosaves++;
            save_stations(now_ms);
        }
        if (usb_hid_take_load_request() && hal_flash_load_base_poses(g_engine.stations)) {
            lr_engine_stations_loaded(&g_engine);
            lr_engine_reset_ekf(&g_engine);
        }

        bool send_raw  = (g_engine.output_mode != LR_OUTPUT_6DOF_ONLY);
        bool send_6dof = (g_engine.output_mode != LR_OUTPUT_RAW_ONLY);

        /* 6DOF pose first so it wins the shared EP2 slot over raw optical traffic. */
        bool pose_sent = false;
        if (send_6dof && (now_ms - last_pose_ms) >= APP_POSE_PERIOD_MS) {
            last_pose_ms = now_ms;
            uint8_t btn = hal_pio_read(PIN_SYS_BUTTON) ? 0u : 1u;
            lr_pose_hid_report_t pose;
            lr_engine_build_pose_report(&g_engine, g_stat.battery_pct, btn, &pose);
            send_ep(2u, &pose, sizeof(pose), &g_diag.ep2_tx_cnt);
            pose_sent = true;
            if (g_radio.air_proto == RADIO_PROTO_LR_HOP_TDMA) radio_spi_send_6dof(&g_radio, &pose, 0u);
        }
        /* One base report per APP_BASE_PERIOD_MS, round-robin over the slots in use. It waits
         * for a pass without a pose report (shared endpoint) and the cursor only advances once
         * the report is queued, so every slot gets through. */
        if (send_6dof && !pose_sent && (now_ms - last_base_ms) >= APP_BASE_PERIOD_MS) {
            for (int tries = 0; tries < (int)LR_MAX_BASES; tries++) {
                uint8_t slot = base_cursor;
                if (g_engine.stations[slot].active || g_engine.stations[slot].has_pose) {
                    lr_base_hid_report_t base;
                    lr_engine_build_base_report(&g_engine, slot, &base);
                    if (usb_hid_send_ep(2u, &base, sizeof(base))) {
                        g_diag.ep2_tx_cnt++;
                        last_base_ms = now_ms;
                        base_cursor = (uint8_t)((base_cursor + 1u) % LR_MAX_BASES);
                    }
                    break;
                }
                base_cursor = (uint8_t)((base_cursor + 1u) % LR_MAX_BASES);
            }
        }

        if ((now_ms - last_power_ms) >= APP_POWER_POLL_MS) { last_power_ms = now_ms; poll_power(); }
        if (!off_on_release && (now_ms - last_led_ms) >= APP_LED_PERIOD_MS) { last_led_ms = now_ms; update_led(now_ms); }

        pin_monitor_sample();
        debug_service();
        acquire();
        process(send_raw);

        if ((now_ms - last_stat_ms) >= APP_STATUS_PERIOD_MS) {
            uint32_t win = now_ms - last_stat_ms;
            last_stat_ms = now_ms;
            g_stat.imu_rate_hz = (uint16_t)((g_stat.imu_count_win * 1000u) / (win ? win : 1u));
            g_stat.imu_count_win = 0u;
            g_stat.loop_max_us = g_stat.loop_max_us_win;     g_stat.loop_max_us_win = 0u;
            g_stat.engine_max_us = g_stat.engine_max_us_win; g_stat.engine_max_us_win = 0u;
            pin_monitor_roll();
        }
    }
}
