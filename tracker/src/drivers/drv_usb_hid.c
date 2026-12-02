#include "drivers.h"
#include "hal.h"
#include <string.h>

/*
 * SAMG55 UDP Full-Speed Composite HID Driver (Watchman VID 0x28DE / PID 0x2300)
 * Explicit Report-ID descriptors for full Windows HID + SteamVR + lighthouse_console compatibility:
 *   IF 0 (IMU + Feature): IN 0x20; Feature 0x01,0x04,0x05,0x07,0x10,0x11,0x13,0x1A,0x1B,0xFF
 *   IF 1 (Optical + 6DOF): IN 0x25 (LH1), 0x27 (LH2), 0x2A (6DOF), 0x2B (Base Pose)
 *   IF 2 (Controller): IN 0x28; Feature 0xFF
 */

#define UDP_CSR_TXCOMP     (1u << 0)
#define UDP_CSR_RX_DATA_B0 (1u << 1)
#define UDP_CSR_RXSETUP    (1u << 2)
#define UDP_CSR_STALLSENT  (1u << 3)
#define UDP_CSR_TXPKTRDY   (1u << 4)
#define UDP_CSR_FORCESTALL (1u << 5)
#define UDP_CSR_RX_DATA_B1 (1u << 6)
#define UDP_CSR_DIR        (1u << 7)
#define UDP_CSR_EPTYPE_CTRL    (0u << 8)
#define UDP_CSR_EPTYPE_INT_IN  (7u << 8)
#define UDP_CSR_EPEDS      (1u << 15)
#define UDP_CSR_NO_EFFECT  (UDP_CSR_TXCOMP | UDP_CSR_RX_DATA_B0 | UDP_CSR_RXSETUP | UDP_CSR_STALLSENT | UDP_CSR_RX_DATA_B1)

static inline void udp_csr_set(uint8_t ep, uint32_t bits) {
    uint32_t v = UDP->CSR[ep] | UDP_CSR_NO_EFFECT | bits;
    UDP->CSR[ep] = v;
    for (volatile int i = 0; i < 8; i++) {}
}

static inline void udp_csr_clr(uint8_t ep, uint32_t bits) {
    uint32_t v = (UDP->CSR[ep] | UDP_CSR_NO_EFFECT) & ~bits;
    UDP->CSR[ep] = v;
    for (volatile int i = 0; i < 8; i++) {}
}

/* IF 0: IMU + Watchman/Lightroom Features (all 63-byte body + 1-byte Report ID = 64B) */
static const uint8_t k_hid_desc_if0[] = {
    0x06, 0x00, 0xFF, 0x09, 0x01, 0xA1, 0x01,
    0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x3F,
    0x85, 0x20, 0x09, 0x01, 0x81, 0x02, /* IN  0x20: IMU */
    0x85, 0x01, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x01: IMU ranges */
    0x85, 0x04, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x04: Wired mode/ctrl */
    0x85, 0x05, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x05: FW version */
    0x85, 0x07, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x07: Wired init */
    0x85, 0x10, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x10: Config start/size */
    0x85, 0x11, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x11: Config chunk */
    0x85, 0x13, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x13: Extended FW info */
    0x85, 0x1A, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x1A: Lightroom control */
    0x85, 0x1B, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x1B: Lightroom base pose */
    0x85, 0x1C, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x1C: Live Diagnostics */
    0x85, 0x1D, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x1D: Auxiliary diagnostics page */
    0x85, 0x1E, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x1E: Application status (WDT/reset/solver) */
    0x85, 0x1F, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0x1F: Pin activity monitor */
    0x85, 0xFF, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0xFF: Watchman command */
    0xC0
};

/* IF 1: Optical (Watchman 0x25/0x27 + Lightroom 0x2A/0x2B) */
static const uint8_t k_hid_desc_if1[] = {
    0x06, 0x00, 0xFF, 0x09, 0x01, 0xA1, 0x01,
    0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x3F,
    0x85, 0x25, 0x09, 0x01, 0x81, 0x02, /* IN 0x25: LH1 raw pulses */
    0x85, 0x27, 0x09, 0x01, 0x81, 0x02, /* IN 0x27: LH2 raw demod */
    0x85, 0x2A, 0x09, 0x01, 0x81, 0x02, /* IN 0x2A: Lightroom 6DOF pose */
    0x85, 0x2B, 0x09, 0x01, 0x81, 0x02, /* IN 0x2B: Lightroom base pose */
    0xC0
};

/* IF 2: Controller */
static const uint8_t k_hid_desc_if2[] = {
    0x06, 0x00, 0xFF, 0x09, 0x01, 0xA1, 0x01,
    0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x3F,
    0x85, 0x28, 0x09, 0x01, 0x81, 0x02, /* IN 0x28: Controller */
    0x85, 0xFF, 0x09, 0x01, 0xB1, 0x02, /* FEAT 0xFF: Command */
    0xC0
};

static const uint8_t k_dev_desc[18] = {
    18, 0x01, 0x00, 0x02,
    0x00, 0x00, 0x00, 64,
    (uint8_t)(WATCHMAN_USB_VID & 0xFFu), (uint8_t)(WATCHMAN_USB_VID >> 8),
    (uint8_t)(WATCHMAN_USB_PID_TRACKER3 & 0xFFu), (uint8_t)(WATCHMAN_USB_PID_TRACKER3 >> 8),
    0x00, 0x03,
    1, 2, 3,
    1
};

static const uint8_t k_cfg_desc[84] = {
    9, 0x02, 84, 0, 3, 1, 0, 0x80, 250,
    /* IF 0: IMU (EP1 IN, 1 ms) */
    9, 0x04, 0, 0, 1, 0x03, 0x00, 0x00, 4,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(k_hid_desc_if0), 0,
    7, 0x05, 0x81, 0x03, 64, 0, 1,
    /* IF 1: Optical / 6DOF (EP2 IN, 1 ms) */
    9, 0x04, 1, 0, 1, 0x03, 0x00, 0x00, 5,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(k_hid_desc_if1), 0,
    7, 0x05, 0x82, 0x03, 64, 0, 1,
    /* IF 2: Controller (EP3 IN, 4 ms) */
    9, 0x04, 2, 0, 1, 0x03, 0x00, 0x00, 6,
    9, 0x21, 0x11, 0x01, 0, 1, 0x22, sizeof(k_hid_desc_if2), 0,
    7, 0x05, 0x83, 0x03, 64, 0, 4
};

static const char *k_strings[7] = {
    "", "HTC", "VIVE Tracker 3.0", "LHR-LIGHTROOM",
    "IMU", "Optical", "Controller"
};
static char g_serial[24];
static volatile uint16_t g_last_unknown_set = 0u;
static volatile bool     g_save_req = false;

static volatile bool     g_load_req = false;
bool usb_hid_take_load_request(void) {
    if (!g_load_req) return false;
    g_load_req = false;
    return true;
}

bool usb_hid_take_save_request(void) {
    if (!g_save_req) return false;
    g_save_req = false;
    return true;
}

void usb_hid_set_serial(const char *serial) {
    if (!serial || !serial[0]) return;
    size_t n = 0;
    while (serial[n] && n < sizeof(g_serial) - 1u) { g_serial[n] = serial[n]; n++; }
    g_serial[n] = '\0';
    k_strings[3] = g_serial;
}

uint16_t usb_hid_last_unknown_set(void) { return g_last_unknown_set; }

static lr_engine_t    *g_eng = NULL;
static const uint8_t  *g_conf_zlib = NULL;
static uint32_t        g_conf_len  = 0;
static uint32_t        g_conf_pos  = 0;
static uint16_t        g_fpga_ver  = 538u;
static uint8_t         g_base_query_slot = 0u;
static volatile bool   g_configured = false;
static volatile bool   g_reboot_bl_req = false;
static const lr_diag_t *g_diag = NULL;
static uint32_t        g_boot_imr = 0u;

static void usb_service(void);

/* Optional provider for Feature 0x1D; the diagnostic application overrides it. */
__attribute__((weak)) void usb_hid_fill_aux(uint8_t rep[64]) { (void)rep; }
/* Optional handler for SET_REPORT on Feature 0x1D (diagnostic commands). */
__attribute__((weak)) void usb_hid_aux_command(const uint8_t *data, uint16_t len) { (void)data; (void)len; }
/* Optional provider for Feature 0x1E; the tracker application overrides it. */
__attribute__((weak)) void usb_hid_fill_status(uint8_t rep[64]) { (void)rep; }
__attribute__((weak)) void usb_hid_fill_pins(uint8_t rep[64]) { (void)rep; }
__attribute__((weak)) void app_debug_command(uint8_t cmd, uint8_t p0, uint16_t val) { (void)cmd; (void)p0; (void)val; }

/* Send a control-IN data stage. Gives up as soon as the host starts a new SETUP (it has
 * abandoned this transfer) or after ~50 ms, so a failed transfer cannot leave stale data
 * queued for the next request. */
static void ep0_send(const uint8_t *data, uint16_t len, uint16_t wLength) {
    if (len > wLength) len = wLength;
    uint16_t off = 0;
    while (off < len || (off == 0u && len == 0u)) {
        uint16_t rem = (uint16_t)(len - off);
        uint16_t chunk = (rem > 64u) ? 64u : rem;
        for (uint16_t i = 0; i < chunk; i++) {
            UDP->FDR[0] = data[off + i];
        }
        udp_csr_set(0, UDP_CSR_TXPKTRDY);
        uint32_t start = hal_millis();
        bool sent = false;
        for (;;) {
            uint32_t csr = UDP->CSR[0];
            if (csr & UDP_CSR_TXCOMP) { sent = true; break; }
            if (csr & UDP_CSR_RXSETUP) break;
            if ((hal_millis() - start) > 50u) break;
        }
        if (!sent) return; /* handle_setup() flushes the FIFO on the next SETUP */
        udp_csr_clr(0, UDP_CSR_TXCOMP);
        off = (uint16_t)(off + chunk);
        if (chunk < 64u) break;
    }
}

/* Drop a data-stage packet that was never collected by the host. */
static void ep0_flush_stale_tx(void) {
    if ((UDP->CSR[0] & UDP_CSR_TXPKTRDY) == 0u) return;
    UDP->RST_EP |= 1u;
    UDP->RST_EP &= ~1u;
    UDP->CSR[0] = UDP_CSR_EPEDS | UDP_CSR_EPTYPE_CTRL;
    for (volatile int i = 0; i < 8; i++) {}
}

static void ep0_send_string(uint8_t idx, uint16_t wLength) {
    uint8_t buf[64];
    if (idx == 0u) {
        buf[0] = 4; buf[1] = 3; buf[2] = 0x09; buf[3] = 0x04;
        ep0_send(buf, 4, wLength);
        return;
    }
    if (idx >= 7u) { udp_csr_set(0, UDP_CSR_FORCESTALL); return; }
    const char *s = k_strings[idx];
    uint8_t n = 0;
    while (s[n] && n < 30u) {
        buf[2 + 2 * n]     = (uint8_t)s[n];
        buf[2 + 2 * n + 1] = 0u;
        n++;
    }
    buf[0] = (uint8_t)(2u + 2u * n);
    buf[1] = 0x03u;
    ep0_send(buf, buf[0], wLength);
}

static void fill_fw_info(uint8_t rep[64], uint8_t rid) {
    memset(rep, 0, 64u);
    rep[0] = rid;
    /* SteamVR Watchman FW Info layout (commands.md sec 6, offset +1 for report_id):
     * [1..4]=fw_ts (u32 LE), [5..20]=user ("lightroom"), [21..36]=host ("samg55"),
     * [37..40]=hwid (0x84020109), [41..42]=fpga_ver (538), [45]=board_model (3) */
    uint32_t ts = 1795651200u; /* 2026-11-27 */
    uint32_t hwid = 0x84020109u;
    memcpy(&rep[1], &ts, 4u);
    memcpy(&rep[5], "lightroom", 9u);
    memcpy(&rep[21], "samg55", 6u);
    memcpy(&rep[37], &hwid, 4u);
    rep[41] = (uint8_t)(g_fpga_ver & 0xFFu);
    rep[42] = (uint8_t)(g_fpga_ver >> 8);
    rep[45] = 3u; /* Watchman Board Model 3 */
}

static void handle_get_feature(uint8_t report_id, uint16_t wLength) {
    uint8_t rep[64];
    memset(rep, 0, sizeof(rep));
    rep[0] = report_id;

    switch (report_id) {
        case WATCHMAN_FEAT_IMU_RANGES: /* 0x01 */
            rep[1] = g_eng ? g_eng->dev.gyro_range_mode  : WATCHMAN_GYRO_RANGE_2000DPS;
            rep[2] = g_eng ? g_eng->dev.accel_range_mode : WATCHMAN_ACCEL_RANGE_8G;
            break;
        case WATCHMAN_FEAT_FW_VERSION: /* 0x05 */
        case 0x13u:                    /* Extended FW info */
            fill_fw_info(rep, report_id);
            break;
        case WATCHMAN_FEAT_CONFIG_START: /* 0x10: reset cursor & return BIG-ENDIAN u16 zlib size */
            g_conf_pos = 0u;
            rep[1] = (uint8_t)((g_conf_len >> 8) & 0xFFu);
            rep[2] = (uint8_t)(g_conf_len & 0xFFu);
            break;
        case WATCHMAN_FEAT_CONFIG_CHUNK: /* 0x11: [0]=0x11, [1]=chunk_len, [2..]=zlib bytes */
            if (g_conf_zlib && g_conf_pos < g_conf_len) {
                uint32_t rem = g_conf_len - g_conf_pos;
                uint8_t n = (rem > 62u) ? 62u : (uint8_t)rem;
                rep[1] = n;
                memcpy(&rep[2], g_conf_zlib + g_conf_pos, n);
                g_conf_pos += n;
            }
            break;
        case LR_HID_FEAT_CONTROL: /* 0x1A */
            if (g_eng) {
                lr_control_feature_t *c = (lr_control_feature_t *)rep;
                c->report_id      = LR_HID_FEAT_CONTROL;
                c->output_mode    = (uint8_t)g_eng->output_mode;
                c->cal_base_count = lr_engine_calibrated_base_count(g_eng);
                c->flags          = g_eng->ekf.initialized ? LR_FLAG_TRACKING_VALID : 0u;
            }
            break;
        case LR_HID_FEAT_BASE_INFO: /* 0x1B */
            if (g_eng) {
                lr_engine_build_base_report(g_eng, g_base_query_slot, (lr_base_hid_report_t *)rep);
                rep[0] = LR_HID_FEAT_BASE_INFO;
            }
            break;
        case 0x1Cu:
            if (g_diag) { memcpy(&rep[1], g_diag, sizeof(*g_diag) <= 63u ? sizeof(*g_diag) : 63u); }
            break;
        case 0x1Du:
            usb_hid_fill_aux(rep);
            rep[0] = 0x1Du;
            break;
        case 0x1Eu:
            usb_hid_fill_status(rep);
            rep[0] = 0x1Eu;
            break;
        case 0x1Fu:
            usb_hid_fill_pins(rep);
            rep[0] = 0x1Fu;
            break;
        default:
            break;
    }
    ep0_send(rep, 64u, wLength);
}

static void handle_set_feature(const uint8_t *data, uint16_t len) {
    if (len < 2u) return;
    uint8_t rid = data[0];
    /* Bootloader requests are honoured even before the engine is attached. */
    if ((rid == WATCHMAN_FEAT_COMMAND && (data[1] == 0x90u || data[1] == 0x8Eu)) ||
        (rid == 0x04u && data[1] == 0x90u) ||
        (rid == LR_HID_FEAT_CONTROL && data[1] == 0xFEu)) {
        g_reboot_bl_req = true;
        return;
    }
    if (!g_eng) { g_last_unknown_set = (uint16_t)((uint16_t)rid << 8 | data[1]); return; }
    if (rid == 0x1Du) {
        usb_hid_aux_command(data, len);
        return;
    }
    if (rid == LR_HID_FEAT_CONTROL && len >= 4u) {
        uint8_t cmd = data[1];
        uint8_t p0  = data[2];
        switch (cmd) {
            case LR_CMD_SET_OUTPUT_MODE:
                if (p0 <= LR_OUTPUT_DUAL) lr_engine_set_output_mode(g_eng, (lr_output_mode_t)p0);
                break;
            case LR_CMD_BASE_RECALIBRATE:
                lr_engine_clear_base_poses(g_eng);
                break;
            case LR_CMD_BASE_SAVE_FLASH:
                g_save_req = true; /* Flash erase/write runs in the main loop, not in the ISR */
                break;
            case LR_CMD_BASE_LOAD_FLASH:
                g_load_req = true; /* main loop: load, then lr_engine_stations_loaded */
                break;
            case LR_CMD_RESET_EKF:
                lr_engine_reset_ekf(g_eng);
                break;
            default:
                if (cmd >= 0x10u && cmd < 0x30u) app_debug_command(cmd, p0, (uint16_t)(data[3] | ((len > 4u) ? (uint16_t)((uint16_t)data[4] << 8) : (uint16_t)0u)));
                else g_last_unknown_set = (uint16_t)((uint16_t)rid << 8 | cmd);
                break;
        }
    } else if (rid == LR_HID_FEAT_BASE_INFO) {
        g_base_query_slot = data[1] % LR_MAX_BASES;
    } else {
        g_last_unknown_set = (uint16_t)((uint16_t)rid << 8 | data[1]);
    }
}

static void handle_setup(void) {
    uint8_t s[8];
    for (int i = 0; i < 8; i++) s[i] = (uint8_t)(UDP->FDR[0] & 0xFFu);
    uint8_t  bmReq   = s[0];
    uint8_t  bReq    = s[1];
    uint16_t wValue  = (uint16_t)s[2] | ((uint16_t)s[3] << 8);
    uint16_t wIndex  = (uint16_t)s[4] | ((uint16_t)s[5] << 8);
    uint16_t wLength = (uint16_t)s[6] | ((uint16_t)s[7] << 8);
    ep0_flush_stale_tx();
    UDP->CSR[0] = (UDP->CSR[0] | UDP_CSR_NO_EFFECT) & ~(UDP_CSR_TXCOMP | UDP_CSR_RX_DATA_B0 | UDP_CSR_STALLSENT);
    for (volatile int i = 0; i < 8; i++) {}

    if (bmReq & 0x80u) udp_csr_set(0, UDP_CSR_DIR);
    else               udp_csr_clr(0, UDP_CSR_DIR);
    udp_csr_clr(0, UDP_CSR_RXSETUP);

    if ((bmReq & 0x60u) == 0x00u) {
        if (bReq == 0x06u) {
            uint8_t dtype = (uint8_t)(wValue >> 8);
            uint8_t didx  = (uint8_t)(wValue & 0xFFu);
            if (dtype == 0x01u)      ep0_send(k_dev_desc, sizeof(k_dev_desc), wLength);
            else if (dtype == 0x02u) ep0_send(k_cfg_desc, sizeof(k_cfg_desc), wLength);
            else if (dtype == 0x03u) ep0_send_string(didx, wLength);
            else if (dtype == 0x22u) {
                if (wIndex == 0u)      ep0_send(k_hid_desc_if0, sizeof(k_hid_desc_if0), wLength);
                else if (wIndex == 1u) ep0_send(k_hid_desc_if1, sizeof(k_hid_desc_if1), wLength);
                else                   ep0_send(k_hid_desc_if2, sizeof(k_hid_desc_if2), wLength);
            } else {
                udp_csr_set(0, UDP_CSR_FORCESTALL);
            }
            return;
        }
        if (bReq == 0x05u) {
            uint8_t addr = (uint8_t)(wValue & 0x7Fu);
            if (bReq == 0x00u) { uint8_t z[2] = {0, 0}; ep0_send(z, 2, wLength); } else { ep0_send(NULL, 0, 0); }
            UDP->FADDR = (1u << 8) | addr;
            UDP->GLB_STAT |= (1u << 0);
            return;
        }
        if (bReq == 0x09u) {
            if (bReq == 0x00u) { uint8_t z[2] = {0, 0}; ep0_send(z, 2, wLength); } else { ep0_send(NULL, 0, 0); }
            UDP->GLB_STAT |= (1u << 1);
            UDP->CSR[1] = UDP_CSR_EPEDS | UDP_CSR_EPTYPE_INT_IN;
            UDP->CSR[2] = UDP_CSR_EPEDS | UDP_CSR_EPTYPE_INT_IN;
            UDP->CSR[3] = UDP_CSR_EPEDS | UDP_CSR_EPTYPE_INT_IN;
            g_configured = true;
            return;
        }
        if (bReq == 0x00u) { uint8_t z[2] = {0, 0}; ep0_send(z, 2, wLength); } else { ep0_send(NULL, 0, 0); }
    } else if ((bmReq & 0x60u) == 0x20u) {
        if (bReq == 0x01u) { /* HID GET_REPORT */
            handle_get_feature((uint8_t)(wValue & 0xFFu), wLength);
        } else if (bReq == 0x09u) { /* HID SET_REPORT */
            uint8_t buf[64];
            uint16_t got = 0;
            uint32_t tout = 200000u;
            while (got < wLength && got < 64u && tout--) {
                uint32_t csr = UDP->CSR[0];
                if (csr & UDP_CSR_RX_DATA_B0) {
                    uint16_t cnt = (uint16_t)((csr >> 16) & 0x7FFu);
                    for (uint16_t i = 0; i < cnt && got < 64u; i++) buf[got++] = (uint8_t)(UDP->FDR[0] & 0xFFu);
                    udp_csr_clr(0, UDP_CSR_RX_DATA_B0);
                    break;
                }
            }
            handle_set_feature(buf, got);
            if (bReq == 0x00u) { uint8_t z[2] = {0, 0}; ep0_send(z, 2, wLength); } else { ep0_send(NULL, 0, 0); }
        } else {
            if (bReq == 0x00u) { uint8_t z[2] = {0, 0}; ep0_send(z, 2, wLength); } else { ep0_send(NULL, 0, 0); }
        }
    }
}

void UDP_Handler(void) {
    usb_service();
}

void usb_hid_init(lr_engine_t *eng, const uint8_t *stored_conf_zlib, uint32_t stored_conf_len, uint16_t fpga_ver) {
    g_eng       = eng;
    g_conf_zlib = stored_conf_zlib;
    g_conf_len  = stored_conf_len;
    g_fpga_ver  = fpga_ver;
    g_configured = false;
    g_reboot_bl_req = false;

    /* Route PB10/PB11 to USB D-/D+ and select USB Device mode (UDP) in MATRIX (verified @ 0x0040a8e0) */
    *(volatile uint32_t *)(MATRIX_BASE + 0x114u) &= ~0x00000C00u; /* CCFG_SYSIO */
    *(volatile uint32_t *)(MATRIX_BASE + 0x120u) |=  0x00000001u; /* CCFG_USBMR = Device */

    PMC->PCER1 = (1u << (ID_UDP - 32u));
    /* The bootloader's USB stack may leave extra UDP interrupt sources enabled (SOF, suspend,
     * resume, wakeup). They are never acknowledged here, so drop them before enabling the IRQ;
     * otherwise UDP_Handler re-enters continuously and the main loop never runs. */
    nvic_disable_irq(ID_UDP);
    g_boot_imr = UDP->IMR;
    UDP->IDR = 0xFFFFFFFFu;
    /* Clean USB disconnect from Bootloader session so host re-enumerates freshly */
    UDP->TXVC  = (1u << 8); /* TXVDIS=1, PUON=0 */
    UDP->RST_EP = 0x3Fu;
    hal_delay_ms(30);
    UDP->RST_EP = 0u;
    UDP->ICR    = 0xFFFFFFFFu;
    UDP->CSR[0] = UDP_CSR_EPEDS | UDP_CSR_EPTYPE_CTRL;
    UDP->IER    = (1u << 0) | (1u << 12); /* EP0INT | ENDBUSRES */
    NVIC_IPR(ID_UDP) = 0x40u; /* Lower priority than SysTick */
    nvic_enable_irq(ID_UDP);
    UDP->TXVC   = (1u << 9); /* PUON=1, TXVDIS=0 */
}

bool usb_hid_configured(void) { return g_configured; }

bool usb_hid_send_ep(uint8_t ep, const void *data, uint16_t len) {
    if (!g_configured || ep < 1u || ep > 3u || len > 64u) return false;
    if (UDP->CSR[ep] & UDP_CSR_TXPKTRDY) return false;
    if (UDP->CSR[ep] & UDP_CSR_TXCOMP) udp_csr_clr(ep, UDP_CSR_TXCOMP);
    const uint8_t *p = (const uint8_t *)data;
    for (uint16_t i = 0; i < len; i++) UDP->FDR[ep] = p[i];
    udp_csr_set(ep, UDP_CSR_TXPKTRDY);
    return true;
}

uint32_t usb_hid_boot_imr(void) { return g_boot_imr; }

/* Called from the main loop. UDP_Handler services the same state, so keep the IRQ masked
 * while the main loop does it to avoid re-entering handle_setup() mid-transfer. */
void usb_hid_poll(void) {
    nvic_disable_irq(ID_UDP);
    usb_service();
    nvic_enable_irq(ID_UDP);
}

static void usb_service(void) {
    uint32_t isr = UDP->ISR;
    /* Acknowledge RXSUSP/RXRSM/EXTRSM/SOFINT/WAKEUP so none can stay pending. */
    if (isr & 0x00002F00u) UDP->ICR = isr & 0x00002F00u;
    if (isr & (1u << 12)) { /* ENDBUSRES */
        UDP->ICR = (1u << 12);
        UDP->GLB_STAT &= ~0x03u; /* clear FADDEN & CONFG */
        UDP->FADDR = (1u << 8);
        UDP->CSR[0] = UDP_CSR_EPEDS | UDP_CSR_EPTYPE_CTRL;
        UDP->IER = (1u << 0) | (1u << 12);
        g_configured = false;
    }
    if (UDP->CSR[0] & UDP_CSR_RXSETUP) {
        handle_setup();
    }
    if (UDP->CSR[0] & UDP_CSR_RX_DATA_B0) {
        udp_csr_clr(0, UDP_CSR_RX_DATA_B0);
    }
    if (UDP->CSR[0] & UDP_CSR_RX_DATA_B1) {
        udp_csr_clr(0, UDP_CSR_RX_DATA_B1);
    }
    if (UDP->CSR[0] & UDP_CSR_TXCOMP) {
        udp_csr_clr(0, UDP_CSR_TXCOMP);
    }
    if (UDP->CSR[0] & UDP_CSR_STALLSENT) {
        udp_csr_clr(0, UDP_CSR_STALLSENT | UDP_CSR_FORCESTALL);
    }

}


void usb_hid_set_diag(const lr_diag_t *diag) { g_diag = diag; }
bool usb_hid_reboot_requested(void) { return g_reboot_bl_req; }


