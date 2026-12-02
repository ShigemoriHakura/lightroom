#ifndef LIGHTROOM_WATCHMAN_PROTO_H
#define LIGHTROOM_WATCHMAN_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Valve / HTC Vive Tracker 3.0 USB identifiers */
#define WATCHMAN_USB_VID             0x28DEu
#define WATCHMAN_USB_PID_TRACKER3    0x2300u
#define WATCHMAN_USB_PID_DONGLE      0x2102u

/* 48 MHz hardware timebase shared across FPGA optical & IMU timestamps */
#define WATCHMAN_TICK_HZ             48000000.0
#define WATCHMAN_TICK_HZ_U32         48000000u

/* USB HID Interface Numbers (PID 0x2300 Composite Device) */
#define WATCHMAN_IF_IMU              0u  /* IMU input + Feature reports */
#define WATCHMAN_IF_OPTICAL          1u  /* Optical input (LH1/LH2) + 6DOF ext */
#define WATCHMAN_IF_CONTROLLER       2u  /* Buttons / Haptics / Battery */

/* Standard Watchman USB HID Report IDs */
#define WATCHMAN_FEAT_IMU_RANGES     0x01u  /* GET: [0]=0x01, [1]=gyro_mode, [2]=accel_mode */
#define WATCHMAN_FEAT_FW_VERSION     0x05u  /* GET: firmware version/build/FPGA/radio info */
#define WATCHMAN_FEAT_CONFIG_START   0x10u  /* GET: reset stored_conf read cursor */
#define WATCHMAN_FEAT_CONFIG_CHUNK   0x11u  /* GET: read next <=62B chunk of zlib stored_conf */
#define WATCHMAN_FEAT_LIGHT_MODE     0x12u  /* SET: switch optical subprotocol / light mode */
#define WATCHMAN_FEAT_COMMAND        0xFFu  /* SET: watchman command (reboot, poweroff, pair, haptic) */

/* Wired Input Reports */
#define WATCHMAN_IN_WIRED_IMU        0x20u  /* IF 0: 3x 17B IMU samples = 52B */
#define WATCHMAN_IN_WIRELESS_1       0x23u  /* Wireless Watchman 1x 29B entry */
#define WATCHMAN_IN_WIRELESS_2       0x24u  /* Wireless Watchman 2x 29B entries */
#define WATCHMAN_IN_LH1_PULSE        0x25u  /* IF 1: up to 9x 7B LH1 raw pulses = 64B */
#define WATCHMAN_IN_WIRELESS_STATUS  0x26u  /* Wireless status / disconnect */
#define WATCHMAN_IN_LH2_DEMOD        0x27u  /* IF 1: up to 5x 12B LH2 SOB demod events = 61B */
#define WATCHMAN_IN_CONTROLLER       0x28u  /* IF 2: controller/button/battery state */

/* Watchman IMU range modes (Feature 0x01) */
#define WATCHMAN_GYRO_RANGE_250DPS   0u
#define WATCHMAN_GYRO_RANGE_500DPS   1u
#define WATCHMAN_GYRO_RANGE_1000DPS  2u
#define WATCHMAN_GYRO_RANGE_2000DPS  3u  /* Tracker 3.0 default */

#define WATCHMAN_ACCEL_RANGE_2G      0u
#define WATCHMAN_ACCEL_RANGE_4G      1u
#define WATCHMAN_ACCEL_RANGE_8G      2u  /* Tracker 3.0 default */
#define WATCHMAN_ACCEL_RANGE_16G     3u

#pragma pack(push, 1)

/* Wired IMU sample (17 bytes, 3 samples per 0x20 report) */
typedef struct {
    int16_t  acc[3];
    int16_t  gyro[3];
    uint32_t timestamp_48mhz;
    uint8_t  seq;
} watchman_imu_sample_t;

typedef struct {
    uint8_t               report_id; /* WATCHMAN_IN_WIRED_IMU (0x20) */
    watchman_imu_sample_t samples[3];
    uint8_t               pad[12];
} watchman_imu_report_t;

/* Wired Lighthouse 1.0 raw pulse record (7 bytes, 9 per 0x25 report) */
typedef struct {
    uint8_t  sensor_id;       /* 0..31, 0xFF = empty slot */
    uint16_t length_ticks;    /* pulse duration in 48 MHz ticks */
    uint32_t timestamp_48mhz; /* rising edge timestamp in 48 MHz ticks */
} watchman_lh1_pulse_t;

typedef struct {
    uint8_t              report_id; /* WATCHMAN_IN_LH1_PULSE (0x25) */
    watchman_lh1_pulse_t pulses[9];
} watchman_lh1_report_t;

/* Wired Lighthouse 2.0 Sync-on-Beam raw demod record (12 bytes, 5 per 0x27 report)
 * Matches iCE40 FPGA reg 0x38 FIFO format & live Tracker 3.0 HID report 0x27 */
typedef struct {
    uint8_t  sensor_flags;    /* bits[4:0]=sensor_id (0..31), bit[5]=half_clock, bit[7]=valid/flag */
    uint32_t timestamp_48mhz; /* 48 MHz timestamp (unwrapped from FPGA 24-bit) */
    uint32_t bits;            /* 32-bit demodulated LFSR bitstream */
    uint32_t mask;            /* 32-bit valid bit mask (0 = empty) -- note wire uses 3 bytes or 4 bytes */
} watchman_lh2_demod_unpacked_t;

typedef struct {
    uint8_t  sensor_id;       /* byte 0: bit[4:0]=port, bit[7]=flag/half_clock */
    uint32_t timestamp_48mhz; /* bytes 1..4: 48 MHz timestamp */
    uint32_t lfsr_bits;       /* bytes 5..8: MSB-first 32-bit demodulated LFSR bits */
    uint32_t valid_mask;      /* bytes 9..12: 32-bit valid bit mask (e.g. 0xFFFFFFFC) */
} watchman_lh2_wire_rec_t;    /* Verified exact 13 bytes on live Tracker 3.0 */

typedef struct {
    uint8_t                 report_id; /* WATCHMAN_IN_LH2_DEMOD (0x27) */
    watchman_lh2_wire_rec_t recs[4];   /* 4 x 13 = 52 bytes */
    uint8_t                 pad[11];   /* total = 64 bytes */
} watchman_lh2_report_t;

/* Wireless Watchman 29-byte compressed stream entry (Report 0x23 / 0x24) */
typedef struct {
    uint8_t report_id; /* 0x23 */
    uint8_t entry[29];
} watchman_wireless_single_t;

#pragma pack(pop)

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_WATCHMAN_PROTO_H */

