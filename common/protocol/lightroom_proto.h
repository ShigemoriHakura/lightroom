#ifndef LIGHTROOM_PROTO_H
#define LIGHTROOM_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Lightroom Extended Protocol (coexists cleanly with original Watchman HID 0x20..0x28).
 *
 * Output Modes (switchable at runtime via USB Feature 0x1A or Radio SPI command):
 *   LR_MODE_RAW_ONLY   : 100% original Watchman raw optical + IMU stream only
 *   LR_MODE_6DOF_ONLY  : On-MCU solved 6DOF pose + base station status only
 *   LR_MODE_DUAL       : Both original Watchman raw optical/IMU AND on-MCU 6DOF pose
 */
typedef enum {
    LR_OUTPUT_RAW_ONLY  = 0,
    LR_OUTPUT_6DOF_ONLY = 1,
    LR_OUTPUT_DUAL      = 2
} lr_output_mode_t;

/* Extended USB HID Report IDs (non-overlapping with Watchman 0x01..0x28) */
#define LR_HID_FEAT_CONTROL   0x1Au  /* GET/SET mode, base station calibration commands, status */
#define LR_HID_FEAT_BASE_INFO 0x1Bu  /* GET: query calibrated base station table entry */
#define LR_HID_IN_POSE_6DOF   0x2Au  /* IN (IF1): 64B real-time 6DOF pose + velocity + quality */
#define LR_HID_IN_BASE_POSE   0x2Bu  /* IN (IF1): 64B solved base station pose & OOTX info */

/* Control command codes inside LR_HID_FEAT_CONTROL (byte 1) */
#define LR_CMD_NOP                0x00u
#define LR_CMD_SET_OUTPUT_MODE    0x01u  /* param0 = lr_output_mode_t */
#define LR_CMD_BASE_RECALIBRATE   0x02u  /* clear runtime base poses & trigger auto-solve */
#define LR_CMD_BASE_SAVE_FLASH    0x03u  /* persist solved base poses to SAMG55 Flash */
#define LR_CMD_BASE_LOAD_FLASH    0x04u  /* reload base poses from SAMG55 Flash */
#define LR_CMD_RESET_EKF          0x05u  /* reset 6DOF EKF state */
#define LR_CMD_SET_RADIO_PROTO    0x06u  /* param0: 0=Watchman ESB, 1=Lightroom 1-to-N Hopping */

/* Tracking state flags in lr_pose_report_t.flags */
#define LR_FLAG_TRACKING_VALID    (1u << 0)
#define LR_FLAG_BASE_CALIBRATED   (1u << 1)
#define LR_FLAG_LH1_ACTIVE        (1u << 2)
#define LR_FLAG_LH2_ACTIVE        (1u << 3)
#define LR_FLAG_STILL             (1u << 4)
#define LR_FLAG_OPTICAL_DARK      (1u << 5)
#define LR_FLAG_IMU_VALID         (1u << 6)
#define LR_FLAG_DUAL_RAW_ENABLED  (1u << 7)

#pragma pack(push, 1)

/* 64-byte USB HID / Radio 6DOF Pose Report (Report ID 0x2A) */
typedef struct {
    uint8_t  report_id;       /* LR_HID_IN_POSE_6DOF (0x2A) */
    uint8_t  seq;             /* monotonic sequence counter */
    uint8_t  flags;           /* LR_FLAG_* bitmask */
    uint8_t  output_mode;     /* current lr_output_mode_t */
    uint32_t timestamp_us;    /* tracker timestamp in microseconds */
    float    pos[3];          /* world position (meters, Y-up) */
    float    quat[4];         /* world rotation quaternion [w, x, y, z] */
    float    vel[3];          /* world linear velocity (m/s) */
    float    ang_vel[3];      /* body angular velocity (rad/s) */
    uint16_t rms_urad;        /* optical residual RMS in microradians */
    uint8_t  visible_bases;   /* count of currently visible calibrated bases */
    uint8_t  total_bases;     /* count of known/calibrated bases */
    uint8_t  battery_pct;     /* 0..100 */
    uint8_t  buttons;         /* button bitmask */
    uint8_t  reserved[2];
} lr_pose_report_t; /* 1+1+1+1+4 + 12+16+12+12 + 2+1+1+1+1+2 = 68? Let's keep <= 64B! */

/* Compact 64-byte USB HID 6DOF Pose Report (exact 64 bytes for FS HID!) */
typedef struct {
    uint8_t  report_id;       /* 0: LR_HID_IN_POSE_6DOF (0x2A) */
    uint8_t  seq;             /* 1: sequence */
    uint8_t  flags;           /* 2: LR_FLAG_* */
    uint8_t  output_mode;     /* 3: lr_output_mode_t */
    uint32_t timestamp_us;    /* 4..7: tracker timestamp (us) */
    float    pos[3];          /* 8..19: world position (m, Y-up) */
    float    quat[4];         /* 20..35: world rotation [w, x, y, z] */
    float    vel[3];          /* 36..47: world linear velocity (m/s) */
    int16_t  ang_vel_mrad[3]; /* 48..53: body angular velocity (mrad/s, +-32 rad/s) */
    uint16_t rms_urad;        /* 54..55: fit RMS (urad) */
    uint8_t  visible_bases;   /* 56: visible calibrated bases */
    uint8_t  total_bases;     /* 57: total calibrated bases */
    uint8_t  battery_pct;     /* 58: 0..100 */
    uint8_t  buttons;         /* 59: button mask */
    uint32_t optical_count;   /* 60..63: accepted optical updates counter */
} lr_pose_hid_report_t;       /* Exact size: 64 bytes */

/* 64-byte Base Station Pose & OOTX Report (Report ID 0x2B / Feature 0x1B) */
typedef struct {
    uint8_t  report_id;       /* 0: LR_HID_IN_BASE_POSE (0x2B) */
    uint8_t  slot;            /* 1: 0..15=LH2 ch1..16, 16..17=LH1 B/C */
    uint8_t  gen;             /* 2: 1=LH1.0, 2=LH2.0 */
    uint8_t  state;           /* 3: bit0=has_ootx, bit1=has_pose, bit2=active */
    uint32_t serial_id;       /* 4..7: base station hardware ID from OOTX */
    float    pos[3];          /* 8..19: WorldFromBase position (m) */
    float    quat[4];         /* 20..35: WorldFromBase rotation [w, x, y, z] */
    int8_t   accel_dir[3];    /* 36..38: base accelerometer gravity vector (OOTX) */
    uint8_t  ootx_pct;        /* 39: OOTX reception progress 0..100 */
    uint16_t calib_rms_urad;  /* 40..41: base calibration fit RMS (urad) */
    uint16_t fw_version;      /* 42..43: base firmware version */
    uint32_t sync_count;      /* 44..47: received sync frames */
    uint32_t angle_count;     /* 48..51: received sweep angles */
    uint16_t pose_updates;    /* 52..53: times the stored pose was moved by universe maintenance */
    uint8_t  reset_count;     /* 54: OOTX reset ("unlock") counter, 0xFF = not known yet */
    uint8_t  db_flags;        /* 55: bit0 pending pose, bit1 suspect, bit2 relationship done this session */
    uint16_t pose_sigma_urad; /* 56..57: sqrt of the accumulated pose variance (urad) */
    uint8_t  reserved[6];     /* 58..63 */
} lr_base_hid_report_t;       /* Exact size: 64 bytes */

/* 64-byte Control Feature Report (Report ID 0x1A) */
typedef struct {
    uint8_t  report_id;       /* 0: LR_HID_FEAT_CONTROL (0x1A) */
    uint8_t  cmd;             /* 1: LR_CMD_* */
    uint8_t  param0;          /* 2: command argument 0 */
    uint8_t  param1;          /* 3: command argument 1 */
    uint8_t  output_mode;     /* 4: active lr_output_mode_t (readback) */
    uint8_t  radio_proto;     /* 5: 0=Watchman, 1=Lightroom 1-to-N */
    uint8_t  flags;           /* 6: LR_FLAG_* */
    uint8_t  cal_base_count;  /* 7: number of calibrated base stations */
    uint8_t  reserved[56];    /* 8..63 */
} lr_control_feature_t;       /* Exact size: 64 bytes */

#pragma pack(pop)

typedef char lr_check_pose_size[(sizeof(lr_pose_hid_report_t) == 64) ? 1 : -1];
typedef char lr_check_base_size[(sizeof(lr_base_hid_report_t) == 64) ? 1 : -1];
typedef char lr_check_ctrl_size[(sizeof(lr_control_feature_t) == 64) ? 1 : -1];

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_PROTO_H */
