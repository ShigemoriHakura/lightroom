#ifndef LIGHTROOM_RADIO_SPI_PROTO_H
#define LIGHTROOM_RADIO_SPI_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * SAMG55 (SPI3 Master, 6 MHz) <-> nRF52832 (SPIS1 Slave) Transport Protocol
 *
 * Compatible with Valve Watchman SPI framing while adding extended Lightroom
 * commands for 6DOF payload frames and 1-to-N frequency-hopping TDMA mode.
 */

#define RADIO_SPI_MAX_FRAME_LEN      64u
#define RADIO_SPI_MAGIC_EXT          0xA5u

/* Standard Watchman Radio SPI Message IDs */
#define RADIO_MSG_NOP                0x00u
#define RADIO_MSG_TX_WATCHMAN_RAW    0x01u  /* 29B Watchman wireless packet */
#define RADIO_MSG_RX_DOWNLINK        0x02u  /* Downlink command from dongle/host */
#define RADIO_MSG_PAIR               0x03u  /* Enter pairing mode */
#define RADIO_MSG_CONNECT            0x04u  /* Connect to paired host */
#define RADIO_MSG_DISCONNECT         0x05u  /* Disconnect / sleep radio */
#define RADIO_MSG_FORGET_HOSTS       0x06u  /* Clear pairing table in nRF52 NVMC */
#define RADIO_MSG_SET_TX_POWER       0x07u  /* Set TX power dBm */
#define RADIO_MSG_GET_VERSION        0x08u  /* Query nRF52832 firmware version */
#define RADIO_MSG_GET_STATUS         0x09u  /* Link state, RSSI, channel, slot */

/* Extended Lightroom Radio SPI Message IDs (Phase 2 nRF52832 1-to-N Hopping) */
#define RADIO_MSG_EXT_SET_MODE       0x40u  /* Switch: Watchman ESB vs 1-to-N Hopping TDMA */
#define RADIO_MSG_EXT_TX_6DOF        0x41u  /* Transmit solved 6DOF pose packet */
#define RADIO_MSG_EXT_TX_RAW_OPTICAL 0x42u  /* Transmit raw optical+IMU packet over 1-to-N */
#define RADIO_MSG_EXT_TX_BASE_INFO   0x43u  /* Transmit solved base station pose */

typedef enum {
    RADIO_PROTO_WATCHMAN_ESB = 0, /* Original Valve Watchman 1-to-1 ESB */
    RADIO_PROTO_LR_HOP_TDMA  = 1  /* Lightroom 1-to-N Frequency-Hopping TDMA */
} radio_air_proto_t;

#pragma pack(push, 1)

typedef struct {
    uint8_t msg_id;
    uint8_t len;
    uint8_t seq;
    uint8_t flags;
    uint8_t payload[RADIO_SPI_MAX_FRAME_LEN - 4u];
} radio_spi_frame_t;

/* Compact over-the-air 6DOF packet (36 bytes, fits easily in single TDMA slot) */
typedef struct {
    uint8_t  pkt_type;        /* 0x01 = 6DOF pose */
    uint8_t  tracker_id;      /* Assigned 1-to-N tracker slot ID */
    uint8_t  seq;
    uint8_t  flags;           /* LR_FLAG_* */
    uint32_t timestamp_us;
    float    pos[3];          /* 12B */
    int16_t  quat_q15[4];     /* 8B normalized quaternion * 32767 */
    int16_t  vel_mm_s[3];     /* 6B linear velocity in mm/s */
    uint8_t  battery_pct;
    uint8_t  buttons;
} radio_ota_6dof_t;           /* 36 bytes */

#pragma pack(pop)

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_RADIO_SPI_PROTO_H */
