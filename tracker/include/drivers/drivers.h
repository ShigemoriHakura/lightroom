#ifndef LIGHTROOM_SAMG55_DRIVERS_H
#define LIGHTROOM_SAMG55_DRIVERS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "watchman_proto.h"
#include "lightroom_proto.h"
#include "radio_spi_proto.h"
#include "lr_engine.h"

/* iCE40HX8K Optical FPGA Driver */
typedef struct {
    uint16_t version;
    uint8_t  protocol;
    bool     demod_supported;
    bool     configured;
    bool     cdone;
    uint32_t pulse_packets;
    uint32_t demod_packets;
} ice40_state_t;

/* Timestamps are the FPGA's raw 24-bit 48 MHz counter; the application unwraps them
 * against the MCU clock (see app/timebase.h). */
typedef struct {
    uint8_t  port;
    uint16_t width_ticks;
    uint32_t ts24;
} ice40_pulse_t;

typedef struct {
    uint8_t  port;
    uint8_t  half_clock;
    uint32_t ts24;
    uint32_t lfsr_bits;
    uint32_t valid_mask;
} ice40_demod_t;

bool ice40_init(ice40_state_t *st);
bool ice40_read_reg(uint8_t reg, uint16_t *words, size_t nwords);
bool ice40_write_reg(uint8_t reg, uint16_t val);
bool ice40_write_regs(uint8_t reg, const uint16_t *words, size_t nwords);
void ice40_configure_optical(ice40_state_t *st, uint16_t bwd_config);
int  ice40_poll_pulses(ice40_state_t *st, ice40_pulse_t *out, int max_out);
int  ice40_poll_demod(ice40_state_t *st, ice40_demod_t *out, int max_out);

/* IMU driver: InvenSense MPU-6500 / ICM-2060x (original board table), BMI160 / LSM6D fallback */
#define IMU_ODR_HZ 1000u
typedef enum {
    IMU_NONE = 0, IMU_BMI160 = 1, IMU_LSM6D = 2,
    IMU_MPU6500 = 3, IMU_ICM20602 = 4, IMU_ICM20601 = 5
} imu_type_t;

typedef struct {
    imu_type_t type;
    bool       ok;
    uint8_t    chip_id;
    uint8_t    who_am_i;       /* raw WHO_AM_I(0x75) of the last probe */
    uint8_t    seq;
    uint16_t   cfg_readback;   /* range registers read back after setup */
    int16_t    temp_raw;
    uint32_t   sample_count;
    uint32_t   late_samples;   /* gaps longer than 1.5 sample periods */
    uint64_t   last_poll_t48;
    uint64_t   last_sample_t48;
} imu_state_t;

bool imu_init(imu_state_t *st);
/* Returns a new raw sample (chip frame, int16 counts) and the MCU 48 MHz time it was read. */
bool imu_poll_sample(imu_state_t *st, watchman_imu_sample_t *out, uint64_t *mcu_t48);

/* nRF52832 SPI3 Radio Bridge */
typedef struct {
    radio_air_proto_t air_proto;
    uint8_t           seq;
    bool              connected;
    uint32_t          tx_count;
    uint32_t          rx_count;
} radio_spi_state_t;

void radio_spi_init(radio_spi_state_t *st);
bool radio_spi_set_proto(radio_spi_state_t *st, radio_air_proto_t proto);
bool radio_spi_send_6dof(radio_spi_state_t *st, const lr_pose_hid_report_t *pose, uint8_t tracker_id);
bool radio_spi_send_watchman_raw(radio_spi_state_t *st, const uint8_t entry[29]);
bool radio_spi_poll_rx(radio_spi_state_t *st, radio_spi_frame_t *out);

/* SAMG55 UDP Full-Speed USB Composite HID (VID 0x28DE, PID 0x2300) */
/* USB serial string (iSerialNumber). Call before usb_hid_init(); default "LHR-LIGHTROOM". */
void usb_hid_set_serial(const char *serial);
void usb_hid_init(lr_engine_t *eng, const uint8_t *stored_conf_zlib, uint32_t stored_conf_len, uint16_t fpga_ver);
bool usb_hid_configured(void);
bool usb_hid_send_ep(uint8_t ep, const void *data, uint16_t len);
typedef struct {
    uint8_t  boot_stage;
    uint8_t  conf_ok;
    uint8_t  num_sensors;
    uint8_t  fpga_ok;
    uint16_t fpga_ver;
    uint8_t  fpga_proto;
    uint8_t  fpga_demod;
    uint8_t  imu_ok;
    uint8_t  imu_type;
    uint8_t  imu_id;
    uint8_t  reserved0;
    uint32_t uptime_ms;
    uint32_t imu_samples;
    uint32_t pulse_pkts;
    uint32_t demod_pkts;
    uint32_t ep1_tx_cnt;
    uint32_t ep2_tx_cnt;
    uint32_t conf_len;
    uint8_t  stored_head[12];
    uint8_t  desc_head[12];
} lr_diag_t;

void usb_hid_set_diag(const lr_diag_t *diag);
bool usb_hid_reboot_requested(void);
void usb_hid_poll(void);
uint32_t usb_hid_boot_imr(void); /* UDP->IMR left by the bootloader, before reset */
/* Last SET_REPORT the driver did not recognise (report id << 8 | first data byte), 0 = none. */
uint16_t usb_hid_last_unknown_set(void);
/* True once after the host asked for LR_CMD_BASE_SAVE_FLASH. */
bool usb_hid_take_save_request(void);
bool usb_hid_take_load_request(void);

/* Optional application hooks (weak defaults in drv_usb_hid.c):
 *   usb_hid_fill_aux()    Feature 0x1D GET (diagnostic image)
 *   usb_hid_aux_command() Feature 0x1D SET
 *   usb_hid_fill_status() Feature 0x1E GET (application status page) */
void usb_hid_fill_aux(uint8_t rep[64]);
void usb_hid_aux_command(const uint8_t *data, uint16_t len);
void usb_hid_fill_status(uint8_t rep[64]);
void usb_hid_fill_pins(uint8_t rep[64]);     /* Feature 0x1F GET */

#endif /* LIGHTROOM_SAMG55_DRIVERS_H */

