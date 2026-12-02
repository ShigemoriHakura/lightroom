#ifndef LIGHTROOM_BOARD_TRACKER3_H
#define LIGHTROOM_BOARD_TRACKER3_H

#include <stdint.h>

/*
 * Verified Vive Tracker 3.0 / Watchman v3 ATSAMG55 Hardware Pin Map
 * Cross-verified against:
 *   1. HDK pcb_100835_core_module_ice40 schematic (602-100835-r03b_sch.pdf)
 *   2. Valve Watchman v3 Tracker board_config table @ 0x0043DC04
 *   3. Live Vive Tracker 3.0 (LHR-2FBFF859, HWID 0x84020109) config JSON
 *
 * IOPORT pin encoding: PA0..PA31 = 0..31, PB0..PB15 = 32..47
 *
 * Verified on LHR-2FBFF859 with the Lightroom application (2026-11-29):
 *   IMU MPU-6500 (WHO_AM_I 0x70) on SPI3, CS PB14; IMU INT on PA24 (toggles at the ODR);
 *   FPGA SPI5 (PA11/PA12/PA13/PA14) + this loader configure the iCE40 (CDONE, version 538).
 * NOT verified: the FPGA ready lines. The stock board table (pin-id pairs @ 0x0043D075) maps
 *   fpga demod-ready (id 25), id 26 and id 23 to GPIO-table indices 0x13/0x14/0x15 and the
 *   iCE40 loader to indices 0x14/0x15/0x16/0x17; the index -> PIO table is built in RAM at
 *   0x20006028, so the PIO numbers below for DREADY/DEMOD_RDY/RESET are still guesses.
 *   PA21 and PA22 toggle continuously while the application runs.
 */
#define PIN_PA(n)  ((uint8_t)(n))
#define PIN_PB(n)  ((uint8_t)(32u + (n)))

/* FLEXCOM0: Debug UART (460800 8N1) */
#define PIN_UART_RX             PIN_PA(9)   /* Periph A */
#define PIN_UART_TX             PIN_PA(10)  /* Periph A */
#define BOARD_UART_BAUD         460800u

/* FLEXCOM3 (SPI3): Shared bus for IMU (MPU-6500 on Tracker 3.0) + nRF52832 Radio */
#define PIN_SPI3_MOSI           PIN_PA(3)   /* Periph A */
#define PIN_SPI3_MISO           PIN_PA(4)   /* Periph A */
#define PIN_SPI3_SCLK           PIN_PB(13)  /* Periph A */
#define PIN_IMU_NCS             PIN_PB(14)  /* GPIO Out, active low */
#define PIN_NRF_NCS             PIN_PB(15)  /* GPIO Out, active low */
#define PIN_IMU_INT             PIN_PA(24)  /* GPIO In IRQ */
#define PIN_NRF_DREADY          PIN_PB(8)   /* GPIO In IRQ */
#define BOARD_IMU_SPI_INIT_HZ   1000000u
#define BOARD_IMU_SPI_FAST_HZ   10000000u
#define BOARD_NRF_SPI_HZ        6000000u

/* FLEXCOM5 (SPI5): iCE40HX8K Optical FPGA */
#define PIN_SPI5_MISO           PIN_PA(12)  /* Periph A */
#define PIN_SPI5_MOSI           PIN_PA(13)  /* Periph A */
#define PIN_SPI5_SCLK           PIN_PA(14)  /* Periph A */
#define PIN_FPGA_NCS            PIN_PA(11)  /* GPIO Out, active low */
#define PIN_FPGA_DREADY         PIN_PB(9)   /* GPIO In IRQ (Pulse FIFO ready) */
#define PIN_FPGA_DEMOD_RDY      PIN_PA(26)  /* GPIO In IRQ (LH2 Demod FIFO ready / Overflow) */
#define PIN_FPGA_RESET          PIN_PB(12)  /* GPIO Out */
#define PIN_FPGA_CORE_PWR_EN    PIN_PA(31)  /* GPIO Out */
#define PIN_ICE40_CRESET        PIN_PA(18)  /* GPIO Out, active low */
#define PIN_ICE40_CDONE         PIN_PA(25)  /* GPIO In */
#define BOARD_FPGA_SPI_HZ       10000000u

/* FLEXCOM2 (TWI2): Battery Charger + Fuel Gauge + RGB LED Driver */
#define PIN_TWI2_SCL            PIN_PA(5)   /* Periph A */
#define PIN_TWI2_SDA            PIN_PA(6)   /* Periph A */
#define I2C_ADDR_BQ24297        0x6Bu       /* Charger */
#define I2C_ADDR_BQ27520        0x55u       /* Fuel Gauge */
#define I2C_ADDR_LP5562         0x30u       /* RGB LED Driver */

/* Power / USB / UI */
#define PIN_BATTERY_INT         PIN_PB(4)
#define PIN_USB_VBUS_INT        PIN_PA(20)
#define PIN_HAPTIC_ENABLE       PIN_PA(15)
#define PIN_HAPTIC_PWM          PIN_PA(16)
#define PIN_SYS_BUTTON          PIN_PA(2)   /* pin_silego / button_function_5/6 */

/* Watchman v3 Flash Partition Addresses (512 KB Flash @ 0x00400000) */
#define FLASH_BASE_ADDR         0x00400000u
#define FLASH_BOOTLOADER_ADDR   0x00400000u
#define FLASH_APP_ADDR          0x00412000u
#define FLASH_ICE40_IMG_ADDR    0x00444000u
#define FLASH_ICE40_IMG_MAX     0x00014000u /* 80 KB */
#define FLASH_LR_BASES_ADDR     0x0047A000u /* 8 KB "data_store" partition (base poses) */
#define FLASH_STORED_CONF_ADDR  0x0047C000u /* 8 KB (factory zlib JSON) */
#define FLASH_DESCRIPTORS_ADDR  0x0047E000u /* 8 KB (Watchman partition table) */

#define BOARD_MCK_HZ            120000000u  /* 120 MHz Core / Peripheral Clock */

#endif /* LIGHTROOM_BOARD_TRACKER3_H */
