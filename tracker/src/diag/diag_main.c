#include "hal.h"
#include "drivers.h"
#include "lr_engine.h"
#include <stddef.h>
#include <string.h>

/*
 * Diagnostic application for Vive Tracker 3.0 (Watchman v3, SAMG55).
 *
 * The original Valve firmware's Tracker board table puts an InvenSense IMU on spi3
 * ("imu_mpu6500" @ 1 MHz, "imu_mpu6500_fast" @ 20 MHz, CS = PB14) next to the nRF52
 * ("radio" @ 6 MHz, CS = PB15). The mpu6500 driver accepts MPU-6500 (0x70) and
 * ICM-20602 (0x12) WHO_AM_I values. BMI160 / LSM6D are probed only as fallbacks.
 *
 * Feature report 0x1C layout v3 (offsets into lr_diag_t, report byte = offset + 1):
 *   0  boot_stage            1  charger REG09 (faults)   2  SPI3 local-loopback rx (expect 0xA5)
 *   3  fpga_ok   4-5 fpga_ver   6 fpga_proto   7 fpga_demod
 *   8  imu_ok    9  imu_type  10 BMI160 CHIP_ID (raw)  11 I2C ack bits
 *   12-15 uptime_ms
 *   16 layout version (2)
 *   17 WHO_AM_I(0x75) before FPGA power   18 after FPGA power (PA31 on)
 *   19 WHO_AM_I live (re-read every 500 ms)  20 WHO_AM_I via GPIO bit-bang, mode 0
 *   21 WHO_AM_I via bit-bang, mode 3        22 flags: bit0 bit-bang transport in use,
 *      bit1 WHO_AM_I @ SPI mode 3 valid, bit2 WHO_AM_I @ 250 kHz valid,
 *      bit3 PA16 driven high (Tracker board table: GPIO output, default high)
 *   Byte 18 is read with the FPGA rail on but before PA16 is driven; bytes 19-21 and the MISO
 *   test are taken after PA16 is high.
 *   23 MISO pin test bits (see below)
 *   24-25 live probe count   26-27 live probes with a valid WHO_AM_I
 *   28-33 accel x/y/z raw (int16 LE)   34-39 gyro x/y/z raw (int16 LE)
 *   40 charger REG08  41 charger REG0A (part)  42 gauge 0x20 (StateOfCharge)  43 LP5562 reg 0x00
 *   44-45 UDP->IMR left by the bootloader (LE, low 16 bits; bits 8..13 set = unacked IRQ sources)
 *   46 SPI3 pin mux: bit0..2 PIO owns PA3/PA4/PB13 (PSR=1, should be 0),
 *      bit3..5 ABCDSR[0] PA3/PA4/PB13, bit6 any ABCDSR[1]   47 FLEXCOM3 MR
 *   48 SPI3 MR low byte  49 SPI3 CSR0 low byte  50 SPI3 SCBR  51 SPI3 SR low byte
 *   52 LSM6D WHO_AM_I  53 nRF status  54 IMU INT level (live)  55 nRF DREADY
 *   56 CDONE  57 FPGA DREADY  58 FPGA DEMOD_RDY  59 button  60 VBUS
 *   61 WHO_AM_I(0x75) raw first probe  62 rx[0] (address-phase byte) of live 0x75 read
 *
 * MISO test bits (PA4 temporarily switched to GPIO input, no clocks sent):
 *   bit0 level, both CS high, pull-up      bit1 level, both CS high, pull-down
 *   bit2 level, IMU CS low,  pull-up       bit3 level, IMU CS low,  pull-down
 *   bit7 test executed
 */

#define BQ24297_ADDR      0x6Bu
#define BQ27520_ADDR      0x55u
#define BQ27520_ROM_ADDR  0x0Bu
#define LP5562_ADDR       0x30u

#define INV_REG_CONFIG        0x1Au
#define INV_REG_GYRO_CONFIG   0x1Bu
#define INV_REG_ACCEL_CONFIG  0x1Cu
#define INV_REG_ACCEL_XOUT_H  0x3Bu
#define INV_REG_PWR_MGMT_1    0x6Bu
#define INV_REG_PWR_MGMT_2    0x6Cu
#define INV_REG_WHO_AM_I      0x75u

#define DIAG_LAYOUT_VERSION   3u
#define OFF_LAYOUT      16u
#define OFF_WHO_PRE     17u
#define OFF_WHO_POST    18u
#define OFF_WHO_LIVE    19u
#define OFF_WHO_BB0     20u
#define OFF_WHO_BB3     21u
#define OFF_FLAGS       22u
#define OFF_MISO_TEST   23u
#define OFF_PROBE_CNT   24u
#define OFF_PROBE_OK    26u
#define OFF_ACCEL       28u
#define OFF_GYRO        34u

/* The repurposed area must stay inside the unused diag counters (offsets 16..39). */
typedef char diag_layout_check1[(offsetof(lr_diag_t, imu_samples) == 16u) ? 1 : -1];
typedef char diag_layout_check2[(offsetof(lr_diag_t, stored_head) == 40u) ? 1 : -1];
typedef char diag_layout_check3[(offsetof(lr_diag_t, desc_head) == 52u) ? 1 : -1];

static lr_diag_t g_diag;

/* USB SOF vs local millisecond timebase: the host's frame clock is exactly 1 kHz, so the ratio
 * gives MCK error in ppm; FRM_ERR counts corrupted SOF packets (USB signal/clock trouble). */
static uint32_t g_sof_frames = 0u, g_sof_ms = 0u, g_sof_samples = 0u, g_sof_err = 0u;

/* IMU pin hold for supply measurements (Feature 0x1D SET_REPORT, byte 1 = command):
 *   0x01 release: stop IMU traffic, IMU CS / SCK / MOSI as inputs with pull-down, so nothing
 *        can back-feed the IMU through its pins; measure IMU VDD/VDDIO in this state.
 *   0x02 drive IMU CS high (idle state) with SCK/MOSI released.
 *   0x03 scope: continuous hardware-SPI WHO_AM_I reads (1 MHz) on CS/SCK/MOSI/MISO.
 *   0x04 scope: GPIO square waves, SCK 10 kHz, MOSI 5 kHz, IMU CS 2.5 kHz, MISO 1.25 kHz.
 *        MISO is driven open-drain (low or released) so it cannot fight the IMU's SDO driver.
 *   0x05 nRF52 probe: every 2 ms a 32-byte all-zero transfer with nRF CSN (PB15) at 1 MHz.
 *        Report 0x1C bytes 28..39 = first 12 MISO bytes of the last transfer, 24..25 =
 *        transfers, 26..27 = transfers whose MISO bytes were not all identical.
 *        Page 0x1D bytes 61..63 + 0x1C bytes 44..51 hold the first 11 MISO bytes of the most
 *        recent varied transfer, with its transfer index (u16) in 0x1D bytes 57..58.
 *   0x00 restore normal SPI operation and live probing. */
static volatile uint8_t g_pin_hold = 0u;
static uint8_t  g_nrf_varied[11];
static uint16_t g_nrf_varied_idx = 0u;
static volatile uint8_t g_pin_hold_req = 0xFFu;

void usb_hid_aux_command(const uint8_t *data, uint16_t len) {
    if (len >= 2u && data[1] <= 5u) g_pin_hold_req = data[1];
}

static void imu_pins_pulldown_input(uint8_t pin) {
    sam_pio_t *p = (pin < 32u) ? PIOA : PIOB;
    uint32_t m = 1u << (pin & 31u);
    p->ODR = m;
    p->PUDR = m;
    p->PPDER = m;
    p->PER = m;
}

static void imu_pins_normal(uint8_t pin) {
    sam_pio_t *p = (pin < 32u) ? PIOA : PIOB;
    p->PPDDR = 1u << (pin & 31u);
}

static void miso_open_drain(bool on) {
    const uint32_t m = 1u << (PIN_SPI3_MISO & 31u);
    if (on) {
        PIOA->PPDDR = m;
        PIOA->PUER = m;
        PIOA->MDER = m;   /* multi-drive = open drain */
        PIOA->SODR = m;   /* released */
        PIOA->OER = m;
        PIOA->PER = m;
    } else {
        PIOA->ODR = m;
        PIOA->MDDR = m;
        PIOA->PUER = m;
        hal_pio_set_periph(PIN_SPI3_MISO, PIO_PERIPH_A);
    }
}

static void apply_pin_hold(uint8_t mode) {
    miso_open_drain(mode == 4u);
    imu_pins_normal(PIN_IMU_NCS);
    imu_pins_normal(PIN_SPI3_SCLK);
    imu_pins_normal(PIN_SPI3_MOSI);
    if (mode == 0u || mode == 3u || mode == 5u) {
        hal_pio_set_output(PIN_IMU_NCS, true);
        hal_pio_set_periph(PIN_SPI3_SCLK, PIO_PERIPH_A);
        hal_pio_set_periph(PIN_SPI3_MOSI, PIO_PERIPH_A);
        hal_spi_set_speed(SPI3, BOARD_IMU_SPI_INIT_HZ, 0u);
    } else if (mode == 4u) {
        hal_pio_set_output(PIN_IMU_NCS, true);
        hal_pio_set_output(PIN_SPI3_SCLK, false);
        hal_pio_set_output(PIN_SPI3_MOSI, false);
    } else {
        imu_pins_pulldown_input(PIN_SPI3_SCLK);
        imu_pins_pulldown_input(PIN_SPI3_MOSI);
        if (mode == 1u) imu_pins_pulldown_input(PIN_IMU_NCS);
        else            hal_pio_set_output(PIN_IMU_NCS, true);
    }
    g_pin_hold = mode;
}

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

/* Feature 0x1D page layout (report byte offsets):
 *   1 page version (1)  2 clock flags (bit0 PLLA/MCK reprogrammed, bit1 PLLB reprogrammed,
 *   bit2 SLCK switched to crystal)
 *   3..26 bootloader MCKR, PLLAR, PLLBR, USB, PMC_SR, SUPC_SR (u32 LE each)
 *   27..42 current MCKR, PLLAR, PLLBR, USB
 *   43..46 SOF frames counted  47..50 local ms elapsed  51..54 SOF samples  55..58 FRM_ERR samples
 *   59 IMU pin hold mode (0 normal, 1 released, 2 CS high only, 3 SPI loop, 4 square waves)
 *   60 IMU CS pin level */
void usb_hid_fill_aux(uint8_t rep[64]) {
    rep[1] = 1u;
    rep[2] = g_clock_boot.flags;
    put32(&rep[3],  g_clock_boot.mckr);
    put32(&rep[7],  g_clock_boot.pllar);
    put32(&rep[11], g_clock_boot.pllbr);
    put32(&rep[15], g_clock_boot.usb);
    put32(&rep[19], g_clock_boot.pmc_sr);
    put32(&rep[23], g_clock_boot.supc_sr);
    put32(&rep[27], PMC->MCKR);
    put32(&rep[31], PMC->CKGR_PLLAR);
    put32(&rep[35], PMC->CKGR_PLLBR);
    put32(&rep[39], PMC->USB);
    put32(&rep[43], g_sof_frames);
    put32(&rep[47], g_sof_ms);
    put32(&rep[51], g_sof_samples);
    put32(&rep[55], g_sof_err);
    rep[59] = g_pin_hold;
    rep[60] = hal_pio_read(PIN_IMU_NCS) ? 1u : 0u;
    if (g_pin_hold == 5u) {
        rep[55] = 0u; rep[56] = 0u;
        rep[57] = (uint8_t)g_nrf_varied_idx;
        rep[58] = (uint8_t)(g_nrf_varied_idx >> 8);
        memcpy(&rep[61], g_nrf_varied, 3u);
    }
}

static uint8_t *diag_raw(void) { return (uint8_t *)&g_diag; }

static void diag_put16(size_t off, uint16_t v) {
    diag_raw()[off]      = (uint8_t)(v & 0xFFu);
    diag_raw()[off + 1u] = (uint8_t)(v >> 8);
}

static uint8_t i2c_read(uint8_t addr, uint8_t reg, uint8_t *value) {
    *value = 0u;
    return hal_twi2_read_reg(addr, reg, value) ? 1u : 0u;
}

static uint8_t spi3_read_id(uint8_t cs, uint8_t reg) {
    uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0u };
    uint8_t rx[2] = { 0u, 0u };
    hal_spi_transfer(SPI3, cs, tx, rx, sizeof(tx));
    return rx[1];
}

/* GPIO bit-bang SPI on the same pins, used to tell a FLEXCOM3 mux/config problem apart
 * from a wiring/IMU problem. ~100 kHz, MSB first. */
static bool g_use_bitbang = false;

static void bb_pins_gpio(uint8_t mode) {
    hal_pio_set_output(PIN_SPI3_SCLK, (mode & 2u) != 0u);
    hal_pio_set_output(PIN_SPI3_MOSI, false);
    hal_pio_set_input(PIN_SPI3_MISO, true);
}

static void bb_pins_periph(void) {
    hal_pio_set_periph(PIN_SPI3_MOSI, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI3_MISO, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI3_SCLK, PIO_PERIPH_A);
}

static void bb_transfer(uint8_t mode, const uint8_t *tx, uint8_t *rx, size_t len) {
    const bool cpol = (mode & 2u) != 0u;
    const bool cpha = (mode & 1u) != 0u;
    hal_pio_write(PIN_SPI3_SCLK, cpol);
    hal_pio_write(PIN_IMU_NCS, false);
    hal_delay_us(5u);
    for (size_t i = 0u; i < len; i++) {
        uint8_t out = tx ? tx[i] : 0u, in = 0u;
        for (int b = 7; b >= 0; b--) {
            bool bit = ((out >> b) & 1u) != 0u;
            if (!cpha) {
                hal_pio_write(PIN_SPI3_MOSI, bit);
                hal_delay_us(4u);
                hal_pio_write(PIN_SPI3_SCLK, !cpol);
                in = (uint8_t)((in << 1) | (hal_pio_read(PIN_SPI3_MISO) ? 1u : 0u));
                hal_delay_us(4u);
                hal_pio_write(PIN_SPI3_SCLK, cpol);
            } else {
                hal_pio_write(PIN_SPI3_SCLK, !cpol);
                hal_pio_write(PIN_SPI3_MOSI, bit);
                hal_delay_us(4u);
                hal_pio_write(PIN_SPI3_SCLK, cpol);
                in = (uint8_t)((in << 1) | (hal_pio_read(PIN_SPI3_MISO) ? 1u : 0u));
                hal_delay_us(4u);
            }
        }
        if (rx) rx[i] = in;
    }
    hal_delay_us(5u);
    hal_pio_write(PIN_IMU_NCS, true);
    hal_delay_us(5u);
}

static uint8_t bb_read_reg(uint8_t mode, uint8_t reg) {
    uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0u };
    uint8_t rx[2] = { 0u, 0u };
    bb_pins_gpio(mode);
    bb_transfer(mode, tx, rx, 2u);
    bb_pins_periph();
    return rx[1];
}

/* IMU register transport: FLEXCOM3 SPI normally, bit-bang (mode 0) if only that works. */
static void imu_xfer(const uint8_t *tx, uint8_t *rx, size_t len) {
    if (g_use_bitbang) {
        bb_pins_gpio(0u);
        bb_transfer(0u, tx, rx, len);
        bb_pins_periph();
    } else {
        hal_spi_transfer(SPI3, PIN_IMU_NCS, tx, rx, len);
    }
}

/* SPI3 local loopback (MR.LLB): checks the FLEXCOM3 SPI core independent of the pins. */
static uint8_t spi3_loopback(void) {
    uint32_t mr = SPI3->MR;
    SPI3->MR = mr | (1u << 7);
    uint8_t tx = 0xA5u, rx = 0u;
    hal_spi_transfer(SPI3, PIN_IMU_NCS, &tx, &rx, 1u);
    SPI3->MR = mr;
    return rx;
}

static uint8_t spi3_mux_bits(void) {
    const uint32_t ma = (1u << (PIN_SPI3_MOSI & 31u)), mi = (1u << (PIN_SPI3_MISO & 31u));
    const uint32_t mk = (1u << (PIN_SPI3_SCLK & 31u));
    uint8_t v = 0u;
    if (PIOA->PSR & ma) v |= 0x01u;
    if (PIOA->PSR & mi) v |= 0x02u;
    if (PIOB->PSR & mk) v |= 0x04u;
    if (PIOA->ABCDSR[0] & ma) v |= 0x08u;
    if (PIOA->ABCDSR[0] & mi) v |= 0x10u;
    if (PIOB->ABCDSR[0] & mk) v |= 0x20u;
    if ((PIOA->ABCDSR[1] & (ma | mi)) || (PIOB->ABCDSR[1] & mk)) v |= 0x40u;
    return v;
}

static uint8_t inv_read_who(uint8_t *addr_phase) {
    uint8_t tx[2] = { (uint8_t)(INV_REG_WHO_AM_I | 0x80u), 0u };
    uint8_t rx[2] = { 0u, 0u };
    imu_xfer(tx, rx, sizeof(tx));
    if (addr_phase) *addr_phase = rx[0];
    return rx[1];
}

static void inv_write(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    imu_xfer(tx, NULL, sizeof(tx));
}

static uint16_t spi5_read_reg(uint8_t reg) {
    uint8_t tx[4] = { (uint8_t)(reg | 0x80u), 0u, 0u, 0u };
    uint8_t rx[4] = { 0u, 0u, 0u, 0u };
    hal_spi_transfer(SPI5, PIN_FPGA_NCS, tx, rx, sizeof(tx));
    return ((uint16_t)rx[2] << 8) | rx[3];
}

static uint8_t nrf_read_status(void) {
    uint8_t tx[2] = { 0xFFu, 0u };
    uint8_t rx[2] = { 0u, 0u };
    hal_spi_transfer(SPI3, PIN_NRF_NCS, tx, rx, sizeof(tx));
    return rx[0];
}

/* MPU-6500 = 0x70, ICM-20602 = 0x12, ICM-20601 = 0x11 */
static uint8_t inv_type_from_id(uint8_t id) {
    if (id == 0x70u) return 3u;
    if (id == 0x12u) return 4u;
    if (id == 0x11u) return 5u;
    return 0u;
}

/* Sample PA4 (SPI3 MISO) as a plain GPIO input with no SPI clocks. A floating line follows
 * the selected pull; a line held low in both pull modes points to an unpowered IMU, a
 * short to ground, or a device actively driving it. */
static uint8_t miso_level(bool imu_cs_low, bool pulldown) {
    sam_pio_t *p = PIOA;
    const uint32_t m = 1u << (PIN_SPI3_MISO & 31u);
    p->ODR = m;
    if (pulldown) { p->PUDR = m; p->PPDER = m; }
    else          { p->PPDDR = m; p->PUER = m; }
    p->PER = m;
    if (imu_cs_low) hal_pio_write(PIN_IMU_NCS, false);
    hal_delay_us(200u);
    uint8_t level = hal_pio_read(PIN_SPI3_MISO) ? 1u : 0u;
    hal_pio_write(PIN_IMU_NCS, true);
    return level;
}

static uint8_t miso_pin_test(void) {
    typedef char miso_is_pioa[(PIN_SPI3_MISO < 32u) ? 1 : -1];
    (void)sizeof(miso_is_pioa);
    hal_pio_write(PIN_IMU_NCS, true);
    hal_pio_write(PIN_NRF_NCS, true);
    uint8_t bits = 0x80u;
    bits |= (uint8_t)(miso_level(false, false) << 0);
    bits |= (uint8_t)(miso_level(false, true)  << 1);
    bits |= (uint8_t)(miso_level(true,  false) << 2);
    bits |= (uint8_t)(miso_level(true,  true)  << 3);
    PIOA->PPDDR = 1u << (PIN_SPI3_MISO & 31u);
    PIOA->PUER  = 1u << (PIN_SPI3_MISO & 31u);
    hal_pio_set_periph(PIN_SPI3_MISO, PIO_PERIPH_A);
    return bits;
}

/* Wake the InvenSense part and configure +-8 g / +-2000 dps so raw samples can be read. */
static void inv_start(void) {
    inv_write(INV_REG_PWR_MGMT_1, 0x01u);   /* clear SLEEP, auto-select clock */
    hal_delay_ms(50u);
    inv_write(INV_REG_PWR_MGMT_2, 0x00u);   /* all axes on */
    inv_write(INV_REG_CONFIG, 0x01u);
    inv_write(INV_REG_GYRO_CONFIG, 0x18u);  /* +-2000 dps */
    inv_write(INV_REG_ACCEL_CONFIG, 0x10u); /* +-8 g */
    hal_delay_ms(20u);
}

static void inv_read_sample(void) {
    uint8_t tx[15];
    uint8_t rx[15];
    memset(tx, 0, sizeof(tx));
    tx[0] = (uint8_t)(INV_REG_ACCEL_XOUT_H | 0x80u);
    imu_xfer(tx, rx, sizeof(tx));
    /* Big-endian: ACCEL_X/Y/Z, TEMP, GYRO_X/Y/Z */
    for (size_t i = 0u; i < 3u; i++) {
        diag_put16(OFF_ACCEL + 2u * i, (uint16_t)(((uint16_t)rx[1u + 2u * i] << 8) | rx[2u + 2u * i]));
        diag_put16(OFF_GYRO  + 2u * i, (uint16_t)(((uint16_t)rx[9u + 2u * i] << 8) | rx[10u + 2u * i]));
    }
}

int main(void) {
    WDT->MR |= (1u << 15);
    memset(&g_diag, 0, sizeof(g_diag));
    g_diag.boot_stage = 1u;
    diag_raw()[OFF_LAYOUT] = DIAG_LAYOUT_VERSION;
    hal_clock_init();
    hal_pio_init();
    hal_twi2_init(100000u);

    hal_pio_set_input(PIN_SYS_BUTTON, true);
    hal_pio_set_input(PIN_USB_VBUS_INT, false);
    hal_pio_set_input(PIN_BATTERY_INT, true);

    /* I2C: BQ24297 charger, BQ27520 gauge (normal 0x55 / ROM mode 0x0B), LP5562 LED */
    uint8_t charger_status = 0u, charger_part = 0u, charger_fault = 0u;
    uint8_t battery_soc = 0u, gauge_rom = 0u, led_enable = 0u;
    uint8_t charger_ok = i2c_read(BQ24297_ADDR, 0x08u, &charger_status);
    uint8_t part_ok    = i2c_read(BQ24297_ADDR, 0x0Au, &charger_part);
    uint8_t gauge_ok   = i2c_read(BQ27520_ADDR, 0x20u, &battery_soc);
    uint8_t led_ok     = i2c_read(LP5562_ADDR, 0x00u, &led_enable);
    uint8_t fault_ok   = i2c_read(BQ24297_ADDR, 0x09u, &charger_fault);
    uint8_t rom_ok     = i2c_read(BQ27520_ROM_ADDR, 0x00u, &gauge_rom);
    g_diag.reserved0 = (uint8_t)((charger_ok ? 0x01u : 0u) | (part_ok ? 0x02u : 0u) |
                                 (gauge_ok ? 0x04u : 0u) | (led_ok ? 0x08u : 0u) |
                                 (fault_ok ? 0x10u : 0u) | (rom_ok ? 0x20u : 0u));
    g_diag.conf_ok     = charger_fault;
    (void)gauge_rom;
    g_diag.stored_head[0] = charger_status;
    g_diag.stored_head[1] = charger_part;
    g_diag.stored_head[2] = battery_soc;
    g_diag.stored_head[3] = led_enable;

    /* SPI3: IMU (PB14) + nRF52 (PB15). First probe happens with FPGA core power still off. */
    hal_pio_set_periph(PIN_SPI3_MOSI, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI3_MISO, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI3_SCLK, PIO_PERIPH_A);
    hal_pio_set_output(PIN_IMU_NCS, true);
    hal_pio_set_output(PIN_NRF_NCS, true);
    hal_pio_set_input(PIN_IMU_INT, false);
    hal_pio_set_input(PIN_NRF_DREADY, false);
    hal_spi_init(SPI3, FLEXCOM3_BASE, ID_FLEXCOM3, BOARD_IMU_SPI_INIT_HZ, 0u);
    hal_delay_ms(5u);
    uint8_t who_pre = inv_read_who(NULL);
    (void)spi3_read_id(PIN_IMU_NCS, 0x7Fu); /* BMI160 SPI-mode wake (harmless on others) */
    hal_delay_ms(2u);
    uint8_t bmi_id = spi3_read_id(PIN_IMU_NCS, 0x00u);
    uint8_t lsm_id = spi3_read_id(PIN_IMU_NCS, 0x0Fu);
    uint8_t nrf_status = nrf_read_status();
    diag_raw()[OFF_WHO_PRE] = who_pre;
    g_diag.imu_id = bmi_id;
    g_diag.desc_head[0] = lsm_id;
    g_diag.desc_head[1] = nrf_status;
    g_diag.desc_head[9] = who_pre;
    g_diag.desc_head[3] = hal_pio_read(PIN_NRF_DREADY);
    g_diag.boot_stage = 2u;

    /* FPGA: this powers the FPGA core (PA31), loads the bitstream and releases reset. */
    ice40_state_t fpga;
    bool fpga_configured = ice40_init(&fpga);
    g_diag.fpga_ver   = fpga.version;
    g_diag.fpga_proto = fpga.protocol;
    g_diag.fpga_demod = fpga.demod_supported ? 1u : 0u;
    g_diag.fpga_ok    = fpga_configured ? 1u : 0u;
    uint16_t fpga_regs[4] = { 0u, 0u, 0u, 0u };
    if (fpga_configured) {
        for (uint8_t i = 0u; i < 4u; i++) fpga_regs[i] = spi5_read_reg((uint8_t)(0x10u + i));
    }
    (void)fpga_regs;
    g_diag.boot_stage = 3u;

    /* Second IMU probe with the FPGA rail up, plus SPI mode / speed variants. */
    hal_delay_ms(20u);
    uint8_t who_post = inv_read_who(NULL);

    /* The original Tracker 3.0 board table configures PA16 as a GPIO output that starts high
     * (the Index controller table uses it as haptic PWM instead). Mirror that and give a
     * possibly switched IMU rail time to come up before the remaining probes. */
    hal_pio_set_output(PIN_HAPTIC_PWM, true);
    hal_delay_ms(60u);
    uint8_t who_pa16 = inv_read_who(NULL);
    hal_spi_set_speed(SPI3, BOARD_IMU_SPI_INIT_HZ, 3u);
    uint8_t who_mode3 = inv_read_who(NULL);
    hal_spi_set_speed(SPI3, 250000u, 0u);
    uint8_t who_slow = inv_read_who(NULL);
    hal_spi_set_speed(SPI3, BOARD_IMU_SPI_INIT_HZ, 0u);
    g_diag.stored_head[6]  = spi3_mux_bits();
    g_diag.stored_head[7]  = (uint8_t)FLEXCOM_MR(FLEXCOM3_BASE);
    g_diag.stored_head[8]  = (uint8_t)SPI3->MR;
    g_diag.stored_head[9]  = (uint8_t)SPI3->CSR[0];
    g_diag.stored_head[10] = (uint8_t)(SPI3->CSR[0] >> 8);
    g_diag.stored_head[11] = (uint8_t)SPI3->SR;
    g_diag.num_sensors = spi3_loopback();
    uint8_t who_bb0 = bb_read_reg(0u, INV_REG_WHO_AM_I);
    uint8_t who_bb3 = bb_read_reg(3u, INV_REG_WHO_AM_I);
    diag_raw()[OFF_WHO_POST]  = who_post;
    diag_raw()[OFF_WHO_BB0]   = who_bb0;
    diag_raw()[OFF_WHO_BB3]   = who_bb3;
    diag_raw()[OFF_MISO_TEST] = miso_pin_test();
    g_diag.boot_stage = 4u;

    uint8_t inv_type = inv_type_from_id(who_pa16);
    if (inv_type == 0u) inv_type = inv_type_from_id(who_post);
    if (inv_type == 0u) inv_type = inv_type_from_id(who_pre);
    if (inv_type == 0u) inv_type = inv_type_from_id(who_mode3);
    if (inv_type == 0u) inv_type = inv_type_from_id(who_slow);
    if (inv_type == 0u && inv_type_from_id(who_bb0) != 0u) {
        inv_type = inv_type_from_id(who_bb0);
        g_use_bitbang = true;
    }
    diag_raw()[OFF_WHO_LIVE] = who_pa16;
    diag_raw()[OFF_FLAGS] = (uint8_t)(0x08u | (g_use_bitbang ? 0x01u : 0u) |
                                      (inv_type_from_id(who_mode3) ? 0x02u : 0u) |
                                      (inv_type_from_id(who_slow) ? 0x04u : 0u));
    bool bmi_ok = (bmi_id == 0xD1u || bmi_id == 0xD3u);
    bool lsm_ok = (lsm_id == 0x69u || lsm_id == 0x6Au || lsm_id == 0x6Cu);
    bool inv_running = false;
    if (inv_type != 0u) {
        inv_start();
        inv_running = true;
    }
    g_diag.imu_type = inv_type ? inv_type : (bmi_ok ? 1u : (lsm_ok ? 2u : 0u));
    g_diag.imu_ok   = (g_diag.imu_type != 0u) ? 1u : 0u;

    g_diag.desc_head[2] = hal_pio_read(PIN_IMU_INT);
    g_diag.desc_head[4] = hal_pio_read(PIN_ICE40_CDONE);
    g_diag.desc_head[5] = hal_pio_read(PIN_FPGA_DREADY);
    g_diag.desc_head[6] = hal_pio_read(PIN_FPGA_DEMOD_RDY);
    g_diag.desc_head[7] = hal_pio_read(PIN_SYS_BUTTON);
    g_diag.desc_head[8] = hal_pio_read(PIN_USB_VBUS_INT);
    g_diag.boot_stage = 6u;

    /* Expose this board's stored factory config (read-only) through features 0x10/0x11 so the
     * host can see its pin/sensor settings. Falls back to the raw stored_conf partition. */
    lr_device_model_t dev_model;
    const uint8_t *conf_ptr = NULL;
    uint32_t conf_len = 0u;
    (void)hal_flash_load_stored_conf(&dev_model, &conf_ptr, &conf_len);
    if (!conf_ptr) {
        watchman_part_t part;
        if (hal_flash_find_partition("stored_conf", &part) && part.addr >= FLASH_BASE_ADDR) {
            conf_ptr = (const uint8_t *)part.addr;
            conf_len = part.max_len;
        } else {
            conf_ptr = (const uint8_t *)FLASH_STORED_CONF_ADDR;
            conf_len = 8192u;
        }
    }
    if (conf_len > 0xFFFFu) conf_len = 0xFFFFu;
    memset(&dev_model, 0, sizeof(dev_model));
    static lr_engine_t engine;
    lr_engine_init(&engine, &dev_model);
    usb_hid_set_diag(&g_diag);
    usb_hid_init(&engine, conf_ptr, conf_len, fpga.version);
    uint32_t boot_imr = usb_hid_boot_imr();
    g_diag.stored_head[4] = (uint8_t)(boot_imr & 0xFFu);
    g_diag.stored_head[5] = (uint8_t)((boot_imr >> 8) & 0xFFu);

    uint32_t button_hold_start = 0u;
    uint32_t last_probe_ms = 0u, last_sample_ms = 0u;
    uint32_t sof_last_ms = 0u, sof_last_frm = 0u;
    bool sof_started = false;
    uint16_t probe_cnt = 0u, probe_ok = 0u;
    for (;;) {
        uint32_t now = hal_millis();
        g_diag.uptime_ms = now;
        hal_wdt_feed();
        usb_hid_poll();
        if (usb_hid_reboot_requested()) {
            hal_delay_ms(20u); /* let the SET_REPORT status stage finish */
            hal_reboot_to_bootloader();
        }

        if (usb_hid_configured() && (now - sof_last_ms) >= 100u) {
            uint32_t frm = UDP->FRM_NUM;
            uint32_t num = frm & 0x7FFu;
            if (sof_started) {
                g_sof_frames += (num - sof_last_frm) & 0x7FFu;
                g_sof_ms     += now - sof_last_ms;
                g_sof_samples++;
                if (frm & (1u << 16)) g_sof_err++;
            }
            sof_started = true;
            sof_last_frm = num;
            sof_last_ms = now;
        }
        if (g_pin_hold_req != 0xFFu) {
            apply_pin_hold(g_pin_hold_req);
            g_pin_hold_req = 0xFFu;
        }
        if (g_pin_hold == 3u) {
            uint8_t addr_phase = 0u;
            uint8_t who = inv_read_who(&addr_phase);
            probe_cnt++;
            if (inv_type_from_id(who) != 0u) probe_ok++;
            diag_raw()[OFF_WHO_LIVE] = who;
            g_diag.desc_head[10] = addr_phase;
            diag_put16(OFF_PROBE_CNT, probe_cnt);
            diag_put16(OFF_PROBE_OK, probe_ok);
            hal_delay_us(20u);
        } else if (g_pin_hold == 5u) {
            if ((now - last_sample_ms) >= 2u) {
                last_sample_ms = now;
                uint8_t ntx[32], nrx[32];
                memset(ntx, 0, sizeof(ntx));
                hal_spi_transfer(SPI3, PIN_NRF_NCS, ntx, nrx, sizeof(nrx));
                bool varied = false;
                for (size_t i = 1u; i < sizeof(nrx); i++) if (nrx[i] != nrx[0]) varied = true;
                probe_cnt++;
                if (varied) {
                    probe_ok++;
                    memcpy(g_nrf_varied, nrx, sizeof(g_nrf_varied));
                    g_nrf_varied_idx = probe_cnt;
                }
                memcpy(&diag_raw()[OFF_ACCEL], nrx, 12u);
                memcpy(&g_diag.stored_head[4], &g_nrf_varied[3], 8u);
                diag_put16(OFF_PROBE_CNT, probe_cnt);
                diag_put16(OFF_PROBE_OK, probe_ok);
            }
        } else if (g_pin_hold == 4u) {
            uint32_t t = (uint32_t)(hal_ticks48() / 2400u); /* 50 us steps */
            hal_pio_write(PIN_SPI3_SCLK, (t & 1u) != 0u);   /* 10 kHz */
            hal_pio_write(PIN_SPI3_MOSI, (t & 2u) != 0u);   /* 5 kHz */
            hal_pio_write(PIN_IMU_NCS,   (t & 4u) != 0u);   /* 2.5 kHz */
            hal_pio_write(PIN_SPI3_MISO, (t & 8u) != 0u);   /* 1.25 kHz, open drain */
        }
        if (g_pin_hold == 0u && (now - last_probe_ms) >= 500u) {
            last_probe_ms = now;
            uint8_t addr_phase = 0u;
            uint8_t who = inv_read_who(&addr_phase);
            uint8_t t = inv_type_from_id(who);
            probe_cnt++;
            if (t != 0u) {
                probe_ok++;
                if (!inv_running) {
                    inv_start();
                    inv_running = true;
                    g_diag.imu_type = t;
                    g_diag.imu_ok = 1u;
                }
            }
            diag_raw()[OFF_WHO_LIVE] = who;
            g_diag.desc_head[10] = addr_phase;
            diag_put16(OFF_PROBE_CNT, probe_cnt);
            diag_put16(OFF_PROBE_OK, probe_ok);
        }
        if (g_pin_hold == 0u && inv_running && (now - last_sample_ms) >= 50u) {
            last_sample_ms = now;
            inv_read_sample();
        }
        g_diag.desc_head[2] = hal_pio_read(PIN_IMU_INT);
        g_diag.desc_head[3] = hal_pio_read(PIN_NRF_DREADY);
        g_diag.desc_head[7] = hal_pio_read(PIN_SYS_BUTTON);
        g_diag.desc_head[8] = hal_pio_read(PIN_USB_VBUS_INT);

        if (!hal_pio_read(PIN_SYS_BUTTON)) {
            if (button_hold_start == 0u) button_hold_start = now ? now : 1u;
            else if ((now - button_hold_start) >= 3000u) hal_reboot_to_bootloader();
        } else {
            button_hold_start = 0u;
        }
    }
}
