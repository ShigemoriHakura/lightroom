#include "drivers.h"
#include "hal.h"
#include <string.h>

/*
 * Tracker 3.0 IMU driver (SPI3, CS = PB14, shared with the nRF52 on PB15).
 *
 * The original Watchman v3 Tracker board table uses its "imu_mpu6500" driver at 1 MHz for
 * configuration and 20 MHz for data, accepting MPU-6500 (0x70) and ICM-20602 (0x12) at
 * WHO_AM_I 0x75. ICM-20601 (0x11), BMI160 and LSM6D are kept as fallbacks.
 *
 * Samples are read by polling INT_STATUS.DATA_RDY together with the data registers in a single
 * burst, so the driver does not depend on how the INT pin is routed.
 * Output: raw int16 counts in the IMU chip frame, accel then gyro, little-endian host order.
 */

#define INV_REG_SMPLRT_DIV    0x19u
#define INV_REG_CONFIG        0x1Au
#define INV_REG_GYRO_CONFIG   0x1Bu
#define INV_REG_ACCEL_CONFIG  0x1Cu
#define INV_REG_ACCEL_CONFIG2 0x1Du
#define INV_REG_INT_PIN_CFG   0x37u
#define INV_REG_INT_ENABLE    0x38u
#define INV_REG_INT_STATUS    0x3Au
#define INV_REG_USER_CTRL     0x6Au
#define INV_REG_PWR_MGMT_1    0x6Bu
#define INV_REG_PWR_MGMT_2    0x6Cu
#define INV_REG_I2C_IF        0x70u  /* ICM-2060x only */
#define INV_REG_WHO_AM_I      0x75u

#define BMI160_REG_CHIP_ID    0x00u
#define BMI160_REG_DATA_GYRO  0x0Cu
#define BMI160_REG_STATUS     0x1Bu
#define BMI160_REG_ACC_CONF   0x40u
#define BMI160_REG_ACC_RANGE  0x41u
#define BMI160_REG_GYR_CONF   0x42u
#define BMI160_REG_GYR_RANGE  0x43u
#define BMI160_REG_CMD        0x7Eu

#define LSM6D_REG_WHO_AM_I    0x0Fu
#define LSM6D_REG_CTRL1_XL    0x10u
#define LSM6D_REG_CTRL2_G     0x11u
#define LSM6D_REG_CTRL3_C     0x12u
#define LSM6D_REG_STATUS      0x1Eu
#define LSM6D_REG_OUTX_L_G    0x22u

static void imu_xfer(uint32_t hz, const uint8_t *tx, uint8_t *rx, size_t len) {
    hal_spi_set_speed(SPI3, hz, 0u);
    hal_spi_transfer(SPI3, PIN_IMU_NCS, tx, rx, len);
}

static uint8_t imu_read_reg(uint8_t reg) {
    uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0x00u };
    uint8_t rx[2] = { 0, 0 };
    imu_xfer(BOARD_IMU_SPI_INIT_HZ, tx, rx, 2u);
    return rx[1];
}

static void imu_write_reg(uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    imu_xfer(BOARD_IMU_SPI_INIT_HZ, tx, NULL, 2u);
    hal_delay_us(20u);
}

static imu_type_t inv_type_from_id(uint8_t id) {
    switch (id) {
        case 0x70u: return IMU_MPU6500;
        case 0x12u: return IMU_ICM20602;
        case 0x11u: return IMU_ICM20601;
        default:    return IMU_NONE;
    }
}

static bool inv_setup(imu_state_t *st) {
    imu_write_reg(INV_REG_PWR_MGMT_1, 0x80u);        /* device reset */
    hal_delay_ms(100u);
    imu_write_reg(INV_REG_PWR_MGMT_1, 0x01u);        /* wake, auto-select PLL clock */
    hal_delay_ms(20u);
    if (st->type == IMU_MPU6500) imu_write_reg(INV_REG_USER_CTRL, 0x10u); /* I2C_IF_DIS */
    else                         imu_write_reg(INV_REG_I2C_IF, 0x40u);    /* I2C_IF_DIS */
    imu_write_reg(INV_REG_PWR_MGMT_2, 0x00u);        /* all axes on */
    imu_write_reg(INV_REG_CONFIG, 0x01u);            /* gyro DLPF 176 Hz, 1 kHz internal rate */
    imu_write_reg(INV_REG_SMPLRT_DIV, (uint8_t)((1000u / IMU_ODR_HZ) - 1u));
    /* Watchman GyroRangeMode 3 / AccelRangeMode 2. ICM-20601 has doubled ranges, so it gets
     * the next lower setting to keep the same LSB scale. */
    if (st->type == IMU_ICM20601) {
        imu_write_reg(INV_REG_GYRO_CONFIG, 0x10u);   /* +-2000 dps (FS=2 on 20601) */
        imu_write_reg(INV_REG_ACCEL_CONFIG, 0x08u);  /* +-8 g (FS=1 on 20601) */
    } else {
        imu_write_reg(INV_REG_GYRO_CONFIG, 0x18u);   /* +-2000 dps */
        imu_write_reg(INV_REG_ACCEL_CONFIG, 0x10u);  /* +-8 g */
    }
    imu_write_reg(INV_REG_ACCEL_CONFIG2, 0x01u);     /* accel DLPF 218 Hz */
    imu_write_reg(INV_REG_INT_PIN_CFG, 0x10u);       /* active high, push-pull, any read clears */
    imu_write_reg(INV_REG_INT_ENABLE, 0x01u);        /* DATA_RDY */
    hal_delay_ms(30u);
    /* Read back the range registers as a sanity check of the write path. */
    uint8_t g = imu_read_reg(INV_REG_GYRO_CONFIG), a = imu_read_reg(INV_REG_ACCEL_CONFIG);
    st->cfg_readback = (uint16_t)((uint16_t)g << 8 | a);
    return (imu_read_reg(INV_REG_PWR_MGMT_1) & 0x40u) == 0u; /* SLEEP bit must be clear */
}

static bool bmi160_setup(imu_state_t *st) {
    imu_write_reg(BMI160_REG_CMD, 0xB6u);            /* soft reset */
    hal_delay_ms(15u);
    (void)imu_read_reg(0x7Fu);                       /* back into SPI mode */
    imu_write_reg(BMI160_REG_CMD, 0x11u);            /* accel normal */
    hal_delay_ms(10u);
    imu_write_reg(BMI160_REG_CMD, 0x15u);            /* gyro normal */
    hal_delay_ms(80u);
    imu_write_reg(BMI160_REG_ACC_CONF,  0x2Cu);      /* 1600 Hz ODR, normal BW (decimated by polling) */
    imu_write_reg(BMI160_REG_ACC_RANGE, 0x08u);      /* +-8 g */
    imu_write_reg(BMI160_REG_GYR_CONF,  0x2Au);      /* 400 Hz */
    imu_write_reg(BMI160_REG_GYR_RANGE, 0x00u);      /* +-2000 dps */
    st->cfg_readback = (uint16_t)((uint16_t)imu_read_reg(BMI160_REG_GYR_RANGE) << 8 | imu_read_reg(BMI160_REG_ACC_RANGE));
    return true;
}

static bool lsm6d_setup(imu_state_t *st) {
    imu_write_reg(LSM6D_REG_CTRL3_C, 0x44u);         /* BDU + auto-increment */
    imu_write_reg(LSM6D_REG_CTRL1_XL, 0x7Cu);        /* 833 Hz, +-8 g */
    imu_write_reg(LSM6D_REG_CTRL2_G,  0x7Cu);        /* 833 Hz, +-2000 dps */
    st->cfg_readback = (uint16_t)((uint16_t)imu_read_reg(LSM6D_REG_CTRL2_G) << 8 | imu_read_reg(LSM6D_REG_CTRL1_XL));
    return true;
}

bool imu_init(imu_state_t *st) {
    memset(st, 0, sizeof(*st));

    hal_pio_set_periph(PIN_SPI3_MOSI, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI3_MISO, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_SPI3_SCLK, PIO_PERIPH_A);
    hal_pio_set_output(PIN_IMU_NCS, true);
    hal_pio_set_output(PIN_NRF_NCS, true);
    hal_pio_set_input(PIN_IMU_INT, false);
    hal_spi_init(SPI3, FLEXCOM3_BASE, ID_FLEXCOM3, BOARD_IMU_SPI_INIT_HZ, 0u);
    hal_delay_ms(5u);

    /* InvenSense first (original board table), retry a few times while rails settle. */
    for (int attempt = 0; attempt < 5 && st->type == IMU_NONE; attempt++) {
        uint8_t id = imu_read_reg(INV_REG_WHO_AM_I);
        st->who_am_i = id;
        st->type = inv_type_from_id(id);
        if (st->type == IMU_NONE) hal_delay_ms(20u);
    }
    if (st->type != IMU_NONE) {
        st->chip_id = st->who_am_i;
        st->ok = inv_setup(st);
        return st->ok;
    }

    (void)imu_read_reg(0x7Fu);                       /* BMI160: dummy read selects SPI */
    hal_delay_ms(2u);
    uint8_t bmi_id = imu_read_reg(BMI160_REG_CHIP_ID);
    if (bmi_id == 0xD1u || bmi_id == 0xD3u) {
        st->type = IMU_BMI160;
        st->chip_id = bmi_id;
        st->ok = bmi160_setup(st);
        return st->ok;
    }
    uint8_t lsm_id = imu_read_reg(LSM6D_REG_WHO_AM_I);
    if (lsm_id == 0x69u || lsm_id == 0x6Au || lsm_id == 0x6Cu) {
        st->type = IMU_LSM6D;
        st->chip_id = lsm_id;
        st->ok = lsm6d_setup(st);
        return st->ok;
    }
    st->chip_id = bmi_id;
    return false;
}

static inline int16_t be16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }
static inline int16_t le16(const uint8_t *p) { return (int16_t)(((uint16_t)p[1] << 8) | p[0]); }

bool imu_poll_sample(imu_state_t *st, watchman_imu_sample_t *out, uint64_t *mcu_t48) {
    if (!st->ok || !out) return false;
    uint64_t now = hal_ticks48();
    /* Do not hammer the shared bus: check at ~4x the output rate. */
    if ((now - st->last_poll_t48) < (48000000ull / (IMU_ODR_HZ * 4u))) return false;
    st->last_poll_t48 = now;

    uint8_t tx[16];
    uint8_t rx[16];
    memset(tx, 0, sizeof(tx));
    bool ready = false;
    if (st->type >= IMU_MPU6500) {
        tx[0] = (uint8_t)(INV_REG_INT_STATUS | 0x80u);
        imu_xfer(BOARD_IMU_SPI_FAST_HZ, tx, rx, 16u);   /* INT_STATUS + 14 data bytes */
        ready = (rx[1] & 0x01u) != 0u;
        if (ready) {
            const uint8_t *d = rx + 2;                  /* ACCEL_X..Z, TEMP, GYRO_X..Z (BE) */
            out->acc[0]  = be16(d + 0);  out->acc[1]  = be16(d + 2);  out->acc[2]  = be16(d + 4);
            out->gyro[0] = be16(d + 8);  out->gyro[1] = be16(d + 10); out->gyro[2] = be16(d + 12);
            st->temp_raw = be16(d + 6);
        }
    } else if (st->type == IMU_BMI160) {
        if ((now - st->last_sample_t48) < (48000000ull / IMU_ODR_HZ)) return false;
        tx[0] = (uint8_t)(BMI160_REG_DATA_GYRO | 0x80u);
        imu_xfer(BOARD_IMU_SPI_FAST_HZ, tx, rx, 13u);
        const uint8_t *d = rx + 1;
        out->gyro[0] = le16(d + 0); out->gyro[1] = le16(d + 2);  out->gyro[2] = le16(d + 4);
        out->acc[0]  = le16(d + 6); out->acc[1]  = le16(d + 8);  out->acc[2]  = le16(d + 10);
        ready = true;
    } else if (st->type == IMU_LSM6D) {
        tx[0] = (uint8_t)(LSM6D_REG_STATUS | 0x80u);
        imu_xfer(BOARD_IMU_SPI_FAST_HZ, tx, rx, 2u);
        if ((rx[1] & 0x03u) == 0x03u) {
            tx[0] = (uint8_t)(LSM6D_REG_OUTX_L_G | 0x80u);
            imu_xfer(BOARD_IMU_SPI_FAST_HZ, tx, rx, 13u);
            const uint8_t *d = rx + 1;
            out->gyro[0] = le16(d + 0); out->gyro[1] = le16(d + 2);  out->gyro[2] = le16(d + 4);
            out->acc[0]  = le16(d + 6); out->acc[1]  = le16(d + 8);  out->acc[2]  = le16(d + 10);
            ready = true;
        }
    }
    if (!ready) return false;

    if (st->sample_count > 0u) {
        uint64_t dt = now - st->last_sample_t48;
        if (dt > (48000000ull * 3u) / (IMU_ODR_HZ * 2u)) st->late_samples++;
    }
    st->last_sample_t48 = now;
    out->timestamp_48mhz = (uint32_t)now;
    out->seq = st->seq++;
    st->sample_count++;
    if (mcu_t48) *mcu_t48 = now;
    return true;
}
