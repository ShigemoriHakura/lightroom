#include "hal.h"

#define SPI_WAIT_LIMIT 1000000u

static bool spi_wait(sam_spi_t *spi, uint32_t mask) {
    for (uint32_t i = 0u; i < SPI_WAIT_LIMIT; i++) {
        if ((spi->SR & mask) != 0u) return true;
    }
    return false;
}

void hal_spi_init(sam_spi_t *spi, uint32_t flexcom_base, uint32_t periph_id, uint32_t hz, uint8_t mode) {
    PMC->PCER0 = (1u << periph_id);
    FLEXCOM_MR(flexcom_base) = FLEXCOM_MR_SPI;
    spi->CR = (1u << 7);
    spi->CR = (1u << 7);
    spi->MR = (1u << 0) | (1u << 4);
    hal_spi_set_speed(spi, hz, mode);
    spi->CR = (1u << 0);
}

void hal_spi_set_speed(sam_spi_t *spi, uint32_t hz, uint8_t mode) {
    uint32_t scbr = (hz > 0u) ? ((BOARD_MCK_HZ + hz - 1u) / hz) : 120u;
    if (scbr < 1u) scbr = 1u;
    if (scbr > 255u) scbr = 255u;
    uint32_t cpol = (mode >> 1) & 1u;
    uint32_t ncpha = ((mode & 1u) == 0u) ? 1u : 0u;
    spi->CSR[0] = cpol | (ncpha << 1) | (scbr << 8);
}

void hal_spi_tx_raw(sam_spi_t *spi, const uint8_t *tx, size_t len) {
    for (size_t i = 0u; i < len; i++) {
        if (!spi_wait(spi, 1u << 1)) return;
        spi->TDR = tx ? tx[i] : 0xFFu;
        if (!spi_wait(spi, 1u << 0)) return;
        (void)spi->RDR;
    }
    (void)spi_wait(spi, 1u << 9);
}

void hal_spi_transfer(sam_spi_t *spi, uint8_t cs_pin, const uint8_t *tx, uint8_t *rx, size_t len) {
    if (rx) {
        for (size_t i = 0u; i < len; i++) rx[i] = 0u;
    }
    hal_pio_write(cs_pin, false);
    for (size_t i = 0u; i < len; i++) {
        if (!spi_wait(spi, 1u << 1)) break;
        spi->TDR = tx ? tx[i] : 0x00u;
        if (!spi_wait(spi, 1u << 0)) break;
        uint8_t b = (uint8_t)(spi->RDR & 0xFFu);
        if (rx) rx[i] = b;
    }
    (void)spi_wait(spi, 1u << 9);
    hal_pio_write(cs_pin, true);
}
