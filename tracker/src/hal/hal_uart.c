#include "hal.h"
#include <stdarg.h>
#include <stdio.h>

void hal_uart_init(uint32_t baud) {
    PMC->PCER0 = (1u << ID_FLEXCOM0);
    hal_pio_set_periph(PIN_UART_RX, PIO_PERIPH_A);
    hal_pio_set_periph(PIN_UART_TX, PIO_PERIPH_A);

    FLEXCOM_MR(FLEXCOM0_BASE) = FLEXCOM_MR_USART;
    USART0->CR = (1u << 2) | (1u << 3) | (1u << 5) | (1u << 7); /* RSTRX|RSTTX|RXDIS|TXDIS */
    USART0->MR = (3u << 6) | (4u << 9); /* 8-bit, no parity, 1 stop */
    uint32_t cd = (BOARD_MCK_HZ + (baud * 8u)) / (baud * 16u);
    USART0->BRGR = (cd > 0u) ? cd : 1u;
    USART0->CR = (1u << 4) | (1u << 6); /* RXEN | TXEN */
}

void hal_uart_putc(char c) {
    uint32_t tout = 20000u; while (((USART0->CSR & (1u << 1)) == 0u) && tout--) {}
    USART0->THR = (uint8_t)c;
}

void hal_uart_puts(const char *s) {
    while (*s) {
        if (*s == '\n') hal_uart_putc('\r');
        hal_uart_putc(*s++);
    }
}

void hal_uart_printf(const char *fmt, ...) {
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    hal_uart_puts(buf);
}

