#include "hal.h"

static inline sam_pio_t *pin_port(uint8_t pin) {
    return (pin < 32u) ? PIOA : PIOB;
}

static inline uint32_t pin_mask(uint8_t pin) {
    return 1u << (pin & 31u);
}

void hal_pio_init(void) {
    PMC->PCER0 = (1u << ID_PIOA) | (1u << ID_PIOB);
}

void hal_pio_set_output(uint8_t pin, bool high) {
    sam_pio_t *p = pin_port(pin);
    uint32_t m = pin_mask(pin);
    if (high) p->SODR = m; else p->CODR = m;
    p->OER = m;
    p->PER = m;
}

void hal_pio_set_input(uint8_t pin, bool pullup) {
    sam_pio_t *p = pin_port(pin);
    uint32_t m = pin_mask(pin);
    p->ODR = m;
    if (pullup) p->PUER = m; else p->PUDR = m;
    p->PER = m;
}

void hal_pio_set_periph(uint8_t pin, pio_periph_t periph) {
    sam_pio_t *p = pin_port(pin);
    uint32_t m = pin_mask(pin);
    if (periph == PIO_PERIPH_A) {
        p->ABCDSR[0] &= ~m;
        p->ABCDSR[1] &= ~m;
    } else {
        p->ABCDSR[0] |= m;
        p->ABCDSR[1] &= ~m;
    }
    p->PDR = m;
}

void hal_pio_write(uint8_t pin, bool high) {
    sam_pio_t *p = pin_port(pin);
    if (high) p->SODR = pin_mask(pin);
    else      p->CODR = pin_mask(pin);
}

bool hal_pio_read(uint8_t pin) {
    return (pin_port(pin)->PDSR & pin_mask(pin)) != 0u;
}
