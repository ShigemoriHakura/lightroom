#include "led_policy.h"
#include "hal.h"

/* Stock colours are config keys led_color_* (not present in this unit's stored_conf). */
#define LED_BLUE    0x0000FFu
#define LED_GREEN   0x00FF00u
#define LED_RED     0xFF0000u
#define LED_ORANGE  0xFF3000u
#define LED_WHITE   0xFFFFFFu

#define LED_BUTTON_MS        750u
#define LED_FAULT_PERIOD_MS  1000u
#define LED_LOWBATT_PERIOD_MS 500u
#define LED_LOWBATT_PCT      15u
#define LED_CHARGED_PCT      95u

static uint32_t g_shown = 0xFFFFFFFFu;
static uint32_t g_button_until;
static bool     g_button_active;
static uint8_t  g_charge_threshold = LED_CHARGED_PCT;

void led_policy_init(void) {
    g_shown = 0xFFFFFFFFu;
    g_button_active = false;
    g_charge_threshold = LED_CHARGED_PCT;
    hal_led_init();
}

void led_policy_button(uint32_t now_ms) {
    g_button_until = now_ms + LED_BUTTON_MS;
    g_button_active = true;
}

static uint32_t blink(uint32_t color, uint32_t period_ms, uint32_t now_ms) {
    return ((now_ms % period_ms) < (period_ms / 2u)) ? color : 0u;
}

static uint32_t pick(const led_inputs_t *in, uint32_t now_ms) {
    if (g_button_active) {
        if ((int32_t)(now_ms - g_button_until) < 0) return LED_WHITE;
        g_button_active = false;
    }
    if (in->hw_fault) return blink(LED_RED, LED_FAULT_PERIOD_MS, now_ms);
    if (in->vbus) {
        if (in->charge_done && in->battery_ok) g_charge_threshold = 1u;   /* stop showing "charging" */
        if (in->battery_ok && in->battery_pct < g_charge_threshold) return LED_ORANGE;
        return in->host_connected ? LED_GREEN : LED_BLUE;
    }
    g_charge_threshold = LED_CHARGED_PCT;
    if (in->battery_ok && in->battery_pct <= LED_LOWBATT_PCT) return blink(LED_RED, LED_LOWBATT_PERIOD_MS, now_ms);
    return in->host_connected ? LED_GREEN : LED_BLUE;
}

void led_policy_update(const led_inputs_t *in, uint32_t now_ms) {
    uint32_t c = pick(in, now_ms);
    if (c == g_shown) return;
    if (hal_led_set(c)) g_shown = c;
}

uint32_t led_policy_color(void) { return g_shown; }
