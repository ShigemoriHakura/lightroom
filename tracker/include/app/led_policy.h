#ifndef LIGHTROOM_LED_POLICY_H
#define LIGHTROOM_LED_POLICY_H

#include <stdbool.h>
#include <stdint.h>

/* Status LED, following the stock Watchman led_policy_hdk.c (decompiled from the backed-up
 * application, sub_41F63C). Highest priority first:
 *   button pressed            white, 750 ms
 *   hardware fault            red blink, 1000 ms period
 *   on external power (VBUS)  orange while charging (< 95 %, or until the charger reports done),
 *                             else blue without a host, else green
 *   on battery                red blink, 500 ms period, at <= 15 %; blue without a host; else green
 * Stock "host" is the USB host or the paired dongle; here it is the USB host (the radio link
 * has no connection state yet). */
typedef struct {
    bool    hw_fault;
    bool    vbus;           /* charger power-good */
    bool    charge_done;    /* charger CHRG_STAT = charge termination done */
    bool    battery_ok;     /* fuel gauge answered */
    uint8_t battery_pct;
    bool    host_connected;
} led_inputs_t;

void     led_policy_init(void);
void     led_policy_button(uint32_t now_ms);
/* Call often (every main-loop pass is fine): the LP5562 is only written when the colour changes. */
void     led_policy_update(const led_inputs_t *in, uint32_t now_ms);
uint32_t led_policy_color(void);   /* 0x00RRGGBB currently shown */

#endif
