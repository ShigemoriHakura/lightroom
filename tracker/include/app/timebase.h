#ifndef LIGHTROOM_TRACKER_TIMEBASE_H
#define LIGHTROOM_TRACKER_TIMEBASE_H

#include <stdint.h>
#include <stdbool.h>

/*
 * Common 48 MHz timeline for optical and IMU data.
 *
 * The iCE40 stamps light events with its own 24-bit 48 MHz counter (wraps every 0.35 s).
 * The FPGA clock is the master: optical timestamps are only unwrapped (using elapsed MCU
 * time to count wraps, so long dark periods are handled), never altered, which keeps sweep
 * angles exact. IMU samples are read with the MCU clock and mapped onto the FPGA timeline
 * through an offset estimated from the minimum FPGA->MCU readout latency.
 * Before the first light event the timeline is simply the MCU clock.
 */
typedef struct {
    bool     have_fpga;
    uint64_t fpga_last;      /* last unwrapped FPGA time */
    uint64_t mcu_last;       /* MCU time when fpga_last was read */
    int64_t  offset;         /* mcu - fpga, minimum-latency estimate */
    int64_t  win_min;        /* minimum (mcu - fpga) seen in the current window */
    uint64_t win_start;
    uint64_t imu_last;       /* keeps mapped IMU times monotonic */
    uint32_t resyncs;
} timebase_t;

void     timebase_init(timebase_t *tb);
/* Unwrap a 24-bit FPGA timestamp read at MCU time mcu_now (both 48 MHz ticks). */
uint64_t timebase_fpga(timebase_t *tb, uint32_t ts24, uint64_t mcu_now);
/* Map an MCU 48 MHz time onto the common timeline. */
uint64_t timebase_from_mcu(timebase_t *tb, uint64_t mcu);
/* MCU time -> timeline without touching any state (reference for ring time restore). */
uint64_t timebase_peek(const timebase_t *tb, uint64_t mcu);

#endif
