#include "timebase.h"
#include <string.h>

#define TB_WINDOW_TICKS  (48000000ull / 4u)  /* re-estimate the offset every 250 ms */
#define TB_MAX_LATENCY   (48000000ll / 50)   /* > 20 ms readout latency = bad estimate */

void timebase_init(timebase_t *tb) {
    memset(tb, 0, sizeof(*tb));
}

uint64_t timebase_fpga(timebase_t *tb, uint32_t ts24, uint64_t mcu_now) {
    ts24 &= 0x00FFFFFFu;
    uint64_t fpga;
    if (!tb->have_fpga) {
        /* Anchor the FPGA timeline so it starts near the MCU clock (IMU times stay continuous). */
        uint64_t base = mcu_now & ~0x00FFFFFFull;
        fpga = base | ts24;
        if (fpga > mcu_now) fpga -= 0x01000000ull;
        tb->have_fpga = true;
        tb->offset = (int64_t)(mcu_now - fpga);
        tb->win_min = tb->offset;
        tb->win_start = mcu_now;
    } else {
        uint64_t expected = tb->fpga_last + (mcu_now - tb->mcu_last);
        int32_t d = (int32_t)(((ts24 - (uint32_t)expected) & 0x00FFFFFFu) << 8) >> 8;
        fpga = expected + (int64_t)d;
    }
    tb->fpga_last = fpga;
    tb->mcu_last = mcu_now;

    int64_t lat = (int64_t)(mcu_now - fpga);
    if (lat < tb->win_min) tb->win_min = lat;
    if ((mcu_now - tb->win_start) >= TB_WINDOW_TICKS) {
        int64_t step = tb->win_min - tb->offset;
        if (step > TB_MAX_LATENCY || step < -TB_MAX_LATENCY) tb->resyncs++;
        tb->offset = tb->win_min;
        tb->win_min = INT64_MAX;
        tb->win_start = mcu_now;
    }
    return fpga;
}

uint64_t timebase_from_mcu(timebase_t *tb, uint64_t mcu) {
    uint64_t t = tb->have_fpga ? (uint64_t)((int64_t)mcu - tb->offset) : mcu;
    if (t <= tb->imu_last) t = tb->imu_last + 1u;
    tb->imu_last = t;
    return t;
}

uint64_t timebase_peek(const timebase_t *tb, uint64_t mcu) {
    return tb->have_fpga ? (uint64_t)((int64_t)mcu - tb->offset) : mcu;
}
