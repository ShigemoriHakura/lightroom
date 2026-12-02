#include "lr_engine.h"
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define LR_API __declspec(dllexport)
#else
#define LR_API
#endif

LR_API lr_engine_t *lr_capi_create(const lr_device_model_t *dev) {
    lr_engine_t *e = (lr_engine_t *)calloc(1, sizeof(lr_engine_t));
    if (e) lr_engine_init(e, dev);
    return e;
}

LR_API void lr_capi_destroy(lr_engine_t *e) { free(e); }
LR_API void lr_capi_feed_imu(lr_engine_t *e, double t_sec, const int16_t acc[3], const int16_t gyro[3]) {
    lr_engine_feed_imu_raw(e, t_sec, acc, gyro);
}
LR_API int lr_capi_feed_lh1_pulse(lr_engine_t *e, uint8_t port, int64_t start_t48, uint16_t len_ticks) {
    return lr_engine_feed_lh1_pulse(e, port, start_t48, len_ticks) ? 1 : 0;
}
LR_API int lr_capi_feed_lh2_demod(lr_engine_t *e, uint8_t port, uint8_t half_clock, int64_t t48, uint32_t bits, uint32_t mask,
                                  int64_t sweep_t96) {
    return lr_engine_feed_lh2_demod(e, port, half_clock, t48, bits, mask, sweep_t96) ? 1 : 0;
}
LR_API void lr_capi_get_pose(lr_engine_t *e, lr_pose_hid_report_t *out) {
    lr_engine_build_pose_report(e, 100, 0, out);
}
LR_API void lr_capi_get_base(const lr_engine_t *e, uint8_t slot, lr_base_hid_report_t *out) {
    lr_engine_build_base_report(e, slot, out);
}
