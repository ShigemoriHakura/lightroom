#include "drivers.h"
#include "hal.h"
#include <string.h>

void radio_spi_init(radio_spi_state_t *st) {
    memset(st, 0, sizeof(*st));
    hal_pio_set_output(PIN_NRF_NCS, true);
    hal_pio_set_input(PIN_NRF_DREADY, false);
    st->air_proto = RADIO_PROTO_WATCHMAN_ESB;
}

static bool radio_spi_xchg(radio_spi_state_t *st, const radio_spi_frame_t *tx, radio_spi_frame_t *rx) {
    hal_spi_set_speed(SPI3, BOARD_NRF_SPI_HZ, 0u);
    hal_spi_transfer(SPI3, PIN_NRF_NCS, (const uint8_t *)tx, (uint8_t *)rx, sizeof(radio_spi_frame_t));
    st->tx_count++;
    return true;
}

bool radio_spi_set_proto(radio_spi_state_t *st, radio_air_proto_t proto) {
    st->air_proto = proto;
    radio_spi_frame_t tx, rx;
    memset(&tx, 0, sizeof(tx));
    tx.msg_id = RADIO_MSG_EXT_SET_MODE;
    tx.len    = 1u;
    tx.seq    = st->seq++;
    tx.payload[0] = (uint8_t)proto;
    return radio_spi_xchg(st, &tx, &rx);
}

bool radio_spi_send_6dof(radio_spi_state_t *st, const lr_pose_hid_report_t *pose, uint8_t tracker_id) {
    radio_spi_frame_t tx, rx;
    memset(&tx, 0, sizeof(tx));
    tx.msg_id = RADIO_MSG_EXT_TX_6DOF;
    tx.len    = (uint8_t)sizeof(radio_ota_6dof_t);
    tx.seq    = st->seq++;

    radio_ota_6dof_t ota;
    memset(&ota, 0, sizeof(ota));
    ota.pkt_type     = 0x01u;
    ota.tracker_id   = tracker_id;
    ota.seq          = pose->seq;
    ota.flags        = pose->flags;
    ota.timestamp_us = pose->timestamp_us;
    ota.pos[0] = pose->pos[0]; ota.pos[1] = pose->pos[1]; ota.pos[2] = pose->pos[2];
    for (int i = 0; i < 4; i++) {
        float q = pose->quat[i] * 32767.0f;
        if (q >  32767.0f) q =  32767.0f;
        if (q < -32768.0f) q = -32768.0f;
        ota.quat_q15[i] = (int16_t)q;
    }
    for (int i = 0; i < 3; i++) {
        float v = pose->vel[i] * 1000.0f;
        if (v >  32767.0f) v =  32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        ota.vel_mm_s[i] = (int16_t)v;
    }
    ota.battery_pct = pose->battery_pct;
    ota.buttons     = pose->buttons;
    memcpy(tx.payload, &ota, sizeof(ota));
    return radio_spi_xchg(st, &tx, &rx);
}

bool radio_spi_send_watchman_raw(radio_spi_state_t *st, const uint8_t entry[29]) {
    radio_spi_frame_t tx, rx;
    memset(&tx, 0, sizeof(tx));
    tx.msg_id = RADIO_MSG_TX_WATCHMAN_RAW;
    tx.len    = 29u;
    tx.seq    = st->seq++;
    memcpy(tx.payload, entry, 29u);
    return radio_spi_xchg(st, &tx, &rx);
}

bool radio_spi_poll_rx(radio_spi_state_t *st, radio_spi_frame_t *out) {
    if (!hal_pio_read(PIN_NRF_DREADY) || !out) return false;
    radio_spi_frame_t tx;
    memset(&tx, 0, sizeof(tx));
    tx.msg_id = RADIO_MSG_NOP;
    radio_spi_xchg(st, &tx, out);
    st->rx_count++;
    return out->msg_id != RADIO_MSG_NOP;
}
