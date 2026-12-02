#include "hal.h"
#include "lr_ootx.h"
#include "watchman_proto.h"
#include <string.h>
#include <stdlib.h>

/* Watchman Partition Table @ 0x0047E000 (40 bytes per entry) */
bool hal_flash_find_partition(const char *name, watchman_part_t *out) {
    const watchman_part_t *pt = (const watchman_part_t *)FLASH_DESCRIPTORS_ADDR;
    for (int i = 0; i < 16; i++) {
        if (pt[i].type == 0xFFFFFFFFu || pt[i].type == 0u) break;
        if (strncmp(pt[i].name, name, 12) == 0) {
            if (out) *out = pt[i];
            return true;
        }
    }
    return false;
}

/* Lightweight JSON parser for Tracker 3.0 stored_conf (inflated ~6 KB) */
typedef struct {
    char  *buf;
    size_t cap;
    size_t len;
} json_buf_t;

static void json_collect_cb(const uint8_t *chunk, size_t len, void *ctx) {
    json_buf_t *jb = (json_buf_t *)ctx;
    size_t avail = (jb->len < jb->cap - 1u) ? (jb->cap - 1u - jb->len) : 0u;
    size_t n = (len < avail) ? len : avail;
    if (n > 0u) {
        memcpy(jb->buf + jb->len, chunk, n);
        jb->len += n;
        jb->buf[jb->len] = '\0';
    }
}

static const char *find_json_key(const char *start, const char *key) {
    char pat[48];
    size_t klen = strlen(key);
    if (klen + 2u >= sizeof(pat)) return NULL;
    pat[0] = '"';
    memcpy(pat + 1, key, klen);
    pat[1 + klen] = '"';
    pat[2 + klen] = '\0';
    const char *p = strstr(start, pat);
    if (!p) return NULL;
    p = strchr(p + klen + 2u, ':');
    return p ? (p + 1) : NULL;
}

static const char *skip_ws(const char *p) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ',') p++;
    return p;
}

static int parse_float_array(const char *p, float *out, int max_n) {
    p = strchr(p, '[');
    if (!p) return 0;
    p++;
    int n = 0;
    while (*p && n < max_n) {
        p = skip_ws(p);
        if (*p == ']') break;
        char *end = NULL;
        float v = strtof(p, &end);
        if (end == p) break;
        out[n++] = v;
        p = end;
    }
    return n;
}

static int parse_vec3_array(const char *p, lr_vec3_t *out, int max_n) {
    p = strchr(p, '[');
    if (!p) return 0;
    p++;
    int n = 0;
    while (*p && n < max_n) {
        p = skip_ws(p);
        if (*p == ']') break;
        if (*p != '[') { p++; continue; }
        float v[3] = {0, 0, 0};
        if (parse_float_array(p, v, 3) == 3) {
            out[n++] = lr_v3(v[0], v[1], v[2]);
        }
        p = strchr(p, ']');
        if (!p) break;
        p++;
    }
    return n;
}

static char g_json_scratch[8192];
static char g_serial[24];

static uint16_t g_bwd_config = 0x392Bu; /* TS4231 default; stored_conf firmware_config overrides */

const char *hal_flash_stored_serial(void) { return g_serial[0] ? g_serial : NULL; }
uint16_t hal_flash_bwd_config(void) { return g_bwd_config; }

/* Charger parameters from stored_conf (battery_manager_task.c sub_417D80 defaults). */
static hal_charge_config_t g_charge = { 4208, 100, 512, 512, 768, 128, 3500 };
const hal_charge_config_t *hal_flash_charge_config(void) { return &g_charge; }

static void json_int(const char *json, const char *key, uint16_t *out) {
    const char *p = find_json_key(json, key);
    if (!p) return;
    while (*p == ' ' || *p == '\t') p++;
    if (*p < '0' || *p > '9') return;
    *out = (uint16_t)strtoul(p, NULL, 10);
}

static void parse_json_string(const char *p, char *out, size_t cap) {
    out[0] = '\0';
    p = strchr(p, '"');
    if (!p) return;
    p++;
    size_t n = 0;
    while (*p && *p != '"' && n + 1u < cap) {
        char c = *p++;
        if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '-') out[n++] = c;
        else { n = 0; break; }
    }
    out[n] = '\0';
}

bool hal_flash_load_stored_conf(lr_device_model_t *out_dev, const uint8_t **raw_zlib_out, uint32_t *raw_len_out) {
    memset(out_dev, 0, sizeof(*out_dev));
    for (int i = 0; i < (int)LR_MAX_SENSORS; i++) out_dev->port_to_sensor[i] = -1;
    out_dev->body_from_imu = lr_m3_identity();
    out_dev->acc_scale     = lr_v3(1.0f, 1.0f, 1.0f);
    out_dev->gyro_scale    = lr_v3(1.0f, 1.0f, 1.0f);
    lr_device_set_imu_ranges(out_dev, WATCHMAN_GYRO_RANGE_2000DPS, WATCHMAN_ACCEL_RANGE_8G);

    uint32_t conf_addr = FLASH_STORED_CONF_ADDR;
    uint32_t conf_max  = 8192u;
    watchman_part_t part;
    if (hal_flash_find_partition("stored_conf", &part) && part.addr >= FLASH_BASE_ADDR) {
        conf_addr = part.addr;
        conf_max  = part.max_len;
    }

    /* Scan first 64 bytes of stored_conf for a valid RFC1950 zlib header (CMF=0x78, FCHECK%31==0) */
    const uint8_t *base = (const uint8_t *)conf_addr;
    const uint8_t *zptr = NULL;
    uint32_t zlen = 0u;
    for (uint32_t off = 0u; off < 64u && off + 6u < conf_max; off++) {
        uint8_t cmf = base[off], flg = base[off + 1u];
        if ((cmf & 0x0Fu) == 8u && (cmf >> 4) <= 7u && ((((uint16_t)cmf << 8) | flg) % 31u) == 0u) {
            zptr = base + off;
            zlen = conf_max - off;
            /* If 4 bytes right before zlib hold a plausible length, use it */
            if (off >= 4u) {
                uint32_t maybe_len = (uint32_t)base[off-4] | ((uint32_t)base[off-3]<<8) | ((uint32_t)base[off-2]<<16) | ((uint32_t)base[off-1]<<24);
                if (maybe_len >= 64u && maybe_len <= conf_max - off) zlen = maybe_len;
            }
            if (zlen == conf_max - off) {
                while (zlen > 6u && zptr[zlen - 1u] == 0xFFu) zlen--;
            }
            break;
        }
    }
    if (!zptr) return false;

    if (raw_zlib_out) *raw_zlib_out = zptr;
    if (raw_len_out)  *raw_len_out  = zlen;

    json_buf_t jb = { g_json_scratch, sizeof(g_json_scratch), 0 };
    size_t inflated = 0;
    if (!lr_zlib_inflate_stream(zptr, zlen, json_collect_cb, &jb, &inflated) || jb.len < 64u) {
        return false;
    }

    const char *bwd = find_json_key(g_json_scratch, "bwd_config");
    if (bwd) {
        char tmp[12];
        parse_json_string(bwd, tmp, sizeof(tmp));
        if (tmp[0]) g_bwd_config = (uint16_t)strtoul(tmp, NULL, 0);
    }
    json_int(g_json_scratch, "charge_voltage_limit_mv",      &g_charge.voltage_mv);
    json_int(g_json_scratch, "recharge_voltage_mv",          &g_charge.recharge_mv);
    json_int(g_json_scratch, "charge_current_ma",            &g_charge.current_ma);
    json_int(g_json_scratch, "charge_current_nominal_usb_ma", &g_charge.current_usb_ma);
    json_int(g_json_scratch, "charge_current_nominal_ac_ma",  &g_charge.current_ac_ma);
    json_int(g_json_scratch, "charge_term_current_ma",       &g_charge.term_ma);
    json_int(g_json_scratch, "sys_min_voltage_mv",           &g_charge.sys_min_mv);
    const char *sn = find_json_key(g_json_scratch, "device_serial_number");
    if (sn) parse_json_string(sn, g_serial, sizeof(g_serial));

    /* Parse IMU calibration block */
    const char *imu = find_json_key(g_json_scratch, "imu");
    if (imu) {
        float v[3];
        const char *k;
        if ((k = find_json_key(imu, "acc_bias"))  && parse_float_array(k, v, 3) == 3) out_dev->acc_bias  = lr_v3(v[0], v[1], v[2]);
        if ((k = find_json_key(imu, "acc_scale")) && parse_float_array(k, v, 3) == 3) out_dev->acc_scale = lr_v3(v[0], v[1], v[2]);
        if ((k = find_json_key(imu, "gyro_bias")) && parse_float_array(k, v, 3) == 3) out_dev->gyro_bias = lr_v3(v[0], v[1], v[2]);
        if ((k = find_json_key(imu, "position"))  && parse_float_array(k, v, 3) == 3) out_dev->imu_pos_in_body = lr_v3(v[0], v[1], v[2]);

        lr_vec3_t px = lr_v3(1, 0, 0), pz = lr_v3(0, 0, 1);
        if ((k = find_json_key(imu, "plus_x")) && parse_float_array(k, v, 3) == 3) px = lr_v3_normalize(lr_v3(v[0], v[1], v[2]));
        if ((k = find_json_key(imu, "plus_z")) && parse_float_array(k, v, 3) == 3) pz = lr_v3_normalize(lr_v3(v[0], v[1], v[2]));
        lr_vec3_t py = lr_v3_normalize(lr_v3_cross(pz, px));
        px = lr_v3_cross(py, pz);
        /* Columns of body_from_imu are IMU axes expressed in body frame */
        out_dev->body_from_imu.m[0][0] = px.x; out_dev->body_from_imu.m[0][1] = py.x; out_dev->body_from_imu.m[0][2] = pz.x;
        out_dev->body_from_imu.m[1][0] = px.y; out_dev->body_from_imu.m[1][1] = py.y; out_dev->body_from_imu.m[1][2] = pz.y;
        out_dev->body_from_imu.m[2][0] = px.z; out_dev->body_from_imu.m[2][1] = py.z; out_dev->body_from_imu.m[2][2] = pz.z;
    }

    /* Parse lighthouse_config: channelMap, modelPoints, modelNormals */
    const char *lh = find_json_key(g_json_scratch, "lighthouse_config");
    if (lh) {
        const char *k;
        float cmap[LR_MAX_SENSORS];
        int n_pts = 0, n_nrm = 0, n_map = 0;
        if ((k = find_json_key(lh, "modelPoints")))  n_pts = parse_vec3_array(k, out_dev->points, LR_MAX_SENSORS);
        if ((k = find_json_key(lh, "modelNormals"))) n_nrm = parse_vec3_array(k, out_dev->normals, LR_MAX_SENSORS);
        if ((k = find_json_key(lh, "channelMap")))   n_map = parse_float_array(k, cmap, LR_MAX_SENSORS);
        int n = (n_pts < n_nrm) ? n_pts : n_nrm;
        out_dev->num_sensors = (uint8_t)n;
        for (int i = 0; i < n; i++) {
            out_dev->normals[i] = lr_v3_normalize(out_dev->normals[i]);
            int port = (i < n_map) ? (int)(cmap[i] + 0.5f) : i;
            if (port >= 0 && port < (int)LR_MAX_SENSORS) {
                out_dev->port_to_sensor[port] = (int8_t)i;
            }
        }
    }
    return out_dev->num_sensors >= 6u;
}

/* Base Station Pose Persistence in 0x0047A000 (8 KB = 16 pages of 512B on SAMG55) */
#define LR_BASE_STORE_MAGIC 0x4C524231u /* "LRB1" */
#define LR_BASE_STORE_VERSION 2u        /* 2: lr_base_station_t with pending pose / reset count / variance */

typedef struct {
    uint32_t          magic;
    uint32_t          version;
    lr_base_station_t stations[LR_MAX_BASES];
    uint32_t          crc32;
} lr_base_flash_blob_t;

/* EFC erase/write executes from RAM so Flash isn't read during EEFC busy */
__attribute__((section(".ramfunc"), noinline))
static void efc_exec_ram(uint32_t fcr_val) {
    EFC->FCR = fcr_val;
    while ((EFC->FSR & 1u) == 0u) {} /* FRDY */
}

bool hal_flash_save_base_poses(const lr_base_station_t stations[LR_MAX_BASES]) {
    static lr_base_flash_blob_t blob;
    typedef char blob_fits[(sizeof(lr_base_flash_blob_t) <= 0x2000u) ? 1 : -1];
    (void)sizeof(blob_fits);
    /* Only write if the partition table really has the 8 KB slot at 0x0047A000: "data_store" on
     * Tracker 3.0 (erased in the stock image of LHR-2FBFF859; outside the application, so it
     * survives firmware updates), "trackpad" on other Watchman layouts. Never touch stored_conf,
     * descriptors or ice40_image. */
    watchman_part_t part;
    bool slot_ok = (hal_flash_find_partition("data_store", &part) || hal_flash_find_partition("trackpad", &part)) &&
                   part.addr == FLASH_LR_BASES_ADDR && part.max_len >= 0x2000u;
    if (!slot_ok) return false;
    blob.magic   = LR_BASE_STORE_MAGIC;
    blob.version = LR_BASE_STORE_VERSION;
    memcpy(blob.stations, stations, sizeof(blob.stations));
    blob.crc32   = lr_crc32_ieee((const uint8_t *)&blob, sizeof(blob) - 4u);

    /* SAMG55 page size = 512 bytes; erase 16 pages (8 KB) at 0x0047A000 via EPA (0x07) */
    uint32_t first_page = (FLASH_LR_BASES_ADDR - FLASH_BASE_ADDR) / 512u;
    __asm volatile ("cpsid i");
    /* FARG for EPA 16 pages: (page_number & ~15) | 0x2 */
    efc_exec_ram((0x5Au << 24) | (((first_page & ~15u) | 2u) << 8) | 0x07u);

    const uint32_t *src = (const uint32_t *)&blob;
    uint32_t nwords = (sizeof(blob) + 3u) / 4u;
    uint32_t page = first_page;
    uint32_t off = 0;
    while (off < nwords) {
        volatile uint32_t *dst = (volatile uint32_t *)(FLASH_BASE_ADDR + page * 512u);
        for (uint32_t w = 0; w < 128u; w++) {
            dst[w] = (off < nwords) ? src[off++] : 0xFFFFFFFFu;
        }
        /* WP (Write Page = 0x01) */
        efc_exec_ram((0x5Au << 24) | (page << 8) | 0x01u);
        page++;
    }
    __asm volatile ("cpsie i");
    return true;
}

bool hal_flash_load_base_poses(lr_base_station_t stations[LR_MAX_BASES]) {
    const lr_base_flash_blob_t *blob = (const lr_base_flash_blob_t *)FLASH_LR_BASES_ADDR;
    if (blob->magic != LR_BASE_STORE_MAGIC || blob->version != LR_BASE_STORE_VERSION) return false;
    uint32_t crc = lr_crc32_ieee((const uint8_t *)blob, sizeof(*blob) - 4u);
    if (crc != blob->crc32) return false;
    memcpy(stations, blob->stations, sizeof(blob->stations));
    return true;
}


