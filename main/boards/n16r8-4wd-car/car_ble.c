// ============================================================================
//  小车 BLE 外设（ESP32-S3 仅 BLE，无经典蓝牙 SPP）
//  协议：Nordic UART Service（NUS）
//    Service 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
//    RX(写)   6E400002-B5A3-F393-E0A9-E50E24DCCA9E  手机 -> 小车（文本指令）
//    TX(通知) 6E400003-B5A3-F393-E0A9-E50E24DCCA9E  小车 -> 手机（文本回复）
//  指令：f/b/l/r [1-30] | s/stop | ?/status | ping | help
//  说明：只做普通连接（不配对/不加密），断连回调让调用方自动停车。
// ============================================================================
#include "car_ble.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <stdint.h>

#include "esp_log.h"
#include "esp_err.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define TAG "CarBle"

#define MAX_PCT 30
#define DEF_PCT 20

// NUS UUID（ble_uuid128_t 为小端字节序）
static const ble_uuid128_t SVC_UUID = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
static const ble_uuid128_t RX_UUID = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
static const ble_uuid128_t TX_UUID = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);

static bool            s_started = false;
static volatile bool   s_connected = false;
static uint16_t        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t        s_tx_val_handle = 0;
static uint8_t         s_own_addr_type = 0;

static car_ble_cmd_fn  s_cmd_cb = NULL;
static car_ble_conn_fn s_conn_cb = NULL;
static void*           s_ctx = NULL;

static char     s_status[48] = "idle";
static uint8_t  s_last_resp[20];
static uint16_t s_last_resp_len = 0;

static int  gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt* ctxt, void* arg);
static int  gap_event_cb(struct ble_gap_event* event, void* arg);
static void advertise(void);

// ---------------------------------------------------------------------------
//  发送通知（TX 特征）；默认 MTU 23 时一次最多 20 字节
// ---------------------------------------------------------------------------
static void ble_notify(const char* data, int len)
{
    if (len < 0) len = (int)strlen(data);
    if (len > (int)sizeof(s_last_resp)) len = (int)sizeof(s_last_resp);
    memcpy(s_last_resp, data, (size_t)len);
    s_last_resp_len = (uint16_t)len;

    if (!s_connected || s_conn_handle == BLE_HS_CONN_HANDLE_NONE || s_tx_val_handle == 0) return;

    struct os_mbuf* om = ble_hs_mbuf_from_flat(data, (uint16_t)len);
    if (!om) {
        ESP_LOGW(TAG, "[ble] notify mbuf alloc failed");
        return;
    }
    int rc = ble_gatts_notify_custom(s_conn_handle, s_tx_val_handle, om);
    if (rc != 0) {
        ESP_LOGD(TAG, "[ble] notify not sent rc=%d (client may not subscribe TX)", rc);
    }
}

static void ble_reply(const char* s)
{
    ble_notify(s, (int)strlen(s));
    ESP_LOGI(TAG, "[ble] reply: %s", s);
}

// ---------------------------------------------------------------------------
//  指令解析（在 NimBLE host 任务上下文执行，回调必须快速返回）
// ---------------------------------------------------------------------------
static void handle_line(const char* raw)
{
    char s[64];
    int n = 0;
    const char* p = raw;
    while (*p && n < (int)sizeof(s) - 1) {
        s[n++] = (char)tolower((unsigned char)*p);
        p++;
    }
    s[n] = '\0';
    char* t = s;
    while (*t && isspace((unsigned char)*t)) t++;
    char* e = t + strlen(t);
    while (e > t && isspace((unsigned char)e[-1])) *--e = '\0';
    if (!*t) return;

    if (!strcmp(t, "?") || !strcmp(t, "status")) {
        char r[64];
        snprintf(r, sizeof(r), "ST %s", s_status);
        ble_reply(r);
        return;
    }
    if (!strcmp(t, "ping")) { ble_reply("PONG"); return; }
    if (!strcmp(t, "help")) { ble_reply("f b l r [1-30] s ?"); return; }

    char dir = 0;
    const char* rest = NULL;
    if (!strcmp(t, "s") || !strcmp(t, "stop")) {
        dir = 's'; rest = "";
    } else if (!strncmp(t, "forward", 7)) { dir = 'f'; rest = t + 7; }
    else if (!strncmp(t, "back", 4))      { dir = 'b'; rest = t + 4; }
    else if (!strncmp(t, "left", 4))      { dir = 'l'; rest = t + 4; }
    else if (!strncmp(t, "right", 5))     { dir = 'r'; rest = t + 5; }
    else if ((t[0] == 'f' || t[0] == 'b' || t[0] == 'l' || t[0] == 'r') &&
             (t[1] == '\0' || t[1] == ' ' || t[1] == '=' || isdigit((unsigned char)t[1]))) {
        dir = t[0]; rest = t + 1;
    } else {
        ble_reply("ERR use: f/b/l/r [1-30] s ?");
        return;
    }

    if (dir == 's') {
        ble_reply("OK s");
        if (s_cmd_cb) s_cmd_cb('s', 0, s_ctx);
        return;
    }

    while (*rest && (isspace((unsigned char)*rest) || *rest == '=')) rest++;
    int pct = DEF_PCT;
    bool explicit_zero = false;
    if (*rest) {
        if (!isdigit((unsigned char)*rest)) {
            ble_reply("ERR speed 1-30");
            return;
        }
        int v = atoi(rest);
        if (v <= 0) explicit_zero = true;
        else {
            pct = v;
            if (pct > MAX_PCT) pct = MAX_PCT;
        }
    }
    if (explicit_zero) {
        ble_reply("OK s");
        if (s_cmd_cb) s_cmd_cb('s', 0, s_ctx);
        return;
    }

    char r[24];
    snprintf(r, sizeof(r), "OK %c %d", dir, pct);
    ble_reply(r);
    if (s_cmd_cb) s_cmd_cb(dir, pct, s_ctx);
}

// ---------------------------------------------------------------------------
//  GATT 访问回调：arg=1 为 RX(写)，arg=2 为 TX(读)
// ---------------------------------------------------------------------------
static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt* ctxt, void* arg)
{
    (void)conn_handle; (void)attr_handle;
    int which = (int)(intptr_t)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        if (which != 1) return BLE_ATT_ERR_UNLIKELY;
        char buf[80];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len > sizeof(buf) - 1) len = (uint16_t)(sizeof(buf) - 1);
        uint16_t got = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, len, &got) != 0) return BLE_ATT_ERR_UNLIKELY;
        buf[got] = '\0';

        char* start = buf;
        for (char* q = buf; ; q++) {
            char c = *q;
            if (c == '\r' || c == '\n' || c == ';' || c == '\0') {
                *q = '\0';
                if (q > start) handle_line(start);
                start = q + 1;
                if (c == '\0') break;
            }
        }
        return 0;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (which != 2) return BLE_ATT_ERR_UNLIKELY;
        if (s_last_resp_len > 0) {
            if (os_mbuf_append(ctxt->om, s_last_resp, s_last_resp_len) != 0) {
                return BLE_ATT_ERR_INSUFFICIENT_RES;
            }
        }
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def GATT_SVCS[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &SVC_UUID.u,
        .characteristics = (struct ble_gatt_chr_def[]){
            {
                .uuid = &RX_UUID.u,
                .access_cb = gatt_access_cb,
                .arg = (void*)(intptr_t)1,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = &TX_UUID.u,
                .access_cb = gatt_access_cb,
                .arg = (void*)(intptr_t)2,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_tx_val_handle,
            },
            { 0 },
        },
    },
    { 0 },
};

// ---------------------------------------------------------------------------
//  广播
// ---------------------------------------------------------------------------
static void advertise(void)
{
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    struct ble_hs_adv_fields rsp;
    int rc;

    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &SVC_UUID;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGW(TAG, "[ble] set adv fields failed rc=%d", rc);
        return;
    }

    memset(&rsp, 0, sizeof(rsp));
    const char* name = ble_svc_gap_device_name();
    rsp.name = (uint8_t*)name;
    rsp.name_len = (uint8_t)strlen(name);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGW(TAG, "[ble] set scan rsp failed rc=%d", rc);
        return;
    }

    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, gap_event_cb, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "[ble] adv start failed rc=%d", rc);
    } else {
        ESP_LOGI(TAG, "[ble] advertising: %s", name);
    }
}

// ---------------------------------------------------------------------------
//  GAP 事件
// ---------------------------------------------------------------------------
static int gap_event_cb(struct ble_gap_event* event, void* arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_connected = true;
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "[ble] phone connected conn=%d", (int)s_conn_handle);
            if (s_conn_cb) s_conn_cb(true, s_ctx);
        } else {
            ESP_LOGW(TAG, "[ble] connect failed status=%d", event->connect.status);
            s_connected = false;
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "[ble] phone disconnected reason=%d", event->disconnect.reason);
        s_connected = false;
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        if (s_conn_cb) s_conn_cb(false, s_ctx);
        advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        ESP_LOGI(TAG, "[ble] subscribe attr=%d notify=%d",
                 event->subscribe.attr_handle, event->subscribe.cur_notify);
        if (event->subscribe.attr_handle == s_tx_val_handle && event->subscribe.cur_notify) {
            ble_reply("RDY");
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "[ble] mtu=%d", event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "[ble] host reset reason=%d", reason);
    s_connected = false;
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "[ble] ensure_addr failed rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "[ble] infer addr type failed rc=%d", rc);
        return;
    }
    advertise();
}

static void host_task(void* param)
{
    (void)param;
    ESP_LOGI(TAG, "[ble] NimBLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// ---------------------------------------------------------------------------
//  对外接口
// ---------------------------------------------------------------------------
bool car_ble_start(const char* device_name, car_ble_cmd_fn on_cmd, car_ble_conn_fn on_conn, void* ctx)
{
    if (s_started) return true;
    if (!device_name || !*device_name) device_name = "XiaoZhi-Car";

    s_cmd_cb = on_cmd;
    s_conn_cb = on_conn;
    s_ctx = ctx;

    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[ble] nimble_port_init failed: %s", esp_err_to_name(ret));
        return false;
    }

    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

#if CONFIG_BT_NIMBLE_GAP_SERVICE
    ble_svc_gap_init();
#endif
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(GATT_SVCS);
    if (rc != 0) {
        ESP_LOGE(TAG, "[ble] gatts_count_cfg failed rc=%d", rc);
        return false;
    }
    rc = ble_gatts_add_svcs(GATT_SVCS);
    if (rc != 0) {
        ESP_LOGE(TAG, "[ble] gatts_add_svcs failed rc=%d", rc);
        return false;
    }

    rc = ble_svc_gap_device_name_set(device_name);
    if (rc != 0) {
        ESP_LOGW(TAG, "[ble] set device name failed rc=%d", rc);
    }

    nimble_port_freertos_init(host_task);
    s_started = true;
    ESP_LOGI(TAG, "[ble] nimble init ok, name=%s", device_name);
    return true;
}

bool car_ble_is_connected(void)
{
    return s_connected;
}

void car_ble_set_status(const char* status)
{
    if (!status) return;
    snprintf(s_status, sizeof(s_status), "%s", status);
}

// 读取最近一次状态快照（供串口控制台的 "?" 查询复用）
const char* car_ble_get_status(void)
{
    return s_status;
}
