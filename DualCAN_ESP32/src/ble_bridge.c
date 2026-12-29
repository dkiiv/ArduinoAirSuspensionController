#include "ble_bridge.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"

static const char *TAG = "ble_bridge";

// OASMan manifold GATT (src/bluetooth/oasman_service.gatt). NimBLE 128-bit UUIDs are little-endian.
// service 679425c8-d3b4-4491-9eb2-3e3d15b625f0
static const ble_uuid128_t OASMAN_SVC_UUID = BLE_UUID128_INIT(
    0xf0, 0x25, 0xb6, 0x15, 0x3d, 0x3e, 0xb2, 0x9e, 0x91, 0x44, 0xb4, 0xd3, 0xc8, 0x25, 0x94, 0x67);
// REST characteristic f573f13f-b38e-415e-b8f0-59a6a19a4e02 (WRITE + NOTIFY)
static const ble_uuid128_t OASMAN_REST_UUID = BLE_UUID128_INIT(
    0x02, 0x4e, 0x9a, 0xa1, 0xa6, 0x59, 0xf0, 0xb8, 0x5e, 0x41, 0x8e, 0xb3, 0x3f, 0xf1, 0x73, 0xf5);

typedef enum
{
    BB_IDLE,
    BB_SCANNING,
    BB_CONNECTING,
    BB_MTU,
    BB_DISC_SVC,
    BB_DISC_CHR,
    BB_DISC_CCCD,
    BB_SUBSCRIBING,
    BB_AUTH_SENDING,
    BB_WAIT_AUTH,
    BB_READY,
} bb_state_t;

static struct
{
    bb_state_t state;
    uint32_t passkey;
    uint32_t bridge_key;
    char want_name[32]; // empty = exact prefix "OASMan" match; set = exact name match
    uint8_t own_addr_type;
    bool synced;
    uint32_t state_since_ms;
    uint32_t retry_at_ms;

    uint16_t conn_handle;
    uint16_t svc_start, svc_end;
    uint16_t rest_def_handle, rest_val_handle, cccd_handle;

    bool have_peer;
    ble_addr_t peer;

    bool write_busy;
    uint32_t write_sent_ms;
} s = {.state = BB_IDLE, .conn_handle = BLE_HS_CONN_HANDLE_NONE};

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void reset_link(void)
{
    s.state = BB_IDLE;
    s.conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s.svc_start = s.svc_end = 0;
    s.rest_def_handle = s.rest_val_handle = s.cccd_handle = 0;
    s.have_peer = false;
    s.write_busy = false;
    s.retry_at_ms = now_ms() + 2000;
}

// Terminate the current link and immediately reset state so timeout paths don't repeat every tick.
static void abort_link(uint8_t reason)
{
    const uint16_t h = s.conn_handle;
    if (h != BLE_HS_CONN_HANDLE_NONE)
        ble_gap_terminate(h, reason);
    reset_link();
}

static void start_scan(void);
static void start_connect(void);
static void start_disc_svc(void);
static void send_auth(void);
static int svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *arg);
static int chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *arg);
static int dsc_cb(uint16_t conn_handle, const struct ble_gatt_error *error, uint16_t chr_val_handle,
                  const struct ble_gatt_dsc *dsc, void *arg);

static int scan_event_cb(struct ble_gap_event *event, void *arg);

static int mtu_cb(uint16_t conn_handle, const struct ble_gatt_error *error, uint16_t mtu, void *arg)
{
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    ESP_LOGI(TAG, "MTU exchange: status=%d mtu=%u", error ? error->status : -1, mtu);
    if (s.state != BB_MTU)
        return 0;
    if ((error && error->status != 0) || mtu < 107)
    {
        // 104-byte CANREPORT + 3-byte ATT header needs ATT_MTU >= 107.
        ESP_LOGW(TAG, "MTU unusable (%u) -> disconnect", mtu);
        ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    start_disc_svc();
    return 0;
}

static int gap_event_cb(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0)
        {
            ESP_LOGW(TAG, "connect failed status=%d", event->connect.status);
            reset_link();
            return 0;
        }
        s.conn_handle = event->connect.conn_handle;
        ESP_LOGI(TAG, "connected handle=%u", s.conn_handle);
        s.state = BB_MTU;
        s.state_since_ms = now_ms();
        {
            int rc = ble_gattc_exchange_mtu(s.conn_handle, mtu_cb, NULL);
            if (rc != 0)
            {
                ESP_LOGW(TAG, "MTU exchange request rc=%d -> disconnect", rc);
                ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            }
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        if (event->disconnect.conn.conn_handle != s.conn_handle)
            return 0; // stale disconnect for a previous link
        ESP_LOGW(TAG, "disconnected reason=0x%x", event->disconnect.reason);
        reset_link();
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX:
        if (event->notify_rx.conn_handle != s.conn_handle)
            return 0;
        if (event->notify_rx.attr_handle == s.rest_val_handle && event->notify_rx.om)
        {
            uint8_t buf[CAN_BRIDGE_BTOAS_SIZE];
            uint16_t len = OS_MBUF_PKTLEN(event->notify_rx.om);
            if (len != CAN_BRIDGE_BTOAS_SIZE)
            {
                ESP_LOGW(TAG, "ignoring short/long REST notification len=%u", len);
                return 0;
            }
            if (os_mbuf_copydata(event->notify_rx.om, 0, len, buf) != 0)
            {
                ESP_LOGW(TAG, "dropping REST notification: os_mbuf_copydata failed");
                return 0;
            }
            if (s.state != BB_WAIT_AUTH && s.state != BB_AUTH_SENDING)
                return 0; // only an auth response while waiting for auth is meaningful
            const int res = can_bridge_auth_result(buf, len);
            if (res == 1)
            {
                ESP_LOGI(TAG, "authenticated as CAN bridge");
                s.state = BB_READY;
                s.state_since_ms = now_ms();
                s.write_busy = false;
            }
            else if (res == 2)
            {
                ESP_LOGE(TAG, "authentication FAILED (passkey mismatch)");
                ble_gap_terminate(s.conn_handle, BLE_ERR_AUTH_FAIL);
            }
            else if (res == -1)
            {
                // request echo / waiting, keep waiting for the final result
            }
            else
            {
                ESP_LOGW(TAG, "unexpected REST notification during auth (type %d)", res);
            }
        }
        return 0;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        if (s.state == BB_SCANNING)
        {
            if (s.have_peer)
                start_connect(); // an explicit cancel does not emit DISC_COMPLETE; cover both paths
            else
            {
                s.state = BB_IDLE;
                s.retry_at_ms = now_ms() + 1000;
            }
        }
        return 0;

    default:
        return 0;
    }
}

static void start_scan(void)
{
    if (!s.synced)
        return;
    s.have_peer = false;
    s.state = BB_SCANNING;
    s.state_since_ms = now_ms();
    struct ble_gap_disc_params params;
    memset(&params, 0, sizeof(params));
    params.filter_policy = BLE_HCI_SCAN_FILT_NO_WL;
    params.passive = 0; // active scan: the manifold's name is in the advertising packet, but scan responses help
    params.filter_duplicates = 1;
    int rc = ble_gap_disc(s.own_addr_type, 6000, &params, scan_event_cb, NULL);
    if (rc != 0)
    {
        ESP_LOGW(TAG, "ble_gap_disc rc=%d", rc);
        s.state = BB_IDLE;
        s.retry_at_ms = now_ms() + 2000;
    }
    else
    {
        ESP_LOGI(TAG, "scanning for OASMan manifold...");
    }
}

static bool adv_matches(const struct ble_hs_adv_fields *f)
{
    // Require both the expected manifold identity and the OASMan service UUID in the advertisement:
    // with several vehicles/manifolds nearby, matching either one alone could attach to another car.
    bool name_ok = false;
    if (f->name && f->name_len)
    {
        if (s.want_name[0])
        {
            name_ok = (f->name_len == (uint8_t)strlen(s.want_name) &&
                       memcmp(f->name, s.want_name, f->name_len) == 0);
        }
        else
        {
            name_ok = (f->name_len >= 6 && memcmp(f->name, "OASMan", 6) == 0);
        }
    }
    bool uuid_ok = false;
    if (f->uuids128)
    {
        for (int i = 0; i < f->num_uuids128; i++)
        {
            if (memcmp(f->uuids128[i].value, OASMAN_SVC_UUID.value, 16) == 0)
                uuid_ok = true;
        }
    }
    if (name_ok && uuid_ok)
        return true;
    if (name_ok && !uuid_ok)
        ESP_LOGI(TAG, "ignoring OASMan-named advertiser without the OASMan service UUID");
    return false;
}

// Begin connecting to the peer recorded by the scan. ble_gap_disc_cancel() does NOT emit
// BLE_GAP_EVENT_DISC_COMPLETE (NimBLE resets the master state silently), so the connect must be
// issued right here; waiting for that event left the bridge scanning forever.
static void start_connect(void)
{
    if (!s.have_peer)
        return;
    s.state = BB_CONNECTING;
    s.state_since_ms = now_ms();
    int rc = ble_gap_connect(s.own_addr_type, &s.peer, 10000, NULL, gap_event_cb, NULL);
    if (rc != 0)
    {
        ESP_LOGW(TAG, "ble_gap_connect rc=%d", rc);
        reset_link();
    }
}

static int scan_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type == BLE_GAP_EVENT_DISC)
    {
        struct ble_hs_adv_fields fields;
        if (ble_hs_adv_parse_fields(&fields, event->disc.data, event->disc.length_data) == 0 &&
            adv_matches(&fields))
        {
            s.peer = event->disc.addr;
            s.have_peer = true;
            ESP_LOGI(TAG, "found manifold %02X:%02X:%02X:%02X:%02X:%02X rssi=%d", s.peer.val[5], s.peer.val[4],
                     s.peer.val[3], s.peer.val[2], s.peer.val[1], s.peer.val[0], event->disc.rssi);
            if (ble_gap_disc_cancel() == 0)
                start_connect(); // scanning is fully aborted on success: connect now
            else
            {
                // Cancel failed: do not leave a stale retry_at_ms, or the next
                // tick would immediately rescan and lose the recorded peer.
                // Keep have_peer so a DISC_COMPLETE can still connect; the
                // deferred retry is the fallback if no DISC_COMPLETE lands.
                ESP_LOGW(TAG, "ble_gap_disc_cancel failed: deferring rescan");
                s.state = BB_IDLE;
                s.retry_at_ms = now_ms() + 2000;
            }
        }
    }
    else if (event->type == BLE_GAP_EVENT_DISC_COMPLETE)
    {
        return gap_event_cb(event, NULL);
    }
    return 0;
}

static int svc_cb(uint16_t conn_handle, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc,
                  void *arg)
{
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    if (!error)
    {
        ESP_LOGW(TAG, "service discovery callback with NULL error -> aborting link");
        abort_link(BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    if (error->status == 0)
    {
        if (!svc)
        {
            ESP_LOGW(TAG, "service discovery success with NULL svc -> aborting link");
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        s.svc_start = svc->start_handle;
        s.svc_end = svc->end_handle;
    }
    else if (error->status == BLE_HS_EDONE)
    {
        if (!s.svc_start)
        {
            ESP_LOGW(TAG, "OASMan service not found");
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        s.state = BB_DISC_CHR;
        s.state_since_ms = now_ms();
        int rc = ble_gattc_disc_chrs_by_uuid(s.conn_handle, s.svc_start, s.svc_end, &OASMAN_REST_UUID.u, chr_cb, NULL);
        if (rc != 0)
        {
            ESP_LOGW(TAG, "characteristic discovery rc=%d", rc);
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    else
    {
        ESP_LOGW(TAG, "service discovery failed status=%d -> aborting link", error->status);
        abort_link(BLE_ERR_REM_USER_CONN_TERM);
    }
    return 0;
}

static int chr_cb(uint16_t conn_handle, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr,
                  void *arg)
{
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    if (!error)
    {
        ESP_LOGW(TAG, "characteristic discovery callback with NULL error -> aborting link");
        abort_link(BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    if (error->status == 0)
    {
        if (!chr)
        {
            ESP_LOGW(TAG, "characteristic discovery success with NULL chr -> aborting link");
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        s.rest_def_handle = chr->def_handle;
        s.rest_val_handle = chr->val_handle;
    }
    else if (error->status == BLE_HS_EDONE)
    {
        if (!s.rest_val_handle)
        {
            ESP_LOGW(TAG, "REST characteristic not found");
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        s.state = BB_DISC_CCCD;
        s.state_since_ms = now_ms();
        s.cccd_handle = 0;
        // Restrict descriptor discovery to the REST characteristic's descriptor range. NimBLE starts at
        // start_handle + 1 and reports start_handle as chr_val_handle for every descriptor, so scanning
        // to svc_end made chr_val_handle == rest_val_handle match every CCCD in the service (the valve
        // CCCD overwrote the REST one) and crossed a 128-bit characteristic value handle (BTstack/NimBLE
        // can then use 128-bit FIND_INFO, making ble_uuid_u16 return 0). The manifold layout puts the
        // REST CCCD at rest_val_handle + 1 (0x000d for REST value 0x000c).
        int rc = ble_gattc_disc_all_dscs(s.conn_handle, s.rest_val_handle, (uint16_t)(s.rest_val_handle + 1),
                                         dsc_cb, NULL);
        if (rc != 0)
        {
            ESP_LOGW(TAG, "descriptor discovery rc=%d", rc);
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    else
    {
        ESP_LOGW(TAG, "characteristic discovery failed status=%d -> aborting link", error->status);
        abort_link(BLE_ERR_REM_USER_CONN_TERM);
    }
    return 0;
}

static int auth_write_cb(uint16_t conn_handle, const struct ble_gatt_error *error, struct ble_gatt_attr *attr,
                         void *arg)
{
    (void)attr;
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    if (error->status != 0)
    {
        ESP_LOGW(TAG, "auth write status=%d", error->status);
        ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    if (s.state == BB_AUTH_SENDING)
    {
        // A fast manifold notification may have already moved us to BB_READY before this callback.
        s.state = BB_WAIT_AUTH;
        s.state_since_ms = now_ms();
    }
    return 0;
}

static void send_auth(void)
{
    uint8_t auth[CAN_BRIDGE_BTOAS_SIZE];
    can_bridge_encode_auth_key(auth, s.passkey, s.bridge_key);
    s.state = BB_AUTH_SENDING;
    s.state_since_ms = now_ms();
    int rc = ble_gattc_write_flat(s.conn_handle, s.rest_val_handle, auth, sizeof(auth), auth_write_cb, NULL);
    if (rc != 0)
    {
        ESP_LOGW(TAG, "auth write rc=%d", rc);
        ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

static int cccd_write_cb(uint16_t conn_handle, const struct ble_gatt_error *error, struct ble_gatt_attr *attr,
                         void *arg)
{
    (void)attr;
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    if (error->status != 0)
    {
        ESP_LOGW(TAG, "CCCD write status=%d", error->status);
        ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    send_auth();
    return 0;
}

static int dsc_cb(uint16_t conn_handle, const struct ble_gatt_error *error, uint16_t chr_val_handle,
                  const struct ble_gatt_dsc *dsc, void *arg)
{
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    if (!error)
    {
        ESP_LOGW(TAG, "descriptor discovery callback with NULL error -> aborting link");
        abort_link(BLE_ERR_REM_USER_CONN_TERM);
        return 0;
    }
    if (error->status == 0)
    {
        if (!dsc)
        {
            ESP_LOGW(TAG, "descriptor discovery success with NULL dsc -> aborting link");
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        // Accept only the REST CCCD at its expected handle (value handle + 1), first match only. This
        // keeps another characteristic's CCCD from ever overwriting the REST subscription handle.
        if (chr_val_handle == s.rest_val_handle &&
            dsc->handle == (uint16_t)(s.rest_val_handle + 1) &&
            ble_uuid_u16(&dsc->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16 &&
            s.cccd_handle == 0)
            s.cccd_handle = dsc->handle;
    }
    else if (error->status == BLE_HS_EDONE)
    {
        if (!s.cccd_handle)
        {
            ESP_LOGW(TAG, "REST CCCD not found");
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            return 0;
        }
        s.state = BB_SUBSCRIBING;
        s.state_since_ms = now_ms();
        static const uint8_t enable_notify[2] = {0x01, 0x00};
        int rc = ble_gattc_write_flat(s.conn_handle, s.cccd_handle, enable_notify, sizeof(enable_notify),
                                      cccd_write_cb, NULL);
        if (rc != 0)
        {
            ESP_LOGW(TAG, "CCCD write rc=%d", rc);
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
    else
    {
        ESP_LOGW(TAG, "descriptor discovery failed status=%d -> aborting link", error->status);
        abort_link(BLE_ERR_REM_USER_CONN_TERM);
    }
    return 0;
}

static void start_disc_svc(void)
{
    s.state = BB_DISC_SVC;
    s.state_since_ms = now_ms();
    s.svc_start = s.svc_end = 0;
    s.rest_def_handle = s.rest_val_handle = s.cccd_handle = 0;
    int rc = ble_gattc_disc_svc_by_uuid(s.conn_handle, &OASMAN_SVC_UUID.u, svc_cb, NULL);
    if (rc != 0)
    {
        ESP_LOGW(TAG, "service discovery rc=%d", rc);
        ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
}

static int write_cb(uint16_t conn_handle, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg)
{
    (void)attr;
    (void)arg;
    if (conn_handle != s.conn_handle)
        return 0;
    s.write_busy = false;
    if (error->status != 0)
    {
        ESP_LOGW(TAG, "CANREPORT write status=%d -> reconnect", error->status);
        ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
    }
    return 0;
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s.own_addr_type);
    s.synced = true;
    ESP_LOGI(TAG, "NimBLE synced (own addr type %u)", s.own_addr_type);
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "NimBLE host reset reason=%d", reason);
    s.synced = false;
    s.state = BB_IDLE;
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_bridge_init(uint32_t passkey, uint32_t bridge_key, const char *expected_name)
{
    memset(&s, 0, sizeof(s));
    s.passkey = passkey;
    s.bridge_key = bridge_key;
    if (expected_name && expected_name[0])
    {
        strncpy(s.want_name, expected_name, sizeof(s.want_name) - 1);
        s.want_name[sizeof(s.want_name) - 1] = '\0';
    }
    s.conn_handle = BLE_HS_CONN_HANDLE_NONE;
    nimble_port_init();
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    nimble_port_freertos_init(host_task);
}

bool ble_bridge_authenticated(void)
{
    return s.state == BB_READY;
}

void ble_bridge_tick(uint32_t t_ms, const can_bridge_report_t *report)
{
    if (!s.synced)
        return;

    // state timeouts
    switch (s.state)
    {
    case BB_SCANNING:
        if ((uint32_t)(t_ms - s.state_since_ms) > 8000) // scan is 6 s; recover if no result/cancel landed
        {
            ESP_LOGW(TAG, "scan timeout -> restart");
            ble_gap_disc_cancel();
            reset_link();
        }
        break;
    case BB_CONNECTING:
        if ((uint32_t)(t_ms - s.state_since_ms) > 9000)
        {
            ESP_LOGW(TAG, "connect timeout");
            ble_gap_conn_cancel();
            reset_link();
        }
        break;
    case BB_MTU:
        if ((uint32_t)(t_ms - s.state_since_ms) > 5000)
        {
            ESP_LOGW(TAG, "MTU exchange timeout");
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
        }
        break;
    case BB_DISC_SVC:
    case BB_DISC_CHR:
    case BB_DISC_CCCD:
    case BB_SUBSCRIBING:
    case BB_AUTH_SENDING:
        if ((uint32_t)(t_ms - s.state_since_ms) > 5000)
        {
            ESP_LOGW(TAG, "GATT setup timeout (state %d)", (int)s.state);
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
        }
        break;
    case BB_WAIT_AUTH:
        if ((uint32_t)(t_ms - s.state_since_ms) > 4500)
        {
            ESP_LOGW(TAG, "auth response timeout");
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
        }
        break;
    case BB_READY:
        if (s.write_busy && (uint32_t)(t_ms - s.write_sent_ms) > 1000)
        {
            ESP_LOGW(TAG, "CANREPORT write callback timeout -> reconnect");
            s.write_busy = false;
            abort_link(BLE_ERR_REM_USER_CONN_TERM);
        }
        break;
    default:
        break;
    }

    if (s.state == BB_IDLE && (int32_t)(t_ms - s.retry_at_ms) >= 0)
        start_scan();

    if (s.state == BB_READY && report && !s.write_busy)
    {
        uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE];
        can_bridge_encode_report(pkt, report);
        int rc = ble_gattc_write_flat(s.conn_handle, s.rest_val_handle, pkt, sizeof(pkt), write_cb, NULL);
        if (rc == 0)
        {
            s.write_busy = true;
            s.write_sent_ms = t_ms;
        }
        else
        {
            ESP_LOGW(TAG, "CANREPORT write rc=%d -> reconnect", rc);
            ble_gap_terminate(s.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        }
    }
}
