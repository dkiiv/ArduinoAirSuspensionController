// ESP32-DualCAN CAN bridge for the OASMan air suspension manifold.
//
// Reads Tesla CAN (CAN0 = VehicleCAN, CAN1 = ChassisCAN, 500 kbit/s), decodes the configured signals
// (speed, gear, steering angle for the built-in Tesla Model 3 profile), and streams them to the
// manifold over BLE as CANREPORT packets (see ESP32_SHARED_LIBS/src/CanBridgeProtocol.h).
// Read-only on the bus: this firmware never transmits CAN frames.

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "ble_bridge.h"
#include "can_bus.h"
#include "car_profile.h"
#include "vehicle_state.h"

static const char *TAG = "dualcan_bridge";

// ESP32-DualCAN board pinout (see hardware/README.md in opencartools/ESP32-DualCAN).
#define PIN_CAN0_TX GPIO_NUM_2
#define PIN_CAN0_RX GPIO_NUM_1
#define PIN_CAN0_STB GPIO_NUM_19
#define PIN_CAN1_TX GPIO_NUM_4
#define PIN_CAN1_RX GPIO_NUM_3
#define PIN_CAN1_STB GPIO_NUM_18
#define CAN_BITRATE_DEFAULT_KBPS 500
#define PROFILE_DIR "/spiffs"

#ifndef CAN_BRIDGE_PASSKEY
#define CAN_BRIDGE_PASSKEY 202778u // BLE_PASSKEY default in ESP32_SHARED_LIBS/src/user_defines.h
#endif

#define REPORT_PERIOD_MS 100u
#define RX_DRAIN_MAX 128
#define RX_STALL_FLUSH_MS 200u // main-loop stall > this -> flush RX queues (no RX timestamps)

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static esp_err_t init_can_bus(can_bus_t *bus, int idx, gpio_num_t tx, gpio_num_t rx, gpio_num_t stb,
                              uint32_t bitrate)
{
    memset(bus, 0, sizeof(*bus));
    esp_err_t err = can_bus_init(bus, idx, tx, rx, stb, bitrate);
    if (err != ESP_OK)
        ESP_LOGE(TAG, "CAN%d init failed (%s): continuing without CAN%d", idx, esp_err_to_name(err), idx);
    return err;
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_LOGI(TAG, "DualCAN CAN bridge starting");

    // Car profile: /spiffs/profile.cfg + the DBC it names (flashed from DualCAN_ESP32/dbc/ with
    // `pio run -e esp32-c6 -t uploadfs`). Without it the CAN buses still run and the error is logged,
    // but no signals are decoded and BLE stays disabled unless built with
    // CAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING=1 (fail-closed provisioning).
    esp_vfs_spiffs_conf_t spiffs_cfg = {
        .base_path = PROFILE_DIR,
        .partition_label = NULL,
        .max_files = 4,
        .format_if_mount_failed = false,
    };
    static car_profile_t profile;
    memset(&profile, 0, sizeof(profile));
    esp_err_t spiffs_err = esp_vfs_spiffs_register(&spiffs_cfg);
    uint32_t bitrate = CAN_BITRATE_DEFAULT_KBPS;
    if (spiffs_err != ESP_OK)
    {
        ESP_LOGE(TAG, "SPIFFS mount failed (%s): flash the DBC folder with `pio run -e esp32-c6 -t uploadfs`",
                 esp_err_to_name(spiffs_err));
    }
    else
    {
        char perr[192];
        if (car_profile_load(&profile, PROFILE_DIR, perr, sizeof(perr)))
        {
            bitrate = profile.bitrate_kbps;
            ESP_LOGI(TAG, "profile: %s (%s) bitrate=%" PRIu32 " kbps wheelbase=%.3f m steer_ratio=%.2f",
                     profile.dbc_file, profile.defs[CP_SPEED].name, bitrate, profile.wheelbase_m,
                     profile.steer_ratio);
            ESP_LOGI(TAG, "  speed bus=%d gear=%s(g%d)%s steering=%s%s%s", profile.defs[CP_SPEED].bus,
                     profile.idx_gear >= 0 ? profile.defs[CP_GEAR].name : "none", profile.gear_count,
                     profile.idx_steer >= 0 ? "" : "(no steering signal)",
                     profile.idx_steer >= 0 ? profile.defs[CP_STEER].name : "-",
                     profile.has_steer_validity ? "+validity" : "", profile.has_steer_status ? "+status" : "");
        }
        else
        {
            ESP_LOGE(TAG, "car profile load failed: %s", perr);
            ESP_LOGE(TAG, "put <your>.dbc + profile.cfg in DualCAN_ESP32/dbc/ and run `pio run -e esp32-c6 -t uploadfs`");
        }
    }

    // Per-bus init: a fault on one bus must not take down the other bus or BLE.
    // can_bus_* guard on a NULL handle, so a failed (zeroed) bus is inert in the
    // loop below while the surviving bus still decodes; bus-alive flags report
    // the dead one. If both fail the device/BLE still start (BLE may stay
    // unprovisioned as before) rather than reboot-looping on ESP_ERROR_CHECK.
    // Hardware-level only: verify on a bench with one bus unplugged.
    can_bus_t can0, can1;
    esp_err_t can0_err = init_can_bus(&can0, 0, PIN_CAN0_TX, PIN_CAN0_RX, PIN_CAN0_STB, bitrate);
    esp_err_t can1_err = init_can_bus(&can1, 1, PIN_CAN1_TX, PIN_CAN1_RX, PIN_CAN1_STB, bitrate);
    if (can0_err != ESP_OK && can1_err != ESP_OK)
        ESP_LOGE(TAG, "both CAN buses failed to initialise: BLE/profile state still initialised, no CAN frames will decode");

    vehicle_state_t vs;
    vehicle_state_init(&vs, &profile);

    // Fail closed: the bridge only connects with explicit per-vehicle provisioning. The shared
    // default key ("OASM") and the default "OASMan" manifold name are rejected unless built with
    // -DCAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING=1 for a deliberate bench/setup session.
    bool bleProvisioned = false;
#if CAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING
    bleProvisioned = true;
#else
    bleProvisioned = profile.valid && can_bridge_ble_name_valid(profile.ble_name) &&
                     strcmp(profile.ble_name, "OASMan") != 0 && profile.bridge_key != 0 &&
                     profile.bridge_key != (uint32_t)CAN_BRIDGE_DEFAULT_KEY;
#endif
    if (bleProvisioned)
    {
        ble_bridge_init(CAN_BRIDGE_PASSKEY, profile.bridge_key ? profile.bridge_key : (uint32_t)CAN_BRIDGE_AUTH_KEY,
                        profile.ble_name);
    }
    else
    {
        ESP_LOGE(TAG, "BLE disabled: not provisioned. Set unique ble_name= (1..%d chars, exact manifold bleName, "
                      "not 'OASMan') and a unique non-zero bridge_key (not default) — either bridge_key= in "
                      "profile.cfg or a non-default -DCAN_BRIDGE_AUTH_KEY= build flag; profile.cfg values win, "
                      "so replace the shipped ble_name= placeholder and replace or delete bridge_key= — "
                      "and build the manifold with the matching -DCAN_BRIDGE_AUTH_KEY=...; for a deliberate "
                      "bench session build this firmware with -DCAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING=1 and "
                      "set ble_name=OASMan (or delete the ble_name= line).",
                 CAN_BRIDGE_BLE_NAME_MAX);
    }
    uint32_t last_report = 0;
    uint32_t last_stat = now_ms();
    uint32_t last_rx_drain = now_ms();
    can_bridge_report_t last = {0};
    while (1)
    {
        const uint32_t now = now_ms();
        // Backlog guard: the classic TWAI RX queue has no receive timestamp, so a main-loop stall
        // would drain old frames timestamped "now" and make them look fresh. If the loop stalled,
        // discard everything queued on both buses; only frames received after the stall are used.
        if ((uint32_t)(now - last_rx_drain) > RX_STALL_FLUSH_MS)
        {
            ESP_LOGW(TAG, "RX drain stalled %lu ms -> flushing queued frames (cannot be trusted fresh)",
                     (unsigned long)(uint32_t)(now - last_rx_drain));
            can_bus_flush(&can0);
            can_bus_flush(&can1);
        }
        last_rx_drain = now;

        can_bus_t *buses[2] = {&can0, &can1};
        for (int bus_idx = 0; bus_idx < 2; bus_idx++)
        {
            for (int pass = 0; pass < RX_DRAIN_MAX; pass++)
            {
                twai_message_t msg;
                if (!can_bus_receive(buses[bus_idx], &msg))
                    break;
                if (msg.extd || msg.rtr)
                    continue; // standard data frames only
                vehicle_state_on_frame(&vs, bus_idx, msg.identifier, msg.data, msg.data_length_code, now);
            }
        }

        can_bus_service(&can0, now);
        can_bus_service(&can1, now);

        if ((uint32_t)(now - last_report) >= REPORT_PERIOD_MS)
        {
            last_report = now;
            vehicle_state_build_report(&vs, now, &last);
            ble_bridge_tick(now, &last);
        }
        else
        {
            ble_bridge_tick(now, NULL);
        }

        if ((uint32_t)(now - last_stat) >= 10000u)
        {
            last_stat = now;
            ESP_LOGI(TAG, "bus0 rx=%" PRIu32 " bus1 rx=%" PRIu32 " ble=%s flags=0x%02x speed=%u gear=%u steer=%d latacc=%d",
                     can0.rx_frames, can1.rx_frames, ble_bridge_authenticated() ? "ready" : "searching", last.flags,
                     last.speed_ms10, last.gear, last.steer_deg10, last.lat_accel_ms2);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
