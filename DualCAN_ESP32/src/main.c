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
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "ble_bridge.h"
#include "can_bus.h"
#include "tesla_model3_profile.h"
#include "vehicle_state.h"

static const char *TAG = "dualcan_bridge";

// ESP32-DualCAN board pinout (see hardware/README.md in opencartools/ESP32-DualCAN).
#define PIN_CAN0_TX GPIO_NUM_2
#define PIN_CAN0_RX GPIO_NUM_1
#define PIN_CAN0_STB GPIO_NUM_19
#define PIN_CAN1_TX GPIO_NUM_4
#define PIN_CAN1_RX GPIO_NUM_3
#define PIN_CAN1_STB GPIO_NUM_18
#define CAN_BITRATE_KBPS 500

#ifndef CAN_BRIDGE_PASSKEY
#define CAN_BRIDGE_PASSKEY 202778u // BLE_PASSKEY default in ESP32_SHARED_LIBS/src/user_defines.h
#endif

#define REPORT_PERIOD_MS 100u
#define RX_DRAIN_MAX 128

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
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

    ESP_LOGI(TAG, "DualCAN CAN bridge starting; passkey %" PRIu32, (uint32_t)CAN_BRIDGE_PASSKEY);

    can_bus_t can0, can1;
    ESP_ERROR_CHECK(can_bus_init(&can0, 0, PIN_CAN0_TX, PIN_CAN0_RX, PIN_CAN0_STB, CAN_BITRATE_KBPS));
    ESP_ERROR_CHECK(can_bus_init(&can1, 1, PIN_CAN1_TX, PIN_CAN1_RX, PIN_CAN1_STB, CAN_BITRATE_KBPS));

    vehicle_state_t vs;
    vehicle_state_init(&vs, tesla_model3_signals, TSIG_COUNT, TSIG_SPEED, TSIG_GEAR, TSIG_STEER, TSIG_STEER_VALIDITY,
                       TSIG_STEER_STATUS);

    ble_bridge_init(CAN_BRIDGE_PASSKEY);

    uint32_t last_report = 0;
    uint32_t last_stat = now_ms();
    can_bridge_report_t last = {0};
    while (1)
    {
        const uint32_t now = now_ms();

        for (int pass = 0; pass < RX_DRAIN_MAX; pass++)
        {
            twai_message_t msg;
            if (!can_bus_receive(&can0, &msg))
                break;
            if (msg.extd || msg.rtr)
                continue; // standard data frames only
            vehicle_state_on_frame(&vs, 0, msg.identifier, msg.data, msg.data_length_code, now);
        }
        for (int pass = 0; pass < RX_DRAIN_MAX; pass++)
        {
            twai_message_t msg;
            if (!can_bus_receive(&can1, &msg))
                break;
            if (msg.extd || msg.rtr)
                continue;
            vehicle_state_on_frame(&vs, 1, msg.identifier, msg.data, msg.data_length_code, now);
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
            ESP_LOGI(TAG, "bus0 rx=%" PRIu32 " bus1 rx=%" PRIu32 " ble=%s flags=0x%02x speed=%u gear=%u steer=%d",
                     can0.rx_frames, can1.rx_frames, ble_bridge_authenticated() ? "ready" : "searching", last.flags,
                     last.speed_ms10, last.gear, last.steer_deg10);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
