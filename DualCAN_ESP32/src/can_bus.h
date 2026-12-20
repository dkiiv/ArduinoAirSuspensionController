#pragma once

// ESP32-C6 TWAI setup for the ESP32-DualCAN board (2x TCAN1044 on the stock pinout).
// Pins (github.com/opencartools/ESP32-DualCAN hardware/README.md):
//   CAN0: TX GPIO2, RX GPIO1, STB GPIO19   (Tesla VehicleCAN)
//   CAN1: TX GPIO4, RX GPIO3, STB GPIO18   (Tesla ChassisCAN)

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/twai.h"
#include "esp_err.h"

#define CAN_BRIDGE_BUS_COUNT 2

typedef struct
{
    int bus_id;
    twai_handle_t handle;
    gpio_num_t stb_pin;
    uint32_t rx_frames;
    uint32_t tx_frames;
} can_bus_t;

esp_err_t can_bus_init(can_bus_t *b, int bus_id, gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t stb_pin,
                       uint32_t kbps);

// Non-blocking receive. Returns true when a frame was copied into *msg.
bool can_bus_receive(can_bus_t *b, twai_message_t *msg);

// Discard all currently queued RX frames on this bus (used after a receive stall: queued frames
// have unknown receive time and must not be timestamped as fresh when finally drained).
void can_bus_flush(can_bus_t *b);

// Automatic bus-off recovery (call every loop pass). Never transmits.
void can_bus_service(can_bus_t *b, uint32_t now_ms);
