#include "can_bus.h"

#include <string.h>

#include "esp_log.h"

static const char *TAG = "can_bus";

static twai_timing_config_t timing_for(uint32_t kbps)
{
    if (kbps == 1000)
    {
        twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();
        return t;
    }
    if (kbps == 250)
    {
        twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
        return t;
    }
    if (kbps == 125)
    {
        twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS();
        return t;
    }
    twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
    return t;
}

esp_err_t can_bus_init(can_bus_t *b, int bus_id, gpio_num_t tx_pin, gpio_num_t rx_pin, gpio_num_t stb_pin,
                       uint32_t kbps)
{
    if (!b || bus_id < 0 || bus_id >= CAN_BRIDGE_BUS_COUNT)
        return ESP_ERR_INVALID_ARG;
    memset(b, 0, sizeof(*b));
    b->bus_id = bus_id;
    b->stb_pin = stb_pin;

    // TCAN1044: STB high = standby, low = normal operation.
    if (stb_pin != GPIO_NUM_NC)
    {
        gpio_reset_pin(stb_pin);
        gpio_set_direction(stb_pin, GPIO_MODE_OUTPUT);
        gpio_set_level(stb_pin, 0);
    }

    // Listen-only: never ACKs or transmits a dominant bit on the bus (strict read-only).
    twai_general_config_t gcfg = TWAI_GENERAL_CONFIG_DEFAULT_V2(bus_id, tx_pin, rx_pin, TWAI_MODE_LISTEN_ONLY);
    gcfg.tx_queue_len = 8;
    gcfg.rx_queue_len = 64; // absorb bursts while the main loop is busy
    twai_timing_config_t tcfg = timing_for(kbps);
    twai_filter_config_t fcfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install_v2(&gcfg, &tcfg, &fcfg, &b->handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "bus%d install failed: %s", bus_id, esp_err_to_name(err));
        b->handle = NULL;
        return err;
    }
    err = twai_start_v2(b->handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "bus%d start failed: %s", bus_id, esp_err_to_name(err));
        twai_driver_uninstall_v2(b->handle);
        b->handle = NULL;
        return err;
    }
    ESP_LOGI(TAG, "bus%d up: tx=GPIO%d rx=GPIO%d stb=GPIO%d %lu kbit/s", bus_id, (int)tx_pin, (int)rx_pin,
             (int)stb_pin, (unsigned long)kbps);
    return ESP_OK;
}

bool can_bus_receive(can_bus_t *b, twai_message_t *msg)
{
    if (!b || !b->handle || !msg)
        return false;
    if (twai_receive_v2(b->handle, msg, 0) != ESP_OK)
        return false;
    b->rx_frames++;
    return true;
}

void can_bus_flush(can_bus_t *b)
{
    if (!b || !b->handle)
        return;
    twai_message_t msg;
    for (int i = 0; i < 256; i++)
    {
        if (twai_receive_v2(b->handle, &msg, 0) != ESP_OK)
            break;
    }
}

void can_bus_service(can_bus_t *b, uint32_t now_ms)
{
    if (!b || !b->handle)
        return;
    static uint32_t off_since[CAN_BRIDGE_BUS_COUNT];
    twai_status_info_t st;
    if (twai_get_status_info_v2(b->handle, &st) != ESP_OK)
        return;
    if (st.state == TWAI_STATE_BUS_OFF)
    {
        if (!off_since[b->bus_id])
            off_since[b->bus_id] = now_ms ? now_ms : 1;
        else if ((uint32_t)(now_ms - off_since[b->bus_id]) >= 1000 &&
                 twai_initiate_recovery_v2(b->handle) == ESP_OK)
        {
            ESP_LOGW(TAG, "bus%d bus-off -> recovery", b->bus_id);
            off_since[b->bus_id] = now_ms ? now_ms : 1; // stays non-zero: "recovery pending"
        }
    }
    else if (st.state != TWAI_STATE_RECOVERING)
    {
        if (st.state == TWAI_STATE_STOPPED && off_since[b->bus_id])
        {
            // Recovery finished (bus-off -> recovering -> stopped); restart the controller. Keep
            // the recovery pending marker on a failed start so the next service call retries.
            ESP_LOGW(TAG, "bus%d recovery complete -> restart", b->bus_id);
            if (twai_start_v2(b->handle) == ESP_OK)
                off_since[b->bus_id] = 0;
        }
        else
        {
            off_since[b->bus_id] = 0;
        }
    }
}
