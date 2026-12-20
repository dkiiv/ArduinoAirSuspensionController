#include "vehicleSignals.h"

#include <Arduino.h>

static portMUX_TYPE vsMux = portMUX_INITIALIZER_UNLOCKED;
static bool s_bridgeConnected = false;
static bool s_haveReport = false;
static uint32_t s_reportAt = 0;
static can_bridge_report_t s_report = {};

void vehicleSignalsSetBridgeConnected(bool connected)
{
    portENTER_CRITICAL(&vsMux);
    s_bridgeConnected = connected;
    portEXIT_CRITICAL(&vsMux);
}

bool vehicleSignalsBridgeConnected()
{
    portENTER_CRITICAL(&vsMux);
    const bool c = s_bridgeConnected;
    portEXIT_CRITICAL(&vsMux);
    return c;
}

void vehicleSignalsOnReport(const can_bridge_report_t &r, uint32_t nowMs)
{
    portENTER_CRITICAL(&vsMux);
    s_report = r;
    s_reportAt = nowMs;
    s_haveReport = true;
    portEXIT_CRITICAL(&vsMux);
}

void vehicleSignalsOnBridgeDisconnect(uint32_t nowMs)
{
    (void)nowMs;
    portENTER_CRITICAL(&vsMux);
    s_haveReport = false;
    s_bridgeConnected = false;
    portEXIT_CRITICAL(&vsMux);
}

bool vehicleSignalsGet(VehicleSignals &out)
{
    portENTER_CRITICAL(&vsMux);
    const bool have = s_haveReport;
    const uint32_t at = s_reportAt;
    const can_bridge_report_t r = s_report;
    portEXIT_CRITICAL(&vsMux);
    if (!have)
        return false;
    const uint32_t age = millis() - at;
    if (age > CAN_BRIDGE_REPORT_STALE_MS)
        return false;

    out.awake = (r.flags & CAN_REPORT_FLAG_AWAKE) != 0;
    out.bus0Alive = (r.flags & CAN_REPORT_FLAG_BUS0_ALIVE) != 0;
    out.bus1Alive = (r.flags & CAN_REPORT_FLAG_BUS1_ALIVE) != 0;
    out.speedValid = (r.flags & CAN_REPORT_FLAG_SPEED_VALID) != 0;
    out.speedMs = r.speed_ms10 / 100.0f;
    out.gearValid = (r.flags & CAN_REPORT_FLAG_GEAR_VALID) != 0;
    out.gear = r.gear;
    out.steerValid = (r.flags & CAN_REPORT_FLAG_STEER_VALID) != 0;
    out.steerDeg = r.steer_deg10 / 10.0f;
    out.latAccelValid = (r.flags & CAN_REPORT_FLAG_LAT_ACCEL_VALID) != 0;
    out.latAccelMs2 = r.lat_accel_ms2 / 100.0f;
    out.ageMs = age;
    out.seq = r.seq;
    return true;
}

bool vehicleSignalsAwake()
{
    VehicleSignals v;
    return vehicleSignalsGet(v) && v.awake;
}
