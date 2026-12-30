#include "vehicleSignals.h"

#include <Arduino.h>

static portMUX_TYPE vsMux = portMUX_INITIALIZER_UNLOCKED;
static bool s_bridgeConnected = false;
static bool s_haveReport = false;
static uint32_t s_reportAt = 0;
static can_bridge_report_t s_report = {};

// Liveness / history for the freshness and side-of-caution decisions.
static bool s_everSeen = false; // bridge ever authenticated or reported an advancing report
static bool s_everFreshReport = false; // at least one advancing + fresh-source report has arrived
static uint32_t s_lastFreshMs = 0;   // when the last valid CANREPORT arrived
static uint32_t s_connectedAtMs = 0; // when the bridge last authenticated
static bool s_haveSeq = false;
static uint32_t s_lastSeq = 0;
static uint32_t s_lastSeqChangeMs = 0;
// Latched when the car was last seen moving / not in P; cleared by a healthy parked report OR
// after sustained fresh reports with CAN asleep (awake=0), which means the car has shut down/slept.
static bool s_motionLatched = false;
static uint32_t s_lastAwakeMs = 0; // last fresh report with AWAKE set (for the sleep-clear timeout)

// Freshness is end-to-end: connected, a report exists, its age, the sequence advance time,
// and the report's oldest source sample must all be within CAN_BRIDGE_REPORT_STALE_MS.
// Shared by vehicleSignalsGet() (which reports effAge) and vehicleSignalsCanCaution() so the
// two cannot drift apart. `now` is captured by the caller after releasing the critical section.
static bool vsIsFresh(bool have, bool connected, bool haveSeq, uint32_t at, uint32_t seqChangeAt,
                      uint16_t sampleAge, uint32_t now, uint32_t *effAgeOut)
{
    if (!have || !connected)
        return false;
    const uint32_t age = now - at;
    if (age > CAN_BRIDGE_REPORT_STALE_MS)
        return false;
    if (haveSeq && (uint32_t)(now - seqChangeAt) > CAN_BRIDGE_REPORT_STALE_MS)
        return false;
    const uint32_t effAge = age + (uint32_t)sampleAge;
    if (effAge > CAN_BRIDGE_REPORT_STALE_MS)
        return false;
    if (effAgeOut)
        *effAgeOut = effAge;
    return true;
}

void vehicleSignalsSetBridgeConnected(bool connected)
{
    portENTER_CRITICAL(&vsMux);
    if (connected)
    {
        s_everSeen = true;
        s_connectedAtMs = millis();
    }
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

bool vehicleSignalsOnReport(const can_bridge_report_t &r, uint32_t nowMs)
{
    bool accepted = false;
    portENTER_CRITICAL(&vsMux);
    const bool seqAdvanced = !s_haveSeq || ((int32_t)(r.seq - s_lastSeq) > 0);
    const bool sourceFresh = (uint32_t)r.sample_age_ms <= CAN_BRIDGE_REPORT_STALE_MS;
    if (seqAdvanced)
    {
        // Only an advancing sequence may replace the live snapshot/timestamp. Older or frozen
        // repeats must not feed vehicleSignalsGet()/CanCaution() with stale values inside the 1 s
        // advance window.
        s_lastSeq = r.seq;
        s_lastSeqChangeMs = nowMs;
        s_haveSeq = true;
        s_report = r;
        s_reportAt = nowMs;
        s_haveReport = true;
        s_everSeen = true;
    }
    // Only a report with an advancing sequence AND a fresh source sample updates healthy history
    // and motion state. A frozen/repeated/older packet must not keep the 60 s grace alive or clear
    // the motion latch.
    if (seqAdvanced && sourceFresh)
    {
        accepted = true;
        s_everFreshReport = true;
        s_lastFreshMs = nowMs;
        const bool awake = (r.flags & CAN_REPORT_FLAG_AWAKE) != 0;
        const bool speedValid = (r.flags & CAN_REPORT_FLAG_SPEED_VALID) != 0;
        const bool gearValid = (r.flags & CAN_REPORT_FLAG_GEAR_VALID) != 0;
        const float speedMs = r.speed_ms10 / 100.0f;
        if (awake)
        {
            s_lastAwakeMs = nowMs;
            if ((speedValid && speedMs > 0.5f) || (gearValid && r.gear != CAN_GEAR_P))
                s_motionLatched = true;
            else if (speedValid && speedMs <= 0.2f && gearValid && r.gear == CAN_GEAR_P)
                s_motionLatched = false; // valid speed + valid gear=P clears the motion latch
        }
        else if (s_motionLatched &&
                 (uint32_t)(nowMs - s_lastAwakeMs) >= CAN_BRIDGE_MOTION_SLEEP_CLEAR_MS)
        {
            // A fresh report with awake=0 received at least 30 s after the last awake report means
            // the car has gone to sleep/off. Clearing lets isVehicleInUse() drop to false -> height
            // hold OFF (no valve activity); a bridge disconnect/link loss does not take this path,
            // so the motion latch still holds through an ambiguous link drop.
            s_motionLatched = false;
        }
    }
    portEXIT_CRITICAL(&vsMux);
    return accepted;
}

void vehicleSignalsOnBridgeDisconnect(uint32_t nowMs)
{
    (void)nowMs;
    portENTER_CRITICAL(&vsMux);
    s_haveReport = false;
    s_bridgeConnected = false;
    // Reconnect accepts the first report regardless of seq; this lets a rebooted bridge (seq/uptime
    // reset to a smaller value) resume without being treated as frozen, while the monotonic seq
    // check still rejects older/out-of-order reports within a connection.
    s_haveSeq = false;
    portEXIT_CRITICAL(&vsMux);
}

bool vehicleSignalsGet(VehicleSignals &out)
{
    portENTER_CRITICAL(&vsMux);
    const bool have = s_haveReport;
    const bool connected = s_bridgeConnected;
    const uint32_t at = s_reportAt;
    const bool haveSeq = s_haveSeq;
    const uint32_t seqChangeAt = s_lastSeqChangeMs;
    const can_bridge_report_t r = s_report;
    portEXIT_CRITICAL(&vsMux);
    uint32_t effAge = 0;
    if (!vsIsFresh(have, connected, haveSeq, at, seqChangeAt, r.sample_age_ms, millis(), &effAge))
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
    out.ageMs = effAge;
    out.sampleAgeMs = r.sample_age_ms;
    out.seq = r.seq;
    return true;
}

bool vehicleSignalsAwake()
{
    VehicleSignals v;
    return vehicleSignalsGet(v) && v.awake;
}

bool vehicleSignalsCanCaution()
{
    portENTER_CRITICAL(&vsMux);
    const bool connected = s_bridgeConnected;
    const bool have = s_haveReport;
    const uint32_t at = s_reportAt;
    const bool haveSeq = s_haveSeq;
    const uint32_t seqChangeAt = s_lastSeqChangeMs;
    const bool everSeen = s_everSeen;
    const bool motionLatched = s_motionLatched;
    const uint16_t sampleAge = s_report.sample_age_ms;
    const uint32_t flags = s_report.flags;
    portEXIT_CRITICAL(&vsMux);
    if (!everSeen)
        return false; // no CAN bridge on this car: nothing was lost
    if (!vsIsFresh(have, connected, haveSeq, at, seqChangeAt, sampleAge, millis(), nullptr))
        return true; // bridge was providing data and is now disconnected / stale / frozen
    const bool awake = (flags & CAN_REPORT_FLAG_AWAKE) != 0;
    const bool speedValid = (flags & CAN_REPORT_FLAG_SPEED_VALID) != 0;
    if (!awake && motionLatched)
        return true; // total CAN loss after driving: not proof of a parked car
    if (awake && !speedValid)
        return true; // CAN alive but speed unknown: never assume the car is parked
    return false;
}

bool vehicleSignalsMotionUnresolved()
{
    portENTER_CRITICAL(&vsMux);
    const bool latched = s_motionLatched;
    portEXIT_CRITICAL(&vsMux);
    return latched;
}

bool vehicleSignalsBridgeSeenRecently(uint32_t withinMs)
{
    portENTER_CRITICAL(&vsMux);
    const bool everSeen = s_everSeen;
    const bool everFresh = s_everFreshReport;
    const uint32_t lastFresh = s_lastFreshMs;
    const uint32_t connectedAt = s_connectedAtMs;
    portEXIT_CRITICAL(&vsMux);
    if (!everSeen)
        return false;
    // "Seen" is measured from the last accepted (advancing + fresh-source) report; before any such
    // report exists, from authentication time. A bridge that only sent stale-source reports stays
    // bounded by its connect time instead of looking fresh from boot (lastFresh=0).
    const uint32_t ref = everFresh ? lastFresh : connectedAt;
    return (uint32_t)(millis() - ref) <= withinMs;
}

bool vehicleSignalsBridgeEverSeen()
{
    portENTER_CRITICAL(&vsMux);
    const bool everSeen = s_everSeen;
    portEXIT_CRITICAL(&vsMux);
    return everSeen;
}
