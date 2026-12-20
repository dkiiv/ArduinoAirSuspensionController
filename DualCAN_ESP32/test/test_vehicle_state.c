// Host unit tests for the DualCAN bridge decode core. Build & run: ./run_tests.sh
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CanBridgeProtocol.h"
#include "signal_decode.h"
#include "tesla_model3_profile.h"
#include "vehicle_state.h"

static int g_fail = 0, g_checks = 0;

static void check(int ok, const char *what)
{
    g_checks++;
    if (!ok)
    {
        g_fail++;
        printf("  [FAIL] %s\n", what);
    }
    else
    {
        printf("  [PASS] %s\n", what);
    }
}

static void set_bits(uint8_t *d, unsigned start, unsigned len, uint64_t raw)
{
    for (unsigned i = 0; i < len; i++)
    {
        unsigned bp = start + i;
        if (raw & (1ULL << i))
            d[bp / 8] |= (uint8_t)(1u << (bp % 8));
        else
            d[bp / 8] &= (uint8_t)~(1u << (bp % 8));
    }
}

static int near(double a, double b, double eps) { return fabs(a - b) <= eps; }

static void frame_speed(uint8_t *d, uint64_t raw)
{
    memset(d, 0, 8);
    set_bits(d, 43, 13, raw);
}
static void frame_gear(uint8_t *d, uint64_t raw)
{
    memset(d, 0, 8);
    set_bits(d, 21, 3, raw);
}
static void frame_steer(uint8_t *d, uint64_t raw, uint64_t validity, uint64_t status)
{
    memset(d, 0, 8);
    set_bits(d, 16, 14, raw);
    set_bits(d, 30, 2, validity);
    set_bits(d, 14, 2, status);
}

static void test_bit_extract(void)
{
    printf("bit extraction\n");
    uint8_t d[8] = {0x34, 0x12, 0, 0, 0, 0, 0, 0};
    uint64_t raw = 0;
    check(signal_bit_extract(d, 8, 0, 16, false, &raw) && raw == 0x1234, "Intel 0|16 reads 0x1234 from 34 12");
    uint8_t m[8] = {0x12, 0x34, 0, 0, 0, 0, 0, 0};
    check(signal_bit_extract(m, 8, 7, 16, true, &raw) && raw == 0x1234, "Motorola 7|16 reads 0x1234 from 12 34");
    check(!signal_bit_extract(d, 1, 0, 16, false, &raw), "signal longer than DLC is rejected");

    uint8_t s[8];
    frame_speed(s, 1800);
    check(signal_bit_extract(s, 8, 43, 13, false, &raw) && raw == 1800, "speed field at 43|13 round-trips");
}

static void test_signal_decode(void)
{
    printf("signal decoding\n");
    uint8_t d[8];
    double v;

    frame_speed(d, 500);
    check(signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 8, &v) && near(v, 0.0, 1e-6), "speed raw 500 = 0 km/h");
    frame_speed(d, 1000);
    check(signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 8, &v) && near(v, 40.0, 1e-6), "speed raw 1000 = 40 km/h");
    frame_speed(d, 1400);
    check(signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 8, &v) && near(v, 72.0, 1e-6), "speed raw 1400 = 72 km/h");
    frame_speed(d, 8191);
    check(!signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 8, &v), "speed raw 8191 (SNA) is invalid");
    frame_speed(d, 4300);
    check(!signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 8, &v), "speed 304 km/h is implausible");
    frame_speed(d, 0);
    check(!signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 8, &v), "speed raw 0 (-40 km/h) is invalid");
    frame_speed(d, 1000);
    check(!signal_decode(&tesla_model3_signals[TSIG_SPEED], d, 4, &v), "speed needs all 8 bytes");

    frame_gear(d, 1);
    check(signal_decode(&tesla_model3_signals[TSIG_GEAR], d, 8, &v) && near(v, 1.0, 1e-9), "gear 1 = P");
    frame_gear(d, 4);
    check(signal_decode(&tesla_model3_signals[TSIG_GEAR], d, 8, &v) && near(v, 4.0, 1e-9), "gear 4 = D");
    frame_gear(d, 0);
    check(!signal_decode(&tesla_model3_signals[TSIG_GEAR], d, 8, &v), "gear 0 (INVALID) rejected");
    frame_gear(d, 7);
    check(!signal_decode(&tesla_model3_signals[TSIG_GEAR], d, 8, &v), "gear 7 (SNA) rejected");

    frame_steer(d, 8192, 1, 0);
    check(signal_decode(&tesla_model3_signals[TSIG_STEER], d, 8, &v) && near(v, 0.0, 1e-6), "steer raw 8192 = 0 deg");
    frame_steer(d, 9000, 1, 0);
    check(signal_decode(&tesla_model3_signals[TSIG_STEER], d, 8, &v) && near(v, 80.8, 1e-6), "steer raw 9000 = 80.8 deg");
    frame_steer(d, 16383, 1, 0);
    check(!signal_decode(&tesla_model3_signals[TSIG_STEER], d, 8, &v), "steer raw 16383 (SNA) rejected");
}

static void test_vehicle_state(void)
{
    printf("vehicle state + report\n");
    vehicle_state_t s;
    vehicle_state_init(&s, tesla_model3_signals, TSIG_COUNT, TSIG_SPEED, TSIG_GEAR, TSIG_STEER,
                       TSIG_STEER_VALIDITY, TSIG_STEER_STATUS);
    can_bridge_report_t r;
    uint8_t d[8];

    vehicle_state_build_report(&s, 0, &r);
    check(r.flags == 0 && r.gear == 0 && r.speed_ms10 == 0 && r.steer_deg10 == 0, "no frames -> no flags, zero values");
    check(r.version == CAN_REPORT_VERSION && r.seq == 0 && r.uptime_ms == 0, "report header/version/seq");

    frame_speed(d, 1000); // 40 km/h = 11.11 m/s
    vehicle_state_on_frame(&s, 0, 0x257, d, 8, 1000);
    frame_gear(d, 4);
    vehicle_state_on_frame(&s, 0, 0x118, d, 8, 1000);
    vehicle_state_build_report(&s, 1000, &r);
    check((r.flags & CAN_REPORT_FLAG_AWAKE) && (r.flags & CAN_REPORT_FLAG_BUS0_ALIVE) && !(r.flags & CAN_REPORT_FLAG_BUS1_ALIVE),
          "bus0 traffic -> awake + bus0 alive, bus1 not alive");
    check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 1111, "speed 40 km/h reported as 11.11 m/s (1111)");
    check((r.flags & CAN_REPORT_FLAG_GEAR_VALID) && r.gear == CAN_GEAR_D, "gear D reported");
    check(!(r.flags & CAN_REPORT_FLAG_STEER_VALID), "steering not valid before any steering frame");

    // steering gate: validity must be 1 (VALID) and status 0 (OK)
    frame_steer(d, 9000, 0, 0);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1100);
    vehicle_state_build_report(&s, 1100, &r);
    check(!(r.flags & CAN_REPORT_FLAG_STEER_VALID), "steering INVALID (validity 0) rejected");
    frame_steer(d, 9000, 1, 2);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1150);
    vehicle_state_build_report(&s, 1150, &r);
    check(!(r.flags & CAN_REPORT_FLAG_STEER_VALID), "steering ERROR (status 2) rejected");
    frame_steer(d, 9000, 1, 0);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1200);
    vehicle_state_build_report(&s, 1200, &r);
    check((r.flags & CAN_REPORT_FLAG_STEER_VALID) && r.steer_deg10 == 808, "steering 80.8 deg valid with VALID/OK");
    check(r.flags & CAN_REPORT_FLAG_BUS1_ALIVE, "bus1 alive after chassis frame");

    // wrong bus / unknown id / short dlc do nothing to decoded values
    frame_speed(d, 1400);
    vehicle_state_on_frame(&s, 1, 0x257, d, 8, 1300); // speed msg on bus1: must not decode
    vehicle_state_build_report(&s, 1300, &r);
    check(r.speed_ms10 == 1111, "speed message on wrong bus ignored");
    vehicle_state_on_frame(&s, 0, 0x123, d, 8, 1300);
    vehicle_state_build_report(&s, 1300, &r);
    check(r.speed_ms10 == 1111, "unknown message ignored");
    frame_speed(d, 1400);
    vehicle_state_on_frame(&s, 0, 0x257, d, 4, 1300);
    vehicle_state_build_report(&s, 1300, &r);
    check(r.speed_ms10 == 1111, "short frame ignored");

    // stale values drop out of the report
    vehicle_state_build_report(&s, 1000 + VS_SIGNAL_STALE_MS + 1, &r);
    check(!(r.flags & CAN_REPORT_FLAG_SPEED_VALID) && (r.flags & CAN_REPORT_FLAG_AWAKE), "stale speed invalid while bus still awake");
    vehicle_state_build_report(&s, 1300 + VS_AWAKE_MS + 1, &r);
    check(r.flags == 0, "no traffic past awake timeout -> no flags (car asleep)");
}

static void test_report_packet(void)
{
    printf("packet encoding\n");
    can_bridge_report_t r = {.version = CAN_REPORT_VERSION,
                             .flags = CAN_REPORT_FLAG_AWAKE | CAN_REPORT_FLAG_SPEED_VALID | CAN_REPORT_FLAG_STEER_VALID,
                             .gear = CAN_GEAR_R,
                             .speed_ms10 = 1111,
                             .steer_deg10 = -808,
                             .seq = 0x12345678,
                             .uptime_ms = 0x9ABCDEF0};
    uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE];
    can_bridge_encode_report(pkt, &r);
    check(pkt[0] == 40 && pkt[1] == 0 && pkt[2] == 0 && pkt[3] == 0, "cmd 40, sender/recipient zero");
    can_bridge_report_t o;
    memset(&o, 0, sizeof(o));
    check(can_bridge_decode_report(pkt, sizeof(pkt), &o), "report decodes");
    check(o.version == 1 && o.flags == r.flags && o.gear == CAN_GEAR_R, "flags + gear round-trip");
    check(o.speed_ms10 == 1111 && o.steer_deg10 == -808, "speed + negative steering round-trip");
    check(o.seq == 0x12345678 && o.uptime_ms == 0x9ABCDEF0, "seq + uptime round-trip");
    uint8_t auth[CAN_BRIDGE_BTOAS_SIZE];
    can_bridge_encode_auth(auth, 202778);
    check(auth[0] == 22 && auth[4] == (202778 & 0xFF) && auth[12] == CAN_BRIDGE_ROLE_CAN_BRIDGE && auth[8] == 0,
          "auth packet: cmd 22, passkey LE, role byte, result waiting");
    check(can_bridge_auth_result(auth, sizeof(auth)) == -1, "auth request classifies as waiting");
    auth[8] = 1;
    check(can_bridge_auth_result(auth, sizeof(auth)) == 1, "auth success classifies as 1");
    auth[8] = 2;
    check(can_bridge_auth_result(auth, sizeof(auth)) == 2, "auth fail classifies as 2");
}

int main(void)
{
    test_bit_extract();
    test_signal_decode();
    test_vehicle_state();
    test_report_packet();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
