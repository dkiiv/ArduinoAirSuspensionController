// Host unit tests for the DualCAN bridge decode core. Build & run: ./run_tests.sh
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "CanBridgeProtocol.h"
#include "car_profile.h"
#include "dbc_parser.h"
#include "signal_decode.h"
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

// opendbc tesla_model3_party.dbc bit positions
static void frame_speed(uint8_t *d, uint64_t raw)
{
    memset(d, 0, 8);
    set_bits(d, 12, 12, raw); // DI_speed.DI_vehicleSpeed 12|12@1+ (0.08,-40)
}
static void frame_gear(uint8_t *d, uint64_t raw)
{
    memset(d, 0, 8);
    set_bits(d, 21, 3, raw); // DI_systemStatus.DI_gear 21|3
}
static void frame_steer(uint8_t *d, uint64_t raw, uint64_t validity, uint64_t status)
{
    memset(d, 0, 8);
    set_bits(d, 16, 14, raw); // SCCM_steeringAngle 16|14 (0.1,-819.2)
    set_bits(d, 30, 2, validity);
    set_bits(d, 14, 2, status);
}

static car_profile_t g_tesla;
static car_profile_t g_generic;
static car_profile_t g_edge;

static void test_bit_extract(void)
{
    printf("bit extraction\n");
    uint8_t d[8] = {0x34, 0x12, 0, 0, 0, 0, 0, 0};
    uint64_t raw = 0;
    check(signal_bit_extract(d, 8, 0, 16, false, &raw) && raw == 0x1234, "Intel 0|16 reads 0x1234 from 34 12");
    uint8_t m[8] = {0x12, 0x34, 0, 0, 0, 0, 0, 0};
    check(signal_bit_extract(m, 8, 7, 16, true, &raw) && raw == 0x1234, "Motorola 7|16 reads 0x1234 from 12 34");
    check(!signal_bit_extract(d, 1, 0, 16, false, &raw), "signal longer than DLC is rejected");
}

static void test_profile_load(void)
{
    printf("profile + DBC loading\n");
    char err[192];
    check(car_profile_load(&g_tesla, "../dbc", err, sizeof(err)), "loads ../dbc/profile.cfg + opendbc DBC");
    if (!g_tesla.valid)
    {
        printf("    err: %s\n", err);
        return;
    }
    check(strcmp(g_tesla.dbc_file, "tesla_model3_party.dbc") == 0, "dbc file name from profile.cfg");
    check(g_tesla.bitrate_kbps == 500, "bitrate 500 kbps");
    check(near(g_tesla.speed_to_ms, 1.0 / 3.6, 1e-6), "speed_unit=kph converts to m/s");
    check(near(g_tesla.wheelbase_m, 2.875, 1e-6) && near(g_tesla.steer_ratio, 12.0, 1e-6),
          "wheelbase 2.875 m + steer ratio 12.0 parsed");
    check(g_tesla.gear_count == 4, "gear table derived from DBC VAL_ (4 positions)");
    check(car_profile_gear(&g_tesla, 1) == CAN_GEAR_P && car_profile_gear(&g_tesla, 2) == CAN_GEAR_R &&
              car_profile_gear(&g_tesla, 3) == CAN_GEAR_N && car_profile_gear(&g_tesla, 4) == CAN_GEAR_D,
          "VAL_ DI_GEAR_P/R/N/D -> CAN_GEAR_*");
    check(car_profile_gear(&g_tesla, 0) == 0 && car_profile_gear(&g_tesla, 7) == 0, "gear 0/7 have no mapping");

    const signal_def_t *sp = &g_tesla.defs[CP_SPEED];
    check(sp->bus == 0 && sp->msg_id == 0x257 && sp->start_bit == 12 && sp->bit_len == 12 && sp->big_endian == 0 &&
              sp->is_signed == 0 && near(sp->scale, 0.08, 1e-9) && near(sp->offset, -40.0, 1e-9) &&
              sp->sna_raw == 4095,
          "DI_vehicleSpeed parsed from DBC: bus0 0x257 12|12@1+ (0.08,-40) SNA 4095");
    const signal_def_t *gp = &g_tesla.defs[CP_GEAR];
    check(gp->bus == 0 && gp->msg_id == 0x118 && gp->start_bit == 21 && gp->bit_len == 3, "DI_gear: bus0 0x118 21|3");
    const signal_def_t *stp = &g_tesla.defs[CP_STEER];
    check(stp->bus == 1 && stp->msg_id == 0x129 && stp->start_bit == 16 && stp->bit_len == 14 &&
              near(stp->scale, 0.1, 1e-9) && near(stp->offset, -819.2, 1e-9) && stp->sna_raw == SIGNAL_NO_SNA,
          "SCCM_steeringAngle: bus1 0x129 16|14 (0.1,-819.2), no SNA VAL_ (out-of-range max 819 rejects 16383)");
    check(g_tesla.has_steer_validity && g_tesla.has_steer_status && g_tesla.defs[CP_STEER_VALIDITY].msg_id == 0x129 &&
              g_tesla.defs[CP_STEER_STATUS].msg_id == 0x129,
          "steering validity + status gates resolved");

    check(!car_profile_load(&g_generic, "/nonexistent/dir", err, sizeof(err)) && err[0] != 0,
          "missing profile dir fails with an error message");
}

static void test_generic_profile(void)
{
    printf("generic profile (other makes/models)\n");
    char err[192];
    check(car_profile_load(&g_generic, "fixtures/generic", err, sizeof(err)), "loads generic fixture");
    if (!g_generic.valid)
    {
        printf("    err: %s\n", err);
        return;
    }
    check(near(g_generic.speed_to_ms, 0.44704, 1e-6), "speed_unit=mph converts to m/s");
    check(g_generic.defs[CP_SPEED].big_endian == 1 && g_generic.defs[CP_SPEED].msg_id == 256 &&
              g_generic.defs[CP_SPEED].bit_len == 16,
          "Motorola @0 signal parsed");
    check(g_generic.defs[CP_STEER].bus == -1 && g_generic.defs[CP_STEER].is_signed == 1,
          "steering on 'any' bus, signed");
    check(g_generic.gear_count == 4 && car_profile_gear(&g_generic, 2) == CAN_GEAR_R,
          "VAL_ single-letter gear texts mapped (P/R/N/D)");
    check(g_generic.defs[CP_GEAR].sna_raw == 0, "VAL_ 0 \"SNA\" sets the gear SNA raw value");

    // 50 mph Motorola raw 5000 at 7|16 -> 22.352 m/s -> report 2235
    uint8_t d[8] = {0};
    d[0] = 0x13; // Motorola 7|16, 5000 = 0x1388
    d[1] = 0x88;
    vehicle_state_t s;
    vehicle_state_init(&s, &g_generic);
    can_bridge_report_t r;
    vehicle_state_on_frame(&s, 0, 256, d, 8, 100);
    vehicle_state_build_report(&s, 100, &r);
    check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && near(r.speed_ms10, 2235, 1), "50 mph Motorola speed -> 22.35 m/s");
}

static void test_edge_profile(void)
{
    printf("parser edge cases (scaled gear, negative SNA, duplicates, malformed)\n");
    char err[192];
    check(car_profile_load(&g_edge, "fixtures/edge", err, sizeof(err)), "loads edge fixture");
    if (!g_edge.valid)
    {
        printf("    err: %s\n", err);
        return;
    }
    check(g_edge.defs[CP_SPEED].is_signed == 1 && g_edge.defs[CP_SPEED].sna_raw == 0xFF,
          "negative VAL_ SNA normalised to the 8-bit raw width (0xFF)");
    check(g_edge.defs[CP_GEAR].scale == 2.0 && g_edge.defs[CP_GEAR].msg_id == 300, "scaled gear signal parsed");
    check(g_edge.defs[CP_STEER].msg_id == 300 && g_edge.defs[CP_STEER].start_bit == 16,
          "duplicate signal name: first definition (MSG 300, bit 16) wins");
    check(strcmp(g_edge.ble_name, "EDGE-01") == 0 && g_edge.bridge_key == 0x12345678u,
          "ble_name= and bridge_key= parsed from profile.cfg");
    const char *wanted[1] = {"BadSig"};
    dbc_signal_t bad;
    check(dbc_lookup_signals("fixtures/edge/edge.dbc", wanted, 1, &bad, err, sizeof(err)) == 0 && !bad.found,
          "signal with out-of-range start bit (256) is rejected");

    // Motorola signal at the end of a frame (55|16@0 occupies bytes 6-7): linear start+len > 64
    // must not reject it; the sawtooth walk validates DLC instead.
    const char *mwanted[1] = {"MotSig"};
    dbc_signal_t mot;
    check(dbc_lookup_signals("fixtures/edge/edge.dbc", mwanted, 1, &mot, err, sizeof(err)) == 1 && mot.found &&
              mot.start_bit == 55 && mot.bit_len == 16 && mot.big_endian == 1,
          "Motorola 55|16@0 near frame end accepted");
    uint8_t md[8] = {0};
    md[6] = 0x12;
    md[7] = 0x34;
    uint64_t mraw = 0;
    check(signal_bit_extract(md, 8, 55, 16, true, &mraw) && mraw == 0x1234,
          "Motorola 55|16 extracts 0x1234 from bytes 6-7 (DLC 8)");
    check(!signal_bit_extract(md, 7, 55, 16, true, &mraw), "Motorola 55|16 rejected when DLC 7 (truncated)");

    // Signed SNA: raw 0xFF means -1 on an 8-bit signed signal -> SNA. Raw 10 -> +10 m/s.
    vehicle_state_t s;
    vehicle_state_init(&s, &g_edge);
    uint8_t d[8] = {0};
    d[1] = 10; // NegSna raw 10 at bit 8
    vehicle_state_on_frame(&s, 0, 300, d, 8, 100);
    can_bridge_report_t r;
    vehicle_state_build_report(&s, 100, &r);
    check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 1000, "signed speed raw 10 -> 10.00 m/s");
    d[1] = 0xFF;
    vehicle_state_on_frame(&s, 0, 300, d, 8, 200);
    vehicle_state_build_report(&s, 200, &r);
    check(!(r.flags & CAN_REPORT_FLAG_SPEED_VALID), "signed -1 SNA invalidates speed immediately");

    // Scaled gear: raw 1 = P even though scale 2 makes the physical value 2.0 (which naive scaled
    // lookup would mistake for raw 2 = R).
    memset(d, 0, sizeof(d));
    d[0] = 1; // ScaledGear raw 1 at bit 0
    vehicle_state_on_frame(&s, 0, 300, d, 8, 300);
    vehicle_state_build_report(&s, 300, &r);
    check((r.flags & CAN_REPORT_FLAG_GEAR_VALID) && r.gear == CAN_GEAR_P,
          "scaled gear raw 1 maps to P (not R via scaled value 2.0)");
    check(car_profile_gear_raw(&g_edge, 1) == CAN_GEAR_P && car_profile_gear(&g_edge, 2.0) == CAN_GEAR_P,
          "raw lookup and physical inverse both map scaled raw 1 to P");

    // VAL_ words that merely end in P/R/D (SLEEP/ERROR/NOT_DEFINED) are not gear positions.
    {
        car_profile_t wp;
        const bool ok = car_profile_load(&wp, "fixtures/words", err, sizeof(err));
        check(!ok && strstr(err, "no gear mapping") != NULL, "gear words SLEEP/ERROR/NOT_DEFINED are not mapped");
    }

    // Wrong message with the duplicate name must not decode as the selected steering signal.
    memset(d, 0x55, sizeof(d));
    vehicle_state_on_frame(&s, 0, 301, d, 8, 400);
    vehicle_state_build_report(&s, 400, &r);
    check(r.steer_deg10 == 0, "duplicate-name signal from later message ignored");

    // SNA on a matching frame invalidates the previously valid sample immediately (M1).
    memset(d, 0, sizeof(d));
    set_bits(d, 16, 8, 42);
    vehicle_state_on_frame(&s, 0, 300, d, 8, 500);
    vehicle_state_build_report(&s, 500, &r);
    check((r.flags & CAN_REPORT_FLAG_STEER_VALID) && r.steer_deg10 == 420, "steering raw 42 (scale 1) = 42.0 deg");
    memset(d, 0, sizeof(d));
    set_bits(d, 16, 8, 0); // valid-looking but then a truncated frame invalidates the DLC path:
    vehicle_state_on_frame(&s, 0, 300, d, 1, 600); // 1 byte: cannot hold steering at bit 16
    vehicle_state_build_report(&s, 600, &r);
    check(!(r.flags & CAN_REPORT_FLAG_STEER_VALID), "short matching frame invalidates previous steering");
}

static void test_val_before_sg_and_msg_dlc(void)
{
    printf("DBC VAL_ before SG_ + message DLC enforcement\n");
    char err[192];
    const char *wanted[1] = {"ValFirst"};
    dbc_signal_t sig;
    memset(&sig, 0, sizeof(sig));
    check(dbc_lookup_signals("fixtures/valfirst/valfirst.dbc", wanted, 1, &sig, err, sizeof(err)) == 1 &&
              sig.found,
          "VAL_ before SG_: signal still found");
    check(sig.val_count == 5 && sig.sna_raw == 7, "VAL_ before SG_: table applied once (no duplicates)");

    car_profile_t vp;
    check(car_profile_load(&vp, "fixtures/valfirst", err, sizeof(err)) && vp.valid && vp.gear_count == 4 &&
              car_profile_gear(&vp, 1) == CAN_GEAR_P && car_profile_gear(&vp, 4) == CAN_GEAR_D,
          "VAL_ before SG_: gear table derived (P/R/N/D)");
    check(vp.valid && vp.defs[CP_SPEED].msg_dlc == 4 && vp.defs[CP_GEAR].msg_dlc == 4,
          "msg_dlc populated from BO_ (DLC 4)");

    // A frame larger than the declared message DLC is tolerated; signal bits still decode.
    vehicle_state_t v;
    vehicle_state_init(&v, &vp);
    uint8_t d[8] = {0};
    d[1] = 10; // SpeedValFirst raw 10 at bit 8 -> 10 m/s
    vehicle_state_on_frame(&v, 0, 400, d, 8, 100);
    can_bridge_report_t r;
    vehicle_state_build_report(&v, 100, &r);
    check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 1000,
          "frame DLC larger than declared message DLC accepted");

    // A frame shorter than the declared message DLC invalidates the signal even if its bits fit.
    uint8_t d2[8] = {0};
    d2[1] = 10; // 8|8 fits in 2 bytes, but the message is declared as 4 bytes
    vehicle_state_on_frame(&v, 0, 400, d2, 2, 200);
    vehicle_state_build_report(&v, 200, &r);
    check(!(r.flags & CAN_REPORT_FLAG_SPEED_VALID),
          "frame DLC below declared message DLC invalidates speed (bits fit)");

    // Required Tesla case: BO_ DLC 8, frame DLC 3, DI_vehicleSpeed 12|12 bits fit in 3 bytes.
    if (g_tesla.valid)
    {
        vehicle_state_t sd;
        vehicle_state_init(&sd, &g_tesla);
        uint8_t dd[8];
        frame_speed(dd, 1000);
        vehicle_state_on_frame(&sd, 0, 0x257, dd, 8, 100);
        vehicle_state_build_report(&sd, 100, &r);
        check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 1111,
              "Tesla baseline full-DLC speed frame valid");
        vehicle_state_on_frame(&sd, 0, 0x257, dd, 3, 200);
        vehicle_state_build_report(&sd, 200, &r);
        check(!(r.flags & CAN_REPORT_FLAG_SPEED_VALID),
              "BO_ DLC 8, frame DLC 3, DI_vehicleSpeed bits fit -> speed_valid 0");
    }
}

static void test_signal_decode(void)
{
    printf("signal decoding (opendbc Tesla Model 3)\n");
    uint8_t d[8];
    double v;

    frame_speed(d, 500);
    check(signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v) && near(v, 0.0, 1e-6), "speed raw 500 = 0 km/h");
    frame_speed(d, 1000);
    check(signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v) && near(v, 40.0, 1e-6), "speed raw 1000 = 40 km/h");
    frame_speed(d, 1400);
    check(signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v) && near(v, 72.0, 1e-6), "speed raw 1400 = 72 km/h");
    frame_speed(d, 4095);
    check(!signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v), "speed raw 4095 (SNA) is invalid");
    frame_speed(d, 0);
    check(!signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v), "speed raw 0 (-40 km/h) invalid (negative)");
    frame_speed(d, 4063);
    check(!signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v), "speed 285.04 km/h outside DBC max 285");
    frame_speed(d, 4000);
    check(signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v) && near(v, 280.0, 1e-6), "speed raw 4000 = 280 km/h valid");
    frame_speed(d, 499); // -0.08 kph: standstill noise / reverse must not invalidate speed
    check(signal_decode(&g_tesla.defs[CP_SPEED], d, 8, &v) && near(v, -0.08, 1e-6), "speed raw 499 (-0.08 kph) accepted");
    frame_speed(d, 1000);
    check(!signal_decode(&g_tesla.defs[CP_SPEED], d, 2, &v), "speed needs 3 bytes (12|12)");

    frame_gear(d, 1);
    check(signal_decode(&g_tesla.defs[CP_GEAR], d, 8, &v) && near(v, 1.0, 1e-9), "gear raw 1 decodes");
    frame_gear(d, 0);
    check(signal_decode(&g_tesla.defs[CP_GEAR], d, 8, &v) && near(v, 0.0, 1e-9) && car_profile_gear(&g_tesla, v) == 0,
          "gear 0 (INVALID VAL_) decodes but has no P/R/N/D mapping");
    frame_gear(d, 7);
    check(!signal_decode(&g_tesla.defs[CP_GEAR], d, 8, &v), "gear 7 (SNA VAL_) rejected");

    frame_steer(d, 8192, 1, 0);
    check(signal_decode(&g_tesla.defs[CP_STEER], d, 8, &v) && near(v, 0.0, 1e-6), "steer raw 8192 = 0 deg");
    frame_steer(d, 9000, 1, 0);
    check(signal_decode(&g_tesla.defs[CP_STEER], d, 8, &v) && near(v, 80.8, 1e-6), "steer raw 9000 = 80.8 deg");
    frame_steer(d, 16383, 1, 0);
    check(!signal_decode(&g_tesla.defs[CP_STEER], d, 8, &v), "steer raw 16383 (SNA) rejected");
}

static void test_vehicle_state(void)
{
    printf("vehicle state + report\n");
    vehicle_state_t s;
    vehicle_state_init(&s, &g_tesla);
    can_bridge_report_t r;
    uint8_t d[8];

    vehicle_state_build_report(&s, 0, &r);
    check(r.flags == 0 && r.gear == 0 && r.speed_ms10 == 0 && r.steer_deg10 == 0 && r.lat_accel_ms2 == 0,
          "no frames -> no flags, zero values");
    check(r.version == CAN_REPORT_VERSION && r.seq == 0 && r.uptime_ms == 0, "report header/version/seq");

    { // P2-5: a frame timestamped exactly at boot (now_ms == 0) must count as seen.
        vehicle_state_t s0;
        vehicle_state_init(&s0, &g_tesla);
        uint8_t d0[8];
        frame_speed(d0, 1000);
        vehicle_state_on_frame(&s0, 0, 0x257, d0, 8, 0);
        frame_gear(d0, 4);
        vehicle_state_on_frame(&s0, 0, 0x118, d0, 8, 0);
        vehicle_state_build_report(&s0, 0, &r);
        check((r.flags & CAN_REPORT_FLAG_AWAKE) && (r.flags & CAN_REPORT_FLAG_BUS0_ALIVE) &&
                  !(r.flags & CAN_REPORT_FLAG_BUS1_ALIVE),
              "frame at now_ms==0 -> awake + bus0 alive");
        check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 1111 &&
                  (r.flags & CAN_REPORT_FLAG_GEAR_VALID) && r.gear == CAN_GEAR_D,
              "frame at now_ms==0 decodes speed + gear");
    }

    frame_speed(d, 1000); // 40 km/h = 11.11 m/s
    vehicle_state_on_frame(&s, 0, 0x257, d, 8, 1000);
    frame_gear(d, 4);
    vehicle_state_on_frame(&s, 0, 0x118, d, 8, 1000);
    vehicle_state_build_report(&s, 1000, &r);
    check((r.flags & CAN_REPORT_FLAG_AWAKE) && (r.flags & CAN_REPORT_FLAG_BUS0_ALIVE) &&
              !(r.flags & CAN_REPORT_FLAG_BUS1_ALIVE),
          "bus0 traffic -> awake + bus0 alive, bus1 not alive");
    check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 1111, "speed 40 km/h -> 11.11 m/s (1111)");
    { // raw 499 (-0.08 kph) reports as valid speed 0, not invalid/CAUTION
        uint8_t ds[8];
        frame_speed(ds, 499);
        vehicle_state_on_frame(&s, 0, 0x257, ds, 8, 1000);
        vehicle_state_build_report(&s, 1000, &r);
        check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 0, "speed raw 499 -> valid, clamped to 0 m/s");
        frame_speed(ds, 1000);
        vehicle_state_on_frame(&s, 0, 0x257, ds, 8, 1000);
        vehicle_state_build_report(&s, 1000, &r);
    }
    check((r.flags & CAN_REPORT_FLAG_GEAR_VALID) && r.gear == CAN_GEAR_D, "gear D reported");
    check(r.sample_age_ms == 0, "sample_age_ms=0 when all used samples are from now");
    check(!(r.flags & CAN_REPORT_FLAG_STEER_VALID), "steering not valid before any steering frame");
    check(!(r.flags & CAN_REPORT_FLAG_LAT_ACCEL_VALID), "lateral accel not valid without steering");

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

    // lateral acceleration: 72 km/h (20 m/s), 60 deg wheel -> 5 deg road -> a = v^2*tan(5deg)/2.875
    frame_speed(d, 1400);
    vehicle_state_on_frame(&s, 0, 0x257, d, 8, 1300);
    frame_steer(d, (uint64_t)llround((60.0 + 819.2) / 0.1), 1, 0);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1300);
    vehicle_state_build_report(&s, 1300, &r);
    const double expect = 20.0 * 20.0 * tan(5.0 * 3.14159265358979323846 / 180.0) / 2.875 * 100.0;
    check((r.flags & CAN_REPORT_FLAG_LAT_ACCEL_VALID) && fabs((double)r.lat_accel_ms2 - expect) <= 1.0,
          "lateral accel: 20 m/s, 60 deg wheel -> ~12.17 m/s^2 (1217)");
    check((r.flags & CAN_REPORT_FLAG_SPEED_VALID) && r.speed_ms10 == 2000, "speed 72 km/h -> 2000");
    // Gear frame is from t=1000 while speed/steering are t=1300 -> sample age 300 ms.
    check(r.sample_age_ms == 300, "sample_age_ms = 300 ms (oldest used sample: gear from t=1000)");

    // left turn sign follows steering sign
    frame_steer(d, (uint64_t)llround((-60.0 + 819.2) / 0.1), 1, 0);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1350);
    vehicle_state_build_report(&s, 1350, &r);
    check((r.flags & CAN_REPORT_FLAG_LAT_ACCEL_VALID) && r.lat_accel_ms2 < -1200,
          "negative steering -> negative lateral accel");

    // geometry disabled -> no lateral accel
    car_profile_t no_geo = g_tesla;
    no_geo.wheelbase_m = 0.0f;
    vehicle_state_t s2;
    vehicle_state_init(&s2, &no_geo);
    frame_speed(d, 1400);
    vehicle_state_on_frame(&s2, 0, 0x257, d, 8, 100);
    frame_steer(d, (uint64_t)llround((60.0 + 819.2) / 0.1), 1, 0);
    vehicle_state_on_frame(&s2, 1, 0x129, d, 8, 100);
    vehicle_state_build_report(&s2, 100, &r);
    check(!(r.flags & CAN_REPORT_FLAG_LAT_ACCEL_VALID), "wheelbase_m=0 disables lateral acceleration");

    // Valid steering then an SNA frame on the same message must invalidate steering immediately.
    frame_steer(d, 16383, 1, 0);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1310);
    vehicle_state_build_report(&s, 1310, &r);
    check(!(r.flags & CAN_REPORT_FLAG_STEER_VALID), "steer SNA frame invalidates steering immediately");
    frame_steer(d, (uint64_t)llround((60.0 + 819.2) / 0.1), 1, 0);
    vehicle_state_on_frame(&s, 1, 0x129, d, 8, 1320);

    // wrong bus / unknown id / short dlc do nothing to decoded values
    frame_speed(d, 1400);
    vehicle_state_on_frame(&s, 1, 0x257, d, 8, 1370); // speed msg on bus1: must not decode
    vehicle_state_build_report(&s, 1370, &r);
    check(r.speed_ms10 == 2000, "speed message on wrong bus ignored");
    vehicle_state_on_frame(&s, 0, 0x123, d, 8, 1370);
    vehicle_state_build_report(&s, 1370, &r);
    check(r.speed_ms10 == 2000, "unknown message ignored");
    frame_speed(d, 1000);
    vehicle_state_on_frame(&s, 0, 0x257, d, 2, 1370);
    vehicle_state_build_report(&s, 1370, &r);
    check(!(r.flags & CAN_REPORT_FLAG_SPEED_VALID), "short matching frame invalidates speed immediately");

    // stale values drop out of the report
    vehicle_state_build_report(&s, 1350 + VS_SIGNAL_STALE_MS + 1, &r);
    check(!(r.flags & CAN_REPORT_FLAG_SPEED_VALID) && (r.flags & CAN_REPORT_FLAG_AWAKE),
          "stale speed invalid while bus still awake");
    check(!(r.flags & CAN_REPORT_FLAG_LAT_ACCEL_VALID), "lateral accel drops with stale speed");
    vehicle_state_build_report(&s, 1370 + VS_AWAKE_MS + 1, &r);
    check(r.flags == 0, "no traffic past awake timeout -> no flags (car asleep)");
}

static void test_valmany_and_twosna(void)
{
    printf("VAL_ tables >8 entries + multiple SNA texts\n");
    char err[192];
    car_profile_t mp;
    check(car_profile_load(&mp, "fixtures/valmany", err, sizeof(err)), "loads valmany fixture (10-entry VAL_)");
    if (mp.valid)
    {
        check(mp.gear_count == 4 && car_profile_gear(&mp, 6) == CAN_GEAR_P && car_profile_gear(&mp, 7) == CAN_GEAR_R &&
                  car_profile_gear(&mp, 8) == CAN_GEAR_N && car_profile_gear(&mp, 9) == CAN_GEAR_D,
              "late P/R/N/D gear entries (7-10) derive despite >8 VAL_ pairs");
        const char *wanted[1] = {"ManyGear"};
        dbc_signal_t sig;
        check(dbc_lookup_signals("fixtures/valmany/many.dbc", wanted, 1, &sig, err, sizeof(err)) == 1 &&
                  sig.val_count == 10,
              "DBC_VAL_MAX 16 retains all 10 VAL_ pairs");
    }
    else
    {
        printf("    err: %s\n", err);
    }
    car_profile_t tp;
    check(car_profile_load(&tp, "fixtures/twosna", err, sizeof(err)), "loads twosna fixture");
    check(tp.valid && tp.defs[CP_SPEED].sna_raw == 254, "multiple SNA texts: first SNA (254) wins, not 255");
}

static void test_gearmap_strictness(void)
{
    printf("gear_map strict parsing (base 10, whole token)\n");
    char err[192];
    car_profile_t gp;
    check(car_profile_load(&gp, "fixtures/gearmap", err, sizeof(err)) && gp.valid && gp.gear_count == 4 &&
              car_profile_gear(&gp, 1) == CAN_GEAR_P && car_profile_gear(&gp, 4) == CAN_GEAR_D,
          "gear_map 1:P,2:R,3:N,4:D valid");
    check(!car_profile_load(&gp, "fixtures/gearmap_junk", err, sizeof(err)) && strstr(err, "bad gear_map") != NULL,
          "gear_map 1x:P rejected (trailing junk)");
    check(!car_profile_load(&gp, "fixtures/gearmap_octal", err, sizeof(err)) && strstr(err, "bad gear_map") != NULL,
          "gear_map 08:P rejected (leading zero / octal trap)");
    check(!car_profile_load(&gp, "fixtures/gearmap_neg", err, sizeof(err)) && strstr(err, "bad gear_map") != NULL,
          "gear_map -1:P rejected (negative)");
    check(!car_profile_load(&gp, "fixtures/gearmap_overflow", err, sizeof(err)) &&
              strstr(err, "bad gear_map") != NULL,
          "gear_map overflowing raw rejected");
}

static void test_report_packet(void)
{
    printf("packet encoding (CANREPORT v3)\n");
    can_bridge_report_t r = {.version = CAN_REPORT_VERSION,
                             .flags = CAN_REPORT_FLAG_AWAKE | CAN_REPORT_FLAG_SPEED_VALID |
                                      CAN_REPORT_FLAG_STEER_VALID | CAN_REPORT_FLAG_LAT_ACCEL_VALID,
                             .gear = CAN_GEAR_R,
                             .speed_ms10 = 1111,
                             .steer_deg10 = -808,
                             .seq = 0x12345678,
                             .uptime_ms = 0x9ABCDEF0,
                             .lat_accel_ms2 = -1217,
                             .sample_age_ms = 234};
    uint8_t pkt[CAN_BRIDGE_BTOAS_SIZE];
    can_bridge_encode_report(pkt, &r);
    check(pkt[0] == 40 && pkt[1] == 0 && pkt[2] == 0 && pkt[3] == 0, "cmd 40, sender/recipient zero");
    can_bridge_report_t o;
    memset(&o, 0, sizeof(o));
    check(can_bridge_decode_report(pkt, sizeof(pkt), &o), "report decodes");
    check(o.version == 3 && o.flags == r.flags && o.gear == CAN_GEAR_R, "flags + gear round-trip");
    check(o.speed_ms10 == 1111 && o.steer_deg10 == -808, "speed + negative steering round-trip");
    check(o.seq == 0x12345678 && o.uptime_ms == 0x9ABCDEF0, "seq + uptime round-trip");
    check(o.lat_accel_ms2 == -1217, "lateral accel round-trip");
    check(o.sample_age_ms == 234, "sample_age_ms round-trip (nonzero)");
    uint8_t auth[CAN_BRIDGE_BTOAS_SIZE];
    can_bridge_encode_auth_key(auth, 202778, 0x11223344u);
    check(auth[0] == 22 && auth[4] == (202778 & 0xFF) && auth[12] == CAN_BRIDGE_ROLE_CAN_BRIDGE && auth[8] == 0,
          "auth packet: cmd 22, passkey LE, role byte, result waiting");
    check(auth[13] == 0x44 && auth[14] == 0x33 && auth[15] == 0x22 && auth[16] == 0x11,
          "auth packet: bridge key LE at args[9..12]");
    check(can_bridge_ble_name_valid("OASMan") && can_bridge_ble_name_valid("OASM-123"),
          "BLE name valid: lengths 6 and 8 accepted");
    check(!can_bridge_ble_name_valid("OASM-1234") && !can_bridge_ble_name_valid("0123456789012345678901234567890") &&
              !can_bridge_ble_name_valid(""),
          "BLE name invalid: lengths 9, 31 and empty rejected");
    check(can_bridge_auth_result(auth, sizeof(auth)) == -1, "auth request classifies as waiting");
    auth[8] = 1;
    check(can_bridge_auth_result(auth, sizeof(auth)) == 1, "auth success classifies as 1");
    auth[8] = 2;
    check(can_bridge_auth_result(auth, sizeof(auth)) == 2, "auth fail classifies as 2");
    can_bridge_put_le32(auth + 8, 3);
    check(can_bridge_auth_result(auth, sizeof(auth)) == 3, "auth update-key (result 3) classifies as 3");
    can_bridge_put_le32(auth + 8, 999);
    check(can_bridge_auth_result(auth, sizeof(auth)) == 0, "auth unknown result 999 is not an auth response (0)");
    check(can_bridge_auth_result(auth, sizeof(auth) - 1) == 0, "short auth payload is not an auth response");
    { // Scrub helper (shared header): keep only the result, drop secrets.
        uint8_t scrubbed[CAN_BRIDGE_BTOAS_SIZE];
        can_bridge_encode_auth_key(scrubbed, 202778, 0x11223344u);
        scrubbed[8] = 1; // success result
        can_bridge_scrub_auth_response(scrubbed);
        check(scrubbed[8] == 1 && scrubbed[4] == 0 && scrubbed[5] == 0 && scrubbed[6] == 0 && scrubbed[7] == 0 &&
                  scrubbed[12] == 0 && scrubbed[13] == 0 && scrubbed[14] == 0 && scrubbed[15] == 0 && scrubbed[16] == 0,
              "scrub_auth_response keeps result, zeroes passkey/role/bridge key");
    }
}

int main(void)
{
    test_bit_extract();
    test_profile_load();
    test_generic_profile();
    test_edge_profile();
    test_val_before_sg_and_msg_dlc();
    test_valmany_and_twosna();
    test_gearmap_strictness();
    if (g_tesla.valid)
    {
        test_signal_decode();
        test_vehicle_state();
    }
    test_report_packet();
    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
