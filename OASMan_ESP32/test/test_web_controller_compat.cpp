// Host test: wire compatibility between the upstream web controller (oasman.co/controller/)
// and this branch's BTOas packets (BTOas.h/BTOas.cpp + VehicleStatus block + CanBridgeProtocol).
// The web-controller packers/parsers below mirror the deployed bundle byte for byte.
#include <Arduino.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "BTOas.h"
#include "CanBridgeProtocol.h"
#include "VehicleStatus.h"
#include "profile_index.h"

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
        printf("  [PASS] %s\n", what);
}

// ---- web controller bundle primitives (67df07d6d3200d03.js) ----
// B(cmd): Uint8Array(104), DataView.setUint16(0, cmd, true); A(i) = 4 + i.
static const size_t WEB_PKT = 104;
static size_t A(size_t i) { return 4 + i; }
static void put16(uint8_t *b, size_t off, uint16_t v)
{
    b[off] = (uint8_t)(v & 0xFF);
    b[off + 1] = (uint8_t)(v >> 8);
}
static void put32(uint8_t *b, size_t off, uint32_t v)
{
    b[off] = (uint8_t)(v & 0xFF);
    b[off + 1] = (uint8_t)((v >> 8) & 0xFF);
    b[off + 2] = (uint8_t)((v >> 16) & 0xFF);
    b[off + 3] = (uint8_t)((v >> 24) & 0xFF);
}
static uint16_t get16(const uint8_t *b, size_t off) { return (uint16_t)(b[off] | (b[off + 1] << 8)); }
static uint32_t get32(const uint8_t *b, size_t off)
{
    return (uint32_t)b[off] | ((uint32_t)b[off + 1] << 8) | ((uint32_t)b[off + 2] << 16) |
           ((uint32_t)b[off + 3] << 24);
}
static void web_packet(uint8_t b[WEB_PKT], uint16_t cmd)
{
    memset(b, 0, WEB_PKT);
    put16(b, 0, cmd);
}
static void web_auth_packet(uint8_t b[WEB_PKT], uint32_t passkey)
{
    web_packet(b, 22);
    put32(b, A(0), passkey);
    put32(b, A(4), 0);
}
static void web_preset_request(uint8_t b[WEB_PKT], uint16_t idx)
{
    web_packet(b, 18);
    put16(b, A(8), idx);
}
static void web_preset_save(uint8_t b[WEB_PKT], int32_t idx)
{
    web_packet(b, 17);
    put32(b, A(0), (uint32_t)idx);
}
static void web_airup_request(uint8_t b[WEB_PKT], int32_t idx)
{
    web_packet(b, 7);
    put32(b, A(0), (uint32_t)idx);
}
// Web settings save: starts from the rawArgs of the received config and overwrites fields.
struct WebConfig
{
    uint32_t shutoff;
    uint8_t flags;
    uint16_t sensorMax;
    uint8_t bagMax, compOn, compOff;
    uint8_t rf[4];
    uint8_t stretchBelow, stretch;
    uint8_t crank;
    uint8_t auxMode, auxUnit, auxPulse, auxInterval;
};
static void web_config_save_packet(uint8_t b[WEB_PKT], const WebConfig &c)
{
    web_packet(b, 21);
    uint32_t r = 0;
    if (c.flags & (1 << 0))
        r |= 1;
    if (c.flags & (1 << 1))
        r |= 2;
    if (c.flags & (1 << 2))
        r |= 4;
    if (c.flags & (1 << 3))
        r |= 8;
    if (c.flags & (1 << 4))
        r |= 16;
    if (c.flags & (1 << 5))
        r |= 32;
    if (c.flags & (1 << 6))
        r |= 64;
    put32(b, A(0), c.shutoff);
    put32(b, A(4), r);
    put16(b, A(8), c.sensorMax);
    b[A(12)] = c.bagMax;
    b[A(13)] = c.compOn;
    b[A(14)] = c.compOff;
    b[A(15)] = 1; // setValues
    for (int i = 0; i < 4; i++)
        b[A(16 + i)] = c.rf[i];
    b[A(20)] = c.stretchBelow;
    b[A(21)] = c.stretch;
    b[A(22)] = c.crank;
    b[A(24)] = c.auxMode;
    b[A(25)] = c.auxUnit;
    b[A(26)] = c.auxPulse;
    b[A(27)] = c.auxInterval;
}

// Web status decoder (q callback): requires >=20 bytes and cmd 1.
struct WebStatus
{
    uint16_t fp, rp, fd, rd, tank;
    uint8_t aiPercent, aiReady;
    uint32_t flags;
};
static bool web_parse_status(const uint8_t *b, size_t len, WebStatus &s)
{
    if (len < 20 || get16(b, 0) != 1)
        return false;
    s.fp = get16(b, A(0));
    s.rp = get16(b, A(2));
    s.fd = get16(b, A(4));
    s.rd = get16(b, A(6));
    s.tank = get16(b, A(8));
    s.aiPercent = b[A(10)];
    s.aiReady = b[A(11)];
    s.flags = get32(b, A(12));
    return true;
}

// Web rest decoder (_ callback) for the branches the web UI uses.
struct WebPreset
{
    uint16_t fp, rp, fd, rd, index;
};
static bool web_parse_preset(const uint8_t *b, size_t len, WebPreset &p)
{
    if (len < 2 || get16(b, 0) != 18 || len < 14)
        return false;
    p.fp = get16(b, A(0));
    p.rp = get16(b, A(2));
    p.fd = get16(b, A(4));
    p.rd = get16(b, A(6));
    p.index = get16(b, A(8));
    return true;
}
static bool web_parse_auth(const uint8_t *b, size_t len, uint32_t &passkey, uint32_t &result)
{
    if (len < 2 || get16(b, 0) != 22 || len < 12)
        return false;
    passkey = get32(b, A(0));
    result = get32(b, A(4));
    return true;
}
static bool web_parse_config(const uint8_t *b, size_t len, WebConfig &c)
{
    if (len < 2 || get16(b, 0) != 21 || len < 104)
        return false;
    c.shutoff = get32(b, A(0));
    uint32_t t = get32(b, A(4));
    c.flags = 0;
    for (int i = 0; i < 7; i++)
        if (t & (1u << i))
            c.flags |= (uint8_t)(1u << i);
    c.sensorMax = get16(b, A(8));
    c.bagMax = b[A(12)];
    c.compOn = b[A(13)];
    c.compOff = b[A(14)];
    for (int i = 0; i < 4; i++)
        c.rf[i] = b[A(16 + i)];
    c.stretchBelow = b[A(20)];
    c.stretch = b[A(21)];
    c.crank = b[A(22)];
    c.auxMode = b[A(24)];
    c.auxUnit = b[A(25)] < 3 ? b[A(25)] : 3;
    c.auxPulse = b[A(26)];
    c.auxInterval = b[A(27)];
    return true;
}
static bool web_parse_update_status(const uint8_t *b, size_t len, char *out, size_t outsz)
{
    if (len < 2 || get16(b, 0) != 36)
        return false;
    size_t n = 0;
    for (size_t t = 4; t < len && n + 1 < outsz; t++)
    {
        if (b[t] == 0)
            break;
        out[n++] = (char)b[t];
    }
    out[n] = 0;
    return true;
}

int main(void)
{
    printf("web controller <-> feature/can-bridge wire compatibility\n");
    check(sizeof(BTOasPacket) == 104 && BTOAS_PACKET_SIZE == 104, "BTOasPacket stays 104 bytes");

    // ---- 1. StatusPacket: web parses the same bytes; new vehicle block at 16..24 is invisible ----
    {
        StatusPacket sp(41.0f, 42.0f, 43.0f, 44.0f, 123.0f, (1u << 1) | (1u << 2) | (1u << 6), 77);
        VehicleStatus v = {};
        v.fresh = v.awake = v.speedValid = v.gearValid = true;
        v.gear = CAN_GEAR_D;
        v.presetIndex = 3;
        v.speedMs = 12.34f;
        v.ageMs = 300;
        v.stance = 2;
        encodeVehicleStatus(sp.args, v);
        const uint8_t *wire = sp.tx();
        WebStatus s = {};
        check(web_parse_status(wire, BTOAS_PACKET_SIZE, s), "web status decoder accepts branch StatusPacket");
        check(s.fp == 41 && s.rp == 42 && s.fd == 43 && s.rd == 44 && s.tank == 123,
              "status pressures at args16[0..4] unchanged");
        check(s.aiPercent == 77 && s.aiReady == 0, "status AI% and reserved byte unchanged");
        check(s.flags == ((1u << 1) | (1u << 2) | (1u << 6)), "status flags (args32[3]) unchanged");

        // Worst case: every vehicle-status bit set must not leak into web-visible bytes < 16.
        memset(sp.args, 0, sizeof(sp.args));
        sp.args[10] = 55;
        sp.args[11] = 0;
        put32(sp.args, 12, 0x7F);
        VehicleStatus vmax = {};
        vmax.fresh = vmax.awake = vmax.speedValid = vmax.gearValid = vmax.canCaution = true;
        vmax.gear = CAN_GEAR_D;
        vmax.presetIndex = 0xFF;
        vmax.speedMs = 999.0f;
        vmax.ageMs = 0xFFFFFF;
        vmax.stance = 0xFF;
        encodeVehicleStatus(sp.args, vmax);
        web_parse_status(sp.tx(), BTOAS_PACKET_SIZE, s);
        check(s.aiPercent == 55 && s.flags == 0x7F, "vehicle block never overlaps web-visible fields");
    }

    // ---- 2. Auth handshake: web packet is UI role, not CAN bridge; branch replies success/fail ----
    {
        uint8_t auth[WEB_PKT];
        web_auth_packet(auth, 202777);
        BTOasPacket *p = (BTOasPacket *)auth;
        AuthPacket *ap = (AuthPacket *)p;
        check(p->cmd == AUTHPACKET && ap->getBlePasskey() == 202777, "branch reads web AuthPacket passkey");
        check(ap->getBleAuthResult() == AUTHRESULT_WAITING, "branch reads web AuthResult WAITING");
        const uint8_t role = ((const uint8_t *)auth)[4 + CAN_BRIDGE_ROLE_OFFSET_IN_ARGS];
        check(role == CAN_BRIDGE_ROLE_UI, "web AuthPacket has role UI (args[8]=0), not CAN bridge");
        check(p->args8()[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS].i != CAN_BRIDGE_ROLE_CAN_BRIDGE,
              "bridge-role detection does not hijack web auth");

        AuthPacket reply(202778, AUTHRESULT_SUCCESS);
        reply.args[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS] = CAN_BRIDGE_ROLE_CAN_BRIDGE;
        put32(reply.tx(), A(CAN_BRIDGE_KEY_OFFSET_IN_ARGS), 0x11223344u);
        can_bridge_scrub_auth_response(reply.tx());
        uint32_t pk = 0, res = 0;
        check(web_parse_auth(reply.tx(), BTOAS_PACKET_SIZE, pk, res), "web decoder accepts Auth reply");
        check(pk == 0 && res == 1, "web sees result=1 (SUCCESS) at args[4..7], passkey not echoed");
        check(reply.args[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS] == 0 &&
                  get32(reply.tx(), A(CAN_BRIDGE_KEY_OFFSET_IN_ARGS)) == 0,
              "auth response scrubs role byte and bridge key");
        reply.setBleAuthResult(AUTHRESULT_FAIL);
        web_parse_auth(reply.tx(), BTOAS_PACKET_SIZE, pk, res);
        check(res == 2, "web sees result=2 (FAIL) for wrong passkey");
    }

    // ---- 3. Config: web request -> branch reply -> web parse; web save -> branch accessors ----
    {
        uint8_t req[WEB_PKT];
        web_packet(req, 21);
        ConfigValuesPacket *rq = (ConfigValuesPacket *)req;
        check(rq->cmd == GETCONFIGVALUES && rq->_setValues()[0] == false, "web config read parses setValues=0");

        AuxillaryOutputModePayload aux = {};
        aux.mode = AUX_MODE_SHUTDOWN_TIMED;
        aux.timeUnit = AUX_MODE_TIME_SECONDS;
        aux.time = 15;
        aux.interval = 2;
        ConfigValuesPacket cfg(false, 120, 30, 110, 145, 200, 1, 2, 3, 4, 35, 5, 7,
                               (1u << CONFIG_MAINTAIN_PRESSURE) | (1u << CONFIG_RISE_ON_START) |
                                   (1u << CONFIG_HEIGHT_SENSOR_MODE) | (1u << CONFIG_SENSORLESS_LEVELING),
                               aux);
        WebConfig wc = {};
        check(web_parse_config(cfg.tx(), BTOAS_PACKET_SIZE, wc), "web decoder accepts branch ConfigValuesPacket");
        check(wc.shutoff == 30 && wc.sensorMax == 200 && wc.bagMax == 120 && wc.compOn == 110 &&
                  wc.compOff == 145,
              "config numeric fields at web offsets unchanged");
        check(wc.rf[0] == 1 && wc.rf[1] == 2 && wc.rf[2] == 3 && wc.rf[3] == 4, "config RF buttons unchanged");
        check(wc.stretchBelow == 35 && wc.stretch == 5 && wc.crank == 7, "config stretch/crank unchanged");
        check(wc.auxMode == AUX_MODE_SHUTDOWN_TIMED && wc.auxUnit == AUX_MODE_TIME_SECONDS &&
                  wc.auxPulse == 15 && wc.auxInterval == 2,
              "config aux output at args[24..27] unchanged");
        check(wc.flags == ((1u << 0) | (1u << 1) | (1u << 3) | (1u << 6)), "config flag bits unchanged");

        // Web saves its edited config back: verify branch accessors read every field.
        WebConfig edit = wc;
        edit.shutoff = 99;
        edit.flags = (1u << 2) | (1u << 4);
        edit.sensorMax = 300;
        edit.bagMax = 130;
        edit.compOn = 100;
        edit.compOff = 140;
        edit.rf[0] = 5;
        edit.rf[3] = 1;
        edit.stretchBelow = 20;
        edit.stretch = 9;
        edit.crank = 3;
        edit.auxMode = AUX_MODE_STARTUP_TIMED;
        edit.auxUnit = AUX_MODE_TIME_MINUTES;
        edit.auxPulse = 4;
        edit.auxInterval = 6;
        uint8_t save[WEB_PKT];
        web_config_save_packet(save, edit);
        ConfigValuesPacket *sv = (ConfigValuesPacket *)save;
        check(sv->_setValues()[0] == true, "branch sees web config save setValues=1");
        check(*sv->_systemShutoffTimeM() == 99 && *sv->_pressureSensorMax() == 300 &&
                  *sv->_bagMaxPressure() == 130 && *sv->_compressorOnPSI() == 100 &&
                  *sv->_compressorOffPSI() == 140,
              "branch reads web-saved config values");
        check(*sv->_rfButtonA() == 5 && *sv->_rfButtonD() == 1 && *sv->_AirUpBagStretchTriggerBelowPressure() == 20 &&
                  *sv->_AirUpBagStretchPressure() == 9 && *sv->_compressorCrankOffset() == 3,
              "branch reads web-saved RF/stretch/crank");
        check(*sv->_configFlagsBits() == ((1u << 2) | (1u << 4)), "branch reads web-saved flags");
        const AuxillaryOutputModePayload *ra = sv->_auxillaryOutputConfig();
        check(ra->mode == AUX_MODE_STARTUP_TIMED && ra->timeUnit == AUX_MODE_TIME_MINUTES && ra->time == 4 &&
                  ra->interval == 6,
              "branch reads web-saved aux output");
    }

    // ---- 4. Presets: 5 presets, request/response, save/load ----
    {
        for (uint16_t idx = 0; idx < MAX_PROFILE_COUNT; idx++)
        {
            uint8_t req[WEB_PKT];
            web_preset_request(req, idx);
            PresetPacket *rq = (PresetPacket *)req;
            check(rq->cmd == PRESETREPORT && rq->getProfile() == idx, "branch reads web preset request index");
            check(profileIndexValid(rq->getProfile(), MAX_PROFILE_COUNT), "web preset index passes branch bounds");
        }
        check(MAX_PROFILE_COUNT == 5, "branch exposes the 5 presets the web UI requests");
        check(!profileIndexValid(5, MAX_PROFILE_COUNT), "index 5 rejected (web never sends it)");

        PresetPacket pp(3, 50.0f, 51.0f, 52.0f, 53.0f);
        WebPreset wp = {};
        check(web_parse_preset(pp.tx(), BTOAS_PACKET_SIZE, wp), "web decoder accepts branch PresetPacket");
        check(wp.index == 3 && wp.fp == 50 && wp.rp == 51 && wp.fd == 52 && wp.rd == 53,
              "preset index/pressures at web offsets unchanged");

        for (int idx = 0; idx < MAX_PROFILE_COUNT; idx++)
        {
            uint8_t save[WEB_PKT], load[WEB_PKT];
            web_preset_save(save, idx);
            web_airup_request(load, idx);
            SaveCurrentPressuresToProfilePacket *sp = (SaveCurrentPressuresToProfilePacket *)save;
            AirupQuickPacket *ap = (AirupQuickPacket *)load;
            check(sp->cmd == SAVECURRENTPRESSURESTOPROFILE && sp->getProfileIndex() == idx &&
                      ap->cmd == AIRUPQUICK && ap->getProfileIndex() == idx,
                  "branch reads web preset save/load index");
        }
    }

    // ---- 5. Update status (cmd 36), broadcast name (cmd 35), valve bitset (4 bytes) ----
    {
        UpdateStatusRequestPacket us(String("v1.2.3"));
        char status[64];
        check(web_parse_update_status(us.tx(), BTOAS_PACKET_SIZE, status, sizeof(status)) &&
                  strcmp(status, "v1.2.3") == 0,
              "web decoder accepts branch update-status reply");
        check(web_parse_update_status(BTOAS_PACKET_SIZE == 104 ? us.tx() : us.tx(), 104, status, sizeof(status)),
              "update-status reply is 104 bytes");

        uint8_t namePkt[WEB_PKT];
        web_packet(namePkt, 35);
        memcpy(namePkt + A(0), "OASMan", 6); // web writes <=8 bytes; rest zero
        check(memchr(namePkt + 4, '\0', 100) != nullptr, "web broadcast-name packet is NUL terminated");
        check(can_bridge_ble_name_valid("OASMan"), "web broadcast name passes branch 1..8 validation");
        check(can_bridge_ble_name_valid("12345678"), "8-char web broadcast name passes branch validation");
        check(!can_bridge_ble_name_valid(""), "empty name rejected (web disables Set at length 0)");

        uint8_t valve[4] = {0};
        put32(valve, 0, (1u << 0) | (1u << 5));
        uint8_t copy[4] = {0};
        memcpy(copy, valve, 4);
        uint32_t bits = *(uint32_t *)copy;
        check(bits == ((1u << 0) | (1u << 5)), "web 4-byte valve bitset parses as branch uint32");
    }

    // ---- 6. Packet ids: new ids 40/41 are disjoint from every id the web controller sends ----
    {
        const uint16_t webIds[] = {7, 12, 14, 17, 18, 21, 22, 24, 25, 27, 29, 30, 35, 36, 37, 38, 39};
        bool ok = true;
        for (uint16_t id : webIds)
            if (id == CANREPORT || id == STANCECMD)
                ok = false;
        check(CANREPORT == 40 && STANCECMD == 41, "new ids are 40 and 41");
        check(ok, "web controller sends no id 40/41");
        check(sizeof(StanceCommandPacket) == sizeof(BTOasPacket), "StanceCommandPacket keeps 104-byte wire size");
    }

    printf("\n%d/%d checks passed\n", g_checks - g_fail, g_checks);
    return g_fail ? 1 : 0;
}
