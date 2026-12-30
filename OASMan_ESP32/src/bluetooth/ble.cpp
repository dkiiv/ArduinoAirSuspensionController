#include "ble.h"
#include <user_defines.h>
#include <CanBridgeProtocol.h>
#include <VehicleStatus.h>
#include <MotionInterlock.h>
#include "../vehicleSignals.h"
#include "auth_throttle.h"
#include "auth_gates.h"
#include "../heightHold.h"
#include "../stance.h"
#include "../components/profile_index.h"
#include <mutex>

#define ble2_new
#ifdef ble2_new

#pragma region bluetooth packet mover util

namespace packetMover
{

#define BTOASPACKETCOUNT 10
    struct PacketEntry
    {
        bool taken;
        hci_con_handle_t con_handle;
        BTOasPacket packet;
    };
    PacketEntry packets[BTOASPACKETCOUNT];
    static SemaphoreHandle_t restMutex;
    void setupRestSemaphore()
    {
        restMutex = xSemaphoreCreateMutex();
        memset(packets, 0, sizeof(packets));
    }
    void waitRestSemaphore()
    {
        while (xSemaphoreTake(restMutex, 1) != pdTRUE)
        {
            delay(1);
        }
    }
    void giveRestSemaphore()
    {
        xSemaphoreGive(restMutex);
    }

    void clearPackets()
    {
        waitRestSemaphore();
        for (int i = 0; i < BTOASPACKETCOUNT; i++)
        {
            packets[i].taken = false;
        }
        giveRestSemaphore();
    }

    bool getBTRestPacketToSend(BTOasPacket *copyTo, hci_con_handle_t &con_handle)
    {
        bool ret = false;
        waitRestSemaphore();
        for (int i = 0; i < BTOASPACKETCOUNT; i++)
        {
            if (packets[i].taken)
            {
                packets[i].taken = false;
                con_handle = packets[i].con_handle;
                memcpy(copyTo, &packets[i].packet, BTOAS_PACKET_SIZE);
                ret = true;
                break;
            }
        }
        giveRestSemaphore();
        return ret;
    }
    void sendRestPacket(BTOasPacket *packet, hci_con_handle_t con_handle)
    {
        waitRestSemaphore();
        for (int i = 0; i < BTOASPACKETCOUNT; i++)
        {
            if (!packets[i].taken)
            {
                packets[i].taken = true;
                memcpy(&packets[i].packet, packet, BTOAS_PACKET_SIZE);
                packets[i].con_handle = con_handle;
                break;
            }
        }
        giveRestSemaphore();
    }

};

#pragma endregion

// Based on this file: https://github.com/mo-thunderz/Esp32BlePart2/blob/main/Arduino/BLE_server_2characteristics/BLE_server_2characteristics.ino

void ble_notify();

// Service and characteristic handles
const static uint16_t status_characteristic_value_handle = ATT_CHARACTERISTIC_66fda100_8972_4ec7_971c_3fd30b3072ac_01_VALUE_HANDLE;
const static uint16_t status_characteristic_client_configuration_handle = ATT_CHARACTERISTIC_66fda100_8972_4ec7_971c_3fd30b3072ac_01_CLIENT_CONFIGURATION_HANDLE;

const static uint16_t rest_characteristic_value_handle = ATT_CHARACTERISTIC_f573f13f_b38e_415e_b8f0_59a6a19a4e02_01_VALUE_HANDLE;
const static uint16_t rest_characteristic_client_configuration_handle = ATT_CHARACTERISTIC_f573f13f_b38e_415e_b8f0_59a6a19a4e02_01_CLIENT_CONFIGURATION_HANDLE;

const static uint16_t valve_control_characteristic_value_handle = ATT_CHARACTERISTIC_e225a15a_e816_4e9d_99b7_c384f91f273b_01_VALUE_HANDLE;
const static uint16_t valve_control_characteristic_client_configuration_handle = ATT_CHARACTERISTIC_e225a15a_e816_4e9d_99b7_c384f91f273b_01_CLIENT_CONFIGURATION_HANDLE;

// General Discoverable = 0x02
// BR/EDR Not supported = 0x04
#define APP_AD_FLAGS 0x06

// Connection tracking
const int MAX_CONNECTIONS = 5;

uint64_t currentUserNum = 1;

// Characteristic data buffers
static uint8_t status_characteristic_data[BTOAS_PACKET_SIZE];
static uint8_t rest_characteristic_data[BTOAS_PACKET_SIZE];
static uint8_t valve_control_characteristic_data[4]; // 32-bit value

std::set<hci_con_handle_t> authedClients;
std::set<hci_con_handle_t> canBridgeClients; // authenticated with the CAN-bridge role: not phone/UI clients
// Protects the BLE client tracking sets/map/vector across BTstack callbacks and other tasks.
static std::mutex bleStateMx;
bool isAuthed(hci_con_handle_t conn_id)
{
    std::lock_guard<std::mutex> lk(bleStateMx);
    return authedClients.find(conn_id) != authedClients.end();
}
bool isCanBridge(hci_con_handle_t conn_id)
{
    std::lock_guard<std::mutex> lk(bleStateMx);
    return canBridgeClients.find(conn_id) != canBridgeClients.end();
}
// Last successful WAITING-auth time per handle (millis()) for UPDATEKEY freshness.
static std::map<hci_con_handle_t, uint32_t> lastWaitingAuthMs;
void addAuthed(hci_con_handle_t conn_id)
{
    std::lock_guard<std::mutex> lk(bleStateMx);
    authedClients.insert(conn_id);
    lastWaitingAuthMs[conn_id] = (uint32_t)millis(); // fresh proof for UPDATEKEY
}
static void releaseBleHeldValves(hci_con_handle_t conn_id);
static AuthThrottle s_authThrottle;
void addCanBridge(hci_con_handle_t conn_id)
{
    // A UI handle that re-authenticates as the bridge keeps no actuation rights: release what it held.
    releaseBleHeldValves(conn_id);
    {
        std::lock_guard<std::mutex> lk(bleStateMx);
        canBridgeClients.insert(conn_id);
    }
    vehicleSignalsSetBridgeConnected(true);
    Serial.printf("CAN bridge authenticated on handle %i (excluded from BLE client count)\n", conn_id);
}

__attribute__((noinline))   // This is to prevent LTO from trying to inline this function and realizing that authedClients is never called from the same thread (explained below) and defaulting it to constant 0.
                            // Specifically in the 'is vehicle on' call when BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON is true this function is used, and it is the only use in that thread so the threat of compiling as a const 0 is possible depending on the compiler. 
int getBLEConnectedClientCount()
{
    std::lock_guard<std::mutex> lk(bleStateMx);
    const int n = (int)authedClients.size() - (int)canBridgeClients.size(); // the CAN bridge is not a phone/UI client
    return n > 0 ? n : 0;
}

// Snapshot the non-bridge authed handles so callers can iterate without holding the state mutex.
static int copyNonBridgeHandles(hci_con_handle_t *out)
{
    std::lock_guard<std::mutex> lk(bleStateMx);
    int n = 0;
    for (hci_con_handle_t handle : authedClients)
    {
        if (canBridgeClients.find(handle) != canBridgeClients.end())
            continue;
        if (n < MAX_CONNECTIONS)
            out[n++] = handle;
    }
    return n;
}

// code for checking if a client auth times out
struct ClientTime
{
    uint16_t conn_id;
    bd_addr_t addr;
    unsigned long connectTime;
};
std::vector<ClientTime> connectedClientTimer;
void addConnectedClient(ClientTime cl)
{
    std::lock_guard<std::mutex> lk(bleStateMx);
    connectedClientTimer.push_back(cl);
}

#define AUTH_TIMEOUT 5000
void checkConnectedClients()
{
    unsigned long curtime = millis();
    ClientTime expired[MAX_CONNECTIONS];
    int expiredCount = 0;

    {
        std::lock_guard<std::mutex> lk(bleStateMx);
        std::vector<ClientTime>::iterator iter;
        for (iter = connectedClientTimer.begin(); iter != connectedClientTimer.end();)
        {
            if (expiredCount < MAX_CONNECTIONS && (*iter).connectTime + AUTH_TIMEOUT < curtime)
            {
                expired[expiredCount++] = *iter;
                iter = connectedClientTimer.erase(iter);
            }
            else
            {
                ++iter;
            }
        }
    }

    for (int i = 0; i < expiredCount; i++)
    {
        // check for authed
        if (!isAuthed(expired[i].conn_id))
        {
            // not authed, go ahead and disconnect
            log_i("Client auth timed out... disconnecting: %i", expired[i].conn_id);

            if (!isBTDeviceARegisteredController(expired[i].addr))
            {
                gap_disconnect(expired[i].conn_id);
            }
            else
            {
                log_i("Client is a registered controller, not disconnecting: %s", bd_addr_to_str(expired[i].addr));
            }
        }
    }
}

static void removeBleClientState(hci_con_handle_t conn_id, bool removeAuth)
{
    bool removedAuth = false, wasBridge = false, noneLeft = false;
    {
        std::lock_guard<std::mutex> lk(bleStateMx);
        if (removeAuth)
        {
            lastWaitingAuthMs.erase(conn_id); // UPDATEKEY freshness must not survive a disconnect
            removedAuth = authedClients.erase(conn_id) > 0;
            for (auto iter = connectedClientTimer.begin(); iter != connectedClientTimer.end();)
            {
                if ((*iter).conn_id == conn_id)
                    iter = connectedClientTimer.erase(iter);
                else
                    ++iter;
            }
        }
        wasBridge = canBridgeClients.erase(conn_id) > 0;
        noneLeft = canBridgeClients.empty();
    }

    if (removedAuth)
        log_i("Removing auth from client: %i", conn_id);

    if (wasBridge)
    {
        vehicleSignalsSetBridgeConnected(!noneLeft);
        if (noneLeft)
            vehicleSignalsOnBridgeDisconnect(millis());
        if (removeAuth)
            Serial.printf("CAN bridge disconnected (handle %i)\n", conn_id);
        else
            Serial.printf("CAN bridge role dropped on handle %i (UI re-auth)\n", conn_id);
    }
}

void removeAuthed(hci_con_handle_t conn_id)
{
    removeBleClientState(conn_id, true);
}

static void dropCanBridgeRole(hci_con_handle_t conn_id)
{
    removeBleClientState(conn_id, false);
}

// ATT read callback
static uint16_t att_read_callback(hci_con_handle_t con_handle, uint16_t att_handle, uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    // The CAN bridge never reads characteristics: keep it from reading the shared REST buffer.
    if (isCanBridge(con_handle))
        return (uint16_t)(ATT_READ_ERROR_CODE_OFFSET | ATT_ERROR_READ_NOT_PERMITTED);
    // Characteristic values are only readable by an authenticated client: the REST buffer holds the last
    // packet (an auth request carries the passkey and the bridge key).
    if ((att_handle == status_characteristic_value_handle || att_handle == rest_characteristic_value_handle ||
         att_handle == valve_control_characteristic_value_handle) && !isAuthed(con_handle))
        return (uint16_t)(ATT_READ_ERROR_CODE_OFFSET | ATT_ERROR_READ_NOT_PERMITTED);
    if (att_handle == status_characteristic_value_handle)
    {
        return att_read_callback_handle_blob(status_characteristic_data, sizeof(status_characteristic_data), offset, buffer, buffer_size);
    }
    if (att_handle == rest_characteristic_value_handle)
    {
        return att_read_callback_handle_blob(rest_characteristic_data, sizeof(rest_characteristic_data), offset, buffer, buffer_size);
    }
    if (att_handle == valve_control_characteristic_value_handle)
    {
        return att_read_callback_handle_blob(valve_control_characteristic_data, sizeof(valve_control_characteristic_data), offset, buffer, buffer_size);
    }
    if (att_handle == status_characteristic_client_configuration_handle)
    {
        return 1; // att_read_callback_handle_little_endian_16(status_characteristic_client_configuration[con_handle], offset, buffer, buffer_size);
    }
    if (att_handle == rest_characteristic_client_configuration_handle)
    {
        return 1; // att_read_callback_handle_little_endian_16(rest_characteristic_client_configuration[con_handle], offset, buffer, buffer_size);
    }
    if (att_handle == valve_control_characteristic_client_configuration_handle)
    {
        return 1; // att_read_callback_handle_little_endian_16(valve_control_characteristic_client_configuration[con_handle], offset, buffer, buffer_size);
    }
    return 0;
}

void runReceivedPacket(hci_con_handle_t con_handle, BTOasPacket *packet);

// Last valve bitset written over the VALVECONTROL characteristic. File scope (was: a
// static local inside att_write_callback) so the disconnect handler can release it.
static unsigned int valveTableValues = 0;
static hci_con_handle_t valveTableOwner = HCI_CON_HANDLE_INVALID;

// Safety: a client can drop (out of range, app killed, battery dead) while it is still
// holding a valve open, and nothing would ever write the closing bitset - leaving that
// solenoid energized indefinitely. On any disconnect, force the bitset back to 0 and
// close whatever it had open.
static void closeAllBleHeldValves()
{
    if (valveTableValues == 0)
        return;
    for (int i = 0; i < SOLENOID_COUNT; i++)
    {
        if ((valveTableValues >> i) & 1)
        {
            Serial.print("Closing ");
            Serial.println(i);
            getManifold()->get(i)->close();
        }
    }
    valveTableValues = 0;
    valveTableOwner = HCI_CON_HANDLE_INVALID;
}

// Handle that switched the aux output on through AUXILLARYOUTPUTCONTROL (valid until switched off).
static hci_con_handle_t auxOutputOverrideOwner = HCI_CON_HANDLE_INVALID;

// Runs when a client disconnects or loses its UI role: close the valves and aux output it held.
static void releaseBleHeldValves(hci_con_handle_t conn_id)
{
    if (auxOutputOverrideOwner == conn_id)
    {
        auxOutputOverrideOwner = HCI_CON_HANDLE_INVALID;
        getAuxillaryOutput()->onOffOverride(false);
    }
    if (valveTableValues == 0 || valveTableOwner != conn_id)
    {
        return; // only the client that wrote the bitset can release it (a stranger/bridge disconnect must not)
    }

    Serial.printf("Client disconnected with valve bitset %u still open, closing all\n", valveTableValues);
    closeAllBleHeldValves();
}

// A failed auth attempt from an already-authenticated handle must not retain its old privileges.
static void dropAuthPrivileges(hci_con_handle_t conn_id)
{
    if (!isAuthed(conn_id))
        return;
    releaseBleHeldValves(conn_id);
    removeAuthed(conn_id);
    Serial.printf("Failed re-auth dropped privileges on handle %i\n", conn_id);
}

// True only when a FRESH CAN signal says the vehicle is moving (gear != P or speed > 0.5 mph).
// No bridge / stale data / invalid signals return false: manual valves, preset saves and the
// gamepad keep the upstream desk/web-controller behaviour (CAN loss must never gate manual control).
bool freshVehicleMoving()
{
    VehicleSignals v = {};
    if (!vehicleSignalsGet(v))
        return false;
    return motionIsMoving(true, v.gearValid, v.gear, v.speedValid, stanceMphFromMs(v.speedMs));
}

// ATT write callback
static int att_write_callback(hci_con_handle_t con_handle, uint16_t att_handle, uint16_t transaction_mode, uint16_t offset, uint8_t *buffer, uint16_t buffer_size)
{
    // Prepared/long writes are not supported: reject before parsing any chunk. ACTIVE/VALIDATE
    // returns become ATT errors; CANCEL ignores the return and EXECUTE is not reached after that.
    if (transaction_mode != ATT_TRANSACTION_MODE_NONE)
        return ATT_ERROR_WRITE_NOT_PERMITTED;
    if (att_handle == rest_characteristic_value_handle)
    {
        if (buffer_size > BTOAS_PACKET_SIZE || buffer_size == 0)
        {
            return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
        }

        // BTOas binary packets are fixed 104 bytes. Reject short writes EXCEPT the two legacy
        // string commands the mobile app still sends as short raw writes (BROADCASTNAME,
        // UPDATESTATUSREQUEST): zero-pad only those; reject every other short write (truncated
        // auth / CANREPORT must not be zero-padded and parsed as a full packet).
        static BTOasPacket rxRestPacket;
        memset(&rxRestPacket, 0, sizeof(rxRestPacket));
        const uint16_t copyLen = buffer_size < BTOAS_PACKET_SIZE ? buffer_size : BTOAS_PACKET_SIZE;
        memcpy(&rxRestPacket, buffer, copyLen);
        if (copyLen < BTOAS_PACKET_SIZE &&
            (copyLen < 4 || (rxRestPacket.cmd != BTOasIdentifier::BROADCASTNAME &&
                             rxRestPacket.cmd != BTOasIdentifier::UPDATESTATUSREQUEST)))
        {
            log_i("REST write rejected: short length %u != %u", buffer_size, (unsigned)BTOAS_PACKET_SIZE);
            return ATT_ERROR_INVALID_ATTRIBUTE_VALUE_LENGTH;
        }
        // 10 Hz bridge reports flood the log; auth carries the passkey/key, STARTWEB the Wi-Fi password.
        if (rxRestPacket.cmd != BTOasIdentifier::CANREPORT &&
            rxRestPacket.cmd != BTOasIdentifier::AUTHPACKET &&
            rxRestPacket.cmd != BTOasIdentifier::STARTWEB)
            rxRestPacket.dump();
        // WAITING-auth throttle BEFORE any packet handling, and without counting the
        // attempt (so an ignored attempt never extends the lockout).
        if (rxRestPacket.cmd == BTOasIdentifier::AUTHPACKET &&
            ((AuthPacket *)&rxRestPacket)->getBleAuthResult() == AuthResult::AUTHRESULT_WAITING &&
            !s_authThrottle.isAllowed(con_handle, (uint32_t)millis()))
        {
            AuthPacket *throttledAp = ((AuthPacket *)&rxRestPacket);
            dropAuthPrivileges(con_handle);
            throttledAp->setBleAuthResult(AuthResult::AUTHRESULT_FAIL);
            Serial.printf("Auth ignored: throttled on handle %i\n", con_handle);
            can_bridge_scrub_auth_response(rxRestPacket.tx());
            packetMover::sendRestPacket(throttledAp, con_handle);
            return 0;
        }
        if (isAuthed(con_handle))
        {
            runReceivedPacket(con_handle, &rxRestPacket);
        }

        // Authed thing on connect
        if (rxRestPacket.cmd == BTOasIdentifier::AUTHPACKET)
        {
            AuthPacket *ap = ((AuthPacket *)&rxRestPacket);
            if (ap->getBleAuthResult() == AuthResult::AUTHRESULT_WAITING)
            {
                // Throttle already enforced above (before runReceivedPacket).
                if (ap->getBlePasskey() == getblePasskey())
                {
#if ENABLE_CAN_BRIDGE
                    const bool wantsBridge =
                        rxRestPacket.args8()[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS].i == CAN_BRIDGE_ROLE_CAN_BRIDGE;
                    uint32_t bridgeKey = 0;
                    {
                        const unsigned char *a = &rxRestPacket.args[CAN_BRIDGE_KEY_OFFSET_IN_ARGS];
                        bridgeKey = (uint32_t)a[0] | ((uint32_t)a[1] << 8) | ((uint32_t)a[2] << 16) |
                                    ((uint32_t)a[3] << 24);
                    }
                    const uint32_t configuredBridgeKey = (uint32_t)CAN_BRIDGE_AUTH_KEY;
                    const bool bridgeKeyProvisioned =
                        CAN_BRIDGE_ALLOW_DEFAULT_PROVISIONING ||
                        (configuredBridgeKey != (uint32_t)CAN_BRIDGE_DEFAULT_KEY && configuredBridgeKey != 0);
                    bool anotherBridgeConnected = false;
                    for (hci_con_handle_t h : canBridgeClients)
                    {
                        if (h != con_handle)
                            anotherBridgeConnected = true;
                    }
                    if (wantsBridge &&
                        (bridgeKey != configuredBridgeKey || !bridgeKeyProvisioned || anotherBridgeConnected))
                    {
                        // Bridge role requires the dedicated bridge key (separate from the UI passkey),
                        // a non-default per-vehicle key (unless deliberate setup mode), and is single-client
                        // (the already-connected bridge handle may re-authenticate itself).
                        dropAuthPrivileges(con_handle);
                        s_authThrottle.recordFailure(con_handle, (uint32_t)millis());
                        ap->setBleAuthResult(AuthResult::AUTHRESULT_FAIL);
                        Serial.println("CAN bridge auth rejected: key mismatch/default or bridge already connected");
                    }
                    else
                    {
                        s_authThrottle.recordSuccess(con_handle, (uint32_t)millis());
                        ap->setBleAuthResult(AuthResult::AUTHRESULT_SUCCESS);
                        addAuthed(con_handle);
                        if (wantsBridge)
                        {
                            addCanBridge(con_handle);
                        }
                        else if (isCanBridge(con_handle))
                        {
                            // An existing bridge handle re-authenticating with the UI role loses
                            // bridge privileges (no longer excluded from the phone-client count).
                            dropCanBridgeRole(con_handle);
                        }
                    }
#else
                    // CAN-bridge disabled: bridge-role auth fails closed instead of
                    // silently becoming a UI client whose CANREPORTs drop.
                    if (!bridgeRoleAuthAllowedWhenBridgeDisabled(
                            rxRestPacket.args8()[CAN_BRIDGE_ROLE_OFFSET_IN_ARGS].i))
                    {
                        dropAuthPrivileges(con_handle);
                        s_authThrottle.recordFailure(con_handle, (uint32_t)millis());
                        ap->setBleAuthResult(AuthResult::AUTHRESULT_FAIL);
                        Serial.println("CAN bridge auth rejected: ENABLE_CAN_BRIDGE is disabled");
                    }
                    else
                    {
                        s_authThrottle.recordSuccess(con_handle, (uint32_t)millis());
                        ap->setBleAuthResult(AuthResult::AUTHRESULT_SUCCESS);
                        addAuthed(con_handle);
                    }
#endif
                }
                else
                {
                    dropAuthPrivileges(con_handle);
                    s_authThrottle.recordFailure(con_handle, (uint32_t)millis());
                    ap->setBleAuthResult(AuthResult::AUTHRESULT_FAIL);
                }
                // Do not echo the request secrets through the queued response / shared REST read
                // buffer: keep only the auth result (args[4..7]).
                can_bridge_scrub_auth_response(rxRestPacket.tx());
                packetMover::sendRestPacket(ap, con_handle);
                //  memcpy(rest_characteristic_data, ap->tx(), BTOAS_PACKET_SIZE);
                //  att_server_notify_SAFE(con_handle, rest_characteristic_value_handle, rest_characteristic_data, BTOAS_PACKET_SIZE);
            }
        }
        return 0;
    }

    if (att_handle == valve_control_characteristic_value_handle)
    {
        // Bridge role is least-privilege: CANREPORT/auth only; never direct valve writes.
        if (isAuthed(con_handle) && !isCanBridge(con_handle))
        {
            // for some reason some devices send less than the 4 bytes required for this (notably, only 1 byte gets sent from the mobile app). So this little trick gets us into a 4 byte buffer safely
            uint8_t valveControlBittsetArr[4] = {0};
            memcpy(valveControlBittsetArr, buffer, buffer_size > 3 ? 4 : buffer_size);

            unsigned int valveControlBittset = *(unsigned int *)&valveControlBittsetArr; // little_endian_read_32(buffer, 0);
            Serial.printf("Value received for valve: %i\n", valveControlBittset);

            // Motion interlock: while a FRESH vehicle status says the car is moving, close any
            // manual valve and reject new OPEN bits (the bit loop below closes what was open).
            const bool blockOpens = freshVehicleMoving();
            const unsigned int allowedBittset = motionAllowedValveBits(valveControlBittset, blockOpens);
            if (blockOpens && valveControlBittset != 0)
                Serial.println("Vehicle moving: closed manual valves / rejected open bits");

            for (int i = 0; i < SOLENOID_COUNT; i++)
            {
                bool prevVal = (valveTableValues >> i) & 1;
                bool curVal = (allowedBittset >> i) & 1;
                if (prevVal != curVal)
                {
                    if (curVal)
                    {
                        Serial.print("Opening ");
                        Serial.println(i);
                        getManifold()->get(i)->open();
                    }
                    else
                    {
                        Serial.print("Closing ");
                        Serial.println(i);
                        getManifold()->get(i)->close();
                    }
                }
            }
            valveTableValues = allowedBittset;
            valveTableOwner = allowedBittset ? con_handle : HCI_CON_HANDLE_INVALID;
        }
        return 0;
    }

    // if (att_handle == status_characteristic_client_configuration_handle)
    // {
    //     log_i("STATUS CHARACTERISTIC WRITTEN?? %i", little_endian_read_16(buffer, 0));
    //     // status_characteristic_client_configuration[con_handle] = little_endian_read_16(buffer, 0); // setting status_characteristic_client_configuration to 1
    //     return 0;
    // }
    // if (att_handle == rest_characteristic_client_configuration_handle)
    // {
    //     log_i("REST CHARACTERISTIC WRITTEN?? %i", little_endian_read_16(buffer, 0));
    //     // rest_characteristic_client_configuration[con_handle] = little_endian_read_16(buffer, 0);
    //     return 0;
    // }
    // if (att_handle == valve_control_characteristic_client_configuration_handle)
    // {
    //     log_i("VALVE CHARACTERISTIC WRITTEN?? %i", little_endian_read_16(buffer, 0));
    //     // valve_control_characteristic_client_configuration[con_handle] = little_endian_read_16(buffer, 0);
    //     return 0;
    // }

    return 0;
}

static void handle_connection_complete(uint8_t *packet)
{
    hci_con_handle_t handle = hci_subevent_le_connection_complete_get_connection_handle(packet);
    uint8_t status = hci_subevent_le_connection_complete_get_status(packet);

    bd_addr_t addr;
    hci_subevent_le_connection_complete_get_peer_address(packet, addr);
    printf("Connected to device with MAC: %s\n", bd_addr_to_str(addr));

    if (status != ERROR_CODE_SUCCESS)
    {
        printf("Connection failed with status 0x%02x\n", status);
        return;
    }

    log_i("Connection established, handle: %04x", handle);

    // Send assign recipient packet
    // AssignRecipientPacket arp(currentUserNum);
    // memcpy(rest_characteristic_data, arp.tx(), BTOAS_PACKET_SIZE);
    currentUserNum++;

    ClientTime ct = {};
    ct.conn_id = handle;
    ct.connectTime = millis();
    memcpy(ct.addr, addr, sizeof(bd_addr_t));

    addConnectedClient(ct);

    gap_advertisements_enable(1);

    // Request faster connection parameters
    gap_request_connection_parameter_update(
        handle,
        12, // min_interval: 15ms
        24, // max_interval: 30ms
        0,  // latency
        100 // timeout: 1000ms
    );
}

// HCI event handler
static void hci_event_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size)
{
    UNUSED(channel);
    UNUSED(size);

    log_i("hci_event_handler called");

    if (packet_type != HCI_EVENT_PACKET)
        return;

    switch (hci_event_packet_get_type(packet))
    {
    case HCI_EVENT_DISCONNECTION_COMPLETE:
        log_i("Client disconnected!");
        removeAuthed(hci_event_disconnection_complete_get_connection_handle(packet));
        // don't leave a valve open because the client disconnected mid-hold
        releaseBleHeldValves(hci_event_disconnection_complete_get_connection_handle(packet));
        gap_advertisements_enable(1);
        break;

    case HCI_EVENT_LE_META:
        switch (hci_event_le_meta_get_subevent_code(packet))
        {
        case HCI_SUBEVENT_LE_CONNECTION_COMPLETE:
            handle_connection_complete(packet);
            break;
        }
        break;

    case BTSTACK_EVENT_STATE:
        if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING)
        {
            log_i("BTstack activated, start advertising");
            gap_advertisements_enable(1);
        }
        break;

    default:
        break;
    }
}
#define ESP_GATT_MAX_MTU_SIZE 517
#include "btstack.h"

static std::vector<uint8_t> adv_data;
static String s_localName; // BTstack keeps the pointer passed to gap_set_local_name
void generateAdvData(String name)
{
    adv_data.clear();
    // Advertisement local-name field is bounded by the manifold BLE name limit (<= 8 chars; see
    // CAN_BRIDGE_BLE_NAME_MAX). Truncate defensively so the AD structure lengths always match the
    // bytes appended (a longer name used to corrupt the following UUID AD structure).
    String advName = name;
    if (advName.length() > CAN_BRIDGE_BLE_NAME_MAX)
        advName = advName.substring(0, CAN_BRIDGE_BLE_NAME_MAX);
    uint8_t nameLength = advName.length();

    adv_data.insert(adv_data.end(), {2, BLUETOOTH_DATA_TYPE_FLAGS, APP_AD_FLAGS});
    adv_data.insert(adv_data.end(), {(uint8_t)(nameLength + 1), BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME});
    for (uint8_t c : advName)
    {
        adv_data.push_back(c);
    }
    adv_data.insert(adv_data.end(), {17, BLUETOOTH_DATA_TYPE_COMPLETE_LIST_OF_128_BIT_SERVICE_CLASS_UUIDS, 0xf0, 0x25, 0xb6, 0x15, 0x3d, 0x3e, 0xb2, 0x9e, 0x91, 0x44, 0xb4, 0xd3, 0xc8, 0x25, 0x94, 0x67}); // 128-bit Service UUIDs (complete list)
}

// Rebuild and re-apply the advertisement (local name + OASMan 128-bit service UUID). Needed when
// the BLE name is changed via BROADCASTNAME so the bridge's exact-name scan sees the new name
// without requiring a manifold reboot.
static void refreshAdvData()
{
    gap_advertisements_enable(false);
    s_localName = getbleName();
    gap_set_local_name(s_localName.c_str());
    generateAdvData(getbleName());
    gap_advertisements_set_data(adv_data.size(), adv_data.data());
    gap_advertisements_enable(true);
}

void ble_setup()
{
    packetMover::setupRestSemaphore();

    // Initialize ATT Server with our database
    att_server_init(profile_data, att_read_callback, att_write_callback);

    att_server_register_packet_handler(hci_event_handler);

    // Set device name
    // Update GAP local name (used by GATT Device Name characteristic)
    s_localName = getbleName();
    gap_set_local_name(s_localName.c_str());
    gap_discoverable_control(1);

    gap_set_max_number_peripheral_connections(MAX_CONNECTIONS);

    l2cap_set_max_le_mtu(ESP_GATT_MAX_MTU_SIZE);

    // Set advertisement parameters

    uint16_t adv_int_min = 32;
    uint16_t adv_int_max = 48;
    uint8_t adv_type = 0;
    bd_addr_t null_addr;
    memset(null_addr, 0, 6);

    gap_advertisements_set_params(adv_int_min, adv_int_max, adv_type, 0, null_addr, 0x07, 0x00);

    refreshAdvData();

    // Initialize characteristic data
    IdlePacket idlepacket;
    memcpy(rest_characteristic_data, idlepacket.tx(), BTOAS_PACKET_SIZE);

    int valveValue = 0;
    little_endian_store_32(valve_control_characteristic_data, 0, valveValue);

    Serial.print("Broadcast started, name:");
    Serial.println(getbleName().c_str());
    Serial.println("Waiting a client connection to notify...");
}

void ble_loop()
{
    static int prevConnectedCount = -1;
    int connectedCount = getBLEConnectedClientCount();
    if (connectedCount != prevConnectedCount)
    {
        Serial.printf("connectedCount: %d\n", connectedCount);
    }
    prevConnectedCount = connectedCount;

    checkConnectedClients();
    ble_notify();
}

uint8_t att_server_notify_SAFE(hci_con_handle_t con_handle, uint16_t attribute_handle, const uint8_t *value, uint16_t value_len)
{
    const uint32_t startMs = (uint32_t)millis();
    while (!att_server_can_send_packet_now(con_handle))
    {
        // A dead handle can keep can_send_packet_now false forever; bound the wait.
        if ((uint32_t)(millis() - startMs) >= 500u)
            return ERROR_CODE_CONNECTION_TIMEOUT;
        delay(10);
    }
    return att_server_notify(con_handle, attribute_handle, value, value_len);
}

ConfigValuesPacket buildCurrentConfigValuesPacket()
{
    uint32_t configFlagsBits = 0;
    if (getriseOnStart())
        configFlagsBits |= (1 << ConfigFlagsBit::CONFIG_RISE_ON_START);
    if (getmaintainPressure())
        configFlagsBits |= (1 << ConfigFlagsBit::CONFIG_MAINTAIN_PRESSURE);
#if ENABLE_AIR_OUT_ON_SHUTOFF
    if (getairOutOnShutoff())
        configFlagsBits |= (1 << ConfigFlagsBit::CONFIG_AIR_OUT_ON_SHUTOFF);
#endif
    if (getheightSensorMode())
        configFlagsBits |= (1 << ConfigFlagsBit::CONFIG_HEIGHT_SENSOR_MODE);
    if (getsafetyMode())
        configFlagsBits |= (1 << ConfigFlagsBit::CONFIG_SAFETY_MODE);
    if (getsensorlessLeveling())
        configFlagsBits |= (1 << ConfigFlagsBit::CONFIG_SENSORLESS_LEVELING);

    AuxillaryOutputModePayload auxillaryOutputConfig;
    auxillaryOutputConfig.mode = (AuxillaryOutputMode)getauxillaryOutputMode();
    auxillaryOutputConfig.timeUnit = (AuxillaryOutputModeTimeUnit)getauxillaryOutputModeTimeUnit();
    auxillaryOutputConfig.time = getauxillaryOutputTime();
    auxillaryOutputConfig.interval = getauxillaryOutputInterval();
    return ConfigValuesPacket(false, getbagMaxPressure(), getsystemShutoffTimeM(), getcompressorOnPSI(), getcompressorOffPSI(), getpressureSensorMax(), getrfButtonAPreset(), getrfButtonBPreset(), getrfButtonCPreset(), getrfButtonDPreset(), getAirUpBagStretchTriggerBelowPressure(), getAirUpBagStretchPressure(), getcompressorCrankOffset(), configFlagsBits, auxillaryOutputConfig);
}

void ble_notify()
{

    // first, pending packets
    BTOasPacket packet;
    hci_con_handle_t rest_con_handle;
    while (packetMover::getBTRestPacketToSend(&packet, rest_con_handle))
    {
        delay(40); // This feels really shitty but it wants some delay here in-between packets or it won't send. So there is various delay's throught this file
        packet.dump();
        memcpy(rest_characteristic_data, packet.tx(), BTOAS_PACKET_SIZE);
        att_server_notify_SAFE(rest_con_handle, rest_characteristic_value_handle, rest_characteristic_data, BTOAS_PACKET_SIZE);
        Serial.println("Sent rest packet!");
        delay(40);
    }

    // A background task (e.g. sensorless levelling auto-disable) asked us to re-broadcast config.
    if (sendConfigBT)
    {
        sendConfigBT = false;
        hci_con_handle_t handles[MAX_CONNECTIONS];
        const int handleCount = copyNonBridgeHandles(handles);
        if (handleCount > 0)
        {
            ConfigValuesPacket cfgPkt = buildCurrentConfigValuesPacket();
            for (int i = 0; i < handleCount; i++)
                packetMover::sendRestPacket(&cfgPkt, handles[i]);
        }
    }

    //  calculate whether or not to do stuff at a specific interval, in this case, every 1 second we want to send out a notify.
    static bool prevTime = false;
    bool timeChange = (millis() / 250) % 2; // changes from 0 to 1 every 250ms
    bool runNotifications = false;
    if (prevTime != timeChange)
    {
        runNotifications = true;
    }
    prevTime = timeChange;
    hci_con_handle_t handles[MAX_CONNECTIONS];
    int handleCount = 0;
    if (runNotifications)
        handleCount = copyNonBridgeHandles(handles);
    if (handleCount > 0)
    {
        uint32_t statusBittset = 0;
        if (getCompressor()->isFrozen())
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::COMPRESSOR_FROZEN);
        }
        if (getCompressor()->isOn())
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::COMPRESSOR_STATUS_ON);
        }
        if (isVehicleOn())
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::ACC_STATUS_ON);
        }
        if (isEBrakeOn())
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::EBRAKE_STATUS_ON);
        }
        if (isAnyWheelActive())
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::ADJUSTMENT_IN_PROGRESS);
        }
        if (isKeepAliveTimerExpired())
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::TIMER_STATUS_EXPIRED);
        }
        if (timeChange)
        {
            statusBittset = statusBittset | (1 << StatusPacketBittset::CLOCK);
        }

        StatusPacket statusPacket(getWheel(WHEEL_FRONT_PASSENGER)->getSelectedInputValue(), getWheel(WHEEL_REAR_PASSENGER)->getSelectedInputValue(), getWheel(WHEEL_FRONT_DRIVER)->getSelectedInputValue(), getWheel(WHEEL_REAR_DRIVER)->getSelectedInputValue(), getCompressor()->getTankPressure(), statusBittset, AIPercentage);

        VehicleStatus vehicle = {};
        VehicleSignals signals = {};
        if (vehicleSignalsGet(signals))
        {
            vehicle.fresh = true;
            vehicle.awake = signals.awake;
            vehicle.speedValid = signals.speedValid;
            vehicle.speedMs = signals.speedMs;
            vehicle.gearValid = signals.gearValid;
            vehicle.gear = signals.gear;
            vehicle.ageMs = signals.ageMs;
        }
        vehicle.canCaution = vehicleSignalsCanCaution();
        vehicle.presetIndex = getActiveProfileIndex();
        vehicle.stance = stanceGet();
        encodeVehicleStatus(statusPacket.args, vehicle);

        memcpy(status_characteristic_data, statusPacket.tx(), BTOAS_PACKET_SIZE);

        for (int i = 0; i < handleCount; i++)
        {
            att_server_notify_SAFE(handles[i], status_characteristic_value_handle, status_characteristic_data, BTOAS_PACKET_SIZE);
            delay(10); // need a delay here or it only sends it to 1 client
        }
    }
}

void runReceivedPacket(hci_con_handle_t con_handle, BTOasPacket *packet)
{
    // Least-privilege bridge role: an authenticated CAN bridge may send ONLY CANREPORT (auth is
    // handled by the write callback). Ignore every UI/actuation/config/valve command from it.
    if (isCanBridge(con_handle) && packet->cmd != BTOasIdentifier::CANREPORT)
    {
        Serial.printf("Ignoring cmd %u from CAN bridge handle %i (bridge role is CANREPORT-only)\n",
                      (unsigned)packet->cmd, con_handle);
        return;
    }
    // UI commands keep the device alive here. Bridge CANREPORT never refreshes the shutdown timer;
    // stale/frozen bridge traffic must not hold the device on, and vehicle-on/awake is handled by
    // vehicleSignals/accessoryWireLoop instead.
    if (!isCanBridge(con_handle))
        notifyKeepAlive();
    switch (packet->cmd)
    {
    case BTOasIdentifier::IDLE:
        break;
    case BTOasIdentifier::ASSIGNRECEPIENT: // ignore from server
        break;
    case BTOasIdentifier::MESSAGE: // ignore from server
        break;
    case BTOasIdentifier::SAVECURRENTPRESSURESTOPROFILE:
    {
        const int idx = ((SaveCurrentPressuresToProfilePacket *)packet)->getProfileIndex();
        if (!profileIndexValid(idx, MAX_PROFILE_COUNT))
        {
            Serial.printf("Rejected save profile index %i (must be 0..%u)\n", idx, (unsigned)(MAX_PROFILE_COUNT - 1));
            break;
        }
        const bool vehicleMoving = freshVehicleMoving();
        const bool stanceActive = stanceGet() != STANCE_NONE;
        if (!motionSaveAllowed(vehicleMoving, stanceActive))
        {
            Serial.printf("Rejected save: %s%s\n", vehicleMoving ? "vehicle moving" : "",
                          stanceActive ? "stance active" : "");
            break;
        }
        Serial.println("Calling Save Current Pressures To Profile!");
        savePressuresToProfile((byte)idx, getWheel(WHEEL_FRONT_PASSENGER)->getSelectedInputValue(),
                               getWheel(WHEEL_REAR_PASSENGER)->getSelectedInputValue(),
                               getWheel(WHEEL_FRONT_DRIVER)->getSelectedInputValue(),
                               getWheel(WHEEL_REAR_DRIVER)->getSelectedInputValue());
        break;
    }
    case BTOasIdentifier::AIRUPQUICK:
        // load profile then air up. This is the main method for air up on the controller
        Serial.println("Calling air up quick!");
        loadProfileAirUp(((AirupQuickPacket *)packet)->getProfileIndex());
        break;
    case BTOasIdentifier::BASEPROFILE:
    {
        const int idx = ((BaseProfilePacket *)packet)->getProfileIndex();
        if (profileIndexValid(idx, MAX_PROFILE_COUNT))
            setbaseProfile((byte)idx);
        else
            Serial.printf("Rejected base profile index %i (must be 0..%u)\n", idx, (unsigned)(MAX_PROFILE_COUNT - 1));
        break;
    }
    case BTOasIdentifier::DETECTPRESSURESENSORS:
        setlearnPressureSensors(true);
        setinternalReboot(true);
        break;
    case BTOasIdentifier::RAISEONPRESSURESET:
        setraiseOnPressure(((RaiseOnPressureSetPacket *)packet)->getBoolean());
        break;
    case BTOasIdentifier::REBOOT:
        setinternalReboot(true);
        Serial.println(F("Rebooting..."));
        break;
    case BTOasIdentifier::TURNOFF:
        Serial.println(F("Turning off..."));
        forceShutoff = true;
        break;
    case BTOasIdentifier::RESETAIPKT:
        clearPressureData();
        break;
    case BTOasIdentifier::CALIBRATE:
        Serial.println("Feature unfinished");
        break;
    case BTOasIdentifier::STARTWEB:
        Serial.println(F("Starting OTA..."));
        setwifiSSID(((StartwebPacket *)packet)->getSSID());
        setwifiPassword(((StartwebPacket *)packet)->getPassword());
        setupdateMode(true);
        setinternalReboot(true);
        break;
    case BTOasIdentifier::PRESETREPORT:
    {
        const int presetIdx = ((PresetPacket *)packet)->getProfile();
        if (!profileIndexValid(presetIdx, MAX_PROFILE_COUNT))
            break;
        ProfileRaw p = readProfile((byte)presetIdx);
        PresetPacket presetPacket(presetIdx, p.pressure[WHEEL_FRONT_PASSENGER], p.pressure[WHEEL_REAR_PASSENGER], p.pressure[WHEEL_FRONT_DRIVER], p.pressure[WHEEL_REAR_DRIVER]);
        packetMover::sendRestPacket(&presetPacket, con_handle);
        presetPacket.dump();

        // memcpy(rest_characteristic_data, presetPacket.tx(), BTOAS_PACKET_SIZE);
        // att_server_notify_SAFE(con_handle, rest_characteristic_value_handle, rest_characteristic_data, BTOAS_PACKET_SIZE);
        break;
    }
    case BTOasIdentifier::COMPRESSORSTATUS:
        // TODO: THIS MIGHT HAVE THREADING ISSUES BUT IDK
        getCompressor()->enableDisableOverride(((CompressorStatusPacket *)packet)->getBoolean());
        break;
    case BTOasIdentifier::GETCONFIGVALUES:
    {
        ConfigValuesPacket *recpkt = (ConfigValuesPacket *)packet;
        if (*recpkt->_setValues())
        {
            setbagMaxPressure(*recpkt->_bagMaxPressure());
            setsystemShutoffTimeM(*recpkt->_systemShutoffTimeM());
            setcompressorOnPSI(*recpkt->_compressorOnPSI());
            setcompressorOffPSI(*recpkt->_compressorOffPSI());
            setpressureSensorMax(*recpkt->_pressureSensorMax());
            setAirUpBagStretchTriggerBelowPressure(*recpkt->_AirUpBagStretchTriggerBelowPressure());
            setAirUpBagStretchPressure(*recpkt->_AirUpBagStretchPressure());
            setcompressorCrankOffset(*recpkt->_compressorCrankOffset());
            uint32_t flags = *recpkt->_configFlagsBits();
            setriseOnStart((flags & (1 << ConfigFlagsBit::CONFIG_RISE_ON_START)) != 0);
#if ENABLE_AIR_OUT_ON_SHUTOFF
            setairOutOnShutoff((flags & (1 << ConfigFlagsBit::CONFIG_AIR_OUT_ON_SHUTOFF)) != 0);
#endif
            const bool newHeightSensorMode = (flags & (1 << ConfigFlagsBit::CONFIG_HEIGHT_SENSOR_MODE)) != 0;
            if (newHeightSensorMode != getheightSensorMode())
            {
                // PSI <-> height % units change: cancel ALL active/pending goals (including User)
                // before switching so a stored target is never reinterpreted in the other unit.
                heightHoldCancelAllGoals();
            }
            setheightSensorMode(newHeightSensorMode);
            setsafetyMode((flags & (1 << ConfigFlagsBit::CONFIG_SAFETY_MODE)) != 0);
            saveAuxillaryOutputPreference(*recpkt->_auxillaryOutputConfig());



            // sensorlessLevelling and maintain pressure are mutually exclusive, so if one is enabled, the other must be disabled
            bool sensorlessLeveling = (flags & (1 << ConfigFlagsBit::CONFIG_SENSORLESS_LEVELING)) != 0;
            bool maintainPressure = (flags & (1 << ConfigFlagsBit::CONFIG_MAINTAIN_PRESSURE)) != 0;
            if (maintainPressure == true && getmaintainPressure() == false) {
                // maintain pressure was just switched to enable, so we disable sensorless leveling
                sensorlessLeveling = false;
            }
            if (sensorlessLeveling == true && getsensorlessLeveling() == false) {
                // sensorless leveling was just switched to enable, so we disable maintain pressure
                maintainPressure = false;
            }
            setmaintainPressure(maintainPressure);
            setsensorlessLeveling(sensorlessLeveling);

            // if height sensor mode is enabled, we disable sensorless leveling
            if (getheightSensorMode()) {
                setsensorlessLeveling(false);
            }
        }
        ConfigValuesPacket pkt = buildCurrentConfigValuesPacket();
        if (*recpkt->_setValues())
        {
            // if we changes values, update all the connected clients
            hci_con_handle_t handles[MAX_CONNECTIONS];
            const int handleCount = copyNonBridgeHandles(handles);
            for (int i = 0; i < handleCount; i++)
                packetMover::sendRestPacket(&pkt, handles[i]);
        } else {
            // if we didn't change values, only send to the client that sent the packet (they are simply requesting the values)
            packetMover::sendRestPacket(&pkt, con_handle);
        }
        //  memcpy(rest_characteristic_data, pkt.tx(), BTOAS_PACKET_SIZE);
        //  att_server_notify_SAFE(con_handle, rest_characteristic_value_handle, rest_characteristic_data, BTOAS_PACKET_SIZE);
        break;
    }
    case BTOasIdentifier::AUTHPACKET:
        if (((AuthPacket *)packet)->getBleAuthResult() == AuthResult::AUTHRESULT_UPDATEKEY)
        {
            // Passkey rotation needs BOTH the rate limit/not-locked AND a successful
            // WAITING auth on THIS handle within UPDATEKEY_FRESH_AUTH_WINDOW_MS.
            bool freshProof = false;
            {
                std::lock_guard<std::mutex> lk(bleStateMx);
                auto freshAuth = lastWaitingAuthMs.find(con_handle);
                freshProof = freshAuth != lastWaitingAuthMs.end() &&
                    updateKeyFreshAuthAllowed(true, freshAuth->second, (uint32_t)millis());
            }
            if (s_authThrottle.updateKeyAllowed(con_handle, (uint32_t)millis()) && freshProof &&
                ((AuthPacket *)packet)->getBlePasskey() != getblePasskey())
            {
                s_authThrottle.recordUpdateKey(con_handle, (uint32_t)millis());
                setblePasskey(((AuthPacket *)packet)->getBlePasskey());
            }
            else if (!freshProof)
            {
                Serial.printf("UPDATEKEY rejected on handle %i: no fresh WAITING auth\n", con_handle);
            }
        }
        break;
    case BTOasIdentifier::BROADCASTNAME:
        {
            // getBroadcastName() treats args as a C string; a 104-byte packet full of non-NUL
            // bytes would read past the struct. Require a NUL inside args first.
            if (!memchr(packet->args, '\0', sizeof(packet->args)))
            {
                Serial.println("Rejected BLE broadcast name (no terminator)");
                break;
            }
            String requestedName = ((BroadcastNamePacket *)packet)->getBroadcastName();
#if ENABLE_CAN_BRIDGE
            if (!can_bridge_ble_name_valid(requestedName.c_str()))
            {
                Serial.printf("Rejected BLE broadcast name (must be 1..%u chars)\n", (unsigned)CAN_BRIDGE_BLE_NAME_MAX);
                break;
            }
#endif
            if (requestedName != getbleName())
            {
                setbleName(requestedName);
                refreshAdvData();
                Serial.print("new broadcast name:");
                Serial.println(getbleName());
            }
        }
        break;
    case BTOasIdentifier::BP32PKT:
    {
        BP32CMD bp32cmd = (BP32CMD)((BP32Packet *)packet)->args16()[0].i;
        bool bp32val = ((BP32Packet *)packet)->args16()[1].i;
        switch (bp32cmd)
        {
        case BP32CMD::BP32CMD_ENABLE_NEW_CONN:
            Serial.println("Enabling new connections!");
            bp32_setAllowNewConnections(bp32val);
            break;
        case BP32CMD::BP32CMD_FORGET_DEVICES:
            Serial.println("Forgetting controllers!");
            bp32_forgetDevices();
            break;
        case BP32CMD::BP32CMD_DISCONNECT_DEVICES:
            Serial.println("disconnecting controllers!");
            bp32_disconnectControllers();
            break;
        }
    }
    break;
    case UPDATESTATUSREQUEST:
    {
        UpdateStatusRequestPacket pkt;
        byte updateResult = getupdateResult();
        switch (updateResult)
        {
        case UPDATE_STATUS::UPDATE_STATUS_FAIL_FILE_REQUEST:
            pkt.setStatus("[F] FW DL");
            break;
        case UPDATE_STATUS::UPDATE_STATUS_FAIL_GENERIC:
            pkt.setStatus("[F] Install");
            break;
        case UPDATE_STATUS::UPDATE_STATUS_FAIL_VERSION_REQUEST:
            pkt.setStatus("[F] Finding");
            break;
        case UPDATE_STATUS::UPDATE_STATUS_FAIL_WIFI_CONNECTION:
            pkt.setStatus("[F] No WiFi");
            break;
        case UPDATE_STATUS::UPDATE_STATUS_FAIL_ALREADY_UP_TO_DATE:
        case UPDATE_STATUS::UPDATE_STATUS_NONE:
        case UPDATE_STATUS::UPDATE_STATUS_SUCCESS:
            pkt.setStatus("v" EVALUATE_AND_STRINGIFY(RELEASE_VERSION));
            break;
        }

        packetMover::sendRestPacket(&pkt, con_handle);
    }
    break;
    case BTOasIdentifier::RFCOMMAND:
    {
        RfCommandPacket *rfpkt = (RfCommandPacket *)packet;
        switch (rfpkt->getCommandType())
        {
            case RfCommandType::RF_COMMAND_CHIP_CMD:
            switch (rfpkt->getChipCommandNumber())
            {
            case RfCommandChipNumber::RF_CMD_DELETE:
                Serial.println("Starting RF Delete");
                getRfReceiver()->programDelete();
                break;
            case RfCommandChipNumber::RF_CMD_LEARN_MOMENTARY:
                Serial.println("Starting RF Learn Momentary Mode");
                getRfReceiver()->programLearnMomentary();
                break;
            case RfCommandChipNumber::RF_CMD_LEARN_TOGGLE:
                Serial.println("Starting RF Learn Toggle Mode");
                getRfReceiver()->programLearnToggle();
                break;
            case RfCommandChipNumber::RF_CMD_LEARN_RADIOBUTTON:
                Serial.println("Starting RF Learn RadioButton Mode");
                getRfReceiver()->programLearnRadioButton();
                break;
            }
            break;
            case RfCommandType::RF_COMMAND_BUTTON_ASSIGN:
            {
                RfCommandButtonNumber buttonNumber = rfpkt->getButtonNumber();
                int presetNumber = rfpkt->getPresetNumber();
                if (!profileIndexValid(presetNumber, MAX_PROFILE_COUNT))
                {
                    Serial.printf("Rejected RF button preset index %i (must be 0..%u)\n", presetNumber, (unsigned)(MAX_PROFILE_COUNT - 1));
                    break;
                }
                Serial.print("Assigning RF Button ");
                Serial.print(buttonNumber);
                Serial.print(" to preset ");
                Serial.println(presetNumber);
                switch (buttonNumber) {
                    case RfCommandButtonNumber::RF_BUTTON_A:
                        setrfButtonAPreset(presetNumber);
                        break;
                    case RfCommandButtonNumber::RF_BUTTON_B:
                        setrfButtonBPreset(presetNumber);
                        break;
                    case RfCommandButtonNumber::RF_BUTTON_C:
                        setrfButtonCPreset(presetNumber);
                        break;
                    case RfCommandButtonNumber::RF_BUTTON_D:
                        setrfButtonDPreset(presetNumber);
                        break;
                }
            }
            break;
        }
        
    }
    break;
    case BTOasIdentifier::AUXILLARYOUTPUTCONTROL:
    {
        const bool on = ((AuxillaryOutputControlPacket *)packet)->getBoolean();
        getAuxillaryOutput()->onOffOverride(on);
        auxOutputOverrideOwner = on ? con_handle : HCI_CON_HANDLE_INVALID;
        break;
    }
    case BTOasIdentifier::CALIBRATEHEIGHTSENSORS:
    {
        uint8_t calType = ((CalibrateHeightSensorsPacket *)packet)->getCalibrationType();
        for (int i = 0; i < 4; i++)
        {
            float raw = getWheel(i)->readLevelSensorRaw();
            switch (calType)
            {
            case HEIGHT_CAL_MIN:
                setheightCalMin(i, raw);
                break;
            case HEIGHT_CAL_MAX:
                setheightCalMax(i, raw);
                break;
            case HEIGHT_CAL_MIN_RIDE_HEIGHT:
                setheightCalMinRide(i, getWheel(i)->getSelectedInputValue());
                break;
            }
        }
        break;
    }
    case BTOasIdentifier::STANCECMD:
    {
        StanceCommandPacket *sp = (StanceCommandPacket *)packet;
        stanceRequest(sp->getStance(), sp->getOn());
        break;
    }
    case BTOasIdentifier::CANREPORT:
    {
        if (isCanBridge(con_handle))
        {
            can_bridge_report_t r;
            if (can_bridge_decode_report((const uint8_t *)packet, BTOAS_PACKET_SIZE, &r))
            {
                vehicleSignalsOnReport(r, millis());
                if (valveTableValues != 0 && freshVehicleMoving())
                {
                    Serial.println("Vehicle moving: closing held manual valves");
                    closeAllBleHeldValves();
                }
                static uint32_t s_lastVehLogMs = 0;
                const uint32_t now = millis();
                if ((uint32_t)(now - s_lastVehLogMs) >= 1000u)
                {
                    s_lastVehLogMs = now;
                    VehicleSignals v = {};
                    const bool fresh = vehicleSignalsGet(v);
                    Serial.printf("VEH fresh=%d bridge=%d caution=%d awake=%d bus0=%d bus1=%d spd=%.2f%s gear=%u%s steer=%.1f%s age=%lu\n",
                                  fresh ? 1 : 0, vehicleSignalsBridgeConnected() ? 1 : 0,
                                  vehicleSignalsCanCaution() ? 1 : 0, v.awake ? 1 : 0, v.bus0Alive ? 1 : 0,
                                  v.bus1Alive ? 1 : 0, (double)v.speedMs, v.speedValid ? "" : "(invalid)", v.gear,
                                  v.gearValid ? "" : "(invalid)", (double)v.steerDeg,
                                  v.steerValid ? "" : "(invalid)", (unsigned long)v.ageMs);
                }
            }
        }
        break;
    }
    }
}

#endif
