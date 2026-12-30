/**
 * A BLE client example that is rich in capabilities.
 * There is a lot new capabilities implemented.
 * author unknown
 * updated by chegewara and MoThunderz
 */

// Please see this for a good reference at some setup auth and ect: https://github.com/h2zero/NimBLE-Arduino/blob/master/examples/NimBLE_Client/NimBLE_Client.ino

#include "ble.h"
#include "ble_notify_guards.h"
#include "components/profile_index.h"
#include <atomic>

#define SERVICE_UUID "679425c8-d3b4-4491-9eb2-3e3d15b625f0"
#define STATUS_CHARACTERISTIC_UUID "66fda100-8972-4ec7-971c-3fd30b3072ac"
#define REST_CHARACTERISTIC_UUID "f573f13f-b38e-415e-b8f0-59a6a19a4e02"
#define VALVECONTROL_CHARACTERISTIC_UUID "e225a15a-e816-4e9d-99b7-c384f91f273b"

// Define UUIDs:
BLEUUID serviceUUID(SERVICE_UUID);
BLEUUID charUUID_Status(STATUS_CHARACTERISTIC_UUID);
BLEUUID charUUID_Rest(REST_CHARACTERISTIC_UUID);
BLEUUID charUUID_ValveControl(VALVECONTROL_CHARACTERISTIC_UUID);

static bool connected = false;
static bool offlineNoticeShown = false;
static bool allowScan = true; // default to true so it initiates a scan on start
static unsigned long timeoutMS = 0;
static bool hasReceivedStatus = false;
NimBLEClient *pClient = nullptr;

// Filled on the BLE task when a connection succeeds; the UI task only reads this buffer.
static char bleMacAddress[18] = "";

static void cacheBleMac(const NimBLEAddress &address)
{
    const std::string mac = address.toString();
    if (mac.size() == 17)
    {
        memcpy(bleMacAddress, mac.c_str(), 17);
        bleMacAddress[17] = '\0';
    }
    else
    {
        snprintf(bleMacAddress, sizeof(bleMacAddress), "Invalid MAC");
    }
}

const char *ble_getMAC()
{
    if (!connected || bleMacAddress[0] == '\0')
        return "Not connected";
    return bleMacAddress;
}

bool isConnectedToManifold()
{
    return connected;
}

// Written on the BLE side, read from the UI task.
static portMUX_TYPE vehicleMux = portMUX_INITIALIZER_UNLOCKED;
static VehicleStatus vehicleStatus = {};
static bool vehicleStatusValid = false;
static uint32_t vehicleStatusAt = 0;

static void storeVehicleStatus(const VehicleStatus &status, bool valid)
{
    const uint32_t now = millis();
    portENTER_CRITICAL(&vehicleMux);
    vehicleStatus = status;
    vehicleStatusValid = valid;
    vehicleStatusAt = now;
    portEXIT_CRITICAL(&vehicleMux);
}

bool getVehicleStatus(VehicleStatus &out)
{
    portENTER_CRITICAL(&vehicleMux);
    const VehicleStatus status = vehicleStatus;
    const bool valid = vehicleStatusValid;
    const uint32_t at = vehicleStatusAt;
    portEXIT_CRITICAL(&vehicleMux);
    if (!connected || !valid || (uint32_t)(millis() - at) > 1000u)
        return false;
    out = status;
    return true;
}

// Define pointer for the BLE connection
// static BLEAdvertisedDevice *myDevice;
BLERemoteCharacteristic *pRemoteChar_Status;
BLERemoteCharacteristic *pRemoteChar_Rest;
BLERemoteCharacteristic *pRemoteChar_ValveControl;

void waitUntilCharacteristicIsReady(BLERemoteService *pRemoteService, BLEUUID characteristicUUID, BLERemoteCharacteristic *&pRemoteChar) 
{
    int timer = 0;
    pRemoteChar = pRemoteService->getCharacteristic(characteristicUUID);
    while (pRemoteChar == nullptr && timer < 20) {
        delay(10);
        pRemoteChar = pRemoteService->getCharacteristic(characteristicUUID);
        timer++;
    }
}

void waitUntilServiceIsReady(BLEClient *pClient, BLEUUID serviceUUID, BLERemoteService *&pRemoteService)
{
    int timer = 0;
    pRemoteService = pClient->getService(serviceUUID);
    while (pRemoteService == nullptr && timer < 20) {
        delay(10);
        pRemoteService = pClient->getService(serviceUUID);
        timer++;
    }
}

std::atomic<AuthResult> authenticationResult{AUTHRESULT_WAITING};
// Non-zero = new passkey waiting for the manifold to confirm the re-auth + UPDATEKEY.
static std::atomic<uint32_t> pendingPasskeyChange{0};
static std::atomic<uint32_t> pendingPasskeySetAt{0};

void requestPasskeyChange(uint32_t newPasskey)
{
    if (newPasskey < 1 || newPasskey > 999999 || pendingPasskeyChange != 0)
        return; // one change at a time: a second re-auth would carry the already replaced key
    // Set WAITING before publishing pending so the BLE task cannot read the new pending value
    // together with the previous SUCCESS and send UPDATEKEY without fresh proof.
    authenticationResult = AuthResult::AUTHRESULT_WAITING;
    AuthPacket pkt(getblePasskey(), AuthResult::AUTHRESULT_WAITING);
    sendRestPacket(&pkt);
    pendingPasskeySetAt = millis();
    pendingPasskeyChange = newPasskey;
}

std::stack<const NimBLEAdvertisedDevice *> oasmanClientsFound;
std::vector<ble_addr_t> authblacklist;

void deletePClientIfExist()
{
    if (pClient != nullptr)
    {
        // Fixed but where scanning says it's not connected
        pClient->cancelConnect();
        pClient->disconnect();
        // pClient->end();
        BLEDevice::deleteClient(pClient);
        pClient = nullptr;
    }
}

bool doDisconnect = false;
void disconnect(bool showDialogOnDisconnect)
{
    const bool wasConnected = connected;
    connected = false;
    if (wasConnected)
        offlineNoticeShown = false; // a new offline period may announce once again
    pendingPasskeyChange = 0;
    bleMacAddress[0] = '\0';

    // cheeky call to tell it to restart scanning again i guess?
    allowScan = true;

    // make sure it waits until it received it's first status before checking status timeouts
    hasReceivedStatus = false;

    NimBLEDevice::getScan()->stop();

    if (pClient != nullptr)
    {
        if (authenticationResult == AuthResult::AUTHRESULT_FAIL)
        {
            showDialog("Invalid passkey!", lv_color_hex(0xFF0000), 30000);
        }
        else
        {
            if (showDialogOnDisconnect)
            {
                showDialog("Disconnected!", lv_color_hex(0xFF0000), 30000);
            }
        }
        deletePClientIfExist();
    }

    storeVehicleStatus(VehicleStatus(), false);

    log_i("disconnected... restarting");
}

ble_addr_t *authedBleAddr = nullptr;

// Callback function for Notify function
void notifyCallback(BLERemoteCharacteristic *pBLERemoteCharacteristic,
                    uint8_t *pData,
                    size_t length,
                    bool isNotify)
{
    // Serial.print("Got a notify callback: ");
    // Serial.println(pBLERemoteCharacteristic->getUUID().toString().c_str());
    if (authenticationResult == AuthResult::AUTHRESULT_SUCCESS)
    {
        if (pBLERemoteCharacteristic->getUUID().toString() == charUUID_Status.toString())
        {
            // Length guard before ANY cast/field read (args32[3] needs byte 19).
            if (!btNotifyStatusLengthOk(length))
                return;
            timeoutMS = millis() + 5000;
            hasReceivedStatus = true;

            // convert received bytes to integer
            StatusPacket *status = (StatusPacket *)pData;
            // Serial.print("WHEEL_FRONT_PASSENGER: ");
            // Serial.println(status->args16()[WHEEL_FRONT_PASSENGER].i);
            // Serial.print("WHEEL_REAR_PASSENGER: ");
            // Serial.println(status->args16()[WHEEL_REAR_PASSENGER].i);
            // Serial.print("WHEEL_FRONT_DRIVER: ");
            // Serial.println(status->args16()[WHEEL_FRONT_DRIVER].i);
            // Serial.print("WHEEL_REAR_DRIVER: ");
            // Serial.println(status->args16()[WHEEL_REAR_DRIVER].i);
            // Serial.print("TANK: ");
            // Serial.println(status->args16()[_TANK_INDEX].i);

            currentPressures[WHEEL_FRONT_PASSENGER] = status->args16()[WHEEL_FRONT_PASSENGER].i;
            currentPressures[WHEEL_REAR_PASSENGER] = status->args16()[WHEEL_REAR_PASSENGER].i;
            currentPressures[WHEEL_FRONT_DRIVER] = status->args16()[WHEEL_FRONT_DRIVER].i;
            currentPressures[WHEEL_REAR_DRIVER] = status->args16()[WHEEL_REAR_DRIVER].i;
            currentPressures[_TANK_INDEX] = status->args16()[_TANK_INDEX].i;
            statusBittset = status->args32()[3].i;
            AIPercentage = status->args8()[10].i;

            if (length >= BTOAS_PACKET_SIZE)
            {
                VehicleStatus vehicle;
                const bool valid = decodeVehicleStatus(status->args, sizeof(status->args), vehicle);
                storeVehicleStatus(vehicle, valid);
            }
        }
    }
    if (pBLERemoteCharacteristic->getUUID().toString() == charUUID_Rest.toString())
    {
        // Length guard before ANY cast/field read (cmd needs 2 bytes).
        if (!btNotifyRestLengthOk(length))
            return;
        BTOasPacket *pkt = (BTOasPacket *)pData;
        log_i("Rest packet received: %i", pkt->cmd);
        if (!btNotifyCommandLengthOk(pkt->cmd, length))
            return;
        if (pkt->cmd == AUTHPACKET)
        {
            timeoutMS = millis() + 5000;
            log_i("Auth packet received");
            authenticationResult = ((AuthPacket *)pkt)->getBleAuthResult();
            log_i("Auth result: %i", (int)authenticationResult);
            authedBleAddr = (ble_addr_t *)pBLERemoteCharacteristic->getClient()->getPeerAddress().getBase();
            log_i("Authed address: %X:%X:%X:%X:%X:%X", authedBleAddr->val[5], authedBleAddr->val[4], authedBleAddr->val[3], authedBleAddr->val[2], authedBleAddr->val[1], authedBleAddr->val[0]);
        }
        if (authenticationResult == AuthResult::AUTHRESULT_SUCCESS)
        {
            switch (pkt->cmd)
            {
            case PRESETREPORT:
            {
                PresetPacket *profile = (PresetPacket *)pkt;
                const int profileIdx = profile->getProfile();
                if (!profileIndexValid(profileIdx, MAX_PROFILE_COUNT))
                    break; // never index profilePressures[] out of range
                timeoutMS = millis() + 5000;

                profilePressures[profileIdx][WHEEL_FRONT_PASSENGER] = profile->args16()[WHEEL_FRONT_PASSENGER].i;
                profilePressures[profileIdx][WHEEL_REAR_PASSENGER] = profile->args16()[WHEEL_REAR_PASSENGER].i;
                profilePressures[profileIdx][WHEEL_FRONT_DRIVER] = profile->args16()[WHEEL_FRONT_DRIVER].i;
                profilePressures[profileIdx][WHEEL_REAR_DRIVER] = profile->args16()[WHEEL_REAR_DRIVER].i;

                profileUpdated = true; // this should be a semaphore and just call it directly but fuck it
                break;
            }
            case GETCONFIGVALUES:
                timeoutMS = millis() + 5000;
                memcpy(util_configValues.args, pkt->args, sizeof(BTOasPacket::args));
                *util_configValues._setValues() = true;
                break;
            case UPDATESTATUSREQUEST:
                timeoutMS = millis() + 5000;
                memcpy(util_statusRequestPacket.args, pkt->args, sizeof(BTOasPacket::args));
                util_statusRequestPacket._setStatus = true;
                break;
            }
        }
    }
}

// Callback function that is called whenever a client is connected or disconnected
class MyClientCallback : public NimBLEClientCallbacks
{

    void onConnect(BLEClient *pclient) override
    {
        log_i("onConnect %s", pclient->toString().c_str());

        // NimBLEDevice::injectPassKey(connInfo, BLE_PASSKEY);
        //  NimBLEDevice::startSecurity(desc);
        // NimBLEDevice::startSecurity(pclient->getConnHandle());

        // pclient->secureConnection(); // okay but this line did cause it to not hang forever on the connect so that's interesting
    }

    void onDisconnect(BLEClient *pclient, int reason) override
    {
        log_i("onDisconnect", pclient->toString().c_str());
        // make sure the one it is disconnecting from is the latest one
        if (connected == true && authedBleAddr == pclient->getPeerAddress().getBase())
        {
            doDisconnect = true;
        }
    }
    void onPassKeyEntry(NimBLEConnInfo &connInfo) override
    {
        log_i("onPassKeyEntry");
        NimBLEDevice::injectPassKey(connInfo, BLE_PASSKEY);
    }
    void onConfirmPasskey(NimBLEConnInfo &connInfo, uint32_t pin) override
    {
        log_i("The passkey YES/NO number: %" PRIu32 "\n", pin);
        NimBLEDevice::injectConfirmPasskey(connInfo, true);
    };
    void onAuthenticationComplete(NimBLEConnInfo &connInfo) override
    {
        log_i("On auth complete");
        log_i("onAuthenticationComplete");
        if (!connInfo.isEncrypted())
        {
            log_i("Encrypt connection failed - disconnecting\n");
            /** Find the client with the connection handle provided in desc */
            NimBLEDevice::getClientByHandle(connInfo.getConnHandle())->disconnect();
            return;
        }
    }
} clientCallbacks;

char *connectionErrorInfoString = nullptr;
// Function that is run whenever the server is connected
bool connectToServer(const BLEAdvertisedDevice *myDevice)
{
    clearPackets(); // not sure this is actually needed, but leaving in here to just give a clean slate?
    authenticationResult = AuthResult::AUTHRESULT_WAITING;
    log_i("Status: %s", charUUID_Status.toString().c_str());
    log_i("Forming a connection to %s", myDevice->getAddress().toString().c_str());
    deletePClientIfExist();
    pClient = NimBLEDevice::createClient();
    log_i(" - Created client");

    // pClient->secureConnection(true);
    // BLEDevice::setSecurityPasskey(BLE_PASSKEY);
    // BLEDevice::setSecurityAuth(true, true, true);
    // BLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);
    // log_i("Set passkey: %i", BLE_PASSKEY);

    // NimBLEDevice::setSecurityAuth(true, true, false);

    BLEDevice::setSecurityPasskey(BLE_PASSKEY);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY); // Should use the passkey
    NimBLEDevice::setSecurityAuth(false, false, true);      // Default

    pClient->setClientCallbacks(&clientCallbacks, false);
    pClient->setConnectTimeout(2000);

    log_i("Set callbacks");

    // Connect to the remove BLE Server.
    log_i("Address type: %d", myDevice->getAddressType());

    // Sync connect with 5s timeout and retry once (Options A & D)
    bool _connected = false;
    for (int attempt = 0; attempt < 2; attempt++)
    {
        if (attempt > 0)
        {
            delay(250);// Well, we know this device exissts and it failed connection once, so give it a second try...
            pClient->cancelConnect();
        }
        _connected = pClient->connect(myDevice, true, false); // sync connect, will pause execution until it is completed (capped to 2000ms)
        if (_connected)
            break;
    }
    // Failed both connections
    if (!_connected)
    {
        pClient->cancelConnect();
        connectionErrorInfoString = "Timed out establishing connection to found manifold";
        log_i("Connection error: %s", connectionErrorInfoString);
        return false;
    }
    log_i(" - Connected to server");
    // delay(1000);
    // pClient->getServices();
    // delay(1000);

    // request MTU
    // if (pClient->requestMtu(100)) {
    //     log_i("MTU request successful");
    // } else {
    //     log_i("MTU request failed");
    // }

    // Obtain a reference to the service we are after in the remote BLE server.
    // pClient->getServices(); // invoke call to receive list of services

    BLERemoteService *pRemoteService = nullptr;
    waitUntilServiceIsReady(pClient, serviceUUID, pRemoteService);
    if (pRemoteService == nullptr)
    {
        log_i("Failed to find our service UUID: %s", serviceUUID.toString().c_str());
        connectionErrorInfoString = "Failed to establish communication with found manifold for our service UUID";
        log_i("Connection error: %s", connectionErrorInfoString);
        // pClient->disconnect();
        return false;

    }
    log_i(" - Found our service");

    // TODO: it will lock up if it fails in this characteristic code below. Not sure why tbh
    log_i("Checking char: status");
    waitUntilCharacteristicIsReady(pRemoteService, charUUID_Status, pRemoteChar_Status);
    log_i("Checking char: rest");
    waitUntilCharacteristicIsReady(pRemoteService, charUUID_Rest, pRemoteChar_Rest);
    log_i("Checking char: valve");
    waitUntilCharacteristicIsReady(pRemoteService, charUUID_ValveControl, pRemoteChar_ValveControl);

    delay(50);

    log_i("connecting char: status");
    if (connectCharacteristic(pRemoteService, pRemoteChar_Status) == false)
        _connected = false;

    delay(50);

    log_i("connecting char: rest");
    if (connectCharacteristic(pRemoteService, pRemoteChar_Rest) == false)
        _connected = false;

    delay(50);

    log_i("connecting char: valve");
    if (connectCharacteristic(pRemoteService, pRemoteChar_ValveControl) == false)
        _connected = false;

    if (_connected == false)
    {
        // pClient->disconnect();
        log_i("At least one characteristic UUID not found");
        connectionErrorInfoString = "Failed to establish communication with found manifold for at least one characteristic UUID";
        log_i("Connection error: %s", connectionErrorInfoString);
        return false;
    }

    log_i("MTU: %d", pClient->getMTU());

    log_i("Checking auth...");

    AuthPacket authPacket(getblePasskey(), AuthResult::AUTHRESULT_WAITING);
    pRemoteChar_Rest->writeValue(authPacket.tx(), BTOAS_PACKET_SIZE, true); // all of the writeValue last arg got changed to true when I switched the server to BTStack. Idk why it's required now but it is

    // Serial.println("Auth bypass...");
    // authenticationResult = AuthResult::AUTHRESULT_SUCCESS;
    // return true;

    unsigned long authEnd = millis() + 5000;
    while (true)
    {
        if (authenticationResult == AuthResult::AUTHRESULT_SUCCESS)
        {
            cacheBleMac(myDevice->getAddress());
            log_i("Auth success!");
            return true;
        }
        if (authenticationResult == AuthResult::AUTHRESULT_FAIL)
        {
            // authblacklist.push_back(*pClient->getPeerAddress().getBase());
            log_i("Auth failed");
            // pClient->disconnect();
            connectionErrorInfoString = "Invalid passkey!";
            return false;
        }
        if ((int32_t)(millis() - authEnd) > 0)
        {
            log_i("Auth timed out");
            // pClient->disconnect();
            connectionErrorInfoString = "Auth timed out";
            return false;
        }
        delay(10); // was: also Serial.print(".") each iteration — blocked the BLE task on UART during auth
    }

    log_i("Connected Successfully");

    return true;
}

// Function to chech Characteristic
bool connectCharacteristic(BLERemoteService *pRemoteService, BLERemoteCharacteristic *l_BLERemoteChar)
{
    // Obtain a reference to the characteristic in the service of the remote BLE server.
    if (l_BLERemoteChar == nullptr)
    {
        Serial.print("Failed to find one of the characteristics");
        return false;
    }

    if (l_BLERemoteChar->canNotify())
    {
        log_i("Subscribing...");
        l_BLERemoteChar->subscribe(true, notifyCallback, false);
        // Serial.println("Subscribing 2...");
        // l_BLERemoteChar->subscribe(true, notifyCallback, false);
    }

    return true;
}

// Taken from here https://github.com/h2zero/NimBLE-Arduino/blob/master/examples/NimBLE_Client/NimBLE_Client.ino#L55
/** Define a class to handle the callbacks when scan events are received */
void clearOasmanClientsFound()
{
    while (!oasmanClientsFound.empty())
    {
        oasmanClientsFound.pop();
    }
}
class ScanCallbacks : public NimBLEScanCallbacks
{
    void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override
    {
        // check if advertiseddevice has previously failed auth and don't attempt to connect to it again if it is
        if (advertisedDevice->haveServiceUUID() && advertisedDevice->isAdvertisingService(serviceUUID))
        // if (advertisedDevice.getName() == "OASMan")
        {
            log_i("Found oasman device: %s", advertisedDevice->toString().c_str());
            bool found = false;
            const ble_addr_t *fd = advertisedDevice->getAddress().getBase();
            for (ble_addr_t addr : authblacklist)
            {
                if (ble_addr_cmp(&addr, fd))
                {
                    found = true;
                }
            }
            if (!found)
            {
                oasmanClientsFound.push(advertisedDevice);
                Serial.printf("Advertised Device found: %s\n", advertisedDevice->toString().c_str());
            }
        }
    }

    /** Callback to process the results of the completed scan or restart it */
    void onScanEnd(const NimBLEScanResults &scanResults, int reason) override
    {
        // This function flat out doesn't work (or at least not in any way useful...)
    }

public:
    boolean anyFound = false;
    void init()
    {
        anyFound = false;
    }
} scanCallbacks;

bool scanError = false;
void scan()
{

    deletePClientIfExist();

    // disable scan on next loop
    allowScan = false;

    // Retrieve a Scanner and set the callback we want to use to be informed when we
    // have detected a new device.  Specify that we want active scanning and start the
    // scan to run for 5 seconds.

    BLEScan *pBLEScan = BLEDevice::getScan();
    BLEDevice::setSecurityPasskey(BLE_PASSKEY);
    // NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
    // NimBLEDevice::setSecurityAuth(BLE_SM_PAIR_AUTHREQ_BOND | BLE_SM_PAIR_AUTHREQ_MITM | BLE_SM_PAIR_AUTHREQ_SC);
    //  BLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);
    scanCallbacks.init();
    pBLEScan->setScanCallbacks(&scanCallbacks, false);

    /** Set scan interval (how often) and window (how long) in milliseconds */
    pBLEScan->setInterval(100);
    pBLEScan->setWindow(100);

    /**
     * Active scan will gather scan response data from advertisers
     *  but will use more energy from both devices
     */
    pBLEScan->setActiveScan(true);

    /** Start scanning for advertisers */
    bool started = pBLEScan->start(5 * 1000);
    if (started == false)
    {
        // error is:
        // Unable to scan - connection in progress.
        scanError = true;
    }
}
#define ESP_GATT_MAX_MTU_SIZE 517
void ble_setup()
{
    log_i("Starting Arduino BLE Client application...");
    BLEDevice::init("OASMan_Controller");
    NimBLEDevice::setMTU(ESP_GATT_MAX_MTU_SIZE); // default is 255 if not set here!!

    disconnect(false); // sets up variables to get it ready to go

    showDialog("Searching for manifold...", lv_color_hex(0xFFFF00), 30000);
}


void ble_loop()
{

    connectionErrorInfoString = nullptr;
    static unsigned int previousValveInt = 0;

    // if we are connected but the client is not connected, then disconnect
    if (connected && pClient != nullptr && !pClient->isConnected())
    {
        disconnect();
        showDialog("Manifold disconnected!", lv_color_hex(0xFF0000), 30000);
    }

    // If we are connected to a peer BLE Server, update the characteristic each time we are reached
    // with the current time since boot.
    if (connected)
    {

        // A passkey change: wait for the re-auth (WAITING) reply, then send UPDATEKEY once.
        const uint32_t pendingKey = pendingPasskeyChange.load();
        if (pendingKey != 0)
        {
            if (authenticationResult == AuthResult::AUTHRESULT_SUCCESS)
            {
                pendingPasskeyChange = 0;
                AuthPacket keyPkt(pendingKey, AuthResult::AUTHRESULT_UPDATEKEY);
                if (pRemoteChar_Rest->writeValue(keyPkt.tx(), BTOAS_PACKET_SIZE, true))
                {
                    setblePasskey(pendingKey);
                    showDialog("Passkey changed", lv_color_hex(0x22bb33));
                }
                else
                {
                    showDialog("Passkey not changed", lv_color_hex(0xFF0000));
                }
            }
            else if (authenticationResult == AuthResult::AUTHRESULT_FAIL ||
                     (uint32_t)(millis() - pendingPasskeySetAt.load()) > 3000u)
            {
                pendingPasskeyChange = 0;
                // A failed re-auth costs the manifold's privileges (status stops); restoring SUCCESS
                // lets the 5 s status timeout disconnect and reconnect with the old key.
                authenticationResult = AuthResult::AUTHRESULT_SUCCESS;
                showDialog("Passkey not changed", lv_color_hex(0xFF0000));
            }
        }

        BTOasPacket packet;
        bool hasPacketToSend = getBTRestPacketToSend(&packet);
        bool success = true;
        if (hasPacketToSend)
        {
#ifndef OFFICIAL_RELEASE
            if (packet.cmd != BTOasIdentifier::AUTHPACKET && packet.cmd != BTOasIdentifier::STARTWEB)
                packet.dump(); // serial dump of the full packet; dev-only, blocks the BLE task on UART
#endif
            success = pRemoteChar_Rest->writeValue(packet.tx(), BTOAS_PACKET_SIZE, true);
            log_i("Sent rest packet!");
            if (!success)
            {
                // Retry from the front so packet order is preserved.
                requeueRestPacketFront(&packet);
            }
        }

        unsigned int valveControlValue = getValveControlValue();
        if (previousValveInt != valveControlValue)
        {
            // Attempt independently of the REST write; retry until it succeeds.
            bool valveWrite = pRemoteChar_ValveControl->writeValue((uint8_t *)&valveControlValue, 4, true);
            if (valveWrite)
            {
                previousValveInt = valveControlValue;
                log_i("Sent valve packet!");
            }
            success = success && valveWrite;
        }

        if (!success)
        {
            showDialog("Error sending command!", lv_color_hex(0xFF0000), 3000);
        }

        // check for connection issue
        if (hasReceivedStatus && (int32_t)(millis() - timeoutMS) > 0)
        {
            disconnect();
            showDialog("BLE Connection Timed Out!", lv_color_hex(0xFF0000), 30000);
        }
    }
    else if (allowScan)
    {
        scan();
    }

    if (!oasmanClientsFound.empty())
    {
        // Short delay to let advertisement/stack settle after scan. Making sure that the pushed device has all the info we need to connect
        delay(100);

        connectionErrorInfoString = "Unspecified error, but manifold was found";
        const NimBLEAdvertisedDevice *advertisedDevice = oasmanClientsFound.top();
        oasmanClientsFound.pop();

        if (connected == false)
        {

            scanCallbacks.anyFound = true;
            log_i("Connecting to device! ");

            connected = connectToServer(advertisedDevice);
            Serial.printf("Connected to server?? %i", connected);
            if (connected)
            {
                offlineNoticeShown = false;
                NimBLEDevice::getScan()->stop();
                clearOasmanClientsFound();
                showDialog("Connected to manifold", lv_color_hex(0x22bb33));
                onBLEConnectionCompleted();
                doDisconnect = false;
            }
        }
    }

    if (connected == false && !NimBLEDevice::getScan()->isScanning() && oasmanClientsFound.empty())
    {
        log_i("disconnecting and rescanning");
        // failed to connect, do disconnect procedure
        disconnect();

        if (scanCallbacks.anyFound == false)
        {
            if (!offlineNoticeShown)
            {
                offlineNoticeShown = true;
                if (scanError)
                {
                    showDialog("Scan error please reboot controller", lv_color_hex(0xFF0000), 3000);
                }
                else
                {
                    showDialog("No manifold found!", lv_color_hex(0xFF0000), 30000);
                }
            }
        } else {
            // error was somewhere in the connect function, since it found a device but it errored out. Show the connection error
            if (connectionErrorInfoString != nullptr) {
                #ifndef OFFICIAL_RELEASE
                showDialog(connectionErrorInfoString, lv_color_hex(0xFF0000), 30000);
                #endif
            }
        }
    }
    else
    {

        // log_i("Not finished scanning: connected: %i scanning: %i size: %i", connected, NimBLEDevice::getScan()->isScanning(), oasmanClientsFound.size());
    }

    // moving the disconnect from the other thread callback into here as it seems to cause issues
    if (doDisconnect)
    {
        disconnect();
    }
    doDisconnect = false;

    delay(10);
}