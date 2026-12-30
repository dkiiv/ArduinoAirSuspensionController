#ifndef airSuspensionUtil_h
#define airSuspensionUtil_h

#include <user_defines.h>
#include "components/manifold.h"
#include "components/compressor.h"
#include "components/wheel.h"
#include "components/AuxillaryOutput.h"
#include "manifoldSaveData.h"
#include "sampleReading.tcc"
#include "components/rf_receiver.h"
#include <FastLED.h>

extern InputType *pressureInputs[5];
extern Manifold *manifold;
extern Compressor *compressor;
extern AuxillaryOutput *auxillaryOutput;
extern Wheel *wheel[4];
extern RfReceiver *rfReceiver;
extern bool forceShutoff;

extern Adafruit_ADS1115 ADS1115A;
extern Adafruit_ADS1115 ADS1115B;
extern Adafruit_ADS1115 ADS1115C;
extern Adafruit_ADS1115 ADS1115D;

Manifold *getManifold();
Compressor *getCompressor();
AuxillaryOutput *getAuxillaryOutput();
Wheel *getWheel(int i);
void initializeADS();
void setupManifold();
bool isAnyWheelActive();
void loadProfileAirUp(int profileIndex);
// Automatic (cancellable, non-preempting) preset load used by deferred rise-on-start. Returns false
// when an active wheel routine delayed it (caller keeps the request pending and retries).
bool loadProfileAirUpAuto(int profileIndex);
void accessoryWireSetup();
void accessoryWireLoop();
void ebrakeWireSetup();
void ebrakeWireLoop();
bool isEBrakeOn();
void notifyKeepAlive();
bool isVehicleOn();
// Vehicle ON for automatic air-up / hold decisions: phone app connected OR gear not P OR speed > 0
// (CAN bridge), or the accessory wire on ACC builds. Never the CAN-bridge awake flag alone.
bool isVehicleInUse();
// Profile index of the last loadProfileAirUp() call (the active height/pressure preset).
byte getActiveProfileIndex();
// Replace active profile 0 (air out / baseProfile 0) with the ride preset under the preset lock.
void switchActiveProfileOffAirOut();
// Deferred cold-boot "rise on start" preset load (runs once vehicle-in-use is stable and healthy).
void requestRiseOnStart();
bool isParkedForRemote();
void riseOnStartLoop();
bool isVehicleParked(bool dontTrustEBrakeAlone = false, bool requireBothAccAndEbrake_or_GPS = false);
bool isKeepAliveTimerExpired();
namespace PressureSensorCalibration
{
    void learnPressureSensorsRoutine();
}

void setupLEDs();
extern int getBLEConnectedClientCount();                       // defined in ble.h
#endif
