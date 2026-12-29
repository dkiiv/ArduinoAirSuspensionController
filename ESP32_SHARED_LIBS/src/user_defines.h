#ifndef user_defines_h
#define user_defines_h

#define SERIAL_BAUD_RATE 115200

#define BT_NAME "OASMan"

#define MAX_PRESSURE_SAFETY 200

// --- Sensorless levelling tunables ---
// Holds ride height without height sensors by inferring weight change from a sustained, stable
// per-corner pressure change while parked. Correction law: newTarget = 2*current - start.
// See sensorless levelling block in wheel.cpp.
#define SENSORLESS_LEVEL_THRESHOLD_PSI 5      // min sustained deviation from baseline before acting
#define SENSORLESS_LEVEL_PARKED_DWELL_MS 10000 // must be non-moving (parked) at least this long before acting
#define SENSORLESS_LEVEL_PRESSURE_STABLE_MS 5000 // pressure must also be stable at least this long before acting
#define SENSORLESS_LEVEL_STABILITY_BAND_PSI 1  // sample-to-sample wobble allowed while "stable"
#define SENSORLESS_LEVEL_STABILITY_BAND_LEVEL 2 // sample-to-sample wobble allowed while "stable" for height sensor mode
#define SENSORLESS_LEVEL_MAX_STEP_PSI 30      // clamp on a single correction step (caps 2x noise)
#define SENSORLESS_LEVEL_FAULT_LIMIT 3        // consecutive same-direction corrections -> auto-disable (leak/thermal)
#define SENSORLESS_LEVEL_BASELINE_SETTLE_MS 2000 // after all valves close, wait this long for pressure to settle, then snapshot it as the baseline

// maintain pressure tunables
#define MAINTAIN_PRESSURE_MIN_ACTIVATION_PSI 10 // the minimum pressure that maintain pressure will ever even try to go to 
#define MAINTAIN_PRESSURE_THRESHOLD_PSI 10 // how divergent the current pressure has to be (lower than the selected pressure) before it will try to air up
#define MAINTAIN_PRESSURE_MIN_ACTIVATION_LEVEL 1 // the minimum height that maintain level will ever even try to go to
#define MAINTAIN_PRESSURE_THRESHOLD_LEVEL 5 // how divergent the current height has to be (lower than the selected height) before it will try to air up


// Set this to true if you want to enable this feature. Requires compiling both the board and manifold.
// Will always be set to false in any official oasman release. Use at your own risk. OASMan is not responsible for damage caused by using this feature
#define ENABLE_AIR_OUT_ON_SHUTOFF false

// This is a feature that will run a routine to mo0ve your car around. It mostly confuses people but we want to be able to enable it in here in case somebody wants to use it in the future.
#define ENABLE_DETECT_PRESSURE_SENSORS_BUTTON false

// Addon to ENABLE_AIR_OUT_ON_SHUTOFF. Will change it so you have to trigger the neg input 2 times for about 300ms each within AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE_TIME
#define AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE false
#define AIR_OUT_ON_SHUTOFF_DOUBLE_LOCK_MODE_TIME 3 * 1000

// Offset-model AI (samples -> refit -> predict -> fade). See OASMan_ESP32/AI_TRAINING.md.
#define LEARN_SAVE_COUNT 300      // per-model on-disk sample capacity (was 500)
#define OFFSET_DEFAULT_PSI 5      // constant offset used before a model is trained: -5 air-up, +5 air-out
#define OFFSET_DEFAULT_LEVEL 2    // same, in height % (level mode reuses the same 4 models/files -- see AI_TRAINING.md)
#define OFFSET_FADE_MIN 25        // start fading the trained model in at this many samples (0% -> ...)
#define AI_LEARN_RATIO_NUM 150    // ...reaching 100% trained at this many samples (also the AIPercentage bar)
#define SAMPLE_DEDUP_PSI 1        // drop a sample within this many psi (flowing AND settled) of the previous stored one

// Closed-loop pressure control (see Wheel::goalRoutine / AI_TRAINING.md):
#define PRESSURE_DEADBAND_PSI 0          // target the exact psi (the fine-pulse phase makes 0 safe); was: 1
#define LEVEL_DEADBAND_PERCENTAGE 0      // ; was: 1. exact %, now that level mode has the fine-pulse phase too

// Settled-to-stable read (Wheel::waitForStableReading): block until the reading holds within the band for
// SETTLE_STABLE_MS (SETTLE_MAX_WAIT_MS backstop). Used for every true valve-closed reading.
#define SETTLE_STABLE_MS 100          // reading must hold steady this long to count as settled
#define SETTLE_STABLE_BAND_PSI 1      // max psi wobble allowed while "stable"
#define SETTLE_STABLE_BAND_LEVEL 1    // ; was: 2. must be tight or a "stable" read can wobble wider than the 0 deadband demands -> hunting
#define SETTLE_MAX_WAIT_MS 1500       // backstop: never block on a settle longer than this
#define OFFSET_SAMPLE_SETTLE_MS 250      // manual-capture air-up: wait after the valve closes before reading the settled bag
#define OFFSET_SAMPLE_SETTLE_DOWN_MS 500 // manual-capture air-out settles slower, so wait longer before the settled read

// Fine-pulse precision phase (Wheel::achieveFineGoal): near-goal bursts that hone in on the exact psi,
// shrinking on each goal crossing (anti-oscillation). On-car tuning knobs; design in AI_TRAINING.md.
#define FINE_PULSE_THRESHOLD_PSI 7    // switch coarse -> fine within this many psi of goal
#define FINE_PULSE_MS_PER_PSI 5       // initial burst length per psi of remaining error
#define FINE_PULSE_MIN_MS 5           // floor on the INITIAL burst size (the crossing-shrink can go below this)
#define FINE_PULSE_MAX_MS 100         // cap on the initial burst size
// Level-mode counterparts (height % instead of psi) -- level mode has no learned model, but it runs the
// same fine phase, which works purely off accurate valve-closed readings. The chassis moves slower per ms
// of valve than pressure does, hence the longer per-unit burst; all on-car tunable.
#define FINE_PULSE_THRESHOLD_LEVEL 5  // switch coarse -> fine within this many height % of goal
#define FINE_PULSE_MS_PER_LEVEL 5    // initial burst length per height % of remaining error
#define FINE_PULSE_MIN_MS_LEVEL 5     // floor on the INITIAL burst size
#define FINE_PULSE_MAX_MS_LEVEL 150   // cap on the initial burst size
#define FINE_PULSE_OVERSHOOT_SHRINK 0.5 // burst multiplier on each goal crossing (< 1 = damp; give up when burst < 1 ms)
#define FINE_PULSE_MAX_TRIES 8        // give up after this many bursts with the reading not moving (stuck: tank/bag exhausted)

// Final cross-corner re-check (end of Wheel::goalRoutine): synchronized re-read + re-correct rounds after
// all corners finish, fixing a done corner nudged by a later-finishing sibling. 0 disables. See AI_TRAINING.md.
#define FINAL_RECHECK_ROUNDS 4

/* This is the private passcode you need to access your system from the app. Set the same value in the app settings after launching the app. */
/* This is legacy bt, and ota but ota is only enabled when chosen so we can leave it as is */
#define PASSWORD "12345678"

// pass key is 6 digits, add zeros to the beginning of it to make it 6 in total
// For example, if your pass is 2027 please type 002027
// CAN-bridge/Tesla branch uses 202778 (matches origin/tesla); the upstream mobile app default is
// still 202777. Change this back to 202777 before an upstream PR (and rebuild DualCAN with the same).
#define BLE_PASSKEY 202778

/* turns on/off some test features for debug use. Best left false */
#define TEST_MODE false

/* Optional CAN bridge (ESP32-DualCAN) integration: vehicle signals over BLE, bridge-aware
   vehicle-on / in-use gating, and the height-hold controller. 0 disables the bridge role,
   bridge-aware vehicle-on/in-use gating, height-hold controller and deferred riseOnStart,
   restoring legacy maintain/sensorless/compressor/RF paths (shared safety fixes such as REST
   write-length validation, advertisement refresh and Wheel goal arbitration remain).
   1 = CAN bridge feature enabled (set this in the user settings file to opt in).
   This branch is the Tesla installation and ships with it enabled; upstream PR default is 0. */
#define ENABLE_CAN_BRIDGE 1

/* State-based drive screen (design C): three height keys (Low, Medium, High) and one action button
   that follows gear and speed: Park -> Air out (hold), Drive at a standstill -> Cheetah stance,
   Drive rolling -> Axle lift, over 45 mph / Reverse / Neutral -> nothing. Needs the CAN bridge
   vehicle status block and the manifold stance support. 0 = legacy Home/Presets/Settings screens. */
#define ENABLE_DRIVE_UI 1

/* Height-mode valve response guard (Wheel::goalRoutine): if a height-mode valve has been held
   open HEIGHT_VALVE_GUARD_MS and the height has not moved in the commanded direction by at least
   HEIGHT_VALVE_GUARD_MIN_DELTA % height, the valve is closed. A sensor fault is latched (blocking
   automatic height goals until the reading changes plausibly) only when the height moved the wrong
   way or bag pressure shows air actually flowed (>= HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA in the
   expected direction); no height change AND no pressure change is treated as no-flow (stop, no
   latch, no undo). A sensor-fault vent is undone with an equal air-up pulse. A fill starting at/below
   max(minRide, 10 %) may take HEIGHT_VALVE_GUARD_LIFT_MS of accumulated valve-open time to lift off.
   Set 0 to disable the guard latch/undo/trip paths (coarse, fine open-time, blind budget); the fine
   stall detector still stops after FINE_PULSE_MAX_TRIES unchanged reads. Tune on-car. */
#define HEIGHT_VALVE_GUARD_MS 500
#define HEIGHT_VALVE_GUARD_LIFT_MS 3000 // a fill starting at/below max(minRide,10%) may take this long to lift off
#define HEIGHT_VALVE_GUARD_MIN_DELTA 0.15f
#define HEIGHT_VALVE_GUARD_MIN_PRESSURE_DELTA 1.0f // psi moved in expected direction = air flowed despite no height response
#define HEIGHT_SENSOR_FAULT_CLEAR_DELTA 1.0f // height % reading change that clears a latched fault

/* LCD screen definitions */
#define SCREEN_ENABLED true
#define SCREEN_WIDTH 128    // OLED display width, in pixels
#define SCREEN_HEIGHT 64    // OLED display height, in pixels
#define OLED_RESET -1       // Reset pin # (or -1 if sharing Arduino reset pin)
/* Manifold OLED I2C address: on first boot this value is copied into NVS and used from save data on every boot after that. Changing this define in a later firmware build (or update) does not change an already-saved address. Erase flash (or clear manifold savedata) to seed again from this define. */
#define SCREEN_ADDRESS 0x3C ///< See datasheet for Address; 0x3D for 128x64, 0x3C for 128x32

/* By default the android app is set up for 4 profiles */
#define MAX_PROFILE_COUNT 5

/* If you are using one of those OEM 6 valve manifolds found in OEM air suspension systems. */
#define SIX_VALVE_MANIFOLD false

/* Only usable when SIX_VALVE_MANIFOLD is true: keep tank valve open whenever compressor is running, and block exhaust from opening while compressor runs. Enable this when the compressor is connected to the chamber (manifold) instead of to the tank. */
#define SIX_VALVE_MANIFOLD_OPEN_TANK_VALVE_WHEN_COMPRESSOR_IS_RUNNING false

/* These are the pin numbers used for our manifold solenoids */

#ifdef BOARD_VERSION_4_VALVE_PINOUT

/* On board v4 the orientation of the connector physically is the same, but the pins they were connected too were optimized for routing */
#define solenoidFrontDriverInPin     new InputType(18, OUTPUT)
#define solenoidFrontDriverOutPin    new InputType(17, OUTPUT)
#define solenoidRearDriverInPin      new InputType(19, OUTPUT)
#define solenoidRearDriverOutPin     new InputType(33, OUTPUT)
#define solenoidRearPassengerInPin   new InputType(23, OUTPUT)
#define solenoidRearPassengerOutPin  new InputType(25, OUTPUT)
#define solenoidFrontPassengerInPin  new InputType(27, OUTPUT)
#define solenoidFrontPassengerOutPin new InputType(26, OUTPUT)

#else

/* Default pin numbers before switch to 4 layer board. v2.X through v3.X */
#define solenoidFrontPassengerInPin new InputType(33, OUTPUT)
#define solenoidFrontPassengerOutPin new InputType(25, OUTPUT)
#define solenoidRearPassengerInPin new InputType(23, OUTPUT)
#define solenoidRearPassengerOutPin new InputType(19, OUTPUT)
#define solenoidFrontDriverInPin new InputType(26, OUTPUT)
#define solenoidFrontDriverOutPin new InputType(27, OUTPUT)
#define solenoidRearDriverInPin new InputType(18, OUTPUT)
#define solenoidRearDriverOutPin new InputType(17, OUTPUT)
#endif

/* Definitions for using a six valve manifold, only used when SIX_VALVE_MANIFOLD is true */
#define m6_solenoidFrontPassengerPin solenoidRearDriverInPin
#define m6_solenoidRearPassengerPin solenoidRearPassengerInPin
#define m6_solenoidFrontDriverPin solenoidRearDriverOutPin
#define m6_solenoidRearDriverPin solenoidFrontDriverInPin
#define m6_solenoidChamberTankPin solenoidFrontPassengerInPin
#define m6_solenoidChamberExhaustPin solenoidFrontPassengerOutPin
// unused in 6 valve manifold is solenoidRearPassengerOutPin and solenoidFrontDriverOutPin, which are the top 2 pins (the constant pin is still used on the 3 pin connector)
/*
Wiring for 6 valve manifold on the boards valve connector. This will be the same physical orientation on any board, whether it has the jst or microfit connector, all the same. Remember, USA spec (left hand drive) for driver/passenger designations.
                         ┌─────────┐
                         │   FL    │  (Front Left/Driver - RDO label on board)
                         ├─────────┤
                         │   FR    │  (Front Right/Passenger - RDI label on board)
                         ├─────────┤
                         │   RL    │  (Rear Left/Driver - FDI label on board)
┌─────────┐              ├─────────┤
│   +12   │              │   RR    │  (Rear Right/Passenger - RPI label on board)
├─────────┤              ├─────────┤
│   N/C   │              │  TANK   │  (Tank Valve - FPI label on board)
├─────────┤              ├─────────┤
│   N/C   │              │ EXHAUST │  (Exhaust Valve - FPO label on board)
└─────────┘              └─────────┘
*/

/* Pressure Sensor Inputs. Why are the ads pin nums in this specific order? Oh the world may never know */
#define pressureSensorInput2 new InputType(0, &ADS1115A)             // ADSA/0   pressureInputFrontDriver
#define pressureSensorInput3 new InputType(3, &ADS1115A)             // ADSA/3   pressureInputRearDriver
#define pressureSensorInput1 new InputType(2, &ADS1115A)             // ADSA/2   pressureInputRearPassenger
#define pressureSensorInput0 new InputType(1, &ADS1115A)             // ADSA/1   pressureInputFrontPassenger
#define pressureSensorInput4_directesp32 new InputType(32, INPUT)    // D32/A0, pressure sensor        Default: pressureInputTank
#define pressureSensorInput4_adsd1115d new InputType(0, &ADS1115D)   // ADSD/0, tank pressure sensor on 4.2 boards   Default: pressureInputTank

/* Compressor/tank */
#define compressorRelayPin new InputType(13, OUTPUT) // D13, solenoid

/* Auxillary Output */
#define auxillaryOutputPin new InputType(14, OUTPUT) // D14, auxillary output

/* Accessory Wire */
#define outputKeepAlivePin new InputType(12, OUTPUT) // D12, output high while accessory input is low to keep input on. Should always output high while accessory is on. Output low when accessory is low to turn off system.
#define accessoryInput new InputType(35, INPUT)      // D35 because it's adc1 input only //D14, digital in high or low. 0 = acc on, 1 = acc off (it's on a pullup resistor)
#define SYSTEM_SHUTOFF_TIME_M 15                     // 15 minutes
#define BOARD_ALWAYS_ON_ACC_UNUSED_USE_BT_CONN_AS_VEHICLE_ON true     // if true, bluetooth connectivity will be used to determine if the vehicle is on or off.
                                                     // if false, the accessory wire will be used instead

/* E Brake Wire */
#define ebrakeInput new InputType(34, INPUT)

/* RF Communication */
#define rfInputA new InputType(3, &ADS1115C) // ADSC/0
#define rfInputB new InputType(2, &ADS1115C) // ADSC/1
#define rfInputC new InputType(1, &ADS1115C) // ADSC/2
#define rfInputD new InputType(0, &ADS1115C) // ADSC/3
#define rfProgramPin new InputType(15, OUTPUT) // ADSC/4


// These will not be exact depending on how accurate your pressure sensors are.
// For example: Mine will read 220psi when the actual pressure is 180psi
#define COMPRESSOR_ON_BELOW_PSI 140
#define COMPRESSOR_MAX_PSI 180

// Seconds the compressor stays held off after the board powers up / accessory power arrives,
// so it isn't loading the electrical system while the engine is cranking.
#define COMPRESSOR_CRANK_OFFSET_S 3

/* Level sensor pins */
#define levelInputFrontPassenger new InputType(0, &ADS1115B) // ADSB/0
#define levelInputRearPassenger new InputType(3, &ADS1115B)  // ADSB/3
#define levelInputFrontDriver new InputType(2, &ADS1115B)    // ADSB/2
#define levelInputRearDriver new InputType(1, &ADS1115B)     // ADSB/1

/* ADS1115 I2C Addresses */
#define ADS_A_ADDRESS 0x48 // 0x48 is address pin to low
#define ADS_B_ADDRESS 0x49 // 0x49 is address pin to high
#define ADS_C_ADDRESS 0x4A // 0x4A is address pin to SDA
#define ADS_D_ADDRESS 0x4B // 0x4B is address pin to SCL

/* Disable the hang if ads A and B fails to load */
#define ADS_MOCK_BYPASS true

/* For testing purposes: mock tank pressure to 200psi */
#define TANK_PRESSURE_MOCK true

/* Values for pressure calculations */
#define pressuretransducerRunningVoltage 5.0f                                                                                                    // most pressure sensors run on 5v
#define pressuretransducerVoltageZeroPSI 0.5f                                                                                                    // most say 0.5v but may differ  (I was reading 0.295f for 0psi on base esp32) (on multimeter tested and readings were consistent with 0.5v... .501, .503, .499, .502)
#define pressuretransducerVoltageMaxPSI 4.5f                                                                                                     // most say 4.5v but may differ
#define pressuretransducermaxPSI 232                                                                                                             // psi value of transducer being used. (1.6MPA = 232PSI)
#define microcontrollerMaxAnalogReading 4095                                                                                                     // esp32 built in adc goes to 4095
#define pressureZeroAnalogValue (float)((pressuretransducerVoltageZeroPSI / pressuretransducerRunningVoltage) * microcontrollerMaxAnalogReading) // analog reading of pressure transducer at 0psi.
#define pressureMaxAnalogValue (float)((pressuretransducerVoltageMaxPSI / pressuretransducerRunningVoltage) * microcontrollerMaxAnalogReading)   // analog reading of pressure transducer at max psi.

/* The amount of time the pressure routine will try to reach the goal pressure before 'giving up' (usually due to lower pressure in tank or something) Default is 15 seconds. */
#define ROUTINE_TIMEOUT_MS 15 * 1000

#define AIR_OUT_AFTER_SHUTDOWN_MS 5000

// LED Configuration
#define LED_PIN     16
#define LED_NUM    6        // Change this if you add more LEDs
#define LED_TYPE    SK6812
#define LED_COLOR_ORDER GRB

/* DO NOT CHANGE ANY PAST THIS LINE */
#define WHEEL_FRONT_PASSENGER 0
#define WHEEL_REAR_PASSENGER 1
#define WHEEL_FRONT_DRIVER 2
#define WHEEL_REAR_DRIVER 3
#define _TANK_INDEX 4

#define RIDE_HEIGHT_PRESET_NUMBER 2

enum SOLENOID_INDEX
{
    FRONT_PASSENGER_IN,
    FRONT_PASSENGER_OUT,
    REAR_PASSENGER_IN,
    REAR_PASSENGER_OUT,
    FRONT_DRIVER_IN,
    FRONT_DRIVER_OUT,
    REAR_DRIVER_IN,
    REAR_DRIVER_OUT
};
enum SOLENOID_AI_INDEX
{
    AI_MODEL_UP_FRONT,
    AI_MODEL_UP_REAR,
    AI_MODEL_DOWN_FRONT,
    AI_MODEL_DOWN_REAR,
    AI_MODEL_UNDEFINED
};
#define SOLENOID_COUNT 8

#define STRINGIFY(x) #x
#define EVALUATE_AND_STRINGIFY(x) STRINGIFY(x)

/* Wireless controller: minimum screen-dim timeout (milliseconds) */
#define MIN_SCREEN_DIM_TIME_MS 5000

// platformio.ini toggleables

#if defined(OFFICIAL_RELEASE)
#define ADS_MOCK_BYPASS false
#define TANK_PRESSURE_MOCK false
#endif

#endif

/*
Note: if you want to test esp32 without being on the assembled pcb turn these values:
ADS_MOCK_BYPASS true
TANK_PRESSURE_MOCK true
SCREEN_ENABLED false

For prod use you should turn any mock or test features off
 */
