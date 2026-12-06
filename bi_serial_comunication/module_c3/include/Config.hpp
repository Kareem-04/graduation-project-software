/**
 * @file   Config.hpp
 * @brief  Every build-time setting of the bicopter in one place.
 *
 * Only the sketch (src/bi_copter_firmware.ino) includes this file. It copies these values into
 * the config structs of each library, so the libraries in lib/ stay independent of this project.
 *
 * Body frame used everywhere (right handed, FLU):
 *   +X forward (nose)   -> ROLL  axis  -> corrected by differential THRUST (ESCs)
 *   +Y left             -> PITCH axis  -> corrected by tilting BOTH servos together
 *   +Z up               -> YAW   axis  -> corrected by tilting the servos in OPPOSITE directions
 *   +roll = right side down, +pitch = nose down, +yaw = nose turns left
 */
#pragma once

#include <cstdint>
#include "Mpu6050.hpp"
#include "Pid.hpp"

// The tables below are aligned by hand, keep clang-format away from them.
// clang-format off
namespace cfg
{
// ============================================================================
//  Per-unit hardware: one block per bicopter module of the SAAR chain
// ============================================================================
// The build selects the unit with -DBICOPTER_UNIT=n and the board (pin block) with -DBICOPTER_HW=n, which defaults to
// the unit number (see platformio.ini: env supermini = unit 1 on a C3 SuperMini, supermini2 = unit 2 on a C3
// SuperMini, devkit2 = unit 2 on an ESP32 DevKit). The unit number is the module's number on the CAN bus (chain mode)
// and its WiFi name; the board block below holds the pins, LED and sensor mounting. Everything below these blocks
// (gains, filters, limits, failsafe) is shared by all units.
// All units share one CAN bus with the receiver bridge (master).
#ifndef BICOPTER_UNIT
#define BICOPTER_UNIT 2
#endif
#ifndef BICOPTER_HW
#define BICOPTER_HW BICOPTER_UNIT
#endif
#define BICOPTER_STRINGIFY2(x) #x
#define BICOPTER_STRINGIFY(x)  BICOPTER_STRINGIFY2(x)

// How the sensor is mounted. body_axis[i] = sign[i] * sensor_axis[from[i]]  (0=X, 1=Y, 2=Z)
// Body frame: X to the nose, Y to the LEFT motor, Z up. Find it with the tilt test (right side down must read
// +roll, nose down +pitch). Common mountings, chip on top:
//   X arrow to the NOSE,        Y arrow to the LEFT motor    {{0, 1, 2}, {+1, +1, +1}}
//   X arrow to the TAIL,        Y arrow to the RIGHT motor   {{0, 1, 2}, {-1, -1, +1}}
//   X arrow to the RIGHT motor, Y arrow to the NOSE          {{1, 0, 2}, {+1, -1, +1}}
//   X arrow to the LEFT motor,  Y arrow to the TAIL          {{1, 0, 2}, {-1, +1, +1}}
// The map must be a proper rotation (no mirror), this is checked at compile time.

// Status LED kinds (LED_TYPE in each block)
enum class LedType : uint8_t
{
  NONE,         // no status LED, PIN_LED is not used
  ACTIVE_HIGH,  // plain LED, lit when the pin is high
  ACTIVE_LOW,   // plain LED between 3V3 and the pin, lit when the pin is low
  RGB,          // WS2812 RGB LED
};

#if BICOPTER_HW == 1
// ---- Board 1: ESP32-C3 SuperMini (single core RISC-V, 160 MHz, 4 MB flash in the chip, native USB) ------------
// Units 1 (front) and 2 (rear) of the chain, both wired the same (checked 5 Dec 2026). Board pins: GPIO0-10,
// 20 (marked RX) and 21 (marked TX). GPIO2, 8 and 9 are boot strapping pins (9 is the BOOT button, low at reset =
// upload mode): the right ESC on GPIO2 only takes pulses, it does not pull the pin at reset.
#define BICOPTER_HW_NAME "ESP32-C3 SuperMini"
// The C3's usual I2C pins. Both are strapping pins; the sensor's I2C pull-ups keep them high at reset.
inline constexpr uint8_t PIN_IMU_SDA     = 8;
inline constexpr uint8_t PIN_IMU_SCL     = 9;

// Left = left side looking from the rear to the nose (the +Y motor)
inline constexpr uint8_t PIN_SERVO_LEFT  = 5;
inline constexpr uint8_t PIN_SERVO_RIGHT = 1;
inline constexpr uint8_t PIN_ESC_LEFT    = 6;
inline constexpr uint8_t PIN_ESC_RIGHT   = 2;

// CAN bus to the bridge (master) and the other modules, MCP2551 transceiver (common/CanBus, common/RcLink):
//   C3 GPIO21 (marked TX)  ->  MCP2551 TXD
//   C3 GPIO20 (marked RX)  <-  MCP2551 RXD through a 10k/20k divider (RXD is a 5 V output)
// GPIO21 also carries the boot ROM's messages for a few ms after a reset: the other nodes count some bus errors then
// and carry on. The console is the C3's own USB port, not UART0, so both pins are free for CAN.
inline constexpr int8_t  PIN_CAN_TX      = 21;
inline constexpr int8_t  PIN_CAN_RX      = 20;

// Arming LED on GPIO10 (added 5 Dec 2026 on both C3s; LED + resistor from GPIO10 to GND, lit when high):
// solid = ARMED, slow blink = disarmed, fast blink = failsafe, very fast = fault / gyro calibration.
// (The on-board blue LED is on GPIO8, the I2C data line, so it cannot be used.)
inline constexpr uint8_t PIN_LED         = 10;
inline constexpr LedType LED_TYPE        = LedType::ACTIVE_HIGH;

// Measured with the tilt test on unit 1 (on the S3 board it had before): the sensor is turned 90 deg, X arrow to the
// RIGHT motor, Y arrow to the NOSE. Assumed the same on unit 2's C3 (built the same way): check it with the tilt
// test (right side down = +roll, nose down = +pitch) and give unit 2 its own map here if it differs.
inline constexpr ImuAxisMap IMU_AXIS_MAP = {{1, 0, 2}, {+1, -1, +1}};

#elif BICOPTER_HW == 2
// ---- Board 2: ESP32 DevKit (ESP32-WROOM-32, USB through an FTDI/CP2102/CH340 chip on UART0) --------------------
// Pins as wired. GPIO6-11 are the flash, so the SuperMini pin numbers could not be reused; 21/22 are the usual I2C pins.
#define BICOPTER_HW_NAME "ESP32 DevKit"
inline constexpr uint8_t PIN_IMU_SDA     = 21;
inline constexpr uint8_t PIN_IMU_SCL     = 22;

inline constexpr uint8_t PIN_SERVO_LEFT  = 16;
inline constexpr uint8_t PIN_SERVO_RIGHT = 17;
inline constexpr uint8_t PIN_ESC_LEFT    = 19;
inline constexpr uint8_t PIN_ESC_RIGHT   = 18;

// CAN bus to the bridge (master) and the other modules, MCP2551 transceiver (same wiring as the bridge):
//   GPIO25 -> MCP2551 TXD,   GPIO26 <- MCP2551 RXD through a 10k/20k divider
// The USB console (GPIO1/3) is no longer shared with a link: typed commands and uploads work with the bus connected.
inline constexpr int8_t  PIN_CAN_TX      = 25;
inline constexpr int8_t  PIN_CAN_RX      = 26;

inline constexpr uint8_t PIN_LED         = 2;    // blue on-board LED of most DevKits
inline constexpr LedType LED_TYPE        = LedType::ACTIVE_HIGH;

// Measured (tilt test): turned 90 deg like unit 1, X arrow to the RIGHT motor, Y arrow to the NOSE.
// Right side down read as +25 deg sensor "pitch", nose down as -36 deg sensor "roll".
inline constexpr ImuAxisMap IMU_AXIS_MAP = {{1, 0, 2}, {+1, -1, +1}};

#else
#error "BICOPTER_HW has no board block in Config.hpp - add one (copy board 2 and change the pins)"
#endif

// ---- Unit: name, WiFi tuning network (every unit its own name; a different channel keeps them apart) ----------
inline constexpr char UNIT_NAME[] = "unit " BICOPTER_STRINGIFY(BICOPTER_UNIT) " - " BICOPTER_HW_NAME;
#if BICOPTER_UNIT == 1
inline constexpr char    WIFI_AP_SSID[]  = "BiCopter-1";
inline constexpr uint8_t WIFI_AP_CHANNEL = 6;
#elif BICOPTER_UNIT == 2
inline constexpr char    WIFI_AP_SSID[]  = "BiCopter-2";
inline constexpr uint8_t WIFI_AP_CHANNEL = 11;
#else
#error "BICOPTER_UNIT has no WiFi name in Config.hpp - add one"
#endif
static_assert((BICOPTER_UNIT >= 1) && (BICOPTER_UNIT <= 15), "unit numbers 1..15 (CAN IDs of the chain)");

static_assert(isProperRotation(IMU_AXIS_MAP), "IMU_AXIS_MAP is a mirror image - flip the sign of one axis");

// Each GPIO does one job only (catches a pin typed twice when a unit is re-wired). -1 = not used.
constexpr bool pinsAreDistinct()
{
  constexpr int PIN_COUNT = 9;
  const int     pins[PIN_COUNT] = {PIN_IMU_SDA,  PIN_IMU_SCL,   PIN_SERVO_LEFT, PIN_SERVO_RIGHT,
                                   PIN_ESC_LEFT, PIN_ESC_RIGHT, PIN_CAN_TX,     PIN_CAN_RX,
                                   (LED_TYPE == LedType::NONE) ? -1 : PIN_LED};
  for (int i = 0; i < PIN_COUNT; i++)
  {
    for (int j = i + 1; j < PIN_COUNT; j++)
    {
      if ((pins[i] >= 0) && (pins[i] == pins[j]))
      {
        return false;
      }
    }
  }
  return true;
}
static_assert(pinsAreDistinct(), "two functions share one GPIO in this unit's pin block");

// ============================================================================
//  Loop timing
// ============================================================================
inline constexpr uint32_t LOOP_HZ        = 500;  // PID loop rate. MPU6050 delivers 1 kHz, I2C read takes ~0.4 ms
inline constexpr uint32_t LOOP_PERIOD_US = 1000000UL / LOOP_HZ;
inline constexpr uint32_t WATCHDOG_MS    = 300;  // Board resets (outputs go low) if the loop stalls this long

// ============================================================================
//  IMU - MPU6050
// ============================================================================
inline constexpr uint8_t  IMU_I2C_ADDRESS = 0x68;   // AD0 low. 0x69 if AD0 is tied high
inline constexpr uint32_t IMU_I2C_HZ      = 400000;
inline constexpr uint8_t  IMU_DLPF_CFG    = 3;      // 0=260Hz 1=184 2=94 3=44 4=21 5=10 6=5. 3 rejects most prop vibration

// The sensor mounting (IMU_AXIS_MAP) is set per unit at the top of this file.

inline constexpr uint16_t GYRO_CAL_SAMPLES    = 1000;  // ~1 s at boot, keep the model still
inline constexpr float    GYRO_CAL_MAX_MOTION = 4.0f;  // deg/s peak-to-peak allowed during calibration

// Attitude filter: how fast the accelerometer pulls the gyro angle back to level
// Slow on purpose: on a bicopter the accelerometer sees the thrust direction, which tilts with the servos.
// Trusting it fast (0.8 s) let every servo movement shift the level estimate and the model rocked and drifted.
// The gyro holds the angle in between; its zero is re-learned every time the model sits still disarmed.
inline constexpr float ATTITUDE_ACCEL_TAU_S = 3.0f;
inline constexpr float ATTITUDE_ACCEL_MIN_G = 0.80f;   // accel trust fades from full at 1 g to none at these limits
inline constexpr float ATTITUDE_ACCEL_MAX_G = 1.20f;
// Mahony integral term: learns the gyro zero error in flight. With the slow 3 s correction above, a 0.5 deg/s
// gyro error alone would otherwise leave the angle 1.5 deg off. 0 switches the integral term off.
inline constexpr float ATTITUDE_BIAS_TAU_S    = 15.0f;
inline constexpr float ATTITUDE_BIAS_LIMIT_DPS = 5.0f;
// Second order low pass on the accelerometer before it is fused (prop vibration). The gyro path is not delayed.
inline constexpr float ATTITUDE_ACCEL_LPF_HZ  = 10.0f;

// ============================================================================
//  Radio - FlySky FS-i6 + FS-iA6/iA6B, 4 channels PWM, measured by the ESP32-WROOM-32U and sent over CAN
// ============================================================================
// Channel numbers are 0 based. FS-i6 Mode 2 default: CH1 roll(aileron), CH2 pitch(elevator), CH3 throttle, CH4 yaw(rudder)
inline constexpr uint8_t RC_CH_ROLL     = 0;
inline constexpr uint8_t RC_CH_PITCH    = 1;
inline constexpr uint8_t RC_CH_THROTTLE = 2;
inline constexpr uint8_t RC_CH_YAW      = 3;

// Stick direction. After reversing: roll stick RIGHT, pitch stick FORWARD and yaw stick RIGHT must give
// positive values. Check with the 'r' console command and flip what is wrong.
inline constexpr bool RC_REVERSE_ROLL  = false;
inline constexpr bool RC_REVERSE_PITCH = false;
inline constexpr bool RC_REVERSE_YAW   = false;

// No valid CAN frame from the bridge for this long = signal lost. Frames come every 10 ms, so 100 ms = 10 missed.
inline constexpr uint32_t RC_TIMEOUT_US        = 100000;
inline constexpr uint16_t RC_STICK_MIN_US      = 1000;
inline constexpr uint16_t RC_STICK_MAX_US      = 2000;
inline constexpr uint16_t RC_DEADBAND_US       = 6;      // roll/pitch, around the stick centre
// Yaw shares the left stick with throttle (Mode 2): pushing throttle up nudges yaw by 20-40 us, which the
// yaw I term would integrate into a slowly growing servo difference. A larger yaw deadband ignores it.
// Measured on this FS-i6: the yaw stick rests anywhere from 1465 to 1500 us, and full throttle pulls yaw up by
// another 35-50 us. 75 us around a fixed 1500 us centre covers both.
inline constexpr uint16_t RC_YAW_DEADBAND_US   = 75;
// true:  after boot, each stick's resting position (within +-100 us of 1500) is learned ONCE and then locked.
//        Removes a transmitter trim/subtrim offset that would otherwise command a constant yaw/pitch/roll,
//        while trims changed later (in flight) still work.
// false: centre is fixed at 1500 us.
inline constexpr bool     RC_LEARN_CENTRES     = true;
inline constexpr bool     RC_LEARN_YAW_CENTRE  = false;  // yaw keeps 1500 us (see RC_YAW_DEADBAND_US)
inline constexpr uint16_t RC_THROTTLE_LOW_US   = 1100;   // below this the throttle counts as "low"
inline constexpr uint16_t RC_THROTTLE_MAX_US   = 1950;   // full throttle
// The FS-iA6 keeps sending the LAST pulses when the radio link drops, unless a failsafe is set on the
// transmitter. Set the FS-i6 throttle failsafe below normal minimum (docs/SETUP_AND_TUNING.md) and the firmware
// treats a throttle pulse below this value as "signal lost".
inline constexpr uint16_t RC_FAILSAFE_THROTTLE_US = 975;

// Stick gestures (only 4 channels, so no arm switch). All need throttle LOW.
inline constexpr uint16_t RC_YAW_ARM_US        = 1800;   // yaw RIGHT (over 1800 us) held -> ARM
inline constexpr uint16_t RC_YAW_DISARM_US     = 1150;   // yaw fully LEFT  held -> DISARM
inline constexpr uint16_t RC_PITCH_GESTURE_US  = 350;    // pitch more than this from centre (disarmed) -> level calibration
inline constexpr uint32_t ARM_HOLD_MS          = 1000;
inline constexpr uint32_t LEVEL_CAL_HOLD_MS    = 3000;

// ============================================================================
//  Outputs
// ============================================================================
// 100 Hz: a new position every 10 ms instead of 20 ms, and the servo pushes twice as often, so it reacts
// faster. Most MG996R (including clones) take it. If a servo gets hot to the touch after a minute, buzzes or
// jitters at rest, go back to 50. Fast digital servos (0.06-0.10 s/60 deg) can run 200-333 Hz.
inline constexpr uint32_t SERVO_HZ             = 100;
inline constexpr uint16_t SERVO_CENTER_US      = 1500;
inline constexpr uint16_t SERVO_TRAVEL_US      = 400;    // +-400 us around centre = full tilt command (~+-40 deg on MG996R)
inline constexpr uint16_t SERVO_MIN_US         = 1000;   // hard limits, protect the tilt mechanism
inline constexpr uint16_t SERVO_MAX_US         = 2000;
// Set so that a POSITIVE tilt command tilts that motor FORWARD. Mirrored servos usually need one reversed.
inline constexpr bool     SERVO_LEFT_REVERSED  = false;
inline constexpr bool     SERVO_RIGHT_REVERSED = true;

// Standard PWM ESCs (BLHeli_S / BLHeli_32 / SimonK) accept 400 Hz. Use 50 for old or unknown ESCs.
inline constexpr uint32_t ESC_HZ               = 400;
inline constexpr uint16_t ESC_OFF_US           = 1000;   // disarmed
inline constexpr uint16_t ESC_IDLE_US          = 1100;   // armed with throttle low, motors spin slowly
inline constexpr uint16_t ESC_MAX_US           = 1950;
// Thrust linearisation (ArduPilot MOT_THST_EXPO). 0 = off. With 0.65 the throttle stick is thrust, so the
// hover point moves lower on the stick (roughly 60 % before -> 45 % now).
inline constexpr float    ESC_THRUST_EXPO      = 0.65f;

// ============================================================================
//  Flight control (self-levelling "angle" mode, cascaded angle -> rate PID)
// ============================================================================
inline constexpr float MAX_ANGLE_DEG       = 25.0f;   // full stick roll/pitch angle
inline constexpr float MAX_YAW_RATE_DPS    = 120.0f;  // full stick yaw rate

// Outer loop: angle error (deg) * P = rate demand (deg/s)
inline constexpr float ANGLE_P_ROLL        = 3.0f;
inline constexpr float ANGLE_P_PITCH       = 3.0f;
inline constexpr float MAX_RATE_ROLL_DPS   = 150.0f;
inline constexpr float MAX_RATE_PITCH_DPS  = 90.0f;   // servos are slow, do not ask for more
// Square-root angle controller (ArduPilot ATC_ACCEL_R_MAX / ATC_ACCEL_P_MAX), deg/s^2. 0 = plain angle P.
// Full angle P within a few degrees of level, softer beyond so a big tilt does not slam the servos.
inline constexpr float ANGLE_ACCEL_MAX_ROLL  = 720.0f;  // motors are fast
inline constexpr float ANGLE_ACCEL_MAX_PITCH = 0.0f;    // plain angle P on pitch, like the simple MG996R builds that fly well
// Heading hold: with the yaw stick centred the nose is held pointing where it was (deg error * P = deg/s).
// Stops the slow yaw creep that a rate-only yaw loop allows. 0 = off (yaw rate mode only).
inline constexpr float HEADING_HOLD_P      = 0.8f;

// Inner loop: rate error (deg/s) -> normalised output (-1..1)
// Pitch I limit 0.50: in a logged throttle sweep this model needed ~0.3-0.45 of steady pitch command (motors
// ~10-15 deg forward) from 30 % throttle up. With the old 0.25 limit the I term saturated and the model hung
// 20-25 deg nose-up and backed away.
// The last column is the slew limit of P+D (ArduPilot SMAX), output units per second (1.0 = 35 deg of servo):
// 2.5/s = ~90 deg/s of servo. Faster P+D swings (an oscillation the MG996R cannot follow) get P and D scaled
// down automatically, so P can be set for a firm response without the servo limit-cycling. 0 = off.
// P, I, D, the angle P values and HEADING_HOLD_P are the gains tuned on the web page and saved on units 1 and 2
// (boot log, 26 Nov 2026), so a board without saved gains (a new or replaced flight controller) starts with them.
//                                   P         I        D         I limit  out limit  D filter Hz  slew max
inline constexpr PidGains PID_ROLL  = {0.00096f, 0.0018f, 0.00002f, 0.15f,   0.35f,     30.0f,       0.0f};  // motors
// Slew max raised 2.5 -> 8.0 per second (~280 deg/s of servo). The MG996R moves ~350-430 deg/s; at 2.5 the
// limiter cut P to a fraction whenever a fast correction was needed, so the servos reached the set point late
// and the model fell over while still "balancing". 8.0 only steps in for a real servo limit cycle.
// Out limit 1.0 = the full +-40 deg of servo travel (was 0.70 of 350 us = +-24 deg, too little to catch a fall).
// Simple baseline (slew limiter off, last column 0): working MG996R bicopters run a plain PID with a small I.
inline constexpr PidGains PID_PITCH = {0.0030f,  0.0015f, 0.0f,     0.50f,   1.00f,     30.0f,       0.0f};  // servos together
inline constexpr PidGains PID_YAW   = {0.00215f, 0.0012f, 0.0f,     0.30f,   1.00f,     30.0f,       0.0f};  // servos opposite

// Filters. MG996R servos cannot follow anything above ~10 Hz; feeding them gyro noise / motor vibration
// makes them buzz in their gear backlash. Roll is driven by the fast motors so it keeps a higher cutoff.
inline constexpr float GYRO_LPF_ROLL_HZ    = 80.0f;
inline constexpr float GYRO_LPF_PITCH_HZ   = 40.0f;   // was 25: less delay in the pitch loop
inline constexpr float GYRO_LPF_YAW_HZ     = 25.0f;
// Was 10 Hz: that filter alone delayed a 3 Hz wobble by ~17 deg and made the pitch loop swing at any useful P.
// Phase lead on the pitch/yaw servo commands. When a correction starts, the servo is briefly asked for a
// little more than the target so it starts moving harder. Simulated on an MG996R-like servo: a 5-10 deg
// correction reaches 90 % in ~75-80 ms instead of ~120 ms. 0 = off. If the servos buzz or twitch, halve it.
// 0.04 doubled the servo-loop gain at 3-8 Hz and with pitch P 0.004 the model vibrated. Try live with "lead 0.03".
// Off in the simple baseline: a fast servo start makes the heavy motor mount kick the body the wrong way
// for a moment (reaction torque), which the lead made worse. Re-enable live with "lead 0.02" to compare.
inline constexpr float SERVO_LEAD_S        = 0.0f;    // seconds
inline constexpr float SERVO_LEAD_FILTER_HZ = 8.0f;   // smoothing of the rate of change: 8 Hz passes balancing moves, not prop vibration
inline constexpr float SERVO_LEAD_MAX      = 0.30f;   // largest extra command (0.3 = 12 deg of servo)
inline constexpr float SERVO_CMD_LPF_HZ    = 30.0f;   // smoothing of the pitch/yaw servo commands (was 20: ~3 ms less delay)

// Hover tilt compensation. A CG a few mm ahead of/behind the rotor axis makes the servos hold the motors
// tilted in hover, which pushes the model forward/back all the time. The firmware learns that tilt and pitches
// the body the opposite way so the thrust points straight up. Kept across arms, cleared at power-off.
// false: the tilt is still learned and shown on the web page ("Hover balance", a CG meter) but the body is not
// tilted. On this model the learned value (+5..7 deg) came from flights that were still swinging and the
// correction pushed it backwards: balance the CG first (until the meter reads under ~2 deg), then try true.
inline constexpr bool  HOVER_TRIM_ENABLED      = false;
// true: every take-off starts with the servos at the tilt learned in the last steady hover (frozen per flight,
// limited to HOVER_TRIM_MAX_DEG). The I term then only corrects the rest instead of building it up for 2-3 s.
// Off until a clean hover has been learned: the stored value (+6.3 deg) was learned on the ground with the I
// term wound up, and pre-tilting the servos by it made the model push forward at every take-off.
inline constexpr bool  SERVO_HOVER_FF_ENABLED  = false;
inline constexpr float HOVER_TRIM_TAU_S        = 3.0f;    // seconds to follow a change
inline constexpr float HOVER_TRIM_MAX_DEG      = 6.0f;    // more than this: fix the CG instead
inline constexpr float HOVER_TRIM_MIN_THROTTLE = 0.30f;   // learn only when airborne

// Servo gain scaling with thrust: gains are tuned at HOVER_THROTTLE and scaled by HOVER_THROTTLE / throttle.
// Set HOVER_THROTTLE to the throttle the model hovers at (shown on the web page). 0 switches scaling off.
inline constexpr float HOVER_THROTTLE          = 0.0f;    // 0 = no servo gain scaling (simple baseline)
// 1.0: never weaken the servos above hover. More throttle also loads the servo/bracket more and the motors
// get pushed back (measured: the model tilts back as throttle rises), so full correction is needed there.
inline constexpr float SERVO_GAIN_MIN          = 1.00f;
// 1.0: no boost below hover either. With 1.5 the servo gains were 1.5x stronger at the 30 % throttle the
// logged tests ran at, right where the pitch axis was already swinging at ~2 Hz. Raise only after tuning.
inline constexpr float SERVO_GAIN_MAX          = 1.00f;

// Flip a correction if that axis fights instead of resisting (docs/SETUP_AND_TUNING.md, bench checks)
inline constexpr bool REVERSE_ROLL_CORRECTION  = false;
inline constexpr bool REVERSE_PITCH_CORRECTION = false;
inline constexpr bool REVERSE_YAW_CORRECTION   = true; 

inline constexpr float    ARM_MAX_TILT_DEG     = 25.0f;   // refuse to arm when tilted more than this
inline constexpr float    CRASH_TILT_DEG       = 60.0f;   // armed and tilted more than this ...
inline constexpr uint32_t CRASH_TIME_MS        = 500;     // ... for this long -> disarm
inline constexpr uint32_t AUTO_DISARM_MS       = 15000;   // armed with throttle low this long -> disarm
inline constexpr float    THROTTLE_I_ENABLE    = 0.10f;   // below this the model counts as landed again (I terms reset)
// Throttle where the model leaves the ground. Until it is reached, I terms, heading hold, roll on the motors
// and hover learning stay off, so nothing winds up against the ground. Set it a little below the throttle
// where your model actually lifts off (the web page shows the hover throttle).
inline constexpr float    LIFTOFF_THROTTLE     = 0.20f;
inline constexpr uint32_t IMU_FAULT_READS      = 25;      // consecutive failed IMU reads (50 ms) -> fault, disarm

// ============================================================================
//  Web tuning page (WiFi access point)
// ============================================================================
// OFF by default since 5 Dec 2026: the bridge's control panel (WiFi SAAR-Bridge) shows and sets every module over
// CAN, and without WiFi the single-core C3 keeps its whole core for the control loop. Build with -DBICOPTER_WEB=1 to
// get the module's own page back: join the WiFi network below and open http://192.168.4.1
// (live attitude, level calibration, servo tilt trims and PID gains; changes refused while ARMED).
#ifndef BICOPTER_WEB
#define BICOPTER_WEB 0
#endif
inline constexpr bool     WEB_TUNING_ENABLED = (BICOPTER_WEB != 0);
// The network name (WIFI_AP_SSID) and channel are set per unit at the top of this file.
inline constexpr char     WIFI_AP_PASSWORD[] = "bicopter123";  // at least 8 characters
// Transmit power in quarter dBm, 78 = 19.5 dBm (full). On the PowerFeather 34 (8.5 dBm) was too low:
// the access point started but no phone could see it.
inline constexpr int8_t   WIFI_TX_POWER_QDBM = 78;
// Converts servo pulses to the motor tilt angle shown on the page (MG996R: ~350 us = ~35 deg)
inline constexpr float    SERVO_US_PER_DEG   = 10.0f;

}  // namespace cfg
// clang-format on
