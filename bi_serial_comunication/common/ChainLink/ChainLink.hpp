/**
 * @file   ChainLink.hpp
 * @brief  CAN messages between the chain master (the receiver bridge) and the thrust modules in actuator mode.
 *
 * Two ways to fly, chosen on the bridge (console: mode single / mode chain):
 *
 *  - single: the bridge sends the RC frame (RcLink, ID 0x080) and every module flies itself as a bicopter.
 *  - chain:  the modules are joined into one body. The bridge is the master: it runs the loops of the joined
 *            body (pitch by moving thrust between the modules, yaw by tilting their rotors) and sends each module
 *            a setpoint. Each module only holds its own roll on its swivel around the link tube (its roll axis
 *            is the tube) and reports its attitude back. A module switches to this "actuator mode" by itself
 *            when setpoints for its unit number arrive, and only while it is not armed.
 *
 *   ID 0x090 + unit   master -> module   setpoint, 8 bytes, every 5 ms (200 Hz)
 *   ID 0x0A0 + unit   module -> master   telemetry, 8 bytes, every 4 ms (250 Hz)
 *   ID 0x0E0 + unit   module -> bridge   outputs (ESC / servo pulses, fine roll), 50 Hz, for the flight recorder
 *
 * Setpoint bytes:  0: seq << 4 | flags (bit 0 ARM)
 *                  1-2: throttle, 0..10000 = 0..1, the module's own throttle (idle .. full)
 *                  3-4: tilt, -10000..10000 = -1..1 servo command (common tilt of both rotors)
 *                  5-6: yaw,  -10000..10000 = -1..1 servo command (rotors tilted opposite ways)
 *                  7:   roll target, int8, 0.25 deg, +-31.75 deg
 *   tilt and yaw have the sense of the module's own pitch / yaw PID outputs: + tilt = rotors forward
 *   (nose-down moment), + yaw = nose-left moment. The module applies its own REVERSE_*_CORRECTION and servo
 *   reversals, exactly as for its own loops. Roll target: + = right side down, in the module's frame.
 *
 * Telemetry bytes: 0: seq << 4 | flags (bit 0 ARMED, 1 READY to arm, 2 FAILSAFE, 3 FAULT)
 *                  1-2: pitch, int16, 0.01 deg (level corrected, + = nose down)
 *                  3-4: pitch rate, int16, 0.1 deg/s (filtered gyro, + = nose going down)
 *                  5-6: yaw rate, int16, 0.1 deg/s (filtered gyro, + = nose turning left)
 *                  7:   roll, int8, 0.5 deg (level corrected, + = right side down), +-63.5 deg
 *   All in the module's frame (FLU): the master turns them into the body frame using the roll and the way the
 *   module is mounted (nose to the front or to the back).
 *
 * Safety: a module drops to FAILSAFE (motors off) when its setpoints stop for SETPOINT_TIMEOUT_US, and arms only
 * on a fresh 0 -> 1 change of the ARM flag while it is disarmed and ready. The master disarms everything when a
 * module's telemetry stops, when a module stops reporting ARMED, or when the radio is lost.
 *
 * Header only, no Arduino dependency.
 */
#pragma once

#include <math.h>
#include <stdint.h>

namespace chainlink
{
inline constexpr uint32_t ID_SETPOINT = 0x090;   // + unit
inline constexpr uint32_t ID_TELEMETRY = 0x0A0;  // + unit
inline constexpr uint8_t  MAX_UNIT = 15;
inline constexpr uint8_t  BYTES = 8;

inline constexpr uint32_t SETPOINT_PERIOD_US = 5000;    // master sends at 200 Hz
inline constexpr uint32_t SETPOINT_TIMEOUT_US = 100000;  // module: no setpoint this long -> FAILSAFE
inline constexpr uint32_t TELEMETRY_DIVIDER = 2;         // module sends every 2nd tick of its 500 Hz loop
inline constexpr uint32_t TELEMETRY_TIMEOUT_US = 100000; // master: no telemetry this long -> unit lost

// Setpoint flags
inline constexpr uint8_t SP_ARM = 0x01;
// Telemetry flags
inline constexpr uint8_t TM_ARMED = 0x01;
inline constexpr uint8_t TM_READY = 0x02;  // disarmed and nothing blocks arming
inline constexpr uint8_t TM_FAILSAFE = 0x04;
inline constexpr uint8_t TM_FAULT = 0x08;

struct Setpoint
{
  uint8_t seq = 0;
  uint8_t flags = 0;
  float   throttle = 0.0f;  // 0..1
  float   tilt = 0.0f;      // -1..1
  float   yaw = 0.0f;       // -1..1
  float   rollDeg = 0.0f;
};

struct Telemetry
{
  uint8_t seq = 0;
  uint8_t flags = 0;
  float   pitchDeg = 0.0f;
  float   pitchRateDps = 0.0f;
  float   yawRateDps = 0.0f;
  float   rollDeg = 0.0f;
};

namespace detail
{
inline int32_t clampRound(float value, int32_t lo, int32_t hi)
{
  if (!(value == value))  // NaN
  {
    return 0;
  }
  const float r = roundf(value);
  if (r <= static_cast<float>(lo)) return lo;
  if (r >= static_cast<float>(hi)) return hi;
  return static_cast<int32_t>(r);
}
inline void put16(uint8_t* p, int32_t v)
{
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}
inline int16_t getI16(const uint8_t* p) { return static_cast<int16_t>(static_cast<uint16_t>(p[0] | (p[1] << 8))); }
inline uint16_t getU16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (p[1] << 8)); }
}  // namespace detail

inline void encode(const Setpoint& s, uint8_t (&out)[BYTES])
{
  out[0] = static_cast<uint8_t>(((s.seq & 0x0F) << 4) | (s.flags & 0x0F));
  detail::put16(&out[1], detail::clampRound(s.throttle * 10000.0f, 0, 10000));
  detail::put16(&out[3], detail::clampRound(s.tilt * 10000.0f, -10000, 10000));
  detail::put16(&out[5], detail::clampRound(s.yaw * 10000.0f, -10000, 10000));
  out[7] = static_cast<uint8_t>(static_cast<int8_t>(detail::clampRound(s.rollDeg * 4.0f, -127, 127)));
}

inline bool decode(const uint8_t* data, uint8_t length, Setpoint& s)
{
  if (length != BYTES)
  {
    return false;
  }
  s.seq = static_cast<uint8_t>(data[0] >> 4);
  s.flags = static_cast<uint8_t>(data[0] & 0x0F);
  const uint16_t throttle = detail::getU16(&data[1]);
  s.throttle = static_cast<float>((throttle > 10000) ? 10000 : throttle) * 1e-4f;
  s.tilt = static_cast<float>(detail::getI16(&data[3])) * 1e-4f;
  s.yaw = static_cast<float>(detail::getI16(&data[5])) * 1e-4f;
  s.tilt = (s.tilt > 1.0f) ? 1.0f : ((s.tilt < -1.0f) ? -1.0f : s.tilt);
  s.yaw = (s.yaw > 1.0f) ? 1.0f : ((s.yaw < -1.0f) ? -1.0f : s.yaw);
  s.rollDeg = static_cast<float>(static_cast<int8_t>(data[7])) * 0.25f;
  return true;
}

inline void encode(const Telemetry& t, uint8_t (&out)[BYTES])
{
  out[0] = static_cast<uint8_t>(((t.seq & 0x0F) << 4) | (t.flags & 0x0F));
  detail::put16(&out[1], detail::clampRound(t.pitchDeg * 100.0f, -32767, 32767));
  detail::put16(&out[3], detail::clampRound(t.pitchRateDps * 10.0f, -32767, 32767));
  detail::put16(&out[5], detail::clampRound(t.yawRateDps * 10.0f, -32767, 32767));
  out[7] = static_cast<uint8_t>(static_cast<int8_t>(detail::clampRound(t.rollDeg * 2.0f, -127, 127)));
}

inline bool decode(const uint8_t* data, uint8_t length, Telemetry& t)
{
  if (length != BYTES)
  {
    return false;
  }
  t.seq = static_cast<uint8_t>(data[0] >> 4);
  t.flags = static_cast<uint8_t>(data[0] & 0x0F);
  t.pitchDeg = static_cast<float>(detail::getI16(&data[1])) * 0.01f;
  t.pitchRateDps = static_cast<float>(detail::getI16(&data[3])) * 0.1f;
  t.yawRateDps = static_cast<float>(detail::getI16(&data[5])) * 0.1f;
  t.rollDeg = static_cast<float>(static_cast<int8_t>(data[7])) * 0.5f;
  return true;
}

// ---- Module status for the control panel (why a module is not ready to arm) -----------------------------------------
//
//   ID 0x0D0 + unit   module -> bridge   5 Hz, both modes
//   Bytes: 0 mode (0 standalone, 1 actuator) | 1 state (0 disarmed, 1 armed, 2 failsafe, 3 fault) | 2 arm block
//          (ArmBlock, AB_NONE = ready) | 3-4 control loop Hz | 5 flags (bit 0 gyro calibrated) | 6-7 reserved
inline constexpr uint32_t ID_STATUS = 0x0D0;  // + unit

enum ArmBlock : uint8_t
{
  AB_NONE = 0,            // ready
  AB_ARMED,               // already armed
  AB_FAILSAFE,            // lost its commands while armed, waits for them with ARM off / throttle low
  AB_IMU_FAULT,           // IMU lost: reboot
  AB_GYRO,                // gyro not calibrated: keep the module still ~1 s
  AB_NO_SETPOINTS,        // actuator mode: no setpoints from the chain master
  AB_MASTER_THROTTLE,     // actuator mode: the master's throttle is not low
  AB_NOT_LEVEL,           // tilted more than ARM_MAX_TILT_DEG (25) in roll or pitch
  AB_NO_RADIO,            // standalone: no RC frames / receiver failsafe
  AB_THROTTLE_NOT_LOW,    // standalone: throttle stick not low
  AB_STICK_CENTRES,       // standalone: release the sticks 2 s (learning their centres)
  AB_OTHER,
  AB_COUNT,
};

inline const char* armBlockText(uint8_t code)
{
  static const char* const TEXT[AB_COUNT] = {
      "ready",
      "armed",
      "failsafe: commands lost, waiting for ARM off",
      "IMU fault - reboot",
      "gyro not calibrated - keep it still",
      "no setpoints from the chain master",
      "master throttle not low",
      "not level (over 25 deg)",
      "no radio / receiver failsafe",
      "throttle not low",
      "release the sticks 2 s",
      "other",
  };
  return (code < AB_COUNT) ? TEXT[code] : "?";
}

struct Status
{
  uint8_t  mode = 0;
  uint8_t  state = 0;
  uint8_t  block = AB_OTHER;
  uint16_t loopHz = 0;
  uint8_t  flags = 0;  // bit 0 gyro calibrated
};

inline void encode(const Status& s, uint8_t (&out)[BYTES])
{
  out[0] = s.mode;
  out[1] = s.state;
  out[2] = s.block;
  out[3] = static_cast<uint8_t>(s.loopHz & 0xFF);
  out[4] = static_cast<uint8_t>(s.loopHz >> 8);
  out[5] = s.flags;
  out[6] = 0;
  out[7] = 0;
}

inline bool decode(const uint8_t* data, uint8_t length, Status& s)
{
  if (length != BYTES)
  {
    return false;
  }
  s.mode = data[0];
  s.state = data[1];
  s.block = data[2];
  s.loopHz = static_cast<uint16_t>(data[3] | (data[4] << 8));
  s.flags = data[5];
  return true;
}

// ---- Module settings over CAN (the bridge's control panel replaces the modules' own web pages) --------------------
//
//   ID 0x0B0 + unit   master -> module   request: get / set one setting, save, level calibration, gyro calibration
//   ID 0x0C0 + unit   module -> master   reply: the same op and key, a status and the value now in use
//
// Bytes: 0 op | 1 key | 2 status (reply) | 3 tag (copied back, matches reply to request) | 4-7 value, float, LE.
// Everything except GET is refused while the module is armed. Occasional traffic: no effect on the bus load.
inline constexpr uint32_t ID_CONFIG_REQUEST = 0x0B0;  // + unit
inline constexpr uint32_t ID_CONFIG_REPLY = 0x0C0;    // + unit

enum ConfigOp : uint8_t
{
  CFG_GET = 1,
  CFG_SET = 2,
  CFG_SAVE = 3,      // gains, trims and level to the module's flash
  CFG_LEVEL = 4,     // level calibration: the attitude now counts as level (not saved until CFG_SAVE)
  CFG_GYRO = 5,      // gyro calibration (~1 s, the module must be still; its telemetry pauses)
  CFG_DEFAULTS = 6,  // gains, trims and level back to the firmware defaults (not saved until CFG_SAVE)
};

enum ConfigKey : uint8_t
{
  K_ROLL_P,
  K_ROLL_I,
  K_ROLL_D,
  K_ROLL_ANGLE_P,
  K_PITCH_P,
  K_PITCH_I,
  K_PITCH_D,
  K_PITCH_ANGLE_P,
  K_YAW_P,
  K_YAW_I,
  K_YAW_D,
  K_HEADING_P,
  K_TRIM_LEFT_US,
  K_TRIM_RIGHT_US,
  K_LEVEL_ROLL_DEG,   // read only (set with CFG_LEVEL)
  K_LEVEL_PITCH_DEG,  // read only
  KEY_COUNT,
  K_NONE = 0xFF,
};

enum ConfigStatus : uint8_t
{
  CFG_OK = 0,
  CFG_BAD_KEY = 1,
  CFG_ARMED = 2,      // refused: the module is armed
  CFG_BAD_VALUE = 3,  // out of range, nothing changed
  CFG_FAILED = 4,     // flash write or calibration failed
};

/** Short names, used by the bridge console and web page ("m 1 set rp 0.001"). */
inline const char* configKeyName(uint8_t key)
{
  static const char* const NAMES[KEY_COUNT] = {"rp", "ri", "rd", "ra", "pp", "pi", "pd", "pa",
                                               "yp", "yi", "yd", "ya", "tl", "tr", "lr", "lp"};
  return (key < KEY_COUNT) ? NAMES[key] : "?";
}

inline uint8_t configKeyFromName(const char* name)
{
  for (uint8_t k = 0; k < KEY_COUNT; k++)
  {
    const char* n = configKeyName(k);
    if ((name[0] == n[0]) && (name[1] == n[1]) && (name[2] == '\0'))
    {
      return k;
    }
  }
  return K_NONE;
}

struct ConfigMsg
{
  uint8_t op = 0;
  uint8_t key = K_NONE;
  uint8_t status = CFG_OK;
  uint8_t tag = 0;
  float   value = 0.0f;
};

inline void encode(const ConfigMsg& m, uint8_t (&out)[BYTES])
{
  out[0] = m.op;
  out[1] = m.key;
  out[2] = m.status;
  out[3] = m.tag;
  uint32_t bits = 0;
  static_assert(sizeof(bits) == sizeof(m.value), "float is 32 bit");
  __builtin_memcpy(&bits, &m.value, sizeof(bits));
  for (uint8_t i = 0; i < 4; i++)
  {
    out[4 + i] = static_cast<uint8_t>(bits >> (8 * i));
  }
}

inline bool decode(const uint8_t* data, uint8_t length, ConfigMsg& m)
{
  if (length != BYTES)
  {
    return false;
  }
  m.op = data[0];
  m.key = data[1];
  m.status = data[2];
  m.tag = data[3];
  uint32_t bits = 0;
  for (uint8_t i = 0; i < 4; i++)
  {
    bits |= static_cast<uint32_t>(data[4 + i]) << (8 * i);
  }
  __builtin_memcpy(&m.value, &bits, sizeof(bits));
  return true;
}

// ---- Module outputs, for the bridge's flight recorder ---------------------------------------------------------------
//
//   ID 0x0E0 + unit   module -> bridge   50 Hz, both modes
//   Bytes 0-5: four 12-bit pulse widths in us (ESC left, ESC right, servo left, servo right), packed low bits first
//   Bytes 6-7: roll, int16, 0.01 deg (the telemetry frame only carries 0.5 deg; drift needs the fine value)
inline constexpr uint32_t ID_OUTPUTS = 0x0E0;     // + unit
inline constexpr uint32_t OUTPUTS_DIVIDER = 10;   // module sends every 10th tick of its 500 Hz loop

struct Outputs
{
  uint16_t escLeftUs = 0;
  uint16_t escRightUs = 0;
  uint16_t servoLeftUs = 0;
  uint16_t servoRightUs = 0;
  float    rollDeg = 0.0f;
};

inline void encode(const Outputs& o, uint8_t (&out)[BYTES])
{
  const uint16_t us[4] = {o.escLeftUs, o.escRightUs, o.servoLeftUs, o.servoRightUs};
  uint64_t       bits = 0;
  for (uint8_t i = 0; i < 4; i++)
  {
    bits |= static_cast<uint64_t>((us[i] > 4095) ? 4095 : us[i]) << (12 * i);
  }
  for (uint8_t i = 0; i < 6; i++)
  {
    out[i] = static_cast<uint8_t>(bits >> (8 * i));
  }
  detail::put16(&out[6], detail::clampRound(o.rollDeg * 100.0f, -32767, 32767));
}

inline bool decode(const uint8_t* data, uint8_t length, Outputs& o)
{
  if (length != BYTES)
  {
    return false;
  }
  uint64_t bits = 0;
  for (uint8_t i = 0; i < 6; i++)
  {
    bits |= static_cast<uint64_t>(data[i]) << (8 * i);
  }
  o.escLeftUs = static_cast<uint16_t>(bits & 0xFFF);
  o.escRightUs = static_cast<uint16_t>((bits >> 12) & 0xFFF);
  o.servoLeftUs = static_cast<uint16_t>((bits >> 24) & 0xFFF);
  o.servoRightUs = static_cast<uint16_t>((bits >> 36) & 0xFFF);
  o.rollDeg = static_cast<float>(detail::getI16(&data[6])) * 0.01f;
  return true;
}
}  // namespace chainlink
