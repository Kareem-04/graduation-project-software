/**
 * @file   ChainMaster.hpp
 * @brief  Chain mode of the bridge: the master of thrust modules joined into one body (common/ChainLink), plus the
 *         body estimate and the modules' settings link that the control panel uses in both modes.
 *
 * First version: two modules on a straight line (joint locked), each on a free swivel around its link tube.
 *
 *   roll   each module holds its own roll on its swivel (its own loop); the master only sends the angle
 *          (roll stick -> both modules lean the same way -> the body slides sideways). The tube's own roll about
 *          the line is not controlled by anything: it hangs.
 *   pitch  the master's loop: pitch of the line (average of the modules, nose = front unit) -> angle P -> rate
 *          PID -> a thrust shift between the modules (front down / rear up for nose down). Shifting thrust over the
 *          lever of half a line is much stronger than tilting rotors.
 *   yaw    the master's loop: yaw rate PID -> both modules tilt their rotors opposite ways (servo yaw command).
 *   throttle the collective from the stick, capped at maxThrottle (stand tests).
 *
 * Arming: throttle low + yaw right 1 s, only when both modules report READY. The master raises ARM in the
 * setpoints and expects both modules to report ARMED within 0.4 s. It disarms everything when the radio is lost,
 * when a module's telemetry stops, when a module stops reporting ARMED, on throttle low + yaw left 1 s, after 15 s
 * at low throttle, or on the console command k.
 *
 * Body estimate (service(), every loop, both modes): pitch and rates from the modules' telemetry, heading by
 * integrating the yaw rate (drifts: no magnetometer). Position cannot be estimated without more sensors.
 *
 * Module settings (ChainLink ID 0x0B0/0x0C0): requests are queued and sent one every 2 ms; replies fill a cache per
 * unit that the console (m <unit>) and the web panel show.
 *
 * Settings live in the bridge's flash (Preferences "chain"); see command() for the console.
 */
#pragma once

#include <Arduino.h>
#include "CanBus.hpp"
#include "ChainLink.hpp"
#include "Pid.hpp"

struct MasterSticks
{
  float roll;      // -1..1, + = stick right
  float pitch;     // -1..1, + = stick forward
  float yaw;       // -1..1, + = stick right
  float throttle;  // 0..1
  bool  valid;     // receiver OK and not in its failsafe
  bool  throttleLow;
  bool  armGesture;     // throttle low + yaw fully right
  bool  disarmGesture;  // throttle low + yaw fully left
};

struct ChainSettings
{
  uint16_t version;
  bool     chainMode;
  uint8_t  frontUnit;     // BICOPTER_UNIT of the module at the nose end of the line
  uint8_t  rearUnit;
  uint8_t  reversedMask;  // bit n set: unit n is mounted with its own nose to the back
  bool     pitchOn;
  bool     yawOn;
  float    maxThrottle;      // cap on the collective throttle (stand tests)
  float    maxDiff;          // largest thrust shift between front and rear, throttle units
  float    iEnableThrottle;  // thrust shift and I terms only above this collective throttle (off on the ground)
  float    maxPitchDeg;      // full pitch stick
  float    maxRollDeg;       // full roll stick (roll target of the modules)
  float    maxYawRateDps;    // full yaw stick
  float    pitchAngleP;      // 1/s
  float    maxPitchRateDps;
  PidGains pitchRate;  // output: thrust shift per deg/s of pitch rate error
  PidGains yawRate;    // output: servo yaw command per deg/s of yaw rate error
  // Appended later: settings stored before they existed still load (trims 0)
  float pitchTrimDeg;  // added to the pitch target, + = nose down (it drifts backwards -> more +)
  float rollTrimDeg;   // added to the modules' roll target, + = right side down (it drifts left -> more +)
  // Appended later still (older settings load with it off)
  uint8_t yawReversed;  // 1: the yaw command to the modules is inverted (the rotors tilted WITH a turn by hand)
  uint8_t spare[3];
};

class ChainMaster
{
public:
  static constexpr uint8_t UNITS = 2;  // front, rear

  struct Unit
  {
    uint8_t              id = 0;
    int8_t               position = 0;  // +1 front, -1 rear
    bool                 reversed = false;
    chainlink::Telemetry tm;
    uint32_t             lastUs = 0;
    uint32_t             frames = 0;
    uint32_t             framesAtStatus = 0;
    uint32_t             framesAtFps = 0;
    uint32_t             fps = 0;
    uint32_t             missed = 0;
    bool                 fresh = false;
    float                preview = 0.0f;  // throttle it would get at half collective (sign check while disarmed)
    chainlink::Setpoint  sp;
    // Settings cache, filled by the module's replies
    float    params[chainlink::KEY_COUNT] = {};
    uint32_t paramMask = 0;  // bit k set: params[k] is known
    char     reply[48] = "";  // last reply, as text
    // Status (ID 0x0D0 + unit, 5 Hz): why the module would not arm
    chainlink::Status status;
    uint32_t          statusUs = 0;
    bool              statusFresh = false;
    // Outputs (ID 0x0E0 + unit, 50 Hz): ESC / servo pulses and the fine roll, for the flight recorder
    chainlink::Outputs out;
    uint32_t           outUs = 0;
    bool               outFresh = false;
  };

  struct Body
  {
    bool    valid;
    uint8_t units;
    float   pitchDeg;      // + = nose (front unit) down
    float   pitchRateDps;  // + = nose going down
    float   yawRateDps;    // + = nose turning left
  };

  /** Loads the settings from flash. @param log  where events and command answers go (console + web log). */
  void begin(CanBus& bus, Print& log);

  /** Telemetry and settings replies from the modules. Call for every frame received. */
  void onFrame(const twai_message_t& message, uint32_t nowUs);

  /** Every loop, both modes: unit freshness, body estimate, heading, frame rates, the settings queue. */
  void service(uint32_t nowUs);

  /** One step (every chainlink::SETPOINT_PERIOD_US in chain mode): arming, loops, setpoints to the modules. */
  void step(const MasterSticks& sticks, uint32_t nowUs);

  void disarm(const char* reason);
  bool armed() const { return m_state == State::ARMED; }
  bool chainMode() const { return m_set.chainMode; }

  /** Queues a settings request to a module. @return false if the queue is full. */
  bool moduleRequest(uint8_t unit, uint8_t op, uint8_t key = chainlink::K_NONE, float value = 0.0f);

  /** One console line. @return false if it is not a master command. */
  bool command(const char* line, const MasterSticks& sticks);
  void printHelp() const;
  void printSettings() const;
  void printStatus(uint32_t nowUs);

  // ---- For the control panel ----
  const ChainSettings& settings() const { return m_set; }
  const char*          stateName() const;
  const Body&          body() const { return m_body; }
  float                headingDeg() const { return m_headingDeg; }
  float                pitchSetDeg() const { return m_pitchSetDeg; }
  float                rollSetDeg() const { return m_rollSetDeg; }
  float                collective() const { return m_collective; }
  float                pitchShift() const { return m_uPitch; }
  float                yawCommand() const { return m_uYaw; }
  const Unit&          unit(uint8_t i) const { return m_units[i]; }
  uint32_t             sendFails() const { return m_sendFails; }
  /** Why the gesture would be refused right now (nullptr = it would arm), for the panel's checklist. */
  const char*          armCheck(const MasterSticks& sticks) { return armBlock(sticks); }
  /** Something else refuses arming for now (e.g. the flight log is being saved); nullptr = nothing. */
  void                 setArmInhibit(const char* why) { m_inhibit = why; }
  /** Last arming / disarming event (e.g. "disarmed (stick)"), for the flight recorder. */
  const char*          lastEvent() const { return m_lastEvent; }
  /** True while the master is arming or armed. */
  bool                 active() const { return m_state != State::DISARMED; }

private:
  enum class State : uint8_t
  {
    DISARMED,
    ARMING,  // ARM sent, waiting for both modules to report ARMED
    ARMED,
  };

  struct Pending
  {
    uint8_t              unit;
    chainlink::ConfigMsg msg;
  };

  void        defaults();
  bool        load();
  bool        save();
  void        applyLayout();
  void        configurePids();
  Body        estimate() const;
  void        runArming(const MasterSticks& sticks);
  const char* armBlock(const MasterSticks& sticks);
  void        event(const char* text);
  bool        setValue(const char* key, float value);
  bool        canChangeLayout(const MasterSticks& sticks);
  bool        moduleCommand(char* unitText, char* what, char* key, char* value);
  Unit*       findUnit(uint8_t id);

  CanBus*       m_bus = nullptr;
  Print*        m_log = nullptr;
  ChainSettings m_set = {};
  Unit          m_units[UNITS];
  Pid           m_pidPitch;
  Pid           m_pidYaw;
  State         m_state = State::DISARMED;
  uint32_t      m_lastStepUs = 0;
  uint32_t      m_lastServiceUs = 0;
  uint32_t      m_fpsUs = 0;
  uint32_t      m_gestureMs = 0;
  uint32_t      m_armingMs = 0;
  uint32_t      m_disarmGestureMs = 0;
  uint32_t      m_throttleLowMs = 0;
  uint32_t      m_statusUs = 0;
  bool          m_armReleased = false;
  uint8_t       m_seq = 0;
  uint32_t      m_sendFails = 0;
  // Settings queue to the modules
  static constexpr uint8_t OUTBOX = 48;
  Pending  m_outbox[OUTBOX];
  uint8_t  m_outHead = 0;
  uint8_t  m_outCount = 0;
  uint8_t  m_outTag = 0;
  uint32_t m_lastOutUs = 0;
  // Last step and estimate, for the status line and the panel
  Body  m_body = {};
  float m_headingDeg = 0.0f;
  float m_pitchSetDeg = 0.0f;
  float m_rollSetDeg = 0.0f;
  float m_collective = 0.0f;
  const char* m_inhibit = nullptr;
  char        m_lastEvent[64] = "";
  float m_uPitch = 0.0f;
  float m_uYaw = 0.0f;
  char  m_text[96] = {};
};
