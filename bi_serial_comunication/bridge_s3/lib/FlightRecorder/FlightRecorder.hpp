/**
 * @file   FlightRecorder.hpp
 * @brief  Black box of the bridge: records every flight at 50 Hz and keeps the last two in flash, so they can be
 *         downloaded from the control panel after landing (the robot cannot fly with a USB cable on it).
 *
 *   recording  starts when the master arms (chain mode) or a module reports ARMED (single mode), and runs 2 s past
 *              the disarm. Samples go to a RAM ring (PSRAM: ~138 s; the oldest part is dropped on longer flights).
 *   saving     after that, while nothing is armed, the ring is written to LittleFS in 2 KB pieces, one every
 *              20 ms (a flash write stalls the CPU for up to ~50 ms, never allowed in flight). Arming is refused
 *              until it is done (~5 s). /f0.bin is the newest flight, /f1.bin the one before.
 *   download   http://192.168.4.1/api/rec?f=0 (or 1): CSV, the settings and a summary as '#' lines first.
 *
 * Summary (over the samples where it was flying, collective at or above the I-enable throttle): the average pitch
 * and roll targets the pilot held. If the pilot was holding the robot in place, those averages ARE the trims it
 * needs (pt, rt); also the average attitude, the servo pulses and the left/right thrust difference of each module.
 */
#pragma once

#include <Arduino.h>
#include <FS.h>
#include "ChainLink.hpp"
#include "ChainMaster.hpp"

class WebServer;

namespace rec
{
inline constexpr uint16_t RATE_HZ = 50;
inline constexpr uint8_t  UNITS = ChainMaster::UNITS;

struct UnitSample
{
  int16_t  pitchCdeg;   // 0.01 deg
  int16_t  rollCdeg;    // 0.01 deg (fine value from the outputs frame when it arrives)
  int16_t  qDdps;       // pitch rate, 0.1 deg/s
  int16_t  rDdps;       // yaw rate, 0.1 deg/s
  uint16_t throttle;    // setpoint the master sent, 0..10000
  uint16_t escLeftUs;   // 0 = the module sent no outputs frame (old firmware)
  uint16_t escRightUs;
  uint16_t servoLeftUs;
  uint16_t servoRightUs;
  uint8_t  flags;       // chainlink TM_* flags, bit 7 = unit fresh
  uint8_t  pad;
};

struct Sample
{
  uint32_t   tMs;          // since the recording started
  int16_t    stickRoll;    // -1000..1000
  int16_t    stickPitch;
  int16_t    stickYaw;
  int16_t    stickThrottle;  // 0..1000
  int16_t    collective;     // 0..10000
  int16_t    pitchSetCdeg;   // includes the trim
  int16_t    rollSetCdeg;    // includes the trim
  int16_t    bodyPitchCdeg;
  int16_t    bodyQDdps;
  int16_t    bodyRDdps;
  int16_t    headingDdeg;    // 0.1 deg
  int16_t    pitchShift;     // thrust shift, 0.0001
  int16_t    yawCmd;         // 0.0001
  int16_t    pitchTrimCdeg;
  int16_t    rollTrimCdeg;
  uint8_t    state;          // 0 disarmed, 1 arming, 2 armed (master); single mode: 2 if a module is armed
  uint8_t    flags;          // bit 0 radio ok, bit 1 flying, bit 2 body valid, bit 3 chain mode
  UnitSample unit[UNITS];
};

struct UnitSummary
{
  float rollDeg;          // average roll it measured
  float pitchDeg;
  float servoLeftUs;      // average pulses
  float servoRightUs;
  float escDiffUs;        // average left - right ESC pulse: steady roll effort (weight off the swivel axis)
};

struct Summary
{
  uint32_t    flyingSamples;
  float       pitchSetDeg;   // average pitch target (stick + trim): the pitch trim it needed if held in place
  float       rollSetDeg;    // average roll target (stick + trim): the roll trim it needed
  float       bodyPitchDeg;  // average measured body pitch
  float       yawRateDps;    // average yaw rate (+ = nose turning left)
  float       pitchShift;    // average thrust shift (steady: one end heavier)
  float       yawCmd;        // average yaw command (steady: rotors not straight / torque imbalance)
  float       collective;    // average collective (hover throttle)
  UnitSummary unit[UNITS];
};

struct Header
{
  char          magic[4];  // "SREC"
  uint16_t      version;
  uint16_t      sampleBytes;
  uint16_t      rateHz;
  uint16_t      units;
  uint32_t      flightNo;
  uint32_t      samples;
  uint32_t      dropped;  // samples lost from the start of a flight longer than the buffer
  uint32_t      durationMs;
  char          endReason[64];
  uint8_t       unitId[UNITS];
  uint8_t       unitPos[UNITS];  // 1 front, 0 rear
  ChainSettings settings;
  float         unitParams[UNITS][chainlink::KEY_COUNT];
  uint32_t      unitParamMask[UNITS];
  Summary       summary;
};

struct FlightInfo
{
  bool     valid;
  uint32_t flightNo;
  uint32_t durationMs;
  uint32_t samples;
  uint32_t dropped;
  char     endReason[64];
  Summary  summary;
  uint8_t  unitId[UNITS];
};
}  // namespace rec

class FlightRecorder
{
public:
  static constexpr uint8_t FILES = 2;

  /** PSRAM ring + LittleFS (formatted on first use, takes a few seconds once). */
  bool begin(Print& log);

  /** Fills the settings snapshot (unit ids, positions, settings, module parameters) when a flight starts. */
  using FillHeader = void (*)(rec::Header& header);

  /**
   * Every 20 ms (RATE_HZ). @param armed  the master or any module is armed. @param endReason  the master's last
   * event, kept when armed falls.
   */
  void record(const rec::Sample& sample, bool armed, const char* endReason, FillHeader fill);

  /** Every loop: writes the flight to flash in small pieces. @param mayWrite  false while anything is armed. */
  void service(bool mayWrite);

  /** Text for the arm check while a flight is being saved, nullptr otherwise. */
  const char* armInhibit();

  // ---- Panel (loop task) ----
  const char*            stateName() const;
  uint8_t                savePercent() const;
  float                  recordedSeconds() const;
  float                  capacitySeconds() const;
  const rec::FlightInfo& flight(uint8_t i) const { return m_info[i]; }
  bool                   ready() const { return m_fsOk; }

  /** Web task: streams /f<index>.bin as CSV. */
  void streamCsv(WebServer& server);

  /** Console: rec | rec clear */
  bool command(const char* line);

private:
  enum class State : uint8_t
  {
    IDLE,
    RECORDING,
    TAIL,    // disarmed, still recording a moment
    SAVING,
  };

  void        startFlight(FillHeader fill);
  void        accumulate(const rec::Sample& s);
  void        finishSummary();
  bool        beginSave();
  void        loadInfo();
  static void fileName(uint8_t index, char (&out)[12]);

  Print*            m_log = nullptr;
  bool              m_fsOk = false;
  SemaphoreHandle_t m_fileMutex = nullptr;  // the web task reads files while the loop may rotate them
  bool              m_haveMutex = false;
  rec::Sample*      m_ring = nullptr;
  uint32_t          m_capacity = 0;
  uint32_t          m_head = 0;   // next slot to write
  uint32_t          m_count = 0;  // samples in the ring
  uint32_t          m_total = 0;  // samples recorded this flight
  uint32_t          m_startMs = 0;
  uint32_t          m_disarmMs = 0;
  State             m_state = State::IDLE;
  rec::Header       m_header = {};
  // Summary sums (double: thousands of samples)
  double   m_sum[7] = {};
  double   m_unitSum[rec::UNITS][5] = {};
  uint32_t m_unitN[rec::UNITS] = {};
  uint32_t m_flying = 0;
  // Saving
  fs::File m_file;
  uint32_t m_saved = 0;       // samples written so far
  uint32_t m_lastWriteMs = 0;
  uint32_t m_nextFlightNo = 1;
  rec::FlightInfo m_info[FILES] = {};
  char            m_inhibitText[64] = "";
};
