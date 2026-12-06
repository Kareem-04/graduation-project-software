/**
 * @file   FlightController.cpp
 */
#include "FlightController.hpp"

namespace
{
float clampAbs(float v, float limit)
{
  return (v > limit) ? limit : ((v < -limit) ? -limit : v);
}

/**
 * ArduPilot's sqrt_controller: linear (error * p) close to the target, then sqrt(2 * accel * error), so the
 * rate demand never asks for more deceleration than accelMax can deliver and big errors are not over-driven.
 */
float sqrtController(float error, float p, float accelMax)
{
  if ((accelMax <= 0.0f) || (p <= 0.0f))
  {
    return error * p;
  }
  const float linearDist = accelMax / (p * p);
  if (error > linearDist)
  {
    return sqrtf(2.0f * accelMax * (error - linearDist / 2.0f));
  }
  if (error < -linearDist)
  {
    return -sqrtf(2.0f * accelMax * (-error - linearDist / 2.0f));
  }
  return error * p;
}

// Actuator mode: the master's throttle counts as "low" up to this (arming allowed, auto-disarm timer runs)
constexpr float ACTUATOR_THROTTLE_LOW = 0.05f;

// Arm refusal texts: one object each, so armBlockCode() can tell them apart by address
constexpr char NO_ARM_IMU_FAULT[] = "no arm: IMU fault";
constexpr char NO_ARM_GYRO[] = "no arm: gyro not calibrated";
constexpr char NO_ARM_NO_SETPOINTS[] = "no arm: no setpoints from the chain master";
constexpr char NO_ARM_MASTER_THROTTLE[] = "no arm: master throttle not low";
constexpr char NO_ARM_NOT_LEVEL[] = "no arm: not level";
constexpr char NO_ARM_NO_RADIO[] = "no arm: no radio / receiver failsafe";
constexpr char NO_ARM_THROTTLE[] = "no arm: throttle not low";
constexpr char NO_ARM_CENTRES[] = "no arm: release roll/pitch/yaw sticks 2 s (learning centres)";
}  // namespace

FlightController::FlightController(Mpu6050& imu, AttitudeEstimator& attitude, StickInput& sticks, BiCopterMixer& mixer,
                                   Settings& settings)
  : m_imu(imu), m_attitude(attitude), m_sticks(sticks), m_mixer(mixer), m_settings(settings)
{
}

void FlightController::configure(const FlightConfig& config)
{
  m_config = config;
  m_defaults = config;
  m_pidRoll.configure(config.roll, config.loopHz);
  m_pidPitch.configure(config.pitch, config.loopHz);
  m_pidYaw.configure(config.yaw, config.loopHz);
  for (int i = 0; i < 3; i++)
  {
    m_gyroFilter[i].configure(config.gyroFilterHz[i], config.loopHz);
  }
  m_servoPitchFilter.configure(config.servoFilterHz, config.loopHz);
  m_servoYawFilter.configure(config.servoFilterHz, config.loopHz);
  m_servoPitchLead.configure(config.servoLeadS, config.servoLeadFilterHz, config.servoLeadMax, config.loopHz);
  m_servoYawLead.configure(config.servoLeadS, config.servoLeadFilterHz, config.servoLeadMax, config.loopHz);
}

void FlightController::start()
{
  // Average a few samples so one noisy reading does not tilt the starting attitude
  float accel[3] = {0.0f, 0.0f, 0.0f};
  int   good = 0;
  for (int n = 0; n < 50; n++)
  {
    if (m_imu.read(m_sample))
    {
      for (int i = 0; i < 3; i++)
      {
        accel[i] += m_sample.accelG[i];
      }
      good++;
    }
    delay(2);
  }
  if (good > 0)
  {
    for (int i = 0; i < 3; i++)
    {
      accel[i] /= static_cast<float>(good);
    }
    // Clone MPU6050 boards often read 1.2-1.5 g on Z when still. The model is still here (gyro calibration
    // just passed), so whatever Z reads beyond gravity is offset. X/Y offsets are taken out by the level trim.
    const float horizontal = accel[0] * accel[0] + accel[1] * accel[1];
    const float expectedZ = (horizontal < 1.0f) ? sqrtf(1.0f - horizontal) : 0.0f;
    m_accelZOffsetG = (accel[2] >= 0.0f) ? (accel[2] - expectedZ) : (accel[2] + expectedZ);
    accel[2] -= m_accelZOffsetG;
    m_attitude.reset(accel);
  }
  m_hoverMotorTiltDeg = m_hoverSavedDeg = m_settings.hoverTiltDeg();

  // Not calibrated yet stays DISARMED (arming is blocked) and the sketch keeps retrying the calibration
  m_state = FlightState::DISARMED;
  if (!m_imu.isCalibrated())
  {
    setEvent("gyro not calibrated - keep the model still, retrying");
  }
  else
  {
    snprintf(m_eventText, sizeof(m_eventText), "ready - IMU 0x%02X, accel Z offset %+.2f g%s", m_imu.whoAmI(),
             m_accelZOffsetG, (fabsf(m_accelZOffsetG) > 0.6f) ? " (very large: check/replace the IMU)" : "");
    setEvent(m_eventText);
  }
}

void FlightController::update(const CanLink& link, float dt, uint32_t nowMs)
{
  // ---- IMU ----
  if (m_imu.read(m_sample))
  {
    m_imuFailStreak = 0;
    m_sample.accelG[2] -= m_accelZOffsetG;
    trackGyroBias(dt);
    for (int i = 0; i < 3; i++)
    {
      m_sample.gyroDps[i] -= m_gyroDrift[i];
    }
  }
  else if (++m_imuFailStreak >= m_config.imuFaultReads)
  {
    if (m_state != FlightState::FAULT)
    {
      disarm(FlightState::FAULT, "IMU lost - reboot required");
    }
    m_imu.recover();  // keep trying so the console can show if wiring comes back
    m_imuFailStreak = 0;
  }
  m_attitude.update(m_sample.gyroDps, m_sample.accelG, dt);

  // ---- Radio: RC sticks (standalone) or the chain master's setpoints (actuator), whichever arrives ----
  const Sticks& sticks = m_sticks.update(link, !isArmed(), nowMs);
  selectMode(link);
  if (m_mode == ControlMode::ACTUATOR)
  {
    runActuatorStateMachine(link, nowMs);
    runActuatorControl(link.setpoint(), link.setpointFresh(), dt);
  }
  else
  {
    runStateMachine(sticks, nowMs);
    runControl(sticks, dt);
  }
}

void FlightController::selectMode(const CanLink& link)
{
  if (m_state == FlightState::ARMED)
  {
    return;  // never while the motors may be running
  }
  ControlMode want = m_mode;
  if (link.setpointFresh())
  {
    want = ControlMode::ACTUATOR;
  }
  else if (link.rcFresh())
  {
    want = ControlMode::STANDALONE;
  }
  if (want == m_mode)
  {
    return;
  }
  m_mode = want;
  resetPids();
  m_spArmPrev = true;            // actuator: the master's ARM flag must be seen off before a request counts
  m_armGestureReleased = false;  // standalone: the arm gesture must be let go first
  setEvent((want == ControlMode::ACTUATOR) ? "actuator mode - setpoints from the chain master"
                                           : "standalone mode - RC frames from the bridge");
}

void FlightController::runActuatorStateMachine(const CanLink& link, uint32_t nowMs)
{
  const chainlink::Setpoint& sp = link.setpoint();
  const bool                 fresh = link.setpointFresh();
  const bool                 armRequest = fresh && ((sp.flags & chainlink::SP_ARM) != 0);
  const float                roll = m_attitude.rollDeg() - m_settings.get().levelRollDeg;
  const float                pitch = m_attitude.pitchDeg() - m_settings.get().levelPitchDeg;

  switch (m_state)
  {
    case FlightState::DISARMED:
    {
      // Arm only on a fresh 0 -> 1 change of the master's ARM flag, so a module that disarmed itself (crash,
      // lost frames) never re-arms on its own while the master still holds the flag
      if (armRequest && !m_spArmPrev)
      {
        const char* block = actuatorArmBlock(link);
        if (block == nullptr)
        {
          arm();
        }
        else
        {
          setEvent(block);
        }
      }
      break;
    }

    case FlightState::ARMED:
    {
      if (!fresh)
      {
        disarm(FlightState::FAILSAFE, "FAILSAFE - chain master lost, motors off");
        break;
      }
      if (!armRequest)
      {
        disarm(FlightState::DISARMED, "disarmed by the chain master");
        break;
      }
      if (sp.throttle > ACTUATOR_THROTTLE_LOW)
      {
        m_throttleLowSinceMs = nowMs;
      }
      else if ((nowMs - m_throttleLowSinceMs) >= m_config.autoDisarmMs)
      {
        disarm(FlightState::DISARMED, "auto disarm (master throttle low)");
        break;
      }
      if ((fabsf(roll) < m_config.crashTiltDeg) && (fabsf(pitch) < m_config.crashTiltDeg))
      {
        m_crashSinceMs = nowMs;
      }
      else if ((nowMs - m_crashSinceMs) >= m_config.crashTimeMs)
      {
        disarm(FlightState::DISARMED, "CRASH - tilt limit, disarmed");
      }
      break;
    }

    case FlightState::FAILSAFE:
    {
      if (fresh && !armRequest)
      {
        m_state = FlightState::DISARMED;
        setEvent("chain master back - disarmed");
      }
      break;
    }

    case FlightState::FAULT:
    default: break;
  }
  // After any gap in the setpoints the flag must be seen off again before a new request counts
  m_spArmPrev = fresh ? armRequest : true;
  m_telemetry.armBlock = (m_state == FlightState::DISARMED) ? actuatorArmBlock(link) : nullptr;
}

const char* FlightController::actuatorArmBlock(const CanLink& link) const
{
  if (m_state == FlightState::FAULT) return NO_ARM_IMU_FAULT;
  if (!m_imu.isCalibrated()) return NO_ARM_GYRO;
  if (!link.setpointFresh()) return NO_ARM_NO_SETPOINTS;
  if (link.setpoint().throttle > ACTUATOR_THROTTLE_LOW) return NO_ARM_MASTER_THROTTLE;
  const float roll = m_attitude.rollDeg() - m_settings.get().levelRollDeg;
  const float pitch = m_attitude.pitchDeg() - m_settings.get().levelPitchDeg;
  if ((fabsf(roll) > m_config.armMaxTiltDeg) || (fabsf(pitch) > m_config.armMaxTiltDeg))
  {
    return NO_ARM_NOT_LEVEL;
  }
  return nullptr;
}

void FlightController::runActuatorControl(const chainlink::Setpoint& sp, bool fresh, float dt)
{
  const bool  armed = isArmed();
  const float roll = m_attitude.rollDeg() - m_settings.get().levelRollDeg;
  const float pitch = m_attitude.pitchDeg() - m_settings.get().levelPitchDeg;
  const float throttle = (armed && fresh) ? constrain(sp.throttle, 0.0f, 1.0f) : 0.0f;

  // Roll on the swivel: the master gives the angle, this module holds it with its own motors (standalone loop)
  const float rollSet = fresh ? clampAbs(sp.rollDeg, m_config.maxAngleDeg) : 0.0f;
  const float rateRoll = clampAbs(sqrtController(rollSet - roll, m_config.angleProll, m_config.angleAccelMaxRoll),
                                  m_config.maxRateRollDps);
  if (!armed || (throttle <= m_config.throttleIEnable))
  {
    m_airborne = false;
  }
  else if (throttle >= m_config.liftoffThrottle)
  {
    m_airborne = true;
  }
  const bool  flying = armed && m_airborne;
  const float gyroRoll = m_gyroFilter[0].apply(m_sample.gyroDps[0]);
  const float gyroPitch = m_gyroFilter[1].apply(m_sample.gyroDps[1]);
  const float gyroYaw = m_gyroFilter[2].apply(m_sample.gyroDps[2]);
  float       cmdRoll = m_pidRoll.update(rateRoll, gyroRoll, dt, flying);
  if (m_config.reverseRoll) cmdRoll = -cmdRoll;

  // Pitch and yaw belong to the master. Its commands have the sense of this module's own pitch / yaw PID outputs
  // and go through the same reversal and smoothing to the servos (no lead, no hover tilt, no gain scaling).
  float cmdPitch = fresh ? clampAbs(sp.tilt, 1.0f) : 0.0f;
  float cmdYaw = fresh ? clampAbs(sp.yaw, 1.0f) : 0.0f;
  if (m_config.reversePitch) cmdPitch = -cmdPitch;
  if (m_config.reverseYaw) cmdYaw = -cmdYaw;
  cmdPitch = m_servoPitchFilter.apply(cmdPitch);
  cmdYaw = m_servoYawFilter.apply(cmdYaw);

  // On the ground at idle the motors must not react (would lift one side), as in standalone
  const float motorRoll = flying ? cmdRoll : 0.0f;
  m_mixer.write({throttle, motorRoll, cmdPitch, cmdYaw}, armed);

  const float rateSet[3] = {rateRoll, 0.0f, 0.0f};
  const float command[3] = {cmdRoll, cmdPitch, cmdYaw};
  const float gyroFilt[3] = {gyroRoll, gyroPitch, gyroYaw};
  fillTelemetry(roll, pitch, rateSet, command, gyroFilt, throttle);
}

void FlightController::trackGyroBias(float dt)
{
  // The gyro zero point creeps as the MPU6050 warms up. While disarmed and truly still, slowly follow it so
  // a fresh zero is in place at every arm. Frozen while armed (the model may be turning on purpose).
  constexpr float STILL_DPS = 1.5f;    // every axis below this (after the current correction)
  constexpr float STILL_G = 0.03f;     // and the accelerometer reads 1 g +- this
  constexpr float STILL_TIME = 1.0f;   // for this long before tracking starts, s
  constexpr float TRACK_TAU_S = 3.0f;  // how fast the correction follows, s

  bool still = (m_state == FlightState::DISARMED);
  for (int i = 0; still && (i < 3); i++)
  {
    still = fabsf(m_sample.gyroDps[i] - m_gyroDrift[i]) < STILL_DPS;
  }
  const float a = sqrtf(m_sample.accelG[0] * m_sample.accelG[0] + m_sample.accelG[1] * m_sample.accelG[1]
                        + m_sample.accelG[2] * m_sample.accelG[2]);
  still = still && (fabsf(a - 1.0f) < STILL_G);

  m_stillTimeS = still ? (m_stillTimeS + dt) : 0.0f;
  if (m_stillTimeS > STILL_TIME)
  {
    const float k = dt / (TRACK_TAU_S + dt);
    for (int i = 0; i < 3; i++)
    {
      m_gyroDrift[i] += k * (m_sample.gyroDps[i] - m_gyroDrift[i]);
    }
  }
}

void FlightController::runStateMachine(const Sticks& sticks, uint32_t nowMs)
{
  const float roll = m_attitude.rollDeg() - m_settings.get().levelRollDeg;
  const float pitch = m_attitude.pitchDeg() - m_settings.get().levelPitchDeg;

  switch (m_state)
  {
    case FlightState::DISARMED:
    {
      if (!sticks.armGesture)
      {
        m_armGestureMs = nowMs;
        m_armGestureReleased = true;
      }
      else if (m_armGestureReleased && ((nowMs - m_armGestureMs) >= m_config.armHoldMs))
      {
        const char* block = armBlockReason(sticks);
        m_armGestureReleased = false;
        if (block == nullptr)
        {
          arm();
        }
        else
        {
          setEvent(block);
        }
      }

      if (!sticks.levelGesture)
      {
        m_levelGestureMs = nowMs;
        m_levelGestureDone = false;
      }
      else if (!m_levelGestureDone && ((nowMs - m_levelGestureMs) >= m_config.levelCalHoldMs))
      {
        m_levelGestureDone = true;
        calibrateLevel();
      }
      break;
    }

    case FlightState::ARMED:
    {
      if (!sticks.valid)
      {
        disarm(FlightState::FAILSAFE, "FAILSAFE - radio lost, motors off");
        break;
      }

      if (!sticks.disarmGesture)
      {
        m_disarmGestureMs = nowMs;
      }
      else if ((nowMs - m_disarmGestureMs) >= m_config.armHoldMs)
      {
        disarm(FlightState::DISARMED, "disarmed (stick)");
        saveHoverTrim();
        break;
      }

      if (!sticks.throttleLow)
      {
        m_throttleLowSinceMs = nowMs;
      }
      else if ((nowMs - m_throttleLowSinceMs) >= m_config.autoDisarmMs)
      {
        disarm(FlightState::DISARMED, "auto disarm (throttle low)");
        saveHoverTrim();
        break;
      }

      if ((fabsf(roll) < m_config.crashTiltDeg) && (fabsf(pitch) < m_config.crashTiltDeg))
      {
        m_crashSinceMs = nowMs;
      }
      else if ((nowMs - m_crashSinceMs) >= m_config.crashTimeMs)
      {
        disarm(FlightState::DISARMED, "CRASH - tilt limit, disarmed");
      }
      break;
    }

    case FlightState::FAILSAFE:
    {
      if (sticks.valid && sticks.throttleLow)
      {
        m_state = FlightState::DISARMED;
        m_armGestureReleased = false;
        setEvent("radio back - disarmed");
      }
      break;
    }

    case FlightState::FAULT:
    default: break;
  }

  m_telemetry.armBlock = (m_state == FlightState::DISARMED) ? armBlockReason(sticks) : nullptr;
}

void FlightController::runControl(const Sticks& sticks, float dt)
{
  const bool  armed = isArmed();
  const float roll = m_attitude.rollDeg() - m_settings.get().levelRollDeg;
  const float pitch = m_attitude.pitchDeg() - m_settings.get().levelPitchDeg;

  // Outer loop: angle -> rate demand
  const float rollSet = sticks.roll * m_config.maxAngleDeg;  // stick right -> right side down
  // stick forward -> nose down, plus the hover offset that keeps the thrust vertical
  const float pitchSet = sticks.pitch * m_config.maxAngleDeg + m_hoverPitchTrimDeg;
  const float rateRoll = clampAbs(sqrtController(rollSet - roll, m_config.angleProll, m_config.angleAccelMaxRoll),
                                  m_config.maxRateRollDps);
  const float ratePitch = clampAbs(sqrtController(pitchSet - pitch, m_config.anglePpitch, m_config.angleAccelMaxPitch),
                                   m_config.maxRatePitchDps);
  // Airborne latch. Sitting on the ground with the motors spooling, the frame cannot respond, so an I term
  // would wind up and tilt the servos 20-25 deg before lift-off; the model then shot forward on take-off.
  if (!armed || (sticks.throttle <= m_config.throttleIEnable))
  {
    m_airborne = false;
  }
  else if (sticks.throttle >= m_config.liftoffThrottle)
  {
    m_airborne = true;
  }
  const bool  flying = armed && m_airborne;
  const float gyroRoll = m_gyroFilter[0].apply(m_sample.gyroDps[0]);
  const float gyroPitch = m_gyroFilter[1].apply(m_sample.gyroDps[1]);
  const float gyroYaw = m_gyroFilter[2].apply(m_sample.gyroDps[2]);

  // Yaw: stick commands a turn rate; stick centred holds the heading (the target stays where the stick let go)
  constexpr float MAX_HEADING_ERROR_DEG = 30.0f;
  if (flying && (sticks.yaw == 0.0f) && (m_config.headingP > 0.0f))
  {
    m_headingErrorDeg = clampAbs(m_headingErrorDeg - gyroYaw * dt, MAX_HEADING_ERROR_DEG);
  }
  else
  {
    m_headingErrorDeg = 0.0f;
  }
  const float rateYaw = -sticks.yaw * m_config.maxYawRateDps  // stick right -> nose right = -yaw
                        + clampAbs(m_config.headingP * m_headingErrorDeg, 0.5f * m_config.maxYawRateDps);
  float       cmdRoll = m_pidRoll.update(rateRoll, gyroRoll, dt, flying);
  float       cmdPitch = m_pidPitch.update(ratePitch, gyroPitch, dt, flying);
  float       cmdYaw = m_pidYaw.update(rateYaw, gyroYaw, dt, flying);
  // A tilted motor turns the model with (thrust x tilt): weak at low throttle, strong at high throttle.
  // Scale the servo commands so the gains act the same at any throttle (ArduPilot vectored thrust scaling).
  if (armed && (m_config.hoverThrottle > 0.0f))
  {
    const float scale = m_config.hoverThrottle / fmaxf(sticks.throttle, 0.01f);
    const float gain = constrain(scale, m_config.servoGainMin, m_config.servoGainMax);
    cmdPitch *= gain;
    cmdYaw *= gain;
  }
  if (m_config.reverseRoll) cmdRoll = -cmdRoll;
  if (m_config.reversePitch) cmdPitch = -cmdPitch;
  if (m_config.reverseYaw) cmdYaw = -cmdYaw;
  // Start the servos at the tilt this model needed in its last steady hover, so the I term does not have to
  // build it up for 2-3 s after every take-off. Faded in like the I term, frozen for the whole flight.
  if (armed && (m_servoPitchFf != 0.0f))
  {
    const float span = m_config.hoverTrimMinThrottle - m_config.throttleIEnable;
    const float fade =
        (span > 0.0f) ? constrain((sticks.throttle - m_config.throttleIEnable) / span, 0.0f, 1.0f) : 1.0f;
    cmdPitch += fade * m_servoPitchFf;
  }
  cmdPitch = m_servoPitchFilter.apply(cmdPitch);
  cmdYaw = m_servoYawFilter.apply(cmdYaw);
  constexpr float STEADY_PITCH_ERROR_DEG = 5.0f;
  constexpr float STEADY_PITCH_RATE_DPS = 15.0f;
  const bool steady = (fabsf(pitchSet - pitch) < STEADY_PITCH_ERROR_DEG) && (fabsf(gyroPitch) < STEADY_PITCH_RATE_DPS);
  updateHoverTrim(cmdPitch, flying ? sticks.throttle : 0.0f, steady, dt);  // never learn on the ground

  // On the ground at idle the motors must not react (would lift one side and tip over)
  const float motorRoll = flying ? cmdRoll : 0.0f;
  // Lead goes last, after hover learning, so the short boosts are not mistaken for a hover tilt
  const float servoPitch = m_servoPitchLead.apply(cmdPitch, dt);
  const float servoYaw = m_servoYawLead.apply(cmdYaw, dt);
  m_mixer.write({sticks.throttle, motorRoll, servoPitch, servoYaw}, armed);

  const float rateSet[3] = {rateRoll, ratePitch, rateYaw};
  const float command[3] = {cmdRoll, cmdPitch, cmdYaw};
  const float gyroFilt[3] = {gyroRoll, gyroPitch, gyroYaw};
  fillTelemetry(roll, pitch, rateSet, command, gyroFilt, sticks.throttle);
}

void FlightController::fillTelemetry(float roll, float pitch, const float (&rateSet)[3], const float (&command)[3],
                                     const float (&gyroFilt)[3], float throttle)
{
  m_telemetry.state = m_state;
  m_telemetry.mode = m_mode;
  m_telemetry.rollDeg = roll;
  m_telemetry.pitchDeg = pitch;
  for (int i = 0; i < 3; i++)
  {
    m_telemetry.gyroDps[i] = m_sample.gyroDps[i];
    m_telemetry.gyroFiltDps[i] = gyroFilt[i];
    m_telemetry.accelG[i] = m_sample.accelG[i];
    m_telemetry.rateSetDps[i] = rateSet[i];
    m_telemetry.command[i] = command[i];
  }
  m_telemetry.throttle = throttle;
  m_telemetry.yawI = m_pidYaw.i();
  m_telemetry.pitchI = m_pidPitch.i();
  m_telemetry.pitchSlewMod = m_pidPitch.slewModifier();
  m_telemetry.yawGyroDriftDps = m_gyroDrift[2];
  m_telemetry.preview = m_mixer.mix({0.5f, command[0], command[1], command[2]}, true);
  m_telemetry.imuErrors = m_imu.errorCount();
  m_telemetry.imuId = m_imu.whoAmI();
  m_telemetry.accelUsed = m_attitude.accelUsed();
  m_telemetry.accelTrust = m_attitude.accelWeight();
  m_telemetry.attBiasDps[0] = -m_attitude.gyroBiasDps(0);  // the filter adds -error, show the error itself
  m_telemetry.attBiasDps[1] = -m_attitude.gyroBiasDps(1);
  m_telemetry.hoverMotorTiltDeg = m_hoverMotorTiltDeg;
  m_telemetry.hoverPitchTrimDeg = m_hoverPitchTrimDeg;
}

void FlightController::updateHoverTrim(float servoPitchCommand, float throttle, bool steady, float dt)
{
  // The tilt rotors sit above the centre of gravity. With the CG a little ahead of or behind the rotor axis,
  // the motors must stay tilted (relative to the body) to balance it: tilt = atan(CG offset / rotor height).
  // That tilt does not depend on the body angle, so a level body means a tilted thrust and a constant push
  // forward or back. Learn the average hover tilt and pitch the body the other way by the same amount:
  // the thrust then points straight up and the drift stops, while the body hangs at a slight angle.
  // Learn only in a steady hover: while swinging, held by hand or manoeuvring the servo tilt is the
  // correction of the moment, not the CG offset, and learning it once gave a wrong 10 deg offset.
  if ((throttle > m_config.hoverTrimMinThrottle) && steady)
  {
    const float tiltDeg = servoPitchCommand * m_config.servoDegPerCommand;  // + = motors tilted forward
    const float k = dt / (m_config.hoverTrimTauS + dt);
    m_hoverMotorTiltDeg += k * (tiltDeg - m_hoverMotorTiltDeg);
    m_hoverLearnS += dt;
  }
  // Motors forward (+) -> nose up (pitch -) by the same angle. Faded in from the I-term throttle up to the
  // learning throttle: on the ground a body pitch demand would only tilt the motors and push at lift-off.
  // Disabled: keep learning (the web page shows it as a CG meter) but do not tilt the body
  if (!m_config.hoverTrimEnabled)
  {
    m_hoverPitchTrimDeg = 0.0f;
    return;
  }
  const float span = m_config.hoverTrimMinThrottle - m_config.throttleIEnable;
  const float fade = (span > 0.0f) ? constrain((throttle - m_config.throttleIEnable) / span, 0.0f, 1.0f) : 1.0f;
  m_hoverPitchTrimDeg = fade * clampAbs(-m_hoverMotorTiltDeg, m_config.hoverTrimMaxDeg);
}

bool FlightController::resetHoverTrim()
{
  if (m_state != FlightState::DISARMED)
  {
    setEvent("hover reset refused: not disarmed");
    return false;
  }
  m_hoverMotorTiltDeg = m_hoverPitchTrimDeg = 0.0f;
  m_hoverLearnS = 0.0f;
  m_settings.setHoverTilt(0.0f);
  const bool ok = m_settings.save();
  if (ok)
  {
    m_hoverSavedDeg = 0.0f;
  }
  setEvent(ok ? "hover balance reset + saved" : "hover reset: flash write failed");
  return ok;
}

void FlightController::saveHoverTrim()
{
  // After a flight long enough to have learned something, and only if it changed: flash wears out
  constexpr float MIN_LEARN_S = 5.0f;
  constexpr float MIN_CHANGE_DEG = 0.3f;
  const bool      learned = m_hoverLearnS >= MIN_LEARN_S;
  m_hoverLearnS = 0.0f;
  if (!learned || (fabsf(m_hoverMotorTiltDeg - m_hoverSavedDeg) < MIN_CHANGE_DEG))
  {
    return;
  }
  m_settings.setHoverTilt(m_hoverMotorTiltDeg);
  if (m_settings.save())
  {
    m_hoverSavedDeg = m_hoverMotorTiltDeg;
  }
}

const char* FlightController::armBlockReason(const Sticks& sticks) const
{
  if (m_state == FlightState::FAULT) return NO_ARM_IMU_FAULT;
  if (!m_imu.isCalibrated()) return NO_ARM_GYRO;
  if (!sticks.valid) return NO_ARM_NO_RADIO;
  if (!sticks.throttleLow) return NO_ARM_THROTTLE;
  if (!m_sticks.centresLocked()) return NO_ARM_CENTRES;
  const float roll = m_attitude.rollDeg() - m_settings.get().levelRollDeg;
  const float pitch = m_attitude.pitchDeg() - m_settings.get().levelPitchDeg;
  if ((fabsf(roll) > m_config.armMaxTiltDeg) || (fabsf(pitch) > m_config.armMaxTiltDeg))
  {
    return NO_ARM_NOT_LEVEL;
  }
  return nullptr;
}

bool FlightController::calibrateLevel()
{
  if (m_state != FlightState::DISARMED)
  {
    setEvent("level cal refused: not disarmed");
    return false;
  }
  m_settings.setLevel(m_attitude.rollDeg(), m_attitude.pitchDeg());
  const bool ok = m_settings.save();
  setEvent(ok ? "level calibrated + saved" : "level cal: flash write failed");
  return ok;
}

void FlightController::forceDisarm(const char* reason)
{
  if (m_state == FlightState::ARMED)
  {
    disarm(FlightState::DISARMED, reason);
  }
}

void FlightController::arm()
{
  resetPids();
  m_servoPitchFf = (m_config.servoHoverFeedForward && (m_config.servoDegPerCommand > 0.0f))
                       ? clampAbs(m_hoverMotorTiltDeg, m_config.hoverTrimMaxDeg) / m_config.servoDegPerCommand
                       : 0.0f;
  m_state = FlightState::ARMED;
  m_disarmGestureMs = millis();
  m_throttleLowSinceMs = millis();
  m_crashSinceMs = millis();
  setEvent("ARMED");
}

void FlightController::disarm(FlightState next, const char* reason)
{
  m_state = next;
  m_armGestureReleased = false;
  resetPids();
  m_mixer.write({0.0f, 0.0f, 0.0f, 0.0f}, false);
  setEvent(reason);
}

void FlightController::resetPids()
{
  m_pidRoll.reset();
  m_pidPitch.reset();
  m_pidYaw.reset();
  m_servoPitchLead.reset();
  m_servoYawLead.reset();
}

void FlightController::setEvent(const char* text)
{
  m_event = text;
  m_eventCount++;
}

void FlightController::setRateGains(uint8_t axis, float p, float i, float d)
{
  PidGains* gains = (axis == 0) ? &m_config.roll : ((axis == 1) ? &m_config.pitch : &m_config.yaw);
  Pid*      pid = (axis == 0) ? &m_pidRoll : ((axis == 1) ? &m_pidPitch : &m_pidYaw);
  gains->kp = p;
  gains->ki = i;
  gains->kd = d;
  pid->configure(*gains, m_config.loopHz);
}

void FlightController::setAngleP(uint8_t axis, float p)
{
  if (axis == 0)
  {
    m_config.angleProll = p;
  }
  else if (axis == 1)
  {
    m_config.anglePpitch = p;
  }
  else
  {
    m_config.headingP = p;
  }
}

const PidGains& FlightController::rateGains(uint8_t axis) const
{
  return (axis == 0) ? m_config.roll : ((axis == 1) ? m_config.pitch : m_config.yaw);
}

StoredGains FlightController::exportGains() const
{
  StoredGains out = {};
  out.valid = true;
  for (uint8_t axis = 0; axis < 3; axis++)
  {
    out.rateP[axis] = rateGains(axis).kp;
    out.rateI[axis] = rateGains(axis).ki;
    out.rateD[axis] = rateGains(axis).kd;
  }
  out.angleP[0] = m_config.angleProll;
  out.angleP[1] = m_config.anglePpitch;
  out.angleP[2] = m_config.headingP;
  return out;
}

void FlightController::applyGains(const StoredGains& gains)
{
  if (!gains.valid)
  {
    return;
  }
  for (uint8_t axis = 0; axis < 3; axis++)
  {
    setRateGains(axis, gains.rateP[axis], gains.rateI[axis], gains.rateD[axis]);
  }
  setAngleP(0, gains.angleP[0]);
  setAngleP(1, gains.angleP[1]);
  setAngleP(2, gains.angleP[2]);
}

void FlightController::setServoLead(float leadS)
{
  m_config.servoLeadS = leadS;
  m_servoPitchLead.configure(leadS, m_config.servoLeadFilterHz, m_config.servoLeadMax, m_config.loopHz);
  m_servoYawLead.configure(leadS, m_config.servoLeadFilterHz, m_config.servoLeadMax, m_config.loopHz);
}

void FlightController::restoreDefaultGains()
{
  m_config = m_defaults;
  configure(m_defaults);
  m_hoverMotorTiltDeg = m_hoverPitchTrimDeg = 0.0f;
  m_settings.setHoverTilt(0.0f);
}

const char* FlightController::stateName(FlightState state)
{
  switch (state)
  {
    case FlightState::DISARMED: return "DISARMED";
    case FlightState::ARMED: return "ARMED";
    case FlightState::FAILSAFE: return "FAILSAFE";
    case FlightState::FAULT: return "FAULT";
  }
  return "?";
}

const char* FlightController::modeName(ControlMode mode)
{
  return (mode == ControlMode::ACTUATOR) ? "ACTUATOR" : "STANDALONE";
}

uint8_t FlightController::armBlockCode(const FlightTelemetry& t)
{
  switch (t.state)
  {
    case FlightState::ARMED: return chainlink::AB_ARMED;
    case FlightState::FAILSAFE: return chainlink::AB_FAILSAFE;
    case FlightState::FAULT: return chainlink::AB_IMU_FAULT;
    default: break;
  }
  const char* b = t.armBlock;
  if (b == nullptr) return chainlink::AB_NONE;
  if (b == NO_ARM_IMU_FAULT) return chainlink::AB_IMU_FAULT;
  if (b == NO_ARM_GYRO) return chainlink::AB_GYRO;
  if (b == NO_ARM_NO_SETPOINTS) return chainlink::AB_NO_SETPOINTS;
  if (b == NO_ARM_MASTER_THROTTLE) return chainlink::AB_MASTER_THROTTLE;
  if (b == NO_ARM_NOT_LEVEL) return chainlink::AB_NOT_LEVEL;
  if (b == NO_ARM_NO_RADIO) return chainlink::AB_NO_RADIO;
  if (b == NO_ARM_THROTTLE) return chainlink::AB_THROTTLE_NOT_LOW;
  if (b == NO_ARM_CENTRES) return chainlink::AB_STICK_CENTRES;
  return chainlink::AB_OTHER;
}
