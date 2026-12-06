#include "ChainMaster.hpp"

#include <Preferences.h>
#include <string.h>

namespace
{
constexpr uint16_t SETTINGS_VERSION = 1;
constexpr uint32_t ARM_HOLD_MS = 1000;
constexpr uint32_t ARMING_TIMEOUT_MS = 400;
constexpr uint32_t AUTO_DISARM_MS = 15000;
constexpr float    STEP_HZ = 1e6f / static_cast<float>(chainlink::SETPOINT_PERIOD_US);

float clampAbs(float v, float limit)
{
  return (v > limit) ? limit : ((v < -limit) ? -limit : v);
}

const char* unitFlags(bool fresh, uint8_t flags)
{
  if (!fresh) return "LOST";
  if (flags & chainlink::TM_FAULT) return "FAULT";
  if (flags & chainlink::TM_FAILSAFE) return "FS";
  if (flags & chainlink::TM_ARMED) return "ARM";
  if (flags & chainlink::TM_READY) return "RDY";
  return "not-ready";
}
}  // namespace

void ChainMaster::begin(CanBus& bus, Print& log)
{
  m_bus = &bus;
  m_log = &log;
  if (!load())
  {
    defaults();
  }
  applyLayout();
  configurePids();
}

void ChainMaster::defaults()
{
  m_set = {};
  m_set.version = SETTINGS_VERSION;
  m_set.chainMode = false;
  m_set.frontUnit = 1;
  m_set.rearUnit = 2;
  m_set.reversedMask = 0;
  m_set.pitchOn = true;
  m_set.yawOn = true;
  m_set.maxThrottle = 0.60f;
  m_set.maxDiff = 0.15f;
  m_set.iEnableThrottle = 0.20f;
  m_set.maxPitchDeg = 15.0f;
  m_set.maxRollDeg = 15.0f;
  m_set.maxYawRateDps = 60.0f;
  m_set.pitchAngleP = 3.0f;
  m_set.maxPitchRateDps = 60.0f;
  // Starting points only: tune on the pitch stand. kp, ki, kd, I limit, output limit, D filter Hz, slew
  m_set.pitchRate = {0.0020f, 0.0020f, 0.00005f, 0.08f, 0.15f, 20.0f, 0.0f};
  m_set.yawRate = {0.0040f, 0.0020f, 0.0f, 0.30f, 0.60f, 20.0f, 0.0f};
}

bool ChainMaster::load()
{
  Preferences prefs;
  if (!prefs.begin("chain", true))
  {
    return false;  // nothing stored yet
  }
  ChainSettings stored = {};
  const size_t  n = prefs.getBytes("set", &stored, sizeof(stored));
  prefs.end();
  const bool unitsOk = (stored.frontUnit >= 1) && (stored.frontUnit <= chainlink::MAX_UNIT) && (stored.rearUnit >= 1)
                       && (stored.rearUnit <= chainlink::MAX_UNIT) && (stored.frontUnit != stored.rearUnit);
  // Settings saved before fields were appended are shorter: keep them, the new fields stay 0
  const bool sizeOk = (n == sizeof(stored)) || (n == offsetof(ChainSettings, pitchTrimDeg))
                      || (n == offsetof(ChainSettings, yawReversed));
  if (!sizeOk || (stored.version != SETTINGS_VERSION) || !unitsOk)
  {
    return false;
  }
  m_set = stored;
  return true;
}

bool ChainMaster::save()
{
  Preferences prefs;
  if (!prefs.begin("chain", false))
  {
    return false;
  }
  const size_t n = prefs.putBytes("set", &m_set, sizeof(m_set));
  prefs.end();
  return n == sizeof(m_set);
}

void ChainMaster::applyLayout()
{
  const uint8_t ids[UNITS] = {m_set.frontUnit, m_set.rearUnit};
  for (uint8_t i = 0; i < UNITS; i++)
  {
    Unit& u = m_units[i];
    if (u.id != ids[i])
    {
      u = Unit();  // different module: forget its telemetry
      u.id = ids[i];
    }
    u.position = (i == 0) ? 1 : -1;
    u.reversed = (m_set.reversedMask & (1u << u.id)) != 0;
  }
}

void ChainMaster::configurePids()
{
  m_pidPitch.configure(m_set.pitchRate, STEP_HZ);
  m_pidYaw.configure(m_set.yawRate, STEP_HZ);
}

void ChainMaster::onFrame(const twai_message_t& message, uint32_t nowUs)
{
  if (message.extd || message.rtr)
  {
    return;
  }
  for (Unit& u : m_units)
  {
    if ((u.id != 0) && (message.identifier == chainlink::ID_CONFIG_REPLY + u.id))
    {
      chainlink::ConfigMsg reply;
      if (!chainlink::decode(message.data, message.data_length_code, reply))
      {
        return;
      }
      static const char* const OPS[] = {"?", "get", "set", "save", "level cal", "gyro cal", "defaults"};
      static const char* const STATUS[] = {"ok", "unknown setting", "refused: armed", "out of range", "FAILED"};
      const char* op = (reply.op <= chainlink::CFG_DEFAULTS) ? OPS[reply.op] : "?";
      const char* status = (reply.status <= chainlink::CFG_FAILED) ? STATUS[reply.status] : "?";
      if (reply.key < chainlink::KEY_COUNT)
      {
        u.params[reply.key] = reply.value;
        u.paramMask |= (1u << reply.key);
        snprintf(u.reply, sizeof(u.reply), "%s %s = %.6g %s", op, chainlink::configKeyName(reply.key), reply.value,
                 status);
      }
      else
      {
        snprintf(u.reply, sizeof(u.reply), "%s %s", op, status);
      }
      // Reading many settings is quiet; changes and errors go to the log
      if ((reply.op != chainlink::CFG_GET) || (reply.status != chainlink::CFG_OK))
      {
        m_log->printf("[U%u] %s\n", u.id, u.reply);
      }
      return;
    }
    if ((u.id != 0) && (message.identifier == chainlink::ID_OUTPUTS + u.id))
    {
      if (chainlink::decode(message.data, message.data_length_code, u.out))
      {
        u.outUs = nowUs;
      }
      return;
    }
    if ((u.id != 0) && (message.identifier == chainlink::ID_STATUS + u.id))
    {
      if (chainlink::decode(message.data, message.data_length_code, u.status))
      {
        u.statusUs = nowUs;
      }
      return;
    }
    if ((u.id == 0) || (message.identifier != chainlink::ID_TELEMETRY + u.id))
    {
      continue;
    }
    chainlink::Telemetry tm;
    if (!chainlink::decode(message.data, message.data_length_code, tm))
    {
      return;
    }
    if (u.frames > 0)
    {
      u.missed += static_cast<uint8_t>((tm.seq - u.tm.seq - 1) & 0x0F);
    }
    u.tm = tm;
    u.lastUs = nowUs;
    u.frames++;
    return;
  }
}

ChainMaster::Body ChainMaster::estimate() const
{
  // The modules measure in their own frame, rolled on the swivel by their roll angle (and turned round if mounted
  // nose to the back). Their pitch angle is the line's elevation whatever the roll; the rates are rotated back.
  Body body = {};
  for (const Unit& u : m_units)
  {
    if (!u.fresh)
    {
      continue;
    }
    const float s = u.reversed ? -1.0f : 1.0f;
    const float phi = u.tm.rollDeg * DEG_TO_RAD;
    const float c = cosf(phi);
    const float sn = sinf(phi);
    body.pitchDeg += s * u.tm.pitchDeg;
    body.pitchRateDps += s * (c * u.tm.pitchRateDps - sn * u.tm.yawRateDps);
    body.yawRateDps += sn * u.tm.pitchRateDps + c * u.tm.yawRateDps;
    body.units++;
  }
  if (body.units > 0)
  {
    body.pitchDeg /= body.units;
    body.pitchRateDps /= body.units;
    body.yawRateDps /= body.units;
    body.valid = true;
  }
  return body;
}

void ChainMaster::service(uint32_t nowUs)
{
  const float dt = (m_lastServiceUs == 0) ? 0.0f : constrain(static_cast<float>(nowUs - m_lastServiceUs) * 1e-6f, 0.0f, 0.1f);
  m_lastServiceUs = nowUs;
  for (Unit& u : m_units)
  {
    // signed: a frame taken after nowUs was read counts as fresh
    u.fresh = (u.frames > 0)
              && (static_cast<int32_t>(nowUs - u.lastUs) <= static_cast<int32_t>(chainlink::TELEMETRY_TIMEOUT_US));
    u.statusFresh = (u.statusUs != 0) && (static_cast<int32_t>(nowUs - u.statusUs) <= 1000000);
    u.outFresh = (u.outUs != 0) && (static_cast<int32_t>(nowUs - u.outUs) <= 200000);
  }
  m_body = estimate();
  if (m_body.valid)
  {
    // Heading: integrated yaw rate. No magnetometer or camera, so it drifts a little every minute.
    m_headingDeg += m_body.yawRateDps * dt;
    m_headingDeg -= 360.0f * floorf((m_headingDeg + 180.0f) / 360.0f);
  }
  if ((nowUs - m_fpsUs) >= 1000000)
  {
    m_fpsUs = nowUs;
    for (Unit& u : m_units)
    {
      u.fps = u.frames - u.framesAtFps;
      u.framesAtFps = u.frames;
    }
  }
  // Settings queue: one request every 2 ms
  if ((m_outCount > 0) && ((nowUs - m_lastOutUs) >= 2000))
  {
    const Pending& p = m_outbox[m_outHead];
    uint8_t        data[chainlink::BYTES];
    chainlink::encode(p.msg, data);
    if (m_bus->send(chainlink::ID_CONFIG_REQUEST + p.unit, data, sizeof(data)))
    {
      m_outHead = static_cast<uint8_t>((m_outHead + 1) % OUTBOX);
      m_outCount--;
    }
    m_lastOutUs = nowUs;
  }
}

bool ChainMaster::moduleRequest(uint8_t unit, uint8_t op, uint8_t key, float value)
{
  if ((unit < 1) || (unit > chainlink::MAX_UNIT) || (m_outCount >= OUTBOX))
  {
    return false;
  }
  Pending& p = m_outbox[(m_outHead + m_outCount) % OUTBOX];
  p.unit = unit;
  p.msg = {};
  p.msg.op = op;
  p.msg.key = key;
  p.msg.value = value;
  p.msg.tag = m_outTag++;
  m_outCount++;
  return true;
}

ChainMaster::Unit* ChainMaster::findUnit(uint8_t id)
{
  for (Unit& u : m_units)
  {
    if (u.id == id)
    {
      return &u;
    }
  }
  return nullptr;
}

const char* ChainMaster::stateName() const
{
  return (m_state == State::ARMED) ? "ARMED" : ((m_state == State::ARMING) ? "ARMING" : "DISARMED");
}

void ChainMaster::step(const MasterSticks& sticks, uint32_t nowUs)
{
  const float dt = (m_lastStepUs == 0) ? (1.0f / STEP_HZ)
                                       : constrain(static_cast<float>(nowUs - m_lastStepUs) * 1e-6f, 0.001f, 0.05f);
  m_lastStepUs = nowUs;
  const Body body = m_body;  // service() ran just before, in the same loop
  runArming(sticks);

  // ---- Loops of the joined body ----
  const bool  active = (m_state == State::ARMED);
  const float collective = active ? sticks.throttle * m_set.maxThrottle : 0.0f;
  // On the ground at idle nothing may react: no thrust shift and no I terms until the collective is up
  const bool flying = active && (collective >= m_set.iEnableThrottle);
  float      uPitch = 0.0f;
  float      uYaw = 0.0f;
  // stick forward -> nose down; the trim cancels a steady drift (no position sensor yet)
  m_pitchSetDeg = (sticks.valid ? sticks.pitch * m_set.maxPitchDeg : 0.0f) + m_set.pitchTrimDeg;
  if (m_set.pitchOn && body.valid)
  {
    const float rateSet = clampAbs(m_set.pitchAngleP * (m_pitchSetDeg - body.pitchDeg), m_set.maxPitchRateDps);
    uPitch = m_pidPitch.update(rateSet, body.pitchRateDps, dt, flying);  // + = more nose-down moment needed
  }
  else
  {
    m_pidPitch.reset();
  }
  if (m_set.yawOn && body.valid)
  {
    const float rateSet = sticks.valid ? -sticks.yaw * m_set.maxYawRateDps : 0.0f;  // stick right -> nose right
    uYaw = m_pidYaw.update(rateSet, body.yawRateDps, dt, flying);  // + = nose-left moment, as the modules' yaw
  }
  else
  {
    m_pidYaw.reset();
  }
  // stick right -> right side down, plus the trim
  const float rollDeg = (sticks.valid ? sticks.roll * m_set.maxRollDeg : 0.0f) + m_set.rollTrimDeg;
  m_rollSetDeg = rollDeg;

  // ---- Setpoints ----
  const uint8_t flags = (m_state != State::DISARMED) ? chainlink::SP_ARM : 0;
  for (Unit& u : m_units)
  {
    // Nose down needs the front module to push less and the rear module more
    const float shift = clampAbs(-static_cast<float>(u.position) * uPitch, m_set.maxDiff);
    u.preview = 0.5f + shift;
    u.sp.seq = m_seq;
    u.sp.flags = flags;
    u.sp.throttle = active ? constrain(collective + (flying ? shift : 0.0f), 0.0f, 1.0f) : 0.0f;
    u.sp.tilt = 0.0f;  // rotors upright: forward motion comes from pitching the whole line
    // The yaw axis is the same for a module mounted nose to the back; yrev flips the sense for all modules
    u.sp.yaw = m_set.yawReversed ? -uYaw : uYaw;
    u.sp.rollDeg = (u.reversed ? -1.0f : 1.0f) * rollDeg;
    uint8_t data[chainlink::BYTES];
    chainlink::encode(u.sp, data);
    if (!m_bus->send(chainlink::ID_SETPOINT + u.id, data, sizeof(data)))
    {
      m_sendFails++;
    }
  }
  m_seq = static_cast<uint8_t>((m_seq + 1) & 0x0F);
  m_collective = collective;
  m_uPitch = uPitch;
  m_uYaw = uYaw;
}

void ChainMaster::runArming(const MasterSticks& sticks)
{
  const uint32_t nowMs = millis();
  switch (m_state)
  {
    case State::DISARMED:
    {
      if (!sticks.armGesture)
      {
        m_gestureMs = nowMs;
        m_armReleased = true;
      }
      else if (m_armReleased && ((nowMs - m_gestureMs) >= ARM_HOLD_MS))
      {
        m_armReleased = false;
        const char* block = armBlock(sticks);
        if (block != nullptr)
        {
          event(block);
        }
        else
        {
          m_pidPitch.reset();
          m_pidYaw.reset();
          m_state = State::ARMING;
          m_armingMs = nowMs;
          event("arming both modules ...");
        }
      }
      break;
    }

    case State::ARMING:
    {
      if (!sticks.valid)
      {
        disarm("radio lost while arming");
        break;
      }
      bool all = true;
      for (const Unit& u : m_units)
      {
        all = all && u.fresh && ((u.tm.flags & chainlink::TM_ARMED) != 0);
      }
      if (all)
      {
        m_state = State::ARMED;
        m_disarmGestureMs = nowMs;
        m_throttleLowMs = nowMs;
        event("ARMED - both modules armed");
      }
      else if ((nowMs - m_armingMs) > ARMING_TIMEOUT_MS)
      {
        disarm("a module did not arm - its console says why");
      }
      break;
    }

    case State::ARMED:
    {
      if (!sticks.valid)
      {
        disarm("FAILSAFE - radio lost, disarmed");
        break;
      }
      for (const Unit& u : m_units)
      {
        if (!u.fresh)
        {
          snprintf(m_text, sizeof(m_text), "unit %u lost (no telemetry) - disarmed", u.id);
          disarm(m_text);
          return;
        }
        if ((u.tm.flags & chainlink::TM_ARMED) == 0)
        {
          snprintf(m_text, sizeof(m_text), "unit %u disarmed itself - disarmed all", u.id);
          disarm(m_text);
          return;
        }
      }
      if (!sticks.disarmGesture)
      {
        m_disarmGestureMs = nowMs;
      }
      else if ((nowMs - m_disarmGestureMs) >= ARM_HOLD_MS)
      {
        disarm("disarmed (stick)");
        break;
      }
      if (!sticks.throttleLow)
      {
        m_throttleLowMs = nowMs;
      }
      else if ((nowMs - m_throttleLowMs) >= AUTO_DISARM_MS)
      {
        disarm("auto disarm (throttle low)");
      }
      break;
    }
  }
}

const char* ChainMaster::armBlock(const MasterSticks& sticks)
{
  if (!m_set.chainMode) return "no arm: not in chain mode";
  if (m_inhibit != nullptr) return m_inhibit;
  if (!sticks.valid) return "no arm: no radio / receiver failsafe";
  if (!sticks.throttleLow) return "no arm: throttle not low";
  for (const Unit& u : m_units)
  {
    if (!u.fresh)
    {
      snprintf(m_text, sizeof(m_text), "no arm: unit %u not on the bus (no telemetry)", u.id);
      return m_text;
    }
    if ((u.tm.flags & chainlink::TM_READY) == 0)
    {
      snprintf(m_text, sizeof(m_text), "no arm: unit %u not ready: %s", u.id,
               u.statusFresh ? chainlink::armBlockText(u.status.block) : unitFlags(true, u.tm.flags));
      return m_text;
    }
  }
  return nullptr;
}

void ChainMaster::disarm(const char* reason)
{
  const bool wasActive = (m_state != State::DISARMED);
  m_state = State::DISARMED;
  m_armReleased = false;
  m_pidPitch.reset();
  m_pidYaw.reset();
  if (wasActive || (reason != nullptr && strncmp(reason, "KILL", 4) == 0))
  {
    event(reason);
  }
}

void ChainMaster::event(const char* text)
{
  strncpy(m_lastEvent, text, sizeof(m_lastEvent) - 1);
  m_lastEvent[sizeof(m_lastEvent) - 1] = '\0';
  m_log->printf("[chain] %s\n", text);
}

bool ChainMaster::canChangeLayout(const MasterSticks& sticks)
{
  if (m_state != State::DISARMED)
  {
    m_log->println("refused: disarm first");
    return false;
  }
  return true;
}

bool ChainMaster::setValue(const char* key, float v)
{
  struct Entry
  {
    const char* name;
    float*      value;
    float       lo;
    float       hi;
    bool        pid;
  };
  const Entry entries[] = {
      {"thr", &m_set.maxThrottle, 0.0f, 1.0f, false},
      {"diff", &m_set.maxDiff, 0.0f, 0.4f, false},
      {"ion", &m_set.iEnableThrottle, 0.0f, 0.8f, false},
      {"mp", &m_set.maxPitchDeg, 0.0f, 30.0f, false},
      {"mr", &m_set.maxRollDeg, 0.0f, 30.0f, false},
      {"my", &m_set.maxYawRateDps, 0.0f, 180.0f, false},
      {"pa", &m_set.pitchAngleP, 0.0f, 10.0f, false},
      {"pr", &m_set.maxPitchRateDps, 0.0f, 180.0f, false},
      {"pt", &m_set.pitchTrimDeg, -10.0f, 10.0f, false},  // trims: allowed while armed (set while hovering)
      {"rt", &m_set.rollTrimDeg, -10.0f, 10.0f, false},
      {"pp", &m_set.pitchRate.kp, 0.0f, 0.1f, true},
      {"pi", &m_set.pitchRate.ki, 0.0f, 0.1f, true},
      {"pd", &m_set.pitchRate.kd, 0.0f, 0.01f, true},
      {"pil", &m_set.pitchRate.iLimit, 0.0f, 0.4f, true},
      {"pout", &m_set.pitchRate.outLimit, 0.0f, 0.4f, true},
      {"yp", &m_set.yawRate.kp, 0.0f, 0.1f, true},
      {"yi", &m_set.yawRate.ki, 0.0f, 0.1f, true},
      {"yd", &m_set.yawRate.kd, 0.0f, 0.01f, true},
      {"yil", &m_set.yawRate.iLimit, 0.0f, 1.0f, true},
      {"yout", &m_set.yawRate.outLimit, 0.0f, 1.0f, true},
  };
  for (const Entry& e : entries)
  {
    if (strcmp(key, e.name) == 0)
    {
      *e.value = constrain(v, e.lo, e.hi);
      if (e.pid)
      {
        configurePids();  // restarts the I terms
      }
      m_log->printf("%s = %.6g (not saved: type save)\n", e.name, *e.value);
      return true;
    }
  }
  return false;
}

bool ChainMaster::command(const char* line, const MasterSticks& sticks)
{
  char buf[64];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  char* cmd = strtok(buf, " \t");
  if (cmd == nullptr)
  {
    return false;
  }
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");

  if ((strcmp(cmd, "k") == 0) || (strcmp(cmd, "kill") == 0))
  {
    disarm("KILL from the console - disarmed");
    return true;
  }
  if (strcmp(cmd, "m") == 0)
  {
    char* a3 = strtok(nullptr, " \t");
    char* a4 = strtok(nullptr, " \t");
    return moduleCommand(a1, a2, a3, a4);
  }
  if ((strcmp(cmd, "heading") == 0) && (a1 != nullptr) && (strcmp(a1, "0") == 0))
  {
    m_headingDeg = 0.0f;
    m_log->println("heading reset to 0");
    return true;
  }
  if (strcmp(cmd, "mode") == 0)
  {
    if ((a1 == nullptr) || ((strcmp(a1, "chain") != 0) && (strcmp(a1, "single") != 0)))
    {
      m_log->println("usage: mode chain | mode single");
      return true;
    }
    const bool chain = (strcmp(a1, "chain") == 0);
    if (chain == m_set.chainMode)
    {
      m_log->printf("already in %s mode\n", a1);
      return true;
    }
    if (m_state != State::DISARMED)
    {
      m_log->println("refused: disarm first");
      return true;
    }
    if (sticks.valid && !sticks.throttleLow)
    {
      m_log->println("refused: throttle not low (a module flying by itself would lose its radio)");
      return true;
    }
    m_set.chainMode = chain;
    const bool saved = save();
    event(chain ? "CHAIN mode: the bridge is the master; disarmed modules switch to actuator mode"
                : "SINGLE mode: RC frames, every module flies itself");
    if (!saved)
    {
      m_log->println("(mode not saved to flash)");
    }
    return true;
  }
  if ((strcmp(cmd, "g") == 0) || (strcmp(cmd, "show") == 0))
  {
    printSettings();
    return true;
  }
  if (strcmp(cmd, "save") == 0)
  {
    m_log->println(save() ? "settings saved" : "save FAILED");
    return true;
  }
  if (strcmp(cmd, "defaults") == 0)
  {
    if (canChangeLayout(sticks))
    {
      const bool chain = m_set.chainMode;
      defaults();
      m_set.chainMode = chain;
      applyLayout();
      configurePids();
      m_log->println("defaults loaded (not saved: type save)");
    }
    return true;
  }
  if (strcmp(cmd, "swap") == 0)
  {
    if (canChangeLayout(sticks))
    {
      const uint8_t front = m_set.frontUnit;
      m_set.frontUnit = m_set.rearUnit;
      m_set.rearUnit = front;
      applyLayout();
      m_log->printf("front unit %u, rear unit %u (not saved: type save)\n", m_set.frontUnit, m_set.rearUnit);
    }
    return true;
  }
  if (strcmp(cmd, "units") == 0)
  {
    const int front = (a1 != nullptr) ? atoi(a1) : 0;
    const int rear = (a2 != nullptr) ? atoi(a2) : 0;
    if ((front < 1) || (front > chainlink::MAX_UNIT) || (rear < 1) || (rear > chainlink::MAX_UNIT) || (front == rear))
    {
      m_log->println("usage: units <front> <rear>   (BICOPTER_UNIT numbers 1..15, different)");
      return true;
    }
    if (canChangeLayout(sticks))
    {
      m_set.frontUnit = static_cast<uint8_t>(front);
      m_set.rearUnit = static_cast<uint8_t>(rear);
      applyLayout();
      m_log->printf("front unit %u, rear unit %u (not saved: type save)\n", m_set.frontUnit, m_set.rearUnit);
    }
    return true;
  }
  if (strcmp(cmd, "rev") == 0)
  {
    const int unit = (a1 != nullptr) ? atoi(a1) : 0;
    if ((unit < 1) || (unit > chainlink::MAX_UNIT))
    {
      m_log->println("usage: rev <unit>   (toggles: module mounted with its nose to the back)");
      return true;
    }
    if (canChangeLayout(sticks))
    {
      m_set.reversedMask ^= static_cast<uint8_t>(1u << unit);
      applyLayout();
      m_log->printf("unit %d %s (not saved: type save)\n", unit,
                    (m_set.reversedMask & (1u << unit)) ? "nose to the BACK" : "nose to the front");
    }
    return true;
  }
  if (strcmp(cmd, "trim") == 0)
  {
    // Relative, so quick button presses on the panel add up: trim p +0.25 | trim r -0.25 | trim 0 (both to 0)
    if ((a1 != nullptr) && (strcmp(a1, "0") == 0))
    {
      m_set.pitchTrimDeg = 0.0f;
      m_set.rollTrimDeg = 0.0f;
    }
    else if ((a1 != nullptr) && (a2 != nullptr) && ((a1[0] == 'p') || (a1[0] == 'r')))
    {
      float& trim = (a1[0] == 'p') ? m_set.pitchTrimDeg : m_set.rollTrimDeg;
      trim = constrain(trim + static_cast<float>(atof(a2)), -10.0f, 10.0f);
    }
    else
    {
      m_log->println("usage: trim p <+-deg> | trim r <+-deg> | trim 0");
      return true;
    }
    m_log->printf("trims: pitch %+.2f deg, roll %+.2f deg (not saved: type save)\n", m_set.pitchTrimDeg,
                  m_set.rollTrimDeg);
    return true;
  }
  if (strcmp(cmd, "set") == 0)
  {
    if ((a1 == nullptr) || (a2 == nullptr))
    {
      m_log->println("usage: set <key> <value>   (g lists the keys)");
      return true;
    }
    if (strcmp(a1, "yaw") == 0)
    {
      // Allowed while armed (testing): off = no yaw reaction at all, the servos get no yaw command
      m_set.yawOn = atoi(a2) != 0;
      m_log->printf("yaw loop %s (not saved: type save)\n", m_set.yawOn ? "ON" : "OFF");
      return true;
    }
    if (strcmp(a1, "yrev") == 0)
    {
      if (canChangeLayout(sticks))  // disarmed only: flipping it in flight would turn the loop into a runaway
      {
        m_set.yawReversed = (atoi(a2) != 0) ? 1 : 0;
        m_pidYaw.reset();
        m_log->printf("yaw output %s (not saved: type save) - check by hand: nose left -> rotors tilt AGAINST it\n",
                      m_set.yawReversed ? "REVERSED" : "normal");
      }
      return true;
    }
    if (strcmp(a1, "pitch") == 0)
    {
      if (canChangeLayout(sticks))
      {
        m_set.pitchOn = atoi(a2) != 0;
        m_log->printf("pitch loop %s (not saved: type save)\n", m_set.pitchOn ? "ON" : "OFF");
      }
      return true;
    }
    if (!setValue(a1, static_cast<float>(atof(a2))))
    {
      m_log->println("unknown key (g lists them)");
    }
    return true;
  }
  return false;
}

bool ChainMaster::moduleCommand(char* unitText, char* what, char* key, char* value)
{
  const int unit = (unitText != nullptr) ? atoi(unitText) : 0;
  Unit*     u = findUnit(static_cast<uint8_t>(unit));
  if (u == nullptr)
  {
    m_log->printf("usage: m <unit> refresh|get KEY|set KEY VALUE|save|level|gyro|defaults   (units %u, %u)\n",
                  m_units[0].id, m_units[1].id);
    return true;
  }
  bool queued = true;
  if ((what == nullptr) || (strcmp(what, "show") == 0))
  {
    m_log->printf("U%u settings:", u->id);
    for (uint8_t k = 0; k < chainlink::KEY_COUNT; k++)
    {
      if (u->paramMask & (1u << k))
      {
        m_log->printf(" %s %.6g", chainlink::configKeyName(k), u->params[k]);
      }
      else
      {
        m_log->printf(" %s ?", chainlink::configKeyName(k));
      }
    }
    m_log->printf("\n  last reply: %s\n", u->reply[0] ? u->reply : "-");
    return true;
  }
  if (strcmp(what, "refresh") == 0)
  {
    for (uint8_t k = 0; k < chainlink::KEY_COUNT; k++)
    {
      queued = moduleRequest(u->id, chainlink::CFG_GET, k) && queued;
    }
  }
  else if ((strcmp(what, "get") == 0) || (strcmp(what, "set") == 0))
  {
    const uint8_t k = (key != nullptr) ? chainlink::configKeyFromName(key) : static_cast<uint8_t>(chainlink::K_NONE);
    const bool    set = (strcmp(what, "set") == 0);
    if ((k == chainlink::K_NONE) || (set && (value == nullptr)))
    {
      m_log->println("keys: rp ri rd ra (roll P I D angle) pp pi pd pa (pitch) yp yi yd ya (yaw, ya = heading P)"
                     " tl tr (servo trims us) lr lp (level, read only)");
      return true;
    }
    queued = moduleRequest(u->id, set ? chainlink::CFG_SET : chainlink::CFG_GET, k,
                           set ? static_cast<float>(atof(value)) : 0.0f);
  }
  else if (strcmp(what, "save") == 0)
  {
    queued = moduleRequest(u->id, chainlink::CFG_SAVE);
  }
  else if (strcmp(what, "level") == 0)
  {
    queued = moduleRequest(u->id, chainlink::CFG_LEVEL) && moduleRequest(u->id, chainlink::CFG_GET, chainlink::K_LEVEL_ROLL_DEG)
             && moduleRequest(u->id, chainlink::CFG_GET, chainlink::K_LEVEL_PITCH_DEG);
  }
  else if (strcmp(what, "gyro") == 0)
  {
    queued = moduleRequest(u->id, chainlink::CFG_GYRO);
  }
  else if (strcmp(what, "defaults") == 0)
  {
    queued = moduleRequest(u->id, chainlink::CFG_DEFAULTS);
    for (uint8_t k = 0; k < chainlink::KEY_COUNT; k++)
    {
      queued = moduleRequest(u->id, chainlink::CFG_GET, k) && queued;
    }
  }
  else
  {
    m_log->println("usage: m <unit> refresh|get KEY|set KEY VALUE|save|level|gyro|defaults");
    return true;
  }
  if (!queued)
  {
    m_log->println("settings queue full, try again");
  }
  return true;
}

void ChainMaster::printHelp() const
{
  m_log->println("chain master:");
  m_log->println("  mode chain | mode single   switch (disarmed, throttle low); saved");
  m_log->println("  k                          kill: disarm at once");
  m_log->println("  g                          show settings      save / defaults");
  m_log->println("  set <key> <value>          e.g. set pp 0.002  (keys in g; pitch/yaw 0|1 switch a loop)");
  m_log->println("  units <front> <rear>       which modules     swap   rev <unit> (nose to the back)");
  m_log->println("  m <unit> [refresh|get K|set K V|save|level|gyro|defaults]   a module's settings over CAN");
  m_log->println("  heading 0                  reset the integrated heading");
  m_log->println("  set yaw 0|1                yaw loop off/on, also while armed (the panel's yaw loop button)");
  m_log->println("  set yrev 0|1               invert the yaw command to the modules (disarmed)");
  m_log->println("  set pt|rt <deg>            pitch / roll trim, also while armed: drifts forward -> pt lower,");
  m_log->println("                             drifts right -> rt lower; then save");
}

void ChainMaster::printSettings() const
{
  const bool r1 = (m_set.reversedMask & (1u << m_set.frontUnit)) != 0;
  const bool r2 = (m_set.reversedMask & (1u << m_set.rearUnit)) != 0;
  m_log->printf("mode %s | front unit %u (%s), rear unit %u (%s) | pitch loop %s, yaw loop %s\n",
                m_set.chainMode ? "CHAIN" : "SINGLE", m_set.frontUnit, r1 ? "nose back" : "nose front",
                m_set.rearUnit, r2 ? "nose back" : "nose front", m_set.pitchOn ? "on" : "OFF",
                m_set.yawOn ? "on" : "OFF");
  m_log->printf("limits: thr %.2f diff %.2f ion %.2f | sticks: mp %.0f deg, mr %.0f deg, my %.0f deg/s\n",
                m_set.maxThrottle, m_set.maxDiff, m_set.iEnableThrottle, m_set.maxPitchDeg, m_set.maxRollDeg,
                m_set.maxYawRateDps);
  m_log->printf("trims: pt %+.2f deg (+ = nose down) | rt %+.2f deg (+ = right side down)\n", m_set.pitchTrimDeg,
                m_set.rollTrimDeg);
  m_log->printf("pitch: pa %.2f pr %.0f | pp %.5f pi %.5f pd %.6f pil %.3f pout %.3f\n", m_set.pitchAngleP,
                m_set.maxPitchRateDps, m_set.pitchRate.kp, m_set.pitchRate.ki, m_set.pitchRate.kd,
                m_set.pitchRate.iLimit, m_set.pitchRate.outLimit);
  m_log->printf("yaw:   yp %.5f yi %.5f yd %.6f yil %.3f yout %.3f | output %s\n", m_set.yawRate.kp,
                m_set.yawRate.ki, m_set.yawRate.kd, m_set.yawRate.iLimit, m_set.yawRate.outLimit,
                m_set.yawReversed ? "REVERSED (yrev 1)" : "normal");
}

void ChainMaster::printStatus(uint32_t nowUs)
{
  const float window = (m_statusUs == 0) ? 0.0f : static_cast<float>(nowUs - m_statusUs) * 1e-6f;
  m_statusUs = nowUs;
  const char* state = (m_state == State::ARMED) ? "ARMED" : ((m_state == State::ARMING) ? "ARMING" : "DISARMED");
  char        body[96];
  if (m_body.valid)
  {
    snprintf(body, sizeof(body), "pitch %+5.1f (set %+5.1f) q %+6.1f r %+6.1f", m_body.pitchDeg, m_pitchSetDeg,
             m_body.pitchRateDps, m_body.yawRateDps);
  }
  else
  {
    snprintf(body, sizeof(body), "no attitude (no module telemetry)");
  }
  m_log->printf("CHAIN %s thr %.2f | %s | shift %+.3f yaw %+.2f", state, m_collective, body, m_uPitch, m_uYaw);
  (void)window;
  for (Unit& u : m_units)
  {
    const float rate = static_cast<float>(u.fps);
    m_log->printf(" | U%u %s %s p%+.1f r%+.1f %.0f/s", u.id, (u.position > 0) ? "front" : "rear",
                  unitFlags(u.fresh, u.tm.flags), u.tm.pitchDeg, u.tm.rollDeg, rate);
  }
  if (m_state == State::DISARMED)
  {
    m_log->printf(" | at half throttle: U%u %.2f U%u %.2f", m_units[0].id, m_units[0].preview, m_units[1].id,
                  m_units[1].preview);
  }
  if (m_sendFails > 0)
  {
    m_log->printf(" | %lu setpoints not sent", static_cast<unsigned long>(m_sendFails));
  }
  m_log->println();
}
