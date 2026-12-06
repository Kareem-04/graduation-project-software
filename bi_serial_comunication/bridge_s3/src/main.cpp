/**
 * @file   main.cpp
 * @brief  Receiver bridge and CAN master of the SAAR chain: measures the 4 stick channels of a FlySky FS-iA6B, drives
 *         the chain's joint servos, and drives the thrust modules over the CAN bus. Two boards (platformio.ini):
 *
 *   env s3_supermini (ESP32-S3 SuperMini, the bridge in use)    env esp32_wroom (ESP32-WROOM-32U, the first bridge)
 *     Receiver CH1 roll, CH2 pitch, CH3 throttle, CH4 yaw          GPIO 8, 9, 10, 11      GPIO 33, 32, 35, 34
 *     CAN TX -> MCP2551 TXD / RX <- RXD (10k/20k divider)          GPIO 43 / 44           GPIO 25 / 26
 *     Joint servos (pulses held from the console, saved)           GPIO 2-7 (6 servos)    none
 *     LED                                                          RGB on GPIO 48         blue LED on GPIO 2
 *   Console: the S3's own USB port / the WROOM's USB-UART chip, 115200.
 *   GND: every module's GND, the transceivers' GND, the receiver GND and the servo supply GND.
 *
 * Two modes (console: mode single / mode chain, saved in flash):
 *   single  one RC frame (ID 0x080, ../common/RcLink) every 10 ms to every module; each module flies itself.
 *   chain   the bridge is the master of the joined modules (lib/ChainMaster, ../common/ChainLink): it reads the
 *           sticks, runs the pitch and yaw loops of the joined body and sends each module a setpoint every 5 ms.
 *           Arm with throttle low + yaw right for 1 s (both modules must be ready), disarm with yaw left, or type k.
 *
 * CAN runs at 250 kbit/s on every node (rclink::CAN_KBPS): a node on another rate turns every frame into errors and
 * sends the other side bus-off. 500 kbit/s gave ~1 error per 10 frames on the chain's wiring, 250 kbit/s none.
 *
 * Control panel (lib/BridgeWeb): join WiFi "SAAR-Bridge" (password saar12345), open http://192.168.4.1. It shows both
 * modules, the body estimate (pitch, rates, drifting heading), the chain's shape from the joint servo pulses
 * (lib/ShapeEstimator), and sets everything the console sets, the modules' own settings over CAN included.
 *
 * LED: on (red on the RGB) = chain armed, slow blink = receiver ok, fast blink = receiver lost.
 */
#include <Arduino.h>
#include <stdarg.h>
#include "BridgeLog.hpp"
#include "BridgeWeb.hpp"
#include "CanBus.hpp"
#include "ChainMaster.hpp"
#include "FlightRecorder.hpp"
#include "JointServos.hpp"
#include "RcLink.hpp"
#include "RcPwmInput.hpp"
#include "ShapeEstimator.hpp"

namespace
{
#if defined(BRIDGE_S3_SUPERMINI)
constexpr char    BOARD_NAME[] = "ESP32-S3 SuperMini";
constexpr uint8_t RC_PINS[] = {8, 9, 10, 11, 12, 13};  // CH1..CH6 (CH5/CH6 shown on the panel only)
constexpr int     PIN_CAN_TX = 43;
constexpr int     PIN_CAN_RX = 44;
constexpr uint8_t PIN_LED = 48;
constexpr bool    LED_RGB = true;  // WS2812 on the SuperMini
constexpr uint8_t JOINT_PINS[] = {2, 3, 4, 5, 6, 7};
constexpr uint8_t JOINT_COUNT = sizeof(JOINT_PINS);
#else
constexpr char    BOARD_NAME[] = "ESP32-WROOM-32U";
constexpr uint8_t RC_PINS[] = {33, 32, 35, 34};  // CH1..CH4
constexpr int     PIN_CAN_TX = 25;
constexpr int     PIN_CAN_RX = 26;
constexpr uint8_t PIN_LED = 2;  // the blue LED on most WROOM dev boards
constexpr bool    LED_RGB = false;
constexpr uint8_t JOINT_PINS[] = {0};  // none on this board
constexpr uint8_t JOINT_COUNT = 0;
#endif

constexpr uint8_t  CH_ROLL = 0, CH_PITCH = 1, CH_THROTTLE = 2, CH_YAW = 3;
constexpr uint32_t RC_TIMEOUT_US = 100000;  // FS-iA6B pulses every ~20 ms
constexpr uint32_t SEND_PERIOD_MS = 10;     // single mode: 100 RC frames per second

// Stick handling in chain mode, the same numbers the modules use (module_c3/include/Config.hpp)
constexpr int32_t STICK_CENTRE_US = 1500;
constexpr int32_t STICK_MIN_US = 1000;
constexpr int32_t STICK_MAX_US = 2000;
constexpr int32_t DEADBAND_US = 10;  // roll/pitch (the modules learn the centre, the bridge keeps 1500: centre trims)
constexpr int32_t YAW_DEADBAND_US = 75;
constexpr int32_t THROTTLE_LOW_US = 1100;
constexpr int32_t THROTTLE_MAX_US = 1950;
constexpr int32_t FAILSAFE_THROTTLE_US = 975;  // below this the receiver is in its failsafe
constexpr int32_t YAW_ARM_US = 1800;
constexpr int32_t YAW_DISARM_US = 1150;

constexpr char    WIFI_SSID[] = "SAAR-Bridge";
constexpr char    WIFI_PASSWORD[] = "saar12345";  // at least 8 characters
constexpr uint8_t WIFI_CHANNEL = 1;                // the modules' old pages used 6 and 11

RcPwmInput     receiver;
CanBus         can;
ChainMaster    master;
JointServos    joints;
BridgeLog      logOut;  // console answers: USB console + the panel's log
BridgeWeb      web;
ShapeEstimator shape;
FlightRecorder recorder;  // black box: every flight at 50 Hz, the last two downloadable from the panel
uint32_t       s_rcSent = 0;
char           s_json[BridgeWeb::STATE_SIZE];  // control panel state, see buildState()
size_t         s_jsonLength = 0;
char        s_line[64];
uint8_t     s_lineLength = 0;

bool anyArmed();

void setLed(bool on, uint8_t r, uint8_t g, uint8_t b)
{
  static int32_t last = -1;
  const int32_t  now = on ? ((r << 16) | (g << 8) | b) : 0;
  if (now == last)
  {
    return;  // the RGB LED takes ~30 us per write
  }
  last = now;
  if (LED_RGB)
  {
    constexpr uint8_t DIM = 16;
    rgbLedWrite(PIN_LED, r / DIM, g / DIM, b / DIM);
  }
  else
  {
    digitalWrite(PIN_LED, on ? HIGH : LOW);
  }
}

float stickToUnit(uint16_t pulseUs, int32_t deadband)
{
  const int32_t us = constrain(static_cast<int32_t>(pulseUs), STICK_MIN_US, STICK_MAX_US);
  const int32_t offset = us - STICK_CENTRE_US;
  float         value = 0.0f;
  if (offset > deadband)
  {
    value = static_cast<float>(offset - deadband) / static_cast<float>(STICK_MAX_US - STICK_CENTRE_US - deadband);
  }
  else if (offset < -deadband)
  {
    value = static_cast<float>(offset + deadband) / static_cast<float>(STICK_CENTRE_US - STICK_MIN_US - deadband);
  }
  return constrain(value, -1.0f, 1.0f);
}

MasterSticks readSticks()
{
  MasterSticks s = {};
  const int32_t throttleUs = receiver.pulseUs(CH_THROTTLE);
  const int32_t yawUs = receiver.pulseUs(CH_YAW);
  s.valid = !receiver.signalLost() && (throttleUs >= FAILSAFE_THROTTLE_US);
  if (!s.valid)
  {
    s.throttleLow = true;  // neutral commands, no gestures
    return s;
  }
  s.roll = stickToUnit(receiver.pulseUs(CH_ROLL), DEADBAND_US);
  s.pitch = stickToUnit(receiver.pulseUs(CH_PITCH), DEADBAND_US);
  s.yaw = stickToUnit(static_cast<uint16_t>(yawUs), YAW_DEADBAND_US);
  s.throttleLow = throttleUs < THROTTLE_LOW_US;
  s.throttle = s.throttleLow ? 0.0f
                             : constrain(static_cast<float>(throttleUs - THROTTLE_LOW_US)
                                             / static_cast<float>(THROTTLE_MAX_US - THROTTLE_LOW_US),
                                         0.0f, 1.0f);
  s.armGesture = s.throttleLow && (yawUs > YAW_ARM_US);
  s.disarmGesture = s.throttleLow && (yawUs < YAW_DISARM_US);
  return s;
}

void printJoints()
{
  if (joints.count() == 0)
  {
    logOut.println("no joint servos on this board");
    return;
  }
  logOut.print("joints:");
  for (uint8_t i = 0; i < joints.count(); i++)
  {
    logOut.printf("  %u: %u us (GPIO%u)", i + 1, joints.pulseUs(i), joints.pin(i));
  }
  logOut.println();
  logOut.println(joints.rcMode() ? "joint source: RC - servos 1-3 follow CH5, 4-6 follow CH6 (joint rc off: console)"
                                 : "joint source: console (joint rc on: servos 1-3 follow CH5, 4-6 follow CH6)");
}

/**
 * RC mode: servos 1-3 (GPIO 2, 3, 4) take receiver CH5's pulse, servos 4-6 (GPIO 5, 6, 7) CH6's. A channel that is
 * not pulsing leaves its servos where they are. Small changes (receiver jitter) are not written.
 */
void applyJointRc()
{
  constexpr uint8_t  CH5 = 4;
  constexpr uint8_t  CH6 = 5;
  constexpr uint16_t MIN_CHANGE_US = 3;
  if (!joints.rcMode() || (joints.count() == 0))
  {
    return;
  }
  for (uint8_t i = 0; i < joints.count(); i++)
  {
    const uint8_t ch = (i < 3) ? CH5 : CH6;
    if ((ch >= receiver.count()) || !receiver.channelLive(ch))
    {
      continue;
    }
    const uint16_t us = constrain(receiver.pulseUs(ch), JointServos::MIN_US, JointServos::MAX_US);
    const int32_t  change = static_cast<int32_t>(us) - static_cast<int32_t>(joints.pulseUs(i));
    if ((change >= MIN_CHANGE_US) || (change <= -static_cast<int32_t>(MIN_CHANGE_US)))
    {
      joints.set(i, us);
    }
  }
}

void printHelp()
{
  logOut.printf("---- RC bridge / CAN master (%s) ----\n", BOARD_NAME);
  logOut.println("  h                     this help");
  logOut.println("  joint                 show the joint servo pulses");
  logOut.println("  joint <n|all> <us>    set joint servo n (1..6) or all, 800..2200 us, moves at once (disarmed)");
  logOut.println("  joint save            keep the joint pulses after a reboot");
  logOut.println("  rec                   flight recorder: saved flights, download links   rec clear: delete them");
  master.printHelp();
}

/** @return true if the line was a joint command. */
bool jointCommand(const char* line)
{
  if (strncmp(line, "joint", 5) != 0)
  {
    return false;
  }
  char buf[64];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  strtok(buf, " \t");
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");
  if (a1 == nullptr)
  {
    printJoints();
    return true;
  }
  if (strcmp(a1, "save") == 0)
  {
    logOut.println(joints.save() ? "joint pulses and source saved" : "joint save FAILED");
    return true;
  }
  if (strcmp(a1, "rc") == 0)
  {
    if ((a2 == nullptr) || ((strcmp(a2, "on") != 0) && (strcmp(a2, "off") != 0)))
    {
      logOut.println("usage: joint rc on | joint rc off");
      return true;
    }
    if (master.armed())
    {
      logOut.println("refused: disarm first (switching the source can jump the joints)");
      return true;
    }
    joints.setRcMode(strcmp(a2, "on") == 0);
    printJoints();
    logOut.println("(not saved: joint save)");
    return true;
  }
  if (joints.rcMode())
  {
    logOut.println("refused: the joints follow CH5 / CH6 - type joint rc off to set them from here");
    return true;
  }
  if (master.armed())
  {
    logOut.println("refused: disarm first (moving a joint changes the shape)");
    return true;
  }
  const int us = (a2 != nullptr) ? atoi(a2) : 0;
  if ((us < JointServos::MIN_US) || (us > JointServos::MAX_US))
  {
    logOut.printf("usage: joint <n|all> <us>, %u..%u us\n", JointServos::MIN_US, JointServos::MAX_US);
    return true;
  }
  if (strcmp(a1, "all") == 0)
  {
    for (uint8_t i = 0; i < joints.count(); i++)
    {
      joints.set(i, static_cast<uint16_t>(us));
    }
  }
  else if (!joints.set(static_cast<uint8_t>(atoi(a1) - 1), static_cast<uint16_t>(us)))
  {
    logOut.printf("no joint servo %s (1..%u)\n", a1, joints.count());
    return true;
  }
  printJoints();
  logOut.println("(not saved: joint save)");
  return true;
}

/** One command line, from the USB console or the control panel: same commands, same answers. */
void executeLine(const char* line, const MasterSticks& sticks)
{
  if (strcmp(line, "json") == 0)
  {
    // The control panel's last state (debugging). In pieces: the USB output buffer holds 1 KB and drops the rest.
    for (size_t i = 0; i < s_jsonLength; i += 256)
    {
      const size_t   n = min(static_cast<size_t>(256), s_jsonLength - i);
      const uint32_t t0 = millis();
      while ((Serial.availableForWrite() < static_cast<int>(n)) && ((millis() - t0) < 200))
      {
        delay(1);
      }
      Serial.write(reinterpret_cast<const uint8_t*>(s_json) + i, n);
    }
    Serial.println();
    return;
  }
  // Flash writes stall both CPU cores for up to ~50 ms: the master loop would freeze in flight
  const bool flashWrite = (strcmp(line, "save") == 0) || (strcmp(line, "joint save") == 0)
                          || (strcmp(line, "shape save") == 0) || (strcmp(line, "rec clear") == 0)
                          || (strncmp(line, "mode ", 5) == 0);  // mode is saved too
  if (flashWrite && anyArmed())
  {
    logOut.println("refused while armed: saving to flash freezes the loops - land and disarm, then save");
    return;
  }
  if (!jointCommand(line) && !shape.command(line, logOut) && !recorder.command(line)
      && !master.command(line, sticks))
  {
    printHelp();
  }
}

void handleConsole(const MasterSticks& sticks)
{
  while (Serial.available() > 0)
  {
    const char c = static_cast<char>(Serial.read());
    if ((c != '\n') && (c != '\r'))
    {
      if (s_lineLength < sizeof(s_line) - 1)
      {
        s_line[s_lineLength++] = c;
      }
      continue;
    }
    if (s_lineLength == 0)
    {
      continue;
    }
    s_line[s_lineLength] = '\0';
    s_lineLength = 0;
    executeLine(s_line, sticks);
  }
}

// ---- Control panel state (JSON, published to BridgeWeb a few times a second) ----

void jadd(const char* format, ...)
{
  if (s_jsonLength >= sizeof(s_json) - 1)
  {
    return;
  }
  va_list args;
  va_start(args, format);
  const int n = vsnprintf(s_json + s_jsonLength, sizeof(s_json) - s_jsonLength, format, args);
  va_end(args);
  if (n > 0)
  {
    s_jsonLength = min(sizeof(s_json) - 1, s_jsonLength + static_cast<size_t>(n));
  }
}

/** JSON numbers: NaN / inf are not valid JSON, send null. */
void jnum(float v, const char* format = "%.3f")
{
  if (isfinite(v))
  {
    jadd(format, v);
  }
  else
  {
    jadd("null");
  }
}

const char* unitFlagText(const ChainMaster::Unit& u)
{
  if (!u.fresh) return "LOST";
  if (u.tm.flags & chainlink::TM_FAULT) return "FAULT";
  if (u.tm.flags & chainlink::TM_FAILSAFE) return "FS";
  if (u.tm.flags & chainlink::TM_ARMED) return "ARM";
  if (u.tm.flags & chainlink::TM_READY) return "RDY";
  return "not ready";
}

void buildState(const MasterSticks& sticks)
{
  s_jsonLength = 0;
  const twai_status_info_t& st = can.status();
  const ChainSettings&      cs = master.settings();
  const ChainMaster::Body&  b = master.body();
  jadd("{\"mode\":\"%s\",\"state\":\"%s\",\"rx\":{\"ok\":%d,\"ch\":[", cs.chainMode ? "chain" : "single",
       master.stateName(), receiver.signalLost() ? 0 : 1);
  for (uint8_t i = 0; i < receiver.count(); i++)
  {
    jadd("%s%u", i ? "," : "", receiver.pulseUs(i));
  }
  // Per channel: pulsing now (the widths above keep their last value after the pulses stop), and the last raw
  // width even if it was rejected (0 = no edges at all, out of 800-2200 = noise or a wrong pin)
  jadd("],\"live\":[");
  for (uint8_t i = 0; i < receiver.count(); i++)
  {
    jadd("%s%d", i ? "," : "", receiver.channelLive(i) ? 1 : 0);
  }
  jadd("],\"raw\":[");
  for (uint8_t i = 0; i < receiver.count(); i++)
  {
    jadd("%s%u", i ? "," : "", receiver.rawUs(i));
  }
  // Arming checklist: what the arm gesture needs right now (chain mode)
  const char*   why = master.chainMode() ? master.armCheck(sticks) : "single mode: each module arms by itself";
  const int32_t yawUs = receiver.pulseUs(CH_YAW);
  jadd("]},\"arm\":{\"chain\":%d,\"radio\":%d,\"thrLow\":%d,\"thrUs\":%u,\"yawUs\":%ld,\"gesture\":%d,\"why\":\"%s\"},",
       cs.chainMode ? 1 : 0, sticks.valid ? 1 : 0, (sticks.valid && sticks.throttleLow) ? 1 : 0,
       receiver.pulseUs(CH_THROTTLE), static_cast<long>(yawUs), sticks.armGesture ? 1 : 0,
       (why != nullptr) ? why : "");
  jadd("\"can\":{\"st\":\"%s\",\"tec\":%lu,\"rec\":%lu,\"err\":%lu,\"fails\":%lu},", can.stateName(),
       static_cast<unsigned long>(st.tx_error_counter), static_cast<unsigned long>(st.rx_error_counter),
       static_cast<unsigned long>(st.bus_error_count), static_cast<unsigned long>(master.sendFails()));
  jadd("\"body\":{\"ok\":%d,\"p\":", b.valid ? 1 : 0);
  jnum(b.pitchDeg, "%.2f");
  jadd(",\"ps\":");
  jnum(master.pitchSetDeg(), "%.1f");
  jadd(",\"q\":");
  jnum(b.pitchRateDps, "%.1f");
  jadd(",\"r\":");
  jnum(b.yawRateDps, "%.1f");
  jadd(",\"h\":");
  jnum(master.headingDeg(), "%.1f");
  jadd("},\"out\":{\"thr\":%.3f,\"shift\":%.4f,\"yaw\":%.3f},\"units\":[", master.collective(), master.pitchShift(),
       master.yawCommand());
  for (uint8_t i = 0; i < ChainMaster::UNITS; i++)
  {
    const ChainMaster::Unit& u = master.unit(i);
    jadd("%s{\"id\":%u,\"pos\":\"%s\",\"rev\":%d,\"fl\":\"%s\",\"p\":%.2f,\"ro\":%.1f,\"q\":%.1f,\"r\":%.1f,\"fps\":%lu,"
         "\"pm\":%lu,\"par\":[",
         i ? "," : "", u.id, (u.position > 0) ? "front" : "rear", u.reversed ? 1 : 0, unitFlagText(u), u.tm.pitchDeg,
         u.tm.rollDeg, u.tm.pitchRateDps, u.tm.yawRateDps, static_cast<unsigned long>(u.fps),
         static_cast<unsigned long>(u.paramMask));
    for (uint8_t k = 0; k < chainlink::KEY_COUNT; k++)
    {
      jadd(k ? "," : "");
      jnum(u.params[k], "%.6g");
    }
    char reply[sizeof(u.reply)];
    for (size_t c = 0; c < sizeof(reply); c++)
    {
      reply[c] = ((u.reply[c] == '"') || (u.reply[c] == '\\')) ? '\'' : u.reply[c];
    }
    reply[sizeof(reply) - 1] = '\0';
    jadd("],\"rep\":\"%s\",\"md\":\"%s\",\"blk\":\"%s\",\"loop\":%u,\"gyro\":%d,\"o\":[%u,%u,%u,%u],\"rf\":%.2f}", reply,
         u.statusFresh ? (u.status.mode ? "actuator" : "standalone") : "-",
         u.statusFresh ? chainlink::armBlockText(u.status.block) : "no status (not on the bus or old firmware)",
         u.statusFresh ? u.status.loopHz : 0, (u.statusFresh && (u.status.flags & 1)) ? 1 : 0,
         u.outFresh ? u.out.escLeftUs : 0, u.outFresh ? u.out.escRightUs : 0, u.outFresh ? u.out.servoLeftUs : 0,
         u.outFresh ? u.out.servoRightUs : 0, u.outFresh ? u.out.rollDeg : u.tm.rollDeg);
  }
  jadd("],\"jrc\":%d,\"joints\":[", joints.rcMode() ? 1 : 0);
  for (uint8_t i = 0; i < joints.count(); i++)
  {
    jadd("%s%u", i ? "," : "", joints.pulseUs(i));
  }
  const ShapeSettings& ss = shape.settings();
  jadd("],\"shape\":{\"len\":%.3f,\"pts\":[", ss.linkLengthM);
  for (uint8_t i = 0; i <= shape.links(); i++)
  {
    jadd("%s[%.3f,%.3f,%.3f]", i ? "," : "", shape.points()[i][0], shape.points()[i][1], shape.points()[i][2]);
  }
  jadd("],\"jy\":[");
  for (uint8_t j = 0; j < shape.links(); j++)
  {
    jadd("%s%.1f", j ? "," : "", shape.jointYawDeg(j));
  }
  jadd("],\"jp\":[");
  for (uint8_t j = 0; j < shape.links(); j++)
  {
    jadd("%s%.1f", j ? "," : "", shape.jointPitchDeg(j));
  }
  jadd("],\"map\":[");
  for (uint8_t i = 0; i < ShapeEstimator::SERVOS; i++)
  {
    const ServoMap& m = ss.servo[i];
    jadd("%s[%u,%u,%u,%.4f]", i ? "," : "", m.joint, m.axis, m.centreUs, m.degPerUs);
  }
  jadd("]},\"set\":{\"thr\":%.2f,\"diff\":%.2f,\"ion\":%.2f,\"mp\":%.1f,\"mr\":%.1f,\"my\":%.0f,\"pa\":%.2f,\"pr\":%.0f,",
       cs.maxThrottle, cs.maxDiff, cs.iEnableThrottle, cs.maxPitchDeg, cs.maxRollDeg, cs.maxYawRateDps, cs.pitchAngleP,
       cs.maxPitchRateDps);
  jadd("\"pp\":%.6g,\"pi\":%.6g,\"pd\":%.6g,\"pil\":%.3f,\"pout\":%.3f,\"yp\":%.6g,\"yi\":%.6g,\"yd\":%.6g,\"yil\":%.3f,"
       "\"yout\":%.3f,\"pitch\":%d,\"yaw\":%d,\"front\":%u,\"rear\":%u,\"pt\":%.2f,\"rt\":%.2f,\"yrev\":%u},",
       cs.pitchRate.kp, cs.pitchRate.ki, cs.pitchRate.kd, cs.pitchRate.iLimit, cs.pitchRate.outLimit, cs.yawRate.kp,
       cs.yawRate.ki, cs.yawRate.kd, cs.yawRate.iLimit, cs.yawRate.outLimit, cs.pitchOn ? 1 : 0, cs.yawOn ? 1 : 0,
       cs.frontUnit, cs.rearUnit, cs.pitchTrimDeg, cs.rollTrimDeg, cs.yawReversed);
  // Flight recorder: state and the saved flights with their summaries
  jadd("\"rec\":{\"st\":\"%s\",\"pct\":%u,\"sec\":%.1f,\"cap\":%.0f,\"fl\":[", recorder.stateName(),
       recorder.savePercent(), recorder.recordedSeconds(), recorder.capacitySeconds());
  bool first = true;
  for (uint8_t i = 0; i < FlightRecorder::FILES; i++)
  {
    const rec::FlightInfo& f = recorder.flight(i);
    if (!f.valid)
    {
      continue;
    }
    char why[sizeof(f.endReason)];
    for (size_t c = 0; c < sizeof(why); c++)
    {
      why[c] = ((f.endReason[c] == '"') || (f.endReason[c] == '\\')) ? '\'' : f.endReason[c];
    }
    why[sizeof(why) - 1] = '\0';
    const rec::Summary& m = f.summary;
    jadd("%s{\"f\":%u,\"no\":%lu,\"dur\":%.1f,\"fly\":%.1f,\"cut\":%d,\"why\":\"%s\",\"ps\":%.2f,\"rs\":%.2f,"
         "\"bp\":%.2f,\"yr\":%.1f,\"sh\":%.4f,\"yc\":%.3f,\"col\":%.3f,\"u\":[",
         first ? "" : ",", i, static_cast<unsigned long>(f.flightNo), f.durationMs * 0.001f,
         static_cast<float>(m.flyingSamples) / rec::RATE_HZ, f.dropped ? 1 : 0, why, m.pitchSetDeg, m.rollSetDeg,
         m.bodyPitchDeg, m.yawRateDps, m.pitchShift, m.yawCmd, m.collective);
    for (uint8_t u = 0; u < rec::UNITS; u++)
    {
      const rec::UnitSummary& us = m.unit[u];
      jadd("%s{\"id\":%u,\"ro\":%.2f,\"p\":%.2f,\"sl\":%.0f,\"sr\":%.0f,\"ed\":%.1f}", u ? "," : "", f.unitId[u],
           us.rollDeg, us.pitchDeg, us.servoLeftUs, us.servoRightUs, us.escDiffUs);
    }
    jadd("]}");
    first = false;
  }
  jadd("]}}");
}

// ---- Flight recorder ----

int16_t toI16(float v, float scale)
{
  const float r = roundf(v * scale);
  return static_cast<int16_t>(constrain(r, -32767.0f, 32767.0f));
}

/** The master or any module is armed (single mode: the modules arm themselves). */
bool anyArmed()
{
  if (master.active())
  {
    return true;
  }
  for (uint8_t i = 0; i < ChainMaster::UNITS; i++)
  {
    const ChainMaster::Unit& u = master.unit(i);
    if (u.fresh && (u.tm.flags & chainlink::TM_ARMED))
    {
      return true;
    }
  }
  return false;
}

/** Settings snapshot at the start of a flight. */
void fillRecHeader(rec::Header& h)
{
  h.settings = master.settings();
  for (uint8_t i = 0; i < ChainMaster::UNITS; i++)
  {
    const ChainMaster::Unit& u = master.unit(i);
    h.unitId[i] = u.id;
    h.unitPos[i] = (u.position > 0) ? 1 : 0;
    memcpy(h.unitParams[i], u.params, sizeof(h.unitParams[i]));
    h.unitParamMask[i] = u.paramMask;
  }
}

rec::Sample buildSample(const MasterSticks& sticks, bool armed)
{
  const ChainSettings&     cs = master.settings();
  const ChainMaster::Body& b = master.body();
  rec::Sample              s = {};
  s.stickRoll = toI16(sticks.roll, 1000.0f);
  s.stickPitch = toI16(sticks.pitch, 1000.0f);
  s.stickYaw = toI16(sticks.yaw, 1000.0f);
  s.stickThrottle = toI16(sticks.throttle, 1000.0f);
  s.collective = toI16(master.collective(), 10000.0f);
  s.pitchSetCdeg = toI16(master.pitchSetDeg(), 100.0f);
  s.rollSetCdeg = toI16(master.rollSetDeg(), 100.0f);
  s.bodyPitchCdeg = toI16(b.valid ? b.pitchDeg : 0.0f, 100.0f);
  s.bodyQDdps = toI16(b.pitchRateDps, 10.0f);
  s.bodyRDdps = toI16(b.yawRateDps, 10.0f);
  s.headingDdeg = toI16(master.headingDeg(), 10.0f);
  s.pitchShift = toI16(master.pitchShift(), 10000.0f);
  s.yawCmd = toI16(master.yawCommand(), 10000.0f);
  s.pitchTrimCdeg = toI16(cs.pitchTrimDeg, 100.0f);
  s.rollTrimCdeg = toI16(cs.rollTrimDeg, 100.0f);
  s.state = master.armed() ? 2 : (master.active() ? 1 : (armed ? 2 : 0));
  // Flying: thrust up, so the averages are not spoilt by the time on the ground
  const float thrust = master.active() ? master.collective() : sticks.throttle;
  const bool  flying = armed && (thrust >= cs.iEnableThrottle);
  s.flags = (sticks.valid ? 0x01 : 0) | (flying ? 0x02 : 0) | (b.valid ? 0x04 : 0) | (cs.chainMode ? 0x08 : 0);
  for (uint8_t i = 0; i < ChainMaster::UNITS; i++)
  {
    const ChainMaster::Unit& u = master.unit(i);
    rec::UnitSample&         us = s.unit[i];
    us.pitchCdeg = toI16(u.tm.pitchDeg, 100.0f);
    us.rollCdeg = toI16(u.outFresh ? u.out.rollDeg : u.tm.rollDeg, 100.0f);
    us.qDdps = toI16(u.tm.pitchRateDps, 10.0f);
    us.rDdps = toI16(u.tm.yawRateDps, 10.0f);
    us.throttle = static_cast<uint16_t>(constrain(u.sp.throttle, 0.0f, 1.0f) * 10000.0f);
    if (u.outFresh)
    {
      us.escLeftUs = u.out.escLeftUs;
      us.escRightUs = u.out.escRightUs;
      us.servoLeftUs = u.out.servoLeftUs;
      us.servoRightUs = u.out.servoRightUs;
    }
    us.flags = static_cast<uint8_t>((u.tm.flags & 0x0F) | (u.fresh ? 0x80 : 0));
  }
  return s;
}

void sendRcFrame(bool lost)
{
  static uint8_t seq = 0;
  rclink::Frame  frame;
  frame.seq = seq++;
  for (uint8_t i = 0; i < rclink::CHANNELS; i++)
  {
    frame.channelUs[i] = receiver.pulseUs(i);
  }
  frame.flags = lost ? rclink::FLAG_RX_LOST : 0;
  uint8_t data[rclink::CAN_BYTES];
  rclink::encodeCan(frame, data);
  if (can.send(rclink::CAN_ID_RC, data, sizeof(data)))
  {
    s_rcSent++;
  }
}

void printSingleStatus()
{
  const twai_status_info_t& st = can.status();
  Serial.printf("SINGLE CH1 %4u  CH2 %4u  CH3 %4u  CH4 %4u  %s | CAN %s tec %lu rec %lu bus err %lu sent %lu full %lu%s\n",
                receiver.pulseUs(0), receiver.pulseUs(1), receiver.pulseUs(2), receiver.pulseUs(3),
                receiver.signalLost() ? "RX LOST" : "rx ok", can.stateName(),
                static_cast<unsigned long>(st.tx_error_counter), static_cast<unsigned long>(st.rx_error_counter),
                static_cast<unsigned long>(st.bus_error_count), static_cast<unsigned long>(s_rcSent),
                static_cast<unsigned long>(can.queueFull()), can.noAcknowledge() ? " | no module acknowledging" : "");
}
}  // namespace

void setup()
{
  Serial.setTxBufferSize(1024);  // status lines never block the 200 Hz master loop
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);  // native USB: never block when no terminal is connected
#endif
  if (!LED_RGB)
  {
    pinMode(PIN_LED, OUTPUT);
  }
  const bool jointsOk = joints.begin(JOINT_PINS, JOINT_COUNT);  // early: the joints hold their pulses from boot on
  const bool capture = receiver.begin(RC_PINS, sizeof(RC_PINS), RC_TIMEOUT_US);
  // tx queue 8: two setpoints go out every 5 ms in chain mode
  const bool canOk = can.begin(PIN_CAN_TX, PIN_CAN_RX, rclink::CAN_KBPS, 32, 8);
  logOut.begin(Serial);
  master.begin(can, logOut);
  const bool recOk = recorder.begin(logOut);  // after the log; may format the flash once (a few seconds)
  web.setDownload(
      "/api/rec", [](WebServer& server, void* context) { static_cast<FlightRecorder*>(context)->streamCsv(server); },
      &recorder);
  shape.begin(ChainMaster::UNITS);
  const bool webOk = web.begin(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL, logOut);
  delay(200);
  Serial.printf("control panel: %s - WiFi '%s' (password %s), http://192.168.4.1\n", webOk ? "on" : "FAILED TO START",
                WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("\nRC bridge / CAN master (%s): CH1-4 on GPIO %u %u %u %u (%s)\n", BOARD_NAME, RC_PINS[0], RC_PINS[1],
                RC_PINS[2], RC_PINS[3], capture ? "hardware capture" : "pin interrupts");
  Serial.printf("CAN %s: %lu kbit/s, TX GPIO%d, RX GPIO%d\n", canOk ? "started" : "FAILED TO START",
                static_cast<unsigned long>(rclink::CAN_KBPS), PIN_CAN_TX, PIN_CAN_RX);
  if (JOINT_COUNT > 0)
  {
    if (!jointsOk)
    {
      Serial.println("JOINT SERVO OUTPUTS FAILED TO START");
    }
    printJoints();
  }
  if (!recOk)
  {
    Serial.println("FLIGHT RECORDER NOT AVAILABLE");
  }
  master.printSettings();
  Serial.println("type h for help");
}

void loop()
{
  static uint32_t nextRcMs = millis();
  static uint32_t nextStepUs = micros();
  static uint32_t nextPrintMs = millis();

  receiver.update();
  can.service();
  twai_message_t message;
  int            budget = 32;
  while ((budget-- > 0) && can.receive(message))
  {
    master.onFrame(message, micros());
  }
  master.service(micros());

  const MasterSticks sticks = readSticks();
  handleConsole(sticks);
  char webLine[BridgeWeb::LINE_SIZE];
  while (web.takeCommand(webLine))
  {
    logOut.printf("> %s\n", webLine);
    executeLine(webLine, sticks);
  }
  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();

  // Flight recorder: a sample every 20 ms; the flash is only written while nothing is armed, and arming waits
  // for it
  const bool armedNow = anyArmed();
  static uint32_t nextRecMs = 0;
  if (static_cast<int32_t>(nowMs - nextRecMs) >= 0)
  {
    nextRecMs = nowMs + (1000 / rec::RATE_HZ);
    recorder.record(buildSample(sticks, armedNow), armedNow, master.lastEvent(), fillRecHeader);
  }
  recorder.service(!armedNow);

  // Joint servos from CH5 / CH6 (RC mode), at the receiver's own rate
  static uint32_t nextJointMs = 0;
  if (static_cast<int32_t>(nowMs - nextJointMs) >= 0)
  {
    nextJointMs = nowMs + 20;
    applyJointRc();
  }
  master.setArmInhibit(recorder.armInhibit());

  // Control panel: shape from the joint pulses, then the state snapshot, 5 times a second
  static uint32_t nextPanelMs = 0;
  if (static_cast<int32_t>(nowMs - nextPanelMs) >= 0)
  {
    nextPanelMs = nowMs + 200;
    uint16_t pulses[ShapeEstimator::SERVOS] = {};
    for (uint8_t i = 0; i < joints.count() && i < ShapeEstimator::SERVOS; i++)
    {
      pulses[i] = joints.pulseUs(i);
    }
    const ChainMaster::Body& b = master.body();
    shape.update(pulses, joints.count(), b.valid ? b.pitchDeg : 0.0f, master.headingDeg());
    buildState(sticks);
    web.publish(s_json);
  }

  if (master.chainMode())
  {
    if (static_cast<int32_t>(nowUs - nextStepUs) >= 0)
    {
      nextStepUs += chainlink::SETPOINT_PERIOD_US;
      if (static_cast<int32_t>(nowUs - nextStepUs) > static_cast<int32_t>(chainlink::SETPOINT_PERIOD_US))
      {
        nextStepUs = nowUs + chainlink::SETPOINT_PERIOD_US;  // fell behind: no burst of catch-up steps
      }
      master.step(sticks, nowUs);
    }
    nextRcMs = nowMs;
  }
  else
  {
    if (master.armed())
    {
      master.disarm("left chain mode");
    }
    if (static_cast<int32_t>(nowMs - nextRcMs) >= 0)
    {
      nextRcMs += SEND_PERIOD_MS;
      if (static_cast<int32_t>(nowMs - nextRcMs) > static_cast<int32_t>(SEND_PERIOD_MS))
      {
        nextRcMs = nowMs + SEND_PERIOD_MS;
      }
      sendRcFrame(receiver.signalLost());
    }
    nextStepUs = nowUs;
  }

  const bool     lost = receiver.signalLost();
  const uint32_t blinkMs = lost ? 100 : 500;
  if (master.armed())
  {
    setLed(true, 255, 0, 0);
  }
  else
  {
    setLed(((nowMs / blinkMs) % 2) != 0, 0, lost ? 0 : 255, lost ? 255 : 0);
  }

  if (static_cast<int32_t>(nowMs - nextPrintMs) >= 0)
  {
    nextPrintMs = nowMs + (master.chainMode() ? 250 : 500);
    if (master.chainMode())
    {
      master.printStatus(nowUs);
    }
    else
    {
      printSingleStatus();
    }
  }
}
