/**
 * @file   bi_serial_comunication.ino
 * @brief  BiCopter flight controller - one thrust module of the SAAR chain (unit 1: ESP32-C3 SuperMini,
 *         unit 2: ESP32 DevKit, set by BICOPTER_UNIT), MPU6050, 2 x MG996R tilt servos, 2 x ESC.
 *         The FlySky FS-iA6B is read by an ESP32-WROOM-32U, which sends the 4 channels over the CAN bus
 *         (../esp32_wroom_rc_bridge, frame in ../common/RcLink/RcLink.hpp, bus in ../common/CanBus).
 *
 * This file only wires the libraries in lib/ together using the values in include/Config.hpp,
 * and runs the fixed rate control loop. Flight logic lives in lib/FlightController.
 *
 *   Arm      : throttle low + yaw fully RIGHT for 1 s
 *   Disarm   : throttle low + yaw fully LEFT  for 1 s
 *   Level cal: disarmed, model level, throttle low, pitch fully forward or back for 3 s
 *
 * Tuning  : join the "BiCopter" WiFi network and open http://192.168.4.1 (see Config.hpp)
 *
 * LED: slow blink = disarmed, solid = ARMED, fast blink = failsafe, very fast = fault/calibrating.
 *      RGB LED colours: green = disarmed, red = armed, blue = failsafe (no link), white = fault/calibrating.
 */
#include <Arduino.h>
#include <WiFi.h>
#include "esp_task.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

#include "Config.hpp"
#include "Mpu6050.hpp"
#include "CanLink.hpp"
#include "StickInput.hpp"
#include "AttitudeEstimator.hpp"
#include "BiCopterMixer.hpp"
#include "Settings.hpp"
#include "FlightController.hpp"
#include "SerialConsole.hpp"
#include "TuningWeb.hpp"

#ifndef BICOPTER_ESC_CALIBRATION
#define BICOPTER_ESC_CALIBRATION 0
#endif

static constexpr char FIRMWARE_BANNER[] = "BiCopter FC v1.3 - CAN: standalone or chain actuator mode";

// ---------------------------------------------------------------------------------------------
//  Objects
// ---------------------------------------------------------------------------------------------
static Mpu6050           imu;
static CanLink           canLink;
static StickInput        sticks;
static AttitudeEstimator attitude;
static BiCopterMixer     mixer;
static Settings          settings;
static LoopStats         loopStats = {};
static FlightController  flight(imu, attitude, sticks, mixer, settings);
static SerialConsole     console(flight, canLink, sticks, mixer, settings, loopStats);
static TuningWeb         web(flight, mixer, settings);

// ---------------------------------------------------------------------------------------------
//  Config -> library structs
// ---------------------------------------------------------------------------------------------
static MixerConfig mixerConfig()
{
  return {cfg::PIN_SERVO_LEFT, cfg::PIN_SERVO_RIGHT, cfg::PIN_ESC_LEFT,        cfg::PIN_ESC_RIGHT,
          cfg::SERVO_HZ,       cfg::ESC_HZ,          cfg::SERVO_CENTER_US,     cfg::SERVO_TRAVEL_US,
          cfg::SERVO_MIN_US,   cfg::SERVO_MAX_US,    cfg::SERVO_LEFT_REVERSED, cfg::SERVO_RIGHT_REVERSED,
          cfg::ESC_OFF_US,     cfg::ESC_IDLE_US,     cfg::ESC_MAX_US,          cfg::ESC_THRUST_EXPO};
}

static StickConfig stickConfig()
{
  return {cfg::RC_CH_ROLL,         cfg::RC_CH_PITCH,         cfg::RC_CH_THROTTLE,          cfg::RC_CH_YAW,
          cfg::RC_REVERSE_ROLL,    cfg::RC_REVERSE_PITCH,    cfg::RC_REVERSE_YAW,          cfg::RC_STICK_MIN_US,
          cfg::RC_STICK_MAX_US,    cfg::RC_DEADBAND_US,      cfg::RC_YAW_DEADBAND_US,      cfg::RC_LEARN_CENTRES,
          cfg::RC_THROTTLE_LOW_US, cfg::RC_THROTTLE_MAX_US,  cfg::RC_FAILSAFE_THROTTLE_US, cfg::RC_YAW_ARM_US,
          cfg::RC_YAW_DISARM_US,   cfg::RC_PITCH_GESTURE_US, cfg::RC_LEARN_YAW_CENTRE};
}

static FlightConfig flightConfig()
{
  return {static_cast<float>(cfg::LOOP_HZ),
          cfg::MAX_ANGLE_DEG,
          cfg::MAX_YAW_RATE_DPS,
          cfg::ANGLE_P_ROLL,
          cfg::ANGLE_P_PITCH,
          cfg::HEADING_HOLD_P,
          cfg::MAX_RATE_ROLL_DPS,
          cfg::MAX_RATE_PITCH_DPS,
          cfg::ANGLE_ACCEL_MAX_ROLL,
          cfg::ANGLE_ACCEL_MAX_PITCH,
          cfg::PID_ROLL,
          cfg::PID_PITCH,
          cfg::PID_YAW,
          cfg::REVERSE_ROLL_CORRECTION,
          cfg::REVERSE_PITCH_CORRECTION,
          cfg::REVERSE_YAW_CORRECTION,
          cfg::ARM_MAX_TILT_DEG,
          cfg::CRASH_TILT_DEG,
          cfg::CRASH_TIME_MS,
          cfg::AUTO_DISARM_MS,
          cfg::ARM_HOLD_MS,
          cfg::LEVEL_CAL_HOLD_MS,
          cfg::THROTTLE_I_ENABLE,
          cfg::IMU_FAULT_READS,
          {cfg::GYRO_LPF_ROLL_HZ, cfg::GYRO_LPF_PITCH_HZ, cfg::GYRO_LPF_YAW_HZ},
          cfg::SERVO_CMD_LPF_HZ,
          cfg::HOVER_TRIM_ENABLED,
          cfg::SERVO_HOVER_FF_ENABLED,
          cfg::HOVER_TRIM_TAU_S,
          cfg::HOVER_TRIM_MAX_DEG,
          cfg::HOVER_TRIM_MIN_THROTTLE,
          static_cast<float>(cfg::SERVO_TRAVEL_US) / cfg::SERVO_US_PER_DEG,
          cfg::HOVER_THROTTLE,
          cfg::SERVO_GAIN_MIN,
          cfg::SERVO_GAIN_MAX,
          cfg::LIFTOFF_THROTTLE,
          cfg::SERVO_LEAD_S,
          cfg::SERVO_LEAD_FILTER_HZ,
          cfg::SERVO_LEAD_MAX};
}

// ---------------------------------------------------------------------------------------------
//  Helpers
// ---------------------------------------------------------------------------------------------
static void writeLed(bool on, uint8_t r, uint8_t g, uint8_t b)
{
  static int32_t last = -1;  // the RGB LED takes ~30 us per write, only write on a change
  const int32_t  now = on ? ((r << 16) | (g << 8) | b) : 0;
  if (now == last)
  {
    return;
  }
  last = now;
  switch (cfg::LED_TYPE)
  {
    case cfg::LedType::RGB:
    {
      constexpr uint8_t DIM = 16;  // the WS2812 is very bright at full scale
      rgbLedWrite(cfg::PIN_LED, on ? r / DIM : 0, on ? g / DIM : 0, on ? b / DIM : 0);
      break;
    }
    case cfg::LedType::ACTIVE_HIGH: digitalWrite(cfg::PIN_LED, on ? HIGH : LOW); break;
    case cfg::LedType::ACTIVE_LOW: digitalWrite(cfg::PIN_LED, on ? LOW : HIGH); break;
    case cfg::LedType::NONE:
    default: break;
  }
}

static void updateLed(uint32_t nowMs, bool calibrating)
{
  uint32_t periodMs = 1000;
  uint8_t  r = 0, g = 255, b = 0;
  switch (flight.state())
  {
    case FlightState::ARMED: writeLed(true, 255, 0, 0); return;
    case FlightState::FAILSAFE: periodMs = 200; r = 0; g = 0; b = 255; break;
    case FlightState::FAULT: periodMs = 100; r = g = b = 255; break;
    case FlightState::DISARMED:
    default: periodMs = 1000; break;
  }
  if (calibrating)
  {
    periodMs = 100;
    r = g = b = 255;
  }
  writeLed((nowMs % periodMs) < (periodMs / 2), r, g, b);
}

/** Blocking, model must be still. Returns false after the attempts run out. */
static bool calibrateGyro(uint8_t attempts)
{
  for (uint8_t n = 0; n < attempts; n++)
  {
    updateLed(millis(), true);
    if (imu.calibrateGyro(cfg::GYRO_CAL_SAMPLES, cfg::GYRO_CAL_MAX_MOTION))
    {
      console.printLine("gyro calibrated");
      return true;
    }
    char text[160];
    snprintf(text, sizeof(text),
             "gyro calibration failed: %u/%u good reads, spread x %.1f y %.1f z %.1f deg/s (max %.1f) - keep it still",
             imu.lastCalGoodReads(), cfg::GYRO_CAL_SAMPLES, imu.lastCalSpanDps(0), imu.lastCalSpanDps(1),
             imu.lastCalSpanDps(2), cfg::GYRO_CAL_MAX_MOTION);
    console.printLine(text);
  }
  return false;
}

static void startWatchdog()
{
  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = cfg::WATCHDOG_MS;
  wdt.idle_core_mask = 0;    // only watch the control loop task
  wdt.trigger_panic = true;  // reset the chip -> all outputs go low -> ESCs stop
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK)
  {
    esp_task_wdt_init(&wdt);
  }
  esp_task_wdt_add(nullptr);
}

// ---------------------------------------------------------------------------------------------
//  Fixed rate control loop
// ---------------------------------------------------------------------------------------------
// Two cores (ESP32, ESP32-S3): loop() runs alone on core 1 and spins until the next tick.
// One core (ESP32-C3): WiFi and the web page share the core with the control loop. The loop runs in its own task,
// above the network and web page tasks, is woken by a timer every tick and sleeps in between, so the other tasks
// get the core without delaying a tick. Arduino's loop task is not used there: on one core it sleeps 5 ms every 2 s.
static uint32_t s_nextTickUs = 0;  // two cores: when the next tick is due
static uint32_t s_lastTickUs = 0;  // start of the previous tick, for dt

/** Restarts the tick timing after the loop was blocked on purpose (gyro calibration): no dt jump, no catch-up. */
static void restartTicks()
{
#if CONFIG_FREERTOS_UNICORE
  ulTaskNotifyTake(pdTRUE, 0);  // forget the ticks that came in while blocked
#endif
  s_lastTickUs = micros();
  s_nextTickUs = s_lastTickUs;
}

// ---------------------------------------------------------------------------------------------
//  Settings from the bridge's control panel (CAN, common/ChainLink ID 0x0B0 + unit)
// ---------------------------------------------------------------------------------------------
static bool s_canGyroRequest = false;

/** Keys 0-11: rate P, I, D and angle P of roll, pitch, yaw (4 per axis); then trims and level. */
static float readSetting(uint8_t key)
{
  if (key < chainlink::K_TRIM_LEFT_US)
  {
    const uint8_t   axis = key / 4;
    const PidGains& g = flight.rateGains(axis);
    switch (key % 4)
    {
      case 0: return g.kp;
      case 1: return g.ki;
      case 2: return g.kd;
      default: return flight.angleP(axis);
    }
  }
  switch (key)
  {
    case chainlink::K_TRIM_LEFT_US: return settings.get().servoTrimLeftUs;
    case chainlink::K_TRIM_RIGHT_US: return settings.get().servoTrimRightUs;
    case chainlink::K_LEVEL_ROLL_DEG: return settings.get().levelRollDeg;
    case chainlink::K_LEVEL_PITCH_DEG: return settings.get().levelPitchDeg;
    default: return NAN;
  }
}

/** Same limits as the console. @return a chainlink::ConfigStatus */
static uint8_t writeSetting(uint8_t key, float value)
{
  if (!isfinite(value))
  {
    return chainlink::CFG_BAD_VALUE;
  }
  if (key < chainlink::K_TRIM_LEFT_US)
  {
    const uint8_t axis = key / 4;
    const uint8_t which = key % 4;
    if (which == 3)
    {
      // angle P: 0 < P <= 15 for roll and pitch, 0 (heading hold off) .. 15 for yaw
      if ((value < 0.0f) || (value > 15.0f) || ((axis < 2) && (value == 0.0f)))
      {
        return chainlink::CFG_BAD_VALUE;
      }
      flight.setAngleP(axis, value);
      return chainlink::CFG_OK;
    }
    if ((value < 0.0f) || (value > ((which == 2) ? 0.01f : 0.05f)))
    {
      return chainlink::CFG_BAD_VALUE;
    }
    const PidGains& g = flight.rateGains(axis);
    flight.setRateGains(axis, (which == 0) ? value : g.kp, (which == 1) ? value : g.ki, (which == 2) ? value : g.kd);
    return chainlink::CFG_OK;
  }
  if ((key == chainlink::K_TRIM_LEFT_US) || (key == chainlink::K_TRIM_RIGHT_US))
  {
    if ((value < -300.0f) || (value > 300.0f))
    {
      return chainlink::CFG_BAD_VALUE;
    }
    const StoredSettings& s = settings.get();
    const int16_t         us = static_cast<int16_t>(lroundf(value));
    if (key == chainlink::K_TRIM_LEFT_US)
    {
      settings.setServoTrims(us, s.servoTrimRightUs);
    }
    else
    {
      settings.setServoTrims(s.servoTrimLeftUs, us);
    }
    mixer.setServoTrims(settings.get().servoTrimLeftUs, settings.get().servoTrimRightUs);
    return chainlink::CFG_OK;
  }
  return chainlink::CFG_BAD_KEY;  // level: read only, set with a level calibration
}

/** Answers the bridge's settings requests. Everything but reading is refused while armed. */
static void handleSettingsRequests()
{
  chainlink::ConfigMsg request;
  int                  budget = 4;
  while ((budget-- > 0) && canLink.takeConfigRequest(request))
  {
    chainlink::ConfigMsg reply = request;
    reply.status = chainlink::CFG_OK;
    const bool armed = flight.isArmed();
    if (armed && (request.op != chainlink::CFG_GET))
    {
      reply.status = chainlink::CFG_ARMED;
    }
    else
    {
      switch (request.op)
      {
        case chainlink::CFG_GET:
          reply.status = (request.key < chainlink::KEY_COUNT) ? chainlink::CFG_OK : chainlink::CFG_BAD_KEY;
          break;
        case chainlink::CFG_SET:
          reply.status = (request.key < chainlink::KEY_COUNT) ? writeSetting(request.key, request.value)
                                                              : static_cast<uint8_t>(chainlink::CFG_BAD_KEY);
          break;
        case chainlink::CFG_SAVE:
          settings.setGains(flight.exportGains());
          reply.status = settings.save() ? chainlink::CFG_OK : chainlink::CFG_FAILED;
          break;
        case chainlink::CFG_LEVEL:  // saves the level at once, like the console's 'l'
          reply.status = flight.calibrateLevel() ? chainlink::CFG_OK : chainlink::CFG_FAILED;
          break;
        case chainlink::CFG_GYRO:
          s_canGyroRequest = true;
          break;
        case chainlink::CFG_DEFAULTS:
          settings.restoreDefaults();
          mixer.setServoTrims(0, 0);
          flight.restoreDefaultGains();
          break;
        default: reply.status = chainlink::CFG_BAD_KEY; break;
      }
    }
    reply.value = (reply.key < chainlink::KEY_COUNT) ? readSetting(reply.key) : 0.0f;
    canLink.sendConfigReply(reply);
  }
}

/** One tick of the control loop, nowUs = when the tick started. */
static void controlStep(uint32_t nowUs)
{
  static uint32_t loopCount = 0;
  static uint32_t rateWindowMs = millis();

  float dt = static_cast<float>(nowUs - s_lastTickUs) * 1e-6f;
  dt = constrain(dt, 0.0005f, 0.02f);
  s_lastTickUs = nowUs;
  const uint32_t nowMs = millis();

  canLink.update();

#if BICOPTER_ESC_CALIBRATION
  {
    const uint16_t throttleUs = canLink.pulseUs(cfg::RC_CH_THROTTLE);
    uint16_t       escUs = cfg::ESC_OFF_US;
    if (!canLink.signalLost())
    {
      escUs = (throttleUs > 1800) ? cfg::ESC_MAX_US : ((throttleUs < 1200) ? cfg::ESC_OFF_US : throttleUs);
    }
    mixer.writeEscRaw(escUs);
  }
#else
  flight.update(canLink, dt, nowMs);
  handleSettingsRequests();

  // Report the attitude to the bridge every 2nd tick (250 Hz), in both modes: the chain master needs it, and the
  // bridge's control panel shows it in single mode too
  static uint32_t telemetryTick = 0;
  if ((++telemetryTick % chainlink::TELEMETRY_DIVIDER) == 0)
  {
    const FlightTelemetry& t = flight.telemetry();
    chainlink::Telemetry   report;
    report.flags = (t.state == FlightState::ARMED) ? chainlink::TM_ARMED : 0;
    report.flags |= ((t.state == FlightState::DISARMED) && (t.armBlock == nullptr)) ? chainlink::TM_READY : 0;
    report.flags |= (t.state == FlightState::FAILSAFE) ? chainlink::TM_FAILSAFE : 0;
    report.flags |= (t.state == FlightState::FAULT) ? chainlink::TM_FAULT : 0;
    report.pitchDeg = t.pitchDeg;
    report.pitchRateDps = t.gyroFiltDps[1];
    report.yawRateDps = t.gyroFiltDps[2];
    report.rollDeg = t.rollDeg;
    canLink.sendTelemetry(report);
  }
  // Why the module would or would not arm, for the bridge's control panel: 5 Hz
  if ((telemetryTick % (cfg::LOOP_HZ / 5)) == 1)
  {
    const FlightTelemetry& t = flight.telemetry();
    chainlink::Status      status;
    status.mode = (flight.mode() == ControlMode::ACTUATOR) ? 1 : 0;
    status.state = static_cast<uint8_t>(t.state);
    status.block = FlightController::armBlockCode(t);
    status.loopHz = static_cast<uint16_t>(loopStats.loopHz);
    status.flags = imu.isCalibrated() ? 1 : 0;
    canLink.sendStatus(status);
  }
  // What the module writes to its ESCs and servos, for the bridge's flight recorder: 50 Hz (offset from the
  // status frame so the two never share a tick)
  if ((telemetryTick % chainlink::OUTPUTS_DIVIDER) == 5)
  {
    const MixerOutputs& o = mixer.outputs();
    chainlink::Outputs  out;
    out.escLeftUs = o.escLeftUs;
    out.escRightUs = o.escRightUs;
    out.servoLeftUs = o.servoLeftUs;
    out.servoRightUs = o.servoRightUs;
    out.rollDeg = flight.telemetry().rollDeg;
    canLink.sendOutputs(out);
  }

  web.update(nowMs, loopStats.loopHz);

  // 'g' from the console or the web page, or the boot calibration has not succeeded yet (model was moving)
  const bool needCalibration = !imu.isCalibrated() && (flight.state() == FlightState::DISARMED);
  const bool consoleRequest = console.takeGyroCalibrationRequest();
  const bool webRequest = web.takeGyroCalibrationRequest();
  const bool canRequest = s_canGyroRequest && !flight.isArmed();
  s_canGyroRequest = false;
  if (consoleRequest || webRequest || canRequest || needCalibration)
  {
    esp_task_wdt_delete(nullptr);  // calibration blocks ~1 s, disarmed only
    mixer.safe();
    if (calibrateGyro(needCalibration ? 1 : 3))
    {
      flight.start();
    }
    esp_task_wdt_add(nullptr);
    restartTicks();
  }
#endif

  console.update(nowMs);
  updateLed(nowMs, false);

  // Loop statistics
  loopCount++;
  if ((nowMs - rateWindowMs) >= 1000)
  {
    loopStats.loopHz = loopCount;
    loopCount = 0;
    rateWindowMs = nowMs;
  }
  const uint32_t bodyUs = micros() - nowUs;
  if (bodyUs > loopStats.maxLoopUs)
  {
    loopStats.maxLoopUs = bodyUs;
  }

  esp_task_wdt_reset();
}

#if CONFIG_FREERTOS_UNICORE
// Just above the network stack (lwIP, 18) so serving the web page never delays a tick; below the esp_timer task
// (22) that sends the ticks and the WiFi driver (23). A step takes well under 1 ms of the 2 ms tick, the rest of
// the core is left to WiFi and the web page task (1).
static constexpr UBaseType_t CONTROL_TASK_PRIORITY = ESP_TASK_TCPIP_PRIO + 1;
static TaskHandle_t          s_controlTask = nullptr;
#endif

/** Starts the fixed rate control loop, the last step of setup(). */
static void startControlLoop()
{
#if CONFIG_FREERTOS_UNICORE
  // (lambdas, not functions: the .ino converter would declare functions for the two core builds too)
  const auto controlTask = [](void*)
  {
    startWatchdog();  // watches this task: if the ticks stop, the board resets and the outputs go low
    restartTicks();
    for (;;)
    {
      if (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) > 1)
      {
        loopStats.overruns++;  // a tick was missed: the last step or a WiFi burst held the core too long
      }
      controlStep(micros());
    }
  };
  esp_timer_create_args_t tickArgs = {};
  tickArgs.callback = [](void*) { xTaskNotifyGive(s_controlTask); };
  tickArgs.dispatch_method = ESP_TIMER_TASK;
  tickArgs.name = "controlTick";
  esp_timer_handle_t tickTimer = nullptr;
  if ((xTaskCreate(controlTask, "control", 8192, nullptr, CONTROL_TASK_PRIORITY, &s_controlTask) != pdPASS)
      || (esp_timer_create(&tickArgs, &tickTimer) != ESP_OK)
      || (esp_timer_start_periodic(tickTimer, cfg::LOOP_PERIOD_US) != ESP_OK))
  {
    console.printLine("CONTROL LOOP FAILED TO START - outputs stay off");
  }
#else
  startWatchdog();  // loop() is the control loop
  restartTicks();
#endif
}

// ---------------------------------------------------------------------------------------------
//  setup / loop
// ---------------------------------------------------------------------------------------------
void setup()
{
  // 1. Outputs first: ESCs see OFF (1000 us), servos centre, before anything slow happens
  mixer.begin(mixerConfig());

  // 2. Status LED
  if ((cfg::LED_TYPE == cfg::LedType::ACTIVE_HIGH) || (cfg::LED_TYPE == cfg::LedType::ACTIVE_LOW))
  {
    pinMode(cfg::PIN_LED, OUTPUT);
  }

  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);  // native USB: never block when no terminal is connected (a UART console never blocks)
#endif
  delay(150);                // IMU power-up
  console.begin(FIRMWARE_BANNER);
  console.printLine(cfg::UNIT_NAME);

  // 3. Stored trims
  if (!settings.begin())
  {
    console.printLine("settings: none stored, using defaults");
  }
  mixer.setServoTrims(settings.get().servoTrimLeftUs, settings.get().servoTrimRightUs);

  // 4. CAN bus to the ESP32-WROOM-32U bridge: RC frames (standalone) or chain master setpoints (actuator mode)
  {
    const bool canOk = canLink.begin(cfg::PIN_CAN_TX, cfg::PIN_CAN_RX, cfg::RC_TIMEOUT_US, BICOPTER_UNIT);
    char       text[160];
    snprintf(text, sizeof(text),
             "CAN bus %s: %lu kbit/s, TX GPIO%d, RX GPIO%d | RC ID 0x%03lX, chain unit %d: setpoints 0x%03lX, "
             "telemetry 0x%03lX",
             canOk ? "started" : "FAILED TO START (no radio)", static_cast<unsigned long>(rclink::CAN_KBPS),
             cfg::PIN_CAN_TX, cfg::PIN_CAN_RX, static_cast<unsigned long>(rclink::CAN_ID_RC), BICOPTER_UNIT,
             static_cast<unsigned long>(chainlink::ID_SETPOINT + BICOPTER_UNIT),
             static_cast<unsigned long>(chainlink::ID_TELEMETRY + BICOPTER_UNIT));
    console.printLine(text);
  }
  sticks.configure(stickConfig());

#if BICOPTER_ESC_CALIBRATION
  console.printLine("*** ESC CALIBRATION MODE - PROPELLERS OFF ***");
  console.printLine("throttle HIGH -> connect battery -> beeps -> throttle LOW -> beeps -> re-flash normal firmware");
  startControlLoop();
  return;
#endif

  // 5. IMU
  const Mpu6050Config imuConfig = {cfg::PIN_IMU_SDA,     cfg::PIN_IMU_SCL,  cfg::IMU_I2C_HZ,
                                   cfg::IMU_I2C_ADDRESS, cfg::IMU_DLPF_CFG, cfg::IMU_AXIS_MAP};
  bool                imuOk = false;
  for (int attempt = 0; (attempt < 5) && !imuOk; attempt++)
  {
    imuOk = imu.begin(imuConfig);
    if (!imuOk)
    {
      delay(200);
    }
  }
  if (!imuOk)
  {
    char text[80];
    snprintf(text, sizeof(text), "IMU NOT FOUND - check SDA=GPIO%u SCL=GPIO%u, 3V3, GND, address 0x%02X",
             static_cast<unsigned>(cfg::PIN_IMU_SDA), static_cast<unsigned>(cfg::PIN_IMU_SCL),
             static_cast<unsigned>(cfg::IMU_I2C_ADDRESS));
    console.printLine(text);
  }
  else
  {
    char text[48];
    snprintf(text, sizeof(text), "IMU ok, WHO_AM_I 0x%02X", imu.whoAmI());
    console.printLine(text);
    calibrateGyro(20);
  }

  // 6. Flight controller
  attitude.configure({cfg::ATTITUDE_ACCEL_TAU_S, cfg::ATTITUDE_ACCEL_MIN_G, cfg::ATTITUDE_ACCEL_MAX_G,
                      cfg::ATTITUDE_BIAS_TAU_S, cfg::ATTITUDE_BIAS_LIMIT_DPS, cfg::ATTITUDE_ACCEL_LPF_HZ,
                      static_cast<float>(cfg::LOOP_HZ)});
  flight.configure(flightConfig());
  if (settings.gains().valid)
  {
    flight.applyGains(settings.gains());  // gains tuned from the console override Config.hpp
    console.printLine("using PID gains saved from the console ('defaults' to go back to Config.hpp)");
  }
  else
  {
    console.printLine("using PID gains from Config.hpp");
  }
  console.printGains();  // so the units can be compared from their boot messages
  flight.start();

  // 7. Web tuning page (WiFi access point)
  if (cfg::WEB_TUNING_ENABLED)
  {
    const TuningWebConfig webConfig = {cfg::WIFI_AP_SSID,        cfg::WIFI_AP_PASSWORD,    cfg::WIFI_AP_CHANNEL,
                                       cfg::WIFI_TX_POWER_QDBM,  cfg::SERVO_CENTER_US,     cfg::SERVO_US_PER_DEG,
                                       cfg::SERVO_LEFT_REVERSED, cfg::SERVO_RIGHT_REVERSED};
    web.setRadio(&canLink);
    if (web.begin(webConfig))
    {
      char text[80];
      snprintf(text, sizeof(text), "web tuning: join WiFi '%s', open http://%s", cfg::WIFI_AP_SSID,
               WiFi.softAPIP().toString().c_str());
      console.printLine(text);
    }
    else
    {
      console.printLine("web tuning: WiFi access point failed to start");
    }
  }

  startControlLoop();
}

void loop()
{
#if CONFIG_FREERTOS_UNICORE
  vTaskDelete(nullptr);  // one core: the control loop runs in controlTask
#else
  // Fixed rate: wait for the next tick (nothing else runs on this core)
  while (static_cast<int32_t>(micros() - s_nextTickUs) < 0)
  {
  }
  const uint32_t nowUs = micros();
  s_nextTickUs += cfg::LOOP_PERIOD_US;
  if (static_cast<int32_t>(nowUs - s_nextTickUs) > static_cast<int32_t>(cfg::LOOP_PERIOD_US))
  {
    s_nextTickUs = nowUs + cfg::LOOP_PERIOD_US;  // fell far behind, re-sync instead of bursting
    loopStats.overruns++;
  }
  controlStep(nowUs);
#endif
}
