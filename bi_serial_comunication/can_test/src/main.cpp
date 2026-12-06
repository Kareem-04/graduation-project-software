/**
 * @file   main.cpp
 * @brief  CAN bus bench test with the ESP32's built-in CAN controller (TWAI) and an external transceiver.
 *
 * Every node sends ID 0x100 + node with an 8 byte payload (sequence number, uptime ms) and counts what the
 * others send, so lost frames show up as gaps in their sequence numbers. Once a second it prints one line:
 *
 *   [NORMAL 500k] node 0x12 | tx 10 ok 10 fail 0 | rx 0x13: 10/s lost 0 | RUNNING tec 0 rec 0 | bus err 0 arb 0
 *
 * Modes (type the letter + Enter on the USB console):
 *   n  normal       send and receive, needs a second node to acknowledge the frames
 *   t  self-test    one board alone: frames need no acknowledge and the board receives its own frames back
 *                   through the transceiver, so TX pin -> transceiver -> bus -> transceiver -> RX pin is checked
 *   l  listen only  receive without ever driving the bus (no acknowledge, no error frames)
 *   f  fast         toggle the send rate between 10 Hz and 500 Hz (the flight controller loop rate)
 *   h  help
 */
#include <Arduino.h>
#include "driver/gpio.h"
#include "driver/twai.h"
#include "esp_cpu.h"
#include "esp_mac.h"

#ifndef CAN_TX_PIN
#define CAN_TX_PIN 21
#endif
#ifndef CAN_RX_PIN
#define CAN_RX_PIN 20
#endif
#ifndef CAN_KBPS
#define CAN_KBPS 500
#endif

namespace
{
constexpr uint32_t BASE_ID = 0x100;
constexpr uint32_t SLOW_PERIOD_US = 100000;  // 10 Hz
constexpr uint32_t FAST_PERIOD_US = 2000;    // 500 Hz

enum class Mode : uint8_t
{
  NORMAL,
  SELF_TEST,
  LISTEN_ONLY
};

struct Peer
{
  uint32_t id;
  uint32_t frames;  // this second
  uint32_t total;
  uint32_t lost;
  uint32_t lastSeq;
  uint32_t lastMs;
};

Mode     s_mode = Mode::NORMAL;
bool     s_running = false;
uint8_t  s_node = 0;
uint32_t s_periodUs = SLOW_PERIOD_US;
uint32_t s_seq = 0;
uint32_t s_nextSendUs = 0;

// counters for the current second
uint32_t s_txQueued = 0, s_txOk = 0, s_txFailed = 0, s_txQueueFull = 0, s_ownEcho = 0, s_busErrors = 0;
uint32_t s_arbLost = 0;

Peer    s_peers[8] = {};
uint8_t s_peerCount = 0;

char    s_line[16];
uint8_t s_lineLength = 0;

const char* modeName(Mode mode)
{
  switch (mode)
  {
    case Mode::SELF_TEST: return "SELF-TEST";
    case Mode::LISTEN_ONLY: return "LISTEN";
    case Mode::NORMAL:
    default: return "NORMAL";
  }
}

const char* stateName(twai_state_t state)
{
  switch (state)
  {
    case TWAI_STATE_STOPPED: return "STOPPED";
    case TWAI_STATE_RUNNING: return "RUNNING";
    case TWAI_STATE_BUS_OFF: return "BUS-OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    default: return "?";
  }
}

twai_timing_config_t timing()
{
#if CAN_KBPS == 1000
  return TWAI_TIMING_CONFIG_1MBITS();
#elif CAN_KBPS == 250
  return TWAI_TIMING_CONFIG_250KBITS();
#elif CAN_KBPS == 125
  return TWAI_TIMING_CONFIG_125KBITS();
#else
  return TWAI_TIMING_CONFIG_500KBITS();
#endif
}

bool startCan(Mode mode)
{
  const twai_mode_t twaiMode = (mode == Mode::SELF_TEST)     ? TWAI_MODE_NO_ACK
                               : (mode == Mode::LISTEN_ONLY) ? TWAI_MODE_LISTEN_ONLY
                                                             : TWAI_MODE_NORMAL;
  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(static_cast<gpio_num_t>(CAN_TX_PIN), static_cast<gpio_num_t>(CAN_RX_PIN), twaiMode);
  general.tx_queue_len = 16;
  general.rx_queue_len = 64;
  general.alerts_enabled = TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED | TWAI_ALERT_BUS_ERROR | TWAI_ALERT_ARB_LOST
                           | TWAI_ALERT_ERR_PASS | TWAI_ALERT_ERR_ACTIVE | TWAI_ALERT_BUS_OFF
                           | TWAI_ALERT_BUS_RECOVERED | TWAI_ALERT_RX_QUEUE_FULL;
  const twai_timing_config_t timingConfig = timing();
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timingConfig, &filter) != ESP_OK)
  {
    Serial.println("CAN driver install FAILED");
    return false;
  }
  if (twai_start() != ESP_OK)
  {
    Serial.println("CAN start FAILED");
    twai_driver_uninstall();
    return false;
  }
  s_mode = mode;
  s_running = true;
  Serial.printf("CAN started: %s, %d kbit/s, TX GPIO%d, RX GPIO%d\n", modeName(mode), CAN_KBPS, CAN_TX_PIN,
                CAN_RX_PIN);
  return true;
}

/** Stops and removes the driver from any state: running, stopped, bus-off or in the middle of a recovery. */
void stopCan()
{
  if (!s_running)
  {
    return;
  }
  twai_status_info_t st = {};
  twai_get_status_info(&st);
  if (st.state == TWAI_STATE_RUNNING)
  {
    twai_stop();
  }
  for (uint8_t i = 0; (i < 100) && (st.state == TWAI_STATE_RECOVERING); i++)  // uninstall refuses while recovering
  {
    delay(5);
    twai_get_status_info(&st);
  }
  if (twai_driver_uninstall() != ESP_OK)
  {
    Serial.printf("CAN driver uninstall FAILED in state %s, rebooting\n", stateName(st.state));
    Serial.flush();
    ESP.restart();
  }
  s_running = false;
}

void restartCan(Mode mode)
{
  stopCan();
  startCan(mode);
}

void sendFrame()
{
  twai_message_t msg = {};
  msg.identifier = BASE_ID + s_node;
  msg.data_length_code = 8;
  msg.self = (s_mode == Mode::SELF_TEST) ? 1 : 0;  // self-test: receive our own frame back
  const uint32_t seq = s_seq++;
  const uint32_t ms = millis();
  memcpy(&msg.data[0], &seq, 4);
  memcpy(&msg.data[4], &ms, 4);
  if (twai_transmit(&msg, 0) == ESP_OK)
  {
    s_txQueued++;
  }
  else
  {
    s_txQueueFull++;  // nobody acknowledges (normal mode, no other node) or the bus is too busy
  }
}

void receiveFrames()
{
  twai_message_t msg;
  while (twai_receive(&msg, 0) == ESP_OK)
  {
    if (msg.identifier == BASE_ID + s_node)
    {
      s_ownEcho++;  // self-test echo, or another node with the same number (see the boot message)
      continue;
    }
    uint32_t seq = 0;
    if (msg.data_length_code >= 4)
    {
      memcpy(&seq, &msg.data[0], 4);
    }
    Peer* peer = nullptr;
    for (uint8_t i = 0; i < s_peerCount; i++)
    {
      if (s_peers[i].id == msg.identifier)
      {
        peer = &s_peers[i];
      }
    }
    if (peer == nullptr)
    {
      if (s_peerCount >= 8)
      {
        continue;
      }
      peer = &s_peers[s_peerCount++];
      *peer = {msg.identifier, 0, 0, 0, seq - 1, 0};
      Serial.printf("new node on the bus: ID 0x%03lX\n", static_cast<unsigned long>(msg.identifier));
    }
    if (seq > peer->lastSeq + 1)
    {
      peer->lost += seq - peer->lastSeq - 1;
    }
    peer->lastSeq = seq;
    peer->frames++;
    peer->total++;
    peer->lastMs = millis();
  }
}

void handleAlerts()
{
  uint32_t alerts = 0;
  if (twai_read_alerts(&alerts, 0) != ESP_OK)
  {
    return;
  }
  if (alerts & TWAI_ALERT_TX_SUCCESS) s_txOk++;  // one alert per check, counts are a lower bound at 500 Hz
  if (alerts & TWAI_ALERT_TX_FAILED) s_txFailed++;
  if (alerts & TWAI_ALERT_BUS_ERROR) s_busErrors++;
  if (alerts & TWAI_ALERT_ARB_LOST) s_arbLost++;
  if (alerts & TWAI_ALERT_ERR_PASS) Serial.println("!! error passive (too many errors, check wiring/termination)");
  if (alerts & TWAI_ALERT_RX_QUEUE_FULL) Serial.println("!! receive queue full");
  if (alerts & TWAI_ALERT_BUS_OFF)
  {
    Serial.println("!! BUS-OFF: this node stopped driving the bus, recovering");
    twai_initiate_recovery();
  }
  if (alerts & TWAI_ALERT_BUS_RECOVERED)
  {
    Serial.println("bus recovered, restarting");
    if (twai_start() != ESP_OK)
    {
      Serial.println("!! CAN restart after bus-off FAILED");
    }
  }
}

void printSecond()
{
  twai_status_info_t st = {};
  twai_get_status_info(&st);
  char text[256];
  int  n = snprintf(text, sizeof(text), "[%s %dk] node 0x%02X | tx %lu ok %lu fail %lu full %lu", modeName(s_mode),
                    CAN_KBPS, s_node, static_cast<unsigned long>(s_txQueued), static_cast<unsigned long>(s_txOk),
                    static_cast<unsigned long>(s_txFailed), static_cast<unsigned long>(s_txQueueFull));
  if (s_mode == Mode::SELF_TEST)
  {
    n += snprintf(text + n, sizeof(text) - n, " | echo %lu", static_cast<unsigned long>(s_ownEcho));
  }
  if (s_peerCount == 0)
  {
    n += snprintf(text + n, sizeof(text) - n, " | rx nothing from other nodes");
  }
  for (uint8_t i = 0; i < s_peerCount; i++)
  {
    n += snprintf(text + n, sizeof(text) - n, " | rx 0x%03lX: %lu/s lost %lu", static_cast<unsigned long>(s_peers[i].id),
                  static_cast<unsigned long>(s_peers[i].frames), static_cast<unsigned long>(s_peers[i].lost));
    s_peers[i].frames = 0;
  }
  snprintf(text + n, sizeof(text) - n, " | %s tec %lu rec %lu | bus err %lu arb %lu", stateName(st.state),
           static_cast<unsigned long>(st.tx_error_counter), static_cast<unsigned long>(st.rx_error_counter),
           static_cast<unsigned long>(s_busErrors), static_cast<unsigned long>(s_arbLost));
  Serial.println(text);
  s_txQueued = s_txOk = s_txFailed = s_txQueueFull = s_ownEcho = 0;
}

bool readRx(gpio_pull_mode_t pull)
{
  gpio_set_pull_mode(static_cast<gpio_num_t>(CAN_RX_PIN), pull);
  delayMicroseconds(100);
  return gpio_get_level(static_cast<gpio_num_t>(CAN_RX_PIN)) != 0;
}

/**
 * Checks the wiring without the CAN controller: takes both pins over as plain GPIO, looks whether the transceiver
 * drives RX (reading it once with the internal pull-up and once with the pull-down tells driven from floating),
 * then pulses TX low for 20 us at a time and checks that RX follows. The MCP2551 copies what it drives on the bus
 * back to RXD, so RX following TX proves TX pin -> TXD -> bus driver -> receiver -> RXD -> divider -> RX pin.
 * Restarts CAN in the mode it was in.
 */
void pinTest()
{
  const auto tx = static_cast<gpio_num_t>(CAN_TX_PIN);
  const auto rx = static_cast<gpio_num_t>(CAN_RX_PIN);
  stopCan();
  gpio_reset_pin(tx);
  gpio_reset_pin(rx);
  gpio_set_direction(tx, GPIO_MODE_OUTPUT);
  gpio_set_level(tx, 1);  // recessive
  gpio_set_direction(rx, GPIO_MODE_INPUT);
  delay(2);

  const bool withPullUp = readRx(GPIO_PULLUP_ONLY);
  const bool withPullDown = readRx(GPIO_PULLDOWN_ONLY);
  gpio_set_pull_mode(rx, GPIO_FLOATING);
  Serial.printf("pin test 1 - TX GPIO%d held high (bus idle): RX GPIO%d is ", CAN_TX_PIN, CAN_RX_PIN);
  if (withPullUp && withPullDown)
  {
    Serial.println("HIGH, driven by the transceiver: OK");
  }
  else if (!withPullUp && !withPullDown)
  {
    Serial.println("LOW, driven low: FAIL (bus stuck dominant, or RXD/divider wrong, e.g. divider resistors swapped)");
  }
  else
  {
    Serial.println("FLOATING, nothing drives it: FAIL (RXD not connected to this pin, or the MCP2551 has no 5 V)");
  }

  // the pad itself: with input and output both on, gpio_get_level reads the real pin voltage, so a TX pin held up
  // or down by the wiring (short to 3.3 V / 5 V / GND) shows here
  gpio_set_direction(tx, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_level(tx, 0);
  delayMicroseconds(20);
  const bool padLow = gpio_get_level(tx) == 0;
  gpio_set_level(tx, 1);
  delayMicroseconds(20);
  const bool padHigh = gpio_get_level(tx) != 0;
  Serial.printf("pin test 0 - TX GPIO%d pin itself: driven low reads %s, driven high reads %s: %s\n", CAN_TX_PIN,
                padLow ? "low" : "HIGH", padHigh ? "high" : "LOW",
                (padLow && padHigh) ? "OK" : "FAIL (the TX wire is shorted to a supply or GND)");

  uint8_t followLow = 0, followHigh = 0;
  for (uint8_t i = 0; i < 10; i++)
  {
    gpio_set_level(tx, 0);  // dominant: the MCP2551 drives the bus and RXD goes low
    delayMicroseconds(20);
    followLow += (gpio_get_level(rx) == 0) ? 1 : 0;
    gpio_set_level(tx, 1);
    delayMicroseconds(20);
    followHigh += (gpio_get_level(rx) != 0) ? 1 : 0;
    delayMicroseconds(300);
  }
  Serial.printf("pin test 2 - pulsing TX low 10 times: RX went low %u/10, back high %u/10: %s\n", followLow,
                followHigh,
                (followLow == 10 && followHigh == 10) ? "OK, the transceiver loop works"
                : (followLow == 0)                    ? "FAIL (TX does not reach TXD, the MCP2551 has no 5 V, or "
                                                        "CANH/CANL shorted)"
                                                      : "UNSTABLE (loose wire or missing common GND)");

  // speed: a CAN bit at 500 kbit/s is 2000 ns and the controller samples it at ~1750 ns, so RX must follow TX
  // within ~1000 ns (MCP2551 loop delay is 250 ns max; the RX divider adds an RC delay on top)
  if (followLow == 10 && followHigh == 10)
  {
    const uint32_t mhz = ESP.getCpuFreqMHz();
    const uint32_t limit = mhz * 50;  // give up after 50 us
    uint32_t fallMin = UINT32_MAX, fallMax = 0, riseMin = UINT32_MAX, riseMax = 0;
    for (uint8_t i = 0; i < 20; i++)
    {
      gpio_set_level(tx, 0);
      uint32_t t0 = esp_cpu_get_cycle_count();
      while ((gpio_get_level(rx) != 0) && (esp_cpu_get_cycle_count() - t0 < limit)) {}
      const uint32_t fall = esp_cpu_get_cycle_count() - t0;
      delayMicroseconds(10);
      gpio_set_level(tx, 1);
      t0 = esp_cpu_get_cycle_count();
      while ((gpio_get_level(rx) == 0) && (esp_cpu_get_cycle_count() - t0 < limit)) {}
      const uint32_t rise = esp_cpu_get_cycle_count() - t0;
      fallMin = min(fallMin, fall);
      fallMax = max(fallMax, fall);
      riseMin = min(riseMin, rise);
      riseMax = max(riseMax, rise);
      delayMicroseconds(300);
    }
    const auto ns = [mhz](uint32_t cycles) { return static_cast<unsigned long>(cycles * 1000UL / mhz); };
    const bool fast = (ns(fallMin) < 1000) && (ns(riseMin) < 1000);
    Serial.printf("pin test 3 - TX->RX delay: falling %lu..%lu ns, rising %lu..%lu ns (need < 1000): %s\n",
                  ns(fallMin), ns(fallMax), ns(riseMin), ns(riseMax),
                  fast ? "OK"
                       : "TOO SLOW for 500 kbit/s (Rs not at 0 V = slope control, or RX divider resistors too large)");
  }
  startCan(s_mode);
}

/**
 * Multimeter aid: 1 kHz 50 % square wave on TX for 20 s (0.5 ms low is below the MCP2551's 1.25 ms dominant
 * time-out, so its driver stays on). A DC voltmeter then reads the averages: TXD pin ~1.6 V (signal arrives),
 * CANH ~3.0 V and CANL ~2.0 V, CANH-CANL ~1 V (driver works), RXD ~2.5 V.
 */
constexpr uint8_t SQUARE_WAVE_S = 120;

void squareWave()
{
  stopCan();
  Serial.printf("square wave on TX GPIO%d for %u s - measure now (DC volts to GND):\n", CAN_TX_PIN, SQUARE_WAVE_S);
  Serial.println("  TXD pin 1 ~1.6 V | CANH ~3.0 V | CANL ~2.0 V | CANH-CANL ~1.0 V | RXD pin 4 ~2.5 V");
  ledcAttach(CAN_TX_PIN, 1000, 8);
  ledcWrite(CAN_TX_PIN, 128);
  for (uint8_t s = SQUARE_WAVE_S; s > 0; s--)
  {
    if (s % 10 == 0)
    {
      Serial.printf("  %u s left\n", s);
    }
    delay(1000);
  }
  ledcDetach(CAN_TX_PIN);
  Serial.println("square wave done");
  startCan(s_mode);
}

void printHelp()
{
  Serial.println("---- CAN test ----");
  Serial.println(" n  normal (needs a second node)    t  self-test (one board alone)");
  Serial.println(" l  listen only                      f  toggle 10 Hz / 500 Hz sending");
  Serial.println(" p  pin / wiring test                z  zero the lost/bus error counts");
  Serial.println(" q  2 min square wave on TX (multimeter check)   h  this help");
}

void handleConsole()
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
    switch (s_line[0])
    {
      case 'n': restartCan(Mode::NORMAL); break;
      case 't': restartCan(Mode::SELF_TEST); break;
      case 'l': restartCan(Mode::LISTEN_ONLY); break;
      case 'p': pinTest(); break;
      case 'q': squareWave(); break;
      case 'f':
        s_periodUs = (s_periodUs == SLOW_PERIOD_US) ? FAST_PERIOD_US : SLOW_PERIOD_US;
        Serial.printf("sending at %lu Hz\n", static_cast<unsigned long>(1000000UL / s_periodUs));
        break;
      case 'z':
        for (uint8_t i = 0; i < s_peerCount; i++) s_peers[i].lost = 0;
        s_busErrors = s_arbLost = 0;
        Serial.println("counters cleared");
        break;
      default: printHelp(); break;
    }
  }
}
}  // namespace

void setup()
{
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);
#endif
  delay(300);
  uint8_t mac[6] = {};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  // 0..127 from the last three MAC bytes (the board-unique part): no per-board build needed. The last byte alone
  // collided on two of the bench C3s (both ...:30).
  s_node = (mac[3] ^ mac[4] ^ mac[5]) & 0x7F;
  Serial.println();
  Serial.println("CAN bus test - ESP32 TWAI");
  Serial.printf("node 0x%02X (sends ID 0x%03lX), MAC %02X:%02X:%02X:%02X:%02X:%02X\n", s_node,
                static_cast<unsigned long>(BASE_ID + s_node), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  printHelp();
  pinTest();  // starts CAN (normal mode) afterwards
  s_nextSendUs = micros();
}

void loop()
{
  static uint32_t lastPrintMs = millis();
  handleConsole();
  if (s_running)
  {
    handleAlerts();
    if ((s_mode != Mode::LISTEN_ONLY) && (static_cast<int32_t>(micros() - s_nextSendUs) >= 0))
    {
      s_nextSendUs += s_periodUs;
      if (static_cast<int32_t>(micros() - s_nextSendUs) > static_cast<int32_t>(s_periodUs))
      {
        s_nextSendUs = micros() + s_periodUs;
      }
      sendFrame();
    }
    receiveFrames();
  }
  if (millis() - lastPrintMs >= 1000)
  {
    lastPrintMs += 1000;
    printSecond();
  }
  delay(1);  // 500 Hz sending still fits: one frame every 2 ms
}
