/**
 * @file   main.cpp
 * @brief  ESP32-WROOM-32U receiver bridge: measures the 4 PWM channels of a FlySky FS-iA6B and sends them to
 *         every flight controller (thrust module) over its own UART (frame in ../common/RcLink/RcLink.hpp).
 *
 *   Receiver CH1 (roll)      ->  GPIO33
 *   Receiver CH2 (pitch)     ->  GPIO32
 *   Receiver CH3 (throttle)  ->  GPIO35
 *   Receiver CH4 (yaw)       ->  GPIO34          (all 3.3 V signals)
 *   Link 1: UART0 TX GPIO1   ->  unit 1 (SuperMini) GPIO44, its pin marked RX
 *   Link 2: UART2 TX GPIO17  ->  unit 2 (ESP32 DevKit) link input (PIN_LINK_RX of unit 2 in Config.hpp)
 *   GND                      --  every flight controller's GND and the receiver GND
 *
 * Each link carries the same frames. Separate UARTs keep the units electrically apart (a fault on one wire
 * does not take the others down) and let each unit get its own commands later. UART1 is still free for a
 * third unit (add it to LINKS below).
 *
 * Link 1 uses UART0, the board's only pin marked TX. UART0 is also the USB console (it goes through the
 * board's CP2102), so the two builds share it:
 *
 *   pio run -e esp32_wroom -t upload           flight build: frames on every link, no text at all
 *   pio run -e esp32_wroom_console -t upload   bench check: the four channels as text on USB; NO frames on
 *                                              link 1 (unit 1 stays in failsafe), link 2 keeps sending
 *
 * In the flight build the USB console shows the binary frames as garbage; that is expected. At reset the
 * ESP32's boot ROM prints a few lines on TX (link 1 only) before this code runs; the flight controller ignores
 * them (no sync bytes / bad CRC) and the links are up about 0.5 s after power-on.
 *
 * Pin choice: none of the channel pins is a boot-strapping pin. GPIO34 and 35 are input only and have no
 * internal pull-down, so with the receiver unplugged they float; that only shows up as LOST (the 800-2200 us
 * check and the median filter reject noise). Add 10k to GND on them if you want a clean idle level.
 * Avoid GPIO0, 2, 5, 12 and 15 (strapping pins: a receiver driving them can stop the board from booting)
 * and GPIO6-11 (flash).
 *
 * Every 10 ms one frame goes out with the latest pulse widths. If the receiver stops pulsing, the frame
 * carries FLAG_RX_LOST and the flight controller goes to failsafe.
 *
 * LED (GPIO2, the blue LED on most WROOM dev boards): slow blink = receiver ok, fast blink = receiver lost.
 */
#include <Arduino.h>
#include "RcLink.hpp"
#include "RcPwmInput.hpp"

#ifndef BRIDGE_CONSOLE
#define BRIDGE_CONSOLE 0  // 1 = print the channels as text instead of sending frames (set by esp32_wroom_console)
#endif

namespace
{
constexpr uint8_t  RC_PINS[RcPwmInput::CHANNELS] = {33, 32, 35, 34};  // CH1..CH4
constexpr uint8_t  PIN_LED = 2;       // set to a free pin (or remove) if your board has no LED on GPIO2
constexpr uint32_t RC_TIMEOUT_US = 100000;  // FS-iA6B pulses every ~20 ms
constexpr uint32_t PRINT_PERIOD_MS = 200;

// One UART per flight controller. txPin -1 = the UART's own pin (UART0: GPIO1, the pin marked TX).
struct Link
{
  HardwareSerial& uart;
  int8_t          txPin;
  bool            isConsole;  // UART0: also the USB console, so the console build sends no frames on it
};
Link LINKS[] = {
    {Serial, -1, true},    // unit 1: UART0 TX (GPIO1) -> SuperMini GPIO44
    {Serial2, 17, false},  // unit 2: UART2 TX (GPIO17) -> ESP32 DevKit
};

RcPwmInput receiver;
}  // namespace

void setup()
{
  pinMode(PIN_LED, OUTPUT);
  for (Link& link : LINKS)
  {
    if (link.isConsole)
    {
      link.uart.begin(rclink::BAUD);
    }
    else
    {
      link.uart.begin(rclink::BAUD, SERIAL_8N1, -1, link.txPin);  // transmit only, no RX pin
    }
  }
  const bool capture = receiver.begin(RC_PINS, RC_TIMEOUT_US);
#if BRIDGE_CONSOLE
  delay(500);
  Serial.printf("RC bridge (ESP32-WROOM-32U) CONSOLE build: CH1-4 on GPIO %u %u %u %u (%s). No frames on link 1 "
                "(TX GPIO1); link 2 (GPIO17) keeps sending.\n",
                RC_PINS[0], RC_PINS[1], RC_PINS[2], RC_PINS[3], capture ? "hardware capture" : "pin interrupts");
#else
  (void)capture;
#endif
}

void loop()
{
  static uint32_t nextSendMs = millis();
  static uint8_t  seq = 0;
  const uint32_t  nowMs = millis();
  receiver.update();
  if (static_cast<int32_t>(nowMs - nextSendMs) < 0)
  {
    return;
  }
  nextSendMs += rclink::SEND_PERIOD_MS;

  rclink::Frame frame;
  frame.seq = seq++;
  for (uint8_t i = 0; i < rclink::CHANNELS; i++)
  {
    frame.channelUs[i] = receiver.pulseUs(i);
  }
  const bool lost = receiver.signalLost();
  frame.flags = lost ? rclink::FLAG_RX_LOST : 0;

  const uint32_t blinkMs = lost ? 100 : 500;
  digitalWrite(PIN_LED, ((nowMs / blinkMs) % 2) ? HIGH : LOW);

  uint8_t bytes[rclink::FRAME_BYTES];
  rclink::encode(frame, bytes);
  for (Link& link : LINKS)
  {
    if (!(BRIDGE_CONSOLE && link.isConsole))
    {
      link.uart.write(bytes, sizeof(bytes));  // 13 bytes fit the UART FIFO, never blocks
    }
  }

#if BRIDGE_CONSOLE
  static uint32_t nextPrintMs = 0;
  if (static_cast<int32_t>(nowMs - nextPrintMs) >= 0)
  {
    nextPrintMs = nowMs + PRINT_PERIOD_MS;
    Serial.printf("CH1 %4u  CH2 %4u  CH3 %4u  CH4 %4u  %s  (raw %4u %4u %4u %4u)\n", frame.channelUs[0],
                  frame.channelUs[1], frame.channelUs[2], frame.channelUs[3], lost ? "LOST" : "ok",
                  receiver.rawUs(0), receiver.rawUs(1), receiver.rawUs(2), receiver.rawUs(3));
  }
#endif
}
