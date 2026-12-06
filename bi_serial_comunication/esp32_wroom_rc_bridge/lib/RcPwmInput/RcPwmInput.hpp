/**
 * @file   RcPwmInput.hpp
 * @brief  Measures 4 RC PWM channels (one wire per channel) on the ESP32 (ESP32-WROOM-32U).
 *
 * Pulse edges are timestamped by the MCPWM capture hardware, so the measurement does not depend on
 * interrupt latency (GPIO interrupts + micros() give +-50 us jitter when WiFi/USB/I2C interrupts run).
 * Falls back to GPIO interrupts if the capture units cannot be allocated.
 * A median of the last 3 pulses removes single glitches from motor noise or loose wires.
 */
#pragma once

#include <Arduino.h>
#include "driver/mcpwm_cap.h"

class RcPwmInput
{
public:
  static constexpr uint8_t CHANNELS = 6;        // most it can measure (6 capture inputs)
  static constexpr uint8_t STICK_CHANNELS = 4;  // CH1-CH4: signal loss is judged on these only

  /** @param timeoutUs  a channel that has not pulsed for this long marks the signal as lost. */
  /** @param count  channels wired, 4..6 (CH5/CH6 are only measured and shown, never needed). */
  bool begin(const uint8_t* pins, uint8_t count, uint32_t timeoutUs);
  uint8_t count() const { return m_count; }

  /** Collects new pulses from the interrupts. Call once per control loop. */
  void update();

  /** Filtered pulse width in us (0 until the first pulse arrived). */
  uint16_t pulseUs(uint8_t channel) const { return m_pulseUs[channel]; }

  /** Unfiltered width of the last edge pair, even if it was rejected. For diagnostics. */
  uint16_t rawUs(uint8_t channel) const { return static_cast<uint16_t>(m_capture[channel].rawWidthUs); }

  /** Channel pulsed within the timeout (pulseUs() keeps the last width after the pulses stop). */
  bool channelLive(uint8_t channel) const { return (m_liveMask & (1U << channel)) != 0; }

  bool signalLost() const { return m_signalLost; }
  bool usingHardwareCapture() const { return m_hardwareCapture; }
  uint32_t framesReceived() const { return m_frames; }

private:
  static constexpr uint32_t MIN_VALID_US = 800;
  static constexpr uint32_t MAX_VALID_US = 2200;
  static constexpr uint32_t CAPTURE_CHANNELS_PER_GROUP = 3;  // ESP32: 2 MCPWM groups x 3 capture inputs

  struct Capture
  {
    uint8_t           pin;
    uint32_t          ticksPerUs;
    volatile uint32_t riseStamp;  // capture ticks or micros
    volatile uint32_t widthUs;
    volatile uint32_t rawWidthUs;
    volatile uint32_t lastPulseUs;
    volatile bool     fresh;
  };

  bool beginHardwareCapture();
  void beginGpioInterrupts();
  static bool IRAM_ATTR onCapture(mcpwm_cap_channel_handle_t channel, const mcpwm_capture_event_data_t* event,
                                  void* arg);
  static void IRAM_ATTR onEdge(void* arg);
  static void IRAM_ATTR storeWidth(Capture* capture, uint32_t widthUs);
  static uint16_t median3(uint16_t a, uint16_t b, uint16_t c);

  Capture  m_capture[CHANNELS] = {};
  uint16_t m_history[CHANNELS][3] = {};
  uint8_t  m_historyIndex[CHANNELS] = {};
  uint16_t m_pulseUs[CHANNELS] = {};
  uint8_t  m_count = 0;
  uint32_t m_timeoutUs = 250000;
  uint32_t m_frames = 0;
  uint8_t  m_liveMask = 0;  // bit n set: channel n pulsed within the timeout
  bool     m_signalLost = true;
  bool     m_hardwareCapture = false;
};
