/**
 * @file   PwmOutput.hpp
 * @brief  One servo/ESC pulse output, commanded in microseconds.
 *
 * ESP32-S3 and ESP32-C3 (no MCPWM on the C3): an LEDC channel (14 bit, ~0.15 us steps at 400 Hz).
 * Classic ESP32: the MCPWM peripheral (1 us steps). There the LEDC write blocked for up to ~20 ms on one channel
 * (measured: the 500 Hz loop fell to 50-340 Hz), while an MCPWM compare value is a register write that takes
 * effect at the start of the next pulse and never waits. Outputs with the same frequency share one MCPWM timer
 * and operator (two outputs per operator), so the two ESCs and the two servos use two timers in total.
 */
#pragma once

#include <Arduino.h>

#if CONFIG_IDF_TARGET_ESP32
#include "driver/mcpwm_prelude.h"
#endif

class PwmOutput
{
public:
  /**
   * @param frequencyHz  50 for analogue servos (MG996R), 50-490 for PWM ESCs.
   * @param minUs/maxUs  every write is clamped to this range.
   * @param initialUs    output from the moment the pin is attached (ESC off / servo centre).
   */
  bool begin(uint8_t pin, uint32_t frequencyHz, uint16_t minUs, uint16_t maxUs, uint16_t initialUs);

  void writeUs(uint16_t pulseUs);
  uint16_t lastUs() const { return m_lastUs; }

private:
  static constexpr uint8_t RESOLUTION_BITS = 14;  // LEDC maximum on the S3 and C3, 0.15 us steps at 400 Hz

  uint8_t  m_pin = 0;
  uint32_t m_periodUs = 20000;
  uint16_t m_minUs = 1000;
  uint16_t m_maxUs = 2000;
  uint16_t m_lastUs = 0;
  bool     m_attached = false;

#if CONFIG_IDF_TARGET_ESP32
  bool attachMcpwm(uint32_t frequencyHz, uint16_t initialUs);
  mcpwm_cmpr_handle_t m_comparator = nullptr;
#endif
};
