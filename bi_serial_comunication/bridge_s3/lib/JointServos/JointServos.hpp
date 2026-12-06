/**
 * @file   JointServos.hpp
 * @brief  The chain's joint servos, driven by the bridge: each one holds the pulse width set from the bridge console
 *         (saved in the bridge's flash, Preferences "joints"), 50 Hz, from boot on.
 *
 * RC mode (default, saved): servos 1-3 (GPIO 2, 3, 4) follow receiver CH5 and servos 4-6 (GPIO 5, 6, 7) follow
 * CH6, pulse for pulse. A channel that stops pulsing leaves its servos where they are. RC mode off: each servo holds
 * the pulse set from the console. Later the chain master will set them from the shape planner. Pulses are limited
 * to MIN_US..MAX_US.
 */
#pragma once

#include <Arduino.h>

class JointServos
{
public:
  static constexpr uint8_t  MAX = 6;
  static constexpr uint16_t MIN_US = 800;
  static constexpr uint16_t MAX_US = 2200;
  static constexpr uint16_t DEFAULT_US = 1500;

  /** Loads the saved pulses (1500 us if none) and starts the outputs. @return false if an output failed to start. */
  bool begin(const uint8_t* pins, uint8_t count);

  uint8_t  count() const { return m_count; }
  uint8_t  pin(uint8_t index) const { return m_pins[index]; }
  uint16_t pulseUs(uint8_t index) const { return m_us[index]; }

  /** Sets one servo (0-based) and applies it at once. @return false for a bad index (the pulse is clamped). */
  bool set(uint8_t index, uint16_t pulseUs);

  /** Servos 1-3 follow CH5, 4-6 follow CH6 (applied in the bridge loop). Saved with save(). */
  bool rcMode() const { return m_rcMode; }
  void setRcMode(bool on) { m_rcMode = on; }

  bool save() const;

private:
  void write(uint8_t index);

  uint8_t  m_pins[MAX] = {};
  uint16_t m_us[MAX] = {};
  uint8_t  m_count = 0;
  bool     m_rcMode = true;
};
