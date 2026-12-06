/**
 * @file   ShapeEstimator.hpp
 * @brief  Shape of the chain from the joint servo pulses the bridge sends: joint angles -> forward kinematics ->
 *         link positions and centre of gravity, drawn by the control panel.
 *
 * Kinematics as in the team's simulation (Dragon-Drone, dragon_mathematics.py): link i spans L along its own x
 * axis, joint j between link j-1 and link j turns yaw about the parent z, then pitch about the turned y:
 *     p(i+1) = p(i) + R(i) [L 0 0]^T,   R(i+1) = R(i) Rz(yaw) Ry(pitch),   + pitch = the child link points down.
 * Link 0 is the REAR module's link, the chain runs forward (+x) to the front module. The base attitude is the body
 * pitch measured by the modules and the integrated heading (it drifts: no magnetometer).
 *
 * Joint angles are not measured (hobby servos give no feedback): each servo's pulse is turned into an angle with
 * the centre pulse and degrees per microsecond set per servo (`shape servo ...`). Equal link masses are assumed
 * for the centre of gravity. Settings in flash (Preferences "shape").
 */
#pragma once

#include <Arduino.h>

struct ServoMap
{
  uint8_t  joint;     // 0 = not a joint servo, 1.. = the joint between link joint-1 and link joint
  uint8_t  axis;      // 0 = yaw, 1 = pitch
  uint16_t centreUs;  // pulse that holds this axis straight
  float    degPerUs;  // signed: the sign sets which way a longer pulse turns the joint
};

struct ShapeSettings
{
  uint16_t version;
  float    linkLengthM;
  ServoMap servo[6];
};

class ShapeEstimator
{
public:
  static constexpr uint8_t MAX_LINKS = 4;
  static constexpr uint8_t SERVOS = 6;

  void begin(uint8_t links);

  /** @param pulses  joint servo pulses (us), servo 1 first. */
  void update(const uint16_t* pulses, uint8_t count, float pitchDeg, float headingDeg);

  /** Console: shape | shape len M | shape servo N JOINT y|p CENTRE DEG_PER_US | shape save | shape defaults */
  bool command(const char* line, Print& out);
  void print(Print& out) const;

  uint8_t links() const { return m_links; }
  const ShapeSettings& settings() const { return m_set; }
  /** Vertices (links + 1) relative to the centre of gravity, metres, x forward / y left / z up (level frame). */
  const float (*points() const)[3] { return m_points; }
  float jointYawDeg(uint8_t joint) const { return m_yawDeg[joint]; }
  float jointPitchDeg(uint8_t joint) const { return m_pitchDeg[joint]; }

private:
  void defaults();
  bool load();
  bool save() const;

  ShapeSettings m_set = {};
  uint8_t       m_links = 2;
  float         m_points[MAX_LINKS + 1][3] = {};
  float         m_yawDeg[MAX_LINKS] = {};    // index = joint number (0 unused)
  float         m_pitchDeg[MAX_LINKS] = {};
};
