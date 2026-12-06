#include "JointServos.hpp"

#include <Preferences.h>

namespace
{
constexpr uint32_t SERVO_HZ = 50;
constexpr uint8_t  RESOLUTION_BITS = 14;
constexpr uint32_t PERIOD_US = 1000000UL / SERVO_HZ;
}  // namespace

bool JointServos::begin(const uint8_t* pins, uint8_t count)
{
  m_count = (count > MAX) ? MAX : count;
  for (uint8_t i = 0; i < m_count; i++)
  {
    m_pins[i] = pins[i];
    m_us[i] = DEFAULT_US;
  }
  Preferences prefs;
  if (prefs.begin("joints", true))
  {
    uint16_t     stored[MAX] = {};
    const size_t n = prefs.getBytes("us", stored, sizeof(stored));
    m_rcMode = prefs.getBool("rc", true);
    prefs.end();
    if (n == sizeof(stored))
    {
      for (uint8_t i = 0; i < m_count; i++)
      {
        if ((stored[i] >= MIN_US) && (stored[i] <= MAX_US))
        {
          m_us[i] = stored[i];
        }
      }
    }
  }
  bool ok = true;
  for (uint8_t i = 0; i < m_count; i++)
  {
    ok = ledcAttach(m_pins[i], SERVO_HZ, RESOLUTION_BITS) && ok;
    write(i);
  }
  return ok;
}

bool JointServos::set(uint8_t index, uint16_t pulseUs)
{
  if (index >= m_count)
  {
    return false;
  }
  m_us[index] = constrain(pulseUs, MIN_US, MAX_US);
  write(index);
  return true;
}

bool JointServos::save() const
{
  Preferences prefs;
  if (!prefs.begin("joints", false))
  {
    return false;
  }
  uint16_t stored[MAX] = {};
  for (uint8_t i = 0; i < MAX; i++)
  {
    stored[i] = (i < m_count) ? m_us[i] : DEFAULT_US;
  }
  const size_t n = prefs.putBytes("us", stored, sizeof(stored));
  const bool   rcOk = prefs.putBool("rc", m_rcMode) > 0;
  prefs.end();
  return (n == sizeof(stored)) && rcOk;
}

void JointServos::write(uint8_t index)
{
  const uint32_t duty = (static_cast<uint32_t>(m_us[index]) << RESOLUTION_BITS) / PERIOD_US;
  ledcWrite(m_pins[index], duty);
}
