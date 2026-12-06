#include "ShapeEstimator.hpp"

#include <Preferences.h>
#include <math.h>
#include <string.h>

namespace
{
constexpr uint16_t VERSION = 1;

using Mat = float[3][3];

void mul(const Mat a, const Mat b, Mat out)
{
  for (int i = 0; i < 3; i++)
  {
    for (int j = 0; j < 3; j++)
    {
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
}

void rotZ(float a, Mat m)
{
  const float c = cosf(a), s = sinf(a);
  const Mat   r = {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
  memcpy(m, r, sizeof(r));
}

void rotY(float a, Mat m)
{
  const float c = cosf(a), s = sinf(a);
  const Mat   r = {{c, 0, s}, {0, 1, 0}, {-s, 0, c}};
  memcpy(m, r, sizeof(r));
}
}  // namespace

void ShapeEstimator::begin(uint8_t links)
{
  m_links = (links < 1) ? 1 : ((links > MAX_LINKS) ? MAX_LINKS : links);
  if (!load())
  {
    defaults();
  }
}

void ShapeEstimator::defaults()
{
  m_set = {};
  m_set.version = VERSION;
  m_set.linkLengthM = 0.30f;
  for (uint8_t i = 0; i < SERVOS; i++)
  {
    m_set.servo[i] = {0, 0, 1500, 0.09f};  // MG996R-like: ~90 deg per 1000 us
  }
  m_set.servo[0].joint = 1;  // servo 1: joint 1 yaw
  m_set.servo[1].joint = 1;  // servo 2: joint 1 pitch
  m_set.servo[1].axis = 1;
}

bool ShapeEstimator::load()
{
  Preferences prefs;
  if (!prefs.begin("shape", true))
  {
    return false;
  }
  ShapeSettings stored = {};
  const size_t  n = prefs.getBytes("set", &stored, sizeof(stored));
  prefs.end();
  if ((n != sizeof(stored)) || (stored.version != VERSION) || !(stored.linkLengthM > 0.0f))
  {
    return false;
  }
  m_set = stored;
  return true;
}

bool ShapeEstimator::save() const
{
  Preferences prefs;
  if (!prefs.begin("shape", false))
  {
    return false;
  }
  const size_t n = prefs.putBytes("set", &m_set, sizeof(m_set));
  prefs.end();
  return n == sizeof(m_set);
}

void ShapeEstimator::update(const uint16_t* pulses, uint8_t count, float pitchDeg, float headingDeg)
{
  for (uint8_t j = 0; j < MAX_LINKS; j++)
  {
    m_yawDeg[j] = 0.0f;
    m_pitchDeg[j] = 0.0f;
  }
  for (uint8_t i = 0; (i < count) && (i < SERVOS); i++)
  {
    const ServoMap& s = m_set.servo[i];
    if ((s.joint == 0) || (s.joint >= m_links))
    {
      continue;
    }
    const float deg = (static_cast<float>(pulses[i]) - static_cast<float>(s.centreUs)) * s.degPerUs;
    (s.axis == 0 ? m_yawDeg : m_pitchDeg)[s.joint] += deg;
  }

  // Base: rear link, heading then body pitch (the modules' pitch; for a bent chain only an approximation)
  Mat R, a, b, tmp;
  rotZ(headingDeg * DEG_TO_RAD, a);
  rotY(pitchDeg * DEG_TO_RAD, b);
  mul(a, b, R);
  float p[MAX_LINKS + 1][3] = {};
  float cog[3] = {0, 0, 0};
  const float L = m_set.linkLengthM;
  for (uint8_t i = 0; i < m_links; i++)
  {
    if (i > 0)
    {
      rotZ(m_yawDeg[i] * DEG_TO_RAD, a);
      rotY(m_pitchDeg[i] * DEG_TO_RAD, b);
      Mat j;
      mul(a, b, j);
      mul(R, j, tmp);
      memcpy(R, tmp, sizeof(Mat));
    }
    for (int k = 0; k < 3; k++)
    {
      p[i + 1][k] = p[i][k] + R[k][0] * L;
      cog[k] += p[i][k] + R[k][0] * L * 0.5f;
    }
  }
  for (int k = 0; k < 3; k++)
  {
    cog[k] /= static_cast<float>(m_links);
  }
  for (uint8_t i = 0; i <= m_links; i++)
  {
    for (int k = 0; k < 3; k++)
    {
      m_points[i][k] = p[i][k] - cog[k];
    }
  }
}

void ShapeEstimator::print(Print& out) const
{
  out.printf("shape: %u links of %.3f m (link 0 = rear module)\n", m_links, m_set.linkLengthM);
  for (uint8_t i = 0; i < SERVOS; i++)
  {
    const ServoMap& s = m_set.servo[i];
    if (s.joint == 0)
    {
      out.printf("  servo %u: not a joint\n", i + 1);
    }
    else
    {
      out.printf("  servo %u: joint %u %s, straight at %u us, %+.4f deg/us\n", i + 1, s.joint,
                 (s.axis == 0) ? "yaw" : "pitch", s.centreUs, s.degPerUs);
    }
  }
}

bool ShapeEstimator::command(const char* line, Print& out)
{
  if (strncmp(line, "shape", 5) != 0)
  {
    return false;
  }
  char buf[80];
  strncpy(buf, line, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  strtok(buf, " \t");
  char* a[5] = {};
  for (int i = 0; i < 5; i++)
  {
    a[i] = strtok(nullptr, " \t");
  }
  if (a[0] == nullptr)
  {
    print(out);
  }
  else if (strcmp(a[0], "save") == 0)
  {
    out.println(save() ? "shape settings saved" : "shape save FAILED");
  }
  else if (strcmp(a[0], "defaults") == 0)
  {
    defaults();
    out.println("shape defaults loaded (not saved: shape save)");
  }
  else if ((strcmp(a[0], "len") == 0) && (a[1] != nullptr))
  {
    const float len = static_cast<float>(atof(a[1]));
    if ((len < 0.05f) || (len > 2.0f))
    {
      out.println("usage: shape len M   (0.05 .. 2 m, joint to joint)");
    }
    else
    {
      m_set.linkLengthM = len;
      out.printf("link length %.3f m (not saved: shape save)\n", len);
    }
  }
  else if ((strcmp(a[0], "servo") == 0) && (a[4] != nullptr))
  {
    const int   n = atoi(a[1]);
    const int   joint = atoi(a[2]);
    const char  axis = a[3][0];
    const char* rest = strtok(nullptr, " \t");  // the 5th value
    if ((n < 1) || (n > SERVOS) || (joint < 0) || (joint >= m_links) || ((axis != 'y') && (axis != 'p'))
        || (rest == nullptr))
    {
      out.printf("usage: shape servo N JOINT y|p CENTRE_US DEG_PER_US   (N 1..6, JOINT 0 = none .. %u)\n",
                 m_links - 1);
    }
    else
    {
      ServoMap& s = m_set.servo[n - 1];
      s.joint = static_cast<uint8_t>(joint);
      s.axis = (axis == 'y') ? 0 : 1;
      s.centreUs = static_cast<uint16_t>(constrain(atoi(a[4]), 800, 2200));
      s.degPerUs = constrain(static_cast<float>(atof(rest)), -0.5f, 0.5f);
      out.println("servo map set (not saved: shape save)");
      print(out);
    }
  }
  else
  {
    out.println("usage: shape | shape len M | shape servo N JOINT y|p CENTRE_US DEG_PER_US | shape save | shape defaults");
  }
  return true;
}
