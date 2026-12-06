/**
 * @file   FlightRecorder.cpp
 */
#include "FlightRecorder.hpp"

#include <LittleFS.h>
#include <WebServer.h>
#include <stdarg.h>

namespace
{
constexpr uint16_t FORMAT_VERSION = 1;
constexpr size_t   RING_BYTES_PSRAM = 512 * 1024;  // ~138 s at 50 Hz
constexpr size_t   RING_BYTES_HEAP = 48 * 1024;    // no PSRAM: ~13 s
constexpr uint32_t TAIL_MS = 2000;                 // keeps recording this long after the disarm
constexpr uint32_t WRITE_PERIOD_MS = 20;           // one flash write per period while saving
constexpr size_t   WRITE_BYTES = 2048;             // per write

enum SampleFlags : uint8_t
{
  SF_RADIO = 0x01,
  SF_FLYING = 0x02,
  SF_BODY = 0x04,
  SF_CHAIN = 0x08,
};

bool headerOk(const rec::Header& h)
{
  return (memcmp(h.magic, "SREC", 4) == 0) && (h.version == FORMAT_VERSION) && (h.sampleBytes == sizeof(rec::Sample))
         && (h.units == rec::UNITS);
}
}  // namespace

void FlightRecorder::fileName(uint8_t index, char (&out)[12])
{
  snprintf(out, sizeof(out), "/f%u.bin", index);
}

bool FlightRecorder::begin(Print& log)
{
  m_log = &log;
  m_fileMutex = xSemaphoreCreateMutex();
  size_t bytes = RING_BYTES_PSRAM;
  if (psramFound())
  {
    m_ring = static_cast<rec::Sample*>(ps_malloc(bytes));
  }
  if (m_ring == nullptr)
  {
    bytes = RING_BYTES_HEAP;
    m_ring = static_cast<rec::Sample*>(malloc(bytes));
  }
  m_capacity = (m_ring != nullptr) ? static_cast<uint32_t>(bytes / sizeof(rec::Sample)) : 0;
  m_fsOk = LittleFS.begin(true);  // formats the "spiffs" partition the first time
  loadInfo();
  m_log->printf("flight recorder: %.0f s buffer (%s), flash %s, last flight #%lu\n", capacitySeconds(),
                (bytes == RING_BYTES_PSRAM) ? "PSRAM" : "no PSRAM", m_fsOk ? "ok" : "FAILED",
                static_cast<unsigned long>(m_nextFlightNo - 1));
  return (m_capacity > 0) && m_fsOk && (m_fileMutex != nullptr);
}

void FlightRecorder::startFlight(FillHeader fill)
{
  m_header = {};
  memcpy(m_header.magic, "SREC", 4);
  m_header.version = FORMAT_VERSION;
  m_header.sampleBytes = sizeof(rec::Sample);
  m_header.rateHz = rec::RATE_HZ;
  m_header.units = rec::UNITS;
  if (fill != nullptr)
  {
    fill(m_header);
  }
  m_header.flightNo = m_nextFlightNo++;
  m_head = 0;
  m_count = 0;
  m_total = 0;
  m_flying = 0;
  memset(m_sum, 0, sizeof(m_sum));
  memset(m_unitSum, 0, sizeof(m_unitSum));
  memset(m_unitN, 0, sizeof(m_unitN));
  m_startMs = millis();
  m_state = State::RECORDING;
  m_log->printf("[rec] flight #%lu recording\n", static_cast<unsigned long>(m_header.flightNo));
}

void FlightRecorder::record(const rec::Sample& sample, bool armed, const char* endReason, FillHeader fill)
{
  const uint32_t nowMs = millis();
  switch (m_state)
  {
    case State::IDLE:
      if (!armed || (m_capacity == 0))
      {
        return;
      }
      startFlight(fill);
      break;
    case State::RECORDING:
      if (!armed)
      {
        m_disarmMs = nowMs;
        strncpy(m_header.endReason, (endReason != nullptr) ? endReason : "", sizeof(m_header.endReason) - 1);
        m_state = State::TAIL;
      }
      break;
    case State::TAIL:
      if (armed)
      {
        m_state = State::RECORDING;  // armed again within 2 s: the same flight goes on
      }
      else if ((nowMs - m_disarmMs) >= TAIL_MS)
      {
        finishSummary();
        m_header.samples = m_count;
        m_header.dropped = m_total - m_count;
        m_header.durationMs = nowMs - m_startMs;
        m_saved = 0;
        m_state = m_fsOk ? State::SAVING : State::IDLE;
        if (!m_fsOk)
        {
          m_log->println("[rec] flash not available: flight not saved");
        }
        return;
      }
      break;
    case State::SAVING:
      return;  // a new flight while the last one is saved (single mode) is not recorded
  }

  rec::Sample& s = m_ring[m_head];
  s = sample;
  s.tMs = nowMs - m_startMs;
  m_head = (m_head + 1) % m_capacity;
  if (m_count < m_capacity)
  {
    m_count++;
  }
  m_total++;
  accumulate(s);
}

void FlightRecorder::accumulate(const rec::Sample& s)
{
  if ((s.flags & SF_FLYING) == 0)
  {
    return;
  }
  m_flying++;
  m_sum[0] += s.pitchSetCdeg * 0.01;
  m_sum[1] += s.rollSetCdeg * 0.01;
  m_sum[2] += s.bodyPitchCdeg * 0.01;
  m_sum[3] += s.bodyRDdps * 0.1;
  m_sum[4] += s.pitchShift * 1e-4;
  m_sum[5] += s.yawCmd * 1e-4;
  m_sum[6] += s.collective * 1e-4;
  for (uint8_t i = 0; i < rec::UNITS; i++)
  {
    const rec::UnitSample& u = s.unit[i];
    if (((u.flags & 0x80) == 0) || (u.escLeftUs == 0))
    {
      continue;  // not fresh, or no outputs frame from this module
    }
    m_unitN[i]++;
    m_unitSum[i][0] += u.rollCdeg * 0.01;
    m_unitSum[i][1] += u.pitchCdeg * 0.01;
    m_unitSum[i][2] += u.servoLeftUs;
    m_unitSum[i][3] += u.servoRightUs;
    m_unitSum[i][4] += static_cast<double>(u.escLeftUs) - static_cast<double>(u.escRightUs);
  }
}

void FlightRecorder::finishSummary()
{
  rec::Summary& m = m_header.summary;
  m = {};
  m.flyingSamples = m_flying;
  if (m_flying > 0)
  {
    const double n = static_cast<double>(m_flying);
    m.pitchSetDeg = static_cast<float>(m_sum[0] / n);
    m.rollSetDeg = static_cast<float>(m_sum[1] / n);
    m.bodyPitchDeg = static_cast<float>(m_sum[2] / n);
    m.yawRateDps = static_cast<float>(m_sum[3] / n);
    m.pitchShift = static_cast<float>(m_sum[4] / n);
    m.yawCmd = static_cast<float>(m_sum[5] / n);
    m.collective = static_cast<float>(m_sum[6] / n);
  }
  for (uint8_t i = 0; i < rec::UNITS; i++)
  {
    if (m_unitN[i] == 0)
    {
      continue;
    }
    const double n = static_cast<double>(m_unitN[i]);
    m.unit[i].rollDeg = static_cast<float>(m_unitSum[i][0] / n);
    m.unit[i].pitchDeg = static_cast<float>(m_unitSum[i][1] / n);
    m.unit[i].servoLeftUs = static_cast<float>(m_unitSum[i][2] / n);
    m.unit[i].servoRightUs = static_cast<float>(m_unitSum[i][3] / n);
    m.unit[i].escDiffUs = static_cast<float>(m_unitSum[i][4] / n);
  }
}

bool FlightRecorder::beginSave()
{
  if (!m_haveMutex)
  {
    if (xSemaphoreTake(m_fileMutex, 0) != pdTRUE)
    {
      return false;  // a download is running: try again next loop
    }
    m_haveMutex = true;
  }
  char older[12];
  char newest[12];
  fileName(1, older);
  fileName(0, newest);
  if (LittleFS.exists(older))
  {
    LittleFS.remove(older);
  }
  if (LittleFS.exists(newest))
  {
    LittleFS.rename(newest, older);
  }
  m_file = LittleFS.open(newest, "w");
  const bool ok = m_file && (m_file.write(reinterpret_cast<const uint8_t*>(&m_header), sizeof(m_header)) == sizeof(m_header));
  if (!ok)
  {
    m_log->println("[rec] could not create the flight file: flight not saved");
    if (m_file)
    {
      m_file.close();
    }
    xSemaphoreGive(m_fileMutex);
    m_haveMutex = false;
    m_state = State::IDLE;
    return false;
  }
  m_lastWriteMs = millis();
  return true;
}

void FlightRecorder::service(bool mayWrite)
{
  if ((m_state != State::SAVING) || !mayWrite)
  {
    return;
  }
  if (!m_file)
  {
    beginSave();
    return;  // the header write was this loop's flash time
  }
  const uint32_t nowMs = millis();
  if ((nowMs - m_lastWriteMs) < WRITE_PERIOD_MS)
  {
    return;
  }
  m_lastWriteMs = nowMs;

  // Ring order: oldest first. One contiguous run per call, at most WRITE_BYTES.
  const uint32_t oldest = (m_head + m_capacity - m_count) % m_capacity;
  const uint32_t index = (oldest + m_saved) % m_capacity;
  uint32_t       n = WRITE_BYTES / sizeof(rec::Sample);
  n = min(n, m_count - m_saved);
  n = min(n, m_capacity - index);
  bool ok = true;
  if (n > 0)
  {
    const size_t bytes = n * sizeof(rec::Sample);
    ok = m_file.write(reinterpret_cast<const uint8_t*>(&m_ring[index]), bytes) == bytes;
    m_saved += n;
  }
  if (!ok || (m_saved >= m_count))
  {
    m_file.close();
    xSemaphoreGive(m_fileMutex);
    m_haveMutex = false;
    m_state = State::IDLE;
    loadInfo();
    if (ok)
    {
      m_log->printf("[rec] flight #%lu saved: %.1f s, %lu samples%s\n", static_cast<unsigned long>(m_header.flightNo),
                    m_header.durationMs * 0.001f, static_cast<unsigned long>(m_header.samples),
                    (m_header.dropped > 0) ? " (start cut: longer than the buffer)" : "");
    }
    else
    {
      m_log->println("[rec] flash write FAILED (full?): flight incomplete");
    }
  }
}

const char* FlightRecorder::armInhibit()
{
  if (m_state != State::SAVING)
  {
    return nullptr;
  }
  snprintf(m_inhibitText, sizeof(m_inhibitText), "no arm: saving the flight log (%u %%), a few seconds",
           savePercent());
  return m_inhibitText;
}

const char* FlightRecorder::stateName() const
{
  switch (m_state)
  {
    case State::RECORDING:
    case State::TAIL:
      return "recording";
    case State::SAVING:
      return "saving";
    default:
      return m_capacity ? "idle" : "no buffer";
  }
}

uint8_t FlightRecorder::savePercent() const
{
  return (m_count == 0) ? 0 : static_cast<uint8_t>((100ULL * m_saved) / m_count);
}

float FlightRecorder::recordedSeconds() const
{
  return static_cast<float>(m_count) / rec::RATE_HZ;
}

float FlightRecorder::capacitySeconds() const
{
  return static_cast<float>(m_capacity) / rec::RATE_HZ;
}

void FlightRecorder::loadInfo()
{
  uint32_t highest = 0;
  for (uint8_t i = 0; i < FILES; i++)
  {
    m_info[i] = {};
    char name[12];
    fileName(i, name);
    if (!m_fsOk || !LittleFS.exists(name))
    {
      continue;
    }
    File        f = LittleFS.open(name, "r");
    rec::Header h;
    if (f && (f.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) == sizeof(h)) && headerOk(h))
    {
      rec::FlightInfo& info = m_info[i];
      info.valid = true;
      info.flightNo = h.flightNo;
      info.durationMs = h.durationMs;
      info.samples = h.samples;
      info.dropped = h.dropped;
      memcpy(info.endReason, h.endReason, sizeof(info.endReason));
      info.endReason[sizeof(info.endReason) - 1] = '\0';
      info.summary = h.summary;
      memcpy(info.unitId, h.unitId, sizeof(info.unitId));
      highest = max(highest, h.flightNo);
    }
    if (f)
    {
      f.close();
    }
  }
  m_nextFlightNo = max(m_nextFlightNo, highest + 1);
}

bool FlightRecorder::command(const char* line)
{
  if (strncmp(line, "rec", 3) != 0 || ((line[3] != '\0') && (line[3] != ' ')))
  {
    return false;
  }
  const char* arg = line + 3;
  while (*arg == ' ')
  {
    arg++;
  }
  if (strcmp(arg, "clear") == 0)
  {
    if ((m_state == State::SAVING) || (xSemaphoreTake(m_fileMutex, pdMS_TO_TICKS(200)) != pdTRUE))
    {
      m_log->println("busy (saving or downloading), try again");
      return true;
    }
    for (uint8_t i = 0; i < FILES; i++)
    {
      char name[12];
      fileName(i, name);
      LittleFS.remove(name);
    }
    xSemaphoreGive(m_fileMutex);
    loadInfo();
    m_log->println("saved flights deleted");
    return true;
  }
  m_log->printf("recorder %s, %.0f s buffer at %u Hz; download http://192.168.4.1/api/rec?f=0 (newest) or f=1\n",
                stateName(), capacitySeconds(), rec::RATE_HZ);
  for (uint8_t i = 0; i < FILES; i++)
  {
    const rec::FlightInfo& f = m_info[i];
    if (!f.valid)
    {
      m_log->printf("  f=%u: empty\n", i);
      continue;
    }
    const rec::Summary& s = f.summary;
    m_log->printf("  f=%u: flight #%lu %.1f s, ended: %s | flying %.1f s, held pitch %+.2f roll %+.2f deg\n", i,
                  static_cast<unsigned long>(f.flightNo), f.durationMs * 0.001f, f.endReason,
                  static_cast<float>(s.flyingSamples) / rec::RATE_HZ, s.pitchSetDeg, s.rollSetDeg);
  }
  return true;
}

// ---- CSV download (web task) ------------------------------------------------------------------------------------

namespace
{
class CsvOut
{
public:
  void begin(WebServer& server)
  {
    m_server = &server;
    m_len = 0;
  }
  void add(const char* format, ...) __attribute__((format(printf, 2, 3)))
  {
    va_list args;
    va_start(args, format);
    const int n = vsnprintf(m_buf + m_len, sizeof(m_buf) - m_len, format, args);
    va_end(args);
    if (n > 0)
    {
      m_len = min(m_len + static_cast<size_t>(n), sizeof(m_buf) - 1);
    }
    if (m_len > sizeof(m_buf) - 512)
    {
      flush();
    }
  }
  void flush()
  {
    if (m_len > 0)
    {
      m_server->sendContent(m_buf, m_len);
      m_len = 0;
    }
  }

private:
  WebServer* m_server = nullptr;
  char       m_buf[3072];
  size_t     m_len = 0;
};
}  // namespace

void FlightRecorder::streamCsv(WebServer& server)
{
  const long index = server.hasArg("f") ? server.arg("f").toInt() : 0;
  if ((index < 0) || (index >= FILES) || !m_fsOk)
  {
    server.send(400, "text/plain", "f=0 (newest) or f=1");
    return;
  }
  if (xSemaphoreTake(m_fileMutex, pdMS_TO_TICKS(100)) != pdTRUE)
  {
    server.send(503, "text/plain", "saving a flight right now: try again in a few seconds");
    return;
  }
  char name[12];
  fileName(static_cast<uint8_t>(index), name);
  File        f = LittleFS.open(name, "r");
  rec::Header h;
  if (!f || (f.read(reinterpret_cast<uint8_t*>(&h), sizeof(h)) != sizeof(h)) || !headerOk(h))
  {
    if (f)
    {
      f.close();
    }
    xSemaphoreGive(m_fileMutex);
    server.send(404, "text/plain", "no flight saved there");
    return;
  }

  char disposition[64];
  snprintf(disposition, sizeof(disposition), "attachment; filename=\"saar_flight_%lu.csv\"",
           static_cast<unsigned long>(h.flightNo));
  server.sendHeader("Content-Disposition", disposition);
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "");

  static CsvOut o;  // 3 KB: kept off the web task's stack (only the web task downloads)
  o.begin(server);

  const ChainSettings& cs = h.settings;
  const rec::Summary&  s = h.summary;
  o.add("# SAAR flight %lu, %.1f s, %lu samples at %u Hz%s\n", static_cast<unsigned long>(h.flightNo),
        h.durationMs * 0.001f, static_cast<unsigned long>(h.samples), h.rateHz,
        h.dropped ? " (start cut: longer than the buffer)" : "");
  o.add("# ended: %s\n", h.endReason);
  o.add("# layout: front unit %u, rear unit %u, reversed mask 0x%02x | pitch loop %s, yaw loop %s, yaw output %s\n",
        cs.frontUnit, cs.rearUnit, cs.reversedMask, cs.pitchOn ? "on" : "off", cs.yawOn ? "on" : "off",
        cs.yawReversed ? "reversed" : "normal");
  o.add("# bridge: thr %.2f diff %.2f ion %.2f mp %.1f mr %.1f my %.0f pa %.2f pr %.0f pt %.2f rt %.2f\n",
        cs.maxThrottle, cs.maxDiff, cs.iEnableThrottle, cs.maxPitchDeg, cs.maxRollDeg, cs.maxYawRateDps,
        cs.pitchAngleP, cs.maxPitchRateDps, cs.pitchTrimDeg, cs.rollTrimDeg);
  o.add("# pitch rate PID: pp %.6g pi %.6g pd %.6g pil %.3f pout %.3f | yaw rate PID: yp %.6g yi %.6g yd %.6g yil %.3f "
        "yout %.3f\n",
        cs.pitchRate.kp, cs.pitchRate.ki, cs.pitchRate.kd, cs.pitchRate.iLimit, cs.pitchRate.outLimit, cs.yawRate.kp,
        cs.yawRate.ki, cs.yawRate.kd, cs.yawRate.iLimit, cs.yawRate.outLimit);
  for (uint8_t u = 0; u < rec::UNITS; u++)
  {
    o.add("# unit %u (%s) settings:", h.unitId[u], h.unitPos[u] ? "front" : "rear");
    for (uint8_t k = 0; k < chainlink::KEY_COUNT; k++)
    {
      if (h.unitParamMask[u] & (1u << k))
      {
        o.add(" %s %.6g", chainlink::configKeyName(k), h.unitParams[u][k]);
      }
      else
      {
        o.add(" %s ?", chainlink::configKeyName(k));
      }
    }
    o.add("\n");
  }
  o.add("# summary while flying (%.1f s): held pitch target %+.2f deg, roll target %+.2f deg (if it was held in place, "
        "these are the trims pt / rt it needs) | body pitch %+.2f deg | yaw rate %+.1f deg/s | shift %+.4f | yaw cmd "
        "%+.3f | collective %.3f\n",
        static_cast<float>(s.flyingSamples) / rec::RATE_HZ, s.pitchSetDeg, s.rollSetDeg, s.bodyPitchDeg, s.yawRateDps,
        s.pitchShift, s.yawCmd, s.collective);
  for (uint8_t u = 0; u < rec::UNITS; u++)
  {
    const rec::UnitSummary& us = s.unit[u];
    o.add("# summary unit %u: roll %+.2f deg, pitch %+.2f deg, servo L %.0f us R %.0f us, ESC L-R %+.1f us\n",
          h.unitId[u], us.rollDeg, us.pitchDeg, us.servoLeftUs, us.servoRightUs, us.escDiffUs);
  }

  o.add("t_s,state,radio_ok,flying,stick_roll,stick_pitch,stick_yaw,stick_thr,collective,pitch_set_deg,roll_set_deg,"
        "pitch_trim_deg,roll_trim_deg,body_pitch_deg,body_q_dps,body_r_dps,heading_deg,pitch_shift,yaw_cmd");
  for (uint8_t u = 0; u < rec::UNITS; u++)
  {
    const unsigned id = h.unitId[u];
    const char*    p = h.unitPos[u] ? "front" : "rear";
    o.add(",u%u_%s_flags,u%u_pitch_deg,u%u_roll_deg,u%u_q_dps,u%u_r_dps,u%u_thr_sp,u%u_esc_l_us,u%u_esc_r_us,"
          "u%u_servo_l_us,u%u_servo_r_us",
          id, p, id, id, id, id, id, id, id, id, id);
  }
  o.add("\n");

  static rec::Sample block[16];
  uint32_t    left = h.samples;
  while (left > 0)
  {
    const uint32_t n = min<uint32_t>(left, 16);
    const size_t   bytes = n * sizeof(rec::Sample);
    if (f.read(reinterpret_cast<uint8_t*>(block), bytes) != bytes)
    {
      break;
    }
    for (uint32_t i = 0; i < n; i++)
    {
      const rec::Sample& r = block[i];
      o.add("%.2f,%u,%u,%u,%.3f,%.3f,%.3f,%.3f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.4f,%.4f", r.tMs * 0.001f,
            r.state, (r.flags & SF_RADIO) ? 1 : 0, (r.flags & SF_FLYING) ? 1 : 0, r.stickRoll * 0.001f,
            r.stickPitch * 0.001f, r.stickYaw * 0.001f, r.stickThrottle * 0.001f, r.collective * 1e-4f,
            r.pitchSetCdeg * 0.01f, r.rollSetCdeg * 0.01f, r.pitchTrimCdeg * 0.01f, r.rollTrimCdeg * 0.01f,
            r.bodyPitchCdeg * 0.01f, r.bodyQDdps * 0.1f, r.bodyRDdps * 0.1f, r.headingDdeg * 0.1f, r.pitchShift * 1e-4f,
            r.yawCmd * 1e-4f);
      for (uint8_t u = 0; u < rec::UNITS; u++)
      {
        const rec::UnitSample& us = r.unit[u];
        o.add(",%u,%.2f,%.2f,%.1f,%.1f,%.4f,%u,%u,%u,%u", us.flags, us.pitchCdeg * 0.01f, us.rollCdeg * 0.01f,
              us.qDdps * 0.1f, us.rDdps * 0.1f, us.throttle * 1e-4f, us.escLeftUs, us.escRightUs, us.servoLeftUs,
              us.servoRightUs);
      }
      o.add("\n");
    }
    left -= n;
  }
  o.flush();
  server.sendContent("");  // last chunk
  f.close();
  xSemaphoreGive(m_fileMutex);
}
