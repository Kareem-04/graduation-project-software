#include "BridgeLog.hpp"

void BridgeLog::begin(Print& console)
{
  m_console = &console;
  m_mutex = xSemaphoreCreateMutex();
}

size_t BridgeLog::write(uint8_t c)
{
  if (m_console != nullptr)
  {
    m_console->write(c);
  }
  if (c == '\n')
  {
    commitLine();
  }
  else if ((c != '\r') && (m_currentLength < LENGTH - 1))
  {
    m_current[m_currentLength++] = static_cast<char>(c);
  }
  return 1;
}

size_t BridgeLog::write(const uint8_t* buffer, size_t size)
{
  for (size_t i = 0; i < size; i++)
  {
    write(buffer[i]);
  }
  return size;
}

void BridgeLog::commitLine()
{
  m_current[m_currentLength] = '\0';
  if ((m_mutex != nullptr) && (xSemaphoreTake(m_mutex, pdMS_TO_TICKS(5)) == pdTRUE))
  {
    memcpy(m_lines[m_seq % LINES], m_current, m_currentLength + 1);
    m_seq++;
    xSemaphoreGive(m_mutex);
  }
  m_currentLength = 0;
}

void BridgeLog::copySince(uint32_t after, char* out, size_t size)
{
  size_t n = 0;
  auto   put = [&](char c)
  {
    if (n < size - 4)
    {
      out[n++] = c;
    }
  };
  if ((m_mutex == nullptr) || (xSemaphoreTake(m_mutex, pdMS_TO_TICKS(50)) != pdTRUE))
  {
    snprintf(out, size, "{\"seq\":%lu,\"lines\":[]}", static_cast<unsigned long>(after));
    return;
  }
  n = static_cast<size_t>(snprintf(out, size, "{\"seq\":%lu,\"lines\":[", static_cast<unsigned long>(m_seq)));
  const uint32_t oldest = (m_seq > LINES) ? (m_seq - LINES) : 0;
  bool           first = true;
  for (uint32_t s = (after > oldest) ? after : oldest; s < m_seq; s++)
  {
    if (!first)
    {
      put(',');
    }
    first = false;
    put('"');
    for (const char* p = m_lines[s % LINES]; *p != '\0'; p++)
    {
      put(((*p == '"') || (*p == '\\') || (*p < ' ')) ? '\'' : *p);
    }
    put('"');
  }
  xSemaphoreGive(m_mutex);
  out[n++] = ']';
  out[n++] = '}';
  out[n] = '\0';
}
