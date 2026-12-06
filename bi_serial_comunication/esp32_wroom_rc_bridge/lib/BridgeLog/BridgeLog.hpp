/**
 * @file   BridgeLog.hpp
 * @brief  The bridge's console output: goes to the USB console and is kept (last LINES lines) for the web panel.
 *
 * Written from the main loop, read by the web server task: the line store is guarded by a mutex.
 */
#pragma once

#include <Arduino.h>

class BridgeLog : public Print
{
public:
  static constexpr int LINES = 40;
  static constexpr int LENGTH = 120;

  void begin(Print& console);

  size_t write(uint8_t c) override;
  size_t write(const uint8_t* buffer, size_t size) override;

  /** Writes {"seq":N,"lines":[...]} with the lines after `after` into out (web task). */
  void copySince(uint32_t after, char* out, size_t size);

private:
  void commitLine();

  Print*            m_console = nullptr;
  SemaphoreHandle_t m_mutex = nullptr;
  char              m_lines[LINES][LENGTH] = {};
  uint32_t          m_seq = 0;  // lines committed so far
  char              m_current[LENGTH] = {};
  size_t            m_currentLength = 0;
};
