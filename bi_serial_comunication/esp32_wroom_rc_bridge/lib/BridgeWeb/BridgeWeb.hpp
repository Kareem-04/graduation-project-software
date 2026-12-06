/**
 * @file   BridgeWeb.hpp
 * @brief  The SAAR control panel: WiFi access point + web page on the bridge. Replaces the modules' own pages.
 *
 * Join the WiFi network (SSID / password in main.cpp) and open http://192.168.4.1
 *
 * The web server runs in its own task on core 0 (next to WiFi); the master loop runs on core 1. The server never
 * touches the master: the loop publishes a JSON snapshot (publish()), and a command from the page is queued as a
 * console line that the loop runs between two steps (takeCommand()). So the page cannot stall or race the loops,
 * and every button does exactly what the same line typed on the USB console does.
 */
#pragma once

#include <Arduino.h>
#include "BridgeLog.hpp"

class WebServer;

class BridgeWeb
{
public:
  static constexpr size_t STATE_SIZE = 8192;
  static constexpr size_t LINE_SIZE = 64;

  /** A route that streams a file (the flight recorder's CSV), run in the web task. Call before begin(). */
  using DownloadHandler = void (*)(WebServer& server, void* context);
  void setDownload(const char* uri, DownloadHandler handler, void* context);

  bool begin(const char* ssid, const char* password, uint8_t channel, BridgeLog& log);
  bool running() const { return m_running; }

  /** Loop task: the newest state, as JSON. */
  void publish(const char* json);

  /** Loop task: the next console line from the page. @return false if none. */
  bool takeCommand(char (&line)[LINE_SIZE]);

private:
  static void serverTask(void* arg);
  void        handleState();
  void        handleLog();
  void        handleCommand();

  WebServer*        m_server = nullptr;
  BridgeLog*        m_log = nullptr;
  SemaphoreHandle_t m_mutex = nullptr;
  QueueHandle_t     m_queue = nullptr;
  bool              m_running = false;
  const char*       m_downloadUri = nullptr;
  DownloadHandler   m_download = nullptr;
  void*             m_downloadContext = nullptr;
  char              m_state[STATE_SIZE] = "{}";
  char              m_out[STATE_SIZE] = {};  // web task's copy
};
