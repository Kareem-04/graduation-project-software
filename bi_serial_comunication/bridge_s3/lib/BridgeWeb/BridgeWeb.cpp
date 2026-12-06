#include "BridgeWeb.hpp"

#include <WebServer.h>
#include <WiFi.h>
#include "BridgeWebPage.hpp"

void BridgeWeb::setDownload(const char* uri, DownloadHandler handler, void* context)
{
  m_downloadUri = uri;
  m_download = handler;
  m_downloadContext = context;
}

bool BridgeWeb::begin(const char* ssid, const char* password, uint8_t channel, BridgeLog& log)
{
  m_log = &log;
  m_mutex = xSemaphoreCreateMutex();
  m_queue = xQueueCreate(16, LINE_SIZE);
  if ((m_mutex == nullptr) || (m_queue == nullptr))
  {
    return false;
  }
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(ssid, password, channel))
  {
    return false;
  }
  m_server = new WebServer(80);
  m_server->on("/", HTTP_GET, [this]() { m_server->send_P(200, "text/html", BRIDGE_PAGE); });
  m_server->on("/api/state", HTTP_GET, [this]() { handleState(); });
  m_server->on("/api/log", HTTP_GET, [this]() { handleLog(); });
  m_server->on("/api/cmd", HTTP_POST, [this]() { handleCommand(); });
  if ((m_downloadUri != nullptr) && (m_download != nullptr))
  {
    m_server->on(m_downloadUri, HTTP_GET, [this]() { m_download(*m_server, m_downloadContext); });
  }
  m_server->onNotFound(
      [this]()
      {
        m_server->sendHeader("Location", "/");
        m_server->send(302, "text/plain", "");
      });
  m_server->begin();
  m_running = xTaskCreatePinnedToCore(serverTask, "bridgeWeb", 8192, this, 1, nullptr, 0) == pdPASS;
  return m_running;
}

void BridgeWeb::serverTask(void* arg)
{
  BridgeWeb* self = static_cast<BridgeWeb*>(arg);
  for (;;)
  {
    self->m_server->handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void BridgeWeb::publish(const char* json)
{
  if (!m_running || (xSemaphoreTake(m_mutex, 0) != pdTRUE))
  {
    return;  // the page is reading the last one: skip, the next comes soon
  }
  strncpy(m_state, json, STATE_SIZE - 1);
  m_state[STATE_SIZE - 1] = '\0';
  xSemaphoreGive(m_mutex);
}

bool BridgeWeb::takeCommand(char (&line)[LINE_SIZE])
{
  return m_running && (xQueueReceive(m_queue, line, 0) == pdTRUE);
}

void BridgeWeb::handleState()
{
  if (xSemaphoreTake(m_mutex, pdMS_TO_TICKS(50)) != pdTRUE)
  {
    m_server->send(503, "text/plain", "busy");
    return;
  }
  memcpy(m_out, m_state, STATE_SIZE);
  xSemaphoreGive(m_mutex);
  m_server->sendHeader("Cache-Control", "no-store");
  m_server->send(200, "application/json", m_out);
}

void BridgeWeb::handleLog()
{
  const uint32_t after = static_cast<uint32_t>(m_server->arg("after").toInt());
  static char    out[BridgeLog::LINES * (BridgeLog::LENGTH + 4) + 64];
  m_log->copySince(after, out, sizeof(out));
  m_server->sendHeader("Cache-Control", "no-store");
  m_server->send(200, "application/json", out);
}

void BridgeWeb::handleCommand()
{
  char line[LINE_SIZE] = {};
  strncpy(line, m_server->arg("line").c_str(), LINE_SIZE - 1);
  if (line[0] == '\0')
  {
    m_server->send(400, "text/plain", "empty");
    return;
  }
  const bool ok = xQueueSend(m_queue, line, 0) == pdTRUE;
  m_server->send(ok ? 200 : 503, "text/plain", ok ? "ok" : "busy");
}
