#include "CanBus.hpp"

#include <string.h>
#include "driver/gpio.h"

namespace
{
twai_timing_config_t timingFor(uint32_t kbps)
{
  switch (kbps)
  {
    case 1000: return TWAI_TIMING_CONFIG_1MBITS();
    case 250: return TWAI_TIMING_CONFIG_250KBITS();
    case 125: return TWAI_TIMING_CONFIG_125KBITS();
    case 500:
    default: return TWAI_TIMING_CONFIG_500KBITS();
  }
}
}  // namespace

bool CanBus::begin(int txPin, int rxPin, uint32_t kbps, size_t rxQueue, size_t txQueue)
{
  // The C3's GPIO20/21 and the S3's GPIO43/44 start out as UART0 pins of the boot console. Hand them back to plain
  // GPIO first, as the bench test does, so the CAN controller gets them through the GPIO matrix.
  gpio_reset_pin(static_cast<gpio_num_t>(txPin));
  gpio_reset_pin(static_cast<gpio_num_t>(rxPin));

  twai_general_config_t general =
      TWAI_GENERAL_CONFIG_DEFAULT(static_cast<gpio_num_t>(txPin), static_cast<gpio_num_t>(rxPin), TWAI_MODE_NORMAL);
  general.tx_queue_len = static_cast<uint32_t>(txQueue);
  general.rx_queue_len = static_cast<uint32_t>(rxQueue);
  general.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;
  const twai_timing_config_t timing = timingFor(kbps);
  const twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&general, &timing, &filter) != ESP_OK)
  {
    return false;
  }
  if (twai_start() != ESP_OK)
  {
    twai_driver_uninstall();
    return false;
  }
  m_started = true;
  service();
  return true;
}

bool CanBus::send(uint32_t id, const uint8_t* data, uint8_t length)
{
  if (!m_started || (length > 8))
  {
    return false;
  }
  twai_message_t message = {};
  message.identifier = id;
  message.data_length_code = length;
  memcpy(message.data, data, length);
  if (twai_transmit(&message, 0) == ESP_OK)
  {
    return true;
  }
  m_queueFull++;
  return false;
}

bool CanBus::receive(twai_message_t& message)
{
  return m_started && (twai_receive(&message, 0) == ESP_OK);
}

void CanBus::service()
{
  if (!m_started)
  {
    return;
  }
  uint32_t alerts = 0;
  if (twai_read_alerts(&alerts, 0) == ESP_OK)
  {
    if (alerts & TWAI_ALERT_BUS_OFF)
    {
      twai_initiate_recovery();  // waits for 128 x 11 recessive bits, then BUS_RECOVERED
    }
    if (alerts & TWAI_ALERT_BUS_RECOVERED)
    {
      twai_start();
    }
  }
  twai_get_status_info(&m_status);
}

const char* CanBus::stateName() const
{
  if (!m_started)
  {
    return "OFF";
  }
  switch (m_status.state)
  {
    case TWAI_STATE_RUNNING: return "RUNNING";
    case TWAI_STATE_BUS_OFF: return "BUS-OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    case TWAI_STATE_STOPPED:
    default: return "STOPPED";
  }
}
