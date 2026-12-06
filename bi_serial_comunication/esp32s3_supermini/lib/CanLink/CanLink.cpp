#include "CanLink.hpp"

bool CanLink::begin(int txPin, int rxPin, uint32_t rcTimeoutUs, uint8_t unit)
{
  m_timeoutUs = rcTimeoutUs;
  m_unit = unit;
  return m_bus.begin(txPin, rxPin, rclink::CAN_KBPS);
}

void CanLink::update()
{
  m_bus.service();
  twai_message_t message;
  // Bounded work per loop. Per 2 ms tick the bus carries at most ~2 setpoints, 2 telemetry frames and an RC frame.
  int budget = 16;
  while ((budget-- > 0) && m_bus.receive(message))
  {
    if (message.extd || message.rtr)
    {
      continue;
    }
    if (message.identifier == rclink::CAN_ID_RC)
    {
      takeRcFrame(message);
    }
    else if ((m_unit > 0) && (message.identifier == chainlink::ID_SETPOINT + m_unit))
    {
      takeSetpoint(message);
    }
    else if ((m_unit > 0) && (message.identifier == chainlink::ID_CONFIG_REQUEST + m_unit))
    {
      chainlink::ConfigMsg request;
      if (chainlink::decode(message.data, message.data_length_code, request) && (m_configCount < CONFIG_QUEUE))
      {
        m_config[(m_configHead + m_configCount) % CONFIG_QUEUE] = request;
        m_configCount++;
      }
    }
  }
  const uint32_t nowUs = micros();
  m_rcFresh = (m_frames > 0) && ((nowUs - m_lastFrameUs) <= m_timeoutUs);
  m_signalLost = !m_rcFresh || m_remoteLost;
  m_setpointFresh = (m_setpointFrames > 0) && ((nowUs - m_setpointUs) <= chainlink::SETPOINT_TIMEOUT_US);
}

void CanLink::takeRcFrame(const twai_message_t& message)
{
  rclink::Frame frame;
  if (!rclink::decodeCan(message.data, message.data_length_code, frame))
  {
    return;
  }
  if (m_frames > 0)
  {
    m_missedFrames += static_cast<uint8_t>(frame.seq - m_lastSeq - 1);
  }
  m_lastSeq = frame.seq;
  for (uint8_t i = 0; i < CHANNELS; i++)
  {
    const uint16_t us = frame.channelUs[i];
    if ((us >= MIN_VALID_US) && (us <= MAX_VALID_US))
    {
      m_pulseUs[i] = us;
    }
  }
  m_remoteLost = (frame.flags & rclink::FLAG_RX_LOST) != 0;
  m_lastFrameUs = micros();
  m_frames++;
}

void CanLink::takeSetpoint(const twai_message_t& message)
{
  chainlink::Setpoint setpoint;
  if (!chainlink::decode(message.data, message.data_length_code, setpoint))
  {
    return;
  }
  if (m_setpointFrames > 0)
  {
    m_setpointMissed += static_cast<uint8_t>((setpoint.seq - m_setpoint.seq - 1) & 0x0F);
  }
  m_setpoint = setpoint;
  m_setpointUs = micros();
  m_setpointFrames++;
}

bool CanLink::takeConfigRequest(chainlink::ConfigMsg& request)
{
  if (m_configCount == 0)
  {
    return false;
  }
  request = m_config[m_configHead];
  m_configHead = static_cast<uint8_t>((m_configHead + 1) % CONFIG_QUEUE);
  m_configCount--;
  return true;
}

bool CanLink::sendConfigReply(const chainlink::ConfigMsg& reply)
{
  uint8_t data[chainlink::BYTES];
  chainlink::encode(reply, data);
  return (m_unit > 0) && m_bus.send(chainlink::ID_CONFIG_REPLY + m_unit, data, sizeof(data));
}

bool CanLink::sendStatus(const chainlink::Status& status)
{
  uint8_t data[chainlink::BYTES];
  chainlink::encode(status, data);
  return (m_unit > 0) && m_bus.send(chainlink::ID_STATUS + m_unit, data, sizeof(data));
}

bool CanLink::sendOutputs(const chainlink::Outputs& outputs)
{
  uint8_t data[chainlink::BYTES];
  chainlink::encode(outputs, data);
  return (m_unit > 0) && m_bus.send(chainlink::ID_OUTPUTS + m_unit, data, sizeof(data));
}

bool CanLink::sendTelemetry(chainlink::Telemetry telemetry)
{
  if (m_unit == 0)
  {
    return false;
  }
  telemetry.seq = m_telemetrySeq++;
  uint8_t data[chainlink::BYTES];
  chainlink::encode(telemetry, data);
  return m_bus.send(chainlink::ID_TELEMETRY + m_unit, data, sizeof(data));
}
