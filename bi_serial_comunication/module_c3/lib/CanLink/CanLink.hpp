/**
 * @file   CanLink.hpp
 * @brief  The module's CAN bus: RC channels from the bridge (standalone mode) and setpoints from the chain master
 *         (actuator mode), telemetry back to the master.
 *
 * Standalone: the bridge sends the RC frame (RcLink, ID 0x080); pulseUs(), signalLost() and CHANNELS are what the
 * stick handling uses. The signal counts as lost when no valid frame arrived for the timeout, or when the bridge
 * reports that it lost the receiver itself.
 * Chain: the master sends a setpoint to this unit (ChainLink, ID 0x090 + unit) every 5 ms and this module answers
 * with its attitude (ID 0x0A0 + unit). Frames for other units are ignored.
 */
#pragma once

#include <Arduino.h>
#include "CanBus.hpp"
#include "ChainLink.hpp"
#include "RcLink.hpp"

class CanLink
{
public:
  static constexpr uint8_t CHANNELS = rclink::CHANNELS;

  /**
   * Starts the CAN controller. @param unit  this module's number (BICOPTER_UNIT, 1..15), selects its setpoints.
   * @return false if it could not start (then the signal stays lost).
   */
  bool begin(int txPin, int rxPin, uint32_t rcTimeoutUs, uint8_t unit);

  /** Takes the frames waiting in the receive queue. Call once per control loop. */
  void update();

  // ---- RC frames (standalone mode) ----
  /** Pulse width in us from the last valid frame (0 until the first frame). */
  uint16_t pulseUs(uint8_t channel) const { return m_pulseUs[channel]; }
  bool     signalLost() const { return m_signalLost; }
  /** RC frames arriving, whatever they say (the bridge is in single mode). */
  bool     rcFresh() const { return m_rcFresh; }
  uint32_t framesReceived() const { return m_frames; }
  uint32_t missedFrames() const { return m_missedFrames; }  // sequence gaps
  bool     remoteLost() const { return m_remoteLost; }      // bridge reports the receiver lost

  // ---- Chain master (actuator mode) ----
  /** A setpoint for this unit arrived within SETPOINT_TIMEOUT_US. */
  bool setpointFresh() const { return m_setpointFresh; }
  /** Last setpoint received (stays at the last value when they stop: check setpointFresh()). */
  const chainlink::Setpoint& setpoint() const { return m_setpoint; }
  uint32_t setpointFrames() const { return m_setpointFrames; }
  uint32_t setpointMissed() const { return m_setpointMissed; }
  /** Queues one telemetry frame (sequence number filled in here). @return false if the queue was full. */
  bool sendTelemetry(chainlink::Telemetry telemetry);
  uint8_t unit() const { return m_unit; }

  // ---- Settings requests from the bridge's control panel (ChainLink ID 0x0B0 + unit) ----
  /** Takes the oldest waiting request. @return false if none. */
  bool takeConfigRequest(chainlink::ConfigMsg& request);
  bool sendConfigReply(const chainlink::ConfigMsg& reply);
  /** Mode, state and arm block for the bridge's control panel (ChainLink ID 0x0D0 + unit). */
  bool sendStatus(const chainlink::Status& status);
  /** Output pulses and fine roll for the bridge's flight recorder (ChainLink ID 0x0E0 + unit). */
  bool sendOutputs(const chainlink::Outputs& outputs);

  // ---- Bus ----
  /** Bus errors this node saw (bad frames on the wire: wiring, termination, a node on another bit rate). */
  uint32_t busErrors() const { return m_bus.status().bus_error_count; }
  /** Frames dropped because the receive queue was full (the loop did not keep up). */
  uint32_t queueOverruns() const { return m_bus.status().rx_missed_count + m_bus.status().rx_overrun_count; }
  const char* busState() const { return m_bus.stateName(); }

private:
  static constexpr uint16_t MIN_VALID_US = 800;
  static constexpr uint16_t MAX_VALID_US = 2200;

  void takeRcFrame(const twai_message_t& message);
  void takeSetpoint(const twai_message_t& message);

  static constexpr uint8_t CONFIG_QUEUE = 8;
  chainlink::ConfigMsg     m_config[CONFIG_QUEUE];
  uint8_t                  m_configHead = 0;
  uint8_t                  m_configCount = 0;

  CanBus   m_bus;
  uint8_t  m_unit = 0;
  uint16_t m_pulseUs[CHANNELS] = {};
  uint32_t m_timeoutUs = 100000;
  uint32_t m_lastFrameUs = 0;
  uint32_t m_frames = 0;
  uint32_t m_missedFrames = 0;
  uint8_t  m_lastSeq = 0;
  bool     m_remoteLost = true;
  bool     m_signalLost = true;
  bool     m_rcFresh = false;

  chainlink::Setpoint m_setpoint;
  uint32_t            m_setpointUs = 0;
  uint32_t            m_setpointFrames = 0;
  uint32_t            m_setpointMissed = 0;
  bool                m_setpointFresh = false;
  uint8_t             m_telemetrySeq = 0;
};
