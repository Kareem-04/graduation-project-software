/**
 * @file   CanBus.hpp
 * @brief  Thin wrapper around the ESP32's CAN controller (TWAI) for the SAAR chain: the receiver bridge (master) and
 *         every flight controller (module) use it, so both start the bus the same way.
 *
 * Needs an external transceiver (MCP2551 on the bench: VDD 5 V, Rs straight to GND, RXD through a 10k/20k divider
 * to the RX pin, 120 ohm between CANH and CANL at both ends of the bus, common GND).
 *
 * Everything is non-blocking, so it can be called from the 500 Hz control loop. service() brings the controller back
 * after bus-off (too many errors, e.g. a cable unplugged while sending) without a reset.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/twai.h"

class CanBus
{
public:
  /**
   * Starts the controller in normal mode, all IDs accepted.
   * @param txQueue  frames waiting to be sent. Keep it short for periodic data: with nobody acknowledging (the
   *                 other side not powered yet) the head frame is retried forever, and a long queue would deliver
   *                 old values once the bus comes up.
   * @return false if the driver could not be installed or started (pins, memory).
   */
  bool begin(int txPin, int rxPin, uint32_t kbps, size_t rxQueue = 32, size_t txQueue = 2);

  /** Queues one standard-ID frame without waiting. @return false if the queue is full or the bus is off. */
  bool send(uint32_t id, const uint8_t* data, uint8_t length);

  /** Takes one received frame without waiting. @return false if none is waiting. */
  bool receive(twai_message_t& message);

  /** Handles bus-off recovery and refreshes status(). Call regularly (every loop is fine). */
  void service();

  bool running() const { return m_started; }

  /** Last status read by service(): state, error counters, cumulative bus errors / missed frames. */
  const twai_status_info_t& status() const { return m_status; }

  /** RUNNING, BUS-OFF, RECOVERING, STOPPED, or OFF if begin() failed. */
  const char* stateName() const;

  /**
   * Transmit error counter at error passive (128 or more). On a node that sends periodically this almost always
   * means nobody acknowledges its frames: the other nodes are unpowered, unplugged or on another bit rate.
   */
  bool noAcknowledge() const { return m_started && (m_status.tx_error_counter >= 128); }

  uint32_t queueFull() const { return m_queueFull; }

private:
  bool               m_started = false;
  twai_status_info_t m_status = {};
  uint32_t           m_queueFull = 0;
};
