/**
 * @file   RcLink.hpp
 * @brief  Frame that carries the 4 receiver channels from the receiver bridge (ESP32-WROOM-32U) to the flight controllers.
 *
 * Used by every project (esp32_wroom_rc_bridge or the older powerfeather_rc_bridge sends, esp32s3_supermini receives), so the two sides can never
 * disagree on the format. Header only, no Arduino dependency.
 *
 * Two transports carry the same Frame:
 *
 *  - CAN bus (esp32_wroom_rc_bridge and the flight controllers, since Dec 2026): standard ID CAN_ID_RC, 8 data bytes
 *
 *      seq | flags | ch1..ch4 as four 12 bit values, packed little endian (ch1 = bits 0-11 of bytes 2-7)
 *
 *    The CAN controller checks every frame itself (15 bit CRC, acknowledge, retransmission), so there is no crc8 and
 *    no sync bytes. ID 0x080 is lower than every other ID planned for the chain, so the sticks win arbitration.
 *
 *  - UART (the older powerfeather_rc_bridge only), 13 bytes, little endian:
 *
 *   0xA5 0x5A | flags | seq | ch1 lo hi | ch2 lo hi | ch3 lo hi | ch4 lo hi | crc8
 *
 *   flags  bit 0: the bridge lost the receiver (a channel stopped pulsing)
 *   seq    counts up by one per frame, so the receiver can count lost frames
 *   chN    pulse width in microseconds (0 = no pulse seen yet)
 *   crc8   CRC-8 (polynomial 0x07, init 0) over flags, seq and the channels
 */
#pragma once

#include <stddef.h>  // C headers, so the frame also builds on toolchains without <cstddef>/<cstdint>
#include <stdint.h>

namespace rclink
{
inline constexpr uint32_t BAUD = 115200;
inline constexpr uint8_t  CHANNELS = 4;
inline constexpr uint8_t  SYNC0 = 0xA5;
inline constexpr uint8_t  SYNC1 = 0x5A;
inline constexpr uint8_t  FLAG_RX_LOST = 0x01;
inline constexpr size_t   PAYLOAD_BYTES = 2 + 2 * CHANNELS;  // flags, seq, channels
inline constexpr size_t   FRAME_BYTES = 2 + PAYLOAD_BYTES + 1;
inline constexpr uint32_t SEND_PERIOD_MS = 10;  // 100 frames per second; one frame takes ~1.1 ms at 115200

struct Frame
{
  uint8_t  flags = 0;
  uint8_t  seq = 0;
  uint16_t channelUs[CHANNELS] = {};
};

inline uint8_t crc8(const uint8_t* data, size_t length)
{
  uint8_t crc = 0;
  for (size_t i = 0; i < length; i++)
  {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; bit++)
    {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07) : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

// ---- CAN transport ------------------------------------------------------------------------------------------------
// Every node of the chain uses this rate (bridge and modules). 250 kbit/s since 4 Dec 2026: on the chain's wiring
// (MCP2551 modules, RX dividers) 500 kbit/s gave ~1 bus error per 10 frames, 250 kbit/s none. Chain traffic with two
// modules (~900 frames/s) fills about 45 % of the bus; four modules need fewer telemetry frames or 500 kbit/s again.
inline constexpr uint32_t CAN_KBPS = 250;
inline constexpr uint32_t CAN_ID_RC = 0x080;  // standard (11 bit) ID
inline constexpr uint8_t  CAN_BYTES = 8;
inline constexpr uint16_t CAN_MAX_US = 0x0FFF;  // 12 bits per channel; real pulses are 800-2200 us

/** Writes one frame into the 8 data bytes of a CAN message. */
inline void encodeCan(const Frame& frame, uint8_t (&out)[CAN_BYTES])
{
  out[0] = frame.seq;
  out[1] = frame.flags;
  uint64_t bits = 0;
  for (uint8_t i = 0; i < CHANNELS; i++)
  {
    const uint16_t us = (frame.channelUs[i] > CAN_MAX_US) ? CAN_MAX_US : frame.channelUs[i];
    bits |= static_cast<uint64_t>(us) << (12 * i);
  }
  for (uint8_t b = 0; b < 6; b++)
  {
    out[2 + b] = static_cast<uint8_t>(bits >> (8 * b));
  }
}

/** Reads a frame from a CAN message's data. @return false if the length is wrong. */
inline bool decodeCan(const uint8_t* data, uint8_t length, Frame& frame)
{
  if (length != CAN_BYTES)
  {
    return false;
  }
  frame.seq = data[0];
  frame.flags = data[1];
  uint64_t bits = 0;
  for (uint8_t b = 0; b < 6; b++)
  {
    bits |= static_cast<uint64_t>(data[2 + b]) << (8 * b);
  }
  for (uint8_t i = 0; i < CHANNELS; i++)
  {
    frame.channelUs[i] = static_cast<uint16_t>((bits >> (12 * i)) & CAN_MAX_US);
  }
  return true;
}

// ---- UART transport (powerfeather_rc_bridge) ------------------------------------------------------------------------

/** Writes one frame into out (FRAME_BYTES long). */
inline void encode(const Frame& frame, uint8_t (&out)[FRAME_BYTES])
{
  out[0] = SYNC0;
  out[1] = SYNC1;
  out[2] = frame.flags;
  out[3] = frame.seq;
  for (uint8_t i = 0; i < CHANNELS; i++)
  {
    out[4 + 2 * i] = static_cast<uint8_t>(frame.channelUs[i] & 0xFF);
    out[5 + 2 * i] = static_cast<uint8_t>(frame.channelUs[i] >> 8);
  }
  out[FRAME_BYTES - 1] = crc8(&out[2], PAYLOAD_BYTES);
}

/** Byte-by-byte decoder. Resynchronises on the sync bytes after any error. */
class Parser
{
public:
  enum class Result : uint8_t
  {
    NONE,     // byte taken, frame not complete
    FRAME,    // a valid frame is in frame()
    BAD_CRC,  // a complete frame failed its check
  };

  Result feed(uint8_t byte)
  {
    switch (m_index)
    {
      case 0:
        m_index = (byte == SYNC0) ? 1 : 0;
        return Result::NONE;
      case 1:
        if (byte == SYNC1)
        {
          m_index = 2;
        }
        else
        {
          m_index = (byte == SYNC0) ? 1 : 0;
        }
        return Result::NONE;
      default:
        break;
    }
    m_payload[m_index - 2] = byte;
    m_index++;
    if (m_index < FRAME_BYTES)
    {
      return Result::NONE;
    }
    m_index = 0;
    if (crc8(m_payload, PAYLOAD_BYTES) != m_payload[PAYLOAD_BYTES])
    {
      return Result::BAD_CRC;
    }
    m_frame.flags = m_payload[0];
    m_frame.seq = m_payload[1];
    for (uint8_t i = 0; i < CHANNELS; i++)
    {
      m_frame.channelUs[i] = static_cast<uint16_t>(m_payload[2 + 2 * i] | (m_payload[3 + 2 * i] << 8));
    }
    return Result::FRAME;
  }

  const Frame& frame() const { return m_frame; }

private:
  uint8_t m_payload[PAYLOAD_BYTES + 1] = {};
  size_t  m_index = 0;
  Frame   m_frame;
};
}  // namespace rclink
