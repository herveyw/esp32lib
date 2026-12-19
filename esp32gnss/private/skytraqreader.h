/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace esp32gnss
{

/**
 * @brief Finds SkyTraq binary frames in a receiver's byte stream.
 *
 * Feed it every byte, alongside NmeaReader: NMEA is printable ASCII, so it
 * can't contain a frame's `A0`. A frame is `A0 A1`, the payload length (2
 * bytes, big-endian), the payload, the XOR of the payload bytes, `0D 0A`.
 * push() returns true when a frame is complete and checks out. A bad length,
 * checksum or trailer returns to searching, starting with the byte that
 * failed, so a frame that follows noise is still found.
 *
 * @note Not thread-safe: one reader per byte stream, from one task.
 */
class SkyTraqReader
{
  public:
    /**
     * @brief The longest payload accepted. The replies SkyTraqSetup uses are
     * under 16 bytes; the limit bounds what a false start in noise can swallow.
     */
    static constexpr size_t MaxPayload = 96;

    /**
     * @brief Get the payload's length.
     * @return The last frame's payload length; 0 before the first.
     */
    size_t length() const;

    /**
     * @brief Get the last frame's payload.
     * @return The payload (message ID, then body), length() bytes; valid until the next push() that returns true.
     */
    const uint8_t* payload() const;

    /**
     * @brief Take the next byte from the receiver.
     * @param[in] byte The byte.
     * @return true if it completed a valid frame, now in payload().
     */
    bool push( uint8_t byte );

    /**
     * @brief Discard any partial frame.
     */
    void reset();

  private:
    // In the order of a frame's bytes, not alphabetical
    enum class State : uint8_t
    {
        Sync1,    // looking for A0
        Sync2,    // after A0
        Length1,  // after A1
        Length2,  // after the length's high byte
        Payload,  // in the payload
        Checksum, // after the payload
        End1,     // after the checksum
        End2,     // after 0D
    };

    uint16_t _expected             = 0; // the payload length being read
    uint8_t  _incoming[MaxPayload] = {};
    size_t   _length               = 0; // the last complete frame's payload length
    uint8_t  _payload[MaxPayload]  = {};
    State    _state                = State::Sync1;
    uint8_t  _sum                  = 0;
    size_t   _used                 = 0;

    /**
     * @brief Restart the search with a byte that didn't fit the frame in progress.
     * @param[in] byte The byte.
     */
    void restart( uint8_t byte );
};

} // namespace esp32gnss
