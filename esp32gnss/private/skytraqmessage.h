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
 * @brief A SkyTraq binary message, framed for sending: `A0 A1`, the payload
 * length (2 bytes, big-endian), the payload (message ID, then body), the XOR
 * of the payload bytes, `0D 0A`.
 *
 * The static methods build the requests SkyTraqSetup sends. Message IDs and
 * layouts are those of SkyTraq's AN0003 (Venus 6) and AN0028 (Venus 8), which
 * agree for these messages. Settings are written to SRAM only, never to the
 * receiver's flash.
 */
class SkyTraqMessage
{
  public:
    /**
     * @brief The NMEA sentence intervals of a configure-NMEA request (`0x08`);
     * 0 turns a sentence off. Measured on a SUP500F, GGA and RMC count
     * epochs, GSA and GSV seconds.
     * @note Members in the message's order, not alphabetical.
     */
    struct NmeaIntervals
    {
        uint8_t gga = 1; ///< GGA interval
        uint8_t gsa = 1; ///< GSA interval
        uint8_t gsv = 1; ///< GSV interval
        uint8_t gll = 0; ///< GLL interval
        uint8_t rmc = 1; ///< RMC interval
        uint8_t vtg = 0; ///< VTG interval
        uint8_t zda = 0; ///< ZDA interval
    };

    /** @brief Acknowledgement (`0x83`); its body is the request's ID. */
    static constexpr uint8_t Ack = 0x83;

    /** @brief Configure NMEA sentence intervals (`0x08`). */
    static constexpr uint8_t ConfigureNmea = 0x08;

    /** @brief Configure the serial port (`0x05`). */
    static constexpr uint8_t ConfigureSerialPort = 0x05;

    /** @brief Configure the position update rate (`0x0E`). */
    static constexpr uint8_t ConfigureUpdateRate = 0x0E;

    /** @brief The most bytes in a frame built here. */
    static constexpr size_t MaxFrame = 24;

    /** @brief Refusal (`0x84`); its body is the request's ID. */
    static constexpr uint8_t Nack = 0x84;

    /** @brief Query the software version (`0x02`), answered by SoftwareVersion. */
    static constexpr uint8_t QuerySoftwareVersion = 0x02;

    /** @brief Query the position update rate (`0x10`), answered by UpdateRate. */
    static constexpr uint8_t QueryUpdateRate = 0x10;

    /** @brief The software version (`0x80`): type, then kernel, ODM and revision, 4 bytes each. */
    static constexpr uint8_t SoftwareVersion = 0x80;

    /** @brief The position update rate (`0x86`): one byte, in Hz. */
    static constexpr uint8_t UpdateRate = 0x86;

    /**
     * @brief Get the serial-port code for a serial rate.
     * @param[in] baud_rate The rate, in bits per second.
     * @param[out] code The code: 0 to 5 for 4800, 9600, 19200, 38400, 57600 and 115200.
     * @return true if the rate has a code; false, leaving code unchanged, otherwise.
     */
    static bool baud_code( uint32_t baud_rate, uint8_t& code );

    /**
     * @brief Build a configure-NMEA request, to SRAM.
     * @param[in] intervals The sentence intervals.
     * @return The message.
     */
    static SkyTraqMessage configure_nmea( const NmeaIntervals& intervals );

    /**
     * @brief Build a configure-serial-port request for port 0, to SRAM.
     * @param[in] code The serial rate's code (baud_code()).
     * @return The message.
     */
    static SkyTraqMessage configure_serial_port( uint8_t code );

    /**
     * @brief Build a configure-update-rate request, to SRAM.
     * @param[in] rate_hz Epochs per second.
     * @return The message.
     */
    static SkyTraqMessage configure_update_rate( uint8_t rate_hz );

    /**
     * @brief Frame a payload.
     * @param[in] payload The message ID, then the body.
     * @param[in] length The payload's length, from 1 to MaxFrame - 7.
     * @return The message; empty (size() 0) if the length is out of range.
     */
    static SkyTraqMessage frame( const uint8_t* payload, size_t length );

    /**
     * @brief Build a query for the software version (the system code's).
     * @return The message.
     */
    static SkyTraqMessage query_software_version();

    /**
     * @brief Build a query for the position update rate.
     * @return The message.
     */
    static SkyTraqMessage query_update_rate();

    /**
     * @brief Get the frame's bytes.
     * @return The bytes, size() of them.
     */
    const uint8_t* data() const;

    /**
     * @brief Get the message ID.
     * @return The payload's first byte; 0 if empty.
     */
    uint8_t id() const;

    /**
     * @brief Get the frame's length.
     * @return The number of bytes; 0 if empty.
     */
    size_t size() const;

  private:
    uint8_t _bytes[MaxFrame] = {};
    uint8_t _size            = 0;
};

} // namespace esp32gnss
