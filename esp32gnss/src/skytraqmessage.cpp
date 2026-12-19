/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "skytraqmessage.h"

namespace esp32gnss
{

namespace
{

// The attributes byte of a configuration request: 0 writes to SRAM only
constexpr uint8_t ToSram = 0;

// Framing overhead: A0 A1, two length bytes, the checksum, 0D 0A
constexpr size_t Overhead = 7;

} // namespace

bool SkyTraqMessage::baud_code( uint32_t baud_rate, uint8_t& code )
{
    static constexpr uint32_t Rates[] = { 4800, 9600, 19200, 38400, 57600, 115200 };

    for ( size_t i = 0; i < sizeof( Rates ) / sizeof( Rates[0] ); ++i )
    {
        if ( Rates[i] == baud_rate )
        {
            code = static_cast<uint8_t>( i );
            return true;
        }
    }

    return false;
}

SkyTraqMessage SkyTraqMessage::configure_nmea( const NmeaIntervals& intervals )
{
    const uint8_t payload[] = { ConfigureNmea, intervals.gga, intervals.gsa, intervals.gsv, intervals.gll, intervals.rmc, intervals.vtg, intervals.zda, ToSram };

    return frame( payload, sizeof( payload ) );
}

SkyTraqMessage SkyTraqMessage::configure_serial_port( uint8_t code )
{
    const uint8_t payload[] = { ConfigureSerialPort, 0, code, ToSram };

    return frame( payload, sizeof( payload ) );
}

SkyTraqMessage SkyTraqMessage::configure_update_rate( uint8_t rate_hz )
{
    const uint8_t payload[] = { ConfigureUpdateRate, rate_hz, ToSram };

    return frame( payload, sizeof( payload ) );
}

SkyTraqMessage SkyTraqMessage::frame( const uint8_t* payload, size_t length )
{
    SkyTraqMessage message;

    if ( length == 0 || length > MaxFrame - Overhead )
        return message;

    uint8_t sum = 0;
    size_t  n   = 0;

    message._bytes[n++] = 0xA0;
    message._bytes[n++] = 0xA1;
    message._bytes[n++] = static_cast<uint8_t>( length >> 8 );
    message._bytes[n++] = static_cast<uint8_t>( length & 0xFF );

    for ( size_t i = 0; i < length; ++i )
    {
        message._bytes[n++] = payload[i];
        sum ^= payload[i];
    }

    message._bytes[n++] = sum;
    message._bytes[n++] = 0x0D;
    message._bytes[n++] = 0x0A;
    message._size       = static_cast<uint8_t>( n );
    return message;
}

SkyTraqMessage SkyTraqMessage::query_software_version()
{
    // Software type 1: the system code
    const uint8_t payload[] = { QuerySoftwareVersion, 1 };

    return frame( payload, sizeof( payload ) );
}

SkyTraqMessage SkyTraqMessage::query_update_rate()
{
    const uint8_t payload[] = { QueryUpdateRate };

    return frame( payload, sizeof( payload ) );
}

const uint8_t* SkyTraqMessage::data() const
{
    return _bytes;
}

uint8_t SkyTraqMessage::id() const
{
    return _size == 0 ? 0 : _bytes[4];
}

size_t SkyTraqMessage::size() const
{
    return _size;
}

} // namespace esp32gnss
