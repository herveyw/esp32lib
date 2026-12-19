/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstdint>
#include <vector>

#include <gtest/gtest.h>

#include "skytraqmessage.h"

using esp32gnss::SkyTraqMessage;

namespace
{

std::vector<uint8_t> bytes_of( const SkyTraqMessage& message )
{
    return std::vector<uint8_t>( message.data(), message.data() + message.size() );
}

} // namespace

TEST( SkyTraqMessage, QuerySoftwareVersionMatchesTheNote )
{
    // AN0003's example: query the system code's version
    EXPECT_EQ( bytes_of( SkyTraqMessage::query_software_version() ), ( std::vector<uint8_t>{ 0xA0, 0xA1, 0x00, 0x02, 0x02, 0x01, 0x03, 0x0D, 0x0A } ) );
}

TEST( SkyTraqMessage, ConfigureSerialPortToSram )
{
    // Port 0, 115200 (code 5), SRAM
    EXPECT_EQ( bytes_of( SkyTraqMessage::configure_serial_port( 5 ) ), ( std::vector<uint8_t>{ 0xA0, 0xA1, 0x00, 0x04, 0x05, 0x00, 0x05, 0x00, 0x00, 0x0D, 0x0A } ) );
}

TEST( SkyTraqMessage, ConfigureNmeaInTheMessagesOrder )
{
    SkyTraqMessage::NmeaIntervals intervals = { .gga = 1, .gsa = 2, .gsv = 3, .gll = 4, .rmc = 5, .vtg = 6, .zda = 7 };
    uint8_t                       sum       = 0x08 ^ 1 ^ 2 ^ 3 ^ 4 ^ 5 ^ 6 ^ 7 ^ 0;

    EXPECT_EQ( bytes_of( SkyTraqMessage::configure_nmea( intervals ) ), ( std::vector<uint8_t>{ 0xA0, 0xA1, 0x00, 0x09, 0x08, 1, 2, 3, 4, 5, 6, 7, 0x00, sum, 0x0D, 0x0A } ) );
}

TEST( SkyTraqMessage, DefaultNmeaIntervalsAreTheParsersSet )
{
    // GGA, GSA, GSV and RMC on; GLL, VTG and ZDA off
    std::vector<uint8_t> bytes = bytes_of( SkyTraqMessage::configure_nmea( {} ) );

    ASSERT_EQ( bytes.size(), 16u );
    EXPECT_EQ( std::vector<uint8_t>( bytes.begin() + 5, bytes.begin() + 12 ), ( std::vector<uint8_t>{ 1, 1, 1, 0, 1, 0, 0 } ) );
}

TEST( SkyTraqMessage, UpdateRateAndItsQuery )
{
    EXPECT_EQ( bytes_of( SkyTraqMessage::configure_update_rate( 10 ) ), ( std::vector<uint8_t>{ 0xA0, 0xA1, 0x00, 0x03, 0x0E, 0x0A, 0x00, 0x04, 0x0D, 0x0A } ) );
    EXPECT_EQ( bytes_of( SkyTraqMessage::query_update_rate() ), ( std::vector<uint8_t>{ 0xA0, 0xA1, 0x00, 0x01, 0x10, 0x10, 0x0D, 0x0A } ) );
}

TEST( SkyTraqMessage, IdIsThePayloadsFirstByte )
{
    EXPECT_EQ( SkyTraqMessage::query_update_rate().id(), SkyTraqMessage::QueryUpdateRate );
    EXPECT_EQ( SkyTraqMessage().id(), 0 );
}

TEST( SkyTraqMessage, FrameRefusesAnEmptyOrLongPayload )
{
    uint8_t payload[SkyTraqMessage::MaxFrame] = {};

    EXPECT_EQ( SkyTraqMessage::frame( payload, 0 ).size(), 0u );
    EXPECT_EQ( SkyTraqMessage::frame( payload, SkyTraqMessage::MaxFrame - 6 ).size(), 0u );
    EXPECT_EQ( SkyTraqMessage::frame( payload, SkyTraqMessage::MaxFrame - 7 ).size(), SkyTraqMessage::MaxFrame );
}

TEST( SkyTraqMessage, BaudCodes )
{
    const uint32_t rates[] = { 4800, 9600, 19200, 38400, 57600, 115200 };
    uint8_t        code    = 0xFF;

    for ( uint8_t i = 0; i < 6; ++i )
    {
        ASSERT_TRUE( SkyTraqMessage::baud_code( rates[i], code ) );
        EXPECT_EQ( code, i );
    }

    code = 0xFF;
    EXPECT_FALSE( SkyTraqMessage::baud_code( 230400, code ) );
    EXPECT_FALSE( SkyTraqMessage::baud_code( 0, code ) );
    EXPECT_EQ( code, 0xFF );
}
