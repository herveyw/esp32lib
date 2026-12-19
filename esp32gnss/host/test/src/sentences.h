/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

#include "nmeareader.h"

//
// Helpers shared by the tests: real sentences recorded from a SkyTraq SUP500F, and building sentences with a valid
// checksum. Recorded fixes are not used as they are: tests build fixes with invented positions, so the repository
// doesn't carry where a recording was made.
//

namespace sentences
{

// One second from a SUP500F before it had satellite time (15 November 2026; see esp32gnss's DESIGN.md, *Findings*), as received
inline const std::vector<std::string> RecordedPreFix = {
    "$GPGGA,115949.000,0000.0000,N,00000.0000,E,0,00,0.0,0.0,M,0.0,M,,0000*6C\r\n",
    "$GPGSA,A,1,,,,,,,,,,,,,0.0,0.0,0.0*30\r\n",
    "$GPRMC,115949.000,V,0000.0000,N,00000.0000,E,000.0,000.0,280606,,,N*7D\r\n",
    "$GPVTG,000.0,T,,M,000.0,N,000.0,K,N*02\r\n",
    "$GPZDA,115949.000,28,06,2006,00,00*5F\r\n",
    "$GPGLL,0000.0000,N,00000.0000,E,115949.000,V,N*40\r\n",
};

// A GSV before the receiver had an almanac (17 November 2026): elevation and azimuth are 0
inline const std::string RecordedGsv = "$GPGSV,1,1,02,20,00,000,32,14,00,000,27*78\r\n";

// Build "$<body>*<checksum>\r\n" from a body such as "GPGGA,..."
inline std::string with_checksum( std::string_view body )
{
    uint8_t sum = 0;

    for ( char c : body )
        sum ^= static_cast<uint8_t>( c );

    char checksum[8];
    std::snprintf( checksum, sizeof( checksum ), "*%02X\r\n", sum );

    return "$" + std::string( body ) + checksum;
}

// Push text through a reader and collect the address and data of every sentence it completes
inline std::vector<std::string> read_all( esp32gnss::NmeaReader& reader, std::string_view text )
{
    std::vector<std::string> completed;

    for ( char c : text )
    {
        if ( reader.push( static_cast<uint8_t>( c ) ) )
            completed.emplace_back( std::string( reader.sentence().talker() ) + std::string( reader.sentence().type() ) );
    }

    return completed;
}

} // namespace sentences
