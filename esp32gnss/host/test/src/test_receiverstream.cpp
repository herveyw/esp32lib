/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstdint>
#include <string>

#include <gtest/gtest.h>

#include "fakereceiver.h"

using esp32gnss::ReceiverState;
using esp32gnss::ReceiverStream;
using fake::Harness;

namespace
{

constexpr int64_t Second = 1'000'000;

// Collects fixes; refuses them when told to
struct Collector : ReceiverStream::Output
{
    size_t fixes  = 0;
    bool   accept = true;

    bool fix( const esp32gnss::GnssFix& ) override
    {
        ++fixes;
        return accept;
    }

    bool view( const esp32gnss::SatelliteView& ) override
    {
        return accept;
    }
};

std::string epoch( const char* time )
{
    return sentences::with_checksum( std::string( "GPGGA," ) + time + ",4807.0380,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,," ) +
           sentences::with_checksum( std::string( "GPRMC," ) + time + ",A,4807.0380,N,01131.0000,E,022.4,084.4,071226,,,A" );
}

} // namespace

TEST( ReceiverStream, WithoutASetupReadsTheReceiverAsItIs )
{
    ReceiverStream stream;
    Collector      output;

    stream.begin( nullptr, nullptr, 9600, 0 );
    EXPECT_EQ( stream.status().state, ReceiverState::None );
    EXPECT_EQ( stream.status().baud_rate, 9600u );
    EXPECT_EQ( stream.status().update_rate_hz, 0 );

    std::string text = epoch( "120000.000" ) + epoch( "120001.000" ) + epoch( "120002.000" );

    stream.process( reinterpret_cast<const uint8_t*>( text.data() ), text.size(), 1000, output );
    stream.idle( 2000 );

    // An epoch's fix is complete once it has both GGA and RMC
    EXPECT_EQ( output.fixes, 3u );
    EXPECT_EQ( stream.statistics().sentences, 6u );
    EXPECT_EQ( stream.statistics().bytes, text.size() );
    EXPECT_EQ( stream.statistics().last_byte_us, 1000 );
}

TEST( ReceiverStream, CountsRefusedEventsAsDropped )
{
    ReceiverStream stream;
    Collector      output;

    output.accept = false;
    stream.begin( nullptr, nullptr, 9600, 0 );

    std::string text = epoch( "120000.000" ) + epoch( "120001.000" );

    stream.process( reinterpret_cast<const uint8_t*>( text.data() ), text.size(), 1000, output );
    EXPECT_EQ( stream.statistics().dropped_events, 2u );
}

TEST( ReceiverStream, CountsErrorsWhileSearchingSeparately )
{
    // The receiver is at 38400: the first candidates read it garbled
    Harness harness;

    harness.receiver.baud = 38400;
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.status().state != ReceiverState::Detecting;
                                    },
                                    20 * Second ) );

    const esp32gnss::GnssStatistics& statistics = harness.stream.statistics();

    EXPECT_GT( statistics.search_errors, 0u );
    EXPECT_EQ( statistics.malformed, 0u );
    EXPECT_EQ( statistics.checksum_errors, 0u );

    // Errors after the search count normally
    uint32_t search_errors = statistics.search_errors;

    harness.run( 10 * Second );
    EXPECT_EQ( harness.stream.statistics().search_errors, search_errors );
}

TEST( ReceiverStream, ErrorsCountNormallyAfterAFailedPass )
{
    // Garbled at every rate: once the first pass is over, the bad link shows in the usual counters
    Harness harness;

    harness.receiver.unreadable = { 4800, 9600, 19200, 38400, 57600, 115200 };
    harness.begin();
    harness.run( 30 * Second );

    EXPECT_FALSE( harness.status().searching );
    EXPECT_GT( harness.stream.statistics().search_errors, 0u );
    EXPECT_GT( harness.stream.statistics().malformed, 0u );
}

TEST( ReceiverStream, ARateChangeDiscardsThePartialSentence )
{
    Harness harness;

    // Half a sentence, then the setup changes the port's rate: no error is counted for it
    harness.begin();
    std::string half = sentences::with_checksum( "GPGGA,120000.000,4807.0380,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,," ).substr( 0, 30 );

    harness.stream.process( reinterpret_cast<const uint8_t*>( half.data() ), half.size(), 1000, harness );

    // The first tick probes the wanted rate, which changes the port
    EXPECT_GE( harness.link.rate_changes, 1 );

    std::string next = epoch( "120001.000" );

    harness.stream.process( reinterpret_cast<const uint8_t*>( next.data() ), next.size(), 2000, harness );
    EXPECT_EQ( harness.stream.statistics().malformed + harness.stream.statistics().search_errors, 0u );
}
