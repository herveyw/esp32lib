/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "fixassembler.h"
#include "nmeareader.h"

#include "sentences.h"

using esp32gnss::FixAssembler;
using esp32gnss::FixQuality;
using esp32gnss::FixType;
using esp32gnss::GnssFix;
using esp32gnss::NmeaReader;
using sentences::with_checksum;

namespace
{

// Feeds sentences through a reader into an assembler, with a time stamp per sentence, and keeps every fix
struct Pipeline
{
    NmeaReader           reader;
    FixAssembler         assembler;
    std::vector<GnssFix> fixes;
    int64_t              clock_us = 1000;

    void feed( const std::string& text )
    {
        for ( char c : text )
        {
            if ( reader.push( static_cast<uint8_t>( c ) ) && assembler.add( reader.sentence(), clock_us ) )
                fixes.push_back( assembler.fix() );
        }

        clock_us += 1000;
    }

    void feed( const std::vector<std::string>& lines )
    {
        for ( const auto& line : lines )
            feed( line );
    }
};

// One epoch with an invented position: 51.5 N, 0.125 W, 3D fix with SBAS, 10 knots due east
const std::vector<std::string> InventedFix = {
    with_checksum( "GPGGA,123519.000,5130.0000,N,00007.5000,W,2,09,1.4,117.5,M,-18.2,M,,0000" ),
    with_checksum( "GPGLL,5130.0000,N,00007.5000,W,123519.000,A,D" ),
    with_checksum( "GPGSA,A,3,20,30,07,22,15,14,19,17,05,,,,2.1,1.4,1.5" ),
    with_checksum( "GPRMC,123519.000,A,5130.0000,N,00007.5000,W,010.0,090.0,171126,,,D" ),
    with_checksum( "GPVTG,090.0,T,,M,010.0,N,018.5,K,D" ),
    with_checksum( "GPZDA,123519.000,17,11,2026,00,00" ),
};

} // namespace

TEST( FixAssembler, AssemblesARecordedSecondBeforeAFix )
{
    Pipeline pipeline;

    pipeline.feed( sentences::RecordedPreFix );

    ASSERT_EQ( pipeline.fixes.size(), 1u );
    const GnssFix& fix = pipeline.fixes[0];

    EXPECT_FALSE( fix.has_position );
    EXPECT_EQ( fix.quality, FixQuality::None );
    EXPECT_EQ( fix.type, FixType::None );
    EXPECT_EQ( fix.satellites_used, 0 );
    EXPECT_TRUE( fix.has_date );
    EXPECT_EQ( fix.utc.year, 2006 );
    EXPECT_EQ( fix.utc.month, 6 );
    EXPECT_EQ( fix.utc.day, 28 );
    EXPECT_EQ( fix.utc.hour, 11 );
    EXPECT_EQ( fix.utc.minute, 59 );
    EXPECT_EQ( fix.utc.second, 49 );
    EXPECT_FALSE( fix.utc_trusted );
}

TEST( FixAssembler, AssemblesA3DFix )
{
    Pipeline pipeline;

    pipeline.feed( InventedFix );

    ASSERT_EQ( pipeline.fixes.size(), 1u );
    const GnssFix& fix = pipeline.fixes[0];

    EXPECT_TRUE( fix.has_position );
    EXPECT_DOUBLE_EQ( fix.latitude_deg, 51.5 );
    EXPECT_DOUBLE_EQ( fix.longitude_deg, -0.125 );
    EXPECT_FLOAT_EQ( fix.altitude_m, 117.5f );
    EXPECT_FLOAT_EQ( fix.hdop, 1.4f );
    EXPECT_NEAR( fix.speed_mps, 5.1444f, 1e-3 );
    EXPECT_FLOAT_EQ( fix.course_deg, 90.0f );
    EXPECT_EQ( fix.quality, FixQuality::Differential );
    EXPECT_EQ( fix.type, FixType::Fix3D );
    EXPECT_EQ( fix.satellites_used, 9 );
    EXPECT_EQ( fix.utc.year, 2026 );
    EXPECT_EQ( fix.utc.hour, 12 );
    EXPECT_EQ( fix.utc.second, 19 );

    // Stamped with the time of the epoch's first sentence, the GGA
    EXPECT_EQ( fix.received_us, 1000 );
}

TEST( FixAssembler, GivesOneFixPerEpoch )
{
    Pipeline pipeline;

    pipeline.feed( InventedFix );
    pipeline.feed( InventedFix[3] ); // the same RMC again

    EXPECT_EQ( pipeline.fixes.size(), 1u );
    EXPECT_EQ( pipeline.assembler.incomplete_epochs(), 0u );
}

TEST( FixAssembler, AcceptsRmcBeforeGga )
{
    Pipeline pipeline;

    pipeline.feed( InventedFix[3] );
    EXPECT_TRUE( pipeline.fixes.empty() );

    pipeline.feed( InventedFix[0] );
    ASSERT_EQ( pipeline.fixes.size(), 1u );
    EXPECT_TRUE( pipeline.fixes[0].has_position );
    EXPECT_EQ( pipeline.fixes[0].received_us, 1000 ); // from the RMC, which came first
}

TEST( FixAssembler, CountsAnEpochWithoutRmc )
{
    Pipeline pipeline;

    pipeline.feed( with_checksum( "GPGGA,123519.000,5130.0000,N,00007.5000,W,1,05,2.0,100.0,M,0.0,M,,0000" ) );
    pipeline.feed( with_checksum( "GPGGA,123520.000,5130.0000,N,00007.5000,W,1,05,2.0,100.0,M,0.0,M,,0000" ) );

    EXPECT_TRUE( pipeline.fixes.empty() );
    EXPECT_EQ( pipeline.assembler.incomplete_epochs(), 1u );
}

TEST( FixAssembler, PairsSentencesWithFractionalTimes )
{
    Pipeline pipeline;

    // At the first fix, a SUP500F reported an epoch at 214832.437
    pipeline.feed( with_checksum( "GPGGA,214832.437,5130.0000,N,00007.5000,W,1,04,2.9,18.2,M,-18.2,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,214832.437,A,5130.0000,N,00007.5000,W,000.0,000.0,171126,,,A" ) );

    ASSERT_EQ( pipeline.fixes.size(), 1u );
    EXPECT_EQ( pipeline.fixes[0].utc.millisecond, 437 );
}

TEST( FixAssembler, DoesNotPairDifferentMilliseconds )
{
    Pipeline pipeline;

    pipeline.feed( with_checksum( "GPGGA,214832.437,5130.0000,N,00007.5000,W,1,04,2.9,18.2,M,-18.2,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,214832.000,A,5130.0000,N,00007.5000,W,000.0,000.0,171126,,,A" ) );

    EXPECT_TRUE( pipeline.fixes.empty() );
}

TEST( FixAssembler, AppliesALateGsaToTheNextEpoch )
{
    Pipeline pipeline;

    pipeline.feed( InventedFix[0] );                                   // GGA
    pipeline.feed( InventedFix[3] );                                   // RMC: complete, type still unknown
    pipeline.feed( with_checksum( "GPGSA,A,2,20,30,07,,,,,,,,,,3.0,2.5,1.5" ) ); // 2D, after completion
    pipeline.feed( with_checksum( "GPGGA,123520.000,5130.0000,N,00007.5000,W,1,03,2.5,117.5,M,-18.2,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,123520.000,A,5130.0000,N,00007.5000,W,010.0,090.0,171126,,,A" ) );

    ASSERT_EQ( pipeline.fixes.size(), 2u );
    EXPECT_EQ( pipeline.fixes[0].type, FixType::Unknown );
    EXPECT_EQ( pipeline.fixes[1].type, FixType::Fix2D );
}

TEST( FixAssembler, KeepsAPositionOnlyWhenRmcSaysValid )
{
    Pipeline pipeline;

    // GGA has a position but RMC says void: has_position stays false
    pipeline.feed( with_checksum( "GPGGA,123519.000,5130.0000,N,00007.5000,W,1,04,2.9,18.2,M,-18.2,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,123519.000,V,5130.0000,N,00007.5000,W,000.0,000.0,171126,,,N" ) );

    ASSERT_EQ( pipeline.fixes.size(), 1u );
    EXPECT_FALSE( pipeline.fixes[0].has_position );
}

TEST( FixAssembler, IgnoresSentencesWithoutATime )
{
    Pipeline pipeline;

    pipeline.feed( with_checksum( "GPGGA,,,,,,0,00,,,M,,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,,V,,,,,,,,,,N" ) );

    EXPECT_TRUE( pipeline.fixes.empty() );
    EXPECT_EQ( pipeline.assembler.incomplete_epochs(), 0u );
}

TEST( FixAssembler, HandlesMidnight )
{
    Pipeline pipeline;

    pipeline.feed( with_checksum( "GPGGA,235959.000,5130.0000,N,00007.5000,W,1,08,1.4,117.5,M,-18.2,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,235959.000,A,5130.0000,N,00007.5000,W,000.0,000.0,311226,,,A" ) );
    pipeline.feed( with_checksum( "GPGGA,000000.000,5130.0000,N,00007.5000,W,1,08,1.4,117.5,M,-18.2,M,,0000" ) );
    pipeline.feed( with_checksum( "GPRMC,000000.000,A,5130.0000,N,00007.5000,W,000.0,000.0,010127,,,A" ) );

    ASSERT_EQ( pipeline.fixes.size(), 2u );
    EXPECT_EQ( pipeline.fixes[0].utc.year, 2026 );
    EXPECT_EQ( pipeline.fixes[0].utc.day, 31 );
    EXPECT_EQ( pipeline.fixes[1].utc.year, 2027 );
    EXPECT_EQ( pipeline.fixes[1].utc.day, 1 );
    EXPECT_EQ( pipeline.fixes[1].utc.hour, 0 );
}

TEST( FixAssembler, ResetForgetsTheEpoch )
{
    Pipeline pipeline;

    pipeline.feed( InventedFix[0] );
    pipeline.assembler.reset();
    pipeline.feed( InventedFix[3] );

    EXPECT_TRUE( pipeline.fixes.empty() );
    EXPECT_EQ( pipeline.assembler.incomplete_epochs(), 0u );
}
