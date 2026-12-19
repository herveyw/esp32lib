/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "nmeareader.h"
#include "viewassembler.h"

#include "sentences.h"

using esp32gnss::NmeaReader;
using esp32gnss::Satellite;
using esp32gnss::SatelliteView;
using esp32gnss::ViewAssembler;
using sentences::with_checksum;

namespace
{

// Feeds sentences through a reader into an assembler, with a time stamp per sentence, and keeps every view
struct Pipeline
{
    NmeaReader                 reader;
    ViewAssembler              assembler;
    std::vector<SatelliteView> views;
    int64_t                    clock_us = 1000;

    void feed( const std::string& text )
    {
        for ( char c : text )
        {
            if ( reader.push( static_cast<uint8_t>( c ) ) && assembler.add( reader.sentence(), clock_us ) )
                views.push_back( assembler.view() );
        }

        clock_us += 1000;
    }

    void feed( const std::vector<std::string>& lines )
    {
        for ( const auto& line : lines )
            feed( line );
    }
};

// Any sentence that isn't GSV, to end the GSV sentences
const std::string Other = with_checksum( "GPVTG,090.0,T,,M,010.0,N,018.5,K,D" );

// The GSA of a 3D fix using eight satellites
const std::string UsedEight = with_checksum( "GPGSA,A,3,14,22,30,20,17,15,07,19,,,,,2.1,1.4,1.5" );

// Nine satellites in three parts; PRN 8 is in view but not tracked (no SNR)
const std::vector<std::string> NineInView = {
    with_checksum( "GPGSV,3,1,09,14,82,029,24,22,72,265,25,30,60,124,30,20,48,267,28" ),
    with_checksum( "GPGSV,3,2,09,17,48,171,24,15,30,302,09,07,26,121,27,19,22,191,25" ),
    with_checksum( "GPGSV,3,3,09,08,10,042," ),
};

} // namespace

TEST( ViewAssembler, AssemblesARecordedViewBeforeAnAlmanac )
{
    Pipeline pipeline;

    pipeline.feed( sentences::RecordedGsv );
    EXPECT_TRUE( pipeline.views.empty() );

    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    const SatelliteView& view = pipeline.views[0];

    EXPECT_EQ( view.received_us, 1000 );
    EXPECT_EQ( view.satellites_in_view, 2 );
    ASSERT_EQ( view.satellite_count, 2 );

    EXPECT_EQ( view.satellites[0].prn, 20 );
    EXPECT_EQ( view.satellites[0].snr_dbhz, 32 );
    EXPECT_TRUE( view.satellites[0].tracked );
    EXPECT_FALSE( view.satellites[0].position_known );
    EXPECT_EQ( view.satellites[0].elevation_deg, 0 );
    EXPECT_EQ( view.satellites[0].azimuth_deg, 0 );
    EXPECT_FALSE( view.satellites[0].used );

    EXPECT_EQ( view.satellites[1].prn, 14 );
    EXPECT_EQ( view.satellites[1].snr_dbhz, 27 );
    EXPECT_EQ( pipeline.assembler.incomplete_sequences(), 0u );
}

TEST( ViewAssembler, AssemblesAViewInThreeParts )
{
    Pipeline pipeline;

    pipeline.feed( UsedEight );
    pipeline.feed( NineInView );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    const SatelliteView& view = pipeline.views[0];

    EXPECT_EQ( view.received_us, 2000 );
    EXPECT_EQ( view.satellites_in_view, 9 );
    ASSERT_EQ( view.satellite_count, 9 );
    EXPECT_FLOAT_EQ( view.pdop, 2.1f );
    EXPECT_FLOAT_EQ( view.hdop, 1.4f );
    EXPECT_FLOAT_EQ( view.vdop, 1.5f );

    const Satellite& first = view.satellites[0];
    EXPECT_EQ( first.prn, 14 );
    EXPECT_EQ( first.elevation_deg, 82 );
    EXPECT_EQ( first.azimuth_deg, 29 );
    EXPECT_EQ( first.snr_dbhz, 24 );
    EXPECT_TRUE( first.position_known );
    EXPECT_TRUE( first.tracked );
    EXPECT_TRUE( first.used );

    int used = 0;

    for ( size_t i = 0; i < view.satellite_count; ++i )
        used += view.satellites[i].used ? 1 : 0;

    EXPECT_EQ( used, 8 );

    const Satellite& last = view.satellites[8];
    EXPECT_EQ( last.prn, 8 );
    EXPECT_EQ( last.elevation_deg, 10 );
    EXPECT_EQ( last.azimuth_deg, 42 );
    EXPECT_EQ( last.snr_dbhz, 0 );
    EXPECT_TRUE( last.position_known );
    EXPECT_FALSE( last.tracked );
    EXPECT_FALSE( last.used );
}

TEST( ViewAssembler, DropsASequenceWithAMissingPart )
{
    Pipeline pipeline;

    pipeline.feed( NineInView[0] );
    pipeline.feed( NineInView[2] );
    pipeline.feed( Other );

    EXPECT_TRUE( pipeline.views.empty() );
    EXPECT_EQ( pipeline.assembler.incomplete_sequences(), 1u );
}

TEST( ViewAssembler, DropsASequenceInterruptedByAnotherSentence )
{
    Pipeline pipeline;

    pipeline.feed( NineInView[0] );
    pipeline.feed( Other );
    pipeline.feed( NineInView[1] );
    pipeline.feed( NineInView[2] );
    pipeline.feed( Other );

    EXPECT_TRUE( pipeline.views.empty() );

    // The interruption counts once; the parts after it are skipped without counting again
    EXPECT_EQ( pipeline.assembler.incomplete_sequences(), 1u );
}

TEST( ViewAssembler, CountsPartsBeforeTheFirstSequenceOnce )
{
    Pipeline pipeline;

    // Started in the middle of a sequence
    pipeline.feed( NineInView[1] );
    pipeline.feed( NineInView[2] );
    pipeline.feed( Other );
    pipeline.feed( NineInView );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    EXPECT_EQ( pipeline.views[0].satellite_count, 9 );
    EXPECT_EQ( pipeline.assembler.incomplete_sequences(), 1u );
}

TEST( ViewAssembler, KeepsCompleteSequencesWhenAnotherIsDropped )
{
    Pipeline pipeline;

    pipeline.feed( NineInView );
    pipeline.feed( with_checksum( "GLGSV,2,1,05,65,40,100,30,66,50,200,31,67,20,300,22,72,10,010,18" ) );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    EXPECT_EQ( pipeline.views[0].satellite_count, 9 );
    EXPECT_EQ( pipeline.views[0].satellites_in_view, 9 );
    EXPECT_EQ( pipeline.assembler.incomplete_sequences(), 1u );
}

TEST( ViewAssembler, CombinesConstellations )
{
    Pipeline pipeline;

    pipeline.feed( NineInView );
    pipeline.feed( with_checksum( "GLGSV,1,1,02,65,40,100,30,66,50,200,31" ) );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    const SatelliteView& view = pipeline.views[0];

    EXPECT_EQ( view.satellites_in_view, 11 );
    ASSERT_EQ( view.satellite_count, 11 );
    EXPECT_EQ( view.satellites[9].prn, 65 );
    EXPECT_EQ( view.satellites[10].prn, 66 );
}

TEST( ViewAssembler, ListsAtMostSixteenSatellites )
{
    Pipeline pipeline;

    pipeline.feed( std::vector<std::string> {
        with_checksum( "GPGSV,5,1,18,01,10,010,20,02,10,020,20,03,10,030,20,04,10,040,20" ),
        with_checksum( "GPGSV,5,2,18,05,10,050,20,06,10,060,20,07,10,070,20,08,10,080,20" ),
        with_checksum( "GPGSV,5,3,18,09,10,090,20,10,10,100,20,11,10,110,20,12,10,120,20" ),
        with_checksum( "GPGSV,5,4,18,13,10,130,20,14,10,140,20,15,10,150,20,16,10,160,20" ),
        with_checksum( "GPGSV,5,5,18,17,10,170,20,18,10,180,20" ),
    } );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    EXPECT_EQ( pipeline.views[0].satellites_in_view, 18 );
    EXPECT_EQ( pipeline.views[0].satellite_count, SatelliteView::MaxSatellites );
    EXPECT_EQ( pipeline.views[0].satellites[15].prn, 16 );
}

TEST( ViewAssembler, CompletesAViewWhenATalkerRepeats )
{
    Pipeline pipeline;

    // A receiver sending only GSV: each new sequence from the same talker completes the previous view
    pipeline.feed( NineInView );
    EXPECT_TRUE( pipeline.views.empty() );

    pipeline.feed( NineInView );
    ASSERT_EQ( pipeline.views.size(), 1u );
    EXPECT_EQ( pipeline.views[0].satellite_count, 9 );
    EXPECT_EQ( pipeline.views[0].received_us, 1000 );

    pipeline.feed( Other );
    ASSERT_EQ( pipeline.views.size(), 2u );
    EXPECT_EQ( pipeline.views[1].received_us, 4000 );
}

TEST( ViewAssembler, IgnoresTheNmea410SignalId )
{
    Pipeline pipeline;

    pipeline.feed( with_checksum( "GPGSV,1,1,02,20,45,090,32,14,30,180,27,1" ) );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    EXPECT_EQ( pipeline.views[0].satellite_count, 2 );
    EXPECT_EQ( pipeline.views[0].satellites[1].prn, 14 );
}

TEST( ViewAssembler, ConsecutiveGsaSentencesShareOneUsedSet )
{
    Pipeline pipeline;
    auto     gps_view = with_checksum( "GPGSV,1,1,02,14,45,090,32,22,30,180,27" );

    // Two GSA in a row (one per constellation) add to one set
    pipeline.feed( with_checksum( "GNGSA,A,3,14,,,,,,,,,,,,2.0,1.0,1.7" ) );
    pipeline.feed( with_checksum( "GNGSA,A,3,22,,,,,,,,,,,,2.0,1.0,1.7" ) );
    pipeline.feed( gps_view );
    pipeline.feed( Other );

    // A GSA after another sentence starts a new set
    pipeline.feed( with_checksum( "GNGSA,A,3,22,,,,,,,,,,,,2.0,1.0,1.7" ) );
    pipeline.feed( gps_view );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 2u );
    EXPECT_TRUE( pipeline.views[0].satellites[0].used );
    EXPECT_TRUE( pipeline.views[0].satellites[1].used );
    EXPECT_FALSE( pipeline.views[1].satellites[0].used );
    EXPECT_TRUE( pipeline.views[1].satellites[1].used );
}

TEST( ViewAssembler, ReportsUnknownDopBeforeAFix )
{
    Pipeline pipeline;

    pipeline.feed( sentences::RecordedPreFix[1] ); // GSA with 0.0 for every DOP
    pipeline.feed( sentences::RecordedGsv );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 1u );
    EXPECT_EQ( pipeline.views[0].pdop, 0.0f );
    EXPECT_EQ( pipeline.views[0].hdop, 0.0f );
    EXPECT_EQ( pipeline.views[0].vdop, 0.0f );
}

TEST( ViewAssembler, ResetForgetsEverything )
{
    Pipeline pipeline;

    pipeline.feed( UsedEight );
    pipeline.feed( NineInView );
    pipeline.feed( Other );
    pipeline.feed( NineInView[0] );
    pipeline.feed( Other );
    ASSERT_EQ( pipeline.assembler.incomplete_sequences(), 1u );

    pipeline.assembler.reset();

    EXPECT_EQ( pipeline.assembler.incomplete_sequences(), 0u );
    EXPECT_EQ( pipeline.assembler.view().satellite_count, 0 );

    pipeline.feed( NineInView );
    pipeline.feed( Other );

    ASSERT_EQ( pipeline.views.size(), 2u );
    EXPECT_FALSE( pipeline.views[1].satellites[0].used );
    EXPECT_EQ( pipeline.views[1].pdop, 0.0f );
}
