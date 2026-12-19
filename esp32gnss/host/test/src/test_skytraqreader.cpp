/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "nmeareader.h"
#include "skytraqreader.h"

#include "sentences.h"

using esp32gnss::NmeaReader;
using esp32gnss::SkyTraqReader;

namespace
{

// Push bytes and collect the payload of every frame completed
std::vector<std::vector<uint8_t>> read_frames( SkyTraqReader& reader, const std::vector<uint8_t>& bytes )
{
    std::vector<std::vector<uint8_t>> frames;

    for ( uint8_t byte : bytes )
    {
        if ( reader.push( byte ) )
            frames.emplace_back( reader.payload(), reader.payload() + reader.length() );
    }

    return frames;
}

const std::vector<uint8_t> Ack = { 0xA0, 0xA1, 0x00, 0x02, 0x83, 0x02, 0x81, 0x0D, 0x0A };

// AN0003's NACK example, with its checksum corrected (the note prints 82 for 85)
const std::vector<uint8_t> Nack = { 0xA0, 0xA1, 0x00, 0x02, 0x84, 0x01, 0x85, 0x0D, 0x0A };

} // namespace

TEST( SkyTraqReader, ReadsAnAck )
{
    SkyTraqReader reader;
    auto          frames = read_frames( reader, Ack );

    ASSERT_EQ( frames.size(), 1u );
    EXPECT_EQ( frames[0], ( std::vector<uint8_t>{ 0x83, 0x02 } ) );
}

TEST( SkyTraqReader, ReadsTheNotesNackWithItsChecksumCorrected )
{
    SkyTraqReader reader;
    auto          frames = read_frames( reader, Nack );

    ASSERT_EQ( frames.size(), 1u );
    EXPECT_EQ( frames[0], ( std::vector<uint8_t>{ 0x84, 0x01 } ) );

    std::vector<uint8_t> printed = Nack;
    printed[6]                   = 0x82;
    EXPECT_TRUE( read_frames( reader, printed ).empty() );
}

TEST( SkyTraqReader, ReadsFramesSplitAcrossPushes )
{
    SkyTraqReader        reader;
    std::vector<uint8_t> both = Ack;

    both.insert( both.end(), Nack.begin(), Nack.end() );

    // read_frames pushes one byte at a time: two frames back to back
    EXPECT_EQ( read_frames( reader, both ).size(), 2u );
}

TEST( SkyTraqReader, RejectsABadChecksumAndFindsTheNextFrame )
{
    SkyTraqReader        reader;
    std::vector<uint8_t> bytes = Ack;

    bytes[6] = 0x00;
    bytes.insert( bytes.end(), Nack.begin(), Nack.end() );

    auto frames = read_frames( reader, bytes );

    ASSERT_EQ( frames.size(), 1u );
    EXPECT_EQ( frames[0][0], 0x84 );
}

TEST( SkyTraqReader, RejectsABadLength )
{
    SkyTraqReader reader;

    // Length 0, then a length over the limit
    std::vector<uint8_t> bytes = { 0xA0, 0xA1, 0x00, 0x00, 0xA0, 0xA1, 0x00, SkyTraqReader::MaxPayload + 1 };

    bytes.insert( bytes.end(), Ack.begin(), Ack.end() );
    EXPECT_EQ( read_frames( reader, bytes ).size(), 1u );
}

TEST( SkyTraqReader, RejectsABadTrailer )
{
    SkyTraqReader        reader;
    std::vector<uint8_t> bytes = Ack;

    bytes[8] = 0x0B;
    EXPECT_TRUE( read_frames( reader, bytes ).empty() );

    bytes    = Ack;
    bytes[7] = 0x0A;
    EXPECT_TRUE( read_frames( reader, bytes ).empty() );
}

TEST( SkyTraqReader, FindsAFrameAfterNoiseContainingItsStart )
{
    SkyTraqReader        reader;
    std::vector<uint8_t> bytes = { 0x12, 0xA0, 0x55, 0xA0, 0xA0, 0xA1, 0x00, 0x05, 0x01 };

    // The false start's checksum byte fails on 0xA0, which then starts the real frame
    bytes.push_back( 0x10 );
    bytes.push_back( 0x20 );
    bytes.push_back( 0x30 );
    bytes.push_back( 0x40 );
    bytes.insert( bytes.end(), Ack.begin(), Ack.end() );

    auto frames = read_frames( reader, bytes );

    ASSERT_EQ( frames.size(), 1u );
    EXPECT_EQ( frames[0], ( std::vector<uint8_t>{ 0x83, 0x02 } ) );
}

TEST( SkyTraqReader, FramesBetweenSentencesReachBothReaders )
{
    SkyTraqReader nmea_free;
    NmeaReader    nmea;
    std::string   gga = sentences::with_checksum( "GPGGA,115949.000,0000.0000,N,00000.0000,E,0,00,0.0,0.0,M,0.0,M,,0000" );

    std::vector<uint8_t> bytes( gga.begin(), gga.end() );

    bytes.insert( bytes.end(), Ack.begin(), Ack.end() );
    bytes.insert( bytes.end(), gga.begin(), gga.end() );

    size_t frames    = 0;
    size_t sentences = 0;

    for ( uint8_t byte : bytes )
    {
        if ( nmea_free.push( byte ) )
            ++frames;

        if ( nmea.push( byte ) )
            ++sentences;
    }

    EXPECT_EQ( frames, 1u );
    EXPECT_EQ( sentences, 2u );
    EXPECT_EQ( nmea.counters().malformed, 0u );
    EXPECT_EQ( nmea.counters().checksum_errors, 0u );
}

TEST( SkyTraqReader, ResetDiscardsAPartialFrame )
{
    SkyTraqReader reader;

    read_frames( reader, std::vector<uint8_t>( Ack.begin(), Ack.begin() + 5 ) );
    reader.reset();
    EXPECT_TRUE( read_frames( reader, std::vector<uint8_t>( Ack.begin() + 5, Ack.end() ) ).empty() );
    EXPECT_EQ( read_frames( reader, Ack ).size(), 1u );
}
