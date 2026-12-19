/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <string>

#include <gtest/gtest.h>

#include "nmeareader.h"

#include "sentences.h"

using esp32gnss::NmeaReader;
using sentences::read_all;
using sentences::with_checksum;

TEST( NmeaReader, ReadsARecordedSecond )
{
    NmeaReader  reader;
    std::string text;

    for ( const auto& line : sentences::RecordedPreFix )
        text += line;

    auto read = read_all( reader, text + sentences::RecordedGsv );

    EXPECT_EQ( read, ( std::vector<std::string>{ "GPGGA", "GPGSA", "GPRMC", "GPVTG", "GPZDA", "GPGLL", "GPGSV" } ) );
    EXPECT_EQ( reader.counters().sentences, 7u );
    EXPECT_EQ( reader.counters().checksum_errors, 0u );
    EXPECT_EQ( reader.counters().malformed, 0u );
    EXPECT_EQ( reader.counters().overflows, 0u );
}

TEST( NmeaReader, KeepsTheLastSentence )
{
    NmeaReader reader;

    read_all( reader, sentences::RecordedPreFix[0] );

    EXPECT_EQ( reader.sentence().type(), "GGA" );
    EXPECT_EQ( reader.sentence().field( 0 ), "115949.000" );
}

TEST( NmeaReader, CountsAChecksumMismatch )
{
    NmeaReader  reader;
    std::string text = sentences::RecordedPreFix[0];

    text[10] = '8'; // 115949 -> 115989: the checksum no longer matches

    EXPECT_TRUE( read_all( reader, text ).empty() );
    EXPECT_EQ( reader.counters().checksum_errors, 1u );
    EXPECT_EQ( reader.counters().sentences, 0u );
}

TEST( NmeaReader, AcceptsALowerCaseChecksum )
{
    NmeaReader reader;

    EXPECT_EQ( read_all( reader, "$GPGSA,A,1,,,,,,,,,,,,,0.0,0.0,0.0*30\r\n$GPGGA,115949.000,0000.0000,N,00000.0000,E,0,00,0.0,0.0,M,0.0,M,,0000*6c\r\n" ).size(),
               2u );
}

TEST( NmeaReader, CountsASentenceWithoutAChecksumAsMalformed )
{
    NmeaReader reader;

    EXPECT_TRUE( read_all( reader, "$GPGSA,A,1,,,,,,,,,,,,,0.0,0.0,0.0\r\n" ).empty() );
    EXPECT_EQ( reader.counters().malformed, 1u );
}

TEST( NmeaReader, RestartsAtADollarInsideASentence )
{
    NmeaReader reader;

    // A sentence cut short (bytes lost), then a complete one
    auto read = read_all( reader, "$GPGGA,115949.000,0000.00" + sentences::RecordedPreFix[2] );

    EXPECT_EQ( read, ( std::vector<std::string>{ "GPRMC" } ) );
    EXPECT_EQ( reader.counters().malformed, 1u );
}

TEST( NmeaReader, CountsAnOverlongSentence )
{
    NmeaReader reader;

    auto read = read_all( reader, with_checksum( "GPXXX," + std::string( 120, '1' ) ) + sentences::RecordedPreFix[1] );

    EXPECT_EQ( read, ( std::vector<std::string>{ "GPGSA" } ) );
    EXPECT_EQ( reader.counters().overflows, 1u );
}

TEST( NmeaReader, SkipsBytesBetweenSentences )
{
    NmeaReader reader;

    // A SkyTraq binary acknowledgement (A0 A1 ... 0D 0A) between two sentences
    std::string binary( "\xA0\xA1\x00\x02\x83\x05\x86\x0D\x0A", 9 );

    auto read = read_all( reader, sentences::RecordedPreFix[1] + binary + sentences::RecordedPreFix[0] );

    EXPECT_EQ( read.size(), 2u );
    EXPECT_EQ( reader.counters().malformed, 0u );
}

TEST( NmeaReader, CountsANonPrintableByteInASentence )
{
    NmeaReader  reader;
    std::string text = sentences::RecordedPreFix[1];

    text[5] = '\x01';

    EXPECT_TRUE( read_all( reader, text ).empty() );
    EXPECT_EQ( reader.counters().malformed, 1u );
}

TEST( NmeaReader, ResetClearsTheCountersAndAPartialSentence )
{
    NmeaReader reader;

    read_all( reader, "$GPGSA,A,1,,,," );
    reader.reset();

    // The rest of the cut sentence is now outside any sentence, so it is skipped
    EXPECT_TRUE( read_all( reader, ",,,,,0.0*30\r\n" ).empty() );
    EXPECT_EQ( reader.counters().malformed, 0u );
    EXPECT_EQ( reader.counters().checksum_errors, 0u );
}
