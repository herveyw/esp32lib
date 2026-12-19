/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <string>

#include <gtest/gtest.h>

#include "nmeasentence.h"

using esp32gnss::NmeaSentence;
using esp32gnss::UtcDateTime;
namespace nmea = esp32gnss::nmea;

//
// NmeaSentence
//

TEST( NmeaSentence, SplitsTheAddressAndFields )
{
    NmeaSentence sentence;

    ASSERT_TRUE( sentence.assign( "GPGGA,115949.000,0000.0000,N,00000.0000,E,0,00,0.0,0.0,M,0.0,M,,0000" ) );

    EXPECT_EQ( sentence.talker(), "GP" );
    EXPECT_EQ( sentence.type(), "GGA" );
    EXPECT_TRUE( sentence.is( "GGA" ) );
    EXPECT_FALSE( sentence.is( "RMC" ) );
    EXPECT_EQ( sentence.field_count(), 14u );
    EXPECT_EQ( sentence.field( 0 ), "115949.000" );
    EXPECT_EQ( sentence.field( 2 ), "N" );
    EXPECT_EQ( sentence.field( 13 ), "0000" );
}

TEST( NmeaSentence, EmptyAndMissingFieldsAreEmpty )
{
    NmeaSentence sentence;

    ASSERT_TRUE( sentence.assign( "GPGSA,A,1,,,0.0" ) );

    EXPECT_EQ( sentence.field_count(), 5u );
    EXPECT_EQ( sentence.field( 2 ), "" );
    EXPECT_EQ( sentence.field( 4 ), "0.0" );
    EXPECT_EQ( sentence.field( 5 ), "" );
    EXPECT_EQ( sentence.field( 100 ), "" );
}

TEST( NmeaSentence, AcceptsOtherTalkers )
{
    NmeaSentence sentence;

    ASSERT_TRUE( sentence.assign( "GNRMC,120000.00,A" ) );

    EXPECT_EQ( sentence.talker(), "GN" );
    EXPECT_TRUE( sentence.is( "RMC" ) );
}

TEST( NmeaSentence, RejectsBadBodies )
{
    NmeaSentence sentence;

    EXPECT_FALSE( sentence.assign( "" ) );
    EXPECT_FALSE( sentence.assign( "GGA,1" ) );                                            // address too short
    EXPECT_FALSE( sentence.assign( "GPXXX," + std::string( NmeaSentence::MaxLength, '1' ) ) ); // too long
    EXPECT_FALSE( sentence.assign( "GPXXX" + std::string( NmeaSentence::MaxFields, ',' ) ) );  // too many fields

    // A rejected body leaves the sentence empty
    EXPECT_EQ( sentence.type(), "" );
    EXPECT_EQ( sentence.field_count(), 0u );
}

TEST( NmeaSentence, AcceptsTheMostFields )
{
    NmeaSentence sentence;

    EXPECT_TRUE( sentence.assign( "GPXXX" + std::string( NmeaSentence::MaxFields - 1, ',' ) ) );
    EXPECT_EQ( sentence.field_count(), NmeaSentence::MaxFields - 1 );
}

//
// Field parsers
//

TEST( ParseTime, ReadsWholeAndFractionalSeconds )
{
    UtcDateTime time = {};

    ASSERT_TRUE( nmea::parse_time( "214832.437", time ) );
    EXPECT_EQ( time.hour, 21 );
    EXPECT_EQ( time.minute, 48 );
    EXPECT_EQ( time.second, 32 );
    EXPECT_EQ( time.millisecond, 437 );

    ASSERT_TRUE( nmea::parse_time( "115949.000", time ) );
    EXPECT_EQ( time.millisecond, 0 );

    ASSERT_TRUE( nmea::parse_time( "000000", time ) );
    EXPECT_EQ( time.hour, 0 );

    ASSERT_TRUE( nmea::parse_time( "120000.5", time ) );
    EXPECT_EQ( time.millisecond, 500 );

    ASSERT_TRUE( nmea::parse_time( "235960.12345", time ) ); // a leap second; extra digits ignored
    EXPECT_EQ( time.second, 60 );
    EXPECT_EQ( time.millisecond, 123 );
}

TEST( ParseTime, LeavesTheDateAlone )
{
    UtcDateTime time = { 2026, 11, 17, 0, 0, 0, 0 };

    ASSERT_TRUE( nmea::parse_time( "120000", time ) );
    EXPECT_EQ( time.year, 2026 );
    EXPECT_EQ( time.day, 17 );
}

TEST( ParseTime, RejectsBadTimes )
{
    UtcDateTime time = { 0, 0, 0, 1, 2, 3, 4 };

    EXPECT_FALSE( nmea::parse_time( "", time ) );
    EXPECT_FALSE( nmea::parse_time( "1200", time ) );
    EXPECT_FALSE( nmea::parse_time( "240000", time ) );
    EXPECT_FALSE( nmea::parse_time( "126000", time ) );
    EXPECT_FALSE( nmea::parse_time( "120061", time ) );
    EXPECT_FALSE( nmea::parse_time( "12000a", time ) );
    EXPECT_FALSE( nmea::parse_time( "120000.", time ) );
    EXPECT_FALSE( nmea::parse_time( "120000,5", time ) );

    // Unchanged after a failure
    EXPECT_EQ( time.hour, 1 );
    EXPECT_EQ( time.millisecond, 4 );
}

TEST( ParseDate, ReadsDdMmYy )
{
    UtcDateTime date = {};

    ASSERT_TRUE( nmea::parse_date( "171126", date ) );
    EXPECT_EQ( date.year, 2026 );
    EXPECT_EQ( date.month, 11 );
    EXPECT_EQ( date.day, 17 );

    ASSERT_TRUE( nmea::parse_date( "280606", date ) ); // a SUP500F's clock before satellite time
    EXPECT_EQ( date.year, 2006 );
}

TEST( ParseDate, RejectsBadDates )
{
    UtcDateTime date = {};

    EXPECT_FALSE( nmea::parse_date( "", date ) );
    EXPECT_FALSE( nmea::parse_date( "17112", date ) );
    EXPECT_FALSE( nmea::parse_date( "1711260", date ) );
    EXPECT_FALSE( nmea::parse_date( "001126", date ) );
    EXPECT_FALSE( nmea::parse_date( "171326", date ) );
    EXPECT_FALSE( nmea::parse_date( "17x126", date ) );
}

TEST( ParseCoordinate, ReadsDegreesAndMinutes )
{
    double degrees = 0;

    ASSERT_TRUE( nmea::parse_coordinate( "5130.0000", "N", degrees ) );
    EXPECT_DOUBLE_EQ( degrees, 51.5 );

    ASSERT_TRUE( nmea::parse_coordinate( "00007.5000", "W", degrees ) );
    EXPECT_DOUBLE_EQ( degrees, -0.125 );

    ASSERT_TRUE( nmea::parse_coordinate( "3345.6000", "S", degrees ) );
    EXPECT_NEAR( degrees, -33.76, 1e-12 );

    ASSERT_TRUE( nmea::parse_coordinate( "15112.3000", "E", degrees ) );
    EXPECT_NEAR( degrees, 151.205, 1e-12 );

    ASSERT_TRUE( nmea::parse_coordinate( "0000.0000", "N", degrees ) ); // before a fix
    EXPECT_DOUBLE_EQ( degrees, 0 );

    ASSERT_TRUE( nmea::parse_coordinate( "4500", "N", degrees ) ); // no fraction
    EXPECT_DOUBLE_EQ( degrees, 45 );
}

TEST( ParseCoordinate, RejectsBadCoordinates )
{
    double degrees = 7;

    EXPECT_FALSE( nmea::parse_coordinate( "", "N", degrees ) );
    EXPECT_FALSE( nmea::parse_coordinate( "5130.0000", "", degrees ) );
    EXPECT_FALSE( nmea::parse_coordinate( "5130.0000", "X", degrees ) );
    EXPECT_FALSE( nmea::parse_coordinate( "5160.0000", "N", degrees ) ); // 60 minutes
    EXPECT_FALSE( nmea::parse_coordinate( "9130.0000", "N", degrees ) ); // beyond 90
    EXPECT_FALSE( nmea::parse_coordinate( "18130.0000", "E", degrees ) ); // beyond 180
    EXPECT_FALSE( nmea::parse_coordinate( "51", "N", degrees ) );
    EXPECT_FALSE( nmea::parse_coordinate( "-5130.0000", "N", degrees ) );
    EXPECT_FALSE( nmea::parse_coordinate( "5130.", "N", degrees ) );
    EXPECT_FALSE( nmea::parse_coordinate( "5130.00a0", "N", degrees ) );

    EXPECT_DOUBLE_EQ( degrees, 7 );
}

TEST( ParseDecimal, ReadsNumbers )
{
    double number = 0;

    ASSERT_TRUE( nmea::parse_decimal( "-18.2", number ) );
    EXPECT_DOUBLE_EQ( number, -18.2 );

    ASSERT_TRUE( nmea::parse_decimal( "000.0", number ) );
    EXPECT_DOUBLE_EQ( number, 0 );

    ASSERT_TRUE( nmea::parse_decimal( "117.5", number ) );
    EXPECT_DOUBLE_EQ( number, 117.5 );

    ASSERT_TRUE( nmea::parse_decimal( "+3", number ) );
    EXPECT_DOUBLE_EQ( number, 3 );

    ASSERT_TRUE( nmea::parse_decimal( ".5", number ) );
    EXPECT_DOUBLE_EQ( number, 0.5 );
}

TEST( ParseDecimal, RejectsBadNumbers )
{
    double number = 7;

    EXPECT_FALSE( nmea::parse_decimal( "", number ) );
    EXPECT_FALSE( nmea::parse_decimal( "-", number ) );
    EXPECT_FALSE( nmea::parse_decimal( ".", number ) );
    EXPECT_FALSE( nmea::parse_decimal( "1.2.3", number ) );
    EXPECT_FALSE( nmea::parse_decimal( "abc", number ) );
    EXPECT_FALSE( nmea::parse_decimal( "1e5", number ) );
    EXPECT_FALSE( nmea::parse_decimal( std::string( 19, '1' ), number ) );

    EXPECT_DOUBLE_EQ( number, 7 );
}

TEST( ParseUnsigned, ReadsAndRejects )
{
    uint32_t number = 0;

    ASSERT_TRUE( nmea::parse_unsigned( "09", number ) );
    EXPECT_EQ( number, 9u );

    ASSERT_TRUE( nmea::parse_unsigned( "4294967295", number ) );
    EXPECT_EQ( number, 4294967295u );

    EXPECT_FALSE( nmea::parse_unsigned( "", number ) );
    EXPECT_FALSE( nmea::parse_unsigned( "4294967296", number ) );
    EXPECT_FALSE( nmea::parse_unsigned( "-1", number ) );
    EXPECT_FALSE( nmea::parse_unsigned( "1.0", number ) );
}
