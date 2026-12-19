/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "fixassembler.h"

namespace esp32gnss
{

namespace
{

// Metres per second in one knot
constexpr double MetresPerSecondPerKnot = 1852.0 / 3600.0;

} // namespace

bool FixAssembler::add( const NmeaSentence& sentence, int64_t received_us )
{
    if ( sentence.is( "GSA" ) )
    {
        add_gsa( sentence );
        return false;
    }

    bool gga = sentence.is( "GGA" );
    bool rmc = sentence.is( "RMC" );

    if ( !gga && !rmc )
        return false;

    // A sentence without a valid time can't be placed in an epoch
    if ( !start_epoch( sentence, received_us ) )
        return false;

    if ( gga )
    {
        add_gga( sentence );
        _have_gga = true;
    }
    else
    {
        add_rmc( sentence );
        _have_rmc = true;
    }

    if ( !_have_gga || !_have_rmc || _emitted )
        return false;

    _pending.type = _last_type;
    _fix          = _pending;
    _emitted      = true;
    return true;
}

void FixAssembler::add_gga( const NmeaSentence& sentence )
{
    // GGA: time, latitude, N/S, longitude, E/W, quality, satellites, HDOP, altitude, M, ...
    double latitude, longitude;

    if ( nmea::parse_coordinate( sentence.field( 1 ), sentence.field( 2 ), latitude ) &&
         nmea::parse_coordinate( sentence.field( 3 ), sentence.field( 4 ), longitude ) )
    {
        _pending.latitude_deg  = latitude;
        _pending.longitude_deg = longitude;
    }

    uint32_t number;

    if ( nmea::parse_unsigned( sentence.field( 5 ), number ) && number <= static_cast<uint32_t>( FixQuality::Simulator ) )
        _pending.quality = static_cast<FixQuality>( number );

    if ( nmea::parse_unsigned( sentence.field( 6 ), number ) && number <= UINT8_MAX )
        _pending.satellites_used = static_cast<uint8_t>( number );

    double value;

    if ( nmea::parse_decimal( sentence.field( 7 ), value ) )
        _pending.hdop = static_cast<float>( value );

    if ( nmea::parse_decimal( sentence.field( 8 ), value ) )
        _pending.altitude_m = static_cast<float>( value );
}

void FixAssembler::add_gsa( const NmeaSentence& sentence )
{
    // GSA: mode (A/M), fix type (1 none, 2 2D, 3 3D), satellites, PDOP, HDOP, VDOP
    uint32_t type;

    if ( nmea::parse_unsigned( sentence.field( 1 ), type ) && type >= 1 && type <= 3 )
    {
        _last_type    = static_cast<FixType>( type );
        _pending.type = _last_type;
    }
}

void FixAssembler::add_rmc( const NmeaSentence& sentence )
{
    // RMC: time, status (A/V), latitude, N/S, longitude, E/W, speed (knots), course, date, ...
    double latitude, longitude;

    bool position = nmea::parse_coordinate( sentence.field( 2 ), sentence.field( 3 ), latitude ) &&
                    nmea::parse_coordinate( sentence.field( 4 ), sentence.field( 5 ), longitude );

    _pending.has_position = ( sentence.field( 1 ) == "A" && position );

    if ( _pending.has_position )
    {
        _pending.latitude_deg  = latitude;
        _pending.longitude_deg = longitude;
    }

    double value;

    if ( nmea::parse_decimal( sentence.field( 6 ), value ) )
        _pending.speed_mps = static_cast<float>( value * MetresPerSecondPerKnot );

    if ( nmea::parse_decimal( sentence.field( 7 ), value ) )
        _pending.course_deg = static_cast<float>( value );

    _pending.has_date = nmea::parse_date( sentence.field( 8 ), _pending.utc );
}

const GnssFix& FixAssembler::fix() const
{
    return _fix;
}

uint32_t FixAssembler::incomplete_epochs() const
{
    return _incomplete_epochs;
}

void FixAssembler::reset()
{
    _epoch_ms          = 0;
    _fix               = {};
    _have_epoch        = false;
    _have_gga          = false;
    _have_rmc          = false;
    _incomplete_epochs = 0;
    _emitted           = false;
    _last_type         = FixType::Unknown;
    _pending           = {};
}

bool FixAssembler::start_epoch( const NmeaSentence& sentence, int64_t received_us )
{
    // Both GGA and RMC have the time in their first field
    UtcDateTime time = {};

    if ( !nmea::parse_time( sentence.field( 0 ), time ) )
        return false;

    uint32_t epoch_ms = ( ( time.hour * 60u + time.minute ) * 60u + time.second ) * 1000u + time.millisecond;

    if ( _have_epoch && epoch_ms == _epoch_ms )
        return true;

    if ( _have_epoch && !_emitted )
        ++_incomplete_epochs;

    _pending             = {};
    _pending.received_us = received_us;
    _pending.utc         = time;
    _pending.type        = _last_type;

    _epoch_ms   = epoch_ms;
    _have_epoch = true;
    _have_gga   = false;
    _have_rmc   = false;
    _emitted    = false;
    return true;
}

} // namespace esp32gnss
