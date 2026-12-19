/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <algorithm>

#include "viewassembler.h"

namespace esp32gnss
{

namespace
{

// GSV: total parts, this part, satellites in view, then four fields per satellite (number, elevation, azimuth, SNR);
// NMEA 4.10 adds a signal ID after the last satellite, which the group count leaves out
constexpr size_t GsvHeaderFields    = 3;
constexpr size_t GsvSatelliteFields = 4;

// GSA: mode, fix type, twelve satellite numbers, PDOP, HDOP, VDOP
constexpr size_t GsaFirstSatellite = 2;
constexpr size_t GsaSatellites     = 12;
constexpr size_t GsaPdop           = 14;
constexpr size_t GsaHdop           = 15;
constexpr size_t GsaVdop           = 16;

// The highest satellite number recorded; NMEA numbers fit in a byte
constexpr uint32_t MaxPrn = 255;

float parse_dop( std::string_view field )
{
    double value;
    return nmea::parse_decimal( field, value ) && value > 0 ? static_cast<float>( value ) : 0.0f;
}

} // namespace

void ViewAssembler::abandon_sequence()
{
    for ( size_t i = _sequence_first; i < _pending.satellite_count; ++i )
        _pending.satellites[i] = {};

    _pending.satellite_count = _sequence_first;
    _in_sequence             = false;
    _skipping                = true;
    ++_incomplete_sequences;
}

bool ViewAssembler::add( const NmeaSentence& sentence, int64_t received_us )
{
    if ( sentence.is( "GSV" ) )
    {
        _last_was_gsa = false;
        return add_gsv( sentence, received_us );
    }

    // Any other sentence ends the GSV sentences: a sequence still open is incomplete, and the view is complete
    if ( _in_sequence )
        abandon_sequence();

    bool completed = false;

    if ( _talker_count > 0 )
    {
        complete_view();
        completed = true;
    }

    bool gsa = sentence.is( "GSA" );

    if ( gsa )
        add_gsa( sentence );

    _last_was_gsa = gsa;
    return completed;
}

void ViewAssembler::add_gsa( const NmeaSentence& sentence )
{
    // A GSA after another sentence starts a new set; consecutive ones (one per constellation) add to it
    if ( !_last_was_gsa )
        _used.reset();

    for ( size_t i = 0; i < GsaSatellites; ++i )
    {
        uint32_t prn;

        if ( nmea::parse_unsigned( sentence.field( GsaFirstSatellite + i ), prn ) && prn <= MaxPrn )
            _used.set( prn );
    }

    _pdop = parse_dop( sentence.field( GsaPdop ) );
    _hdop = parse_dop( sentence.field( GsaHdop ) );
    _vdop = parse_dop( sentence.field( GsaVdop ) );
}

bool ViewAssembler::add_gsv( const NmeaSentence& sentence, int64_t received_us )
{
    uint32_t total, part, in_view;
    uint16_t talker = talker_code( sentence );

    bool valid = nmea::parse_unsigned( sentence.field( 0 ), total ) && nmea::parse_unsigned( sentence.field( 1 ), part ) &&
                 nmea::parse_unsigned( sentence.field( 2 ), in_view ) && total >= 1 && total <= UINT8_MAX &&
                 part >= 1 && part <= total;

    bool starts = valid && part == 1;

    // Anything but the next part of the open sequence, or the start of a new one, drops the open sequence; parts with
    // no sequence open are counted once
    if ( !starts && ( !valid || !_in_sequence || part != _sequence_next || total != _sequence_total ||
                      talker != _sequence_talker ) )
    {
        if ( _in_sequence )
        {
            abandon_sequence();
        }
        else if ( !_skipping )
        {
            ++_incomplete_sequences;
            _skipping = true;
        }

        return false;
    }

    bool completed = false;

    if ( starts )
    {
        if ( _in_sequence )
            abandon_sequence();

        // A talker already in the view starts the next epoch's view (a receiver sending only GSV)
        if ( has_talker( talker ) || _talker_count == MaxTalkers )
        {
            complete_view();
            completed = true;
        }

        if ( _talker_count == 0 )
            _pending.received_us = received_us;

        _in_sequence      = true;
        _skipping         = false;
        _sequence_first   = _pending.satellite_count;
        _sequence_in_view = static_cast<uint8_t>( std::min<uint32_t>( in_view, UINT8_MAX ) );
        _sequence_next    = 1;
        _sequence_talker  = talker;
        _sequence_total   = static_cast<uint8_t>( total );
    }

    size_t fields = sentence.field_count();
    size_t groups = fields > GsvHeaderFields ? ( fields - GsvHeaderFields ) / GsvSatelliteFields : 0;

    for ( size_t group = 0; group < groups; ++group )
    {
        size_t   base = GsvHeaderFields + group * GsvSatelliteFields;
        uint32_t prn;

        if ( !nmea::parse_unsigned( sentence.field( base ), prn ) || prn == 0 || prn > MaxPrn )
            continue;

        if ( _pending.satellite_count >= SatelliteView::MaxSatellites )
            break;

        Satellite satellite = {};
        satellite.prn       = static_cast<uint8_t>( prn );

        uint32_t elevation, azimuth, snr;

        // Elevation and azimuth both 0 is what a receiver reports before it has an almanac
        if ( nmea::parse_unsigned( sentence.field( base + 1 ), elevation ) && elevation <= 90 &&
             nmea::parse_unsigned( sentence.field( base + 2 ), azimuth ) && azimuth < 360 &&
             ( elevation != 0 || azimuth != 0 ) )
        {
            satellite.elevation_deg  = static_cast<uint8_t>( elevation );
            satellite.azimuth_deg    = static_cast<uint16_t>( azimuth );
            satellite.position_known = true;
        }

        if ( nmea::parse_unsigned( sentence.field( base + 3 ), snr ) && snr > 0 && snr <= UINT8_MAX )
        {
            satellite.snr_dbhz = static_cast<uint8_t>( snr );
            satellite.tracked  = true;
        }

        _pending.satellites[_pending.satellite_count++] = satellite;
    }

    ++_sequence_next;

    if ( part == total )
    {
        _in_sequence                = false;
        _pending.satellites_in_view = static_cast<uint8_t>(
            std::min<uint32_t>( uint32_t( _pending.satellites_in_view ) + _sequence_in_view, UINT8_MAX ) );
        _talkers[_talker_count++] = talker;
    }

    return completed;
}

void ViewAssembler::complete_view()
{
    for ( size_t i = 0; i < _pending.satellite_count; ++i )
        _pending.satellites[i].used = _used.test( _pending.satellites[i].prn );

    _pending.hdop = _hdop;
    _pending.pdop = _pdop;
    _pending.vdop = _vdop;

    _view         = _pending;
    _pending      = {};
    _talker_count = 0;
}

bool ViewAssembler::has_talker( uint16_t talker ) const
{
    return std::find( _talkers, _talkers + _talker_count, talker ) != _talkers + _talker_count;
}

uint32_t ViewAssembler::incomplete_sequences() const
{
    return _incomplete_sequences;
}

void ViewAssembler::reset()
{
    _hdop                 = 0;
    _incomplete_sequences = 0;
    _in_sequence          = false;
    _last_was_gsa         = false;
    _pending              = {};
    _pdop                 = 0;
    _sequence_first       = 0;
    _sequence_in_view     = 0;
    _sequence_next        = 0;
    _sequence_talker      = 0;
    _sequence_total       = 0;
    _skipping             = false;
    _talker_count         = 0;
    _used.reset();
    _view = {};
    _vdop = 0;
}

uint16_t ViewAssembler::talker_code( const NmeaSentence& sentence )
{
    std::string_view talker = sentence.talker();
    uint16_t         code   = 0;

    for ( size_t i = 0; i < 2 && i < talker.size(); ++i )
        code = static_cast<uint16_t>( code << 8 | static_cast<uint8_t>( talker[i] ) );

    return code;
}

const SatelliteView& ViewAssembler::view() const
{
    return _view;
}

} // namespace esp32gnss
