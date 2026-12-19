/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "nmeareader.h"

namespace esp32gnss
{

namespace
{

// The value of a hex digit (either case), or -1
int hex_value( uint8_t c )
{
    if ( c >= '0' && c <= '9' )
        return c - '0';

    if ( c >= 'A' && c <= 'F' )
        return c - 'A' + 10;

    if ( c >= 'a' && c <= 'f' )
        return c - 'a' + 10;

    return -1;
}

bool is_printable( uint8_t c )
{
    return c >= 0x20 && c <= 0x7E;
}

} // namespace

const NmeaReader::Counters& NmeaReader::counters() const
{
    return _counters;
}

void NmeaReader::discard_partial()
{
    _state = State::Idle;
    _used  = 0;
    _sum   = 0;
}

bool NmeaReader::push( uint8_t byte )
{
    // '$' always starts a sentence, cutting short any sentence in progress
    if ( byte == '$' )
    {
        if ( _state != State::Idle )
            ++_counters.malformed;

        _state = State::Body;
        _used  = 0;
        _sum   = 0;
        return false;
    }

    switch ( _state )
    {
        case State::Idle:
        {
            // Line endings, noise, or a receiver's binary replies between sentences
            return false;
        }

        case State::Body:
        {
            if ( byte == '*' )
            {
                _state = State::Checksum1;
            }
            else if ( !is_printable( byte ) )
            {
                // A line ending before the checksum, or a corrupted byte
                ++_counters.malformed;
                _state = State::Idle;
            }
            else if ( _used == sizeof( _buffer ) )
            {
                ++_counters.overflows;
                _state = State::Idle;
            }
            else
            {
                _buffer[_used++] = static_cast<char>( byte );
                _sum ^= byte;
            }

            return false;
        }

        case State::Checksum1:
        {
            int value = hex_value( byte );

            if ( value < 0 )
            {
                ++_counters.malformed;
                _state = State::Idle;
                return false;
            }

            _expected = static_cast<uint8_t>( value << 4 );
            _state    = State::Checksum2;
            return false;
        }

        case State::Checksum2:
        {
            int value = hex_value( byte );
            _state    = State::Idle;

            if ( value < 0 )
            {
                ++_counters.malformed;
                return false;
            }

            if ( ( _expected | value ) != _sum )
            {
                ++_counters.checksum_errors;
                return false;
            }

            if ( !_sentence.assign( std::string_view( _buffer, _used ) ) )
            {
                // Too many fields, or no proper address
                ++_counters.overflows;
                return false;
            }

            ++_counters.sentences;
            return true;
        }
    }

    return false;
}

void NmeaReader::reset()
{
    _counters = {};
    _state    = State::Idle;
    _used     = 0;
    _sum      = 0;
}

const NmeaSentence& NmeaReader::sentence() const
{
    return _sentence;
}

} // namespace esp32gnss
