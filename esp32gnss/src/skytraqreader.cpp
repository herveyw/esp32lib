/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "skytraqreader.h"

#include <cstring>

namespace esp32gnss
{

size_t SkyTraqReader::length() const
{
    return _length;
}

const uint8_t* SkyTraqReader::payload() const
{
    return _payload;
}

bool SkyTraqReader::push( uint8_t byte )
{
    switch ( _state )
    {
        case State::Sync1:
        {
            if ( byte == 0xA0 )
                _state = State::Sync2;

            return false;
        }

        case State::Sync2:
        {
            if ( byte == 0xA1 )
                _state = State::Length1;
            else
                restart( byte );

            return false;
        }

        case State::Length1:
        {
            _expected = static_cast<uint16_t>( byte << 8 );
            _state    = State::Length2;
            return false;
        }

        case State::Length2:
        {
            _expected = static_cast<uint16_t>( _expected | byte );

            if ( _expected == 0 || _expected > MaxPayload )
            {
                restart( byte );
                return false;
            }

            _used  = 0;
            _sum   = 0;
            _state = State::Payload;
            return false;
        }

        case State::Payload:
        {
            _incoming[_used++] = byte;
            _sum ^= byte;

            if ( _used == _expected )
                _state = State::Checksum;

            return false;
        }

        case State::Checksum:
        {
            if ( byte == _sum )
                _state = State::End1;
            else
                restart( byte );

            return false;
        }

        case State::End1:
        {
            if ( byte == 0x0D )
                _state = State::End2;
            else
                restart( byte );

            return false;
        }

        case State::End2:
        {
            if ( byte != 0x0A )
            {
                restart( byte );
                return false;
            }

            std::memcpy( _payload, _incoming, _used );
            _length = _used;
            _state  = State::Sync1;
            return true;
        }
    }

    return false;
}

void SkyTraqReader::reset()
{
    _state = State::Sync1;
    _used  = 0;
    _sum   = 0;
}

void SkyTraqReader::restart( uint8_t byte )
{
    _state = byte == 0xA0 ? State::Sync2 : State::Sync1;
}

} // namespace esp32gnss
