/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstring>

#include "esp32ble/types.h"

namespace esp32ble
{
bool ReadResponse::append( std::span<const uint8_t> data )
{
    if ( data.size() > _data.size() - _size )
        return false;

    std::memcpy( _data.data() + _size, data.data(), data.size() );
    _size += data.size();

    return true;
}

std::span<const uint8_t> ReadResponse::data() const
{
    return std::span<const uint8_t>( _data.data(), _size );
}

} // namespace esp32ble
