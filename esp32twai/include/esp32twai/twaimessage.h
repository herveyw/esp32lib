/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "esp_twai.h"

namespace esp32twai
{
/**
 * @brief One classic CAN frame, copied by value through queues: the driver's
 * header, up to 8 data bytes and the transmit queue priority.
 *
 * @note Three fields describe the length, and the constructors and
 * data_length() keep them in step (the driver refuses a frame where
 * header.dlc and buffer_len disagree): header.dlc is the DLC code in the
 * frame, buffer_len the bytes held in buffer, and data_length() the length
 * the DLC code stands for.
 * @note Fields are in alphabetical order.
 */
struct TwaiMessage
{
    /** @brief The data bytes; the first buffer_len are valid. */
    uint8_t buffer[8] = {};

    /** @brief How many bytes of buffer are valid (at most 8). */
    size_t buffer_len = sizeof( buffer );

    /** @brief The driver's frame header: ID, DLC code, flags and timestamp. */
    twai_frame_header_t header = {};

    /** @brief The priority in the driver's transmit queue; unused on receive. */
    uint8_t tx_queue_priority = 0;

    /**
     * @brief Build a frame with an ID and an 8-byte data length (DLC 8), the
     * data bytes zero.
     * @param[in] id The frame's identifier.
     */
    explicit TwaiMessage( uint32_t id = 0 )
    {
        header.id  = id;
        header.dlc = ::twaifd_len2dlc( sizeof( buffer ) );
    }

    /**
     * @brief Copy a frame from the driver.
     * @param[in] frame The driver's frame. Data beyond 8 bytes is dropped, and
     * a DLC code above 8 (legal in classic CAN, where it means 8 bytes, and
     * passed on by the ESP32 as received) is lowered to 8.
     */
    TwaiMessage( const twai_frame_t& frame )
    {
        header            = frame.header;
        buffer_len        = frame.buffer_len > sizeof( buffer ) ? sizeof( buffer ) : frame.buffer_len;
        tx_queue_priority = frame.tx_queue_priority;

        if ( ::twaifd_dlc2len( header.dlc ) > sizeof( buffer ) )
            header.dlc = ::twaifd_len2dlc( sizeof( buffer ) );

        if ( buffer_len > 0 )
            memcpy( buffer, frame.buffer, buffer_len );
    }

    /**
     * @brief The number of data bytes the DLC code stands for.
     * @return The length in bytes, 0 to 8: a DLC code above 8 counts as 8,
     * as in classic CAN.
     * @note A remote frame (RTR) has a length but no data.
     */
    uint16_t data_length() const
    {
        return std::min<uint16_t>( ::twaifd_dlc2len( header.dlc ), sizeof( buffer ) );
    }

    /**
     * @brief Set the data length: the DLC code and buffer_len together.
     * @param[in] size The length in bytes; more than 8 is clamped to 8.
     */
    void data_length( uint16_t size )
    {
        buffer_len = std::min( (size_t)size, sizeof( buffer ) );
        header.dlc = ::twaifd_len2dlc( buffer_len );
    }
};

} // namespace esp32twai
