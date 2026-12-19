/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace esp32twai
{
/**
 * @brief An inclusive span of CAN identifiers; a single ID has low == high.
 */
struct TwaiIdSpan
{
    // low before high, not alphabetical: a span reads low to high, and
    // designated initializers follow this order ({ .low = a, .high = b })
    uint32_t low  = 0; ///< First identifier in the span
    uint32_t high = 0; ///< Last identifier in the span, inclusive
};

/**
 * @brief Which received frames a TWAI node posts to its sink: a short list of
 * identifier spans, checked in software in the RX ISR. An empty filter
 * accepts every frame.
 *
 * The original ESP32 has a single acceptance mask, which can't express a list
 * of IDs, so the selection is done in software after the frame is read.
 * Frames refused here never reach the sink, which keeps them out of the
 * application's queue.
 *
 * @note Trivially copyable, so it can be passed and stored by value; the ISR
 * reads Twai's copy under a lock, which set_accept_filter() also takes to
 * replace it.
 * @note Only the identifier is compared: a standard and an extended frame
 * with the same numeric ID are treated alike.
 */
struct TwaiAcceptFilter
{
    /** @brief The most spans a filter holds. */
    static constexpr size_t MaxSpans = 16;

    size_t     count           = 0;  ///< Spans in use; 0 accepts every frame
    TwaiIdSpan spans[MaxSpans] = {}; ///< The spans, spans[0] to spans[count - 1]

    /**
     * @brief Whether a frame with this identifier passes.
     * @param[in] id The frame's identifier.
     * @return true if the filter is empty or a span contains id.
     * @note Safe in an ISR: no allocation, no blocking.
     */
    bool accepts( uint32_t id ) const
    {
        if ( count == 0 )
            return true;

        for ( size_t i = 0; i < count && i < MaxSpans; i++ )
            if ( id >= spans[i].low && id <= spans[i].high )
                return true;

        return false;
    }

    /**
     * @brief Append a span.
     * @param[in] low The first identifier.
     * @param[in] high The last identifier, inclusive.
     * @return false, without changing the filter, if it is full or low > high.
     */
    bool add( uint32_t low, uint32_t high )
    {
        if ( count >= MaxSpans || low > high )
            return false;

        spans[count++] = { .low = low, .high = high };
        return true;
    }

    /**
     * @brief Append a single identifier.
     * @param[in] id The identifier.
     * @return false, without changing the filter, if it is full.
     */
    bool add( uint32_t id )
    {
        return add( id, id );
    }

    /**
     * @brief Whether the filter is well formed: count within MaxSpans, and
     * low <= high in every span in use.
     * @return true if valid.
     */
    bool valid() const
    {
        if ( count > MaxSpans )
            return false;

        for ( size_t i = 0; i < count; i++ )
            if ( spans[i].low > spans[i].high )
                return false;

        return true;
    }
};

static_assert( std::is_trivially_copyable_v<TwaiAcceptFilter> );

} // namespace esp32twai
