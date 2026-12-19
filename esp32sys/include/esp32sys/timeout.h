/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>

#include "freertos/FreeRTOS.h"

namespace esp32sys
{

/**
 * @brief A timeout meaning "wait until it happens". Every timeout in
 * esp32sys is in milliseconds; this is the one value that isn't a time.
 */
inline constexpr uint32_t WaitForever = UINT32_MAX;

/**
 * @brief Convert a timeout in milliseconds to FreeRTOS ticks, the only place
 * esp32sys does so (Queue, BinarySemaphore and Task call it; code that passes
 * a timeout on, such as EventDispatcher, passes the milliseconds).
 * @param[in] timeout_ms Milliseconds to wait; 0 doesn't wait; WaitForever
 * waits until it happens.
 * @return portMAX_DELAY for WaitForever; otherwise the milliseconds rounded
 * up to whole ticks, so a non-zero timeout is never 0 ticks (at 100 Hz, 1 to
 * 10 ms is one tick, where pdMS_TO_TICKS() gives 0), and never portMAX_DELAY
 * (a very long finite timeout is clamped just below it).
 * @note A wait of N ticks ends at the Nth tick interrupt after the call,
 * which can come almost at once, so the real wait lies between N - 1 and N
 * tick periods.
 */
inline TickType_t to_ticks( uint32_t timeout_ms )
{
    if ( timeout_ms == WaitForever )
        return portMAX_DELAY;

    // 64 bits: timeout_ms * the tick rate overflows 32 bits above about 12
    // hours at 100 Hz
    uint64_t ticks = ( (uint64_t)timeout_ms * configTICK_RATE_HZ + 999 ) / 1000;

    return ( ticks >= portMAX_DELAY ) ? portMAX_DELAY - 1 : (TickType_t)ticks;
}

} // namespace esp32sys
