/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>

namespace esp32gnss
{

/**
 * @brief Counters for a receiver's data, from Gnss::statistics().
 * @note Every counter only grows, from start() on.
 */
struct GnssStatistics
{
    int64_t  last_byte_us;         ///< esp_timer time of the last read that returned data; 0 if none yet
    uint32_t bytes;                ///< Bytes received
    uint32_t checksum_errors;      ///< Complete sentences whose checksum didn't match
    uint32_t dropped_events;       ///< Fixes and views a sink refused (full)
    uint32_t incomplete_epochs;    ///< Epochs that ended without both GGA and RMC
    uint32_t incomplete_sequences; ///< GSV sequences dropped (a part missing, out of order or interrupted)
    uint32_t malformed;            ///< Sentences cut short, without a checksum, or with a non-printable character
    uint32_t overflows;            ///< Sentences too long or with too many fields
    uint32_t search_errors;        ///< Errors of every kind above, seen while a receiver setup searched for the serial rate in its first pass (ReceiverStatus::searching); counted here instead
    uint32_t sentences;            ///< Sentences read with a good checksum
};

} // namespace esp32gnss
