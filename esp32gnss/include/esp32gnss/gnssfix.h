/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <type_traits>

namespace esp32gnss
{

/**
 * @brief The fix quality reported in GGA (field 6).
 */
enum class FixQuality : uint8_t
{
    None         = 0, ///< No fix
    Gps          = 1, ///< Standard GPS (SPS)
    Differential = 2, ///< Differential, for example SBAS (WAAS, EGNOS)
    Pps          = 3, ///< PPS mode
    RtkFixed     = 4, ///< RTK with fixed integers
    RtkFloat     = 5, ///< RTK with floating integers
    Estimated    = 6, ///< Dead reckoning
    Manual       = 7, ///< Manual input
    Simulator    = 8, ///< Simulator
};

/**
 * @brief The fix type reported in GSA (field 2).
 */
enum class FixType : uint8_t
{
    Unknown = 0, ///< No GSA seen yet
    None    = 1, ///< Fix not available
    Fix2D   = 2, ///< 2D fix
    Fix3D   = 3, ///< 3D fix
};

/**
 * @brief A UTC date and time as the receiver reports it.
 * @note Before the receiver has satellite time it reports its own clock (a
 * SkyTraq SUP500F starts from 28 June 2006), so these fields alone don't say
 * whether the time is real. See GnssFix::utc_trusted.
 */
struct UtcDateTime
{
    uint16_t year;        ///< Four digits; RMC's two-digit year is taken as 20yy
    uint8_t  month;       ///< 1 to 12
    uint8_t  day;         ///< 1 to 31
    uint8_t  hour;        ///< 0 to 23
    uint8_t  minute;      ///< 0 to 59
    uint8_t  second;      ///< 0 to 60 (60 only during a leap second)
    uint16_t millisecond; ///< 0 to 999
};

/**
 * @brief Everything the receiver reported for one epoch (one position
 * solution), assembled from its GGA, RMC and GSA sentences.
 * @note Trivially copyable, so it can be passed through a queue by value.
 * @note Fields the receiver left empty are zero. Check has_position before
 * using the position, speed or course, and has_date before using the date.
 */
struct GnssFix
{
    double      latitude_deg;    ///< Degrees, positive north
    double      longitude_deg;   ///< Degrees, positive east
    float       altitude_m;      ///< Metres above mean sea level (GGA)
    float       course_deg;      ///< Course over ground, degrees true (RMC)
    float       hdop;            ///< Horizontal dilution of precision (GGA)
    float       speed_mps;       ///< Speed over ground, metres per second (RMC)
    int64_t     received_us;     ///< The caller's time stamp for the epoch's first sentence, in microseconds
    UtcDateTime utc;             ///< The epoch's UTC date and time
    FixQuality  quality;         ///< GGA fix quality
    FixType     type;            ///< GSA fix type: the latest GSA, which may belong to the previous epoch
    uint8_t     satellites_used; ///< Satellites used in the solution (GGA)
    bool        has_date;        ///< utc's date fields are set (RMC had a date)
    bool        has_position;    ///< RMC reported a valid position (status 'A')
    bool        utc_trusted;     ///< UTC is known to be correct to the second; the parser always leaves it false (UTC can be a second fast after a cold start: see DESIGN.md, *Findings*)
};

static_assert( std::is_trivially_copyable_v<GnssFix>, "GnssFix is passed through queues by value" );

} // namespace esp32gnss
