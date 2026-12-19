/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace esp32gnss
{

/**
 * @brief One satellite in view, from a GSV sentence.
 * @note A receiver without an almanac yet (after a cold start) reports
 * elevation and azimuth 0 for every satellite: position_known is then false
 * and only the signal strength means anything.
 */
struct Satellite
{
    uint16_t azimuth_deg;    ///< Degrees true, 0 to 359; 0 when position_known is false
    uint8_t  elevation_deg;  ///< Degrees above the horizon, 0 to 90; 0 when position_known is false
    uint8_t  prn;            ///< The satellite's number as the receiver reports it (GPS 1 to 32, SBAS 33 to 64 or 120 to 158, GLONASS 65 to 96)
    uint8_t  snr_dbhz;       ///< Signal to noise ratio, dB-Hz; 0 when not tracked
    bool     position_known; ///< The receiver reported an elevation and azimuth, not both 0
    bool     tracked;        ///< The receiver reported a signal strength above 0 (the satellite is being received)
    bool     used;           ///< The satellite's number is in the latest GSA: it is used in the solution
};

/**
 * @brief The satellites a receiver has in view, from one complete set of GSV
 * sentences, with the dilution of precision from its latest GSA.
 *
 * A receiver lists the satellites in view over several GSV sentences ("1 of
 * 3", "2 of 3", ...), one sequence per constellation (talker). A view holds
 * every complete sequence of one epoch, at most MaxSatellites of them.
 *
 * @note Trivially copyable, so it can be passed through a queue by value.
 * @note used and the DOP values come from the latest GSA, which a receiver
 * may send in the epoch before. They match the fix's satellites_used to
 * within a satellite or two; use GnssFix::satellites_used for the count.
 * @note used is matched by satellite number. With several constellations, a
 * receiver that numbers them from 1 each (NMEA 4.10 and later) can make a
 * satellite look used when only another constellation's satellite with the
 * same number is.
 */
struct SatelliteView
{
    /** @brief The most satellites listed; others are counted in satellites_in_view only. */
    static constexpr size_t MaxSatellites = 16;

    int64_t   received_us;               ///< The caller's time stamp for the view's first GSV sentence, in microseconds
    float     hdop;                      ///< Horizontal dilution of precision (latest GSA); 0 when unknown
    float     pdop;                      ///< Position dilution of precision (latest GSA); 0 when unknown
    float     vdop;                      ///< Vertical dilution of precision (latest GSA); 0 when unknown
    Satellite satellites[MaxSatellites]; ///< The first satellite_count entries are set; the rest are 0
    uint8_t   satellite_count;           ///< Entries set in satellites, 0 to MaxSatellites
    uint8_t   satellites_in_view;        ///< The receiver's total, over every constellation; may exceed MaxSatellites
};

static_assert( std::is_trivially_copyable_v<SatelliteView>, "SatelliteView is passed through queues by value" );

} // namespace esp32gnss
