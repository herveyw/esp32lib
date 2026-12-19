/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>

#include "esp32gnss/gnssfix.h"
#include "nmeasentence.h"

namespace esp32gnss
{

/**
 * @brief Combines the sentences of one epoch into a GnssFix.
 *
 * A receiver reports each position solution (an epoch) in several sentences
 * carrying the same time. Pass every sentence to add(): GGA and RMC carry the
 * time and start a new epoch when it changes, and GSA (which has no time)
 * updates the fix type. When an epoch has both its GGA and its RMC, add()
 * returns true once, and fix() holds the result. The order of the sentences
 * within an epoch doesn't matter, and other sentence types are ignored.
 *
 * @note The fix type comes from the latest GSA, which a receiver may send
 * after the epoch is complete; it is then applied from the next epoch on.
 * @note Not thread-safe: use one assembler per receiver, from one task.
 */
class FixAssembler
{
  public:
    /**
     * @brief Take a sentence.
     * @param[in] sentence A sentence from NmeaReader.
     * @param[in] received_us The caller's time stamp for the sentence, in
     * microseconds (on an ESP32, esp_timer_get_time() when its first byte
     * arrived). The epoch's first time-bearing sentence sets GnssFix::received_us.
     * @return true if this sentence completed an epoch: fix() holds it until
     * the next add() that returns true.
     */
    bool add( const NmeaSentence& sentence, int64_t received_us );

    /**
     * @brief Get the last completed fix.
     * @return The fix from the last add() that returned true; all zero before then.
     */
    const GnssFix& fix() const;

    /**
     * @brief Get the number of epochs that ended without both GGA and RMC.
     * @return The count since construction or the last reset().
     */
    uint32_t incomplete_epochs() const;

    /**
     * @brief Forget the current epoch, the last fix type and the counter.
     */
    void reset();

  private:
    void add_gga( const NmeaSentence& sentence );
    void add_gsa( const NmeaSentence& sentence );
    void add_rmc( const NmeaSentence& sentence );
    bool start_epoch( const NmeaSentence& sentence, int64_t received_us );

    uint32_t _epoch_ms          = 0;
    GnssFix  _fix               = {};
    bool     _have_epoch        = false;
    bool     _have_gga          = false;
    bool     _have_rmc          = false;
    uint32_t _incomplete_epochs = 0;
    bool     _emitted           = false;
    FixType  _last_type         = FixType::Unknown;
    GnssFix  _pending           = {};
};

} // namespace esp32gnss
