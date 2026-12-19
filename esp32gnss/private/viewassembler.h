/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <bitset>
#include <cstdint>

#include "esp32gnss/satelliteview.h"
#include "nmeasentence.h"

namespace esp32gnss
{

/**
 * @brief Combines GSV sequences into a SatelliteView.
 *
 * Pass every sentence to add(). GSV sentences are collected sequence by
 * sequence ("1 of n" to "n of n", one sequence per talker); GSA sentences
 * record the satellites used and the DOP values. The view is complete, and
 * add() returns true once with view() holding it, at the first sentence
 * after the GSV sentences that isn't a GSV, or at a sequence starting for a
 * talker the view already has (a receiver sending only GSV).
 *
 * A sequence with a part missing, out of order or interrupted by another
 * sentence is dropped and counted (incomplete_sequences()); the view keeps
 * the complete sequences of the same epoch. Its remaining parts, up to the
 * next "1 of n", are skipped without being counted again; so are the parts
 * before the first "1 of n" after start-up (counted once).
 *
 * @note Consecutive GSA sentences (one per constellation) add to one set of
 * used satellites; a GSA after any other sentence starts a new set.
 * @note Not thread-safe: use one assembler per receiver, from one task.
 */
class ViewAssembler
{
  public:
    /**
     * @brief Take a sentence.
     * @param[in] sentence A sentence from NmeaReader.
     * @param[in] received_us The caller's time stamp for the sentence, in
     * microseconds. The view's first GSV sentence sets SatelliteView::received_us.
     * @return true if a view was completed: view() holds it until the next
     * add() that returns true.
     * @note The sentence that completes a view isn't part of it; it is
     * processed after the view is completed (a GSV starts the next view, a
     * GSA updates the used set for the next view).
     */
    bool add( const NmeaSentence& sentence, int64_t received_us );

    /**
     * @brief Get the number of GSV sequences dropped because a part was
     * missing, out of order or interrupted.
     * @return The count since construction or the last reset().
     */
    uint32_t incomplete_sequences() const;

    /**
     * @brief Forget the view being collected, the used set, the DOP values
     * and the counter.
     */
    void reset();

    /**
     * @brief Get the last completed view.
     * @return The view from the last add() that returned true; all zero before then.
     */
    const SatelliteView& view() const;

  private:
    /** @brief The most talkers (constellations) one view combines. */
    static constexpr size_t MaxTalkers = 8;

    /**
     * @brief Drop the sequence being collected, keeping the view's complete sequences.
     * @note Counts it in incomplete_sequences().
     */
    void abandon_sequence();

    /**
     * @brief Record a GSA's used satellites and DOP values.
     * @param[in] sentence A GSA sentence.
     */
    void add_gsa( const NmeaSentence& sentence );

    /**
     * @brief Add a GSV sentence to the sequence being collected.
     * @param[in] sentence A GSV sentence.
     * @param[in] received_us The sentence's time stamp.
     * @return true if a view was completed before this sentence was taken (its
     * talker was already in the view).
     */
    bool add_gsv( const NmeaSentence& sentence, int64_t received_us );

    /**
     * @brief Complete the view: set the used flags and DOP values, copy it to
     * view() and start an empty one.
     */
    void complete_view();

    /**
     * @brief Check whether the view already has a complete sequence from a talker.
     * @param[in] talker Its talker code, from talker_code().
     * @return true if it has.
     */
    bool has_talker( uint16_t talker ) const;

    /**
     * @brief Get a sentence's talker as a number, for comparison.
     * @param[in] sentence The sentence.
     * @return Its talker's first two characters.
     */
    static uint16_t talker_code( const NmeaSentence& sentence );

    float            _hdop                 = 0;
    uint32_t         _incomplete_sequences = 0;
    bool             _in_sequence          = false;
    bool             _last_was_gsa         = false;
    SatelliteView    _pending              = {};
    float            _pdop                 = 0;
    uint8_t          _sequence_first       = 0; // _pending.satellite_count when the sequence started
    uint8_t          _sequence_in_view     = 0;
    uint8_t          _sequence_next        = 0; // the part number expected next
    uint16_t         _sequence_talker      = 0;
    uint8_t          _sequence_total       = 0;
    bool             _skipping             = false; // dropping the rest of a sequence already counted
    uint8_t          _talker_count         = 0;
    uint16_t         _talkers[MaxTalkers]  = {}; // talkers with a complete sequence in _pending
    std::bitset<256> _used                 = {};
    SatelliteView    _view                 = {};
    float            _vdop                 = 0;
};

} // namespace esp32gnss
