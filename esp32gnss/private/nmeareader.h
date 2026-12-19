/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "nmeasentence.h"

namespace esp32gnss
{

/**
 * @brief Turns a receiver's byte stream into checked NMEA sentences.
 *
 * Feed it every byte the receiver sends, in order, with push(). A sentence
 * starts at '$' and ends with '*' and two hex digits, the XOR of the characters
 * between them; push() returns true when such a sentence is complete and its
 * checksum matches. Bytes outside sentences (line endings, a receiver's binary
 * replies) are skipped without counting as errors.
 *
 * Sentences without a checksum, which NMEA allows but receivers don't send in
 * practice, are counted as malformed and dropped.
 *
 * @note Not thread-safe: use one reader per byte stream, from one task.
 */
class NmeaReader
{
  public:
    /**
     * @brief What has been read so far.
     */
    struct Counters
    {
        uint32_t checksum_errors; ///< Complete sentences whose checksum didn't match
        uint32_t malformed;       ///< Sentences cut short by a new '$', ended without a checksum, or holding a non-printable character
        uint32_t overflows;       ///< Sentences longer than NmeaSentence::MaxLength, or with too many fields
        uint32_t sentences;       ///< Sentences read successfully
    };

    /**
     * @brief Get the counters.
     * @return The counts since construction or the last reset().
     */
    const Counters& counters() const;

    /**
     * @brief Discard any partial sentence, keeping the counters.
     * @note For a change of serial rate: the bytes of a sentence cut short by
     * the change are not counted as an error.
     */
    void discard_partial();

    /**
     * @brief Take the next byte from the receiver.
     * @param[in] byte The byte.
     * @return true if it completed a sentence with a matching checksum: it is
     * in sentence() until the next push() that returns true.
     */
    bool push( uint8_t byte );

    /**
     * @brief Discard any partial sentence and zero the counters.
     */
    void reset();

    /**
     * @brief Get the last sentence read.
     * @return The sentence from the last push() that returned true; empty before then.
     */
    const NmeaSentence& sentence() const;

  private:
    enum class State : uint8_t
    {
        Idle,      // between sentences
        Body,      // after '$'
        Checksum1, // after '*'
        Checksum2, // after the first checksum digit
    };

    char         _buffer[NmeaSentence::MaxLength] = {};
    Counters     _counters                        = {};
    uint8_t      _expected                        = 0;
    NmeaSentence _sentence;
    State        _state = State::Idle;
    uint8_t      _sum   = 0;
    size_t       _used  = 0;
};

} // namespace esp32gnss
