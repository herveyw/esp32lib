/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "esp32gnss/gnssfix.h"

namespace esp32gnss
{

/**
 * @brief One NMEA 0183 sentence, split into fields.
 *
 * Holds a copy of the sentence's text between '$' and '*' (its address and
 * data fields, without the checksum), so it stays valid after the bytes it was
 * read from are reused. NmeaReader produces these from a byte stream after
 * checking the checksum.
 *
 * The address is the first field (for example "GPGGA"): talker() is all but
 * its last three characters ("GP"), and type() is those three ("GGA"). The
 * data fields after it are numbered from 0, so for GGA field( 0 ) is the time.
 */
class NmeaSentence
{
  public:
    /** @brief The most characters held between '$' and '*'; NMEA allows 79. */
    static constexpr size_t MaxLength = 96;

    /** @brief The most fields, the address included. */
    static constexpr size_t MaxFields = 32;

    /**
     * @brief Set the sentence from its text between '$' and '*'.
     * @param[in] body The address and data fields, comma separated, without
     * '$', the checksum or the line ending; for example "GPGGA,115949.000,...".
     * @return true if it was taken; false if it is empty, longer than
     * MaxLength, has more than MaxFields fields, or its address is shorter
     * than four characters. The sentence is then empty.
     */
    bool assign( std::string_view body );

    /**
     * @brief Get a data field.
     * @param[in] index The data field's number, from 0 (the field after the address).
     * @return The field's text, which may be empty; empty if there is no such field.
     */
    std::string_view field( size_t index ) const;

    /**
     * @brief Get the number of data fields.
     * @return The number of fields after the address.
     */
    size_t field_count() const;

    /**
     * @brief Check the sentence's type.
     * @param[in] sentence_type Three letters, such as "GGA".
     * @return true if type() equals sentence_type, whatever the talker.
     */
    bool is( std::string_view sentence_type ) const;

    /**
     * @brief Get the talker.
     * @return The address without its last three characters, such as "GP" or "GN"; empty if the sentence is empty.
     */
    std::string_view talker() const;

    /**
     * @brief Get the sentence type.
     * @return The address's last three characters, such as "GGA"; empty if the sentence is empty.
     */
    std::string_view type() const;

  private:
    char    _text[MaxLength]       = {};
    uint8_t _length                = 0;
    uint8_t _field_count           = 0;  // fields including the address
    uint8_t _starts[MaxFields + 1] = {}; // start of each field; _starts[n] is one past the last field's end
};

/**
 * @brief Helpers that parse NMEA field values.
 *
 * Each returns false, leaving its output unchanged, when the field is empty
 * (the receiver had no value) or isn't in the expected form.
 */
namespace nmea
{

/**
 * @brief Parse a latitude or longitude.
 * @param[in] value Degrees and minutes: ddmm.mmmm for latitude, dddmm.mmmm for longitude.
 * @param[in] hemisphere "N", "S", "E" or "W".
 * @param[out] degrees Decimal degrees, negative south and west.
 * @return true if both fields are valid.
 */
bool parse_coordinate( std::string_view value, std::string_view hemisphere, double& degrees );

/**
 * @brief Parse a date.
 * @param[in] value ddmmyy, as in RMC.
 * @param[out] date Its year (20yy), month and day are set; the time fields are unchanged.
 * @return true if the field is a valid date.
 */
bool parse_date( std::string_view value, UtcDateTime& date );

/**
 * @brief Parse a decimal number.
 * @param[in] value An optional '-' or '+', digits, and an optional '.' followed by digits.
 * @param[out] number The value.
 * @return true if the field is a valid number of at most 18 digits.
 */
bool parse_decimal( std::string_view value, double& number );

/**
 * @brief Parse a time of day.
 * @param[in] value hhmmss or hhmmss.s to hhmmss.sss.
 * @param[out] time Its hour, minute, second and millisecond are set; the date fields are unchanged.
 * @return true if the field is a valid time (second 60 allowed, for a leap second).
 */
bool parse_time( std::string_view value, UtcDateTime& time );

/**
 * @brief Parse an unsigned integer.
 * @param[in] value Digits only.
 * @param[out] number The value.
 * @return true if the field is a valid number that fits in 32 bits.
 */
bool parse_unsigned( std::string_view value, uint32_t& number );

} // namespace nmea

} // namespace esp32gnss
