/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "nmeasentence.h"

namespace esp32gnss
{

namespace
{

// Powers of ten up to 10^18, for parse_decimal
constexpr double PowersOfTen[] = { 1e0, 1e1, 1e2, 1e3, 1e4, 1e5, 1e6, 1e7, 1e8, 1e9, 1e10, 1e11, 1e12, 1e13, 1e14, 1e15, 1e16, 1e17, 1e18 };

constexpr size_t MaxDecimalDigits = 18;

bool is_digit( char c )
{
    return c >= '0' && c <= '9';
}

// Parses exactly value.size() digits; value must not be empty
bool parse_digits( std::string_view value, uint32_t& number )
{
    if ( value.empty() || value.size() > 9 )
        return false;

    uint32_t result = 0;

    for ( char c : value )
    {
        if ( !is_digit( c ) )
            return false;

        result = result * 10 + static_cast<uint32_t>( c - '0' );
    }

    number = result;
    return true;
}

} // namespace

bool NmeaSentence::assign( std::string_view body )
{
    _length      = 0;
    _field_count = 0;

    if ( body.empty() || body.size() > MaxLength )
        return false;

    uint8_t count = 0;
    uint8_t starts[MaxFields + 1];

    starts[count++] = 0;

    for ( size_t i = 0; i < body.size(); ++i )
    {
        _text[i] = body[i];

        if ( body[i] == ',' )
        {
            if ( count == MaxFields )
                return false;

            starts[count++] = static_cast<uint8_t>( i + 1 );
        }
    }

    // The first field is the address: a talker of at least one character and a three-letter type
    size_t address_length = ( count > 1 ? starts[1] - 1 : body.size() );

    if ( address_length < 4 )
        return false;

    for ( uint8_t i = 0; i < count; ++i )
        _starts[i] = starts[i];

    // One past the end of the last field, as if followed by a comma
    _starts[count] = static_cast<uint8_t>( body.size() + 1 );
    _length        = static_cast<uint8_t>( body.size() );
    _field_count   = count;

    return true;
}

std::string_view NmeaSentence::field( size_t index ) const
{
    // Data field n is field n + 1 overall, after the address
    size_t overall = index + 1;

    if ( overall >= _field_count )
        return {};

    size_t start = _starts[overall];
    size_t end   = _starts[overall + 1] - 1;

    return std::string_view( _text + start, end - start );
}

size_t NmeaSentence::field_count() const
{
    return _field_count == 0 ? 0 : _field_count - 1;
}

bool NmeaSentence::is( std::string_view sentence_type ) const
{
    return type() == sentence_type;
}

std::string_view NmeaSentence::talker() const
{
    if ( _field_count == 0 )
        return {};

    size_t address_length = _starts[1] - 1;
    return std::string_view( _text, address_length - 3 );
}

std::string_view NmeaSentence::type() const
{
    if ( _field_count == 0 )
        return {};

    size_t address_length = _starts[1] - 1;
    return std::string_view( _text + address_length - 3, 3 );
}

namespace nmea
{

bool parse_coordinate( std::string_view value, std::string_view hemisphere, double& degrees )
{
    double limit = 0;
    bool   negative;

    if ( hemisphere == "N" || hemisphere == "S" )
    {
        limit    = 90;
        negative = ( hemisphere == "S" );
    }
    else if ( hemisphere == "E" || hemisphere == "W" )
    {
        limit    = 180;
        negative = ( hemisphere == "W" );
    }
    else
    {
        return false;
    }

    // Degrees, then two digits of whole minutes, then an optional fraction of a minute
    size_t point          = value.find( '.' );
    size_t integer_length = ( point == std::string_view::npos ? value.size() : point );

    if ( integer_length < 3 || ( value.size() > 0 && ( value[0] == '-' || value[0] == '+' ) ) )
        return false;

    uint32_t whole;
    if ( !parse_digits( value.substr( 0, integer_length ), whole ) )
        return false;

    double fraction = 0;

    if ( point != std::string_view::npos )
    {
        std::string_view digits = value.substr( point + 1 );

        if ( digits.empty() || digits.size() > MaxDecimalDigits )
            return false;

        uint64_t mantissa = 0;

        for ( char c : digits )
        {
            if ( !is_digit( c ) )
                return false;

            mantissa = mantissa * 10 + static_cast<uint64_t>( c - '0' );
        }

        fraction = static_cast<double>( mantissa ) / PowersOfTen[digits.size()];
    }

    uint32_t whole_degrees = whole / 100;
    double   minutes       = static_cast<double>( whole % 100 ) + fraction;

    if ( minutes >= 60 )
        return false;

    double result = static_cast<double>( whole_degrees ) + minutes / 60;

    if ( result > limit )
        return false;

    degrees = negative ? -result : result;
    return true;
}

bool parse_date( std::string_view value, UtcDateTime& date )
{
    uint32_t day, month, year;

    if ( value.size() != 6 || !parse_digits( value.substr( 0, 2 ), day ) || !parse_digits( value.substr( 2, 2 ), month ) ||
         !parse_digits( value.substr( 4, 2 ), year ) )
        return false;

    if ( day < 1 || day > 31 || month < 1 || month > 12 )
        return false;

    date.year  = static_cast<uint16_t>( 2000 + year );
    date.month = static_cast<uint8_t>( month );
    date.day   = static_cast<uint8_t>( day );
    return true;
}

bool parse_decimal( std::string_view value, double& number )
{
    bool negative = false;

    if ( !value.empty() && ( value[0] == '-' || value[0] == '+' ) )
    {
        negative = ( value[0] == '-' );
        value.remove_prefix( 1 );
    }

    uint64_t mantissa        = 0;
    size_t   digits          = 0;
    size_t   fraction_digits = 0;
    bool     point           = false;

    for ( char c : value )
    {
        if ( c == '.' )
        {
            if ( point )
                return false;

            point = true;
            continue;
        }

        if ( !is_digit( c ) || ++digits > MaxDecimalDigits )
            return false;

        mantissa = mantissa * 10 + static_cast<uint64_t>( c - '0' );

        if ( point )
            ++fraction_digits;
    }

    if ( digits == 0 )
        return false;

    double result = static_cast<double>( mantissa ) / PowersOfTen[fraction_digits];
    number        = negative ? -result : result;
    return true;
}

bool parse_time( std::string_view value, UtcDateTime& time )
{
    uint32_t hour, minute, second;

    if ( value.size() < 6 || !parse_digits( value.substr( 0, 2 ), hour ) || !parse_digits( value.substr( 2, 2 ), minute ) ||
         !parse_digits( value.substr( 4, 2 ), second ) )
        return false;

    if ( hour > 23 || minute > 59 || second > 60 )
        return false;

    uint32_t millisecond = 0;

    if ( value.size() > 6 )
    {
        // A fraction of a second: keep up to three digits (milliseconds), ignore the rest
        std::string_view fraction = value.substr( 7 );

        if ( value[6] != '.' || fraction.empty() || fraction.size() > 9 )
            return false;

        uint32_t scale = 100;

        for ( char c : fraction )
        {
            if ( !is_digit( c ) )
                return false;

            millisecond += static_cast<uint32_t>( c - '0' ) * scale;
            scale /= 10;
        }
    }

    time.hour        = static_cast<uint8_t>( hour );
    time.minute      = static_cast<uint8_t>( minute );
    time.second      = static_cast<uint8_t>( second );
    time.millisecond = static_cast<uint16_t>( millisecond );
    return true;
}

bool parse_unsigned( std::string_view value, uint32_t& number )
{
    if ( value.empty() || value.size() > 10 )
        return false;

    uint64_t result = 0;

    for ( char c : value )
    {
        if ( !is_digit( c ) )
            return false;

        result = result * 10 + static_cast<uint64_t>( c - '0' );
    }

    if ( result > UINT32_MAX )
        return false;

    number = static_cast<uint32_t>( result );
    return true;
}

} // namespace nmea

} // namespace esp32gnss
