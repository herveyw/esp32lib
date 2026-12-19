/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "receiverstream.h"

namespace esp32gnss
{

bool ReceiverStream::Port::set_baud_rate( uint32_t baud_rate )
{
    reader->discard_partial();
    return target->set_baud_rate( baud_rate );
}

bool ReceiverStream::Port::write( const uint8_t* data, size_t length )
{
    return target->write( data, length );
}

ReceiverStream::ReceiverStream()
{
    _port.reader = &_reader;
}

void ReceiverStream::add_counters( bool searching )
{
    const NmeaReader::Counters& counters   = _reader.counters();
    uint32_t                    epochs     = _fixes.incomplete_epochs();
    uint32_t                    sequences  = _views.incomplete_sequences();
    uint32_t                    checksum   = counters.checksum_errors - _last_reader.checksum_errors;
    uint32_t                    malformed  = counters.malformed - _last_reader.malformed;
    uint32_t                    overflows  = counters.overflows - _last_reader.overflows;
    uint32_t                    incomplete = epochs - _last_epochs;
    uint32_t                    dropped    = sequences - _last_sequences;

    if ( searching )
    {
        _statistics.search_errors += checksum + malformed + overflows + incomplete + dropped;
    }
    else
    {
        _statistics.checksum_errors += checksum;
        _statistics.malformed += malformed;
        _statistics.overflows += overflows;
        _statistics.incomplete_epochs += incomplete;
        _statistics.incomplete_sequences += dropped;
    }

    _statistics.sentences += counters.sentences - _last_reader.sentences;
    _last_reader    = counters;
    _last_epochs    = epochs;
    _last_sequences = sequences;
}

void ReceiverStream::begin( ReceiverPort* port, ReceiverSetup* setup, uint32_t baud_rate, int64_t now_us )
{
    _reader.reset();
    _fixes.reset();
    _views.reset();
    _statistics     = {};
    _last_reader    = {};
    _last_epochs    = 0;
    _last_sequences = 0;
    _sentence_us    = 0;
    _baud_rate      = baud_rate;
    _setup          = setup;
    _port.target    = port;

    if ( _setup != nullptr )
        _setup->begin( _port, baud_rate, now_us );
}

void ReceiverStream::idle( int64_t now_us )
{
    if ( _setup != nullptr )
        _setup->tick( now_us );
}

void ReceiverStream::process( const uint8_t* data, size_t length, int64_t now_us, Output& output )
{
    bool     searching = _setup != nullptr && _setup->status().searching;
    uint32_t dropped   = 0;

    for ( size_t i = 0; i < length; ++i )
    {
        uint8_t byte = data[i];

        if ( _setup != nullptr )
            _setup->receive( byte, now_us );

        if ( byte == '$' )
            _sentence_us = now_us;

        if ( !_reader.push( byte ) )
            continue;

        const NmeaSentence& sentence = _reader.sentence();

        if ( _setup != nullptr )
            _setup->sentence( sentence.type(), now_us );

        if ( _fixes.add( sentence, _sentence_us ) && !output.fix( _fixes.fix() ) )
            ++dropped;

        if ( _views.add( sentence, _sentence_us ) && !output.view( _views.view() ) )
            ++dropped;
    }

    _statistics.last_byte_us = now_us;
    _statistics.bytes += static_cast<uint32_t>( length );
    _statistics.dropped_events += dropped;
    add_counters( searching );

    if ( _setup != nullptr )
        _setup->tick( now_us );
}

const GnssStatistics& ReceiverStream::statistics() const
{
    return _statistics;
}

ReceiverStatus ReceiverStream::status() const
{
    if ( _setup != nullptr )
        return _setup->status();

    ReceiverStatus status = {};
    status.baud_rate      = _baud_rate;
    status.state          = ReceiverState::None;
    return status;
}

} // namespace esp32gnss
