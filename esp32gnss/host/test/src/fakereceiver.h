/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <set>
#include <string>
#include <vector>

#include "esp32gnss/receiversetup.h"
#include "esp32gnss/skytraqsetup.h"

#include "receiverstream.h"
#include "skytraqmessage.h"
#include "skytraqreader.h"

#include "sentences.h"

//
// A simulated SkyTraq receiver on a serial link, for the setup's tests. The receiver keeps its own serial rate,
// update rate and sentence intervals, answers requests after a delay (behind whatever output is queued, as the
// SUP500F does), and drops sentences when its output exceeds the link. Bytes sent at a rate the other side isn't
// at arrive garbled.
//

namespace fake
{

using esp32gnss::ReceiverStatus;
using esp32gnss::SkyTraqMessage;

// The receiver
class Receiver
{
  public:
    // Behaviour
    bool               ack_at_new_rate = false; // switch serial rate before acknowledging 0x05, not after
    std::set<uint8_t>  ack_only;                // requests acknowledged but not applied
    uint32_t           firmware = 0x00020200;   // kernel 2.2.0
    bool               hears    = true;         // false: the ESP32's TX wire is dead
    std::set<uint8_t>  ignore;                  // requests not answered at all
    int                lose_next = 0;           // requests lost on the wire
    bool               powered   = true;
    std::set<uint8_t>  refuse; // requests NACKed
    int64_t            reply_delay_us = 10'000;
    size_t             tx_capacity    = 4096; // bytes of output queued before sentences are dropped
    std::set<uint32_t> unreadable;            // serial rates at which its output is garbled

    // Settings, in SRAM: the factory defaults
    uint32_t                      baud      = 9600;
    SkyTraqMessage::NmeaIntervals intervals = { 1, 1, 1, 1, 1, 1, 1 };
    uint8_t                       rate_hz   = 1;

    // What happened
    std::vector<uint8_t> heard; // the IDs of the requests it took

    // Its output, waiting for the link
    std::deque<uint8_t> tx;

    void power_cycle()
    {
        baud      = 9600;
        intervals = { 1, 1, 1, 1, 1, 1, 1 };
        rate_hz   = 1;
        tx.clear();
        _replies.clear();
        _switch_after = 0;
        _epoch        = 0;
    }

    // Generate output and replies up to now
    void advance( int64_t now_us )
    {
        if ( !powered )
            return;

        while ( !_replies.empty() && _replies.front().due_us <= now_us )
        {
            const Reply& reply = _replies.front();

            tx.insert( tx.end(), reply.bytes.begin(), reply.bytes.end() );

            if ( reply.switch_to != 0 )
            {
                _switch_to    = reply.switch_to;
                _switch_after = tx.size();
            }

            _replies.pop_front();
        }

        int64_t period = 1'000'000 / rate_hz;

        if ( _next_epoch_us == 0 || _next_epoch_us > now_us + period )
            _next_epoch_us = now_us;

        while ( _next_epoch_us <= now_us )
        {
            emit_epoch( _next_epoch_us );
            _next_epoch_us += period;
        }
    }

    // A byte leaves on the wire; returns false if it was the last before a serial rate switch
    void sent_one()
    {
        if ( _switch_after == 0 )
            return;

        if ( --_switch_after == 0 )
            baud = _switch_to;
    }

    // Take bytes from the ESP32, at the receiver's own rate
    void hear( const uint8_t* data, size_t length, int64_t now_us )
    {
        for ( size_t i = 0; i < length; ++i )
        {
            if ( _reader.push( data[i] ) )
                take( _reader.payload(), _reader.length(), now_us );
        }
    }

  private:
    struct Reply
    {
        std::vector<uint8_t> bytes;
        int64_t              due_us    = 0;
        uint32_t             switch_to = 0; // switch to this serial rate once the reply is sent
    };

    std::deque<Reply>        _replies;
    esp32gnss::SkyTraqReader _reader;
    uint32_t                 _epoch         = 0;
    int64_t                  _next_epoch_us = 0;
    size_t                   _switch_after  = 0; // bytes still to send before switching
    uint32_t                 _switch_to     = 0;

    static std::string time_of( int64_t at_us )
    {
        int64_t ms = at_us / 1000;
        int     s  = static_cast<int>( ( ms / 1000 ) % 86400 );
        char    text[16];

        std::snprintf( text, sizeof( text ), "%02d%02d%02d.%03d", 12 + s / 3600 % 12, s / 60 % 60, s % 60, static_cast<int>( ms % 1000 ) );
        return text;
    }

    void queue( const std::string& sentence )
    {
        // A full output buffer drops whole sentences, as the SUP500F does
        if ( tx.size() + sentence.size() > tx_capacity )
            return;

        tx.insert( tx.end(), sentence.begin(), sentence.end() );
    }

    void emit_epoch( int64_t at_us )
    {
        std::string t     = time_of( at_us );
        bool        whole = _epoch % rate_hz == 0;
        auto        due   = [this]( uint8_t interval )
        {
            return interval != 0 && _epoch % interval == 0;
        };

        if ( due( intervals.gga ) )
            queue( sentences::with_checksum( "GPGGA," + t + ",4807.0380,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,," ) );

        if ( due( intervals.gll ) )
            queue( sentences::with_checksum( "GPGLL,4807.0380,N,01131.0000,E," + t + ",A,A" ) );

        if ( whole && intervals.gsa != 0 )
            queue( sentences::with_checksum( "GPGSA,A,3,04,05,09,12,,,,,,,,,2.5,1.3,2.1" ) );

        if ( whole && intervals.gsv != 0 )
        {
            queue( sentences::with_checksum( "GPGSV,3,1,12,04,40,083,46,05,17,308,41,09,07,344,39,12,77,168,47" ) );
            queue( sentences::with_checksum( "GPGSV,3,2,12,14,40,083,46,15,17,308,41,17,07,344,39,20,77,168,47" ) );
            queue( sentences::with_checksum( "GPGSV,3,3,12,22,40,083,46,24,17,308,41,25,07,344,39,28,77,168,47" ) );
        }

        if ( due( intervals.rmc ) )
            queue( sentences::with_checksum( "GPRMC," + t + ",A,4807.0380,N,01131.0000,E,022.4,084.4,071226,,,A" ) );

        if ( due( intervals.vtg ) )
            queue( sentences::with_checksum( "GPVTG,084.4,T,,M,022.4,N,041.5,K,A" ) );

        if ( due( intervals.zda ) )
            queue( sentences::with_checksum( "GPZDA," + t + ",07,12,2026,00,00" ) );

        ++_epoch;
    }

    void reply( std::vector<uint8_t> payload, int64_t now_us, uint32_t switch_to = 0 )
    {
        SkyTraqMessage message = SkyTraqMessage::frame( payload.data(), payload.size() );
        Reply          r;

        r.bytes.assign( message.data(), message.data() + message.size() );
        r.due_us    = now_us + reply_delay_us;
        r.switch_to = switch_to;
        _replies.push_back( r );
    }

    void take( const uint8_t* p, size_t length, int64_t now_us )
    {
        if ( lose_next > 0 )
        {
            --lose_next;
            return;
        }

        uint8_t id = p[0];

        if ( ignore.count( id ) != 0 )
            return;

        heard.push_back( id );

        if ( refuse.count( id ) != 0 )
        {
            reply( { SkyTraqMessage::Nack, id }, now_us );
            return;
        }

        bool apply = ack_only.count( id ) == 0;

        switch ( id )
        {
            case SkyTraqMessage::QuerySoftwareVersion:
            {
                reply( { SkyTraqMessage::Ack, id }, now_us );
                reply( { SkyTraqMessage::SoftwareVersion, 1, static_cast<uint8_t>( firmware >> 24 ), static_cast<uint8_t>( firmware >> 16 ), static_cast<uint8_t>( firmware >> 8 ), static_cast<uint8_t>( firmware ), 0, 1, 7, 27, 0, 15, 5, 12 }, now_us );
                return;
            }

            case SkyTraqMessage::ConfigureSerialPort:
            {
                static constexpr uint32_t Rates[] = { 4800, 9600, 19200, 38400, 57600, 115200 };

                if ( length < 4 || p[2] > 5 )
                {
                    reply( { SkyTraqMessage::Nack, id }, now_us );
                    return;
                }

                if ( apply && ack_at_new_rate )
                {
                    baud = Rates[p[2]];
                    reply( { SkyTraqMessage::Ack, id }, now_us );
                    return;
                }

                reply( { SkyTraqMessage::Ack, id }, now_us, apply ? Rates[p[2]] : 0 );
                return;
            }

            case SkyTraqMessage::ConfigureNmea:
            {
                reply( { SkyTraqMessage::Ack, id }, now_us );

                if ( apply && length >= 9 )
                    intervals = { p[1], p[2], p[3], p[4], p[5], p[6], p[7] };

                return;
            }

            case SkyTraqMessage::ConfigureUpdateRate:
            {
                static const std::set<uint8_t> Rates = { 1, 2, 4, 5, 8, 10, 20, 25, 50 };

                if ( length < 3 || Rates.count( p[1] ) == 0 )
                {
                    reply( { SkyTraqMessage::Nack, id }, now_us );
                    return;
                }

                reply( { SkyTraqMessage::Ack, id }, now_us );

                if ( apply )
                {
                    rate_hz = p[1];
                    _epoch  = 0;
                }

                return;
            }

            case SkyTraqMessage::QueryUpdateRate:
            {
                reply( { SkyTraqMessage::Ack, id }, now_us );
                reply( { SkyTraqMessage::UpdateRate, rate_hz }, now_us );
                return;
            }

            default:
            {
                reply( { SkyTraqMessage::Nack, id }, now_us );
                return;
            }
        }
    }
};

// The ESP32's side of the serial link: the port the setup uses
class Link : public esp32gnss::ReceiverPort
{
  public:
    explicit Link( Receiver& receiver )
        : _receiver( receiver )
    {
    }

    uint32_t             baud = 9600;
    std::vector<uint8_t> inbox; // bytes received, not yet read
    int                  rate_changes = 0;
    std::vector<uint8_t> written;    // the IDs of the requests written
    int64_t              now_us = 0; // kept by the harness

    bool set_baud_rate( uint32_t baud_rate ) override
    {
        baud = baud_rate;
        inbox.clear();
        ++rate_changes;
        return true;
    }

    bool write( const uint8_t* data, size_t length ) override
    {
        if ( length > 4 )
            written.push_back( data[4] );

        if ( _receiver.powered && _receiver.hears && baud == _receiver.baud )
            _receiver.hear( data, length, now_us );

        return true;
    }

    // Move what the receiver sends in dt_us onto the wire
    void transfer( int64_t dt_us )
    {
        if ( !_receiver.powered )
            return;

        _credit += static_cast<double>( _receiver.baud ) / 10.0 * static_cast<double>( dt_us ) / 1e6;

        while ( _credit >= 1.0 && !_receiver.tx.empty() )
        {
            uint8_t byte = _receiver.tx.front();
            bool    good = baud == _receiver.baud && _receiver.unreadable.count( _receiver.baud ) == 0;

            _receiver.tx.pop_front();
            inbox.push_back( good ? byte : garble( byte ) );
            _receiver.sent_one();
            _credit -= 1.0;
        }

        if ( _receiver.tx.empty() )
            _credit = 0.0;
    }

  private:
    Receiver& _receiver;
    double    _credit  = 0.0;
    uint32_t  _garbled = 0;

    // A byte read at the wrong rate: never valid NMEA or a frame start, but with a '$' now and then
    uint8_t garble( uint8_t byte )
    {
        if ( ++_garbled % 40 == 0 )
            return '$';

        uint8_t out = static_cast<uint8_t>( ( byte ^ 0x5A ) | 0x80 );

        return out == 0xA0 ? 0xA2 : out;
    }
};

// Runs a setup and a stream against the simulated receiver, reading as Gnss does
class Harness : public esp32gnss::ReceiverStream::Output
{
  public:
    explicit Harness( const esp32gnss::SkyTraqSetup::Configuration& configuration = esp32gnss::SkyTraqSetup::Configuration() )
        : setup( configuration )
    {
    }

    Receiver                  receiver;
    Link                      link{ receiver };
    esp32gnss::SkyTraqSetup   setup;
    esp32gnss::ReceiverStream stream;
    std::vector<int64_t>      fixes;       // when each fix arrived
    std::vector<int>          configuring; // seconds at which Configuring was entered
    int64_t                   now_us = 0;

    bool fix( const esp32gnss::GnssFix& ) override
    {
        fixes.push_back( now_us );
        return true;
    }

    bool view( const esp32gnss::SatelliteView& ) override
    {
        return true;
    }

    void begin( uint32_t port_baud = 9600 )
    {
        link.baud = port_baud;
        stream.begin( &link, &setup, port_baud, now_us );
    }

    ReceiverStatus status() const
    {
        return setup.status();
    }

    // Run for a while, in 10 ms steps: a read whenever bytes arrived, and an idle read every 100 ms otherwise
    void run( int64_t duration_us )
    {
        run_until( []
                   {
                       return false;
                   },
                   duration_us );
    }

    // Run until a condition holds; returns false if it didn't within the time
    bool run_until( const std::function<bool()>& condition, int64_t limit_us )
    {
        int64_t end = now_us + limit_us;

        while ( now_us < end )
        {
            now_us += 10'000;
            link.now_us = now_us;
            receiver.advance( now_us );
            link.transfer( 10'000 );

            esp32gnss::ReceiverState before = setup.status().state;

            if ( !link.inbox.empty() )
            {
                std::vector<uint8_t> bytes;

                bytes.swap( link.inbox );
                stream.process( bytes.data(), bytes.size(), now_us, *this );
                _last_read_us = now_us;
            }
            else if ( now_us - _last_read_us >= 100'000 )
            {
                stream.idle( now_us );
                _last_read_us = now_us;
            }

            if ( setup.status().state == esp32gnss::ReceiverState::Configuring && before != esp32gnss::ReceiverState::Configuring )
                configuring.push_back( static_cast<int>( now_us / 1'000'000 ) );

            if ( condition() )
                return true;
        }

        return false;
    }

    // Fixes that arrived in the last duration_us
    size_t fixes_since( int64_t duration_us ) const
    {
        size_t count = 0;

        for ( int64_t at : fixes )
        {
            if ( at > now_us - duration_us )
                ++count;
        }

        return count;
    }

  private:
    int64_t _last_read_us = 0;
};

} // namespace fake
