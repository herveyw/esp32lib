/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "esp32gnss/skytraqsetup.h"

#include <cstring>

#include "skytraqmessage.h"
#include "skytraqreader.h"

namespace esp32gnss
{

namespace
{

// Requests: three attempts, a second apart
constexpr uint8_t Attempts = 3;

// Requests sent without expecting a reply are spaced this far apart
constexpr int64_t BlindSpacingUs = 1'000'000;

// How long each candidate serial rate is listened to while Detecting
constexpr int64_t ProbeUs = 1'200'000;

// How long Configuring stays quiet after its blind requests, for queued replies to drain
constexpr int64_t QuietUs = 20'000'000;

// How long to wait for a reply before sending a request again
constexpr int64_t ReplyTimeoutUs = 1'000'000;

// The Degraded retry, and the most often lost sentence settings start Configuring
constexpr int64_t RetryUs = 60'000'000;

// No sentence and no frame for this long means the receiver is lost
constexpr int64_t SilenceUs = 3'000'000;

// How often Running and Degraded check the update rate
constexpr int64_t SuperviseUs = 10'000'000;

// How long a new serial rate has to show it works
constexpr int64_t VerifyUs = 1'500'000;

// The serial rates tried after the wanted and the starting one, most likely first
constexpr uint32_t OtherCandidates[] = { 115200, 38400, 57600, 19200, 4800 };

// Estimated bytes a second for all seven default sentences (SUP500F): GGA,
// GLL, RMC, VTG and ZDA each epoch; GSA and three GSV each second
constexpr uint32_t AllPerEpoch  = 280;
constexpr uint32_t AllPerSecond = 250;

// Whether a serial rate can carry the configured sentences (GGA and RMC each
// epoch, GSA and GSV each second) at an update rate
bool allows( uint32_t baud_rate, uint8_t rate_hz )
{
    if ( rate_hz <= 1 )
        return baud_rate >= 4800;

    if ( rate_hz <= 2 )
        return baud_rate >= 9600;

    if ( rate_hz <= 10 )
        return baud_rate >= 38400;

    return baud_rate >= 115200;
}

// Whether a serial rate can carry all seven default sentences at an update rate
bool fits_all_sentences( uint32_t baud_rate, uint8_t rate_hz )
{
    return rate_hz * AllPerEpoch + AllPerSecond <= baud_rate / 10;
}

bool is_supported_rate( uint8_t rate_hz )
{
    static constexpr uint8_t Rates[] = { 1, 2, 4, 5, 8, 10, 20 };

    for ( uint8_t rate : Rates )
    {
        if ( rate == rate_hz )
            return true;
    }

    return false;
}

} // namespace

struct SkyTraqSetup::Machine
{
    // Each step has an entry action, run on the first tick in it, and a
    // condition that moves on
    enum class Step : uint8_t
    {
        Probe,                 // Detecting: listen at one candidate rate
        RecoverRate,           // Detecting: at the wanted rate, ask blind for 1 Hz
        RecoverBaud,           // Detecting: at the wanted rate, ask blind for the starting rate
        Version,               // Configuring 1: query the version
        VersionBlindRate,      // Configuring 1, no reply: ask blind for 1 Hz
        VersionBlindSentences, // then for the shorter sentence set, and stay quiet
        RateLower,             // Configuring 2: 1 Hz before lowering the serial rate
        RateChange,            // Configuring 2: ask for the wanted serial rate
        RateVerify,            // Configuring 2: at the wanted rate, check it works
        RevertRate,            // Configuring 2, failed: ask blind for 1 Hz
        RevertBaud,            // then for the old serial rate
        RevertVerify,          // at the old rate, check it works
        Sentences,             // Configuring 3: the sentence set
        Update,                // Configuring 4: the update rate
        UpdateQuery,           // Configuring 4: query it
        Supervise,             // Running or Degraded: wait
        SuperviseQuery,        // Running or Degraded: query the update rate
    };

    enum class Outcome : uint8_t
    {
        None,       // no request
        Pending,    // sent, no reply yet
        Accepted,   // ACKed, and answered if a response is expected
        Refused,    // NACKed
        Unanswered, // no reply after the last attempt
    };

    struct Request
    {
        uint8_t        answer[16]    = {}; // the response's payload
        size_t         answer_length = 0;
        uint8_t        attempts      = 0; // the most to send
        int64_t        deadline_us   = 0;
        SkyTraqMessage message;
        Outcome        outcome    = Outcome::None;
        uint8_t        response   = 0; // the response's message ID; 0 if an ACK is enough
        uint8_t        sent       = 0;
        int64_t        timeout_us = 0;
    };

    uint8_t        baseline                                                                 = 0; // the update rate supervision expects; 0 unknown
    size_t         candidate                                                                = 0;
    size_t         candidate_count                                                          = 0;
    uint32_t       candidates[2 + sizeof( OtherCandidates ) / sizeof( OtherCandidates[0] )] = {};
    Configuration  configuration;
    bool           entered     = false; // the step's entry action has run
    bool           foreign     = false; // a GLL, VTG or ZDA sentence arrived
    uint32_t       frames      = 0;     // valid frames since the link was reset
    uint32_t       generation  = 0;     // counts steps entered
    int64_t        heard_us    = 0;     // the last sentence or frame, or the link's reset
    uint32_t       old_baud    = 0;     // the serial rate before a change
    ReceiverPort*  port        = nullptr;
    bool           rate_failed = false; // a failed serial rate change is remembered
    SkyTraqReader  reader;
    Request        request;
    int64_t        retry_us           = 0;
    uint32_t       sentences          = 0; // valid sentences since the link was reset
    bool           sentences_accepted = false;
    bool           settings_lost      = false; // supervision has started Configuring for lost sentence settings
    int64_t        settings_lost_us   = 0;
    uint32_t       start_baud         = 0;
    ReceiverStatus status             = {};
    Step           step               = Step::Probe;
    int64_t        step_us            = 0;
    int64_t        supervise_us       = 0;
    bool           update_accepted    = false;
    bool           version_recovered  = false;

    void after_version( int64_t now_us );
    void check_request( int64_t now_us );
    void enter_configuring( int64_t now_us );
    void enter_detecting( int64_t now_us );
    void enter_supervision( ReceiverState state, int64_t now_us );
    void fail( uint8_t id );
    void finish( int64_t now_us );
    void go( Step next, int64_t now_us );
    void handle_frame();
    bool heard_enough() const;
    void reset_link( int64_t now_us );
    void run( int64_t now_us );
    void send( const SkyTraqMessage& message, uint8_t response, uint8_t attempts, int64_t timeout_us, int64_t now_us );
    void set_port( uint32_t baud_rate, int64_t now_us );
    bool silence_applies() const;
    void write( const SkyTraqMessage& message );
};

void SkyTraqSetup::Machine::after_version( int64_t now_us )
{
    if ( status.baud_rate != configuration.baud_rate && !rate_failed )
        go( configuration.baud_rate < status.baud_rate ? Step::RateLower : Step::RateChange, now_us );
    else
        go( Step::Sentences, now_us );
}

void SkyTraqSetup::Machine::check_request( int64_t now_us )
{
    if ( request.outcome != Outcome::Pending || now_us < request.deadline_us )
        return;

    if ( request.sent < request.attempts )
    {
        write( request.message );
        ++request.sent;
        request.deadline_us = now_us + request.timeout_us;
    }
    else
    {
        request.outcome = Outcome::Unanswered;
    }
}

void SkyTraqSetup::Machine::enter_configuring( int64_t now_us )
{
    status.state          = ReceiverState::Configuring;
    status.searching      = false;
    status.failed_request = 0;
    request.outcome       = Outcome::None;
    sentences_accepted    = false;
    update_accepted       = false;
    version_recovered     = false;
    reset_link( now_us );
    go( Step::Version, now_us );
}

void SkyTraqSetup::Machine::enter_detecting( int64_t now_us )
{
    status.state            = ReceiverState::Detecting;
    status.searching        = true;
    status.baud_rate        = 0;
    status.update_rate_hz   = 0;
    status.firmware_version = 0;
    baseline                = 0;
    request.outcome         = Outcome::None;

    // The wanted rate, the starting rate, then the others, without repeats
    candidate_count = 0;

    auto add = [this]( uint32_t baud_rate )
    {
        for ( size_t i = 0; i < candidate_count; ++i )
        {
            if ( candidates[i] == baud_rate )
                return;
        }

        candidates[candidate_count++] = baud_rate;
    };

    add( configuration.baud_rate );
    add( start_baud );

    for ( uint32_t baud_rate : OtherCandidates )
        add( baud_rate );

    candidate = 0;
    reset_link( now_us );
    go( Step::Probe, now_us );
}

void SkyTraqSetup::Machine::enter_supervision( ReceiverState state, int64_t now_us )
{
    status.state    = state;
    request.outcome = Outcome::None;
    foreign         = false;
    supervise_us    = now_us + SuperviseUs;

    if ( state == ReceiverState::Degraded )
        retry_us = now_us + RetryUs;

    reset_link( now_us );
    go( Step::Supervise, now_us );
}

void SkyTraqSetup::Machine::fail( uint8_t id )
{
    status.failed_request = id;
}

void SkyTraqSetup::Machine::finish( int64_t now_us )
{
    if ( status.baud_rate == configuration.baud_rate && sentences_accepted && update_accepted && status.update_rate_hz == configuration.update_rate_hz )
    {
        status.failed_request = 0;
        enter_supervision( ReceiverState::Running, now_us );
        return;
    }

    if ( status.failed_request == 0 )
        fail( status.baud_rate != configuration.baud_rate ? SkyTraqMessage::ConfigureSerialPort : SkyTraqMessage::ConfigureUpdateRate );

    enter_supervision( ReceiverState::Degraded, now_us );
}

void SkyTraqSetup::Machine::go( Step next, int64_t now_us )
{
    step    = next;
    step_us = now_us;
    entered = false;
    ++generation;
}

void SkyTraqSetup::Machine::handle_frame()
{
    if ( request.outcome != Outcome::Pending )
        return;

    const uint8_t* payload = reader.payload();
    size_t         length  = reader.length();
    uint8_t        id      = payload[0];

    if ( ( id == SkyTraqMessage::Ack || id == SkyTraqMessage::Nack ) && length >= 2 && payload[1] == request.message.id() )
    {
        if ( id == SkyTraqMessage::Nack )
            request.outcome = Outcome::Refused;
        else if ( request.response == 0 )
            request.outcome = Outcome::Accepted;

        return;
    }

    if ( request.response != 0 && id == request.response )
    {
        request.answer_length = length < sizeof( request.answer ) ? length : sizeof( request.answer );
        std::memcpy( request.answer, payload, request.answer_length );
        request.outcome = Outcome::Accepted;
    }
}

bool SkyTraqSetup::Machine::heard_enough() const
{
    return frames > 0 || sentences >= 2;
}

void SkyTraqSetup::Machine::reset_link( int64_t now_us )
{
    reader.reset();
    frames    = 0;
    sentences = 0;
    heard_us  = now_us;
}

void SkyTraqSetup::Machine::run( int64_t now_us )
{
    const bool first   = !entered;
    int64_t    elapsed = now_us - step_us;

    entered = true;

    switch ( step )
    {
        case Step::Probe:
        {
            if ( first )
            {
                set_port( candidates[candidate], now_us );
                write( SkyTraqMessage::query_software_version() );
                return;
            }

            if ( heard_enough() )
            {
                status.baud_rate = candidates[candidate];
                enter_configuring( now_us );
            }
            else if ( elapsed >= ProbeUs )
            {
                if ( ++candidate < candidate_count )
                {
                    go( Step::Probe, now_us );
                }
                else
                {
                    status.searching = false;
                    candidate        = 0;
                    go( configuration.baud_rate != start_baud ? Step::RecoverRate : Step::Probe, now_us );
                }
            }

            return;
        }

        case Step::RecoverRate:
        {
            if ( first )
            {
                set_port( configuration.baud_rate, now_us );
                write( SkyTraqMessage::configure_update_rate( 1 ) );
            }
            else if ( elapsed >= BlindSpacingUs )
            {
                go( Step::RecoverBaud, now_us );
            }

            return;
        }

        case Step::RecoverBaud:
        {
            if ( first )
            {
                uint8_t code = 0;

                if ( SkyTraqMessage::baud_code( start_baud, code ) )
                    write( SkyTraqMessage::configure_serial_port( code ) );
            }
            else if ( elapsed >= BlindSpacingUs )
            {
                go( Step::Probe, now_us );
            }

            return;
        }

        case Step::Version:
        {
            if ( first )
            {
                send( SkyTraqMessage::query_software_version(), SkyTraqMessage::SoftwareVersion, Attempts, ReplyTimeoutUs, now_us );
                return;
            }

            if ( request.outcome == Outcome::Accepted )
            {
                // Message ID, software type, then the kernel version: 00 XX YY ZZ
                if ( request.answer_length >= 6 )
                    status.firmware_version = static_cast<uint32_t>( request.answer[2] ) << 24 | static_cast<uint32_t>( request.answer[3] ) << 16 | static_cast<uint32_t>( request.answer[4] ) << 8 | request.answer[5];

                after_version( now_us );
            }
            else if ( request.outcome == Outcome::Refused )
            {
                // The receiver hears us: carry on without the version
                after_version( now_us );
            }
            else if ( request.outcome == Outcome::Unanswered )
            {
                fail( SkyTraqMessage::QuerySoftwareVersion );

                if ( version_recovered )
                {
                    enter_supervision( ReceiverState::Degraded, now_us );
                }
                else
                {
                    // Either it can't hear us, or its output exceeds the serial
                    // rate and replies queue behind it: ask blind for less output
                    version_recovered = true;
                    go( Step::VersionBlindRate, now_us );
                }
            }

            return;
        }

        case Step::VersionBlindRate:
        {
            if ( first )
            {
                write( SkyTraqMessage::configure_update_rate( 1 ) );
                status.update_rate_hz = 0;
                baseline              = 0;
            }
            else if ( elapsed >= BlindSpacingUs )
            {
                go( Step::VersionBlindSentences, now_us );
            }

            return;
        }

        case Step::VersionBlindSentences:
        {
            if ( first )
                write( SkyTraqMessage::configure_nmea( {} ) );
            else if ( elapsed >= QuietUs )
                go( Step::Version, now_us );

            return;
        }

        case Step::RateLower:
        {
            if ( first )
            {
                send( SkyTraqMessage::configure_update_rate( 1 ), 0, Attempts, ReplyTimeoutUs, now_us );
            }
            else if ( request.outcome != Outcome::Pending )
            {
                status.update_rate_hz = 0;
                baseline              = 0;
                go( Step::RateChange, now_us );
            }

            return;
        }

        case Step::RateChange:
        {
            if ( first )
            {
                uint8_t code = 0;

                SkyTraqMessage::baud_code( configuration.baud_rate, code );
                old_baud = status.baud_rate;
                send( SkyTraqMessage::configure_serial_port( code ), 0, 1, ReplyTimeoutUs, now_us );
            }
            else if ( request.outcome == Outcome::Refused )
            {
                rate_failed = true;
                fail( SkyTraqMessage::ConfigureSerialPort );
                go( Step::Sentences, now_us );
            }
            else if ( request.outcome != Outcome::Pending )
            {
                // Acknowledged, or no reply: the receiver may have switched
                go( Step::RateVerify, now_us );
            }

            return;
        }

        case Step::RateVerify:
        {
            if ( first )
            {
                set_port( configuration.baud_rate, now_us );
                send( SkyTraqMessage::query_update_rate(), SkyTraqMessage::UpdateRate, 1, VerifyUs, now_us );
            }
            else if ( heard_enough() )
            {
                status.baud_rate = configuration.baud_rate;
                rate_failed      = false;
                request.outcome  = Outcome::None;
                go( Step::Sentences, now_us );
            }
            else if ( elapsed >= VerifyUs )
            {
                rate_failed = true;
                fail( SkyTraqMessage::ConfigureSerialPort );
                go( Step::RevertRate, now_us );
            }

            return;
        }

        case Step::RevertRate:
        {
            // Still at the new rate: the receiver may have switched and hear us
            if ( first )
            {
                write( SkyTraqMessage::configure_update_rate( 1 ) );
                status.update_rate_hz = 0;
                baseline              = 0;
            }
            else if ( elapsed >= BlindSpacingUs )
            {
                go( Step::RevertBaud, now_us );
            }

            return;
        }

        case Step::RevertBaud:
        {
            if ( first )
            {
                uint8_t code = 0;

                if ( SkyTraqMessage::baud_code( old_baud, code ) )
                    write( SkyTraqMessage::configure_serial_port( code ) );
            }
            else if ( elapsed >= BlindSpacingUs )
            {
                go( Step::RevertVerify, now_us );
            }

            return;
        }

        case Step::RevertVerify:
        {
            if ( first )
            {
                set_port( old_baud, now_us );
                send( SkyTraqMessage::query_update_rate(), SkyTraqMessage::UpdateRate, 1, VerifyUs, now_us );
            }
            else if ( heard_enough() )
            {
                status.baud_rate = old_baud;
                request.outcome  = Outcome::None;
                go( Step::Sentences, now_us );
            }
            else if ( elapsed >= VerifyUs )
            {
                enter_detecting( now_us );
            }

            return;
        }

        case Step::Sentences:
        {
            if ( first )
            {
                send( SkyTraqMessage::configure_nmea( {} ), 0, Attempts, ReplyTimeoutUs, now_us );
            }
            else if ( request.outcome != Outcome::Pending )
            {
                sentences_accepted = request.outcome == Outcome::Accepted;

                if ( !sentences_accepted )
                    fail( SkyTraqMessage::ConfigureNmea );

                go( Step::Update, now_us );
            }

            return;
        }

        case Step::Update:
        {
            if ( first )
            {
                uint8_t rate_hz = configuration.update_rate_hz;

                // The wanted rate, unless the serial rate can't carry it: the
                // configured sentences, or all seven if they weren't turned off
                if ( !allows( status.baud_rate, rate_hz ) || ( !sentences_accepted && !fits_all_sentences( status.baud_rate, rate_hz ) ) )
                    rate_hz = 1;

                send( SkyTraqMessage::configure_update_rate( rate_hz ), 0, Attempts, ReplyTimeoutUs, now_us );
            }
            else if ( request.outcome != Outcome::Pending )
            {
                update_accepted = request.outcome == Outcome::Accepted;

                if ( !update_accepted )
                    fail( SkyTraqMessage::ConfigureUpdateRate );

                go( Step::UpdateQuery, now_us );
            }

            return;
        }

        case Step::UpdateQuery:
        {
            if ( first )
            {
                send( SkyTraqMessage::query_update_rate(), SkyTraqMessage::UpdateRate, Attempts, ReplyTimeoutUs, now_us );
            }
            else if ( request.outcome != Outcome::Pending )
            {
                if ( request.outcome == Outcome::Accepted && request.answer_length >= 2 )
                {
                    status.update_rate_hz = request.answer[1];
                    baseline              = request.answer[1];
                }
                else
                {
                    status.update_rate_hz = 0;
                    baseline              = 0;
                    fail( SkyTraqMessage::QueryUpdateRate );
                }

                finish( now_us );
            }

            return;
        }

        case Step::Supervise:
        {
            if ( status.state == ReceiverState::Degraded && now_us >= retry_us )
            {
                rate_failed = false;
                enter_configuring( now_us );
            }
            else if ( status.state == ReceiverState::Running && foreign )
            {
                // A sentence that was turned off: the settings were lost
                foreign = false;

                if ( !settings_lost || now_us - settings_lost_us >= RetryUs )
                {
                    settings_lost    = true;
                    settings_lost_us = now_us;
                    enter_configuring( now_us );
                }
            }
            else if ( now_us >= supervise_us )
            {
                go( Step::SuperviseQuery, now_us );
            }

            return;
        }

        case Step::SuperviseQuery:
        {
            if ( first )
            {
                send( SkyTraqMessage::query_update_rate(), SkyTraqMessage::UpdateRate, Attempts, ReplyTimeoutUs, now_us );
                return;
            }

            if ( request.outcome == Outcome::Pending )
                return;

            supervise_us = now_us + SuperviseUs;

            if ( request.outcome == Outcome::Accepted && request.answer_length >= 2 )
            {
                uint8_t rate_hz = request.answer[1];

                if ( baseline == 0 )
                {
                    // Unknown until now: take it, and leave recovery to the Degraded retry
                    baseline              = rate_hz;
                    status.update_rate_hz = rate_hz;
                }
                else if ( rate_hz != baseline )
                {
                    status.update_rate_hz = rate_hz;
                    enter_configuring( now_us );
                    return;
                }
            }
            else
            {
                fail( SkyTraqMessage::QueryUpdateRate );
            }

            go( Step::Supervise, now_us );
            return;
        }
    }
}

void SkyTraqSetup::Machine::send( const SkyTraqMessage& message, uint8_t response, uint8_t attempts, int64_t timeout_us, int64_t now_us )
{
    request             = {};
    request.message     = message;
    request.response    = response;
    request.attempts    = attempts;
    request.timeout_us  = timeout_us;
    request.deadline_us = now_us + timeout_us;
    request.sent        = 1;
    request.outcome     = Outcome::Pending;
    write( message );
}

void SkyTraqSetup::Machine::set_port( uint32_t baud_rate, int64_t now_us )
{
    port->set_baud_rate( baud_rate );
    reset_link( now_us );
}

bool SkyTraqSetup::Machine::silence_applies() const
{
    if ( status.state == ReceiverState::None || status.state == ReceiverState::Detecting )
        return false;

    // A serial rate change has its own verification
    switch ( step )
    {
        case Step::RateChange:
        case Step::RateVerify:
        case Step::RevertRate:
        case Step::RevertBaud:
        case Step::RevertVerify:
            return false;

        default:
            return true;
    }
}

void SkyTraqSetup::Machine::write( const SkyTraqMessage& message )
{
    port->write( message.data(), message.size() );
}

SkyTraqSetup::SkyTraqSetup()
    : SkyTraqSetup( Configuration{} )
{
}

SkyTraqSetup::SkyTraqSetup( const Configuration& configuration )
    : _machine( std::make_unique<Machine>() )
{
    _machine->configuration = configuration;
}

SkyTraqSetup::~SkyTraqSetup() = default;

void SkyTraqSetup::begin( ReceiverPort& port, uint32_t baud_rate, int64_t now_us )
{
    Configuration configuration = _machine->configuration;

    *_machine               = Machine();
    _machine->configuration = configuration;
    _machine->port          = &port;
    _machine->start_baud    = baud_rate;
    _machine->enter_detecting( now_us );
}

void SkyTraqSetup::receive( uint8_t byte, int64_t now_us )
{
    if ( !_machine->reader.push( byte ) )
        return;

    _machine->heard_us = now_us;
    ++_machine->frames;
    _machine->handle_frame();
}

void SkyTraqSetup::sentence( std::string_view type, int64_t now_us )
{
    _machine->heard_us = now_us;
    ++_machine->sentences;

    if ( type == "GLL" || type == "VTG" || type == "ZDA" )
        _machine->foreign = true;
}

ReceiverStatus SkyTraqSetup::status() const
{
    return _machine->status;
}

void SkyTraqSetup::tick( int64_t now_us )
{
    Machine& machine = *_machine;

    if ( machine.port == nullptr )
        return;

    // Silence first: a receiver that restarts as a request is sent goes to Detecting, not Degraded
    if ( machine.silence_applies() && now_us - machine.heard_us >= SilenceUs )
        machine.enter_detecting( now_us );

    machine.check_request( now_us );

    // Run each step entered in this tick, so a chain of steps doesn't wait a read for each
    for ( int i = 0; i < 8; ++i )
    {
        uint32_t generation = machine.generation;

        machine.run( now_us );

        if ( machine.generation == generation )
            break;
    }
}

bool SkyTraqSetup::valid() const
{
    const Configuration& configuration = _machine->configuration;
    uint8_t              code          = 0;

    return is_supported_rate( configuration.update_rate_hz ) && configuration.baud_rate >= 9600 && SkyTraqMessage::baud_code( configuration.baud_rate, code ) && allows( configuration.baud_rate, configuration.update_rate_hz );
}

} // namespace esp32gnss
