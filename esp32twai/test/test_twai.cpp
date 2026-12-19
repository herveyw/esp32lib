/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <cstdint>
#include <initializer_list>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "unity.h"

#include "esp32sys/eventdispatcher.h"
#include "esp32twai/twai.h"

namespace
{
// One pin for TX and RX, as ESP-IDF's own loopback tests do, so a bare board
// needs no transceiver or wiring. GPIO18 is free on the MrDIY shield and the
// X2 (a pin a shield's transceiver drives would have two drivers), is an input
// and output pin on the ESP32 and the ESP32-S3, and is not a strapping, flash
// or PSRAM pin on either.
constexpr gpio_num_t TestPin = GPIO_NUM_18;

// Starts a node in a mode with a dispatcher as its sink, sends one frame,
// waits for it and stops. A failed TEST_ASSERT leaves the test without
// running destructors, so exchange() always stops what it started and a test
// asserts only after it returns.
struct Run
{
    // What exchange() saw
    struct Outcome
    {
        bool      started = false;
        esp_err_t sent    = ESP_FAIL;
    };

    // count and first are captured by the handler, so they are declared
    // before the dispatcher and outlive it; the dispatcher is declared before
    // twai, so the node (the source) is destroyed before its sink
    std::atomic<int>                                  count = 0;
    esp32twai::TwaiMessage                            first;
    esp32sys::EventDispatcher<esp32twai::TwaiMessage> dispatcher{ 8 };
    esp32twai::Twai                                   twai;

    Outcome exchange( esp32twai::ITwai::Mode mode, const esp32twai::TwaiMessage& message )
    {
        Outcome outcome;

        count = 0;

        outcome.started = dispatcher.start( { .handler = [this]( const esp32twai::TwaiMessage& received )
                                              {
                                                  if ( count++ == 0 )
                                                      first = received;
                                              },
                                              .poll_timeout_ms = 20 } );

        if ( outcome.started && twai.start( { .mode = mode, .rx = TestPin, .tx = TestPin, .sink = &dispatcher } ) != ESP_OK )
            outcome.started = false;

        if ( outcome.started )
        {
            outcome.sent = twai.send( message, 100 );

            // test_app runs at 100 Hz: waits are in whole 10 ms ticks
            for ( int i = 0; i < 50 && count == 0 && outcome.sent == ESP_OK; i++ )
                ::vTaskDelay( 2 );
        }

        // The node first, so nothing posts once the dispatcher stops
        twai.stop();
        dispatcher.stop();

        return outcome;
    }
};

esp32twai::TwaiMessage test_frame()
{
    esp32twai::TwaiMessage message( 0x123 );

    for ( int i = 0; i < 8; i++ )
        message.buffer[i] = static_cast<uint8_t>( 0xA0 + i );

    return message;
}

// A node started in a mode with a dispatcher as its sink, keeping the frames
// it receives. As with Run, a failed TEST_ASSERT skips destructors: a test
// calls stop() before it asserts.
struct Bus
{
    static constexpr int Capacity = 32;

    // received and count are used by the handler, so they are declared before
    // the dispatcher and outlive it; the dispatcher is declared before twai,
    // so the node (the source) is destroyed before its sink
    std::atomic<int>                                  count = 0;
    esp32twai::TwaiMessage                            received[Capacity];
    esp32sys::EventDispatcher<esp32twai::TwaiMessage> dispatcher{ 16 };
    esp32twai::Twai                                   twai;

    bool start( const esp32twai::TwaiAcceptFilter& filter = {} )
    {
        count = 0;

        // The handler has one writer (the dispatcher's task): it stores a
        // frame before it counts it
        if ( !dispatcher.start( { .handler = [this]( const esp32twai::TwaiMessage& message )
                                  {
                                      int index = count;

                                      if ( index < Capacity )
                                          received[index] = message;

                                      count = index + 1;
                                  },
                                  .poll_timeout_ms = 20 } ) )
            return false;

        if ( twai.start( { .accept_filter = filter, .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = &dispatcher } ) != ESP_OK )
        {
            dispatcher.stop();
            return false;
        }

        return true;
    }

    void stop()
    {
        // The node first, so nothing posts once the dispatcher stops
        twai.stop();
        dispatcher.stop();

        // Frames posted but not handled belong to this run, not the next
        dispatcher.purge();
    }

    // Wait up to a second for the count to reach n; test_app runs at 100 Hz,
    // so waits are in whole 10 ms ticks
    bool wait_for( int n )
    {
        for ( int i = 0; i < 50 && count < n; i++ )
            ::vTaskDelay( 2 );

        return count >= n;
    }

    // Frame i was received, with the ID and data send_burst() gave it
    bool is_burst_frame( int index, uint32_t first_id, int i ) const
    {
        const esp32twai::TwaiMessage& message = received[index];
        const uint8_t                 value   = static_cast<uint8_t>( first_id + i );

        if ( message.header.id != first_id + i || message.data_length() != 8 )
            return false;

        for ( int b = 0; b < 8; b++ )
            if ( message.buffer[b] != value )
                return false;

        return true;
    }
};

// Sends up to n frames (IDs first_id, first_id + 1, ...; every data byte the
// low byte of the ID) in a row, from a stack frame that is gone once this
// returns: the first goes to an idle controller, the rest queue behind it.
// Stops at the first refusal. Returns how many were accepted.
__attribute__( ( noinline ) ) int send_burst( esp32twai::Twai& twai, uint32_t first_id, int n, uint32_t timeout_ms )
{
    int accepted = 0;

    for ( int i = 0; i < n; i++ )
    {
        esp32twai::TwaiMessage message( first_id + i );

        for ( uint8_t& byte : message.buffer )
            byte = static_cast<uint8_t>( first_id + i );

        if ( twai.send( message, timeout_ms ) != ESP_OK )
            break;

        accepted++;
    }

    return accepted;
}

// Sends one frame with this ID (every data byte the ID's low byte) and waits
// for it to leave the controller. In SelfTest a frame the filter accepts is
// received about a frame time later, one it refuses is not, so the wait is
// the same either way.
esp_err_t send_id( esp32twai::Twai& twai, uint32_t id )
{
    esp32twai::TwaiMessage message( id );

    for ( uint8_t& byte : message.buffer )
        byte = static_cast<uint8_t>( id );

    const esp_err_t result = twai.send( message, 100 );

    // test_app runs at 100 Hz: waits are in whole 10 ms ticks
    ::vTaskDelay( 2 );

    return result;
}

// Whether the frames received so far have exactly these IDs, in this order
bool received_ids( const Bus& bus, std::initializer_list<uint32_t> ids )
{
    if ( bus.count != static_cast<int>( ids.size() ) )
        return false;

    int index = 0;

    for ( uint32_t id : ids )
        if ( bus.received[index++].header.id != id )
            return false;

    return true;
}

// Overwrites the stack send_burst() used
__attribute__( ( noinline ) ) void scribble()
{
    volatile uint8_t pad[1024];

    for ( volatile uint8_t& byte : pad )
        byte = 0xEE;
}
} // namespace

TEST_CASE( "Twai SelfTest receives the frame it sends", "[esp32twai][selftest]" )
{
    Run  run;
    auto outcome = run.exchange( esp32twai::ITwai::Mode::SelfTest, test_frame() );

    TEST_ASSERT_TRUE( outcome.started );
    TEST_ASSERT_EQUAL( ESP_OK, outcome.sent );
    TEST_ASSERT_EQUAL( 1, run.count.load() );
    TEST_ASSERT_EQUAL_HEX32( 0x123, run.first.header.id );
    TEST_ASSERT_EQUAL( 8, run.first.data_length() );

    for ( int i = 0; i < 8; i++ )
        TEST_ASSERT_EQUAL_HEX8( 0xA0 + i, run.first.buffer[i] );
}

TEST_CASE( "Twai SelfTest restarts", "[esp32twai][selftest]" )
{
    Run run;

    for ( int round = 0; round < 2; round++ )
    {
        auto outcome = run.exchange( esp32twai::ITwai::Mode::SelfTest, test_frame() );

        TEST_ASSERT_TRUE( outcome.started );
        TEST_ASSERT_EQUAL( ESP_OK, outcome.sent );
        TEST_ASSERT_EQUAL( 1, run.count.load() );
    }
}

TEST_CASE( "Twai send copies frames queued behind another", "[esp32twai][send]" )
{
    Bus  bus;
    int  accepted = 0;
    bool started  = bus.start();
    bool all      = false;

    if ( started )
    {
        accepted = send_burst( bus.twai, 0x100, 3, 100 );
        scribble();
        all = bus.wait_for( 3 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( 3, accepted );
    TEST_ASSERT_TRUE( all );
    TEST_ASSERT_EQUAL( 3, bus.count.load() );

    for ( int i = 0; i < 3; i++ )
        TEST_ASSERT_TRUE( bus.is_burst_frame( i, 0x100, i ) );
}

TEST_CASE( "Twai send reuses its slots", "[esp32twai][send]" )
{
    // More frames in all than the slots Twai keeps, in rounds that each
    // arrive before the next is sent
    constexpr int Rounds = 4;
    constexpr int Round  = 5;

    Bus  bus;
    int  accepted[Rounds] = {};
    int  arrived          = 0;
    bool started          = bus.start();

    for ( int r = 0; started && r < Rounds; r++ )
    {
        accepted[r] = send_burst( bus.twai, 0x200 + r * Round, Round, 100 );
        scribble();

        if ( bus.wait_for( ( r + 1 ) * Round ) )
            arrived = ( r + 1 ) * Round;
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );

    for ( int r = 0; r < Rounds; r++ )
        TEST_ASSERT_EQUAL( Round, accepted[r] );

    TEST_ASSERT_EQUAL( Rounds * Round, arrived );

    for ( int i = 0; i < Rounds * Round; i++ )
        TEST_ASSERT_TRUE( bus.is_burst_frame( i, 0x200, i ) );
}

TEST_CASE( "Twai send refuses frames when its queue is full", "[esp32twai][send]" )
{
    Bus  bus;
    int  accepted = 0;
    int  later    = 0;
    bool started  = bus.start();

    if ( started )
    {
        // No waiting: the controller can't keep up with a loop of sends
        accepted = send_burst( bus.twai, 0x300, 30, 0 );
        scribble();
        bus.wait_for( accepted );

        // Once they have gone, it takes frames again
        later = send_burst( bus.twai, 0x340, 1, 100 );
        bus.wait_for( accepted + later );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_GREATER_THAN( 0, accepted );
    TEST_ASSERT_LESS_THAN( 30, accepted );
    TEST_ASSERT_EQUAL( 1, later );
    TEST_ASSERT_EQUAL( accepted + later, bus.count.load() );

    for ( int i = 0; i < accepted; i++ )
        TEST_ASSERT_TRUE( bus.is_burst_frame( i, 0x300, i ) );

    TEST_ASSERT_TRUE( bus.is_burst_frame( accepted, 0x340, 0 ) );
}

TEST_CASE( "Twai stop releases frames still queued", "[esp32twai][send]" )
{
    Bus  bus;
    int  abandoned = 0;
    int  accepted  = 0;
    bool restarted = false;
    bool started   = bus.start();

    if ( started )
    {
        // Frames queued, and the node paused and stopped before they are sent
        abandoned = send_burst( bus.twai, 0x400, 6, 100 );
        bus.twai.pause();
        bus.stop();

        // A full round afterwards still finds every slot free
        if ( ( restarted = bus.start() ) )
        {
            accepted = send_burst( bus.twai, 0x500, 6, 100 );
            bus.wait_for( accepted );
        }
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_GREATER_THAN( 0, abandoned );
    TEST_ASSERT_TRUE( restarted );
    TEST_ASSERT_EQUAL( 6, accepted );
    TEST_ASSERT_EQUAL( 6, bus.count.load() );

    for ( int i = 0; i < 6; i++ )
        TEST_ASSERT_TRUE( bus.is_burst_frame( i, 0x500, i ) );
}

TEST_CASE( "TwaiMessage treats a DLC above 8 as 8 bytes", "[esp32twai][message]" )
{
    // Legal in classic CAN, and what the ESP32 passes on as received
    uint8_t      data[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    twai_frame_t frame   = {};

    frame.header.id  = 0x321;
    frame.header.dlc = 9;
    frame.buffer     = data;
    frame.buffer_len = 8;

    esp32twai::TwaiMessage message( frame );

    TEST_ASSERT_EQUAL( 8, message.data_length() );
    TEST_ASSERT_EQUAL( 8, message.header.dlc );
    TEST_ASSERT_EQUAL( 8, message.buffer_len );

    // A header written directly can't make data_length() exceed the buffer
    message.header.dlc = 15;
    TEST_ASSERT_EQUAL( 8, message.data_length() );

    message.data_length( 3 );
    TEST_ASSERT_EQUAL( 3, message.data_length() );
    TEST_ASSERT_EQUAL( 3, message.header.dlc );
    TEST_ASSERT_EQUAL( 3, message.buffer_len );
}

TEST_CASE( "Twai accept filter passes frames inside its spans and drops the rest", "[esp32twai][acceptfilter]" )
{
    esp32twai::TwaiAcceptFilter filter;
    filter.add( 0x100, 0x102 );
    filter.add( 0x200 );

    Bus  bus;
    bool started = bus.start( filter );

    if ( started )
    {
        for ( uint32_t id : { 0x0FF, 0x100, 0x101, 0x102, 0x103, 0x200, 0x201 } )
            send_id( bus.twai, id );

        bus.wait_for( 4 );
        ::vTaskDelay( 5 ); // time for any frame wrongly accepted
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x100, 0x101, 0x102, 0x200 } ) );
}

TEST_CASE( "Twai empty accept filter passes every frame", "[esp32twai][acceptfilter]" )
{
    Bus  bus;
    bool started = bus.start();

    if ( started )
    {
        for ( uint32_t id : { 0x000, 0x001, 0x7FF } )
            send_id( bus.twai, id );

        bus.wait_for( 3 );
        ::vTaskDelay( 5 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x000, 0x001, 0x7FF } ) );
}

TEST_CASE( "Twai set_accept_filter replaces the filter on a running node", "[esp32twai][acceptfilter]" )
{
    esp32twai::TwaiAcceptFilter first;
    first.add( 0x100 );

    esp32twai::TwaiAcceptFilter second;
    second.add( 0x200 );

    Bus       bus;
    bool      started = bus.start( first );
    esp_err_t set     = ESP_FAIL;

    if ( started )
    {
        send_id( bus.twai, 0x100 ); // accepted
        send_id( bus.twai, 0x200 ); // dropped

        set = bus.twai.set_accept_filter( second );

        send_id( bus.twai, 0x100 ); // dropped
        send_id( bus.twai, 0x200 ); // accepted

        bus.wait_for( 2 );
        ::vTaskDelay( 5 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, set );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x100, 0x200 } ) );
}

TEST_CASE( "Twai set_accept_filter with an empty filter accepts everything again", "[esp32twai][acceptfilter]" )
{
    esp32twai::TwaiAcceptFilter only;
    only.add( 0x100 );

    Bus       bus;
    bool      started = bus.start( only );
    esp_err_t set     = ESP_FAIL;

    if ( started )
    {
        send_id( bus.twai, 0x200 ); // dropped

        set = bus.twai.set_accept_filter( {} );

        send_id( bus.twai, 0x200 ); // accepted

        bus.wait_for( 1 );
        ::vTaskDelay( 5 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, set );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x200 } ) );
}

TEST_CASE( "Twai set_accept_filter rejects an invalid filter and keeps the current one", "[esp32twai][acceptfilter]" )
{
    esp32twai::TwaiAcceptFilter current;
    current.add( 0x100 );

    esp32twai::TwaiAcceptFilter reversed;
    reversed.count    = 1;
    reversed.spans[0] = { .low = 0x300, .high = 0x200 };

    esp32twai::TwaiAcceptFilter too_many;
    too_many.count = esp32twai::TwaiAcceptFilter::MaxSpans + 1;

    Bus       bus;
    bool      started         = bus.start( current );
    esp_err_t reversed_result = ESP_OK;
    esp_err_t too_many_result = ESP_OK;

    if ( started )
    {
        reversed_result = bus.twai.set_accept_filter( reversed );
        too_many_result = bus.twai.set_accept_filter( too_many );

        send_id( bus.twai, 0x100 ); // still accepted
        send_id( bus.twai, 0x300 ); // still dropped

        bus.wait_for( 1 );
        ::vTaskDelay( 5 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, reversed_result );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, too_many_result );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x100 } ) );
}

TEST_CASE( "Twai set_accept_filter is refused while stopped", "[esp32twai][acceptfilter]" )
{
    esp32twai::Twai twai;

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, twai.set_accept_filter( {} ) );
}

TEST_CASE( "Twai start refuses an invalid accept filter and stays stopped", "[esp32twai][acceptfilter]" )
{
    esp32twai::TwaiAcceptFilter reversed;
    reversed.count    = 1;
    reversed.spans[0] = { .low = 0x300, .high = 0x200 };

    Bus bus;

    // The sink is never used: start() refuses before it creates the node
    const esp_err_t result = bus.twai.start(
        { .accept_filter = reversed, .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = &bus.dispatcher } );

    const esp_err_t stop = bus.twai.stop();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, result );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, stop ); // nothing was started

    // And a valid start works afterwards
    TEST_ASSERT_TRUE( bus.start() );
    bus.stop();
}

TEST_CASE( "Twai set_accept_filter works while paused and applies after resume", "[esp32twai][acceptfilter]" )
{
    esp32twai::TwaiAcceptFilter first;
    first.add( 0x100 );

    esp32twai::TwaiAcceptFilter second;
    second.add( 0x200 );

    Bus       bus;
    bool      started = bus.start( first );
    esp_err_t paused  = ESP_FAIL;
    esp_err_t set     = ESP_FAIL;
    esp_err_t resumed = ESP_FAIL;

    if ( started )
    {
        paused  = bus.twai.pause();
        set     = bus.twai.set_accept_filter( second );
        resumed = bus.twai.resume();

        send_id( bus.twai, 0x100 ); // dropped by the new filter
        send_id( bus.twai, 0x200 ); // accepted

        bus.wait_for( 1 );
        ::vTaskDelay( 5 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, paused );
    TEST_ASSERT_EQUAL( ESP_OK, set );
    TEST_ASSERT_EQUAL( ESP_OK, resumed );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x200 } ) );
}

TEST_CASE( "Twai start twice is refused and the first run goes on", "[esp32twai][lifecycle]" )
{
    Bus       bus;
    bool      started = bus.start();
    esp_err_t again   = ESP_OK;

    if ( started )
    {
        again = bus.twai.start( { .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = &bus.dispatcher } );

        send_id( bus.twai, 0x111 );
        bus.wait_for( 1 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, again );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x111 } ) );
}

TEST_CASE( "Twai start without a sink is refused and stays stopped", "[esp32twai][lifecycle]" )
{
    Bus bus;

    const esp_err_t result = bus.twai.start( { .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = nullptr } );
    const esp_err_t stop   = bus.twai.stop();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, result );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, stop ); // nothing was started

    TEST_ASSERT_TRUE( bus.start() );
    bus.stop();
}

TEST_CASE( "Twai stop and the other calls on a stopped node are refused", "[esp32twai][lifecycle]" )
{
    esp32twai::Twai twai;

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, twai.stop() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, twai.pause() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, twai.resume() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, twai.send( esp32twai::TwaiMessage( 0x100 ), 0 ) );

    twai.print_can_info(); // logs that there is nothing to report; must not crash
}

TEST_CASE( "Twai stop twice is refused the second time", "[esp32twai][lifecycle]" )
{
    Bus  bus;
    bool started = bus.start();

    const esp_err_t first  = started ? bus.twai.stop() : ESP_FAIL;
    const esp_err_t second = started ? bus.twai.stop() : ESP_FAIL;

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, first );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, second );
}

TEST_CASE( "Twai restarts in a different mode", "[esp32twai][lifecycle]" )
{
    esp32sys::EventDispatcher<esp32twai::TwaiMessage> dispatcher{ 8 };
    esp32twai::Twai                                   twai;
    std::atomic<int>                                  count = 0;

    // The dispatcher stays up across the three runs; the node is the source
    // of its frames, so it is stopped first, as always
    bool started = dispatcher.start( { .handler = [&count]( const esp32twai::TwaiMessage& )
                                       {
                                           count++;
                                       },
                                       .poll_timeout_ms = 20 } );

    esp_err_t listen_started = ESP_FAIL;
    esp_err_t listen_send    = ESP_OK;
    esp_err_t first_send     = ESP_FAIL;
    esp_err_t last_send      = ESP_FAIL;
    int       first_count    = 0;
    int       last_count     = 0;

    if ( started )
    {
        // SelfTest: sends and receives its frame
        started = twai.start( { .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = &dispatcher } ) == ESP_OK;
    }

    if ( started )
    {
        first_send = twai.send( esp32twai::TwaiMessage( 0x100 ), 100 );
        ::vTaskDelay( 5 );
        first_count = count;
        twai.stop();

        // ListenOnly: can't transmit, so the send is refused
        listen_started = twai.start( { .mode = esp32twai::ITwai::Mode::ListenOnly, .rx = TestPin, .tx = TestPin, .sink = &dispatcher } );

        if ( listen_started == ESP_OK )
        {
            listen_send = twai.send( esp32twai::TwaiMessage( 0x101 ), 0 );
            twai.stop();
        }

        // Back to SelfTest: works as the first run did
        if ( twai.start( { .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = &dispatcher } ) == ESP_OK )
        {
            last_send = twai.send( esp32twai::TwaiMessage( 0x102 ), 100 );
            ::vTaskDelay( 5 );
            last_count = count;
        }
    }

    twai.stop();
    dispatcher.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, first_send );
    TEST_ASSERT_EQUAL( 1, first_count );
    TEST_ASSERT_EQUAL( ESP_OK, listen_started );
    TEST_ASSERT_EQUAL( ESP_ERR_NOT_SUPPORTED, listen_send );
    TEST_ASSERT_EQUAL( ESP_OK, last_send );
    TEST_ASSERT_EQUAL( 2, last_count );
}

TEST_CASE( "Twai pause and resume are refused in the wrong state", "[esp32twai][lifecycle]" )
{
    Bus  bus;
    bool started = bus.start();

    esp_err_t resume_running = ESP_OK;
    esp_err_t pause          = ESP_FAIL;
    esp_err_t pause_again    = ESP_OK;
    esp_err_t resume         = ESP_FAIL;
    esp_err_t resume_again   = ESP_OK;

    if ( started )
    {
        resume_running = bus.twai.resume(); // running, not paused
        pause          = bus.twai.pause();
        pause_again    = bus.twai.pause();
        resume         = bus.twai.resume();
        resume_again   = bus.twai.resume();
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, resume_running );
    TEST_ASSERT_EQUAL( ESP_OK, pause );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, pause_again );
    TEST_ASSERT_EQUAL( ESP_OK, resume );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, resume_again );
}

TEST_CASE( "Twai posts nothing while paused and receives again after resume", "[esp32twai][lifecycle]" )
{
    Bus  bus;
    bool started = bus.start();

    esp_err_t paused       = ESP_FAIL;
    esp_err_t send_paused  = ESP_OK;
    int       count_paused = -1;
    int       count_after  = -1;
    esp_err_t resumed      = ESP_FAIL;

    if ( started )
    {
        paused      = bus.twai.pause();
        send_paused = bus.twai.send( esp32twai::TwaiMessage( 0x100 ), 0 ); // refused while paused

        ::vTaskDelay( 10 );
        count_paused = bus.count;

        resumed = bus.twai.resume();
        send_id( bus.twai, 0x200 );
        bus.wait_for( 1 );
        count_after = bus.count;
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, paused );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, send_paused );
    TEST_ASSERT_EQUAL( 0, count_paused );
    TEST_ASSERT_EQUAL( ESP_OK, resumed );
    TEST_ASSERT_EQUAL( 1, count_after );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x200 } ) );
}

TEST_CASE( "Twai sends frames queued before a pause once it resumes", "[esp32twai][lifecycle]" )
{
    Bus  bus;
    int  accepted = 0;
    bool started  = bus.start();

    esp_err_t paused       = ESP_FAIL;
    esp_err_t resumed      = ESP_FAIL;
    int       count_paused = -1;
    int       count_still  = -1;
    bool      all          = false;

    if ( started )
    {
        // Queue a burst and pause at once: whatever hasn't gone yet stays queued
        accepted = send_burst( bus.twai, 0x400, 5, 100 );
        scribble();

        paused = bus.twai.pause();

        // Let anything already on the wire arrive, then check it holds still
        ::vTaskDelay( 5 );
        count_paused = bus.count;
        ::vTaskDelay( 10 );
        count_still = bus.count;

        resumed = bus.twai.resume();
        all     = bus.wait_for( accepted );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( 5, accepted );
    TEST_ASSERT_EQUAL( ESP_OK, paused );
    TEST_ASSERT_EQUAL( count_paused, count_still ); // nothing arrives while paused
    TEST_ASSERT_EQUAL( ESP_OK, resumed );
    TEST_ASSERT_TRUE( all );
    TEST_ASSERT_EQUAL( 5, bus.count.load() );

    for ( int i = 0; i < 5; i++ )
        TEST_ASSERT_TRUE( bus.is_burst_frame( i, 0x400, i ) );
}

TEST_CASE( "Twai stop while paused then start again", "[esp32twai][lifecycle]" )
{
    Bus  bus;
    bool started = bus.start();

    esp_err_t paused  = ESP_FAIL;
    esp_err_t stopped = ESP_FAIL;

    if ( started )
    {
        paused  = bus.twai.pause();
        stopped = bus.twai.stop();
    }

    bus.stop();

    // A fresh run after stopping from the paused state
    bool restarted = bus.start();

    if ( restarted )
    {
        send_id( bus.twai, 0x321 );
        bus.wait_for( 1 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, paused );
    TEST_ASSERT_EQUAL( ESP_OK, stopped );
    TEST_ASSERT_TRUE( restarted );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x321 } ) );
}

TEST_CASE( "Twai print_can_info runs in every state", "[esp32twai][lifecycle]" )
{
    Bus  bus;
    bool started = bus.start();

    if ( started )
    {
        bus.twai.print_can_info(); // running
        bus.twai.pause();
        bus.twai.print_can_info(); // paused
        bus.twai.resume();
    }

    bus.stop();
    bus.twai.print_can_info(); // stopped again

    TEST_ASSERT_TRUE( started );
}

TEST_CASE( "Twai goes on receiving when its sink is full", "[esp32twai][lifecycle]" )
{
    // A dispatcher that is never started has a queue nobody empties: the
    // frames that don't fit are refused and counted
    constexpr int Queue = 3;
    constexpr int Sent  = 7;

    esp32sys::EventDispatcher<esp32twai::TwaiMessage> dispatcher{ Queue };
    esp32twai::Twai                                   twai;

    bool      started = twai.start( { .mode = esp32twai::ITwai::Mode::SelfTest, .rx = TestPin, .tx = TestPin, .sink = &dispatcher } ) == ESP_OK;
    esp_err_t sent    = ESP_OK;

    if ( started )
    {
        for ( int i = 0; i < Sent && sent == ESP_OK; i++ )
        {
            sent = twai.send( esp32twai::TwaiMessage( 0x500 + i ), 100 );
            ::vTaskDelay( 2 );
        }
    }

    // Later frames are still received and counted, not lost to a crash or a stuck ISR
    const uint32_t dropped = dispatcher.dropped();

    twai.stop();
    dispatcher.purge();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, sent );
    TEST_ASSERT_EQUAL( Sent - Queue, dropped );
}

TEST_CASE( "Twai SelfTest carries a 29-bit identifier with its extended flag", "[esp32twai][frame]" )
{
    constexpr uint32_t ExtendedId = 0x12345678;

    esp32twai::TwaiMessage message( ExtendedId );
    message.header.ide = 1;
    message.buffer[0]  = 0xE1;

    Bus       bus;
    bool      started = bus.start();
    esp_err_t sent    = ESP_FAIL;

    if ( started )
    {
        sent = bus.twai.send( message, 100 );
        bus.wait_for( 1 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, sent );
    TEST_ASSERT_EQUAL( 1, bus.count.load() );
    TEST_ASSERT_EQUAL_HEX32( ExtendedId, bus.received[0].header.id );
    TEST_ASSERT_EQUAL( 1, bus.received[0].header.ide );
    TEST_ASSERT_EQUAL_HEX8( 0xE1, bus.received[0].buffer[0] );
}

TEST_CASE( "Twai SelfTest carries frames of 0 to 8 data bytes", "[esp32twai][frame]" )
{
    Bus  bus;
    bool started = bus.start();
    int  sent_ok = 0;

    if ( started )
    {
        for ( uint16_t length = 0; length <= 8; length++ )
        {
            esp32twai::TwaiMessage message( 0x600 + length );
            message.data_length( length );

            for ( uint16_t i = 0; i < length; i++ )
                message.buffer[i] = static_cast<uint8_t>( 0x10 * length + i );

            if ( bus.twai.send( message, 100 ) == ESP_OK )
                sent_ok++;

            bus.wait_for( sent_ok );
        }
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( 9, sent_ok );
    TEST_ASSERT_EQUAL( 9, bus.count.load() );

    for ( int length = 0; length <= 8; length++ )
    {
        const esp32twai::TwaiMessage& received = bus.received[length];

        TEST_ASSERT_EQUAL_HEX32( 0x600 + length, received.header.id );
        TEST_ASSERT_EQUAL( length, received.data_length() );

        for ( int i = 0; i < length; i++ )
            TEST_ASSERT_EQUAL_HEX8( 0x10 * length + i, received.buffer[i] );
    }
}

TEST_CASE( "Twai accept filter treats a standard and an extended frame with the same number alike", "[esp32twai][frame]" )
{
    esp32twai::TwaiAcceptFilter filter;
    filter.add( 0x123 );

    esp32twai::TwaiMessage standard( 0x123 );

    esp32twai::TwaiMessage extended( 0x123 );
    extended.header.ide = 1;

    esp32twai::TwaiMessage other( 0x124 );

    Bus  bus;
    bool started = bus.start( filter );

    if ( started )
    {
        bus.twai.send( standard, 100 );
        ::vTaskDelay( 2 );
        bus.twai.send( extended, 100 );
        ::vTaskDelay( 2 );
        bus.twai.send( other, 100 );

        bus.wait_for( 2 );
        ::vTaskDelay( 5 );
    }

    bus.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_TRUE( received_ids( bus, { 0x123, 0x123 } ) );
    TEST_ASSERT_EQUAL( 0, bus.received[0].header.ide );
    TEST_ASSERT_EQUAL( 1, bus.received[1].header.ide );
}
