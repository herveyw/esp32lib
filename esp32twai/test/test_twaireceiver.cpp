/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "unity.h"

#include "esp32twai/twai.h"
#include "esp32twai/twaireceiver.h"

// A failed TEST_ASSERT leaves a test without running destructors, so each
// test stops what it started before it asserts.

namespace
{
// The pin the Twai tests use: TX and RX on one GPIO (see test_twai.cpp)
constexpr gpio_num_t TestPin = GPIO_NUM_18;

// test_app runs at 100 Hz: waits are in whole 10 ms ticks
constexpr TickType_t Tick = 1;

// A source with no hardware: records what the receiver asks of it and posts
// frames on demand, through its filter, as Twai's ISR would
class FakeTwai final : public esp32twai::ITwai
{
  public:
    esp32twai::TwaiAcceptFilter                  filter       = {}; ///< As started, or as last set
    esp32twai::ITwai::Mode                       mode         = Mode::ListenOnly;
    esp_err_t                                    set_result   = ESP_OK; ///< What set_accept_filter() returns
    int                                          set_calls    = 0;
    esp32sys::EventSink<esp32twai::TwaiMessage>* sink         = nullptr; ///< Non-null while started
    esp_err_t                                    start_result = ESP_OK;  ///< What start() returns
    int                                          start_calls  = 0;
    int                                          stop_calls   = 0;

    // Posts a frame with this ID, if started and the filter accepts it
    bool post( uint32_t id )
    {
        if ( sink == nullptr || !filter.accepts( id ) )
            return false;

        return sink->post( esp32twai::TwaiMessage( id ) );
    }

    esp_err_t pause() override
    {
        return ESP_ERR_NOT_SUPPORTED;
    }

    void print_can_info() const override
    {
    }

    esp_err_t resume() override
    {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t send( const esp32twai::TwaiMessage&, uint32_t ) override
    {
        return ESP_ERR_NOT_SUPPORTED;
    }

    esp_err_t set_accept_filter( const esp32twai::TwaiAcceptFilter& new_filter ) override
    {
        set_calls++;

        if ( set_result == ESP_OK )
            filter = new_filter;

        return set_result;
    }

    esp_err_t start( const Configuration& configuration ) override
    {
        start_calls++;

        if ( start_result != ESP_OK )
            return start_result;

        filter = configuration.accept_filter;
        mode   = configuration.mode;
        sink   = configuration.sink;

        return ESP_OK;
    }

    esp_err_t stop() override
    {
        stop_calls++;
        sink = nullptr;

        return ESP_OK;
    }
};

// Frames the handler saw. Declared before the receiver in each test, so it
// outlives the receiver's task.
struct Seen
{
    std::atomic<int>      count   = 0;
    std::atomic<uint32_t> last_id = 0;

    esp32twai::TwaiReceiver::Handler handler()
    {
        return [this]( const esp32twai::TwaiMessage& message )
        {
            last_id = message.header.id;
            count++;
        };
    }

    // Wait up to a second for the count to reach n
    bool wait_for( int n )
    {
        for ( int i = 0; i < 100 && count < n; i++ )
            ::vTaskDelay( Tick );

        return count >= n;
    }
};

esp32twai::TwaiAcceptFilter only( uint32_t id )
{
    esp32twai::TwaiAcceptFilter filter;
    filter.add( id );

    return filter;
}
} // namespace

TEST_CASE( "TwaiReceiver delivers frames and restarts", "[esp32twai][receiver]" )
{
    Seen                    seen;
    FakeTwai                source;
    esp32twai::TwaiReceiver receiver( source, 8 );

    esp_err_t first  = receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool      posted = source.post( 0x101 );
    bool      got    = seen.wait_for( 1 );
    esp_err_t stop1  = receiver.stop();

    esp_err_t second  = receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool      posted2 = source.post( 0x102 );
    bool      got2    = seen.wait_for( 2 );
    bool      started = receiver.is_started();
    receiver.stop();

    TEST_ASSERT_EQUAL( ESP_OK, first );
    TEST_ASSERT_TRUE( posted );
    TEST_ASSERT_TRUE( got );
    TEST_ASSERT_EQUAL( ESP_OK, stop1 );
    TEST_ASSERT_EQUAL( ESP_OK, second );
    TEST_ASSERT_TRUE( posted2 );
    TEST_ASSERT_TRUE( got2 );
    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_FALSE( receiver.is_started() );
    TEST_ASSERT_EQUAL_HEX32( 0x102, seen.last_id.load() );
    TEST_ASSERT_EQUAL( 2, source.start_calls );
    TEST_ASSERT_EQUAL( 2, source.stop_calls );
}

TEST_CASE( "TwaiReceiver rejects start without a handler or twice", "[esp32twai][receiver]" )
{
    Seen                    seen;
    FakeTwai                source;
    esp32twai::TwaiReceiver receiver( source, 8 );

    esp_err_t no_handler = receiver.start( {} );
    int       calls      = source.start_calls;
    esp_err_t first      = receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    esp_err_t twice      = receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    receiver.stop();
    esp_err_t stopped = receiver.stop();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, no_handler );
    TEST_ASSERT_EQUAL( 0, calls );
    TEST_ASSERT_EQUAL( ESP_OK, first );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, twice );
    TEST_ASSERT_EQUAL( 1, source.start_calls );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, stopped );
    TEST_ASSERT_EQUAL( 1, source.stop_calls );
}

TEST_CASE( "TwaiReceiver rolls back when the source fails to start", "[esp32twai][receiver]" )
{
    Seen                    seen;
    FakeTwai                source;
    esp32twai::TwaiReceiver receiver( source, 8 );

    source.start_result = ESP_ERR_NO_MEM;
    esp_err_t failed    = receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool      after     = receiver.is_started();

    // The dispatcher was stopped again, so a retry can start it
    source.start_result = ESP_OK;
    esp_err_t retried   = receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool      posted    = source.post( 0x111 );
    bool      got       = seen.wait_for( 1 );
    receiver.stop();

    TEST_ASSERT_EQUAL( ESP_ERR_NO_MEM, failed );
    TEST_ASSERT_FALSE( after );
    TEST_ASSERT_EQUAL( ESP_OK, retried );
    TEST_ASSERT_TRUE( posted );
    TEST_ASSERT_TRUE( got );
}

TEST_CASE( "TwaiReceiver keeps the accept filter across stop and start", "[esp32twai][receiver]" )
{
    Seen                    seen;
    FakeTwai                source;
    esp32twai::TwaiReceiver receiver( source, 8 );

    // Set while stopped: kept, not given to the source until start()
    esp_err_t stopped_set = receiver.set_accept_filter( only( 0x200 ) );
    int       set_calls   = source.set_calls;

    receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool at_start = source.filter.count == 1 && source.filter.accepts( 0x200 ) && !source.filter.accepts( 0x201 );

    // Set while running: applied to the source at once
    esp_err_t running_set = receiver.set_accept_filter( only( 0x201 ) );
    bool      applied     = source.filter.accepts( 0x201 ) && !source.filter.accepts( 0x200 );
    receiver.stop();

    // And used again by the next start()
    source.filter = {};
    receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool restarted = source.filter.accepts( 0x201 ) && !source.filter.accepts( 0x200 );
    receiver.stop();

    TEST_ASSERT_EQUAL( ESP_OK, stopped_set );
    TEST_ASSERT_EQUAL( 0, set_calls );
    TEST_ASSERT_TRUE( at_start );
    TEST_ASSERT_EQUAL( ESP_OK, running_set );
    TEST_ASSERT_TRUE( applied );
    TEST_ASSERT_TRUE( restarted );
    TEST_ASSERT_TRUE( receiver.accept_filter().accepts( 0x201 ) );
}

TEST_CASE( "TwaiReceiver rejects a filter that is invalid or that the source refuses", "[esp32twai][receiver]" )
{
    Seen                    seen;
    FakeTwai                source;
    esp32twai::TwaiReceiver receiver( source, 8 );

    receiver.set_accept_filter( only( 0x300 ) );

    esp32twai::TwaiAcceptFilter invalid;
    invalid.count    = 1;
    invalid.spans[0] = { .low = 0x20, .high = 0x10 };

    esp_err_t invalid_stopped = receiver.set_accept_filter( invalid );

    receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    esp_err_t invalid_running = receiver.set_accept_filter( invalid );
    int       calls           = source.set_calls;

    source.set_result = ESP_ERR_INVALID_STATE;
    esp_err_t refused = receiver.set_accept_filter( only( 0x301 ) );
    receiver.stop();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, invalid_stopped );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, invalid_running );
    TEST_ASSERT_EQUAL( 0, calls );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, refused );

    // Nothing kept from the three rejected calls
    TEST_ASSERT_TRUE( receiver.accept_filter().accepts( 0x300 ) );
    TEST_ASSERT_FALSE( receiver.accept_filter().accepts( 0x301 ) );
}

TEST_CASE( "TwaiReceiver ignores the accept filter in SelfTest", "[esp32twai][receiver]" )
{
    Seen                    seen;
    FakeTwai                source;
    esp32twai::TwaiReceiver receiver( source, 8 );

    receiver.set_accept_filter( only( 0x400 ) );
    receiver.start( { .handler = seen.handler(), .mode = esp32twai::ITwai::Mode::SelfTest, .poll_timeout_ms = 10 } );
    size_t started_with = source.filter.count;

    // Kept for later, not given to the self-test node
    esp_err_t set   = receiver.set_accept_filter( only( 0x401 ) );
    int       calls = source.set_calls;
    receiver.stop();

    receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    bool later = source.filter.accepts( 0x401 ) && !source.filter.accepts( 0x400 );
    receiver.stop();

    TEST_ASSERT_EQUAL( 0, started_with );
    TEST_ASSERT_EQUAL( ESP_OK, set );
    TEST_ASSERT_EQUAL( 0, calls );
    TEST_ASSERT_TRUE( later );
}

TEST_CASE( "TwaiReceiver stop waits for the handler and discards queued frames", "[esp32twai][receiver]" )
{
    std::atomic<int>  handled  = 0;
    std::atomic<bool> in_first = false;
    std::atomic<bool> finished = false;
    Seen              seen;
    FakeTwai          source;

    esp32twai::TwaiReceiver receiver( source, 8 );

    // The first frame holds the handler for 200 ms, so the rest stay queued
    receiver.start( { .handler = [&]( const esp32twai::TwaiMessage& )
                      {
                          if ( handled++ == 0 )
                          {
                              in_first = true;
                              ::vTaskDelay( pdMS_TO_TICKS( 200 ) );
                              finished = true;
                          }
                      },
                      .poll_timeout_ms = 10 } );

    source.post( 0x500 );

    for ( int i = 0; i < 100 && !in_first; i++ )
        ::vTaskDelay( Tick );

    for ( uint32_t id = 0x501; id <= 0x504; id++ )
        source.post( id );

    receiver.stop();
    bool waited = finished;
    int  count  = handled;

    // The next run sees only its own frames
    receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    source.post( 0x510 );
    bool got = seen.wait_for( 1 );
    ::vTaskDelay( pdMS_TO_TICKS( 50 ) );
    receiver.stop();

    TEST_ASSERT_TRUE( waited );
    TEST_ASSERT_EQUAL( 1, count );
    TEST_ASSERT_TRUE( got );
    TEST_ASSERT_EQUAL( 1, seen.count.load() );
    TEST_ASSERT_EQUAL_HEX32( 0x510, seen.last_id.load() );
}

TEST_CASE( "TwaiReceiver counts frames dropped by a full queue", "[esp32twai][receiver]" )
{
    std::atomic<bool> release = false;
    std::atomic<bool> holding = false;
    FakeTwai          source;

    esp32twai::TwaiReceiver receiver( source, 1 );

    // The handler holds the first frame until released; the queue holds one
    // more, and the rest are dropped
    receiver.start( { .handler = [&]( const esp32twai::TwaiMessage& )
                      {
                          holding = true;

                          for ( int i = 0; i < 100 && !release; i++ )
                              ::vTaskDelay( Tick );
                      },
                      .poll_timeout_ms = 10 } );

    source.post( 0x600 );

    for ( int i = 0; i < 100 && !holding; i++ )
        ::vTaskDelay( Tick );

    int queued = 0;

    for ( uint32_t id = 0x601; id <= 0x604; id++ )
        queued += source.post( id ) ? 1 : 0;

    uint32_t dropped = receiver.dropped();

    release = true;
    receiver.stop();

    TEST_ASSERT_EQUAL( 1, queued );
    TEST_ASSERT_EQUAL( 3, dropped );
    TEST_ASSERT_EQUAL( 3, receiver.dropped() );
}

TEST_CASE( "TwaiReceiver destroyed while started stops the source", "[esp32twai][receiver]" )
{
    Seen     seen;
    FakeTwai source;
    int      stops = 0;

    {
        esp32twai::TwaiReceiver receiver( source, 8 );
        receiver.start( { .handler = seen.handler(), .poll_timeout_ms = 10 } );
    }

    stops = source.stop_calls;

    TEST_ASSERT_EQUAL( 1, stops );
    TEST_ASSERT_NULL( source.sink );
}

TEST_CASE( "TwaiReceiver receives through Twai in SelfTest", "[esp32twai][receiver]" )
{
    Seen                    seen;
    esp32twai::Twai         twai;
    esp32twai::TwaiReceiver receiver( twai, 8 );

    // A filter that refuses the frame: SelfTest must accept it anyway
    receiver.set_accept_filter( only( 0x7FF ) );

    esp_err_t started = receiver.start( { .handler         = seen.handler(),
                                          .mode            = esp32twai::ITwai::Mode::SelfTest,
                                          .poll_timeout_ms = 10,
                                          .rx              = TestPin,
                                          .tx              = TestPin } );
    esp_err_t sent    = ( started == ESP_OK ) ? twai.send( esp32twai::TwaiMessage( 0x123 ), 100 ) : ESP_FAIL;
    bool      got     = seen.wait_for( 1 );
    receiver.stop();

    // Pins that don't exist: the source's error, and a retry still works
    esp_err_t bad     = receiver.start( { .handler = seen.handler(), .mode = esp32twai::ITwai::Mode::SelfTest } );
    esp_err_t retried = receiver.start( { .handler         = seen.handler(),
                                          .mode            = esp32twai::ITwai::Mode::SelfTest,
                                          .poll_timeout_ms = 10,
                                          .rx              = TestPin,
                                          .tx              = TestPin } );
    receiver.stop();

    TEST_ASSERT_EQUAL( ESP_OK, started );
    TEST_ASSERT_EQUAL( ESP_OK, sent );
    TEST_ASSERT_TRUE( got );
    TEST_ASSERT_EQUAL_HEX32( 0x123, seen.last_id.load() );
    TEST_ASSERT_NOT_EQUAL( ESP_OK, bad );
    TEST_ASSERT_EQUAL( ESP_OK, retried );
}
