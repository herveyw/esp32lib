/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gptimer.h"

#include "unity.h"

#include "cppcore/disposable.h"
#include "esp32sys/eventdispatcher.h"
#include "esp32sys/eventsink.h"
#include "esp32sys/mutex.h"

namespace
{
// Counts dispose() calls; an OwningEvent points to one (it must stay
// trivially copyable, so it can't own it)
struct DisposeCounter
{
    std::atomic<int>           disposed{ 0 };
    int                        expected = 0;       // give done when reached
    esp32sys::BinarySemaphore* done     = nullptr; // may be nullptr
};

// An event that owns a heap allocation, released by dispose(), which the
// dispatcher calls automatically
struct OwningEvent
{
    int             sequence;
    int*            payload;
    DisposeCounter* counter;

    void dispose()
    {
        delete payload;
        payload = nullptr;

        if ( ++counter->disposed == counter->expected && counter->done )
            counter->done->give();
    }
};

static_assert( cppcore::is_disposable_v<OwningEvent> );
static_assert( !cppcore::is_disposable_v<int> );

OwningEvent make_owning_event( int sequence, DisposeCounter& counter )
{
    return { sequence, new int( sequence ), &counter };
}

// Passed to the GPTimer alarm callback, which runs in an ISR
struct IsrPost
{
    esp32sys::EventSink<int>* sink;
    std::atomic<bool>         in_isr{ false };
    std::atomic<bool>         posted{ false };
};

bool post_on_alarm( gptimer_handle_t, const gptimer_alarm_event_data_t*, void* context )
{
    auto* isr_post = static_cast<IsrPost*>( context );

    isr_post->in_isr = ::xPortInIsrContext();
    isr_post->posted = isr_post->sink->post( 42 );

    // post() requested the task switch itself
    return false;
}
} // namespace

TEST_CASE( "EventDispatcher delivers posted events in order", "[esp32sys][dispatcher]" )
{
    constexpr int ItemCount = 10;

    esp32sys::BinarySemaphore done;
    std::atomic<int>          next( 0 );
    std::atomic<bool>         in_order( true );

    esp32sys::EventDispatcher<int> dispatcher( ItemCount );

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const int& value )
                                          {
                                              if ( value != next )
                                                  in_order = false;
                                              if ( ++next == ItemCount )
                                                  done.give();
                                          },
                                          .settings = { .priority = 5 } } ) );

    for ( int i = 0; i < ItemCount; i++ )
        TEST_ASSERT_TRUE( dispatcher.post( i ) );

    TEST_ASSERT_TRUE( done.take( 1000 ) );
    TEST_ASSERT_TRUE( in_order );
    TEST_ASSERT_EQUAL_UINT32( 0, dispatcher.dropped() );

    TEST_ASSERT_TRUE( dispatcher.stop() );
}

TEST_CASE( "EventDispatcher start requires a handler", "[esp32sys][dispatcher]" )
{
    esp32sys::EventDispatcher<int> dispatcher( 4 );

    TEST_ASSERT_FALSE( dispatcher.start( { .settings = { .priority = 5 } } ) );
    TEST_ASSERT_FALSE( dispatcher.is_started() );
}

TEST_CASE( "EventDispatcher start twice fails", "[esp32sys][dispatcher]" )
{
    esp32sys::EventDispatcher<int> dispatcher( 4 );

    const esp32sys::EventDispatcher<int>::Configuration configuration = { .handler = []( const int& )
                                                                          {
                                                                          } };

    TEST_ASSERT_TRUE( dispatcher.start( configuration ) );
    TEST_ASSERT_FALSE( dispatcher.start( configuration ) );
    TEST_ASSERT_TRUE( dispatcher.stop() );

    // and can start again after stop()
    TEST_ASSERT_TRUE( dispatcher.start( configuration ) );
    TEST_ASSERT_TRUE( dispatcher.stop() );
}

TEST_CASE( "EventDispatcher post fails when full and counts the drop", "[esp32sys][dispatcher]" )
{
    // Not started: nothing takes events from the queue
    esp32sys::EventDispatcher<int> dispatcher( 2 );

    TEST_ASSERT_TRUE( dispatcher.post( 1 ) );
    TEST_ASSERT_TRUE( dispatcher.post( 2 ) );
    TEST_ASSERT_FALSE( dispatcher.post( 3 ) );
    TEST_ASSERT_FALSE( dispatcher.post( 4 ) );

    TEST_ASSERT_EQUAL_UINT32( 2, dispatcher.dropped() );
    TEST_ASSERT_EQUAL( 2, dispatcher.pending() );
}

TEST_CASE( "EventDispatcher delivers events posted before start", "[esp32sys][dispatcher]" )
{
    esp32sys::BinarySemaphore done;
    std::atomic<int>          received( 0 );

    esp32sys::EventDispatcher<int> dispatcher( 4 );

    TEST_ASSERT_TRUE( dispatcher.post( 1 ) );
    TEST_ASSERT_TRUE( dispatcher.post( 2 ) );

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const int& )
                                          {
                                              if ( ++received == 2 )
                                                  done.give();
                                          } } ) );

    TEST_ASSERT_TRUE( done.take( 1000 ) );
    TEST_ASSERT_TRUE( dispatcher.stop() );
}

TEST_CASE( "EventDispatcher pause keeps events queued and resume delivers them", "[esp32sys][dispatcher]" )
{
    esp32sys::BinarySemaphore delivered;
    std::atomic<int>          received( 0 );

    esp32sys::EventDispatcher<int> dispatcher( 4 );

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const int& )
                                          {
                                              ++received;
                                              delivered.give();
                                          },
                                          .settings = { .priority = 5 } } ) );

    TEST_ASSERT_TRUE( dispatcher.post( 1 ) );
    TEST_ASSERT_TRUE( delivered.take( 1000 ) );

    TEST_ASSERT_TRUE( dispatcher.pause() );
    TEST_ASSERT_TRUE( dispatcher.post( 2 ) );

    // Paused: not delivered, still queued
    TEST_ASSERT_FALSE( delivered.take( 200 ) );
    TEST_ASSERT_EQUAL( 1, received.load() );
    TEST_ASSERT_EQUAL( 1, dispatcher.pending() );

    TEST_ASSERT_TRUE( dispatcher.resume() );
    TEST_ASSERT_TRUE( delivered.take( 1000 ) );
    TEST_ASSERT_EQUAL( 2, received.load() );

    TEST_ASSERT_TRUE( dispatcher.stop() );
}

TEST_CASE( "EventDispatcher disposes of each event after its handler", "[esp32sys][dispatcher]" )
{
    constexpr int ItemCount = 5;

    esp32sys::BinarySemaphore done;
    DisposeCounter            counter;
    std::atomic<int>          handled( 0 );
    std::atomic<bool>         payload_valid( true );

    counter.expected = ItemCount;
    counter.done     = &done;

    esp32sys::EventDispatcher<OwningEvent> dispatcher( ItemCount );

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const OwningEvent& event )
                                          {
                                              // The payload is still owned while the handler runs
                                              if ( event.payload == nullptr || *event.payload != event.sequence )
                                                  payload_valid = false;
                                              ++handled;
                                          },
                                          .settings = { .priority = 5 } } ) );

    for ( int i = 0; i < ItemCount; i++ )
        TEST_ASSERT_TRUE( dispatcher.post( make_owning_event( i, counter ) ) );

    TEST_ASSERT_TRUE( done.take( 1000 ) );
    TEST_ASSERT_TRUE( payload_valid );
    TEST_ASSERT_EQUAL( ItemCount, handled.load() );

    TEST_ASSERT_TRUE( dispatcher.stop() );
}

TEST_CASE( "EventDispatcher destructor disposes of undelivered events", "[esp32sys][dispatcher]" )
{
    DisposeCounter   counter;
    std::atomic<int> handled( 0 );

    {
        esp32sys::EventDispatcher<OwningEvent> dispatcher( 4 );

        TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const OwningEvent& )
                                              {
                                                  ++handled;
                                              } } ) );

        // Paused before posting, so nothing is delivered
        TEST_ASSERT_TRUE( dispatcher.pause() );

        for ( int i = 0; i < 3; i++ )
            TEST_ASSERT_TRUE( dispatcher.post( make_owning_event( i, counter ) ) );
    }

    TEST_ASSERT_EQUAL( 0, handled.load() );
    TEST_ASSERT_EQUAL( 3, counter.disposed.load() );
}

TEST_CASE( "EventDispatcher handler may stop the dispatcher", "[esp32sys][dispatcher]" )
{
    esp32sys::BinarySemaphore handled;

    esp32sys::EventDispatcher<int> dispatcher( 4 );

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const int& )
                                          {
                                              dispatcher.stop();
                                              handled.give();
                                          } } ) );

    TEST_ASSERT_TRUE( dispatcher.post( 1 ) );
    TEST_ASSERT_TRUE( handled.take( 1000 ) );

    // The stop takes effect when the handler returns
    ::vTaskDelay( pdMS_TO_TICKS( 100 ) );
    TEST_ASSERT_FALSE( dispatcher.is_started() );
    TEST_ASSERT_TRUE( dispatcher.post( 2 ) );
    TEST_ASSERT_FALSE( handled.take( 200 ) );
}

TEST_CASE( "EventDispatcher can be used through EventSink", "[esp32sys][dispatcher]" )
{
    esp32sys::BinarySemaphore delivered;
    std::atomic<int>          value( 0 );

    esp32sys::EventDispatcher<int> dispatcher( 4 );
    esp32sys::EventSink<int>&      sink = dispatcher;

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const int& v )
                                          {
                                              value = v;
                                              delivered.give();
                                          } } ) );

    TEST_ASSERT_TRUE( sink.post( 7, esp32sys::EventSink<int>::WaitForever ) );
    TEST_ASSERT_TRUE( delivered.take( 1000 ) );
    TEST_ASSERT_EQUAL( 7, value.load() );

    TEST_ASSERT_TRUE( dispatcher.stop() );
}

TEST_CASE( "EventDispatcher post works from an ISR", "[esp32sys][dispatcher]" )
{
    esp32sys::BinarySemaphore delivered;
    std::atomic<int>          value( 0 );

    esp32sys::EventDispatcher<int> dispatcher( 4 );

    TEST_ASSERT_TRUE( dispatcher.start( { .handler = [&]( const int& v )
                                          {
                                              value = v;
                                              delivered.give();
                                          },
                                          .settings = { .priority = 5 } } ) );

    IsrPost isr_post;
    isr_post.sink = &dispatcher;

    // One-shot alarm 1 ms after start; its callback runs in the timer ISR
    gptimer_handle_t timer = nullptr;

    // Zero-initialized, then set: ESP-IDF builds reject designated
    // initializers that leave members out (-Werror=missing-field-initializers)
    gptimer_config_t timer_config = {};
    timer_config.clk_src          = GPTIMER_CLK_SRC_DEFAULT;
    timer_config.direction        = GPTIMER_COUNT_UP;
    timer_config.resolution_hz    = 1000000;
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_new_timer( &timer_config, &timer ) );

    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm                  = post_on_alarm;
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_register_event_callbacks( timer, &callbacks, &isr_post ) );

    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count            = 1000;
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_set_alarm_action( timer, &alarm ) );

    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_enable( timer ) );
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_start( timer ) );

    bool got = delivered.take( 1000 );

    ::gptimer_stop( timer );
    ::gptimer_disable( timer );
    ::gptimer_del_timer( timer );

    TEST_ASSERT_TRUE( got );
    TEST_ASSERT_TRUE( isr_post.in_isr );
    TEST_ASSERT_TRUE( isr_post.posted );
    TEST_ASSERT_EQUAL( 42, value.load() );
    TEST_ASSERT_EQUAL_UINT32( 0, dispatcher.dropped() );

    TEST_ASSERT_TRUE( dispatcher.stop() );
}
