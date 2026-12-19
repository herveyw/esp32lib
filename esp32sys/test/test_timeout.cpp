/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_timer.h"
#include "unity.h"

#include "esp32sys/eventdispatcher.h"
#include "esp32sys/queue.h"
#include "esp32sys/task.h"
#include "esp32sys/timeout.h"

// EventSink keeps its own constant so that it needs no FreeRTOS header: the two must agree
static_assert( esp32sys::EventSink<int>::WaitForever == esp32sys::WaitForever );

TEST_CASE( "to_ticks rounds a timeout up to whole ticks", "[esp32sys][timeout]" )
{
    TEST_ASSERT_EQUAL_UINT32( 0, esp32sys::to_ticks( 0 ) );

    // Never 0 for a non-zero timeout, whatever the tick rate (pdMS_TO_TICKS gives 0 for 1 ms at 100 Hz)
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( 1, esp32sys::to_ticks( 1 ) );

    // Exactly one tick period is one tick; just over it is two
    const uint32_t tick_ms = 1000 / configTICK_RATE_HZ;

    TEST_ASSERT_EQUAL_UINT32( 1, esp32sys::to_ticks( tick_ms ) );
    TEST_ASSERT_EQUAL_UINT32( 2, esp32sys::to_ticks( tick_ms + 1 ) );
}

TEST_CASE( "to_ticks maps WaitForever and never turns a finite timeout into it", "[esp32sys][timeout]" )
{
    TEST_ASSERT_EQUAL_UINT32( portMAX_DELAY, esp32sys::to_ticks( esp32sys::WaitForever ) );

    // The largest finite timeout, and one over 12 hours (where 32-bit arithmetic would wrap at 100 Hz)
    TEST_ASSERT_LESS_THAN_UINT32( portMAX_DELAY, esp32sys::to_ticks( esp32sys::WaitForever - 1 ) );
    TEST_ASSERT_GREATER_THAN_UINT32( 12UL * 3600 * configTICK_RATE_HZ, esp32sys::to_ticks( 13UL * 3600 * 1000 ) );
}

TEST_CASE( "Queue receive with a short timeout waits for at least a tick on average", "[esp32sys][timeout][queue]" )
{
    esp32sys::Queue<int> queue( 1 );

    const int  iterations = 20;
    TickType_t start      = ::xTaskGetTickCount();

    for ( int i = 0; i < iterations; i++ )
        TEST_ASSERT_FALSE( queue.receive( 1 ).has_value() );

    // 1 ms is one tick; a wait of N ticks lasts between N - 1 and N periods, so the average is
    // above half a tick. A wait of 0 ticks (a rounded-down 1 ms at 100 Hz) would add up to almost none.
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( iterations / 2, ::xTaskGetTickCount() - start );
}

TEST_CASE( "EventDispatcher post waits for the given milliseconds on a full queue, converted once", "[esp32sys][timeout][eventdispatcher]" )
{
    // Not started, so nothing takes the first event and the queue stays full
    esp32sys::EventDispatcher<int> dispatcher( 1 );

    TEST_ASSERT_TRUE( dispatcher.post( 1 ) );

    int64_t start   = esp_timer_get_time();
    bool    queued  = dispatcher.post( 2, 50 );
    int64_t elapsed = esp_timer_get_time() - start;

    TEST_ASSERT_FALSE( queued );

    // 50 ms is 5 ticks at 100 Hz, which lasts 40 to 50 ms; converting twice would give about 10 ms
    TEST_ASSERT_GREATER_THAN_INT64( 35000, elapsed );
    TEST_ASSERT_LESS_THAN_INT64( 80000, elapsed );
}

TEST_CASE( "Task with a short interval delays instead of busy looping", "[esp32sys][timeout][task]" )
{
    std::atomic<int> runs = 0;

    esp32sys::Task task;

    TEST_ASSERT_TRUE( task.start( { .function    = [&runs]( void* ) { runs++; },
                                    .interval_ms = 5,
                                    .settings    = { .affinity = 0, .priority = 1 } } ) );
    TEST_ASSERT_TRUE( task.resume() );

    ::vTaskDelay( 200 / portTICK_PERIOD_MS );

    TEST_ASSERT_TRUE( task.stop() );

    // 5 ms is at least one tick between runs: about 20 runs at 100 Hz, up to 200 at 1000 Hz. A delay of
    // 0 ticks would run continuously, thousands of times.
    TEST_ASSERT_GREATER_THAN_INT( 0, runs.load() );
    TEST_ASSERT_LESS_THAN_INT( 250, runs.load() );
}

TEST_CASE( "EventDispatcher start rejects a poll timeout of WaitForever", "[esp32sys][timeout][eventdispatcher]" )
{
    esp32sys::EventDispatcher<int> dispatcher( 2 );

    TEST_ASSERT_FALSE( dispatcher.start( { .handler = []( const int& ) {}, .poll_timeout_ms = esp32sys::WaitForever } ) );
    TEST_ASSERT_FALSE( dispatcher.is_started() );

    // 0 is raised to 1 ms and runs
    TEST_ASSERT_TRUE( dispatcher.start( { .handler = []( const int& ) {}, .poll_timeout_ms = 0 } ) );
    TEST_ASSERT_TRUE( dispatcher.stop() );
}
