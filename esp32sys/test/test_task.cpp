/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "unity.h"

#include "esp32sys/mutex.h"
#include "esp32sys/queue.h"
#include "esp32sys/task.h"

// These tests depend on the test app's 100 Hz tick (set in its
// sdkconfig.defaults): a stray one-tick wait costs 10 ms, which makes it
// measurable.

namespace
{
void give_after_100ms( void* arg )
{
    ::vTaskDelay( pdMS_TO_TICKS( 100 ) );

    static_cast<esp32sys::BinarySemaphore*>( arg )->give();

    ::vTaskDelete( nullptr );
}
} // namespace

TEST_CASE( "Task with interval 0 adds no wait between runs", "[esp32sys][task]" )
{
    constexpr int ItemCount = 20;

    esp32sys::Queue<int>      queue( ItemCount );
    esp32sys::BinarySemaphore done;
    std::atomic<int>          received( 0 );

    // Declared last so it is destroyed first, while paused
    esp32sys::Task task;

    for ( int i = 0; i < ItemCount; i++ )
        TEST_ASSERT_TRUE( queue.send( i, 0 ) );

    const esp32sys::Task::Configuration configuration = {
        .function    = [&]( void* )
        {
            // Blocks, as an interval-0 run function must
            if ( queue.receive( 100 ).has_value() && ++received == ItemCount )
                done.give();
        },
        .interval_ms = 0,
        .settings    = { .priority = 5 } };

    TEST_ASSERT_TRUE( task.start( configuration ) );

    TickType_t start = ::xTaskGetTickCount();
    task.resume_nowait();

    TEST_ASSERT_TRUE( done.take( 1000 ) );
    TickType_t elapsed = ::xTaskGetTickCount() - start;

    task.pause();

    // One run per item: any per-run wait shows up as roughly ItemCount ticks
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( 2, elapsed );
}

TEST_CASE( "Task interval sets the time between runs", "[esp32sys][task]" )
{
    std::atomic<int> runs( 0 );

    esp32sys::Task task;

    const esp32sys::Task::Configuration configuration = {
        .function    = [&]( void* ) { ++runs; },
        .interval_ms = 20,
        .settings    = { .priority = 5 } };

    TEST_ASSERT_TRUE( task.start( configuration ) );

    task.resume_nowait();
    ::vTaskDelay( pdMS_TO_TICKS( 200 ) );
    task.pause();

    // 200 ms at 20 ms per run is 10 runs; one extra tick per run gives about 7
    TEST_ASSERT_INT_WITHIN( 1, 10, runs.load() );
}

TEST_CASE( "Task pause stops runs and resume restarts them", "[esp32sys][task]" )
{
    esp32sys::Queue<int>      queue( 4 );
    esp32sys::BinarySemaphore processed;
    std::atomic<int>          received( 0 );

    esp32sys::Task task;

    const esp32sys::Task::Configuration configuration = {
        .function    = [&]( void* )
        {
            if ( queue.receive( 100 ).has_value() )
            {
                ++received;
                processed.give();
            }
        },
        .interval_ms = 0,
        .settings    = { .priority = 5 } };

    TEST_ASSERT_TRUE( task.start( configuration ) );
    task.resume();

    TEST_ASSERT_TRUE( queue.send( 1, 0 ) );
    TEST_ASSERT_TRUE( processed.take( 100 ) );

    // pause() returns once the run in progress has finished its receive timeout
    TickType_t start = ::xTaskGetTickCount();
    task.pause();
    TEST_ASSERT_LESS_THAN_UINT32( pdMS_TO_TICKS( 200 ), ::xTaskGetTickCount() - start );

    // Nothing is taken from the queue while paused
    TEST_ASSERT_TRUE( queue.send( 2, 0 ) );
    TEST_ASSERT_FALSE( processed.take( 150 ) );
    TEST_ASSERT_EQUAL( 1, received.load() );

    task.resume();
    TEST_ASSERT_TRUE( processed.take( 100 ) );
    TEST_ASSERT_EQUAL( 2, received.load() );

    task.pause();
}

TEST_CASE( "Task methods fail before start", "[esp32sys][task]" )
{
    esp32sys::Task task;

    TEST_ASSERT_FALSE( task.pause() );
    TEST_ASSERT_FALSE( task.pause_nowait() );
    TEST_ASSERT_FALSE( task.resume() );
    TEST_ASSERT_FALSE( task.resume_nowait() );
    TEST_ASSERT_FALSE( task.stop() );
}

TEST_CASE( "Task start fails while started and works again after stop", "[esp32sys][task]" )
{
    std::atomic<int> runs( 0 );

    esp32sys::Task task;

    TEST_ASSERT_TRUE( task.start( { .function = [&]( void* ) { ++runs; }, .interval_ms = 10 } ) );

    // A second start would silently ignore its configuration, so it fails
    TEST_ASSERT_FALSE( task.start( { .interval_ms = 1000 } ) );

    // After stop, a new configuration applies: no function, so no runs
    TEST_ASSERT_TRUE( task.stop() );
    TEST_ASSERT_TRUE( task.start( { .interval_ms = 10 } ) );
    TEST_ASSERT_TRUE( task.resume() );
    ::vTaskDelay( pdMS_TO_TICKS( 100 ) );
    TEST_ASSERT_EQUAL( 0, runs.load() );
}

TEST_CASE( "Task pause from the run function takes effect after the run", "[esp32sys][task]" )
{
    esp32sys::BinarySemaphore paused_from_run;
    std::atomic<int>          runs( 0 );

    esp32sys::Task task;

    const esp32sys::Task::Configuration configuration = {
        .function    = [&]( void* )
        {
            if ( ++runs == 3 )
            {
                // Must return rather than wait for itself
                task.pause();
                paused_from_run.give();
            }
        },
        .interval_ms = 10,
        .settings    = { .priority = 5 } };

    TEST_ASSERT_TRUE( task.start( configuration ) );
    task.resume_nowait();

    TEST_ASSERT_TRUE( paused_from_run.take( 500 ) );

    // No further runs once paused
    ::vTaskDelay( pdMS_TO_TICKS( 100 ) );
    TEST_ASSERT_EQUAL( 3, runs.load() );

    // Resumes normally afterwards
    TEST_ASSERT_TRUE( task.resume() );
    ::vTaskDelay( pdMS_TO_TICKS( 100 ) );
    TEST_ASSERT_GREATER_THAN( 3, runs.load() );
}

TEST_CASE( "Task stop waits for the run and allows a restart", "[esp32sys][task]" )
{
    esp32sys::Queue<int>      queue( 4 );
    esp32sys::BinarySemaphore processed;

    esp32sys::Task task;

    const esp32sys::Task::Configuration configuration = {
        .function    = [&]( void* )
        {
            if ( queue.receive( 100 ).has_value() )
                processed.give();
        },
        .interval_ms = 0,
        .settings    = { .priority = 5 } };

    TEST_ASSERT_TRUE( task.start( configuration ) );
    TEST_ASSERT_TRUE( task.resume() );
    TEST_ASSERT_TRUE( queue.send( 1, 0 ) );
    TEST_ASSERT_TRUE( processed.take( 100 ) );

    // The run function is blocked in its receive: stop returns once that times out
    TickType_t start = ::xTaskGetTickCount();
    TEST_ASSERT_TRUE( task.stop() );
    TEST_ASSERT_LESS_THAN_UINT32( pdMS_TO_TICKS( 200 ), ::xTaskGetTickCount() - start );

    // Stopped: no task to send requests to, and nothing is received
    TEST_ASSERT_FALSE( task.resume() );
    TEST_ASSERT_TRUE( queue.send( 2, 0 ) );
    TEST_ASSERT_FALSE( processed.take( 150 ) );

    // Started again, it picks up where it left off
    TEST_ASSERT_TRUE( task.start( configuration ) );
    TEST_ASSERT_TRUE( task.resume() );
    TEST_ASSERT_TRUE( processed.take( 100 ) );
}

TEST_CASE( "Task stop from the run function takes effect after the run", "[esp32sys][task]" )
{
    std::atomic<int> runs( 0 );

    esp32sys::Task task;

    const esp32sys::Task::Configuration configuration = {
        .function    = [&]( void* )
        {
            if ( ++runs == 3 )
                task.stop();
        },
        .interval_ms = 10,
        .settings    = { .priority = 5 } };

    TEST_ASSERT_TRUE( task.start( configuration ) );
    task.resume_nowait();

    ::vTaskDelay( pdMS_TO_TICKS( 200 ) );

    TEST_ASSERT_EQUAL( 3, runs.load() );
    TEST_ASSERT_FALSE( task.resume() );
    TEST_ASSERT_TRUE( task.start( configuration ) );
}

TEST_CASE( "Task destructor waits for the run in progress", "[esp32sys][task]" )
{
    esp32sys::BinarySemaphore entered;
    esp32sys::BinarySemaphore release;
    std::atomic<bool>         finished( false );

    {
        esp32sys::Task task;

        const esp32sys::Task::Configuration configuration = {
            .function    = [&]( void* )
            {
                entered.give();

                if ( release.take( 500 ) )
                    finished = true;
            },
            .interval_ms = 0,
            .settings    = { .priority = 5 } };

        TEST_ASSERT_TRUE( task.start( configuration ) );
        task.resume_nowait();
        TEST_ASSERT_TRUE( entered.take( 100 ) );

        // Lets the run finish 100 ms from now, while the destructor waits
        TEST_ASSERT_EQUAL( pdPASS, ::xTaskCreate( give_after_100ms, "release", 2048, &release, 5, nullptr ) );
    }

    TEST_ASSERT_TRUE( finished.load() );
}
