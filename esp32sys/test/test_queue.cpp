/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "unity.h"

#include "esp32sys/queue.h"

namespace
{
// A struct with an 8-byte aligned member, the case that motivated Queue over the removed RingBuffer
struct Sample
{
    uint32_t id;
    uint64_t timestamp;
};

void producer( void* arg )
{
    auto* queue = static_cast<esp32sys::Queue<int>*>( arg );

    for ( int i = 0; i < 5; i++ )
        queue->send( i, esp32sys::WaitForever );

    ::vTaskDelete( nullptr );
}
} // namespace

TEST_CASE( "Queue is valid after construction", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 4 );

    TEST_ASSERT_TRUE( queue.valid() );
    TEST_ASSERT_EQUAL( 0, queue.count() );
}

TEST_CASE( "Queue round-trips an 8-byte aligned struct", "[esp32sys][queue]" )
{
    esp32sys::Queue<Sample> queue( 4 );

    TEST_ASSERT_TRUE( queue.send( { 7, 123456789012ULL } ) );

    auto item = queue.receive( 0 );

    TEST_ASSERT_TRUE( item.has_value() );
    TEST_ASSERT_EQUAL_UINT32( 7, item->id );
    TEST_ASSERT_EQUAL_UINT64( 123456789012ULL, item->timestamp );
}

TEST_CASE( "Queue receive times out when empty", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 1 );

    TEST_ASSERT_FALSE( queue.receive( 0 ).has_value() );
}

TEST_CASE( "Queue preserves FIFO order", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 3 );

    TEST_ASSERT_TRUE( queue.send( 1 ) );
    TEST_ASSERT_TRUE( queue.send( 2 ) );
    TEST_ASSERT_TRUE( queue.send( 3 ) );

    TEST_ASSERT_EQUAL( 1, *queue.receive( 0 ) );
    TEST_ASSERT_EQUAL( 2, *queue.receive( 0 ) );
    TEST_ASSERT_EQUAL( 3, *queue.receive( 0 ) );
}

TEST_CASE( "Queue send fails when full", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 2 );

    TEST_ASSERT_TRUE( queue.send( 1, 0 ) );
    TEST_ASSERT_TRUE( queue.send( 2, 0 ) );
    TEST_ASSERT_FALSE( queue.send( 3, 0 ) );
    TEST_ASSERT_EQUAL( 2, queue.count() );
}

TEST_CASE( "Queue length 0 is clamped to 1", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 0 );

    TEST_ASSERT_TRUE( queue.valid() );
    TEST_ASSERT_TRUE( queue.send( 1, 0 ) );
    TEST_ASSERT_FALSE( queue.send( 2, 0 ) );
}

TEST_CASE( "Queue peek does not remove the item", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 2 );

    TEST_ASSERT_TRUE( queue.send( 42 ) );

    TEST_ASSERT_EQUAL( 42, *queue.peek() );
    TEST_ASSERT_EQUAL( 1, queue.count() );
    TEST_ASSERT_EQUAL( 42, *queue.receive( 0 ) );
    TEST_ASSERT_EQUAL( 0, queue.count() );
}

TEST_CASE( "Queue overwrite replaces the mailbox value", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> mailbox( 1 );

    TEST_ASSERT_TRUE( mailbox.overwrite( 1 ) );
    TEST_ASSERT_TRUE( mailbox.overwrite( 2 ) );

    TEST_ASSERT_EQUAL( 1, mailbox.count() );
    TEST_ASSERT_EQUAL( 2, *mailbox.receive( 0 ) );
}

TEST_CASE( "Queue reset discards all items", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 4 );

    queue.send( 1 );
    queue.send( 2 );
    queue.reset();

    TEST_ASSERT_EQUAL( 0, queue.count() );
    TEST_ASSERT_FALSE( queue.receive( 0 ).has_value() );
}

TEST_CASE( "Queue ISR methods refuse task context", "[esp32sys][queue]" )
{
    esp32sys::Queue<int> queue( 2 );
    BaseType_t           task_woken = pdFALSE;

    TEST_ASSERT_FALSE( queue.send_from_isr( 1, &task_woken ) );
    TEST_ASSERT_TRUE( queue.send( 1 ) );
    TEST_ASSERT_FALSE( queue.receive_from_isr( &task_woken ).has_value() );
    TEST_ASSERT_EQUAL( 1, queue.count() );
}

TEST_CASE( "Queue delivers items from another task in order", "[esp32sys][queue]" )
{
    // Queue shorter than the item count, so the producer must block on a full queue
    esp32sys::Queue<int> queue( 2 );

    TEST_ASSERT_EQUAL( pdPASS, ::xTaskCreate( producer, "producer", 2048, &queue, 5, nullptr ) );

    for ( int i = 0; i < 5; i++ )
    {
        auto item = queue.receive( 100 );

        TEST_ASSERT_TRUE( item.has_value() );
        TEST_ASSERT_EQUAL( i, *item );
    }
}
