/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstddef>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gptimer.h"
#include "esp_heap_caps.h"
#include "unity.h"

#include "esp32sys/mutex.h"
#include "esp32sys/task.h"

namespace
{
struct ContentionArgs
{
    esp32sys::Mutex*           mutex;
    esp32sys::BinarySemaphore* done;
    bool                       acquired;
};

void try_lock_from_other_task( void* arg )
{
    auto* args = static_cast<ContentionArgs*>( arg );

    args->acquired = args->mutex->try_lock();

    if ( args->acquired )
        args->mutex->unlock();

    args->done->give();

    ::vTaskDelete( nullptr );
}

void give_after_delay( void* arg )
{
    ::vTaskDelay( pdMS_TO_TICKS( 20 ) );

    static_cast<esp32sys::BinarySemaphore*>( arg )->give();

    ::vTaskDelete( nullptr );
}

// Passed to the GPTimer alarm callback, which runs in an ISR
struct IsrGive
{
    esp32sys::BinarySemaphore* semaphore = nullptr;
    volatile bool              in_isr    = false;
    volatile bool              given     = true;  // give() from the ISR
    volatile bool              taken     = true;  // take() from the ISR
    volatile bool              given_isr = false; // give_from_isr()
};

bool give_on_alarm( gptimer_handle_t, const gptimer_alarm_event_data_t*, void* context )
{
    auto*      isr_give   = static_cast<IsrGive*>( context );
    BaseType_t task_woken = pdFALSE;

    isr_give->in_isr    = ::xPortInIsrContext();
    isr_give->given     = isr_give->semaphore->give();
    isr_give->taken     = isr_give->semaphore->take( 0 );
    isr_give->given_isr = isr_give->semaphore->give_from_isr( &task_woken );

    return task_woken == pdTRUE;
}

// Allocates the internal heap FreeRTOS creates its objects in until almost
// nothing is left, so the next semaphore can't be created; the destructor
// frees it all again. Keep the exhausted window short and assert nothing in
// it: other tasks can't allocate meanwhile.
class HeapExhauster
{
  public:
    HeapExhauster()
    {
        while ( _count < MaxBlocks )
        {
            size_t largest = ::heap_caps_get_largest_free_block( Caps );

            if ( largest == 0 )
                break;

            void* block = ::heap_caps_malloc( largest, Caps );

            if ( block == nullptr )
                break;

            _blocks[_count++] = block;
        }
    }

    ~HeapExhauster()
    {
        for ( size_t i = 0; i < _count; ++i )
            ::heap_caps_free( _blocks[i] );
    }

    HeapExhauster( const HeapExhauster& )            = delete;
    HeapExhauster& operator=( const HeapExhauster& ) = delete;

  private:
    static constexpr uint32_t Caps      = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    static constexpr size_t   MaxBlocks = 256;

    // Static: the test task's stack is small
    static inline void* _blocks[MaxBlocks] = {};
    size_t              _count             = 0;
};
} // namespace

TEST_CASE( "Mutex try_lock fails while held", "[esp32sys][mutex]" )
{
    esp32sys::Mutex mutex;

    TEST_ASSERT_TRUE( mutex.valid() );

    mutex.lock();
    TEST_ASSERT_FALSE( mutex.try_lock() );
    mutex.unlock();

    TEST_ASSERT_TRUE( mutex.try_lock() );
    mutex.unlock();
}

TEST_CASE( "Mutex blocks another task while held", "[esp32sys][mutex]" )
{
    esp32sys::Mutex           mutex;
    esp32sys::BinarySemaphore done;
    ContentionArgs            args = { &mutex, &done, true };

    mutex.lock();

    TEST_ASSERT_EQUAL( pdPASS, ::xTaskCreate( try_lock_from_other_task, "contender", 2048, &args, 5, nullptr ) );
    TEST_ASSERT_TRUE( done.take( 100 ) );
    TEST_ASSERT_FALSE( args.acquired );

    mutex.unlock();
}

TEST_CASE( "LockGuard releases the mutex at end of scope", "[esp32sys][mutex]" )
{
    esp32sys::Mutex mutex;

    {
        esp32sys::LockGuard guard( mutex );
        TEST_ASSERT_FALSE( mutex.try_lock() );
    }

    TEST_ASSERT_TRUE( mutex.try_lock() );
    mutex.unlock();
}

TEST_CASE( "BinarySemaphore starts empty and holds one give", "[esp32sys][semaphore]" )
{
    esp32sys::BinarySemaphore semaphore;

    TEST_ASSERT_TRUE( semaphore.valid() );
    TEST_ASSERT_FALSE( semaphore.take( 0 ) );

    semaphore.give();
    semaphore.give(); // binary: a second give is not counted

    TEST_ASSERT_TRUE( semaphore.take( 0 ) );
    TEST_ASSERT_FALSE( semaphore.take( 0 ) );
}

TEST_CASE( "BinarySemaphore take waits for a give from another task", "[esp32sys][semaphore]" )
{
    esp32sys::BinarySemaphore semaphore;

    TEST_ASSERT_EQUAL( pdPASS, ::xTaskCreate( give_after_delay, "giver", 2048, &semaphore, 5, nullptr ) );
    TEST_ASSERT_TRUE( semaphore.take( 200 ) );
}

TEST_CASE( "Mutex, BinarySemaphore and Task report a failed creation", "[esp32sys][mutex][semaphore]" )
{
    bool mutex_valid     = true;
    bool try_locked      = true;
    bool semaphore_valid = true;
    bool taken           = true;
    bool task_started    = true;
    bool task_stopped    = true;

    {
        HeapExhauster exhauster;

        // Destroyed before the exhauster frees the heap
        esp32sys::Mutex           mutex;
        esp32sys::BinarySemaphore semaphore;
        esp32sys::Task            task;

        mutex_valid = mutex.valid();
        try_locked  = mutex.try_lock();
        mutex.lock(); // must return at once
        mutex.unlock();

        semaphore_valid = semaphore.valid();
        semaphore.give();
        taken = semaphore.take( 0 );

        task_started = task.start( {} );
        task_stopped = task.stop();
    }

    TEST_ASSERT_FALSE( mutex_valid );
    TEST_ASSERT_FALSE( try_locked );
    TEST_ASSERT_FALSE( semaphore_valid );
    TEST_ASSERT_FALSE( taken );
    TEST_ASSERT_FALSE( task_started );
    TEST_ASSERT_FALSE( task_stopped );
}

TEST_CASE( "BinarySemaphore give reports an existing give", "[esp32sys][semaphore]" )
{
    esp32sys::BinarySemaphore semaphore;

    TEST_ASSERT_TRUE( semaphore.give() );
    TEST_ASSERT_FALSE( semaphore.give() );
}

TEST_CASE( "BinarySemaphore give_from_isr refuses task context", "[esp32sys][semaphore]" )
{
    esp32sys::BinarySemaphore semaphore;
    BaseType_t                task_woken = pdFALSE;

    TEST_ASSERT_FALSE( semaphore.give_from_isr( &task_woken ) );
    TEST_ASSERT_FALSE( semaphore.take( 0 ) );
}

TEST_CASE( "BinarySemaphore task methods refuse an ISR, give_from_isr works there", "[esp32sys][semaphore]" )
{
    esp32sys::BinarySemaphore semaphore;
    IsrGive                   isr_give;
    isr_give.semaphore = &semaphore;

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
    callbacks.on_alarm                  = give_on_alarm;
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_register_event_callbacks( timer, &callbacks, &isr_give ) );

    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count            = 1000;
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_set_alarm_action( timer, &alarm ) );

    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_enable( timer ) );
    TEST_ASSERT_EQUAL( ESP_OK, ::gptimer_start( timer ) );

    bool taken = semaphore.take( 1000 );

    ::gptimer_stop( timer );
    ::gptimer_disable( timer );
    ::gptimer_del_timer( timer );

    TEST_ASSERT_TRUE( isr_give.in_isr );
    TEST_ASSERT_FALSE( isr_give.given );
    TEST_ASSERT_FALSE( isr_give.taken );
    TEST_ASSERT_TRUE( isr_give.given_isr );
    TEST_ASSERT_TRUE( taken );
}
