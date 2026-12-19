/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>

#include "cppcore/disposable.h"

#include "esp32sys/eventsink.h"
#include "esp32sys/queue.h"
#include "esp32sys/task.h"
#include "esp32sys/timeout.h"

namespace esp32sys
{

/**
 * @brief Delivers events from a queue to a handler, on a task it owns.
 *
 * An EventSink that delivers on a task: driver callback ──► post() ──►
 * queue ──► dispatcher task ──► handler. Producers (driver callbacks, tasks
 * or ISRs) post events with the one post(), safe in both contexts; the
 * dispatcher's task takes them from the queue one at a time, in order, and
 * calls the handler with each.
 *
 * Event types that own resources (for example a pointer to a malloc'd
 * payload) define `void dispose()` (see cppcore::is_disposable), which the dispatcher
 * calls exactly once per event taken from the queue: after the handler
 * returns, or when the event is discarded undelivered (by purge() or the
 * destructor). Types without one, such as plain values, need nothing.
 *
 * Ownership: when post() succeeds the dispatcher owns the event and its
 * resources; when it fails nothing was queued and the caller still owns them.
 *
 * @code
 * struct Event
 * {
 *     uint8_t* data;
 *     void     dispose() { free( data ); data = nullptr; }   // called by the dispatcher
 * };
 *
 * EventDispatcher<Event> dispatcher( 16 );
 *
 * dispatcher.start( { .handler  = [this]( const Event& e ) { dispatch( e ); },
 *                     .settings = { .priority = 5 } } );
 *
 * if ( !dispatcher.post( event ) )   // from a driver callback
 *     event.dispose();               // not queued: still ours
 * @endcode
 *
 * @tparam T The event type. Copied bytewise through a FreeRTOS queue, so it
 * must be trivially copyable and default constructible (enforced by Queue).
 */
template <typename T>
class EventDispatcher : public EventSink<T>
{
  public:
    /**
     * @brief Called once per event, on the dispatcher's task.
     * @param[in] event The event; valid only for the duration of the call.
     */
    using Handler = std::function<void( const T& event )>;

    /**
     * @brief How start() runs the dispatcher.
     *
     * Every member has a default, so name only the ones that differ, with
     * designated initializers. Members are in alphabetical order, the order
     * designated initializers must follow; give any new member a default.
     */
    struct Configuration
    {
        /** @brief Called for each event; required. */
        Handler handler = nullptr;

        /**
         * @brief How long the task waits on the queue before checking for a
         * pause or stop request, in milliseconds.
         * @note Bounds how long pause() and stop() take when no events arrive.
         * 0 is raised to 1; WaitForever is rejected by start(), as pause() and
         * stop() would then never take effect.
         */
        uint32_t poll_timeout_ms = 100;

        /** @brief How the dispatcher's task is created: core, priority, stack. */
        Task::Settings settings = {};
    };

    /**
     * @brief Construct a stopped dispatcher with an empty queue.
     * @param[in] length Maximum number of queued events (at least 1).
     * @note Events can be posted before start(); they are delivered once it
     * runs.
     */
    explicit EventDispatcher( size_t length = 16 )
        : _queue( length )
    {
    }

    /**
     * @brief Stop the task, then dispose of any events still queued.
     * @note Must not be called from the handler.
     */
    ~EventDispatcher()
    {
        _task.stop();
        purge();
    }

    EventDispatcher( const EventDispatcher& )            = delete;
    EventDispatcher& operator=( const EventDispatcher& ) = delete;
    EventDispatcher( EventDispatcher&& )                 = delete;
    EventDispatcher& operator=( EventDispatcher&& )      = delete;

    /**
     * @brief Start the task and begin delivering events.
     * @param[in] configuration Handler and task settings; copied.
     * @return true if running; false if no handler was given, poll_timeout_ms
     * is WaitForever, the queue couldn't be created, the dispatcher is already
     * started, called from an ISR, or the task couldn't be created.
     * @note Can be called again after stop(), with the same or a different
     * configuration.
     */
    bool start( const Configuration& configuration )
    {
        // Checked first: copying the configuration may allocate
        if ( ::xPortInIsrContext() || !configuration.handler || configuration.poll_timeout_ms == WaitForever || !_queue.valid() || is_started() )
            return false;

        _configuration = configuration;

        _poll_ms = ( _configuration.poll_timeout_ms == 0 ) ? 1 : _configuration.poll_timeout_ms;

        // Interval 0: run_once() blocks on the queue itself, with a finite
        // timeout so pause() and stop() take effect
        if ( !_task.start( { .function    = [this]( void* ) { run_once(); },
                             .interval_ms = 0,
                             .settings    = _configuration.settings } ) )
            return false;

        _started = true;

        return _task.resume_nowait();
    }

    /**
     * @brief Stop delivering events and end the task. Queued events stay queued.
     * @return true if stopped; false if not started or called from an ISR.
     * @note From another task, waits for the handler in progress to return.
     * From the handler, returns at once; the task stops when it returns.
     */
    bool stop()
    {
        if ( ::xPortInIsrContext() || !_task.stop() )
            return false;

        _started = false;

        return true;
    }

    /**
     * @brief Stop delivering events, without ending the task. Queued events
     * stay queued.
     * @return true if paused; false if not started or called from an ISR.
     */
    bool pause()
    {
        if ( ::xPortInIsrContext() )
            return false;

        return _task.pause();
    }

    /**
     * @brief Resume delivering events after pause().
     * @return true if resumed; false if not started or called from an ISR.
     */
    bool resume()
    {
        if ( ::xPortInIsrContext() )
            return false;

        return _task.resume_nowait();
    }

    /**
     * @brief Whether start() succeeded and stop() hasn't been called since.
     * @return true if started.
     */
    bool is_started() const
    {
        return _started;
    }

    /**
     * @brief Queue an event, from a task or an ISR (EventSink::post()).
     * @param[in] event The event, copied into the queue.
     * @param[in] timeout_ms Milliseconds to wait for space, in task context;
     * 0 (the default) doesn't wait, which is what driver callbacks should use;
     * WaitForever waits until there is space. Rounded up to whole ticks (see
     * to_ticks()). Ignored in an ISR.
     * @return true if queued: the dispatcher now owns the event. false if the
     * queue was full (counted by dropped()): the caller still owns the event.
     * @note In an ISR, requests the task switch itself (portYIELD_FROM_ISR)
     * when posting woke a higher-priority task, such as the dispatcher's.
     */
    bool post( const T& event, uint32_t timeout_ms = 0 ) override
    {
        bool queued;

        if ( ::xPortInIsrContext() )
        {
            BaseType_t task_woken = pdFALSE;

            if ( ( queued = _queue.send_from_isr( event, &task_woken ) ) )
                portYIELD_FROM_ISR( task_woken );
        }
        else
        {
            // The queue converts the milliseconds, once
            queued = _queue.send( event, timeout_ms );
        }

        if ( !queued )
            _dropped.fetch_add( 1, std::memory_order_relaxed );

        return queued;
    }

    /**
     * @brief Dispose of every event currently queued, without delivering it.
     * @return The number of events this call discarded; 0 when called from an
     * ISR, which discards nothing.
     * @note Safe at any time. While the dispatcher is running, its task may
     * take some of the queued events first and deliver them as usual: each
     * event is either delivered or discarded, exactly once. dispose() may
     * then run on two tasks at once, for different events.
     */
    size_t purge()
    {
        // dispose() may free memory, which an ISR mustn't do
        if ( ::xPortInIsrContext() )
            return 0;

        size_t count = 0;

        while ( auto event = _queue.receive( 0 ) )
        {
            cppcore::dispose_if_disposable( *event );

            count++;
        }

        return count;
    }

    /**
     * @brief Number of events waiting to be delivered.
     * @return The queue's current count.
     * @note Safe from an ISR.
     */
    size_t pending() const
    {
        return _queue.count();
    }

    /**
     * @brief Number of events that couldn't be posted because the queue was full.
     * @return The count since construction.
     * @note Safe from an ISR.
     */
    uint32_t dropped() const
    {
        return _dropped.load( std::memory_order_relaxed );
    }

  private:
    /**
     * @brief One task run: wait up to the poll timeout for an event, deliver
     * it, then dispose of it.
     */
    void run_once()
    {
        if ( auto event = _queue.receive( _poll_ms ) )
        {
            _configuration.handler( *event );

            cppcore::dispose_if_disposable( *event );
        }
    }

    Configuration         _configuration;  // set by start() while stopped; read by the task
    uint32_t              _poll_ms    = 1; // poll_timeout_ms, at least 1
    Queue<T>              _queue;          // events waiting for the task
    std::atomic<uint32_t> _dropped  = 0;   // posts refused because the queue was full
    std::atomic<bool>     _started  = false;

    // Declared last, so it is destroyed first: the destructor also stops it
    // explicitly before discarding events
    Task _task;
};

} // namespace esp32sys
