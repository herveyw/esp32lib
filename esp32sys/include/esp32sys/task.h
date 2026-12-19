/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <functional>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp32sys/mutex.h"

namespace esp32sys
{

/**
 * @brief A FreeRTOS task that calls a function repeatedly while it is resumed.
 *
 * start() creates the task, paused, from a Configuration; resume() starts
 * calling the run function, and pause() stops it between runs. stop() ends
 * the FreeRTOS task, after which start() can create it again, with the same
 * or a different configuration. After each run the task waits for the
 * configured interval, then checks for a pause or stop request.
 *
 * pause(), resume() and stop() may be called from the run function itself:
 * they then return at once, and the request takes effect when the run
 * returns.
 *
 * @code
 * task.start( { .function    = receive,
 *               .interval_ms = 0,
 *               .settings    = { .affinity = 1, .priority = 5 } },
 *             this );
 * task.resume();
 * @endcode
 */
class Task
{
  public:
    /** @brief Smallest stack size, in bytes; start() raises smaller sizes to this. */
    static constexpr uint32_t MinStacksize = 2048;

    /**
     * @brief How the FreeRTOS task is created: core, priority and stack.
     *
     * Shared by everything that owns a Task (for example EventDispatcher's
     * Configuration), so these settings are declared once. Same rules as
     * Configuration: every member has a default, members in alphabetical
     * order, designated initializers only.
     */
    struct Settings
    {
        /** @brief Core to run on, or tskNO_AFFINITY to run on either core. */
        BaseType_t affinity = tskNO_AFFINITY;

        /** @brief FreeRTOS priority. */
        uint32_t priority = 1;

        /** @brief Stack size in bytes; start() raises it to at least MinStacksize. */
        uint32_t stack_size = MinStacksize;
    };

    /**
     * @brief What the task runs, and how start() creates it.
     *
     * Every member has a default, so name only the ones that differ, with
     * designated initializers (see the example on Task). Members are in
     * alphabetical order, the order designated initializers must follow.
     * Keep it that way, and give any new member a default, so existing
     * initializers keep compiling. Don't initialize it positionally: adding
     * a member would silently shift the values.
     */
    struct Configuration
    {
        /**
         * @brief Called on each run, in the task's context, with the
         * argument given to start().
         */
        std::function<void( void* )> function = nullptr;

        /**
         * @brief Milliseconds to wait after each run; 0 for no wait. Rounded
         * up to whole ticks (see to_ticks()), so a non-zero interval is
         * never a busy loop.
         * @note With an interval of 0, the run function must block on
         * something itself (a queue or semaphore, with a finite
         * timeout so pause() and stop() can take effect). Otherwise the task
         * runs continuously and starves lower-priority tasks on its core,
         * including the idle task.
         * @note A delay after each run, not a fixed period: the time between
         * runs is the interval plus the run's own duration.
         */
        uint32_t interval_ms = 100;

        /** @brief How the FreeRTOS task is created. */
        Settings settings = {};
    };

    /**
     * @brief Construct a stopped task.
     * @note No FreeRTOS task exists until start() is called.
     */
    Task();

    /**
     * @brief Stop the task, if it was started, waiting for the run in
     * progress to return (see stop()).
     * @note Must not be called from the run function, that is, a task must
     * not destroy its own Task object: stop() can't wait there, and the task
     * would go on using the destroyed object.
     */
    ~Task();

    Task( const Task& )            = delete;
    Task& operator=( const Task& ) = delete;

    Task( Task&& other )            = delete;
    Task& operator=( Task&& other ) = delete;

    /**
     * @brief Create the FreeRTOS task, in the paused state.
     * @param[in] configuration How to create and run the task; copied.
     * @param[in] arg Argument passed to the run function on every run.
     * @return true if the task was created; false if called from an ISR, if
     * the task is already started (the configuration is not applied), if a
     * stop requested from the run function has not finished yet, or if
     * FreeRTOS could not create it or this object's mutex (out of memory).
     * @note Call resume() to start running. Can be called again after stop().
     */
    bool start( const Configuration& configuration, void* arg = nullptr );

    /**
     * @brief Stop the task: it leaves its run loop and deletes itself.
     * @return true if the stop was requested; false if called from an ISR or
     * the task is not started.
     * @note From another task, waits until the task has stopped: for the run
     * in progress to return, then polling every 50 ms. When it returns the
     * task no longer uses this object, which may then be destroyed.
     * @note From the run function, returns at once; the task stops when the
     * run returns.
     */
    bool stop();

    /**
     * @brief Ask the task to pause, and wait until it has.
     * @return true if the pause was requested; false if called from an ISR or
     * the task is not started.
     * @note From another task, waits for the run in progress to return, then
     * polls every 50 ms. From the run function, returns at once; the task
     * pauses when the run returns.
     */
    bool pause();

    /**
     * @brief Ask the task to pause after the run in progress, without waiting.
     * @return true if the pause was requested; false if called from an ISR or
     * the task is not started.
     */
    bool pause_nowait();

    /**
     * @brief Resume the task, and wait until it is running.
     * @return true if the resume was requested; false if called from an ISR
     * or the task is not started.
     * @note Polls every 50 ms, so it can take up to 50 ms to return. Use
     * resume_nowait() where that matters.
     */
    bool resume();

    /**
     * @brief Resume the task without waiting for it to start running.
     * @return true if the resume was requested; false if called from an ISR
     * or the task is not started.
     */
    bool resume_nowait();

  private:
    struct TaskParams
    {
        Task* task;
        void* arg;
    };

    Configuration         _configuration; // set by start() while stopped; read by the task
    TaskHandle_t          _handle;        // guarded by _lock; cleared by the task when it stops
    Mutex                 _lock;          // guards _handle
    TaskParams            _params;        // passed to run()
    std::atomic<uint32_t> _state;         // TASK_* state, written by the task

    /**
     * @brief Ask the task to change state, and optionally wait until it has.
     * @param[in] state TASK_PAUSE, TASK_RESUME or TASK_STOP.
     * @param[in] wait Wait for the task to reach the requested state.
     * @return false if called from an ISR or the task is not started.
     * @note Never waits when called from the run function.
     */
    bool request_state( uint32_t state, bool wait );

    /**
     * @brief The FreeRTOS task function: waits for requests and calls the
     * run function.
     * @param[in] object The TaskParams for this task.
     */
    static void run( void* object );
};

} // namespace esp32sys