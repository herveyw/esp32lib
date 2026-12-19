/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "freertos/FreeRTOS.h"

#include <cstdint>

#include "esp32sys/task.h"
#include "esp32sys/timeout.h"

namespace esp32sys
{
enum
{
    TASK_PAUSE   = 1, // Request and state: paused between runs
    TASK_RESUME  = 2, // Request and state: running
    TASK_STOP    = 3, // Request: leave the run loop and delete the task
    TASK_STOPPED = 4  // State: not started, or stopped and no longer using this object
};

// How often the waiting methods check whether the task has reached a state
#define STATE_POLL_MS 50

Task::Task()
    : _configuration(),
      _handle( nullptr ),
      _params( { this, nullptr } ),
      _state( TASK_STOPPED )
{
}

Task::~Task()
{
    stop();
}

bool Task::start( const Configuration& configuration, void* arg )
{
    if ( ::xPortInIsrContext() || !_lock.valid() )
        return false;

    LockGuard guard( _lock );

    // Already started, or a task stopped from its run function may still be
    // on its way out: either way it may be using _configuration
    if ( _handle != nullptr || _state != TASK_STOPPED )
        return false;

    _configuration = configuration;

    if ( _configuration.settings.stack_size < MinStacksize )
        _configuration.settings.stack_size = MinStacksize;

    _params.arg = arg;
    _state      = TASK_PAUSE;

    TaskHandle_t handle = nullptr;

    if ( ::xTaskCreatePinnedToCore( Task::run,
                                    "Task::run",
                                    _configuration.settings.stack_size,
                                    &_params,
                                    _configuration.settings.priority,
                                    &handle,
                                    _configuration.settings.affinity ) != pdPASS )
    {
        _state = TASK_STOPPED;
        return false;
    }

    _handle = handle;

    return true;
}

bool Task::stop()
{
    return request_state( TASK_STOP, true );
}

bool Task::pause()
{
    return request_state( TASK_PAUSE, true );
}

bool Task::pause_nowait()
{
    return request_state( TASK_PAUSE, false );
}

bool Task::resume()
{
    return request_state( TASK_RESUME, true );
}

bool Task::resume_nowait()
{
    return request_state( TASK_RESUME, false );
}

bool Task::request_state( uint32_t state, bool wait )
{
    // Without a valid lock the task was never started
    if ( ::xPortInIsrContext() || !_lock.valid() )
        return false;

    TaskHandle_t handle;

    {
        // Holding the lock keeps the task from deleting itself (see run())
        // between reading the handle and notifying it
        LockGuard guard( _lock );

        if ( ( handle = _handle ) == nullptr )
            return false;

        ::xTaskNotify( handle, state, eSetValueWithOverwrite );
    }

    // Called from the run function: the request takes effect when the run returns,
    // so waiting for it here would never end
    if ( !wait || handle == ::xTaskGetCurrentTaskHandle() )
        return true;

    uint32_t target = ( state == TASK_STOP ) ? (uint32_t)TASK_STOPPED : state;

    // Also give up if the task stops for another reason
    while ( _state != target && _state != TASK_STOPPED )
    {
        ::vTaskDelay( to_ticks( STATE_POLL_MS ) );
    }

    return true;
}

void Task::run( void* object )
{
    Task::TaskParams* params = (Task::TaskParams*)object;
    Task*             self   = params->task;
    uint32_t          state;

    do
    {
        // This puts the task in the 'Blocked' state (0% CPU usage)
        ::xTaskNotifyWait( 0x00000000,      // Don't clear bits on entry
                           0x00000000,      // Don't clear bits on exit */
                           &state,          // Signal delivery
                           portMAX_DELAY ); // Wait forever until notified
        self->_state = state;

        while ( self->_state == TASK_RESUME )
        {
            if ( self->_configuration.function != nullptr )
                self->_configuration.function( params->arg );

            if ( self->_configuration.interval_ms != 0 )
                ::vTaskDelay( to_ticks( self->_configuration.interval_ms ) );

            // Check if a pause or stop was requested while we were running.
            // With a 0 timeout this only reads the current state: any wait
            // here would be added to every run, a full tick even for an
            // interval of 0.
            ::xTaskNotifyWait( 0x00000000, // Don't clear bits on entry
                               0x00000000, // Don't clear bits on exit
                               &state,
                               0 );
            self->_state = state;
        }
    } while ( self->_state != TASK_STOP );

    // Clear the handle, under the lock, so no request can notify this task
    // once it is deleted. Then report TASK_STOPPED: once stop() sees that
    // state its caller may destroy this object, so nothing here may touch
    // self afterwards.
    {
        LockGuard guard( self->_lock );
        self->_handle = nullptr;
    }

    self->_state = TASK_STOPPED;

    ::vTaskDelete( nullptr );
}
} // namespace esp32sys
