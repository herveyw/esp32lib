/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cassert>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp32sys/timeout.h"

namespace esp32sys
{

/**
 * @brief Wrapper around FreeRTOS mutex semaphore.
 *
 * This class provides a C++ wrapper for FreeRTOS mutexes, ensuring simplified
 * resource management and type safety.
 */
class Mutex
{
  public:
    /**
     * @brief Construct a new Mutex object.
     */
    Mutex()
    : _mutex( xSemaphoreCreateMutex() )
    {
    }

    /**
     * @brief Destroy the Mutex object.
     */
    ~Mutex()
    {
        if ( _mutex )
        {
            vSemaphoreDelete( _mutex );
        }
    }

    /**
     * @brief Whether the FreeRTOS mutex was created.
     *
     * @return true if the mutex can be used; false if creating it failed (out
     * of memory), in which case lock() and unlock() do nothing and try_lock()
     * returns false.
     * @note Owners check this before relying on the mutex, typically in their
     * start method, which then fails: a LockGuard asserts it.
     */
    bool valid() const
    {
        return _mutex != nullptr;
    }

    /**
     * @brief Locks the mutex.
     *
     * Blocks the current task until the mutex is available (indefinite wait).
     */
    void lock()
    {
        if ( _mutex )
        {
            xSemaphoreTake( _mutex, portMAX_DELAY );
        }
    }

    /**
     * @brief Tries to lock the mutex without blocking.
     *
     * @return true if the lock was acquired, false otherwise.
     */
    bool try_lock()
    {
        if ( _mutex )
        {
            return xSemaphoreTake( _mutex, 0 ) == pdTRUE;
        }
        return false;
    }

    /**
     * @brief Unlocks the mutex.
     */
    void unlock()
    {
        if ( _mutex )
        {
            xSemaphoreGive( _mutex );
        }
    }

    // Delete copy constructor and assignment operator to prevent copying
    Mutex( const Mutex& )            = delete;
    Mutex& operator=( const Mutex& ) = delete;

  private:
    SemaphoreHandle_t _mutex;
};

/**
 * @brief Wrapper around FreeRTOS binary semaphore.
 */
class BinarySemaphore
{
  public:
    /**
     * @brief Construct a new Binary Semaphore object.
     */
    BinarySemaphore()
    : _semaphore( xSemaphoreCreateBinary() )
    {
    }

    /**
     * @brief Destroy the Binary Semaphore object.
     */
    ~BinarySemaphore()
    {
        if ( _semaphore )
        {
            vSemaphoreDelete( _semaphore );
        }
    }

    /**
     * @brief Whether the FreeRTOS semaphore was created.
     *
     * @return true if the semaphore can be used; false if creating it failed
     * (out of memory), in which case take() returns false and give() does
     * nothing.
     */
    bool valid() const
    {
        return _semaphore != nullptr;
    }

    /**
     * @brief Takes the semaphore.
     *
     * @param timeout_ms Milliseconds to wait for the semaphore to become
     * available; 0 doesn't wait; WaitForever (the default) waits until it is
     * given.
     * @return true if the semaphore was taken; false on timeout, if called
     * from an ISR, or if the semaphore isn't valid().
     */
    bool take( uint32_t timeout_ms = WaitForever )
    {
        if ( _semaphore == nullptr || ::xPortInIsrContext() )
            return false;

        return xSemaphoreTake( _semaphore, to_ticks( timeout_ms ) ) == pdTRUE;
    }

    /**
     * @brief Gives the semaphore.
     *
     * @return true if the semaphore was given; false if it was already given
     * (a binary semaphore holds one give), if called from an ISR (use
     * give_from_isr()), or if the semaphore isn't valid().
     */
    bool give()
    {
        if ( _semaphore == nullptr || ::xPortInIsrContext() )
            return false;

        return xSemaphoreGive( _semaphore ) == pdTRUE;
    }

    /**
     * @brief Gives the semaphore from an ISR.
     *
     * @param[out] task_woken Set to pdTRUE if giving woke a task of higher
     * priority than the interrupted one; the caller then calls
     * portYIELD_FROM_ISR(). May be nullptr.
     * @return true if the semaphore was given; false if it was already given,
     * if not called from an ISR (use give()), or if the semaphore isn't
     * valid().
     */
    bool give_from_isr( BaseType_t* task_woken )
    {
        if ( _semaphore == nullptr || !::xPortInIsrContext() )
            return false;

        return xSemaphoreGiveFromISR( _semaphore, task_woken ) == pdTRUE;
    }

    // Delete copy constructor and assignment operator
    BinarySemaphore( const BinarySemaphore& )            = delete;
    BinarySemaphore& operator=( const BinarySemaphore& ) = delete;

  private:
    SemaphoreHandle_t _semaphore;
};

/**
 * @brief RAII-style lock guard.
 *
 * Acquires the mutex on construction and releases it on destruction.
 * Prevents deadlocks due to forgotten unlocks.
 *
 * @note The mutex must be valid(): a mutex whose creation failed locks
 * nothing, so the constructor asserts it. Check valid() first wherever an
 * object may hold such a mutex.
 */
class LockGuard
{
  public:
    /**
     * @brief Construct a new Lock Guard object.
     *
     * @param[in] m The mutex to lock; must be valid().
     */
    explicit LockGuard( Mutex& m )
        : _mutex( m )
    {
        assert( _mutex.valid() );
        _mutex.lock();
    }

    /**
     * @brief Destroy the Lock Guard object.
     *
     * Unlocks the associated mutex.
     */
    ~LockGuard()
    {
        _mutex.unlock();
    }

    // Delete copy constructor and assignment operator
    LockGuard( const LockGuard& )            = delete;
    LockGuard& operator=( const LockGuard& ) = delete;

  private:
    Mutex& _mutex;
};

} // namespace esp32sys

