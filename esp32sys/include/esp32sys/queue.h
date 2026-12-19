/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <optional>
#include <type_traits>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "esp32sys/timeout.h"

namespace esp32sys
{

/**
 * @brief Wrapper around a FreeRTOS queue of fixed-size items.
 *
 * Items are copied into the queue on send and copied out on receive, so the
 * caller never holds a pointer into queue storage and alignment of T is not
 * a concern.
 *
 * Task-context methods return false / std::nullopt when called from an ISR;
 * use the *_from_isr variants there and pass the resulting task_woken flag
 * to portYIELD_FROM_ISR() at the end of the handler.
 *
 * @tparam T The item type. Must be trivially copyable and default constructible.
 */
template <typename T>
class Queue
{
    static_assert( std::is_trivially_copyable<T>::value, "Queue items are copied bytewise" );
    static_assert( std::is_default_constructible<T>::value, "Queue items are received into a default constructed T" );

  public:
    /**
     * @brief Construct a new Queue object.
     *
     * @param length The maximum number of items the queue can hold (at least 1).
     */
    explicit Queue( size_t length = 16 )
        : _handle( ::xQueueCreate( length < 1 ? 1 : length, sizeof( T ) ) )
    {
    }

    /**
     * @brief Destroy the Queue object.
     */
    ~Queue()
    {
        if ( _handle )
            ::vQueueDelete( _handle );
    }

    // Delete copy and move constructors and assignment operators
    Queue( const Queue& )            = delete;
    Queue& operator=( const Queue& ) = delete;

    Queue( Queue&& )            = delete;
    Queue& operator=( Queue&& ) = delete;

    /**
     * @brief Returns true if the queue was created successfully.
     */
    bool valid() const
    {
        return _handle != nullptr;
    }

    /**
     * @brief Copies an item to the back of the queue.
     *
     * @param item The item to send.
     * @param timeout_ms Milliseconds to wait for space to become available; 0
     * (the default) doesn't wait; WaitForever waits until there is space.
     * @return true if the item was queued, false on timeout or misuse.
     */
    bool send( const T& item, uint32_t timeout_ms = 0 )
    {
        if ( _handle == nullptr || ::xPortInIsrContext() )
            return false;

        return ::xQueueSendToBack( _handle, &item, to_ticks( timeout_ms ) ) == pdTRUE;
    }

    /**
     * @brief Copies an item to the back of the queue from an ISR.
     *
     * @param item The item to send.
     * @param task_woken Set to pdTRUE if a higher priority task was woken. May be nullptr.
     * @return true if the item was queued, false if the queue was full or on misuse.
     */
    bool send_from_isr( const T& item, BaseType_t* task_woken )
    {
        if ( _handle == nullptr || !::xPortInIsrContext() )
            return false;

        return ::xQueueSendToBackFromISR( _handle, &item, task_woken ) == pdTRUE;
    }

    /**
     * @brief Replaces the item in a queue of length 1 (mailbox), or queues it if empty.
     *
     * Only valid for queues constructed with length 1.
     *
     * @param item The item to write.
     * @return true if the item was written, false on misuse.
     */
    bool overwrite( const T& item )
    {
        if ( _handle == nullptr || ::xPortInIsrContext() )
            return false;

        return ::xQueueOverwrite( _handle, &item ) == pdTRUE;
    }

    /**
     * @brief Removes and returns the item at the front of the queue.
     *
     * @param timeout_ms Milliseconds to wait for an item to become available;
     * 0 (the default) doesn't wait; WaitForever waits until there is one.
     * @return The item, or std::nullopt on timeout or misuse.
     */
    std::optional<T> receive( uint32_t timeout_ms = 0 )
    {
        if ( _handle == nullptr || ::xPortInIsrContext() )
            return std::nullopt;

        T item;

        if ( ::xQueueReceive( _handle, &item, to_ticks( timeout_ms ) ) != pdTRUE )
            return std::nullopt;

        return item;
    }

    /**
     * @brief Removes and returns the item at the front of the queue from an ISR.
     *
     * @param task_woken Set to pdTRUE if a higher priority task was woken. May be nullptr.
     * @return The item, or std::nullopt if the queue was empty or on misuse.
     */
    std::optional<T> receive_from_isr( BaseType_t* task_woken )
    {
        if ( _handle == nullptr || !::xPortInIsrContext() )
            return std::nullopt;

        T item;

        if ( ::xQueueReceiveFromISR( _handle, &item, task_woken ) != pdTRUE )
            return std::nullopt;

        return item;
    }

    /**
     * @brief Returns the item at the front of the queue without removing it.
     *
     * @param timeout_ms Milliseconds to wait for an item to become available;
     * 0 (the default) doesn't wait; WaitForever waits until there is one.
     * @return The item, or std::nullopt on timeout or misuse.
     */
    std::optional<T> peek( uint32_t timeout_ms = 0 )
    {
        if ( _handle == nullptr || ::xPortInIsrContext() )
            return std::nullopt;

        T item;

        if ( ::xQueuePeek( _handle, &item, to_ticks( timeout_ms ) ) != pdTRUE )
            return std::nullopt;

        return item;
    }

    /**
     * @brief Returns the number of items currently in the queue.
     */
    size_t count() const
    {
        if ( _handle == nullptr )
            return 0;

        return ::xPortInIsrContext() ? ::uxQueueMessagesWaitingFromISR( _handle )
                                     : ::uxQueueMessagesWaiting( _handle );
    }

    /**
     * @brief Discards all items in the queue.
     */
    void reset()
    {
        if ( _handle != nullptr && !::xPortInIsrContext() )
            ::xQueueReset( _handle );
    }

  private:
    QueueHandle_t _handle;
};

} // namespace esp32sys
