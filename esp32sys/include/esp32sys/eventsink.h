/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>

namespace esp32sys
{

/**
 * @brief Something events of type T can be posted to.
 *
 * The receiving end of the event pattern: an event source (a component whose
 * driver callbacks or ISRs produce events) posts each event to the one sink it
 * was given, and the sink decides what happens to it: deliver it on a task
 * (EventDispatcher), queue it for the application to drain, record it for a
 * test, and so on.
 *
 * Ownership: when post() returns true, the sink owns the event and any
 * resources it holds, and must release them exactly once: for types with a
 * dispose() member, by calling it (see cppcore::is_disposable in cppcore/disposable.h).
 * When it returns false, nothing was taken: the caller still owns the event.
 *
 * Context: post() is one method for both task and ISR context. Unlike
 * FreeRTOS's split into send() and ...FromISR(), it relies on two ESP-IDF
 * guarantees: xPortInIsrContext() is cheap (it reads the core's interrupt
 * nesting count), and portYIELD_FROM_ISR() may be called anywhere in an ISR,
 * since it only sets a per-core "switch on exit" flag (Xtensa:
 * _frxt_setup_switch; RISC-V: vPortYieldFromISR). So an implementation
 * detects its context and, in an ISR, requests the task switch itself:
 * callers never handle a "task woken" flag.
 *
 * Lifetime: a sink must outlive every source posting to it, that is from the
 * source's start() until its stop() has returned.
 *
 * @tparam T The event type.
 */
template <typename T>
class EventSink
{
  public:
    /**
     * @brief A post() timeout meaning "wait until there is space"; the same
     * value as esp32sys::WaitForever (timeout.h, kept out of this header so
     * it needs no FreeRTOS types).
     */
    static constexpr uint32_t WaitForever = UINT32_MAX;

    /**
     * @brief Destroy the sink.
     * @note Virtual, so a sink can be destroyed through this interface.
     */
    virtual ~EventSink() = default;

    /**
     * @brief Take an event, from a task or an ISR.
     * @param[in] event The event; the sink copies it if it keeps it.
     * @param[in] timeout_ms Milliseconds to wait if the sink is full, in task
     * context; 0 (the default) doesn't wait, which is what driver callbacks
     * should use; WaitForever waits until there is space. Ignored in an ISR,
     * which can't wait.
     * @return true if taken: the sink now owns the event. false if not (full):
     * the caller still owns it.
     * @note In an ISR, an implementation must not block or allocate, and must
     * request the task switch itself (portYIELD_FROM_ISR) when posting woke a
     * higher-priority task. A driver callback that reports "task woken" to its
     * driver (such as TWAI's) can then return false: the switch is already
     * requested.
     * @note If the calling ISR can run while the flash cache is disabled, the
     * implementation and everything it calls must be in IRAM, including its
     * task-context path, since it is the same function.
     * @note Implementations that block convert timeout_ms with
     * esp32sys::to_ticks() (esp32sys/timeout.h), which maps WaitForever to
     * portMAX_DELAY and rounds up to whole ticks, or pass it on to something
     * that does (a Queue); don't use pdMS_TO_TICKS(), which rounds down (at
     * 100 Hz, under 10 ms means no wait) and doesn't map WaitForever.
     * @note Default arguments of virtual functions are bound by the static
     * type, so implementations should declare the same default.
     */
    virtual bool post( const T& event, uint32_t timeout_ms = 0 ) = 0;

  protected:
    EventSink() = default;

    // Copying a sink would duplicate whatever it holds; derived classes that
    // can be copied safely may define their own operations
    EventSink( const EventSink& )            = default;
    EventSink& operator=( const EventSink& ) = default;
};

} // namespace esp32sys
