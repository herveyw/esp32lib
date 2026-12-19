/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "esp_err.h"

#include "driver/gpio.h"

#include "esp32sys/eventdispatcher.h"
#include "esp32sys/task.h"
#include "esp32twai/itwai.h"
#include "esp32twai/twaiacceptfilter.h"
#include "esp32twai/twaimessage.h"

namespace esp32twai
{
/**
 * @brief A receive pipeline: an ITwai source posting to a queue and task
 * (an esp32sys::EventDispatcher) that this class owns, which calls the
 * application's handler for each frame.
 *
 * It does the wiring every application otherwise repeats: starting the
 * dispatcher before the source and undoing that if the source fails;
 * stopping in the reverse order and discarding frames still queued, so a
 * run never delivers the previous run's frames; keeping the accept filter
 * across stop and start (and ignoring it in Mode::SelfTest, so a self-test
 * frame comes back); and counting dropped frames.
 *
 * Optional: an application that wants its own sink, or several consumers,
 * uses Twai directly, and can read twaireceiver.cpp as the reference for
 * the same wiring.
 *
 * @note One receiver per source. While it is used, only the receiver calls
 * the source's start(), stop() and set_accept_filter(); the application
 * may call send(), pause(), resume() and print_can_info() on the source
 * directly. The receiver never transmits.
 * @note start(), stop() and set_accept_filter() aren't thread-safe: the
 * caller serialises them. dropped() and is_started() may be read from any
 * task.
 */
class TwaiReceiver
{
  public:
    // Handler before Configuration, not alphabetical: Configuration uses it

    /**
     * @brief Called once per received frame, on the receiver's task, never
     * in an ISR.
     */
    using Handler = esp32sys::EventDispatcher<TwaiMessage>::Handler;

    /**
     * @brief How start() runs. Members are in alphabetical order, except rx
     * and tx, which are kept together (as in ITwai::Configuration); use
     * designated initializers, in this order.
     *
     * mode, rx and tx mirror ITwai::Configuration and are passed on to the
     * source; a member ITwai::Configuration gains is added here too. Its
     * other two members are the receiver's own: the sink is the receiver's
     * dispatcher, and the accept filter is the one kept with
     * set_accept_filter().
     */
    struct Configuration
    {
        /**
         * @brief Called for each frame, on the receiver's task; required.
         * Copied: to change it, stop() and start() again.
         * @note Whatever it captures must stay valid until stop() returns.
         */
        Handler handler = nullptr;

        /** @brief How the controller takes part in the bus (ITwai::Mode). */
        ITwai::Mode mode = ITwai::Mode::ListenOnly;

        /**
         * @brief How long the task waits for a frame before checking for a
         * stop request, in milliseconds; bounds how long stop() takes when no
         * frames arrive. 0 is raised to 1; esp32sys::WaitForever is rejected.
         */
        uint32_t poll_timeout_ms = 100;

        // rx and tx together, not alphabetical (task would come between
        // them): the pins are a pair

        /** @brief The GPIO the transceiver's RX output is connected to; required. */
        gpio_num_t rx = GPIO_NUM_NC;
        /** @brief The GPIO the transceiver's TX input is connected to; required. */
        gpio_num_t tx = GPIO_NUM_NC;

        /** @brief The receive task: core, priority and stack size. */
        esp32sys::Task::Settings task = {};
    };

    /**
     * @brief Construct a stopped receiver.
     * @param[in] twai The source. Not owned: it must outlive the receiver,
     * whose destructor stops it.
     * @param[in] queue_length The most frames queued for the handler (at
     * least 1); frames arriving when it is full are dropped and counted.
     */
    TwaiReceiver( ITwai& twai, size_t queue_length );

    TwaiReceiver( const TwaiReceiver& )            = delete;
    TwaiReceiver& operator=( const TwaiReceiver& ) = delete;

    TwaiReceiver( TwaiReceiver&& )            = delete;
    TwaiReceiver& operator=( TwaiReceiver&& ) = delete;

    /** @brief Stop, if started. */
    ~TwaiReceiver();

    /**
     * @brief The accept filter kept for the source: which frames are
     * received at all.
     * @return A copy of the filter set with set_accept_filter(); empty
     * (accept every frame) until one is set.
     */
    TwaiAcceptFilter accept_filter() const;

    /**
     * @brief Frames lost because the queue was full.
     * @return The count since construction, across runs.
     * @note Safe from any task and from an ISR.
     */
    uint32_t dropped() const;

    /**
     * @brief Whether start() succeeded and stop() hasn't been called since.
     * @return true if started.
     * @note Safe from any task.
     */
    bool is_started() const;

    /**
     * @brief Set the accept filter: which frames are received at all.
     * @param[in] filter The filter; copied. Empty accepts every frame.
     * @return ESP_OK; ESP_ERR_INVALID_ARG if the filter isn't valid();
     * otherwise the source's error. A rejected or failed call changes
     * nothing.
     * @note Started, it is applied to the source at once, without losing
     * frames, and kept. Stopped, or started in Mode::SelfTest, it is only
     * kept, for the next start(). Unlike ITwai::set_accept_filter(), a
     * stopped receiver accepts it.
     * @note May be called from the handler.
     */
    esp_err_t set_accept_filter( const TwaiAcceptFilter& filter );

    /**
     * @brief Start receiving: start the task, then the source in the
     * configuration's mode, posting to the queue, with the kept accept filter
     * (or none in Mode::SelfTest).
     * @param[in] configuration The run's settings; copied.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if already started;
     * ESP_ERR_INVALID_ARG without a handler; ESP_FAIL if the task couldn't
     * be started; otherwise the source's error. A rejected or failed call
     * leaves the receiver and the source stopped, so it can be retried.
     */
    esp_err_t start( const Configuration& configuration );

    /**
     * @brief Stop receiving: stop the source (deleting the node), stop the
     * task after the handler in progress returns, and discard the frames
     * still queued, so the next start() doesn't deliver them.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not started, changing
     * nothing; otherwise the source's error from stopping. Stopped either
     * way.
     * @note When it returns, the handler isn't running and isn't called
     * again until the next start().
     * @note Must not be called from the handler, nor while holding a lock
     * the handler takes: it waits for the handler to return.
     */
    esp_err_t stop();

  private:
    /** @brief The filter given to the source by start() and set_accept_filter(). */
    TwaiAcceptFilter _accept_filter = {};

    /** @brief The queue and task: the source's sink while started. */
    esp32sys::EventDispatcher<TwaiMessage> _dispatcher;

    /** @brief The mode of the current or last run. */
    ITwai::Mode _mode = ITwai::Mode::ListenOnly;

    /** @brief start() succeeded and stop() hasn't been called since. */
    std::atomic<bool> _started = false;

    /** @brief The source; not owned. */
    ITwai& _twai;
};

} // namespace esp32twai
