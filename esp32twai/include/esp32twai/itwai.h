/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>

#include "esp_err.h"

#include "driver/gpio.h"

#include "esp32sys/eventsink.h"
#include "esp32twai/twaiacceptfilter.h"
#include "esp32twai/twaimessage.h"

namespace esp32twai
{
/**
 * @brief The interface of a TWAI (CAN) controller: pure virtual methods and the
 * types they take, with no data or implementation.
 *
 * An event source: each received frame is posted, as a TwaiMessage, to the
 * EventSink given to start(). The application chooses the sink, usually an
 * esp32sys::EventDispatcher<TwaiMessage>, which delivers frames to its
 * handler on a task with the priority and core the application sets.
 *
 * The lifecycle has three states:
 *
 * | State   | Entered by                       | Node                  |
 * |---------|----------------------------------|-----------------------|
 * | Stopped | construction, stop()             | none                  |
 * | Running | start(), resume()                | created and enabled   |
 * | Paused  | pause()                          | created, disabled     |
 *
 * start() creates the node from its Configuration every time and stop()
 * deletes it, so a restart always applies the configuration it is given.
 * pause() and resume() keep the node and its configuration. A call made in
 * the wrong state returns ESP_ERR_INVALID_STATE and changes nothing.
 *
 * @note Not thread-safe: the caller serialises calls (one task, or its own
 * lock). Calls may come from either core; the receive ISR runs on the core
 * that called start().
 */
class ITwai
{
  public:
    /**
     * @brief How the controller takes part in the bus. Fixed for a run: to
     * change it, stop() and start() again.
     * @note SelfTest sets the driver's loopback flag, which on the ESP32
     * doesn't change the controller's mode: it makes each transmit a
     * self-reception request, and the frame still arrives through the RX pin,
     * so the pins (and any transceiver) are part of the path being tested.
     */
    enum class Mode : uint8_t
    {
        ListenOnly = 0, ///< Receives only: never transmits or acknowledges, so it can't disturb the bus
        Normal     = 1, ///< Receives, transmits and acknowledges
        SelfTest   = 2, ///< As Normal, but a transmit succeeds without an acknowledgement and the frames it sends are also received (the driver's enable_self_test and enable_loopback): for testing with no other node. With TX and RX tied together, or through a transceiver's loopback, a frame sent comes back
    };

    /**
     * @brief How start() runs. Members are in alphabetical order, except
     * rx and tx, which are kept together; use designated initializers, in
     * this order.
     * @note TwaiReceiver::Configuration mirrors every member except
     * accept_filter and sink, which the receiver sets itself: a member added
     * here is added there too, and passed on by TwaiReceiver::start().
     */
    struct Configuration
    {
        /**
         * @brief Which received frames are posted to the sink (see
         * TwaiAcceptFilter); copied. Empty, the default, accepts every frame.
         * Must be valid(). Can be replaced later with set_accept_filter().
         */
        TwaiAcceptFilter accept_filter = {};

        /** @brief How the controller takes part in the bus. */
        Mode mode = Mode::ListenOnly;

        // rx and tx together, not alphabetical (tx would follow sink): the
        // pins are a pair

        /** @brief The GPIO the transceiver's RX output is connected to; required. */
        gpio_num_t rx = GPIO_NUM_NC;
        /** @brief The GPIO the transceiver's TX input is connected to; required. */
        gpio_num_t tx = GPIO_NUM_NC;

        /**
         * @brief Where received frames are posted; required. Frames the sink
         * refuses (full) are lost; an EventDispatcher counts them in
         * dropped().
         * @note Called from the TWAI RX ISR. The sink must outlive the run,
         * from start() until stop() has returned, including while paused;
         * frames already posted stay with it.
         * @note The TWAI ISR is not cache-safe today (CONFIG_TWAI_ISR_IN_IRAM
         * is off). If it ever is, the sink's post() and everything it calls
         * must be in IRAM, which EventDispatcher's is not.
         */
        esp32sys::EventSink<TwaiMessage>* sink = nullptr;
    };

    ITwai( const ITwai& )            = delete;
    ITwai& operator=( const ITwai& ) = delete;

    ITwai( ITwai&& )            = delete;
    ITwai& operator=( ITwai&& ) = delete;

    /**
     * @brief Virtual destructor.
     */
    virtual ~ITwai() = default;

    /**
     * @brief Stop receiving for a while, keeping the node and its
     * configuration: the node is disabled. Paired with resume().
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not running, or if the node
     * is bus-off (the driver can't tell bus-off from disabled); otherwise
     * the driver's error, after which the node's state is uncertain: stop()
     * it.
     * @note Frames on the bus while paused are lost. Frames already posted
     * stay with the sink, which stays attached. Frames queued for transmit
     * stay queued and are sent after resume(); send() is refused while
     * paused.
     */
    virtual esp_err_t pause() = 0;

    /**
     * @brief Print the controller's state and error counters to the log.
     */
    virtual void print_can_info() const = 0;

    /**
     * @brief Start receiving again after pause(): the node is enabled with
     * the configuration it was started with.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not paused; otherwise the
     * driver's error, after which the node's state is uncertain: stop() it.
     * @note Not a way to recover from BUS_OFF: ESP-IDF 6.1's driver reports
     * a disabled node as bus-off, so it can't tell the two apart.
     */
    virtual esp_err_t resume() = 0;

    /**
     * @brief Transmit a frame.
     * @param[in] message The frame to send; copied, so it need not outlive
     * the call.
     * @param[in] timeout_ms How long to wait for room in the transmit queue,
     * in milliseconds.
     * @return ESP_OK when queued; ESP_ERR_INVALID_STATE if not running;
     * ESP_ERR_NOT_SUPPORTED in Mode::ListenOnly; otherwise the driver's error.
     */
    virtual esp_err_t send( const TwaiMessage& message, uint32_t timeout_ms ) = 0;

    /**
     * @brief Replace the accept filter: which received frames are posted to
     * the sink.
     * @param[in] filter The new filter; copied. Empty accepts every frame.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if stopped (start() takes the
     * filter in its Configuration); ESP_ERR_INVALID_ARG if the filter isn't
     * valid(). A rejected call changes nothing.
     * @note Works running or paused. The receive ISR reads the filter under
     * a lock, so it never sees a half-written one and no frames are lost.
     */
    virtual esp_err_t set_accept_filter( const TwaiAcceptFilter& filter ) = 0;

    /**
     * @brief Start receiving: create the node from the configuration (mode,
     * pins, accept filter), attach the sink and enable the node. Paired with
     * stop().
     * @param[in] configuration The run's settings; copied.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if already started (running or
     * paused); ESP_ERR_INVALID_ARG without a sink or with an accept filter
     * that isn't valid(); otherwise the driver's error. A rejected or failed
     * call leaves the node stopped.
     */
    virtual esp_err_t start( const Configuration& configuration ) = 0;

    /**
     * @brief Stop receiving: detach the sink, then disable and delete the
     * node. Works when running or paused, and on a node that is bus-off.
     * When it returns, no more frames are posted and the sink may be
     * destroyed, even if it fails; frames still queued for transmit are
     * dropped.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if already stopped, in which case
     * nothing changes; otherwise the driver's error from deleting the node.
     * Stopped either way: a failed delete can't be retried (the driver fails
     * part way through), so the controller may be unusable until restart.
     */
    virtual esp_err_t stop() = 0;

  protected:
    /** @brief Default constructor accessible by implementations. */
    ITwai() = default;
};

} // namespace esp32twai
