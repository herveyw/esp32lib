/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <memory>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"

#include "esp32sys/eventsink.h"
#include "esp32sys/mutex.h"
#include "esp32sys/task.h"

#include "esp32gnss/gnssfix.h"
#include "esp32gnss/gnssstatistics.h"
#include "esp32gnss/receiversetup.h"
#include "esp32gnss/satelliteview.h"

namespace esp32gnss
{

/**
 * @brief A GNSS receiver on a UART, as an event source.
 *
 * start() installs the UART driver and a reader task, which parses the
 * receiver's NMEA and posts one GnssFix per epoch to the fix sink and one
 * SatelliteView per set of GSV sentences to the optional view sink. The
 * application chooses the sinks, usually esp32sys::EventDispatcher, and so
 * the task, priority and queue the events are handled on.
 *
 * @note The component owns the reader task, an exception to the rule that
 * event sources own none: ESP-IDF's UART driver has no per-message callback
 * (see `docs/DESIGN.md`, *The reader task*).
 * @note With a ReceiverSetup (Configuration::setup, such as SkyTraqSetup)
 * the receiver is found at whatever serial rate it is and brought to a wanted
 * serial rate, update rate and sentence set; without one it is read at the
 * baud rate given, as it is. Not yet: PPS.
 */
class Gnss
{
  public:
    /**
     * @brief How start() runs the receiver. Every member has a default but
     * the pins and the sink; members are in alphabetical order, for
     * designated initializers.
     */
    struct Configuration
    {
        /**
         * @brief The serial rate the UART starts at: the receiver's, without a
         * setup (a SkyTraq SUP500F's default is 9600). With a setup, the rate
         * the receiver is likely to be at, tried second when detecting it.
         */
        uint32_t baud_rate = 9600;

        /** @brief The ESP32's RX pin, from the receiver's TXD; required. */
        gpio_num_t rx_pin = GPIO_NUM_NC;

        /** @brief How the reader task is created: core, priority, stack. */
        esp32sys::Task::Settings settings = { .affinity = tskNO_AFFINITY, .priority = 1, .stack_size = 4096 };

        /**
         * @brief Brings the receiver to a wanted state and keeps it there;
         * nullptr to read the receiver as it is. Needs tx_pin.
         * @note Owned by the application; used only by the reader task, and
         * must outlive the run, from start() until stop() has returned.
         */
        ReceiverSetup* setup = nullptr;

        /**
         * @brief Where fixes are posted; required. Fixes it refuses are
         * counted in GnssStatistics::dropped_events.
         * @note Posted from the reader task, without waiting. The sink must
         * outlive the run, from start() until stop() has returned.
         */
        esp32sys::EventSink<GnssFix>* sink = nullptr;

        /** @brief The ESP32's TX pin, to the receiver's RXD; GPIO_NUM_NC if not connected. */
        gpio_num_t tx_pin = GPIO_NUM_NC;

        /** @brief The UART the receiver is on. */
        uart_port_t uart = UART_NUM_1;

        /**
         * @brief Where satellite views are posted; nullptr for none.
         * @note As for sink.
         */
        esp32sys::EventSink<SatelliteView>* view_sink = nullptr;
    };

    /**
     * @brief Construct a stopped receiver.
     * @note Defined in gnss.cpp, where the private Parser is complete.
     */
    Gnss();

    /** @brief Stop, if started. */
    ~Gnss();

    Gnss( const Gnss& )            = delete;
    Gnss& operator=( const Gnss& ) = delete;
    Gnss( Gnss&& )                 = delete;
    Gnss& operator=( Gnss&& )      = delete;

    /**
     * @brief Whether start() succeeded and stop() hasn't been called since.
     * @return true if started.
     */
    bool is_started() const;

    /**
     * @brief Get the receiver's state: its serial rate, update rate and
     * configuration state.
     * @return A copy, as of the reader task's last read. Without a setup,
     * state None with the configured serial rate and update rate 0; all zero
     * before start() and after stop().
     * @note Safe from any task, not from an ISR.
     */
    ReceiverStatus receiver_status() const;

    /**
     * @brief Install the UART driver and start the reader task.
     * @param[in] configuration The UART, pins, sinks and task settings; copied.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if already started;
     * ESP_ERR_INVALID_ARG without a sink or an RX pin, or with a setup but
     * no TX pin or a setup that isn't valid(); ESP_ERR_NO_MEM if the
     * task or this object's mutex couldn't be created; otherwise the UART driver's error. A failed
     * call leaves the receiver stopped and the UART uninstalled.
     * @note Resets the parser and the statistics, and begins the setup,
     * which then runs on the reader task without blocking start().
     */
    esp_err_t start( const Configuration& configuration );

    /**
     * @brief Get the counters.
     * @return A copy, consistent as of the reader task's last read.
     * @note Safe from any task, not from an ISR.
     */
    GnssStatistics statistics() const;

    /**
     * @brief Stop the reader task and uninstall the UART driver. When it
     * returns, nothing more is posted and the sinks and the setup may be
     * destroyed. The receiver is left as configured.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not started.
     */
    esp_err_t stop();

  private:
    /**
     * @brief The reader task's state: the stream (parser, setup, counters),
     * the UART as a ReceiverPort and the sinks as its output, private to the
     * component (gnss.cpp).
     */
    struct Reader;

    Configuration           _configuration = {};
    mutable esp32sys::Mutex _lock;        // guards _statistics and _receiver_status
    ReceiverStatus          _logged = {}; // the status last logged; used only by the reader task
    std::unique_ptr<Reader> _reader;      // created by start(), used only by the reader task
    ReceiverStatus          _receiver_status = {};
    bool                    _started         = false;
    GnssStatistics          _statistics      = {};

    // Declared last, so it is destroyed first
    esp32sys::Task _task;

    /**
     * @brief Log a change of the receiver's state, and its firmware version when first known.
     * @param[in] status The status after a read.
     */
    void log_status( const ReceiverStatus& status );

    /**
     * @brief One run of the reader task: wait up to 100 ms for a byte, take
     * whatever else has arrived, parse it, post completed fixes and views,
     * and let the setup advance.
     */
    void read();
};

} // namespace esp32gnss
