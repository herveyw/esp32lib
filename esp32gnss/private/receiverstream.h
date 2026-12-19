/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>

#include "esp32gnss/gnssfix.h"
#include "esp32gnss/gnssstatistics.h"
#include "esp32gnss/receiversetup.h"
#include "esp32gnss/satelliteview.h"

#include "fixassembler.h"
#include "nmeareader.h"
#include "viewassembler.h"

namespace esp32gnss
{

/**
 * @brief The work on each read from a receiver: NMEA sentences, fixes and
 * views, the receiver setup and the statistics.
 *
 * Gnss calls process() with each read's bytes and idle() after a read that
 * returned none. Completed fixes and views go to an Output. Everything here is
 * portable, so the host tests drive the whole chain against a fake receiver.
 *
 * @note Not thread-safe: one stream per receiver, used from one task.
 */
class ReceiverStream
{
  public:
    /**
     * @brief Where completed fixes and views go.
     */
    class Output
    {
      public:
        /** @brief Destroy the output. */
        virtual ~Output() = default;

        /**
         * @brief Take a completed fix.
         * @param[in] fix The fix.
         * @return false if it was refused (counted as a dropped event).
         */
        virtual bool fix( const GnssFix& fix ) = 0;

        /**
         * @brief Take a completed satellite view.
         * @param[in] view The view.
         * @return false if it was refused (counted as a dropped event).
         */
        virtual bool view( const SatelliteView& view ) = 0;
    };

    /** @brief Construct a stream with no port or setup. */
    ReceiverStream();

    ReceiverStream( const ReceiverStream& )            = delete;
    ReceiverStream& operator=( const ReceiverStream& ) = delete;
    ReceiverStream( ReceiverStream&& )                 = delete;
    ReceiverStream& operator=( ReceiverStream&& )      = delete;

    /**
     * @brief Reset the parser and statistics, and begin the setup, if any.
     * @param[in] port The receiver's serial port; used only through the setup.
     * Must outlive the run. May be nullptr without a setup.
     * @param[in] setup The receiver setup; nullptr to read the receiver as it is.
     * Must outlive the run.
     * @param[in] baud_rate The port's serial rate now.
     * @param[in] now_us The time.
     */
    void begin( ReceiverPort* port, ReceiverSetup* setup, uint32_t baud_rate, int64_t now_us );

    /**
     * @brief Note a read that returned no bytes: lets the setup advance.
     * @param[in] now_us The time.
     */
    void idle( int64_t now_us );

    /**
     * @brief Take one read's bytes: parse them, pass completed fixes and views
     * to the output, then let the setup advance.
     * @param[in] data The bytes.
     * @param[in] length How many.
     * @param[in] now_us The time of the read; each sentence takes the time of the read that brought its '$'.
     * @param[in] output Where fixes and views go.
     */
    void process( const uint8_t* data, size_t length, int64_t now_us, Output& output );

    /**
     * @brief Get the counters.
     * @return The counters since begin().
     */
    const GnssStatistics& statistics() const;

    /**
     * @brief Get the receiver's state.
     * @return The setup's status; without a setup, state None with the serial rate given to begin().
     */
    ReceiverStatus status() const;

  private:
    /**
     * @brief The port as the setup sees it: a change of serial rate also
     * discards the partial sentence read at the old rate.
     */
    class Port : public ReceiverPort
    {
      public:
        NmeaReader*   reader = nullptr; ///< The stream's reader
        ReceiverPort* target = nullptr; ///< The receiver's port

        /**
         * @brief Change the port's serial rate, and discard the partial sentence.
         * @param[in] baud_rate The new rate.
         * @return The port's result.
         */
        bool set_baud_rate( uint32_t baud_rate ) override;

        /**
         * @brief Send bytes to the receiver.
         * @param[in] data The bytes.
         * @param[in] length How many.
         * @return The port's result.
         */
        bool write( const uint8_t* data, size_t length ) override;
    };

    uint32_t             _baud_rate = 0;
    FixAssembler         _fixes;
    uint32_t             _last_epochs    = 0;  // incomplete epochs already counted
    NmeaReader::Counters _last_reader    = {}; // reader counts already counted
    uint32_t             _last_sequences = 0;  // incomplete sequences already counted
    Port                 _port;
    NmeaReader           _reader;
    int64_t              _sentence_us = 0; // when the current sentence's '$' was read
    ReceiverSetup*       _setup       = nullptr;
    GnssStatistics       _statistics  = {};
    ViewAssembler        _views;

    /**
     * @brief Add what the parser counted since the last call.
     * @param[in] searching Count errors as search errors.
     */
    void add_counters( bool searching );
};

} // namespace esp32gnss
