/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace esp32gnss
{

/**
 * @brief What a receiver setup may do to the serial port the receiver is on.
 * @note Implemented by Gnss for its UART, and by fakes in the host tests.
 */
class ReceiverPort
{
  public:
    /** @brief Destroy the port. */
    virtual ~ReceiverPort() = default;

    /**
     * @brief Change the port's serial rate: wait for pending output to be
     * sent, change the rate, and discard any input not yet read.
     * @param[in] baud_rate The new rate, in bits per second.
     * @return true if the rate was changed.
     */
    virtual bool set_baud_rate( uint32_t baud_rate ) = 0;

    /**
     * @brief Send bytes to the receiver.
     * @param[in] data The bytes.
     * @param[in] length How many.
     * @return true if all were queued for sending.
     */
    virtual bool write( const uint8_t* data, size_t length ) = 0;
};

/**
 * @brief Where a receiver setup is in bringing the receiver to the wanted state.
 */
enum class ReceiverState : uint8_t
{
    None,        ///< No setup: the receiver is read as it is
    Detecting,   ///< Looking for the receiver's serial rate
    Configuring, ///< Sending the receiver its settings
    Running,     ///< The receiver is in the wanted state, and supervised
    Degraded,    ///< Some settings couldn't be made; the receiver is read as it is, supervised, and retried
};

/**
 * @brief The state of a receiver and its setup, from Gnss::receiver_status().
 */
struct ReceiverStatus
{
    uint32_t      baud_rate;        ///< The receiver's serial rate, in bits per second; 0 while Detecting
    uint32_t      firmware_version; ///< The receiver's firmware version, in the vendor's encoding; 0 if unknown
    uint8_t       update_rate_hz;   ///< Epochs per second, as the receiver last reported it; 0 if unknown
    uint8_t       failed_request;   ///< The vendor's code of the last request refused or unanswered; 0 if none
    bool          searching;        ///< Detecting, and still in the first pass through the candidate serial rates
    ReceiverState state;            ///< Where the setup is
};

/**
 * @brief Brings a receiver to a wanted state (serial rate, update rate,
 * sentences) and keeps it there: the vendor-specific edge of a receiver that
 * Gnss otherwise reads as plain NMEA.
 *
 * The reader calls receive() with every byte, sentence() with every
 * checksum-valid NMEA sentence, and tick() after every read, with or without
 * data. Only tick() uses the port, after a read's bytes have all been passed
 * on, so a change of serial rate never leaves bytes read at the old rate still
 * to be passed on.
 *
 * @note All calls come from one task. Times are in microseconds, from any
 * clock that only grows (esp_timer_get_time() on the ESP32).
 */
class ReceiverSetup
{
  public:
    /** @brief Destroy the setup. */
    virtual ~ReceiverSetup() = default;

    /**
     * @brief Reset everything and start bringing the receiver to the wanted state.
     * @param[in] port The receiver's serial port, at baud_rate; must outlive
     * the run, until begin() is called again or the setup is destroyed.
     * @param[in] baud_rate The port's serial rate now.
     * @param[in] now_us The time.
     * @note Doesn't use the port: the first tick() does.
     */
    virtual void begin( ReceiverPort& port, uint32_t baud_rate, int64_t now_us ) = 0;

    /**
     * @brief Take a byte the receiver sent.
     * @param[in] byte The byte.
     * @param[in] now_us The time it was read.
     * @note Never uses the port.
     */
    virtual void receive( uint8_t byte, int64_t now_us ) = 0;

    /**
     * @brief Note a checksum-valid NMEA sentence the receiver sent.
     * @param[in] type The sentence type, three letters, such as "GGA".
     * @param[in] now_us The time it was read.
     * @note Never uses the port.
     */
    virtual void sentence( std::string_view type, int64_t now_us ) = 0;

    /**
     * @brief Get the state of the receiver and the setup.
     * @return A copy.
     */
    virtual ReceiverStatus status() const = 0;

    /**
     * @brief Advance: act on what was received, send requests, change the serial rate.
     * @param[in] now_us The time.
     * @note Called after each read, with or without data: the only call that uses the port.
     */
    virtual void tick( int64_t now_us ) = 0;

    /**
     * @brief Check the setup's configuration.
     * @return true if it can be used.
     */
    virtual bool valid() const = 0;
};

} // namespace esp32gnss
