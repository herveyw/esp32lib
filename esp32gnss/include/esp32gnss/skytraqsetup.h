/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <memory>
#include <string_view>

#include "esp32gnss/receiversetup.h"

namespace esp32gnss
{

/**
 * @brief Brings a SkyTraq receiver (such as the SUP500F) to a serial rate and
 * update rate, with the sentences the parser uses, and keeps it there.
 *
 * Give it to Gnss in Gnss::Configuration::setup. It finds the receiver at
 * whatever serial rate it is (Detecting), sends it its settings
 * (Configuring), then checks every 10 s that they still hold (Running); a
 * receiver that refuses a setting is read as it is and retried every 60 s
 * (Degraded). The settings are written to the receiver's SRAM, never its
 * flash, so they are made again after the receiver loses power; a receiver
 * that restarts at 9600 baud is found again within 8 s.
 *
 * The sentences are fixed: GGA and RMC every epoch, GSA and GSV once a
 * second, GLL, VTG and ZDA off.
 *
 * Whatever fails, the NMEA the receiver still sends keeps being read: no
 * failure disturbs reception more than once a minute.
 *
 * @note Portable: no ESP-IDF, so it is tested on the host. All calls come
 * from one task (Gnss's reader task).
 */
class SkyTraqSetup : public ReceiverSetup
{
  public:
    /**
     * @brief The wanted state. Every member has a default; members are in
     * alphabetical order, for designated initializers.
     */
    struct Configuration
    {
        /**
         * @brief The wanted serial rate: 9600, 19200, 38400, 57600 or 115200;
         * at least 38400 for 4 to 10 Hz, and 115200 for 20 Hz.
         */
        uint32_t baud_rate = 115200;

        /** @brief The wanted update rate, in epochs per second: 1, 2, 4, 5, 8, 10 or 20. */
        uint8_t update_rate_hz = 10;
    };

    /** @brief Construct a setup for the default state: 115200 baud, 10 Hz. */
    SkyTraqSetup();

    /**
     * @brief Construct a setup.
     * @param[in] configuration The wanted state; copied. Check it with valid().
     */
    explicit SkyTraqSetup( const Configuration& configuration );

    /** @brief Destroy the setup. */
    ~SkyTraqSetup() override;

    SkyTraqSetup( const SkyTraqSetup& )            = delete;
    SkyTraqSetup& operator=( const SkyTraqSetup& ) = delete;
    SkyTraqSetup( SkyTraqSetup&& )                 = delete;
    SkyTraqSetup& operator=( SkyTraqSetup&& )      = delete;

    /**
     * @brief Reset everything and start Detecting.
     * @param[in] port The receiver's serial port, at baud_rate.
     * @param[in] baud_rate The port's serial rate now: detection tries it
     * second, after the wanted rate, and returns the receiver to it if it
     * can't be read at the wanted rate.
     * @param[in] now_us The time.
     */
    void begin( ReceiverPort& port, uint32_t baud_rate, int64_t now_us ) override;

    /**
     * @brief Take a byte the receiver sent: replies to requests.
     * @param[in] byte The byte.
     * @param[in] now_us The time it was read.
     */
    void receive( uint8_t byte, int64_t now_us ) override;

    /**
     * @brief Note a checksum-valid NMEA sentence: the receiver is there, at this rate.
     * @param[in] type The sentence type, such as "GGA".
     * @param[in] now_us The time it was read.
     */
    void sentence( std::string_view type, int64_t now_us ) override;

    /**
     * @brief Get the state of the receiver and the setup.
     * @return A copy; firmware_version is the kernel version, 0x00XXYYZZ for XX.YY.ZZ.
     */
    ReceiverStatus status() const override;

    /**
     * @brief Advance the state machine.
     * @param[in] now_us The time.
     */
    void tick( int64_t now_us ) override;

    /**
     * @brief Check the configuration.
     * @return true if the update rate and serial rate are supported, and the
     * serial rate can carry the sentences at the update rate.
     */
    bool valid() const override;

  private:
    /** @brief The state machine, defined in skytraqsetup.cpp with the private SkyTraq classes. */
    struct Machine;

    std::unique_ptr<Machine> _machine;
};

} // namespace esp32gnss
