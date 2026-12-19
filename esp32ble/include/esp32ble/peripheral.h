/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <functional>

#include "esp_err.h"

#include "esp32ble/host.h"
#include "esp32ble/types.h"

namespace esp32ble
{
/**
 * @brief The peripheral role: starts the host and keeps advertising.
 *
 * Advertises when the host syncs, after its connection ends, after a failed
 * connection, when advertising ends and after a stack reset. If advertising
 * can't start it calls on_advertising_failed and retries every second.
 * Re-advertising runs on NimBLE's host task, like every callback.
 *
 * One connection at a time: it counts only connections its own advertising
 * made. While it is started it owns the host and advertising: Host::start(),
 * Host::stop(), Gap::start_advertising() and Gap::stop_advertising() return
 * ESP_ERR_INVALID_STATE. The queries, GattServer and the native escape
 * hatches work as usual; don't advertise natively while it is started.
 */
class Peripheral
{
  public:
    /** @brief What start() starts. */
    struct Configuration
    {
        /** @brief What is advertised. */
        Advertising advertising = {};

        /** @brief The host's configuration; its callbacks are called as usual. */
        Host::Configuration host = {};

        /** @brief Advertising couldn't start; retried after a second. Optional. */
        std::function<void( const AdvertisingFailure& )> on_advertising_failed = {};

        /** @brief Advertising started. Optional. */
        std::function<void( const AdvertisingStart& )> on_advertising_started = {};

        /** @brief A central connected but the connection failed before it was set up; advertising restarts. Optional. */
        std::function<void( const ConnectionFailure& )> on_connection_failed = {};
    };

    /**
     * @brief The one peripheral.
     * @return The singleton.
     */
    static Peripheral& get_instance();

    Peripheral( const Peripheral& )            = delete;
    Peripheral& operator=( const Peripheral& ) = delete;

    /**
     * @brief Whether it is started.
     * @return true from a successful start() until stop() returns.
     */
    bool is_started() const;

    /**
     * @brief Check the advertising and start the host.
     * @param[in] configuration Copied: it needn't outlive the call.
     * @return ESP_OK; Gap::validate()'s error for advertising that can never
     * fit; otherwise Host::start()'s.
     */
    esp_err_t start( const Configuration& configuration );

    /**
     * @brief Stop advertising and its retry, then the host, as Host::stop() does.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not started or called from a
     * callback on the host task; otherwise NimBLE's error.
     */
    esp_err_t stop();

  private:
    Peripheral() = default;
};

} // namespace esp32ble
