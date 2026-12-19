/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "esp_err.h"

#include "esp32ble/types.h"

namespace esp32ble
{
/**
 * @brief Advertising, and queries about connections.
 *
 * Usable after Host's on_sync: until then the advertising calls return
 * ESP_ERR_INVALID_STATE. The queries are safe from any task: they read the
 * library's own state and never call NimBLE.
 */
class Gap
{
  public:
    /** @brief What start_advertising() advertises, and how it reports the end. */
    struct AdvertisingConfiguration
    {
        /** @brief What is advertised. */
        Advertising advertising = {};

        /** @brief Advertising stopped without a connection. Optional. */
        std::function<void( const AdvertisingEnd& )> on_advertising_complete = {};

        /** @brief A central connected but the connection failed before it was set up; advertising has ended. Optional. */
        std::function<void( const ConnectionFailure& )> on_connection_failed = {};
    };

    /**
     * @brief The one GAP.
     * @return The singleton.
     */
    static Gap& get_instance();

    /**
     * @brief Check that both packets fit in 31 bytes. Needs no host.
     * @param[in] advertising What would be advertised.
     * @param[in] device_name The name sent in the scan response (Host's device_name).
     * @return ESP_OK; ESP_ERR_INVALID_SIZE if either packet is too long (the
     * log says which, and by how much); ESP_ERR_INVALID_ARG for an invalid
     * UUID.
     */
    static esp_err_t validate( const Advertising& advertising, const std::string& device_name );

    Gap( const Gap& )            = delete;
    Gap& operator=( const Gap& ) = delete;

    /**
     * @brief Find the connection a NimBLE handle belongs to.
     * @param[in] native_handle NimBLE's connection handle.
     * @return Its id; NoConnection if the handle is unknown.
     * @note On the host task, a live handle not seen yet gets its id now
     * (on_connect is called first), so a native access callback always gets
     * one; from another task such a handle gives NoConnection.
     */
    ConnectionId connection_id( uint16_t native_handle ) const;

    /**
     * @brief The connections open now.
     * @return Their ids, oldest first.
     */
    std::vector<ConnectionId> connections() const;

    /**
     * @brief Whether the library's advertising is running.
     * @return true from a successful start_advertising() until a connection,
     * stop_advertising(), its end or a reset.
     */
    bool is_advertising() const;

    /**
     * @brief A connection's ATT MTU.
     * @param[in] connection The connection.
     * @return The MTU in bytes (23 until the central exchanges it); 0 if the
     * connection is unknown.
     */
    uint16_t mtu( ConnectionId connection ) const;

    /**
     * @brief NimBLE's handle for a connection, for ble_gap_* calls the
     * library doesn't wrap.
     * @param[in] connection The connection.
     * @return The handle; BLE_HS_CONN_HANDLE_NONE if the connection is unknown.
     */
    uint16_t native_handle( ConnectionId connection ) const;

    /**
     * @brief Advertise, connectable and general discoverable, until a
     * connection or stop_advertising().
     *
     * A connection is reported through Host's on_connect. A second
     * connection is accepted only if the application advertises again while
     * connected, up to CONFIG_BT_NIMBLE_MAX_CONNECTIONS.
     * @param[in] configuration Copied: it needn't outlive the call.
     * @return ESP_OK; ESP_ERR_INVALID_SIZE or ESP_ERR_INVALID_ARG from
     * validate() (checked first); ESP_ERR_INVALID_STATE before sync, while
     * stopping, while already advertising, or while Peripheral is started;
     * ESP_FAIL if NimBLE refuses (its code is logged).
     */
    esp_err_t start_advertising( const AdvertisingConfiguration& configuration );

    /**
     * @brief Stop the library's advertising. No callback is called.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not advertising, before sync,
     * while stopping, or while Peripheral is started; ESP_FAIL if NimBLE
     * refuses.
     */
    esp_err_t stop_advertising();

  private:
    Gap() = default;
};

} // namespace esp32ble
