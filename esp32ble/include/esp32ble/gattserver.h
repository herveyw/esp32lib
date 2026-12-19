/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <span>

#include "esp_err.h"

#include "esp32ble/types.h"

namespace esp32ble
{
/**
 * @brief The running GATT database: notifications and subscriptions. The
 * database itself is given to Host::start().
 *
 * Callable from any task, not from an ISR.
 */
class GattServer
{
  public:
    /**
     * @brief The one GATT server.
     * @return The singleton.
     */
    static GattServer& get_instance();

    GattServer( const GattServer& )            = delete;
    GattServer& operator=( const GattServer& ) = delete;

    /**
     * @brief Whether any connection is subscribed to notifications of a characteristic.
     * @param[in] characteristic The characteristic's id.
     * @return true if at least one connection is subscribed.
     */
    bool is_subscribed( uint16_t characteristic ) const;

    /**
     * @brief Whether one connection is subscribed to notifications of a characteristic.
     * @param[in] connection The connection.
     * @param[in] characteristic The characteristic's id.
     * @return true if it is subscribed.
     */
    bool is_subscribed( ConnectionId connection, uint16_t characteristic ) const;

    /**
     * @brief Notify every connection subscribed to a characteristic.
     * @param[in] characteristic The characteristic's id.
     * @param[in] data The value; copied before the call returns.
     * @return ESP_OK when handed to NimBLE for every subscriber (delivery
     * isn't confirmed); otherwise the first failure, as for the
     * single-connection form. Every subscriber is tried.
     */
    esp_err_t notify( uint16_t characteristic, std::span<const uint8_t> data );

    /**
     * @brief Notify one connection.
     * @param[in] connection The connection.
     * @param[in] characteristic The characteristic's id.
     * @param[in] data The value; copied before the call returns.
     * @return ESP_OK when handed to NimBLE (delivery isn't confirmed);
     * ESP_ERR_INVALID_STATE if the host isn't started or is stopping, or the
     * connection isn't subscribed; ESP_ERR_NOT_FOUND for an unknown
     * connection (usually: just disconnected) or characteristic;
     * ESP_ERR_INVALID_SIZE if longer than MTU - 3 (not sent rather than
     * truncated); ESP_ERR_NO_MEM if no buffer is free (try later); ESP_FAIL
     * if NimBLE refused (its code is logged).
     */
    esp_err_t notify( ConnectionId connection, uint16_t characteristic, std::span<const uint8_t> data );

  private:
    GattServer() = default;
};

} // namespace esp32ble
