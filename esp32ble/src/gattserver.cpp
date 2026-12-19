/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "esp32ble/gattserver.h"

#include "core.h"

namespace esp32ble
{
GattServer& GattServer::get_instance()
{
    static GattServer server;
    return server;
}

bool GattServer::is_subscribed( uint16_t characteristic ) const
{
    return Core::get_instance().is_subscribed( NoConnection, characteristic );
}

bool GattServer::is_subscribed( ConnectionId connection, uint16_t characteristic ) const
{
    // NoConnection would mean "any" to the core
    if ( connection == NoConnection )
        return false;

    return Core::get_instance().is_subscribed( connection, characteristic );
}

esp_err_t GattServer::notify( uint16_t characteristic, std::span<const uint8_t> data )
{
    return Core::get_instance().notify( NoConnection, characteristic, data );
}

esp_err_t GattServer::notify( ConnectionId connection, uint16_t characteristic, std::span<const uint8_t> data )
{
    if ( connection == NoConnection )
        return ESP_ERR_NOT_FOUND;

    return Core::get_instance().notify( connection, characteristic, data );
}

} // namespace esp32ble
