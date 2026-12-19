/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <memory>

#include "esp32ble/gap.h"

#include "core.h"

namespace esp32ble
{
Gap& Gap::get_instance()
{
    static Gap gap;
    return gap;
}

esp_err_t Gap::validate( const Advertising& advertising, const std::string& device_name )
{
    return Core::validate( advertising, device_name );
}

ConnectionId Gap::connection_id( uint16_t native_handle ) const
{
    return Core::get_instance().connection_id( native_handle );
}

std::vector<ConnectionId> Gap::connections() const
{
    return Core::get_instance().connections();
}

bool Gap::is_advertising() const
{
    return Core::get_instance().is_advertising();
}

uint16_t Gap::mtu( ConnectionId connection ) const
{
    return Core::get_instance().mtu( connection );
}

uint16_t Gap::native_handle( ConnectionId connection ) const
{
    return Core::get_instance().native_handle( connection );
}

esp_err_t Gap::start_advertising( const AdvertisingConfiguration& configuration )
{
    auto record = std::make_shared<Core::AdvertisingRecord>();
    int  nimble_result;

    record->configuration = configuration;

    return Core::get_instance().start_advertising( record, Owner::Application, nimble_result );
}

esp_err_t Gap::stop_advertising()
{
    return Core::get_instance().stop_advertising( Owner::Application );
}

} // namespace esp32ble
