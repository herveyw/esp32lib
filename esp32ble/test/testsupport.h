/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "unity.h"

#include "esp32ble/ble.h"

// Shared by the esp32ble tests. Host, Gap, GattServer and Peripheral are
// singletons, so every test starts from a stopped stack, whatever the test
// before it did. Unity ends a failed test with longjmp, which skips
// destructors: cleanup is done by reset() at the start of each test, and
// callbacks use the file-scope counters in the tests, never locals.
namespace esp32ble_test
{
/** @brief A valid 16-bit UUID for a service or a characteristic. */
inline ble_uuid_any_t uuid16( uint16_t value )
{
    ble_uuid_any_t uuid = {};
    uuid.u16            = BLE_UUID16_INIT( value );
    return uuid;
}

/** @brief A valid 128-bit UUID. */
inline ble_uuid_any_t uuid128()
{
    ble_uuid_any_t uuid = {};
    ble_uuid_from_str( &uuid, "6e400001-b5a3-f393-e0a9-e50e24dcca9e" );
    return uuid;
}

/** @brief Stop whatever an earlier test left running. */
inline void reset()
{
    if ( esp32ble::Peripheral::get_instance().is_started() )
        esp32ble::Peripheral::get_instance().stop();

    if ( esp32ble::Host::get_instance().is_started() )
        esp32ble::Host::get_instance().stop();
}

/** @brief A characteristic that reads and notifies, valid for Host::start(). */
inline esp32ble::Characteristic readable( uint16_t id )
{
    esp32ble::Characteristic characteristic;
    characteristic.id      = id;
    characteristic.uuid    = uuid16( static_cast<uint16_t>( 0xA000 + id ) );
    characteristic.flags   = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY;
    characteristic.on_read = []( const esp32ble::ReadRequest&, esp32ble::ReadResponse& response )
    {
        const uint8_t value = 0;
        response.append( { &value, 1 } );
        return esp32ble::AttStatus::Ok;
    };
    return characteristic;
}

/** @brief A valid Host configuration with one service of one characteristic (id 1). */
inline esp32ble::Host::Configuration valid_host()
{
    esp32ble::Host::Configuration configuration;
    configuration.device_name = "esp32ble-test";

    esp32ble::Service service;
    service.uuid = uuid128();
    service.characteristics.push_back( readable( 1 ) );
    configuration.services.push_back( service );

    return configuration;
}

/** @brief Wait until the host has synced with the controller. */
inline bool wait_for_sync( uint32_t timeout_ms = 5000 )
{
    for ( uint32_t waited = 0; waited < timeout_ms; waited += 10 )
    {
        if ( esp32ble::Host::get_instance().is_synced() )
            return true;

        ::vTaskDelay( pdMS_TO_TICKS( 10 ) );
    }

    return esp32ble::Host::get_instance().is_synced();
}
} // namespace esp32ble_test
