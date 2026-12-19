/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>

#include "unity.h"

#include "testsupport.h"

using namespace esp32ble;
using namespace esp32ble_test;

namespace
{
std::atomic<int> g_started{ 0 };

Peripheral::Configuration valid_peripheral()
{
    Peripheral::Configuration configuration;
    configuration.host                     = valid_host();
    configuration.advertising.service_uuid = uuid128();
    configuration.on_advertising_started   = []( const AdvertisingStart& )
    {
        ++g_started;
    };
    return configuration;
}

bool wait_for_advertising( uint32_t timeout_ms = 5000 )
{
    for ( uint32_t waited = 0; waited < timeout_ms; waited += 10 )
    {
        if ( Gap::get_instance().is_advertising() )
            return true;

        ::vTaskDelay( pdMS_TO_TICKS( 10 ) );
    }

    return Gap::get_instance().is_advertising();
}
// The callback follows the library's own state: is_advertising() can be true a
// moment before on_advertising_started has run (it does on the original ESP32)
bool wait_for_started( int count, uint32_t timeout_ms = 2000 )
{
    for ( uint32_t waited = 0; waited < timeout_ms && g_started.load() < count; waited += 10 )
        ::vTaskDelay( pdMS_TO_TICKS( 10 ) );

    return g_started.load() >= count;
}
} // namespace

TEST_CASE( "Peripheral start refuses an advertisement that can never fit", "[esp32ble][peripheral]" )
{
    reset();

    auto configuration                          = valid_peripheral();
    configuration.advertising.manufacturer_data = std::vector<uint8_t>( 40, 0 );

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Peripheral::get_instance().start( configuration ) );
    TEST_ASSERT_FALSE( Peripheral::get_instance().is_started() );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );

    // The scan response carries the device name
    configuration                  = valid_peripheral();
    configuration.host.device_name = std::string( 30, 'n' );

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Peripheral::get_instance().start( configuration ) );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );
}

TEST_CASE( "Peripheral start returns Host's errors", "[esp32ble][peripheral]" )
{
    reset();

    auto configuration             = valid_peripheral();
    configuration.host.device_name = "";

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, Peripheral::get_instance().start( configuration ) );
    TEST_ASSERT_FALSE( Peripheral::get_instance().is_started() );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );
}

TEST_CASE( "Peripheral advertises once the host syncs", "[esp32ble][peripheral]" )
{
    reset();

    g_started = 0;

    auto& peripheral = Peripheral::get_instance();

    TEST_ASSERT_EQUAL( ESP_OK, peripheral.start( valid_peripheral() ) );
    TEST_ASSERT_TRUE( peripheral.is_started() );
    TEST_ASSERT_TRUE( wait_for_advertising() );
    TEST_ASSERT_TRUE( wait_for_started( 1 ) );
    TEST_ASSERT_EQUAL( 1, g_started.load() );

    TEST_ASSERT_EQUAL( ESP_OK, peripheral.stop() );
    TEST_ASSERT_FALSE( peripheral.is_started() );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );
    TEST_ASSERT_FALSE( Gap::get_instance().is_advertising() );
}

TEST_CASE( "Peripheral owns the host and advertising while started", "[esp32ble][peripheral]" )
{
    reset();

    auto& peripheral = Peripheral::get_instance();

    TEST_ASSERT_EQUAL( ESP_OK, peripheral.start( valid_peripheral() ) );
    TEST_ASSERT_TRUE( wait_for_advertising() );

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, peripheral.start( valid_peripheral() ) );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Host::get_instance().stop() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Gap::get_instance().start_advertising( {} ) );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Gap::get_instance().stop_advertising() );

    // Still running after all the refusals
    TEST_ASSERT_TRUE( peripheral.is_started() );
    TEST_ASSERT_TRUE( Gap::get_instance().is_advertising() );

    TEST_ASSERT_EQUAL( ESP_OK, peripheral.stop() );
}

TEST_CASE( "Peripheral stop without start is refused", "[esp32ble][peripheral]" )
{
    reset();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Peripheral::get_instance().stop() );
}

TEST_CASE( "Peripheral starts again after stop", "[esp32ble][peripheral]" )
{
    reset();

    g_started = 0;

    for ( int round = 1; round <= 3; ++round )
    {
        TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().start( valid_peripheral() ) );
        TEST_ASSERT_TRUE( wait_for_advertising() );
        TEST_ASSERT_TRUE( wait_for_started( round ) );
        TEST_ASSERT_EQUAL( round, g_started.load() );
        TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().stop() );
    }
}

TEST_CASE( "Peripheral stops straight after start", "[esp32ble][peripheral]" )
{
    reset();

    for ( int i = 0; i < 5; ++i )
    {
        TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().start( valid_peripheral() ) );
        TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().stop() );
        TEST_ASSERT_FALSE( Peripheral::get_instance().is_started() );
        TEST_ASSERT_FALSE( Host::get_instance().is_started() );
    }
}

TEST_CASE( "Peripheral calls no callback after stop returns", "[esp32ble][peripheral]" )
{
    reset();

    g_started = 0;

    TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().start( valid_peripheral() ) );
    TEST_ASSERT_TRUE( wait_for_advertising() );
    TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().stop() );

    const int calls = g_started.load();
    ::vTaskDelay( pdMS_TO_TICKS( 1500 ) ); // longer than its one-second retry
    TEST_ASSERT_EQUAL( calls, g_started.load() );
}

TEST_CASE( "Peripheral reports advertising it can't start and retries", "[esp32ble][peripheral]" )
{
    reset();

    // Native advertising holds the controller's one advertiser, so the
    // library's advertising fails while it runs. It is not connectable, so
    // a central in range can't end it by connecting.
    static std::atomic<int> failures;
    failures = 0;

    auto configuration                  = valid_peripheral();
    configuration.on_advertising_failed = []( const AdvertisingFailure& )
    {
        ++failures;
    };

    configuration.host.on_sync = []()
    {
        ble_gap_adv_params params = {};
        params.conn_mode          = BLE_GAP_CONN_MODE_NON;
        params.disc_mode          = BLE_GAP_DISC_MODE_NON;
        ble_gap_adv_start( BLE_OWN_ADDR_PUBLIC, nullptr, BLE_HS_FOREVER, &params, nullptr, nullptr );
    };

    TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().start( configuration ) );
    ::vTaskDelay( pdMS_TO_TICKS( 2500 ) );
    TEST_ASSERT_GREATER_OR_EQUAL( 2, failures.load() ); // initial attempt and at least one retry

    TEST_ASSERT_EQUAL( ESP_OK, Peripheral::get_instance().stop() );
}
