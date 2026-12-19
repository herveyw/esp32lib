/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <string>

#include "unity.h"

#include "testsupport.h"

using namespace esp32ble;
using namespace esp32ble_test;

namespace
{
// An advertisement is the flags (3 bytes), the service UUID if any, and the
// manufacturer data (4 bytes and its length); the scan response is the
// complete name (2 bytes and its length) and its UUID if any.
Advertising manufacturer_only( size_t data_bytes )
{
    Advertising advertising;
    advertising.manufacturer_data = std::vector<uint8_t>( data_bytes, 0x5A );
    return advertising;
}
} // namespace

TEST_CASE( "Gap validate accepts an advertisement of exactly 31 bytes", "[esp32ble][gap]" )
{
    // 3 + 4 + 24 = 31
    TEST_ASSERT_EQUAL( ESP_OK, Gap::validate( manufacturer_only( 24 ), "name" ) );
}

TEST_CASE( "Gap validate refuses an advertisement of 32 bytes", "[esp32ble][gap]" )
{
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::validate( manufacturer_only( 25 ), "name" ) );
}

TEST_CASE( "Gap validate counts the service UUID in the advertisement", "[esp32ble][gap]" )
{
    // 3 + 4 (16-bit UUID) + 4 + 20 = 31
    auto advertising         = manufacturer_only( 20 );
    advertising.service_uuid = uuid16( 0x1234 );
    TEST_ASSERT_EQUAL( ESP_OK, Gap::validate( advertising, "name" ) );

    advertising              = manufacturer_only( 21 );
    advertising.service_uuid = uuid16( 0x1234 );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::validate( advertising, "name" ) );

    // 3 + 18 (128-bit UUID) + 4 + 6 = 31
    advertising              = manufacturer_only( 6 );
    advertising.service_uuid = uuid128();
    TEST_ASSERT_EQUAL( ESP_OK, Gap::validate( advertising, "name" ) );

    advertising              = manufacturer_only( 7 );
    advertising.service_uuid = uuid128();
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::validate( advertising, "name" ) );
}

TEST_CASE( "Gap validate accepts a scan response of exactly 31 bytes", "[esp32ble][gap]" )
{
    // 2 + 29 = 31
    TEST_ASSERT_EQUAL( ESP_OK, Gap::validate( {}, std::string( 29, 'n' ) ) );
}

TEST_CASE( "Gap validate refuses a scan response of 32 bytes", "[esp32ble][gap]" )
{
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::validate( {}, std::string( 30, 'n' ) ) );
}

TEST_CASE( "Gap validate counts the scan response UUID", "[esp32ble][gap]" )
{
    // A 128-bit UUID takes 18 bytes (2 + 16), leaving 13 for the name: 2 + 11
    Advertising advertising;
    advertising.scan_response_uuid = uuid128();

    TEST_ASSERT_EQUAL( ESP_OK, Gap::validate( advertising, std::string( 11, 'n' ) ) );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::validate( advertising, std::string( 12, 'n' ) ) );
}

TEST_CASE( "Gap validate refuses an invalid UUID", "[esp32ble][gap]" )
{
    Advertising advertising;
    advertising.service_uuid = ble_uuid_any_t{};

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, Gap::validate( advertising, "name" ) );

    advertising                    = {};
    advertising.scan_response_uuid = ble_uuid_any_t{};

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, Gap::validate( advertising, "name" ) );
}

TEST_CASE( "Gap queries with no connection", "[esp32ble][gap]" )
{
    reset();

    auto& gap = Gap::get_instance();

    TEST_ASSERT_FALSE( gap.is_advertising() );
    TEST_ASSERT_TRUE( gap.connections().empty() );
    TEST_ASSERT_EQUAL( NoConnection, gap.connection_id( 0 ) );
    TEST_ASSERT_EQUAL( NoConnection, gap.connection_id( 1 ) );
    TEST_ASSERT_EQUAL( 0, gap.mtu( 1 ) );
    TEST_ASSERT_EQUAL( BLE_HS_CONN_HANDLE_NONE, gap.native_handle( 1 ) );
    TEST_ASSERT_EQUAL( BLE_HS_CONN_HANDLE_NONE, gap.native_handle( NoConnection ) );
}

TEST_CASE( "Gap advertising before the host is synced is refused", "[esp32ble][gap]" )
{
    reset();

    Gap::AdvertisingConfiguration configuration;

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Gap::get_instance().start_advertising( configuration ) );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Gap::get_instance().stop_advertising() );
    TEST_ASSERT_FALSE( Gap::get_instance().is_advertising() );
}

TEST_CASE( "Gap start_advertising reports an oversize advertisement before the state", "[esp32ble][gap]" )
{
    reset();

    Gap::AdvertisingConfiguration configuration;
    configuration.advertising = manufacturer_only( 25 );

    // Not started: the size is checked first
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::get_instance().start_advertising( configuration ) );

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_TRUE( wait_for_sync() );

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_SIZE, Gap::get_instance().start_advertising( configuration ) );
    TEST_ASSERT_FALSE( Gap::get_instance().is_advertising() );

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
}

TEST_CASE( "Gap advertises, refuses a second start and stops", "[esp32ble][gap]" )
{
    reset();

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_TRUE( wait_for_sync() );

    Gap::AdvertisingConfiguration configuration;
    configuration.advertising.manufacturer_data = { 1, 2, 3 };
    configuration.advertising.service_uuid      = uuid128();

    auto& gap = Gap::get_instance();

    TEST_ASSERT_EQUAL( ESP_OK, gap.start_advertising( configuration ) );
    TEST_ASSERT_TRUE( gap.is_advertising() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, gap.start_advertising( configuration ) );
    TEST_ASSERT_TRUE( gap.is_advertising() );

    TEST_ASSERT_EQUAL( ESP_OK, gap.stop_advertising() );
    TEST_ASSERT_FALSE( gap.is_advertising() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, gap.stop_advertising() );

    // And again after stopping
    TEST_ASSERT_EQUAL( ESP_OK, gap.start_advertising( configuration ) );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
    TEST_ASSERT_FALSE( gap.is_advertising() );
}

TEST_CASE( "Gap advertising ends with the host and starts again after a restart", "[esp32ble][gap]" )
{
    reset();

    Gap::AdvertisingConfiguration configuration;

    for ( int i = 0; i < 3; ++i )
    {
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
        TEST_ASSERT_TRUE( wait_for_sync() );
        TEST_ASSERT_EQUAL( ESP_OK, Gap::get_instance().start_advertising( configuration ) );
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
        TEST_ASSERT_FALSE( Gap::get_instance().is_advertising() );
    }
}
