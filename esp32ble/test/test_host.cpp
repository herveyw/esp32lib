/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <string>

#include "esp_heap_caps.h"
#include "unity.h"

#include "testsupport.h"

using namespace esp32ble;
using namespace esp32ble_test;

namespace
{
std::atomic<int> g_sync_calls{ 0 };
std::atomic<int> g_configure_calls{ 0 };

// A Host::Configuration member is invalid in the way the test says: start()
// must refuse it and leave nothing started.
void expect_refused( const Host::Configuration& configuration )
{
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, Host::get_instance().start( configuration ) );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );
    TEST_ASSERT_FALSE( Host::get_instance().is_synced() );
}
} // namespace

TEST_CASE( "Host start refuses a missing device name", "[esp32ble][host]" )
{
    reset();

    auto configuration        = valid_host();
    configuration.device_name = "";

    expect_refused( configuration );
}

TEST_CASE( "Host start refuses a device name one over the limit", "[esp32ble][host]" )
{
    reset();

    auto configuration        = valid_host();
    configuration.device_name = std::string( CONFIG_BT_NIMBLE_GAP_DEVICE_NAME_MAX_LEN + 1, 'n' );

    expect_refused( configuration );
}

TEST_CASE( "Host start accepts a device name of the longest length", "[esp32ble][host]" )
{
    reset();

    auto configuration        = valid_host();
    configuration.device_name = std::string( CONFIG_BT_NIMBLE_GAP_DEVICE_NAME_MAX_LEN, 'n' );

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
    TEST_ASSERT_TRUE( Host::get_instance().is_started() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
}

TEST_CASE( "Host start refuses an invalid UUID", "[esp32ble][host]" )
{
    reset();

    auto configuration             = valid_host();
    configuration.services[0].uuid = {}; // type 0 is not a UUID size
    expect_refused( configuration );

    configuration                                     = valid_host();
    configuration.services[0].characteristics[0].uuid = {};
    expect_refused( configuration );
}

TEST_CASE( "Host start refuses a repeated characteristic id", "[esp32ble][host]" )
{
    reset();

    auto configuration = valid_host();
    auto second        = readable( 1 ); // same id as the first
    second.uuid        = uuid16( 0xB001 );
    configuration.services[0].characteristics.push_back( second );

    expect_refused( configuration );

    // The same id in another service is repeated in the database too
    configuration = valid_host();
    Service other;
    other.uuid = uuid16( 0x1234 );
    other.characteristics.push_back( readable( 1 ) );
    configuration.services.push_back( other );

    expect_refused( configuration );
}

TEST_CASE( "Host start refuses a read or write flag without its handler", "[esp32ble][host]" )
{
    reset();

    auto configuration                                   = valid_host();
    configuration.services[0].characteristics[0].on_read = {};
    expect_refused( configuration );

    configuration                                         = valid_host();
    configuration.services[0].characteristics[0].flags    = BLE_GATT_CHR_F_WRITE;
    configuration.services[0].characteristics[0].on_write = {};
    expect_refused( configuration );

    configuration                                         = valid_host();
    configuration.services[0].characteristics[0].flags    = BLE_GATT_CHR_F_WRITE_NO_RSP;
    configuration.services[0].characteristics[0].on_write = {};
    expect_refused( configuration );
}

TEST_CASE( "Host start refuses a flag the library doesn't support", "[esp32ble][host]" )
{
    reset();

    auto configuration                                 = valid_host();
    configuration.services[0].characteristics[0].flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_INDICATE;

    expect_refused( configuration );
}

TEST_CASE( "Host start with no services syncs", "[esp32ble][host]" )
{
    reset();

    Host::Configuration configuration;
    configuration.device_name = "esp32ble-test";

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
    TEST_ASSERT_TRUE( wait_for_sync() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
}

TEST_CASE( "Host start syncs, calls on_sync, and refuses a second start", "[esp32ble][host]" )
{
    reset();

    g_sync_calls = 0;

    auto configuration    = valid_host();
    configuration.on_sync = []()
    {
        ++g_sync_calls;
    };

    TEST_ASSERT_FALSE( Host::get_instance().is_started() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
    TEST_ASSERT_TRUE( Host::get_instance().is_started() );
    TEST_ASSERT_TRUE( wait_for_sync() );
    TEST_ASSERT_EQUAL( 1, g_sync_calls.load() );

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Host::get_instance().start( configuration ) );
    TEST_ASSERT_TRUE( Host::get_instance().is_started() );

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );
    TEST_ASSERT_FALSE( Host::get_instance().is_synced() );
}

TEST_CASE( "Host stop without start is refused, twice too", "[esp32ble][host]" )
{
    reset();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Host::get_instance().stop() );

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, Host::get_instance().stop() );
}

TEST_CASE( "Host stops straight after start", "[esp32ble][host]" )
{
    reset();

    for ( int i = 0; i < 5; ++i )
    {
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
        TEST_ASSERT_FALSE( Host::get_instance().is_started() );
    }
}

TEST_CASE( "Host starts again after stop and syncs each time", "[esp32ble][host]" )
{
    reset();

    g_sync_calls = 0;

    auto configuration    = valid_host();
    configuration.on_sync = []()
    {
        ++g_sync_calls;
    };

    for ( int round = 1; round <= 3; ++round )
    {
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
        TEST_ASSERT_TRUE( wait_for_sync() );
        TEST_ASSERT_EQUAL( round, g_sync_calls.load() );
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
    }
}

TEST_CASE( "Host calls no callback after stop returns", "[esp32ble][host]" )
{
    reset();

    g_sync_calls = 0;

    auto configuration    = valid_host();
    configuration.on_sync = []()
    {
        ++g_sync_calls;
    };

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
    TEST_ASSERT_TRUE( wait_for_sync() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );

    const int calls = g_sync_calls.load();
    ::vTaskDelay( pdMS_TO_TICKS( 200 ) );
    TEST_ASSERT_EQUAL( calls, g_sync_calls.load() );
}

TEST_CASE( "Host start undoes everything when on_configure fails", "[esp32ble][host]" )
{
    reset();

    g_configure_calls = 0;

    auto configuration         = valid_host();
    configuration.on_configure = []()
    {
        ++g_configure_calls;
        return ESP_ERR_NOT_SUPPORTED;
    };

    TEST_ASSERT_EQUAL( ESP_ERR_NOT_SUPPORTED, Host::get_instance().start( configuration ) );
    TEST_ASSERT_EQUAL( 1, g_configure_calls.load() );
    TEST_ASSERT_FALSE( Host::get_instance().is_started() );

    // A failed start() can be retried
    configuration.on_configure = {};
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
    TEST_ASSERT_TRUE( wait_for_sync() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
}

TEST_CASE( "Host runs on_configure once per start, on the caller's task", "[esp32ble][host]" )
{
    reset();

    static TaskHandle_t configure_task;
    configure_task = nullptr;

    auto configuration         = valid_host();
    configuration.on_configure = []()
    {
        configure_task = ::xTaskGetCurrentTaskHandle();
        return ESP_OK;
    };

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( configuration ) );
    TEST_ASSERT_EQUAL_PTR( ::xTaskGetCurrentTaskHandle(), configure_task );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
}

TEST_CASE( "Host start and stop leak no memory", "[esp32ble][host]" )
{
    reset();

    // The first cycle allocates what NimBLE keeps for the life of the program
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_TRUE( wait_for_sync() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );

    const size_t before = heap_caps_get_free_size( MALLOC_CAP_INTERNAL );

    for ( int i = 0; i < 5; ++i )
    {
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
        TEST_ASSERT_TRUE( wait_for_sync() );
        TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
    }

    const size_t after = heap_caps_get_free_size( MALLOC_CAP_INTERNAL );

    // Allow for the heap's own bookkeeping to move a little
    TEST_ASSERT_GREATER_OR_EQUAL( before - 256, after );
}
