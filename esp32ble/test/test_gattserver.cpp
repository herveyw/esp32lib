/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include "unity.h"

#include "testsupport.h"

using namespace esp32ble;
using namespace esp32ble_test;

namespace
{
const uint8_t g_value[] = { 1, 2, 3 };
}

TEST_CASE( "GattServer notify without a started host is refused", "[esp32ble][gattserver]" )
{
    reset();

    auto& server = GattServer::get_instance();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, server.notify( 1, g_value ) );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, server.notify( 1, 1, g_value ) );
    TEST_ASSERT_FALSE( server.is_subscribed( 1 ) );
    TEST_ASSERT_FALSE( server.is_subscribed( 1, 1 ) );
}

TEST_CASE( "GattServer notify with no connection", "[esp32ble][gattserver]" )
{
    reset();

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_TRUE( wait_for_sync() );

    auto& server = GattServer::get_instance();

    // To one connection that doesn't exist, for a characteristic that does and one that doesn't
    TEST_ASSERT_EQUAL( ESP_ERR_NOT_FOUND, server.notify( 7, 1, g_value ) );
    TEST_ASSERT_EQUAL( ESP_ERR_NOT_FOUND, server.notify( 7, 99, g_value ) );

    // Nobody subscribed
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, server.notify( 1, g_value ) );
    TEST_ASSERT_FALSE( server.is_subscribed( 1 ) );
    TEST_ASSERT_FALSE( server.is_subscribed( 7, 1 ) );
    TEST_ASSERT_FALSE( server.is_subscribed( 99 ) );

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );
}

TEST_CASE( "GattServer notify after stop is refused", "[esp32ble][gattserver]" )
{
    reset();

    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().start( valid_host() ) );
    TEST_ASSERT_TRUE( wait_for_sync() );
    TEST_ASSERT_EQUAL( ESP_OK, Host::get_instance().stop() );

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, GattServer::get_instance().notify( 1, g_value ) );
}
