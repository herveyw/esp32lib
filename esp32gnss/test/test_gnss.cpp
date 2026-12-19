/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <string>
#include <string_view>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "unity.h"

#include "esp32gnss/gnss.h"
#include "esp32gnss/skytraqsetup.h"
#include "esp32sys/eventdispatcher.h"

// These tests need no receiver. The UART is put in its own loopback mode, so
// what a test writes to it is what the reader task reads, as if a receiver had
// sent it. A failed TEST_ASSERT leaves a test without running destructors, so
// each test stops what it started before it asserts.

namespace
{
using esp32gnss::Gnss;
using esp32gnss::GnssFix;
using esp32gnss::ReceiverState;
using esp32gnss::SatelliteView;

// Pins used only to configure the UART: nothing is wired to them. Not the
// S3's USB pins (19, 20); GPIO18 and GPIO17 are free on both boards.
constexpr gpio_num_t RxPin = GPIO_NUM_18;
constexpr gpio_num_t TxPin = GPIO_NUM_17;

constexpr uart_port_t Port = UART_NUM_1;

// "$<body>*<checksum>\r\n"
std::string sentence( std::string_view body )
{
    uint8_t sum = 0;

    for ( char c : body )
        sum ^= static_cast<uint8_t>( c );

    char checksum[8];
    snprintf( checksum, sizeof( checksum ), "*%02X\r\n", sum );

    return "$" + std::string( body ) + checksum;
}

// One epoch, with an invented position: 48° 07.038' N, 11° 31.000' E
std::string epoch( const char* time )
{
    return sentence( std::string( "GPGGA," ) + time + ",4807.0380,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,," ) +
           sentence( std::string( "GPRMC," ) + time + ",A,4807.0380,N,01131.0000,E,022.4,084.4,071226,,,A" );
}

// A receiver with no receiver: the sinks, the counts and a Gnss reading its
// own UART's loopback. count and the copies are used by the handlers, so they
// are declared before the dispatchers and outlive them; Gnss is last, so it
// is destroyed first, as its sinks must outlive it.
struct Rig
{
    std::atomic<int>                         fixes     = 0;
    GnssFix                                  last_fix  = {};
    std::atomic<int>                         views     = 0;
    SatelliteView                            last_view = {};
    esp32sys::EventDispatcher<GnssFix>       fix_sink{ 8 };
    esp32sys::EventDispatcher<SatelliteView> view_sink{ 4 };
    Gnss                                     gnss;

    bool start_sinks()
    {
        return fix_sink.start( { .handler = [this]( const GnssFix& fix )
                                 {
                                     last_fix = fix;
                                     fixes++;
                                 },
                                 .poll_timeout_ms = 20 } ) &&
               view_sink.start( { .handler = [this]( const SatelliteView& view )
                                  {
                                      last_view = view;
                                      views++;
                                  },
                                  .poll_timeout_ms = 20 } );
    }

    // Starts the sinks and Gnss, with the UART in loopback (unless it is a
    // test of a receiver that says nothing)
    esp_err_t start( bool loopback = true, esp32gnss::ReceiverSetup* setup = nullptr )
    {
        if ( !start_sinks() )
            return ESP_FAIL;

        esp_err_t result = gnss.start( { .baud_rate = 115200, .rx_pin = RxPin, .setup = setup, .sink = &fix_sink, .tx_pin = setup != nullptr ? TxPin : GPIO_NUM_NC, .uart = Port, .view_sink = &view_sink } );

        if ( result == ESP_OK && loopback )
            result = ::uart_set_loop_back( Port, true );

        return result;
    }

    // What a receiver would send
    void feed( const std::string& text )
    {
        ::uart_write_bytes( Port, text.data(), text.size() );
    }

    // The reader first, so nothing is posted once the sinks stop
    void stop()
    {
        gnss.stop();
        view_sink.stop();
        fix_sink.stop();
        view_sink.purge();
        fix_sink.purge();

        // Hand the pins back
        ::gpio_reset_pin( RxPin );
        ::gpio_reset_pin( TxPin );
    }

    // test_app runs at 100 Hz: waits are in whole 10 ms ticks
    template <typename Condition>
    static bool wait_for( Condition condition, int timeout_ms = 2000 )
    {
        for ( int waited = 0; waited < timeout_ms && !condition(); waited += 10 )
            ::vTaskDelay( 1 );

        return condition();
    }
};
} // namespace

TEST_CASE( "Gnss start refuses a configuration that can't work", "[esp32gnss][gnss]" )
{
    Rig  rig;
    bool sinks = rig.start_sinks();

    esp32gnss::SkyTraqSetup valid_setup;
    esp32gnss::SkyTraqSetup invalid_setup( { .baud_rate = 1234 } );

    const esp_err_t no_sink     = rig.gnss.start( { .rx_pin = RxPin, .sink = nullptr } );
    const esp_err_t no_rx       = rig.gnss.start( { .sink = &rig.fix_sink } );
    const esp_err_t no_tx_setup = rig.gnss.start( { .rx_pin = RxPin, .setup = &valid_setup, .sink = &rig.fix_sink } );
    const esp_err_t bad_setup   = rig.gnss.start( { .rx_pin = RxPin, .setup = &invalid_setup, .sink = &rig.fix_sink, .tx_pin = TxPin } );
    const bool      started     = rig.gnss.is_started();
    const bool      installed   = ::uart_is_driver_installed( Port );

    rig.stop();

    TEST_ASSERT_TRUE( sinks );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, no_sink );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, no_rx );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, no_tx_setup );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_ARG, bad_setup );
    TEST_ASSERT_FALSE( started );
    TEST_ASSERT_FALSE( installed ); // a refused start installs nothing
}

TEST_CASE( "Gnss start twice is refused and stop needs a start", "[esp32gnss][gnss]" )
{
    Rig rig;

    const esp_err_t stop_first = rig.gnss.stop();
    const esp_err_t first      = rig.start();
    const esp_err_t second     = rig.gnss.start( { .rx_pin = RxPin, .sink = &rig.fix_sink } );
    const bool      started    = rig.gnss.is_started();
    const esp_err_t stopped    = rig.gnss.stop();
    const esp_err_t stop_again = rig.gnss.stop();

    rig.stop();

    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, stop_first );
    TEST_ASSERT_EQUAL( ESP_OK, first );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, second );
    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ESP_OK, stopped );
    TEST_ASSERT_EQUAL( ESP_ERR_INVALID_STATE, stop_again );
}

TEST_CASE( "Gnss stop uninstalls the UART and start works again", "[esp32gnss][gnss]" )
{
    Rig  rig;
    bool installed_running = false;
    bool installed_stopped = true;
    bool restarted         = false;

    if ( rig.start() == ESP_OK )
    {
        installed_running = ::uart_is_driver_installed( Port );
        rig.gnss.stop();
        installed_stopped = ::uart_is_driver_installed( Port );

        restarted = rig.gnss.start( { .baud_rate = 115200, .rx_pin = RxPin, .sink = &rig.fix_sink } ) == ESP_OK;
    }

    rig.stop();

    TEST_ASSERT_TRUE( installed_running );
    TEST_ASSERT_FALSE( installed_stopped );
    TEST_ASSERT_TRUE( restarted );
}

TEST_CASE( "Gnss posts a fix for each epoch it reads", "[esp32gnss][gnss]" )
{
    Rig  rig;
    bool started = rig.start() == ESP_OK;
    bool got     = false;

    if ( started )
    {
        rig.feed( epoch( "120000.000" ) );
        got = Rig::wait_for( [&]()
                             {
                                 return rig.fixes >= 1;
                             } );

        rig.feed( epoch( "120001.000" ) );
        Rig::wait_for( [&]()
                       {
                           return rig.fixes >= 2;
                       } );
    }

    rig.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_TRUE( got );
    TEST_ASSERT_EQUAL( 2, rig.fixes.load() );

    TEST_ASSERT_DOUBLE_WITHIN( 0.0001, 48.1173, rig.last_fix.latitude_deg );
    TEST_ASSERT_DOUBLE_WITHIN( 0.0001, 11.5167, rig.last_fix.longitude_deg );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 545.4, rig.last_fix.altitude_m );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 84.4, rig.last_fix.course_deg );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 0.9, rig.last_fix.hdop );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 11.52, rig.last_fix.speed_mps ); // 22.4 knots
    TEST_ASSERT_EQUAL( 8, rig.last_fix.satellites_used );
    TEST_ASSERT_EQUAL( esp32gnss::FixQuality::Gps, rig.last_fix.quality );
    TEST_ASSERT_TRUE( rig.last_fix.has_position );
    TEST_ASSERT_TRUE( rig.last_fix.has_date );
    TEST_ASSERT_EQUAL( 2026, rig.last_fix.utc.year );
    TEST_ASSERT_EQUAL( 12, rig.last_fix.utc.month );
    TEST_ASSERT_EQUAL( 7, rig.last_fix.utc.day );
    TEST_ASSERT_EQUAL( 12, rig.last_fix.utc.hour );
    TEST_ASSERT_EQUAL( 0, rig.last_fix.utc.minute );
    TEST_ASSERT_EQUAL( 1, rig.last_fix.utc.second );
    TEST_ASSERT_GREATER_THAN( 0, rig.last_fix.received_us );
}

TEST_CASE( "Gnss posts a satellite view for a set of GSV sentences", "[esp32gnss][gnss]" )
{
    Rig  rig;
    bool started = rig.start() == ESP_OK;
    bool got     = false;

    if ( started )
    {
        rig.feed( sentence( "GPGSA,A,3,20,14,,,,,,,,,,,1.6,0.9,1.3" ) );
        rig.feed( sentence( "GPGSV,1,1,03,20,45,120,32,14,60,200,27,11,10,300,00" ) );
        // A view is complete when a sentence that isn't GSV follows: another
        // constellation's GSV might still come
        rig.feed( epoch( "120000.000" ) );
        got = Rig::wait_for( [&]()
                             {
                                 return rig.views >= 1;
                             } );
    }

    rig.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_TRUE( got );
    TEST_ASSERT_EQUAL( 1, rig.views.load() );
    TEST_ASSERT_EQUAL( 3, rig.last_view.satellites_in_view );
    TEST_ASSERT_EQUAL( 3, rig.last_view.satellite_count );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 0.9, rig.last_view.hdop );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 1.6, rig.last_view.pdop );
    TEST_ASSERT_FLOAT_WITHIN( 0.05, 1.3, rig.last_view.vdop );

    const esp32gnss::Satellite& first = rig.last_view.satellites[0];

    TEST_ASSERT_EQUAL( 20, first.prn );
    TEST_ASSERT_EQUAL( 45, first.elevation_deg );
    TEST_ASSERT_EQUAL( 120, first.azimuth_deg );
    TEST_ASSERT_EQUAL( 32, first.snr_dbhz );
    TEST_ASSERT_TRUE( first.position_known );
    TEST_ASSERT_TRUE( first.tracked );
    TEST_ASSERT_TRUE( first.used );
    TEST_ASSERT_FALSE( rig.last_view.satellites[2].tracked ); // SNR 0: not received
    TEST_ASSERT_FALSE( rig.last_view.satellites[2].used );
}

TEST_CASE( "Gnss counts what it reads", "[esp32gnss][gnss]" )
{
    const std::string good    = epoch( "120000.000" ); // two sentences
    const std::string bad_sum = "$GPGGA,120001.000,4807.0380,N,01131.0000,E,1,08,0.9,545.4,M,46.9,M,,*00\r\n";
    const std::string no_sum  = "$GPGGA,120002.000\r\n";
    const std::string all     = good + bad_sum + no_sum;

    Rig  rig;
    bool started = rig.start() == ESP_OK;

    if ( started )
    {
        rig.feed( all );
        Rig::wait_for( [&]()
                       {
                           return rig.gnss.statistics().bytes >= all.size();
                       } );
    }

    const esp32gnss::GnssStatistics statistics = rig.gnss.statistics();

    rig.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( all.size(), statistics.bytes );
    TEST_ASSERT_EQUAL( 2, statistics.sentences );
    TEST_ASSERT_EQUAL( 1, statistics.checksum_errors );
    TEST_ASSERT_EQUAL( 1, statistics.malformed );
    TEST_ASSERT_EQUAL( 0, statistics.dropped_events );
    TEST_ASSERT_GREATER_THAN( 0, statistics.last_byte_us );
}

TEST_CASE( "Gnss counts the fixes a full sink refuses and goes on reading", "[esp32gnss][gnss]" )
{
    // A dispatcher that is never started has a queue nobody empties
    constexpr int Epochs = 5;
    constexpr int Queue  = 2;

    std::atomic<int>                   views = 0;
    esp32sys::EventDispatcher<GnssFix> full{ Queue };
    Gnss                               gnss;

    bool started = gnss.start( { .baud_rate = 115200, .rx_pin = RxPin, .sink = &full } ) == ESP_OK;

    if ( started )
    {
        ::uart_set_loop_back( Port, true );

        for ( int i = 0; i < Epochs; i++ )
        {
            char time[16];
            snprintf( time, sizeof( time ), "12000%d.000", i );

            std::string text = epoch( time );
            ::uart_write_bytes( Port, text.data(), text.size() );
        }

        Rig::wait_for( [&]()
                       {
                           return gnss.statistics().sentences >= 2 * Epochs;
                       } );
    }

    const esp32gnss::GnssStatistics statistics = gnss.statistics();

    gnss.stop();
    full.purge();
    ::gpio_reset_pin( RxPin );

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( 2 * Epochs, statistics.sentences );
    TEST_ASSERT_EQUAL( Epochs - Queue, statistics.dropped_events );
}

TEST_CASE( "Gnss without a setup reports the receiver as configured", "[esp32gnss][gnss]" )
{
    Rig rig;

    const esp32gnss::ReceiverStatus before  = rig.gnss.receiver_status();
    bool                            started = rig.start() == ESP_OK;
    const esp32gnss::ReceiverStatus running = rig.gnss.receiver_status();

    rig.stop();

    const esp32gnss::ReceiverStatus after = rig.gnss.receiver_status();

    TEST_ASSERT_TRUE( started );

    TEST_ASSERT_EQUAL( ReceiverState::None, running.state );
    TEST_ASSERT_EQUAL( 115200, running.baud_rate );
    TEST_ASSERT_EQUAL( 0, running.update_rate_hz );
    TEST_ASSERT_EQUAL( 0, running.firmware_version );
    TEST_ASSERT_FALSE( running.searching );

    // All zero before start() and after stop()
    TEST_ASSERT_EQUAL( 0, before.baud_rate );
    TEST_ASSERT_EQUAL( 0, after.baud_rate );
    TEST_ASSERT_EQUAL( 0, after.update_rate_hz );
}

TEST_CASE( "Gnss posts nothing after stop returns", "[esp32gnss][gnss]" )
{
    Rig  rig;
    bool started = rig.start() == ESP_OK;

    if ( started )
    {
        rig.feed( epoch( "120000.000" ) );
        Rig::wait_for( [&]()
                       {
                           return rig.fixes >= 1;
                       } );
    }

    rig.gnss.stop();

    const int fixes = rig.fixes;

    // Anything still on the wire when it stopped must not arrive later
    ::vTaskDelay( 30 );

    const int later = rig.fixes;

    rig.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( fixes, later );
}

TEST_CASE( "Gnss with a setup and a silent receiver keeps Detecting and stops promptly", "[esp32gnss][gnss]" )
{
    // No loopback: the receiver says nothing, as with none fitted
    esp32gnss::SkyTraqSetup setup;

    Rig  rig;
    bool started = rig.start( false, &setup ) == ESP_OK;

    esp32gnss::ReceiverStatus status  = {};
    int64_t                   stop_us = -1;

    if ( started )
    {
        ::vTaskDelay( 100 ); // a second of requests unanswered

        status = rig.gnss.receiver_status();

        const int64_t from = ::esp_timer_get_time();
        rig.gnss.stop();
        stop_us = ::esp_timer_get_time() - from;
    }

    rig.stop();

    TEST_ASSERT_TRUE( started );
    TEST_ASSERT_EQUAL( ReceiverState::Detecting, status.state );
    TEST_ASSERT_EQUAL( 0, rig.fixes.load() );
    TEST_ASSERT_GREATER_OR_EQUAL( 0, stop_us );
    TEST_ASSERT_LESS_THAN( 1'000'000, stop_us ); // well under a second
}

TEST_CASE( "Gnss start and stop leak no memory", "[esp32gnss][gnss]" )
{
    // The first run allocates what the UART driver keeps
    {
        Rig rig;
        rig.start();
        rig.stop();
    }

    const size_t before = heap_caps_get_free_size( MALLOC_CAP_INTERNAL );

    for ( int i = 0; i < 5; i++ )
    {
        Rig  rig;
        bool started = rig.start() == ESP_OK;

        rig.feed( epoch( "120000.000" ) );
        ::vTaskDelay( 5 );
        rig.stop();

        TEST_ASSERT_TRUE( started );
    }

    const size_t after = heap_caps_get_free_size( MALLOC_CAP_INTERNAL );

    TEST_ASSERT_GREATER_OR_EQUAL( before - 256, after );
}
