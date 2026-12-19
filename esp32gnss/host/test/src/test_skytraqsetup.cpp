/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <algorithm>
#include <cstdint>

#include <gtest/gtest.h>

#include "fakereceiver.h"

using esp32gnss::ReceiverState;
using esp32gnss::SkyTraqMessage;
using esp32gnss::SkyTraqSetup;
using fake::Harness;

namespace
{

constexpr int64_t Second = 1'000'000;

bool is( const Harness& harness, ReceiverState state )
{
    return harness.status().state == state;
}

} // namespace

TEST( SkyTraqSetup, ValidConfigurations )
{
    EXPECT_TRUE( SkyTraqSetup().valid() );
    EXPECT_TRUE( SkyTraqSetup( { .baud_rate = 9600, .update_rate_hz = 1 } ).valid() );
    EXPECT_TRUE( SkyTraqSetup( { .baud_rate = 9600, .update_rate_hz = 2 } ).valid() );
    EXPECT_TRUE( SkyTraqSetup( { .baud_rate = 38400, .update_rate_hz = 10 } ).valid() );
    EXPECT_TRUE( SkyTraqSetup( { .baud_rate = 115200, .update_rate_hz = 20 } ).valid() );

    EXPECT_FALSE( SkyTraqSetup( { .baud_rate = 9600, .update_rate_hz = 4 } ).valid() );
    EXPECT_FALSE( SkyTraqSetup( { .baud_rate = 57600, .update_rate_hz = 20 } ).valid() );
    EXPECT_FALSE( SkyTraqSetup( { .baud_rate = 4800, .update_rate_hz = 1 } ).valid() );
    EXPECT_FALSE( SkyTraqSetup( { .baud_rate = 230400, .update_rate_hz = 1 } ).valid() );
    EXPECT_FALSE( SkyTraqSetup( { .baud_rate = 115200, .update_rate_hz = 3 } ).valid() );
    EXPECT_FALSE( SkyTraqSetup( { .baud_rate = 115200, .update_rate_hz = 0 } ).valid() );
}

TEST( SkyTraqSetup, StartsDetectingWithoutTouchingThePort )
{
    Harness harness;

    harness.begin();
    EXPECT_TRUE( is( harness, ReceiverState::Detecting ) );
    EXPECT_TRUE( harness.status().searching );
    EXPECT_EQ( harness.status().baud_rate, 0u );
    EXPECT_EQ( harness.link.rate_changes, 0 );
    EXPECT_TRUE( harness.link.written.empty() );
}

TEST( SkyTraqSetup, BringsAFactoryReceiverToRunning )
{
    Harness harness;

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().update_rate_hz, 10 );
    EXPECT_EQ( harness.status().firmware_version, 0x00020200u );
    EXPECT_EQ( harness.status().failed_request, 0 );
    EXPECT_EQ( harness.receiver.baud, 115200u );
    EXPECT_EQ( harness.receiver.rate_hz, 10 );
    EXPECT_EQ( harness.receiver.intervals.gll, 0 );

    // Ten fixes a second from then on
    harness.run( 5 * Second );
    EXPECT_GE( harness.fixes_since( 5 * Second ), 48u );
    EXPECT_TRUE( is( harness, ReceiverState::Running ) );
}

class SkyTraqSetupAtRate : public ::testing::TestWithParam<uint32_t>
{
};

TEST_P( SkyTraqSetupAtRate, FindsTheReceiverAndBringsItToRunning )
{
    Harness harness;

    harness.receiver.baud = GetParam();
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    90 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().update_rate_hz, 10 );
}

INSTANTIATE_TEST_SUITE_P( Candidates, SkyTraqSetupAtRate, ::testing::Values( 4800u, 9600u, 19200u, 38400u, 57600u, 115200u ) );

TEST( SkyTraqSetup, FindsAReceiverWithNmeaOffByItsReply )
{
    Harness harness;

    harness.receiver.baud      = 38400;
    harness.receiver.intervals = { 0, 0, 0, 0, 0, 0, 0 };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.status().state != ReceiverState::Detecting;
                                    },
                                    30 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 38400u );

    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    30 * Second ) );
    EXPECT_EQ( harness.receiver.intervals.gga, 1 );
}

TEST( SkyTraqSetup, KeepsSearchingWithoutAReceiver )
{
    Harness harness;

    harness.receiver.powered = false;
    harness.begin();
    harness.run( 30 * Second );

    EXPECT_TRUE( is( harness, ReceiverState::Detecting ) );
    EXPECT_FALSE( harness.status().searching );
    EXPECT_EQ( harness.status().baud_rate, 0u );
    EXPECT_TRUE( harness.fixes.empty() );
}

TEST( SkyTraqSetup, ReadsAReceiverThatCantHearUsAsItIs )
{
    Harness harness;

    harness.receiver.hears = false;
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    60 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 9600u );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::QuerySoftwareVersion );

    // Fixes kept arriving once a second, and the port stays at 9600 through the retries
    int changes = harness.link.rate_changes;

    harness.run( 150 * Second );
    EXPECT_GE( harness.fixes_since( 150 * Second ), 145u );
    EXPECT_EQ( harness.link.rate_changes, changes );
    EXPECT_LE( harness.configuring.size(), 4u );
}

TEST( SkyTraqSetup, ARefusedSerialRateLeavesItDegradedAtOneHertz )
{
    Harness harness;

    harness.receiver.refuse = { SkyTraqMessage::ConfigureSerialPort };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );

    // 10 Hz needs at least 38400: the update rate falls back to 1 Hz
    EXPECT_EQ( harness.status().baud_rate, 9600u );
    EXPECT_EQ( harness.status().update_rate_hz, 1 );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::ConfigureSerialPort );

    harness.run( 10 * Second );
    EXPECT_GE( harness.fixes_since( 10 * Second ), 9u );
}

TEST( SkyTraqSetup, ASerialRateAcknowledgedButIgnoredIsRevertedOncePerRetry )
{
    Harness harness;

    harness.receiver.ack_only = { SkyTraqMessage::ConfigureSerialPort };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 9600u );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::ConfigureSerialPort );

    // Each retry tries the change once: two port changes (there and back) per 60 s at most
    int changes = harness.link.rate_changes;

    harness.run( 130 * Second );
    EXPECT_LE( harness.link.rate_changes - changes, 2 * 3 );
    EXPECT_GE( harness.fixes_since( 130 * Second ), 100u );
    EXPECT_TRUE( is( harness, ReceiverState::Degraded ) );
}

TEST( SkyTraqSetup, AReceiverUnreadableAtTheNewRateIsBroughtBack )
{
    Harness harness;

    harness.receiver.unreadable = { 115200 };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 9600u );
    EXPECT_EQ( harness.receiver.baud, 9600u );
    EXPECT_EQ( harness.status().update_rate_hz, 1 );
}

TEST( SkyTraqSetup, AReceiverUnreadableAtTheNewRateWhileAtTenHertzIsBroughtBack )
{
    // Already at 10 Hz on 38400, where all seven sentences fit: the revert asks
    // for 1 Hz blind, and the update rate is set again once the old rate is back
    Harness harness;

    harness.receiver.baud       = 38400;
    harness.receiver.rate_hz    = 10;
    harness.receiver.unreadable = { 115200 };
    harness.begin( 38400 );
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 38400u );
    EXPECT_EQ( harness.receiver.baud, 38400u );
    EXPECT_EQ( harness.status().update_rate_hz, 10 );
    EXPECT_EQ( harness.receiver.rate_hz, 10 );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::ConfigureSerialPort );

    // Ten fixes a second between the retries, which each try the change once
    harness.run( 5 * Second );
    EXPECT_GE( harness.fixes_since( 5 * Second ), 45u );

    harness.run( 130 * Second );
    EXPECT_TRUE( is( harness, ReceiverState::Degraded ) );
    EXPECT_EQ( harness.receiver.baud, 38400u );
}

TEST( SkyTraqSetup, AReceiverLeftUnreadableIsFoundAfterABegin )
{
    // An ESP32 reset left the receiver at 115200, where it can't be read but still hears
    Harness harness;

    harness.receiver.baud       = 115200;
    harness.receiver.rate_hz    = 10;
    harness.receiver.unreadable = { 115200 };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.status().baud_rate == 9600u;
                                    },
                                    60 * Second ) );
    EXPECT_EQ( harness.receiver.baud, 9600u );

    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 9600u );
}

TEST( SkyTraqSetup, ASerialRateAcknowledgedAtTheNewRateIsVerified )
{
    // The receiver switches before it acknowledges, so the ACK is garbled at
    // the old rate: the change is verified at the new rate instead
    Harness harness;

    harness.receiver.ack_at_new_rate = true;
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    30 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().update_rate_hz, 10 );
    EXPECT_EQ( harness.status().failed_request, 0 );
    EXPECT_EQ( std::count( harness.receiver.heard.begin(), harness.receiver.heard.end(), SkyTraqMessage::ConfigureSerialPort ), 1 );

    // In one pass: not lost and found again at the new rate
    EXPECT_EQ( harness.configuring.size(), 1u );
}

TEST( SkyTraqSetup, LowersTheUpdateRateBeforeLoweringTheSerialRate )
{
    Harness harness( { .baud_rate = 38400, .update_rate_hz = 5 } );

    harness.receiver.baud    = 115200;
    harness.receiver.rate_hz = 10;
    harness.begin( 115200 );
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    30 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 38400u );
    EXPECT_EQ( harness.status().update_rate_hz, 5 );

    // 1 Hz was asked for before the serial rate
    const auto& heard = harness.receiver.heard;
    auto        rate  = std::find( heard.begin(), heard.end(), SkyTraqMessage::ConfigureUpdateRate );
    auto        baud  = std::find( heard.begin(), heard.end(), SkyTraqMessage::ConfigureSerialPort );

    ASSERT_NE( rate, heard.end() );
    EXPECT_LT( rate, baud );
}

TEST( SkyTraqSetup, AnUpdateRateNotAppliedLeavesItDegraded )
{
    Harness harness;

    harness.receiver.ack_only = { SkyTraqMessage::ConfigureUpdateRate };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().update_rate_hz, 1 );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::ConfigureUpdateRate );
}

TEST( SkyTraqSetup, RefusedSentencesAtTenHertzOn38400 )
{
    Harness harness( { .baud_rate = 38400, .update_rate_hz = 10 } );

    harness.receiver.refuse = { SkyTraqMessage::ConfigureNmea };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );

    // All seven sentences still fit 38400 at 10 Hz, so the rate is set, but not Running
    EXPECT_EQ( harness.status().baud_rate, 38400u );
    EXPECT_EQ( harness.status().update_rate_hz, 10 );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::ConfigureNmea );

    harness.run( 5 * Second );
    EXPECT_GE( harness.fixes_since( 5 * Second ), 45u );
}

TEST( SkyTraqSetup, ASaturatedReceiverIsBroughtToRunning )
{
    // 10 Hz with every sentence at 9600: replies queue seconds behind the output
    Harness harness;

    harness.receiver.rate_hz = 10;
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    90 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().update_rate_hz, 10 );
}

TEST( SkyTraqSetup, ASaturatedReceiverWhoseRepliesComeTooLateIsSlowedBlind )
{
    // Replies about 8 s late, as measured at the worst: every request goes
    // unanswered until the blind requests bring the output within the link
    Harness harness;

    harness.receiver.rate_hz     = 10;
    harness.receiver.tx_capacity = 8192;

    // Running before the ESP32 starts, so its output buffer is already full
    harness.run( 15 * Second );
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    90 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().firmware_version, 0x00020200u );

    // The blind 1 Hz request was heard before anything else was applied
    const auto& heard = harness.receiver.heard;
    auto        rate  = std::find( heard.begin(), heard.end(), SkyTraqMessage::ConfigureUpdateRate );
    auto        baud  = std::find( heard.begin(), heard.end(), SkyTraqMessage::ConfigureSerialPort );

    ASSERT_NE( rate, heard.end() );
    EXPECT_LT( rate, baud );
}

TEST( SkyTraqSetup, CarriesOnWhenTheVersionQueryIsRefused )
{
    Harness harness;

    harness.receiver.refuse = { SkyTraqMessage::QuerySoftwareVersion };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    30 * Second ) );
    EXPECT_EQ( harness.status().firmware_version, 0u );
}

TEST( SkyTraqSetup, ALostBlindRequestIsRecoveredByTheRetry )
{
    // A refused version query, then the first blind request after a failed rate change lost on the wire
    Harness harness;

    harness.receiver.unreadable = { 115200 };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.link.baud == 115200u && harness.status().state == ReceiverState::Configuring;
                                    },
                                    30 * Second ) );
    harness.receiver.lose_next = 1;

    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    60 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 9600u );

    harness.run( 10 * Second );
    EXPECT_GE( harness.fixes_since( 10 * Second ), 9u );
}

namespace
{

// Running, then the version query goes unanswered when supervision starts
// Configuring (a sentence that was turned off reappears, at another update
// rate, as if the settings were lost): the blind requests are applied, but the version still isn't
// answered, so the setup settles in Degraded at the rate the blind requests
// left. From then on the receiver answers the update rate query or not.
void run_into_blind_recovery( Harness& harness, bool answers_update_rate )
{
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );

    harness.receiver.ignore.insert( SkyTraqMessage::QuerySoftwareVersion );

    if ( !answers_update_rate )
        harness.receiver.ignore.insert( SkyTraqMessage::QueryUpdateRate );

    harness.receiver.rate_hz       = 5;
    harness.receiver.intervals.gll = 1;
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    60 * Second ) );

    EXPECT_EQ( harness.status().baud_rate, 115200u );
    EXPECT_EQ( harness.status().update_rate_hz, 0 );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::QuerySoftwareVersion );
    EXPECT_EQ( harness.receiver.rate_hz, 1 );
    EXPECT_EQ( harness.receiver.intervals.gll, 0 );
}

} // namespace

TEST( SkyTraqSetup, ABlindRecoveryFromRunningTakesTheAnsweredUpdateRate )
{
    Harness harness;

    run_into_blind_recovery( harness, true );

    // Supervision's query gives the rate, and fixes arrive at it
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.status().update_rate_hz != 0;
                                    },
                                    12 * Second ) );
    EXPECT_EQ( harness.status().update_rate_hz, 1 );
    EXPECT_EQ( harness.status().failed_request, SkyTraqMessage::QuerySoftwareVersion );

    harness.run( 20 * Second );
    EXPECT_GE( harness.fixes_since( 20 * Second ), 18u );
    EXPECT_TRUE( is( harness, ReceiverState::Degraded ) );
}

TEST( SkyTraqSetup, ABlindRecoveryFromRunningWithTheUpdateRateUnansweredStaysUnknown )
{
    Harness harness;

    run_into_blind_recovery( harness, false );

    // Supervision's query fails: the rate stays unknown, and fixes still arrive
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.status().failed_request == SkyTraqMessage::QueryUpdateRate;
                                    },
                                    15 * Second ) );
    EXPECT_EQ( harness.status().update_rate_hz, 0 );

    harness.run( 20 * Second );
    EXPECT_GE( harness.fixes_since( 20 * Second ), 18u );
    EXPECT_TRUE( is( harness, ReceiverState::Degraded ) );
    EXPECT_EQ( harness.status().update_rate_hz, 0 );
}

TEST( SkyTraqSetup, SilenceMeansDetecting )
{
    Harness harness;

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );

    harness.receiver.powered = false;
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Detecting );
                                    },
                                    4 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 0u );
    EXPECT_EQ( harness.status().update_rate_hz, 0 );
}

TEST( SkyTraqSetup, AReceiverThatRestartsIsFoundWithinEightSeconds )
{
    Harness harness;

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );

    harness.receiver.power_cycle();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.status().state == ReceiverState::Configuring;
                                    },
                                    8 * Second ) );
    EXPECT_EQ( harness.status().baud_rate, 9600u );

    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );
    EXPECT_EQ( harness.receiver.baud, 115200u );
}

TEST( SkyTraqSetup, AReceiverThatRestartsWhileConfiguringIsFoundAgain )
{
    Harness harness;

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Configuring );
                                    },
                                    20 * Second ) );

    harness.receiver.power_cycle();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    30 * Second ) );
}

TEST( SkyTraqSetup, LostSentenceSettingsAtUnchangedRatesAreMadeAgainOncePerMinute )
{
    // The wanted rates are the defaults, so only the extra sentences show the restart
    Harness harness( { .baud_rate = 9600, .update_rate_hz = 1 } );

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );
    size_t before = harness.configuring.size();

    harness.receiver.power_cycle();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.configuring.size() > before;
                                    },
                                    5 * Second ) );
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );
    EXPECT_EQ( harness.receiver.intervals.gll, 0 );

    // A second restart within the minute is left alone until it may run again
    harness.receiver.power_cycle();
    harness.run( 10 * Second );
    EXPECT_EQ( harness.configuring.size(), before + 1 );
    EXPECT_TRUE( is( harness, ReceiverState::Running ) );
}

TEST( SkyTraqSetup, SupervisionNoticesAChangedUpdateRate )
{
    Harness harness;

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );
    size_t before = harness.configuring.size();

    harness.receiver.rate_hz = 5;
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return harness.configuring.size() > before;
                                    },
                                    12 * Second ) );
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );
    EXPECT_EQ( harness.receiver.rate_hz, 10 );
}

TEST( SkyTraqSetup, DegradedRetriesEveryMinute )
{
    Harness harness;

    harness.receiver.refuse = { SkyTraqMessage::ConfigureSerialPort };
    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Degraded );
                                    },
                                    30 * Second ) );
    size_t before = harness.configuring.size();

    harness.run( 200 * Second );
    size_t retries = harness.configuring.size() - before;

    EXPECT_GE( retries, 3u );
    EXPECT_LE( retries, 4u );

    for ( size_t i = before + 1; i < harness.configuring.size(); ++i )
        EXPECT_GE( harness.configuring[i] - harness.configuring[i - 1], 59 );

    // Once the refusal stops, a retry reaches Running
    harness.receiver.refuse.clear();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    70 * Second ) );
}

TEST( SkyTraqSetup, BeginOnAUsedSetupStartsAgain )
{
    Harness harness;

    harness.begin();
    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );

    harness.begin( 9600 );
    EXPECT_TRUE( is( harness, ReceiverState::Detecting ) );
    EXPECT_TRUE( harness.status().searching );
    EXPECT_EQ( harness.status().baud_rate, 0u );
    EXPECT_EQ( harness.status().firmware_version, 0u );

    ASSERT_TRUE( harness.run_until( [&]
                                    {
                                        return is( harness, ReceiverState::Running );
                                    },
                                    20 * Second ) );
}
