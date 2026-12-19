/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <cstdint>

#include "unity.h"

#include "esp32twai/twaiacceptfilter.h"

using esp32twai::TwaiAcceptFilter;

TEST_CASE( "TwaiAcceptFilter empty accepts every identifier", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_EQUAL( 0, filter.count );
    TEST_ASSERT_TRUE( filter.valid() );
    TEST_ASSERT_TRUE( filter.accepts( 0 ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x7FF ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x1FFFFFFF ) );
    TEST_ASSERT_TRUE( filter.accepts( UINT32_MAX ) );
}

TEST_CASE( "TwaiAcceptFilter single identifier accepts only that one", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0x123 ) );
    TEST_ASSERT_EQUAL( 1, filter.count );
    TEST_ASSERT_TRUE( filter.valid() );
    TEST_ASSERT_TRUE( filter.accepts( 0x123 ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x122 ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x124 ) );
    TEST_ASSERT_FALSE( filter.accepts( 0 ) );
}

TEST_CASE( "TwaiAcceptFilter span includes both ends and nothing beside them", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0x100, 0x1FF ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x0FF ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x100 ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x17F ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x1FF ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x200 ) );
}

TEST_CASE( "TwaiAcceptFilter accepts an identifier in any of several spans", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0x300, 0x30F ) );
    TEST_ASSERT_TRUE( filter.add( 0x100 ) );
    TEST_ASSERT_TRUE( filter.add( 0x200, 0x2FF ) );

    TEST_ASSERT_TRUE( filter.accepts( 0x100 ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x2AB ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x30F ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x101 ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x310 ) );
    TEST_ASSERT_FALSE( filter.accepts( 0 ) );
}

TEST_CASE( "TwaiAcceptFilter overlapping spans accept their union", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0x10, 0x20 ) );
    TEST_ASSERT_TRUE( filter.add( 0x18, 0x30 ) );

    TEST_ASSERT_FALSE( filter.accepts( 0x0F ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x10 ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x25 ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x30 ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x31 ) );
}

TEST_CASE( "TwaiAcceptFilter holds the extremes of the identifier range", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0 ) );
    TEST_ASSERT_TRUE( filter.add( UINT32_MAX ) );

    TEST_ASSERT_TRUE( filter.accepts( 0 ) );
    TEST_ASSERT_TRUE( filter.accepts( UINT32_MAX ) );
    TEST_ASSERT_FALSE( filter.accepts( 1 ) );
    TEST_ASSERT_FALSE( filter.accepts( UINT32_MAX - 1 ) );

    TwaiAcceptFilter everything;

    TEST_ASSERT_TRUE( everything.add( 0, UINT32_MAX ) );
    TEST_ASSERT_TRUE( everything.accepts( 0 ) );
    TEST_ASSERT_TRUE( everything.accepts( 0x12345678 ) );
    TEST_ASSERT_TRUE( everything.accepts( UINT32_MAX ) );
}

TEST_CASE( "TwaiAcceptFilter add refuses a span whose low is above its high", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0x100 ) );
    TEST_ASSERT_FALSE( filter.add( 0x200, 0x1FF ) );

    // Unchanged
    TEST_ASSERT_EQUAL( 1, filter.count );
    TEST_ASSERT_TRUE( filter.valid() );
    TEST_ASSERT_FALSE( filter.accepts( 0x1FF ) );
    TEST_ASSERT_FALSE( filter.accepts( 0x200 ) );
}

TEST_CASE( "TwaiAcceptFilter holds MaxSpans spans and refuses one more", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    for ( uint32_t i = 0; i < TwaiAcceptFilter::MaxSpans; i++ )
        TEST_ASSERT_TRUE( filter.add( i * 0x10 ) );

    TEST_ASSERT_EQUAL( TwaiAcceptFilter::MaxSpans, filter.count );
    TEST_ASSERT_TRUE( filter.valid() );

    // The last span is found
    TEST_ASSERT_TRUE( filter.accepts( ( TwaiAcceptFilter::MaxSpans - 1 ) * 0x10 ) );

    // One more is refused and changes nothing
    TEST_ASSERT_FALSE( filter.add( 0x7000 ) );
    TEST_ASSERT_FALSE( filter.add( 0x7000, 0x7FFF ) );
    TEST_ASSERT_EQUAL( TwaiAcceptFilter::MaxSpans, filter.count );
    TEST_ASSERT_FALSE( filter.accepts( 0x7000 ) );
}

TEST_CASE( "TwaiAcceptFilter valid checks the count and every span", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.valid() );

    filter.count    = 1;
    filter.spans[0] = { .low = 5, .high = 5 };
    TEST_ASSERT_TRUE( filter.valid() );

    filter.spans[0] = { .low = 6, .high = 5 };
    TEST_ASSERT_FALSE( filter.valid() );

    // A bad span beyond the count is not in use
    filter.spans[0] = { .low = 1, .high = 2 };
    filter.spans[1] = { .low = 9, .high = 3 };
    TEST_ASSERT_TRUE( filter.valid() );

    // The bad span in use, last
    filter.count = 2;
    TEST_ASSERT_FALSE( filter.valid() );

    filter.count = TwaiAcceptFilter::MaxSpans + 1;
    TEST_ASSERT_FALSE( filter.valid() );
}

TEST_CASE( "TwaiAcceptFilter accepts never reads past MaxSpans", "[esp32twai][acceptfilter]" )
{
    // A count above MaxSpans isn't valid(), but accepts() runs in an ISR and
    // must stay in the array whatever it is given
    TwaiAcceptFilter filter;

    filter.spans[0] = { .low = 7, .high = 7 };
    filter.count    = 1000;

    TEST_ASSERT_FALSE( filter.valid() );
    TEST_ASSERT_TRUE( filter.accepts( 7 ) );
    TEST_ASSERT_FALSE( filter.accepts( 8 ) );
}

TEST_CASE( "TwaiAcceptFilter copies keep their spans", "[esp32twai][acceptfilter]" )
{
    TwaiAcceptFilter filter;

    TEST_ASSERT_TRUE( filter.add( 0x100, 0x10F ) );
    TEST_ASSERT_TRUE( filter.add( 0x200 ) );

    TwaiAcceptFilter copy = filter;

    // Changing the original leaves the copy alone
    TEST_ASSERT_TRUE( filter.add( 0x300 ) );

    TEST_ASSERT_EQUAL( 2, copy.count );
    TEST_ASSERT_TRUE( copy.accepts( 0x105 ) );
    TEST_ASSERT_TRUE( copy.accepts( 0x200 ) );
    TEST_ASSERT_FALSE( copy.accepts( 0x300 ) );
    TEST_ASSERT_TRUE( filter.accepts( 0x300 ) );
}
