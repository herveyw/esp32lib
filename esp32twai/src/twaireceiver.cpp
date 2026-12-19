/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

// TwaiReceiver wires an ITwai source to an esp32sys::EventDispatcher. It is
// also meant to be read: an application that connects Twai to its own sink
// has to get the same things right, and the comments say why each step
// comes where it does.

#include "esp_log.h"

#include "esp32twai/twaireceiver.h"

static const char* TAG = "esp32twai";

namespace esp32twai
{
TwaiReceiver::TwaiReceiver( ITwai& twai, size_t queue_length )
    : _dispatcher( queue_length ), _twai( twai )
{
}

TwaiReceiver::~TwaiReceiver()
{
    // The source posts to _dispatcher, so it must stop before _dispatcher is
    // destroyed
    stop();
}

TwaiAcceptFilter TwaiReceiver::accept_filter() const
{
    return _accept_filter;
}

uint32_t TwaiReceiver::dropped() const
{
    return _dispatcher.dropped();
}

bool TwaiReceiver::is_started() const
{
    return _started;
}

esp_err_t TwaiReceiver::set_accept_filter( const TwaiAcceptFilter& filter )
{
    if ( !filter.valid() )
    {
        ESP_LOGE( TAG, "TwaiReceiver Invalid accept filter" );
        return ESP_ERR_INVALID_ARG;
    }

    // A self-test run accepts every frame, so its own frame comes back
    // whatever the filter: the new one waits for the next start(), like a
    // filter set while stopped
    if ( _started && _mode != ITwai::Mode::SelfTest )
    {
        // Applied first and kept only if the source took it, so the kept
        // filter is always the one in use
        esp_err_t result = _twai.set_accept_filter( filter );

        if ( result != ESP_OK )
        {
            ESP_LOGE( TAG, "TwaiReceiver Source refused the accept filter: %s", ::esp_err_to_name( result ) );
            return result;
        }
    }

    _accept_filter = filter;

    return ESP_OK;
}

esp_err_t TwaiReceiver::start( const Configuration& configuration )
{
    // Checked before anything changes: a rejected start() leaves everything
    // as it is
    if ( _started )
        return ESP_ERR_INVALID_STATE;

    if ( !configuration.handler )
    {
        ESP_LOGE( TAG, "TwaiReceiver Start, no handler" );
        return ESP_ERR_INVALID_ARG;
    }

    // The dispatcher first, so the source has somewhere to post from its
    // first frame
    if ( !_dispatcher.start( { .handler         = configuration.handler,
                               .poll_timeout_ms = configuration.poll_timeout_ms,
                               .settings        = configuration.task } ) )
    {
        ESP_LOGE( TAG, "TwaiReceiver Start, the receive task couldn't be started" );
        return ESP_FAIL;
    }

    // The source's configuration: the mirrored members as given, and the
    // two that are the receiver's own, its dispatcher and the kept filter
    esp_err_t result = _twai.start( { .accept_filter = ( configuration.mode == ITwai::Mode::SelfTest ) ? TwaiAcceptFilter{} : _accept_filter,
                                      .mode          = configuration.mode,
                                      .rx            = configuration.rx,
                                      .tx            = configuration.tx,
                                      .sink          = &_dispatcher } );

    if ( result != ESP_OK )
    {
        // Undo the first step: a failed ITwai::start() leaves no node, so
        // with the dispatcher stopped too, start() can be retried. Nothing
        // was posted, so there is nothing to purge.
        _dispatcher.stop();

        ESP_LOGE( TAG, "TwaiReceiver Start failed: %s", ::esp_err_to_name( result ) );
        return result;
    }

    _mode    = configuration.mode;
    _started = true;

    return ESP_OK;
}

esp_err_t TwaiReceiver::stop()
{
    if ( !_started )
        return ESP_ERR_INVALID_STATE;

    // The source first: once ITwai::stop() returns, nothing more is posted,
    // even from an ISR still running on the other core
    esp_err_t result = _twai.stop();

    // Then the task, which waits for the handler in progress to return
    _dispatcher.stop();

    // Frames still queued belong to this run: discard them, or the next
    // start() would deliver them first
    _dispatcher.purge();

    _started = false;

    return result;
}

} // namespace esp32twai
