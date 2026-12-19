/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <atomic>
#include <cinttypes>
#include <memory>

#include "esp_log.h"

#include "host/ble_hs.h"
#include "nimble/nimble_port.h"

#include "esp32ble/gap.h"
#include "esp32ble/peripheral.h"
#include "esp32sys/mutex.h"

#include "core.h"

namespace esp32ble
{
static const char* TAG = "esp32ble";

namespace
{
// How long Peripheral waits before trying to advertise again after a failure
constexpr uint32_t RetryMs = 1000;

// Peripheral's state, kept out of the public header (it holds NimBLE types).
// Everything but the lifecycle is used on the host task, or while the host
// isn't running.
struct State
{
    Peripheral::Configuration configuration   = {};
    ble_npl_event             event           = {}; // advertise now
    esp32sys::Mutex           lifecycle       = {};
    bool                      npl_ready       = false; // event and retry initialised
    int                       own_connections = 0;     // made by its advertising and still open
    ble_npl_callout           retry           = {};
    std::atomic<bool>         started         = false;
    std::atomic<bool>         stopping        = false;
};

State& state()
{
    static State state;
    return state;
}

void advertise( ble_npl_event* event );

// Advertise from the host task's queue: never inside an event, before NimBLE
// has deleted the connection that ended. Queuing an event already queued does
// nothing, so this runs once per trigger.
void schedule()
{
    State& self = state();

    if ( !self.stopping && self.npl_ready )
        ::ble_npl_eventq_put( ::nimble_port_get_dflt_eventq(), &self.event );
}

void advertise( ble_npl_event* event )
{
    State& self = state();
    Core&  core = Core::get_instance();

    // After a reset, sync schedules again
    if ( self.stopping || !core.is_synced() )
        return;

    // One connection at a time
    if ( self.own_connections > 0 || core.is_advertising() )
        return;

    auto record = std::make_shared<Core::AdvertisingRecord>();

    record->configuration.advertising          = self.configuration.advertising;
    record->configuration.on_connection_failed = self.configuration.on_connection_failed;
    record->on_attached                        = []()
    {
        state().own_connections++;
    };
    record->on_complete = []()
    {
        schedule();
    };
    record->on_ended = []()
    {
        state().own_connections--;
        schedule();
    };

    int       nimble_result = 0;
    esp_err_t error         = core.start_advertising( record, Owner::Peripheral, nimble_result );

    if ( error == ESP_OK )
    {
        if ( self.configuration.on_advertising_started )
            self.configuration.on_advertising_started( {} );

        return;
    }

    ESP_LOGW( TAG, "Peripheral can't advertise (%s); retrying in %" PRIu32 " ms", ::esp_err_to_name( error ), RetryMs );

    if ( self.configuration.on_advertising_failed )
        self.configuration.on_advertising_failed( { .reason = nimble_result != 0 ? nimble_result : BLE_HS_EUNKNOWN } );

    ::ble_npl_callout_reset( &self.retry, ::ble_npl_time_ms_to_ticks32( RetryMs ) );
}

// After the host task has ended, before NimBLE is deinitialised
void teardown()
{
    State& self = state();

    if ( !self.npl_ready )
        return;

    ::ble_npl_callout_stop( &self.retry );
    ::ble_npl_callout_deinit( &self.retry );
    ble_npl_event_deinit( &self.event ); // a macro in NimBLE's port, so not ::-qualified

    self.npl_ready = false;
}
} // namespace

Peripheral& Peripheral::get_instance()
{
    static Peripheral peripheral;
    return peripheral;
}

bool Peripheral::is_started() const
{
    return state().started;
}

esp_err_t Peripheral::start( const Configuration& configuration )
{
    State&              self = state();
    esp32sys::LockGuard lifecycle( self.lifecycle );

    if ( self.started )
        return ESP_ERR_INVALID_STATE;

    // An advertisement that can never fit is reported here, not retried for ever
    esp_err_t error = Gap::validate( configuration.advertising, configuration.host.device_name );

    if ( error != ESP_OK )
        return error;

    self.configuration   = configuration;
    self.own_connections = 0;
    self.stopping        = false;

    // The host's callbacks are called as usual; Peripheral adds its own work
    Host::Configuration host = configuration.host;

    host.on_configure = [application = configuration.host.on_configure]()
    {
        // NimBLE's event queue exists once the port is initialised
        State& self = state();

        ::ble_npl_event_init( &self.event, advertise, nullptr );
        ::ble_npl_callout_init( &self.retry, ::nimble_port_get_dflt_eventq(), advertise, nullptr );
        self.npl_ready = true;

        return application ? application() : ESP_OK;
    };

    host.on_sync = [application = configuration.host.on_sync]()
    {
        if ( application )
            application();

        schedule();
    };

    if ( ( error = Core::get_instance().start( host, Owner::Peripheral, teardown ) ) != ESP_OK )
        return error;

    self.started = true;

    return ESP_OK;
}

esp_err_t Peripheral::stop()
{
    State&              self = state();
    esp32sys::LockGuard lifecycle( self.lifecycle );

    if ( !self.started )
        return ESP_ERR_INVALID_STATE;

    // Nothing advertises from now on; stopping the host ends the advertising
    self.stopping = true;

    esp_err_t error = Core::get_instance().stop( Owner::Peripheral );

    if ( error != ESP_OK )
    {
        self.stopping = false;
        return error;
    }

    self.started = false;

    return ESP_OK;
}

} // namespace esp32ble
