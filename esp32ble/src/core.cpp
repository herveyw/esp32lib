/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#include <algorithm>
#include <cinttypes>
#include <cstring>
#include <optional>
#include <utility>

#include "esp_log.h"

#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "core.h"

// With connection reattempt on, a peripheral link that fails early is deleted
// and advertising restarted inside NimBLE, with no connect or disconnect event:
// the library would keep a connection that no longer exists, and advertising it
// didn't start.
#if CONFIG_BT_NIMBLE_ENABLE_CONN_REATTEMPT
#error "esp32ble needs CONFIG_BT_NIMBLE_ENABLE_CONN_REATTEMPT off"
#endif

namespace esp32ble
{
static const char* TAG = "esp32ble";

namespace
{
// The ATT MTU until the central exchanges it
constexpr uint16_t DefaultMtu = 23;

// A legacy advertising packet: the advertisement or the scan response
constexpr size_t PacketSize = 31;

// The properties 1.0 supports; Host::start() refuses any other, so supporting
// more later changes nothing for existing applications
constexpr ble_gatt_chr_flags SupportedFlags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY;

// What a UUID costs in an advertising packet: length, type and the UUID
size_t advertised_size( const ble_uuid_any_t& uuid )
{
    switch ( uuid.u.type )
    {
        case BLE_UUID_TYPE_16:
            return 2 + 2;
        case BLE_UUID_TYPE_32:
            return 2 + 4;
        case BLE_UUID_TYPE_128:
            return 2 + 16;
        default:
            return 0;
    }
}

bool is_valid( const ble_uuid_any_t& uuid )
{
    return uuid.u.type == BLE_UUID_TYPE_16 || uuid.u.type == BLE_UUID_TYPE_32 || uuid.u.type == BLE_UUID_TYPE_128;
}

// Put one service UUID in a packet's fields, as the complete list of its size
void set_uuid( ble_hs_adv_fields& fields, const ble_uuid_any_t& uuid )
{
    switch ( uuid.u.type )
    {
        case BLE_UUID_TYPE_16:
            fields.uuids16             = &uuid.u16;
            fields.num_uuids16         = 1;
            fields.uuids16_is_complete = 1;
            break;
        case BLE_UUID_TYPE_32:
            fields.uuids32             = &uuid.u32;
            fields.num_uuids32         = 1;
            fields.uuids32_is_complete = 1;
            break;
        case BLE_UUID_TYPE_128:
            fields.uuids128             = &uuid.u128;
            fields.num_uuids128         = 1;
            fields.uuids128_is_complete = 1;
            break;
        default:
            break;
    }
}
} // namespace

Core& Core::get_instance()
{
    static Core core;
    return core;
}

int Core::access( uint16_t conn_handle, uint16_t attr_handle, ble_gatt_access_ctxt* context, void* arg )
{
    Core&                      core  = get_instance();
    const CharacteristicEntry* entry = static_cast<const CharacteristicEntry*>( arg );

    // The first sight of a connection on the host task may be a read or write
    // that arrives before NimBLE's connect event: on_connect comes first
    ConnectionId connection = core.ensure_id( conn_handle );

    if ( connection == NoConnection )
        return BLE_ATT_ERR_UNLIKELY;

    switch ( context->op )
    {
        case BLE_GATT_ACCESS_OP_READ_CHR:
            return core.read( connection, *entry, *context );

        case BLE_GATT_ACCESS_OP_WRITE_CHR:
            return core.write( connection, *entry, *context );

        default:
            return BLE_ATT_ERR_UNLIKELY;
    }
}

int Core::advertising_event( ble_gap_event* event, void* arg )
{
    Core& core = get_instance();

    // The connection callback of the library's advertising. The listener
    // (listener_event()) has already handled the events the library tracks;
    // the rest go to on_gap_event, whose result is NimBLE's reply.
    switch ( event->type )
    {
        case BLE_GAP_EVENT_ADV_COMPLETE:
            // Also delivered on the stopping task when stop() preempts
            // advertising: swallowed, as no advertising callback runs then
        case BLE_GAP_EVENT_CONNECT:
        case BLE_GAP_EVENT_DISCONNECT:
        case BLE_GAP_EVENT_LINK_ESTAB:
        case BLE_GAP_EVENT_MTU:
        case BLE_GAP_EVENT_SUBSCRIBE:
            return 0;

        case BLE_GAP_EVENT_NOTIFY_TX:
            // Notifications are the library's; indications are still native
            if ( !event->notify_tx.indication )
                return 0;
            break;

        default:
            break;
    }

    if ( core.on_host_task() )
        core.ensure_id( event_handle( *event ) );

    if ( core._configuration.on_gap_event )
        return core._configuration.on_gap_event( *event );

    // As NimBLE replies for a connection without a callback
    if ( event->type == BLE_GAP_EVENT_CONN_UPDATE_REQ )
        *event->conn_update_req.self_params = *event->conn_update_req.peer_params;

    return 0;
}

uint16_t Core::event_handle( const ble_gap_event& event )
{
    switch ( event.type )
    {
        case BLE_GAP_EVENT_CONN_UPDATE:
            return event.conn_update.conn_handle;
        case BLE_GAP_EVENT_CONN_UPDATE_REQ:
        case BLE_GAP_EVENT_L2CAP_UPDATE_REQ:
            return event.conn_update_req.conn_handle;
        case BLE_GAP_EVENT_ENC_CHANGE:
            return event.enc_change.conn_handle;
        case BLE_GAP_EVENT_IDENTITY_RESOLVED:
            return event.identity_resolved.conn_handle;
        case BLE_GAP_EVENT_NOTIFY_TX:
            return event.notify_tx.conn_handle;
        case BLE_GAP_EVENT_PASSKEY_ACTION:
            return event.passkey.conn_handle;
        case BLE_GAP_EVENT_PHY_UPDATE_COMPLETE:
            return event.phy_updated.conn_handle;
        case BLE_GAP_EVENT_REPEAT_PAIRING:
            return event.repeat_pairing.conn_handle;
        case BLE_GAP_EVENT_TERM_FAILURE:
            return event.term_failure.conn_handle;
        default:
            return BLE_HS_CONN_HANDLE_NONE;
    }
}

void Core::hop_first( ble_npl_event* event )
{
    // Queued by stop() after NimBLE's start stage 1, which queues stage 2:
    // queuing the second hop now puts it after stage 2
    ::ble_npl_eventq_put( ::nimble_port_get_dflt_eventq(), &get_instance()._hop_second );
}

void Core::hop_second( ble_npl_event* event )
{
    ::xSemaphoreGive( get_instance()._hop_done );
}

void Core::host_task( void* arg )
{
    Core& core = *static_cast<Core*>( arg );

    // Returns when nimble_port_stop() has stopped the host
    ::nimble_port_run();

    ::xSemaphoreGive( core._task_done );
    ::vTaskDelete( nullptr );
}

int Core::listener_event( ble_gap_event* event, void* arg )
{
    Core& core = get_instance();

    // Every connection, however it was made, comes through here first: the
    // library's advertising callback (advertising_event()) runs after it
    switch ( event->type )
    {
        case BLE_GAP_EVENT_CONNECT:
            if ( event->connect.status == 0 )
                core.connected( event->connect.conn_handle );
            else
                core.connect_failed( event->connect.conn_handle, event->connect.status );
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            core.disconnected( event->disconnect.conn.conn_handle, event->disconnect.reason );
            break;

        case BLE_GAP_EVENT_MTU:
        {
            ConnectionId connection = core.ensure_id( event->mtu.conn_handle );

            if ( connection == NoConnection )
                break;

            {
                esp32sys::LockGuard lock( core._lock );

                if ( ConnectionEntry* entry = core.find_connection( connection ) )
                    entry->mtu = event->mtu.value;
            }

            if ( core._configuration.on_mtu_changed )
                core._configuration.on_mtu_changed( { .connection = connection, .mtu = event->mtu.value } );
        }
        break;

        case BLE_GAP_EVENT_SUBSCRIBE:
            core.subscribed( *event );
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
        {
            // Only the library's advertising: the advertiser is single, so
            // native advertising can't end while the library's is running
            std::shared_ptr<AdvertisingRecord> record;

            {
                esp32sys::LockGuard lock( core._lock );

                if ( !core._advertising_active )
                    break;

                core._advertising_active = false;
                record                   = core._advertising;
            }

            ESP_LOGI( TAG, "Gap advertising ended: %d", event->adv_complete.reason );

            if ( record->configuration.on_advertising_complete )
                record->configuration.on_advertising_complete( { .reason = event->adv_complete.reason } );

            if ( record->on_complete )
                record->on_complete();
        }
        break;

        default:
            // Link established is consumed: NimBLE sends it after every
            // connect event, failed ones included. Notification-sent events
            // arrive on the task that sent the notification.
            break;
    }

    return 0;
}

void Core::on_reset( int reason )
{
    Core& core = get_instance();

    // NimBLE has delivered a disconnect for every connection already
    core._synced             = false;
    core._advertising_active = false;

    ESP_LOGW( TAG, "Host reset: %d", reason );

    if ( core._configuration.on_reset )
        core._configuration.on_reset( { .reason = reason } );
}

void Core::on_sync()
{
    Core& core = get_instance();
    int   rc;

    if ( ( rc = ::ble_hs_util_ensure_addr( 0 ) ) != 0 )
        ESP_LOGE( TAG, "Host no address: %d", rc );

    if ( ( rc = ::ble_hs_id_infer_auto( 0, &core._own_address_type ) ) != 0 )
        ESP_LOGE( TAG, "Host address type unknown: %d", rc );

    core._synced = true;

    ESP_LOGI( TAG, "Host synced" );

    if ( core._configuration.on_sync )
        core._configuration.on_sync();
}

esp_err_t Core::validate( const Advertising& advertising, const std::string& device_name )
{
    if ( ( advertising.service_uuid && !is_valid( *advertising.service_uuid ) ) || ( advertising.scan_response_uuid && !is_valid( *advertising.scan_response_uuid ) ) )
    {
        ESP_LOGE( TAG, "Gap invalid advertising UUID" );
        return ESP_ERR_INVALID_ARG;
    }

    // Advertisement: the flags (length, type, one byte), the service UUID
    // and the manufacturer data (length, type, company id, data). Scan
    // response: the complete name (length, type, name) and its UUID.
    const size_t advertisement = 3 + ( advertising.service_uuid ? advertised_size( *advertising.service_uuid ) : 0 ) + ( advertising.manufacturer_data.empty() ? 0 : 4 + advertising.manufacturer_data.size() );
    const size_t scan_response = 2 + device_name.size() + ( advertising.scan_response_uuid ? advertised_size( *advertising.scan_response_uuid ) : 0 );

    if ( advertisement > PacketSize )
    {
        ESP_LOGE( TAG, "Gap advertisement too long: %u of %u bytes", static_cast<unsigned>( advertisement ), static_cast<unsigned>( PacketSize ) );
        return ESP_ERR_INVALID_SIZE;
    }

    if ( scan_response > PacketSize )
    {
        ESP_LOGE( TAG, "Gap scan response too long: %u of %u bytes", static_cast<unsigned>( scan_response ), static_cast<unsigned>( PacketSize ) );
        return ESP_ERR_INVALID_SIZE;
    }

    return ESP_OK;
}

esp_err_t Core::validate_configuration( const Host::Configuration& configuration )
{
    if ( configuration.device_name.empty() || configuration.device_name.size() > CONFIG_BT_NIMBLE_GAP_DEVICE_NAME_MAX_LEN )
    {
        ESP_LOGE( TAG, "Host device name must be 1 to %d characters", CONFIG_BT_NIMBLE_GAP_DEVICE_NAME_MAX_LEN );
        return ESP_ERR_INVALID_ARG;
    }

    std::vector<uint16_t> ids;

    for ( const Service& service : configuration.services )
    {
        if ( !is_valid( service.uuid ) )
        {
            ESP_LOGE( TAG, "Host invalid service UUID" );
            return ESP_ERR_INVALID_ARG;
        }

        for ( const Characteristic& characteristic : service.characteristics )
        {
            if ( !is_valid( characteristic.uuid ) )
            {
                ESP_LOGE( TAG, "Host characteristic %u: invalid UUID", characteristic.id );
                return ESP_ERR_INVALID_ARG;
            }

            if ( std::find( ids.begin(), ids.end(), characteristic.id ) != ids.end() )
            {
                ESP_LOGE( TAG, "Host characteristic id %u repeated", characteristic.id );
                return ESP_ERR_INVALID_ARG;
            }

            if ( ( characteristic.flags & ~SupportedFlags ) != 0 )
            {
                ESP_LOGE( TAG, "Host characteristic %u: unsupported flags 0x%" PRIx32, characteristic.id, static_cast<uint32_t>( characteristic.flags & ~SupportedFlags ) );
                return ESP_ERR_INVALID_ARG;
            }

            if ( ( characteristic.flags & BLE_GATT_CHR_F_READ ) != 0 && !characteristic.on_read )
            {
                ESP_LOGE( TAG, "Host characteristic %u: readable without on_read", characteristic.id );
                return ESP_ERR_INVALID_ARG;
            }

            if ( ( characteristic.flags & ( BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP ) ) != 0 && !characteristic.on_write )
            {
                ESP_LOGE( TAG, "Host characteristic %u: writable without on_write", characteristic.id );
                return ESP_ERR_INVALID_ARG;
            }

            ids.push_back( characteristic.id );
        }
    }

    return ESP_OK;
}

Core::Core()
    : _hop_done( ::xSemaphoreCreateBinary() ), _task_done( ::xSemaphoreCreateBinary() )
{
    configASSERT( _hop_done != nullptr && _task_done != nullptr );
}

void Core::build_tables()
{
    // NimBLE keeps pointers into these tables while the host runs, so each
    // vector is sized once and never grows afterwards: the characteristic
    // entries (the access callbacks' argument and the value handles), the
    // characteristic definitions with one terminator per service, and the
    // service definitions with theirs.
    size_t count = 0;

    for ( const Service& service : _configuration.services )
        count += service.characteristics.size();

    _characteristics.clear();
    _characteristics.reserve( count );
    _characteristic_definitions.clear();
    _characteristic_definitions.reserve( count + _configuration.services.size() );
    _service_definitions.clear();
    _service_definitions.reserve( _configuration.services.size() + 1 );

    for ( const Service& service : _configuration.services )
    {
        const size_t first = _characteristic_definitions.size();

        for ( const Characteristic& characteristic : service.characteristics )
        {
            _characteristics.push_back( { .definition = &characteristic, .value_handle = 0 } );

            CharacteristicEntry& entry      = _characteristics.back();
            ble_gatt_chr_def     definition = {};

            definition.uuid       = &characteristic.uuid.u;
            definition.access_cb  = access;
            definition.arg        = &entry;
            definition.flags      = characteristic.flags;
            definition.val_handle = &entry.value_handle;

            _characteristic_definitions.push_back( definition );
        }

        _characteristic_definitions.push_back( {} );

        ble_gatt_svc_def definition = {};

        definition.type            = BLE_GATT_SVC_TYPE_PRIMARY;
        definition.uuid            = &service.uuid.u;
        definition.characteristics = &_characteristic_definitions[first];

        _service_definitions.push_back( definition );
    }

    _service_definitions.push_back( {} );
}

std::shared_ptr<Core::AdvertisingRecord> Core::claim_advertising( const ble_gap_conn_desc* description )
{
    // A peripheral connection that appears while the library advertises was
    // made by that advertising: the controller has one advertiser, so native
    // advertising can't be running too. Advertising ends with the connection.
    esp32sys::LockGuard lock( _lock );

    if ( !_advertising_active )
        return {};

    if ( description != nullptr && description->role != BLE_GAP_ROLE_SLAVE )
        return {};

    _advertising_active = false;

    return _advertising;
}

void Core::clear()
{
    {
        esp32sys::LockGuard lock( _lock );

        _advertising.reset();
        _closing.clear();
        _connections.clear();
        _device_name.clear();
    }

    _advertising_active = false;
    _configuration      = {};
    _host_task          = nullptr;
    _peripheral         = false;
    _started            = false;
    _stopping           = false;
    _synced             = false;
    _teardown           = {};

    _characteristics.clear();
    _characteristic_definitions.clear();
    _service_definitions.clear();
}

void Core::connect_failed( uint16_t handle, int status )
{
    // Two forms (docs/DESIGN.md, *Connections*):
    // - the link was lost during the version or feature exchange: NimBLE
    //   reports BLE_HS_EAGAIN while deleting the connection, and no
    //   disconnect follows;
    // - the feature exchange failed: NimBLE reports the raw HCI status, the
    //   link is still up and a disconnect follows once it is terminated.
    // A raw status of 1 (unknown HCI command) can't come from a feature
    // exchange, so BLE_HS_EAGAIN identifies the first form.
    ble_gap_conn_desc description;
    const bool        live      = ::ble_gap_conn_find( handle, &description ) == 0;
    const bool        link_gone = status == BLE_HS_EAGAIN || !live;
    const int         reason    = ( status == BLE_HS_EAGAIN || status >= BLE_HS_ERR_HCI_BASE ) ? status : BLE_HS_ERR_HCI_BASE + status;

    std::shared_ptr<AdvertisingRecord> record;
    bool                               has_entry = false;

    {
        esp32sys::LockGuard lock( _lock );

        if ( ConnectionEntry* entry = find_connection_by_handle( handle ) )
        {
            has_entry = true;
            record    = entry->advertising;
        }
    }

    // A connection seen for the first time here still ends the advertising
    // that made it
    if ( !has_entry )
    {
        record = claim_advertising( live ? &description : nullptr );

        if ( record && record->on_attached )
            record->on_attached();
    }

    ESP_LOGW( TAG, "Host connection failed (handle %u): %d", handle, reason );

    std::optional<ConnectionEntry> entry;

    {
        esp32sys::LockGuard lock( _lock );

        std::erase_if( _closing, [handle]( const ClosingEntry& closing )
                       {
                           return closing.handle == handle;
                       } );

        if ( link_gone )
        {
            if ( ConnectionEntry* found = find_connection_by_handle( handle ) )
            {
                entry = std::move( *found );
                std::erase_if( _connections, [handle]( const ConnectionEntry& connection )
                               {
                                   return connection.handle == handle;
                               } );
            }
        }

        _closing.push_back( { .advertising = record, .handle = handle, .pending = !link_gone, .reason = reason } );
    }

    if ( !link_gone )
    {
        // Reported when the disconnect arrives
        int rc = ::ble_gap_terminate( handle, BLE_ERR_REM_USER_CONN_TERM );

        if ( rc != 0 )
            ESP_LOGW( TAG, "Host can't terminate failed connection %u: %d", handle, rc );

        return;
    }

    if ( entry )
    {
        if ( _configuration.on_disconnect )
            _configuration.on_disconnect( { .connection = entry->id, .reason = reason } );
    }
    else if ( record && record->configuration.on_connection_failed )
    {
        record->configuration.on_connection_failed( { .reason = reason } );
    }

    if ( record && record->on_ended )
        record->on_ended();
}

void Core::connected( uint16_t handle )
{
    std::optional<ConnectionEntry> stale;

    {
        esp32sys::LockGuard lock( _lock );

        // NimBLE reuses a handle only after deleting the old connection
        std::erase_if( _closing, [handle]( const ClosingEntry& closing )
                       {
                           return closing.handle == handle;
                       } );

        // An id made by an earlier event for this connection (MTU, subscribe,
        // a read) is kept; one whose connect event has already arrived
        // belongs to a connection whose disconnect was missed
        ConnectionEntry* entry = find_connection_by_handle( handle );

        if ( entry != nullptr && entry->connect_seen )
        {
            stale = std::move( *entry );
            std::erase_if( _connections, [handle]( const ConnectionEntry& connection )
                           {
                               return connection.handle == handle;
                           } );
        }
    }

    if ( stale )
    {
        ESP_LOGW( TAG, "Host connection %" PRIu32 ": disconnect missed", stale->id );

        if ( _configuration.on_disconnect )
            _configuration.on_disconnect( { .connection = stale->id, .reason = BLE_HS_ENOTCONN } );

        if ( stale->advertising && stale->advertising->on_ended )
            stale->advertising->on_ended();
    }

    ensure_id( handle );

    esp32sys::LockGuard lock( _lock );

    if ( ConnectionEntry* entry = find_connection_by_handle( handle ) )
        entry->connect_seen = true;
}

ConnectionId Core::connection_id( uint16_t handle )
{
    if ( on_host_task() )
        return ensure_id( handle );

    esp32sys::LockGuard lock( _lock );

    ConnectionEntry* entry = find_connection_by_handle( handle );

    return entry != nullptr ? entry->id : NoConnection;
}

std::vector<ConnectionId> Core::connections()
{
    std::vector<ConnectionId> ids;

    esp32sys::LockGuard lock( _lock );

    for ( const ConnectionEntry& entry : _connections )
        ids.push_back( entry.id );

    return ids;
}

void Core::disconnected( uint16_t handle, int reason )
{
    std::optional<ConnectionEntry> entry;
    std::optional<ClosingEntry>    closing;

    {
        esp32sys::LockGuard lock( _lock );

        if ( ConnectionEntry* found = find_connection_by_handle( handle ) )
        {
            entry = std::move( *found );
            std::erase_if( _connections, [handle]( const ConnectionEntry& connection )
                           {
                               return connection.handle == handle;
                           } );
        }

        auto found = std::find_if( _closing.begin(), _closing.end(), [handle]( const ClosingEntry& closing )
                                   {
                                       return closing.handle == handle && closing.pending;
                                   } );

        if ( found != _closing.end() )
        {
            closing = std::move( *found );
            _closing.erase( found );
        }
    }

    // A failed connection is reported with the failure's reason, not the
    // termination's
    if ( closing )
        reason = closing->reason;

    std::shared_ptr<AdvertisingRecord> record = ( entry && entry->advertising ) ? entry->advertising : ( closing ? closing->advertising : nullptr );

    if ( entry )
    {
        ESP_LOGI( TAG, "Host connection %" PRIu32 " ended: %d", entry->id, reason );

        if ( _configuration.on_disconnect )
            _configuration.on_disconnect( { .connection = entry->id, .reason = reason } );
    }
    else if ( closing )
    {
        if ( record && record->configuration.on_connection_failed )
            record->configuration.on_connection_failed( { .reason = reason } );
    }
    else
    {
        return;
    }

    if ( record && record->on_ended )
        record->on_ended();
}

ConnectionId Core::ensure_id( uint16_t handle )
{
    // Host task only: connections are created and ended there
    if ( handle == BLE_HS_CONN_HANDLE_NONE )
        return NoConnection;

    {
        esp32sys::LockGuard lock( _lock );

        if ( ConnectionEntry* entry = find_connection_by_handle( handle ) )
            return entry->id;

        if ( is_closing( handle ) )
            return NoConnection;
    }

    ble_gap_conn_desc description;

    if ( ::ble_gap_conn_find( handle, &description ) != 0 )
        return NoConnection;

    std::shared_ptr<AdvertisingRecord> record = claim_advertising( &description );
    ConnectionId                       id;

    {
        esp32sys::LockGuard lock( _lock );

        id = _next_id++;
        _connections.push_back( { .advertising = record, .connect_seen = false, .handle = handle, .id = id, .mtu = DefaultMtu, .reads = {}, .subscriptions = {} } );
    }

    ESP_LOGI( TAG, "Host connection %" PRIu32 " (handle %u)", id, handle );

    if ( _configuration.on_connect )
        _configuration.on_connect( { .connection = id } );

    if ( record && record->on_attached )
        record->on_attached();

    return id;
}

const Core::CharacteristicEntry* Core::find_characteristic( uint16_t id ) const
{
    for ( const CharacteristicEntry& entry : _characteristics )
    {
        if ( entry.definition->id == id )
            return &entry;
    }

    return nullptr;
}

const Core::CharacteristicEntry* Core::find_characteristic_by_handle( uint16_t value_handle ) const
{
    for ( const CharacteristicEntry& entry : _characteristics )
    {
        if ( entry.value_handle == value_handle )
            return &entry;
    }

    return nullptr;
}

Core::ConnectionEntry* Core::find_connection( ConnectionId id )
{
    for ( ConnectionEntry& entry : _connections )
    {
        if ( entry.id == id )
            return &entry;
    }

    return nullptr;
}

Core::ConnectionEntry* Core::find_connection_by_handle( uint16_t handle )
{
    for ( ConnectionEntry& entry : _connections )
    {
        if ( entry.handle == handle )
            return &entry;
    }

    return nullptr;
}

bool Core::is_advertising() const
{
    return _advertising_active;
}

bool Core::is_closing( uint16_t handle ) const
{
    return std::any_of( _closing.begin(), _closing.end(), [handle]( const ClosingEntry& closing )
                        {
                            return closing.handle == handle;
                        } );
}

bool Core::is_started() const
{
    return _started;
}

bool Core::is_subscribed( ConnectionId connection, uint16_t characteristic )
{
    esp32sys::LockGuard lock( _lock );

    for ( const ConnectionEntry& entry : _connections )
    {
        if ( connection != NoConnection && entry.id != connection )
            continue;

        for ( const SubscriptionEntry& subscription : entry.subscriptions )
        {
            if ( subscription.characteristic == characteristic && subscription.notify )
                return true;
        }
    }

    return false;
}

bool Core::is_synced() const
{
    return _synced;
}

uint16_t Core::mtu( ConnectionId connection )
{
    esp32sys::LockGuard lock( _lock );

    ConnectionEntry* entry = find_connection( connection );

    return entry != nullptr ? entry->mtu : 0;
}

uint16_t Core::native_handle( ConnectionId connection )
{
    esp32sys::LockGuard lock( _lock );

    ConnectionEntry* entry = find_connection( connection );

    return entry != nullptr ? entry->handle : BLE_HS_CONN_HANDLE_NONE;
}

esp_err_t Core::notify( ConnectionId connection, uint16_t characteristic, std::span<const uint8_t> data )
{
    InFlight in_flight( *this );

    if ( !_started || _stopping )
        return ESP_ERR_INVALID_STATE;

    // The tables don't change while the host is started
    const CharacteristicEntry* entry = find_characteristic( characteristic );

    if ( entry == nullptr )
        return ESP_ERR_NOT_FOUND;

    struct Target
    {
        uint16_t handle;
        uint16_t mtu;
    };

    std::array<Target, CONFIG_BT_NIMBLE_MAX_CONNECTIONS> targets;
    size_t                                               count = 0;

    {
        esp32sys::LockGuard lock( _lock );

        for ( const ConnectionEntry& candidate : _connections )
        {
            if ( connection != NoConnection && candidate.id != connection )
                continue;

            bool subscribed = std::any_of( candidate.subscriptions.begin(), candidate.subscriptions.end(), [characteristic]( const SubscriptionEntry& subscription )
                                           {
                                               return subscription.characteristic == characteristic && subscription.notify;
                                           } );

            if ( connection != NoConnection && !subscribed )
                return ESP_ERR_INVALID_STATE;

            if ( subscribed && count < targets.size() )
                targets[count++] = { .handle = candidate.handle, .mtu = candidate.mtu };

            if ( connection != NoConnection )
                break;
        }
    }

    if ( count == 0 )
        return connection != NoConnection ? ESP_ERR_NOT_FOUND : ESP_ERR_INVALID_STATE;

    // Every subscriber is tried; the first failure is returned, so a failure
    // for one connection is never reported as success
    esp_err_t result = ESP_OK;

    for ( size_t index = 0; index < count; index++ )
    {
        esp_err_t error = send( targets[index].handle, targets[index].mtu, entry->value_handle, data );

        if ( error != ESP_OK && result == ESP_OK )
            result = error;
    }

    return result;
}

bool Core::on_host_task() const
{
    return _host_task != nullptr && ::xTaskGetCurrentTaskHandle() == _host_task;
}

int Core::read( ConnectionId connection, const CharacteristicEntry& entry, ble_gatt_access_ctxt& context )
{
    const Characteristic& characteristic = *entry.definition;

    if ( !characteristic.on_read )
        return BLE_ATT_ERR_READ_NOT_PERMITTED;

    // NimBLE calls this once per Read or Read Blob request and strips the
    // offset itself, so the whole value is always appended. A value read in
    // several requests is served from a copy taken at offset 0, so the
    // central can't receive parts of two values.
    if ( context.offset > 0 )
    {
        std::optional<std::vector<uint8_t>> copy;

        {
            esp32sys::LockGuard lock( _lock );

            if ( ConnectionEntry* found = find_connection( connection ) )
            {
                for ( const ReadCopy& read : found->reads )
                {
                    if ( read.characteristic == characteristic.id )
                        copy = read.value;
                }
            }
        }

        if ( copy )
            return ::os_mbuf_append( context.om, copy->data(), copy->size() ) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    _read_response = ReadResponse();

    AttStatus status = characteristic.on_read( { .characteristic = characteristic.id, .connection = connection }, _read_response );

    if ( status != AttStatus::Ok )
        return static_cast<int>( status );

    std::span<const uint8_t> value = _read_response.data();

    if ( context.offset == 0 )
    {
        esp32sys::LockGuard lock( _lock );

        if ( ConnectionEntry* found = find_connection( connection ) )
        {
            std::erase_if( found->reads, [&characteristic]( const ReadCopy& read )
                           {
                               return read.characteristic == characteristic.id;
                           } );

            // A Read Response carries at most MTU - 1 bytes; at that length
            // the central asks for the rest, even when it is empty
            if ( value.size() + 1 >= found->mtu )
                found->reads.push_back( { .characteristic = characteristic.id, .value = std::vector<uint8_t>( value.begin(), value.end() ) } );
        }
    }

    return ::os_mbuf_append( context.om, value.data(), value.size() ) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

esp_err_t Core::send( uint16_t handle, uint16_t mtu, uint16_t value_handle, std::span<const uint8_t> data )
{
    // A notification carries at most MTU - 3 bytes: refused rather than truncated
    if ( data.size() + 3 > mtu )
        return ESP_ERR_INVALID_SIZE;

    os_mbuf* buffer = ::ble_hs_mbuf_from_flat( data.data(), static_cast<uint16_t>( data.size() ) );

    if ( buffer == nullptr )
        return ESP_ERR_NO_MEM;

    // Consumes the buffer whatever it returns
    int rc = ::ble_gatts_notify_custom( handle, value_handle, buffer );

    switch ( rc )
    {
        case 0:
            return ESP_OK;

        case BLE_HS_ENOTCONN:
            return ESP_ERR_NOT_FOUND;

        case BLE_HS_ENOMEM:
            return ESP_ERR_NO_MEM;

        default:
            ESP_LOGW( TAG, "GattServer notify failed: %d", rc );
            return ESP_FAIL;
    }
}

esp_err_t Core::start( const Host::Configuration& configuration, Owner owner, std::function<void()> teardown )
{
    // Everything is checked before NimBLE is touched
    esp_err_t error = validate_configuration( configuration );

    if ( error != ESP_OK )
        return error;

    esp32sys::LockGuard lifecycle( _lifecycle );

    if ( _started || _peripheral )
    {
        ESP_LOGE( TAG, "Host already started" );
        return ESP_ERR_INVALID_STATE;
    }

    _configuration = configuration;
    _teardown      = std::move( teardown );

    {
        esp32sys::LockGuard lock( _lock );

        _device_name = _configuration.device_name;
    }

    build_tables();

    if ( ( error = ::nimble_port_init() ) != ESP_OK )
    {
        ESP_LOGE( TAG, "Host nimble_port_init failed: %s", ::esp_err_to_name( error ) );
        clear();
        return error;
    }

    // The database: the standard GAP and GATT services, the library's, then
    // the native tables, in the same order on every start so handles don't
    // move. NimBLE asserts if the standard services can't be registered.
    int rc;

    if ( ( rc = ::ble_gatts_reset() ) != 0 )
    {
        ESP_LOGE( TAG, "Host ble_gatts_reset failed: %d", rc );
        undo_start();
        return ESP_FAIL;
    }

    ::ble_svc_gap_init();
    ::ble_svc_gatt_init();

    if ( ( rc = ::ble_svc_gap_device_name_set( _configuration.device_name.c_str() ) ) != 0 )
    {
        ESP_LOGE( TAG, "Host can't set the device name: %d", rc );
        undo_start();
        return ESP_FAIL;
    }

    std::vector<const ble_gatt_svc_def*> tables;

    if ( !_configuration.services.empty() )
        tables.push_back( _service_definitions.data() );

    for ( const ble_gatt_svc_def* table : _configuration.native_services )
    {
        if ( table != nullptr )
            tables.push_back( table );
    }

    for ( const ble_gatt_svc_def* table : tables )
    {
        if ( ( rc = ::ble_gatts_count_cfg( table ) ) != 0 || ( rc = ::ble_gatts_add_svcs( table ) ) != 0 )
        {
            ESP_LOGE( TAG, "Host can't register services: %d", rc );
            undo_start();
            return ESP_FAIL;
        }
    }

    // The only fields of ble_hs_cfg the library sets
    ::ble_hs_cfg.sync_cb  = on_sync;
    ::ble_hs_cfg.reset_cb = on_reset;

    // Port initialisation clears the listeners, so this follows it
    if ( ( rc = ::ble_gap_event_listener_register( &_listener, listener_event, nullptr ) ) != 0 )
    {
        ESP_LOGE( TAG, "Host can't register its GAP listener: %d", rc );
        undo_start();
        return ESP_FAIL;
    }

    if ( _configuration.on_configure && ( error = _configuration.on_configure() ) != ESP_OK )
    {
        ESP_LOGE( TAG, "Host on_configure failed: %s", ::esp_err_to_name( error ) );
        undo_start();
        return error;
    }

    // Set before the task runs, so callbacks on it see the host started
    _peripheral = owner == Owner::Peripheral;
    _started    = true;

    ::xSemaphoreTake( _task_done, 0 );

    // NimBLE's own nimble_port_freertos_init() ignores a failure to create
    // the task, which would leave the host never syncing
    UBaseType_t priority = _configuration.host_task_priority != 0 ? _configuration.host_task_priority : configMAX_PRIORITIES - 4;

    if ( ::xTaskCreatePinnedToCore( host_task, "nimble_host", NIMBLE_HS_STACK_SIZE, this, priority, &_host_task, NIMBLE_CORE ) != pdPASS )
    {
        ESP_LOGE( TAG, "Host can't create the host task" );
        undo_start();
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI( TAG, "Host started" );

    return ESP_OK;
}

esp_err_t Core::start_advertising( std::shared_ptr<AdvertisingRecord> record, Owner owner, int& nimble_result )
{
    nimble_result = 0;

    std::string name;

    {
        esp32sys::LockGuard lock( _lock );

        name = _device_name;
    }

    // A bad configuration is reported before the state
    const Advertising& advertising = record->configuration.advertising;
    esp_err_t          error       = validate( advertising, name );

    if ( error != ESP_OK )
        return error;

    InFlight in_flight( *this );

    if ( !_started || _stopping || !_synced )
        return ESP_ERR_INVALID_STATE;

    if ( _peripheral && owner != Owner::Peripheral )
        return ESP_ERR_INVALID_STATE;

    // The fields NimBLE keeps pointers to live in the record, which the core
    // keeps until the next advertising or stop()
    record->name = name;
    record->manufacturer.clear();

    if ( !advertising.manufacturer_data.empty() )
    {
        // The company id first, little-endian, then the data
        record->manufacturer.push_back( static_cast<uint8_t>( advertising.company_id & 0xFF ) );
        record->manufacturer.push_back( static_cast<uint8_t>( advertising.company_id >> 8 ) );
        record->manufacturer.insert( record->manufacturer.end(), advertising.manufacturer_data.begin(), advertising.manufacturer_data.end() );
    }

    if ( advertising.service_uuid )
        record->service_uuid = *advertising.service_uuid;

    if ( advertising.scan_response_uuid )
        record->scan_response_uuid = *advertising.scan_response_uuid;

    // The previous record stays alive until NimBLE no longer points into it
    std::shared_ptr<AdvertisingRecord> previous;

    {
        esp32sys::LockGuard lock( _lock );

        if ( _advertising_active )
            return ESP_ERR_INVALID_STATE;

        previous            = _advertising;
        _advertising        = record;
        _advertising_active = true;
    }

    // Advertisement: general discoverable, LE only; the service UUID, which
    // service-filtered scans match; the manufacturer data
    ble_hs_adv_fields fields = {};

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    if ( advertising.service_uuid )
        set_uuid( fields, record->service_uuid );

    if ( !record->manufacturer.empty() )
    {
        fields.mfg_data     = record->manufacturer.data();
        fields.mfg_data_len = static_cast<uint8_t>( record->manufacturer.size() );
    }

    int rc;

    if ( ( rc = ::ble_gap_adv_set_fields( &fields ) ) == 0 )
    {
        // Scan response: the complete name and the second UUID
        ble_hs_adv_fields response = {};

        response.name             = reinterpret_cast<const uint8_t*>( record->name.data() );
        response.name_len         = static_cast<uint8_t>( record->name.size() );
        response.name_is_complete = 1;

        if ( advertising.scan_response_uuid )
            set_uuid( response, record->scan_response_uuid );

        if ( ( rc = ::ble_gap_adv_rsp_set_fields( &response ) ) == 0 )
        {
            // Undirected connectable and general discoverable until a
            // connection or stop_advertising(); NimBLE's defaults for the
            // interval, channels and filter
            ble_gap_adv_params parameters = {};

            parameters.conn_mode = BLE_GAP_CONN_MODE_UND;
            parameters.disc_mode = BLE_GAP_DISC_MODE_GEN;

            rc = ::ble_gap_adv_start( _own_address_type, nullptr, BLE_HS_FOREVER, &parameters, advertising_event, nullptr );
        }
    }

    if ( rc != 0 )
    {
        _advertising_active = false;
        nimble_result       = rc;

        ESP_LOGE( TAG, "Gap can't start advertising: %d", rc );

        return rc == BLE_HS_EALREADY || rc == BLE_HS_EBUSY ? ESP_ERR_INVALID_STATE : ESP_FAIL;
    }

    ESP_LOGI( TAG, "Gap advertising" );

    return ESP_OK;
}

esp_err_t Core::stop( Owner owner )
{
    // A callback on the host task would wait for itself
    if ( on_host_task() )
    {
        ESP_LOGE( TAG, "Host stop() called on the host task" );
        return ESP_ERR_INVALID_STATE;
    }

    esp32sys::LockGuard lifecycle( _lifecycle );

    if ( !_started || ( _peripheral && owner != Owner::Peripheral ) )
        return ESP_ERR_INVALID_STATE;

    // NimBLE refuses to stop a host that hasn't started (and would then start
    // it anyway), and its enabled state is set before the start finishes. Two
    // events queued after the start event run after start stage 2.
    ::xSemaphoreTake( _hop_done, 0 );
    ::ble_npl_event_init( &_hop_first, hop_first, nullptr );
    ::ble_npl_event_init( &_hop_second, hop_second, nullptr );
    ::ble_npl_eventq_put( ::nimble_port_get_dflt_eventq(), &_hop_first );
    ::xSemaphoreTake( _hop_done, portMAX_DELAY );
    // A macro in NimBLE's FreeRTOS port, so not ::-qualified
    ble_npl_event_deinit( &_hop_first );
    ble_npl_event_deinit( &_hop_second );

    // From now on public calls that would reach NimBLE are refused; wait for
    // those already in progress
    _stopping = true;

    while ( _in_flight != 0 )
        ::vTaskDelay( 1 ); // the shortest sleep: these calls return quickly

    // Ends advertising and every connection; the disconnects arrive on the
    // host task, through the listener
    int rc = ::nimble_port_stop();

    if ( rc != 0 )
    {
        ESP_LOGE( TAG, "Host nimble_port_stop failed: %d", rc );
        _stopping = false;
        return ESP_FAIL;
    }

    ::xSemaphoreTake( _task_done, portMAX_DELAY );

    // NimBLE's stop timed out before these disconnected
    std::vector<ConnectionEntry> remaining;

    {
        esp32sys::LockGuard lock( _lock );

        remaining.swap( _connections );
    }

    for ( const ConnectionEntry& entry : remaining )
    {
        if ( _configuration.on_disconnect )
            _configuration.on_disconnect( { .connection = entry.id, .reason = BLE_HS_ETIMEOUT } );
    }

    undo_start();

    ESP_LOGI( TAG, "Host stopped" );

    return ESP_OK;
}

esp_err_t Core::stop_advertising( Owner owner )
{
    InFlight in_flight( *this );

    if ( !_started || _stopping || !_synced )
        return ESP_ERR_INVALID_STATE;

    if ( _peripheral && owner != Owner::Peripheral )
        return ESP_ERR_INVALID_STATE;

    if ( !_advertising_active )
        return ESP_ERR_INVALID_STATE;

    int rc = ::ble_gap_adv_stop();

    if ( rc == 0 || rc == BLE_HS_EALREADY )
        _advertising_active = false;

    if ( rc == 0 )
        return ESP_OK;

    if ( rc == BLE_HS_EALREADY )
        return ESP_ERR_INVALID_STATE;

    ESP_LOGE( TAG, "Gap can't stop advertising: %d", rc );

    return ESP_FAIL;
}

void Core::subscribed( const ble_gap_event& event )
{
    const auto&                subscribe = event.subscribe;
    const CharacteristicEntry* entry     = find_characteristic_by_handle( subscribe.attr_handle );

    // A subscription ending with its connection: on_disconnect reports it
    if ( subscribe.reason == BLE_GAP_SUBSCRIBE_REASON_TERM )
    {
        if ( entry == nullptr )
            return;

        esp32sys::LockGuard lock( _lock );

        if ( ConnectionEntry* connection = find_connection_by_handle( subscribe.conn_handle ) )
            std::erase_if( connection->subscriptions, [entry]( const SubscriptionEntry& subscription )
                           {
                               return subscription.characteristic == entry->definition->id;
                           } );

        return;
    }

    ConnectionId connection = ensure_id( subscribe.conn_handle );

    // A native characteristic's subscription is its own business
    if ( connection == NoConnection || entry == nullptr )
        return;

    const uint16_t id       = entry->definition->id;
    const bool     indicate = subscribe.cur_indicate != 0;
    const bool     notify   = subscribe.cur_notify != 0;

    {
        esp32sys::LockGuard lock( _lock );

        ConnectionEntry* found = find_connection( connection );

        if ( found == nullptr )
            return;

        std::erase_if( found->subscriptions, [id]( const SubscriptionEntry& subscription )
                       {
                           return subscription.characteristic == id;
                       } );

        if ( indicate || notify )
            found->subscriptions.push_back( { .characteristic = id, .indicate = indicate, .notify = notify } );
    }

    ESP_LOGI( TAG, "GattServer connection %" PRIu32 " characteristic %u: notify %d", connection, id, notify ? 1 : 0 );

    if ( entry->definition->on_subscribe )
        entry->definition->on_subscribe( { .characteristic = id, .connection = connection, .indicate = indicate, .notify = notify } );
}

void Core::undo_start()
{
    if ( _teardown )
        _teardown();

    esp_err_t error = ::nimble_port_deinit();

    if ( error != ESP_OK )
        ESP_LOGE( TAG, "Host nimble_port_deinit failed: %s", ::esp_err_to_name( error ) );

    clear();
}

int Core::write( ConnectionId connection, const CharacteristicEntry& entry, ble_gatt_access_ctxt& context )
{
    const Characteristic& characteristic = *entry.definition;

    if ( !characteristic.on_write )
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;

    // One contiguous span, flattened from NimBLE's buffer chain
    const uint16_t length = OS_MBUF_PKTLEN( context.om );

    if ( length > MaxValueSize )
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;

    uint16_t copied = 0;

    if ( ::ble_hs_mbuf_to_flat( context.om, _write_buffer.data(), static_cast<uint16_t>( _write_buffer.size() ), &copied ) != 0 )
        return BLE_ATT_ERR_UNLIKELY;

    AttStatus status = characteristic.on_write( { .characteristic = characteristic.id, .connection = connection, .data = std::span<const uint8_t>( _write_buffer.data(), copied ) } );

    return static_cast<int>( status );
}

Core::InFlight::InFlight( Core& core )
    : _core( core )
{
    _core._in_flight++;
}

Core::InFlight::~InFlight()
{
    _core._in_flight--;
}

} // namespace esp32ble
