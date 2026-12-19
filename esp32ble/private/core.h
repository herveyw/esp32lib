/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_err.h"

#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "nimble/nimble_npl.h"

#include "esp32ble/gap.h"
#include "esp32ble/host.h"
#include "esp32ble/types.h"
#include "esp32sys/mutex.h"

namespace esp32ble
{
/**
 * @brief Who calls the core: an application through Host and Gap, or
 * Peripheral, which owns the host and advertising while it is started.
 */
enum class Owner
{
    Application, ///< Host, Gap and GattServer
    Peripheral,  ///< Peripheral, allowed past the check that refuses the application while it is started
};

/**
 * @brief The state behind Host, Gap and GattServer: NimBLE's lifecycle, the
 * GATT tables, the connections and the advertising.
 *
 * State read by other tasks is guarded by _lock, held only for short
 * sections: never while a callback runs or NimBLE is called. Everything
 * else is used on the host task, or only while the host isn't running.
 */
class Core
{
  public:
    /**
     * @brief One advertising: its configuration and the encoded fields
     * NimBLE keeps pointers to. Shared with the connection it creates, so
     * starting another advertising from a callback doesn't destroy it.
     */
    struct AdvertisingRecord
    {
        /** @brief What is advertised, and the application's callbacks. */
        Gap::AdvertisingConfiguration configuration = {};

        /** @brief The manufacturer data as sent: the company id, then the data. */
        std::vector<uint8_t> manufacturer = {};

        /** @brief The device name, for the scan response. */
        std::string name = {};

        /** @brief For Peripheral: a connection was made from this advertising (host task). */
        std::function<void()> on_attached = {};

        /** @brief For Peripheral: the advertising ended without a connection (host task). */
        std::function<void()> on_complete = {};

        /** @brief For Peripheral: a connection made from it ended or failed (host task). */
        std::function<void()> on_ended = {};

        /** @brief The scan response's service UUID, by type. */
        ble_uuid_any_t scan_response_uuid = {};

        /** @brief The advertisement's service UUID, by type. */
        ble_uuid_any_t service_uuid = {};
    };

    /**
     * @brief The one core.
     * @return The singleton.
     */
    static Core& get_instance();

    /**
     * @brief Check advertising against the 31-byte packets.
     * @param[in] advertising What would be advertised.
     * @param[in] device_name The name in the scan response.
     * @return As Gap::validate().
     */
    static esp_err_t validate( const Advertising& advertising, const std::string& device_name );

    Core( const Core& )            = delete;
    Core& operator=( const Core& ) = delete;

    /**
     * @brief As Gap::connection_id().
     * @param[in] handle NimBLE's connection handle.
     * @return The id, or NoConnection.
     */
    ConnectionId connection_id( uint16_t handle );

    /**
     * @brief As Gap::connections().
     * @return The open connections, oldest first.
     */
    std::vector<ConnectionId> connections();

    /**
     * @brief Whether the library's advertising is running.
     * @return true while advertising.
     */
    bool is_advertising() const;

    /**
     * @brief Whether the host is started.
     * @return true from a successful start() until stop() returns.
     */
    bool is_started() const;

    /**
     * @brief Whether a connection, or any, is subscribed to notifications.
     * @param[in] connection The connection; NoConnection: any.
     * @param[in] characteristic The characteristic's id.
     * @return true if subscribed.
     */
    bool is_subscribed( ConnectionId connection, uint16_t characteristic );

    /**
     * @brief Whether the host is synced.
     * @return true between sync and a reset or stop().
     */
    bool is_synced() const;

    /**
     * @brief A connection's MTU.
     * @param[in] connection The connection.
     * @return The MTU; 0 if unknown.
     */
    uint16_t mtu( ConnectionId connection );

    /**
     * @brief A connection's NimBLE handle.
     * @param[in] connection The connection.
     * @return The handle; BLE_HS_CONN_HANDLE_NONE if unknown.
     */
    uint16_t native_handle( ConnectionId connection );

    /**
     * @brief Send a notification to one connection or to every subscriber.
     * @param[in] connection The connection; NoConnection: every subscriber.
     * @param[in] characteristic The characteristic's id.
     * @param[in] data The value.
     * @return As GattServer::notify().
     */
    esp_err_t notify( ConnectionId connection, uint16_t characteristic, std::span<const uint8_t> data );

    /**
     * @brief Start the host.
     * @param[in] configuration Copied.
     * @param[in] owner Who is starting it.
     * @param[in] teardown Called by stop(), or by a failed start() once
     * on_configure has run, after the host task has ended and before NimBLE
     * is deinitialised. May be empty.
     * @return As Host::start().
     */
    esp_err_t start( const Host::Configuration& configuration, Owner owner, std::function<void()> teardown );

    /**
     * @brief Start advertising.
     * @param[in] record The advertising; kept by the core.
     * @param[in] owner Who is advertising.
     * @param[out] nimble_result NimBLE's code if NimBLE refused, otherwise 0.
     * @return As Gap::start_advertising().
     */
    esp_err_t start_advertising( std::shared_ptr<AdvertisingRecord> record, Owner owner, int& nimble_result );

    /**
     * @brief Stop the host.
     * @param[in] owner Who is stopping it.
     * @return As Host::stop().
     */
    esp_err_t stop( Owner owner );

    /**
     * @brief Stop advertising.
     * @param[in] owner Who is stopping it.
     * @return As Gap::stop_advertising().
     */
    esp_err_t stop_advertising( Owner owner );

  private:
    /** @brief A library characteristic: its definition and NimBLE's value handle. */
    struct CharacteristicEntry
    {
        const Characteristic* definition   = nullptr;
        uint16_t              value_handle = 0;
    };

    /** @brief A handle whose connection failed: it gets no id until it is reused. */
    struct ClosingEntry
    {
        std::shared_ptr<AdvertisingRecord> advertising = {};
        uint16_t                           handle      = 0;
        bool                               pending     = false; // a disconnect follows, then the failure is reported
        int                                reason      = 0;
    };

    /** @brief A value kept for a long read, so Read Blob requests see one value. */
    struct ReadCopy
    {
        uint16_t             characteristic = 0;
        std::vector<uint8_t> value          = {};
    };

    /** @brief A connection's subscription to a library characteristic. */
    struct SubscriptionEntry
    {
        uint16_t characteristic = 0;
        bool     indicate       = false;
        bool     notify         = false;
    };

    /** @brief A connection with an id. Declared after ReadCopy and SubscriptionEntry, which it holds. */
    struct ConnectionEntry
    {
        std::shared_ptr<AdvertisingRecord> advertising   = {};
        bool                               connect_seen  = false; // its successful connect event has arrived
        uint16_t                           handle        = 0;
        ConnectionId                       id            = NoConnection;
        uint16_t                           mtu           = 0;
        std::vector<ReadCopy>              reads         = {};
        std::vector<SubscriptionEntry>     subscriptions = {};
    };

    /** @brief Counts a public call that reaches NimBLE, so stop() can wait for it. */
    class InFlight
    {
      public:
        /**
         * @brief Count the call.
         * @param[in] core The core.
         */
        explicit InFlight( Core& core );

        /** @brief Uncount it. */
        ~InFlight();

        InFlight( const InFlight& )            = delete;
        InFlight& operator=( const InFlight& ) = delete;

      private:
        Core& _core;
    };

    std::shared_ptr<AdvertisingRecord> _advertising                = {};
    std::atomic<bool>                  _advertising_active         = false;
    std::vector<ble_gatt_chr_def>      _characteristic_definitions = {};
    std::vector<CharacteristicEntry>   _characteristics            = {};
    std::vector<ClosingEntry>          _closing                    = {};
    Host::Configuration                _configuration              = {};
    std::vector<ConnectionEntry>       _connections                = {};
    std::string                        _device_name                = {}; // guarded by _lock, for start_advertising() from any task
    ble_npl_event                      _hop_first                  = {};
    ble_npl_event                      _hop_second                 = {};
    SemaphoreHandle_t                  _hop_done                   = nullptr;
    TaskHandle_t                       _host_task                  = nullptr;
    std::atomic<int>                   _in_flight                  = 0;
    esp32sys::Mutex                    _lifecycle                  = {};
    ble_gap_event_listener             _listener                   = {};
    mutable esp32sys::Mutex            _lock                       = {};
    ConnectionId                       _next_id                    = 1;
    uint8_t                            _own_address_type           = 0;
    std::atomic<bool>                  _peripheral                 = false;
    ReadResponse                       _read_response              = {};
    std::vector<ble_gatt_svc_def>      _service_definitions        = {};
    std::atomic<bool>                  _started                    = false;
    std::atomic<bool>                  _stopping                   = false;
    std::atomic<bool>                  _synced                     = false;
    SemaphoreHandle_t                  _task_done                  = nullptr;
    std::function<void()>              _teardown                   = {};
    std::array<uint8_t, MaxValueSize>  _write_buffer               = {};

    static int       access( uint16_t conn_handle, uint16_t attr_handle, ble_gatt_access_ctxt* context, void* arg );
    static int       advertising_event( ble_gap_event* event, void* arg );
    static uint16_t  event_handle( const ble_gap_event& event );
    static void      hop_first( ble_npl_event* event );
    static void      hop_second( ble_npl_event* event );
    static void      host_task( void* arg );
    static int       listener_event( ble_gap_event* event, void* arg );
    static void      on_reset( int reason );
    static void      on_sync();
    static esp_err_t validate_configuration( const Host::Configuration& configuration );

    Core();

    void                               build_tables();
    std::shared_ptr<AdvertisingRecord> claim_advertising( const ble_gap_conn_desc* description );
    void                               clear();
    void                               connect_failed( uint16_t handle, int status );
    void                               connected( uint16_t handle );
    void                               disconnected( uint16_t handle, int reason );
    ConnectionId                       ensure_id( uint16_t handle );
    const CharacteristicEntry*         find_characteristic( uint16_t id ) const;
    const CharacteristicEntry*         find_characteristic_by_handle( uint16_t value_handle ) const;
    ConnectionEntry*                   find_connection( ConnectionId id );
    ConnectionEntry*                   find_connection_by_handle( uint16_t handle );
    bool                               is_closing( uint16_t handle ) const;
    bool                               on_host_task() const;
    int                                read( ConnectionId connection, const CharacteristicEntry& entry, ble_gatt_access_ctxt& context );
    esp_err_t                          send( uint16_t handle, uint16_t mtu, uint16_t value_handle, std::span<const uint8_t> data );
    void                               subscribed( const ble_gap_event& event );
    void                               undo_start();
    int                                write( ConnectionId connection, const CharacteristicEntry& entry, ble_gatt_access_ctxt& context );
};

} // namespace esp32ble
