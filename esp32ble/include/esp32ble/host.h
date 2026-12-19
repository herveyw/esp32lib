/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "esp_err.h"

#include "host/ble_gap.h"
#include "host/ble_gatt.h"

#include "esp32ble/types.h"

namespace esp32ble
{
/**
 * @brief NimBLE's host: its lifecycle, the GATT database and the connections.
 *
 * The database is part of the start Configuration because NimBLE fixes it
 * when the host starts. Every connection is tracked, however it was made
 * (through Gap, through Peripheral, or natively), so each gets a
 * ConnectionId and can be notified.
 *
 * Callbacks run on NimBLE's host task, one at a time and in the order things
 * happen, with on_connect first for each connection; on_configure is the
 * exception (it runs in start(), on the caller's task). They must not block
 * or call stop(); they may call GattServer::notify(), the queries and Gap.
 * State already reflects a change when its callback runs.
 */
class Host
{
  public:
    /** @brief What start() starts: the device, the database and the callbacks. */
    struct Configuration
    {
        /** @brief The device name (GAP Device Name and scan response). Required; at most CONFIG_BT_NIMBLE_GAP_DEVICE_NAME_MAX_LEN characters. */
        std::string device_name = {};

        /** @brief The host task's FreeRTOS priority; 0: NimBLE's own (configMAX_PRIORITIES - 4). */
        uint8_t host_task_priority = 0;

        /**
         * @brief NimBLE service tables registered as they are, after
         * `services`, with their own access callbacks: for what the library
         * doesn't support yet. Each table ends with a zeroed entry, and must
         * outlive the host. A table NimBLE rejects when the host starts
         * aborts (NimBLE asserts).
         */
        std::span<const ble_gatt_svc_def* const> native_services = {};

        /**
         * @brief Called in start(), on the caller's task, after the services
         * are registered and before the host task starts: the only time to
         * register NimBLE's built-in services (ble_svc_dis_init()), the bond
         * store, the security fields of ble_hs_cfg, or settings that port
         * initialisation resets. It must not change ble_hs_cfg's sync_cb or
         * reset_cb.
         * @return ESP_OK, or an error that fails start(), which then undoes
         * everything.
         */
        std::function<esp_err_t()> on_configure = {};

        /** @brief A connection was made; always the first callback for it. */
        std::function<void( const Connection& )> on_connect = {};

        /** @brief A connection ended; its subscriptions end with it (on_subscribe isn't called). */
        std::function<void( const Disconnection& )> on_disconnect = {};

        /**
         * @brief Receives every GAP event on a connection or advertising the
         * library made that the library doesn't consume itself (connection
         * parameter requests, passkey actions, encryption changes, ...), and
         * its result is NimBLE's reply.
         * @note Runs on the host task, except indication-sent events, which
         * NimBLE first delivers on the task that sent the indication. Without
         * it the library replies as NimBLE does for a connection without a
         * callback.
         */
        std::function<int( ble_gap_event& )> on_gap_event = {};

        /** @brief A connection's MTU changed. */
        std::function<void( const MtuChange& )> on_mtu_changed = {};

        /** @brief The host reset itself: on_disconnect has been called for each connection; on_sync follows when it recovers. */
        std::function<void( const Reset& )> on_reset = {};

        /** @brief The host is ready: Gap may be used. Called again after each reset. */
        std::function<void()> on_sync = {};

        /** @brief The application's services, registered in this order after the standard GAP and GATT services. */
        std::vector<Service> services = {};
    };

    /**
     * @brief The one host.
     * @return The singleton.
     */
    static Host& get_instance();

    Host( const Host& )            = delete;
    Host& operator=( const Host& ) = delete;

    /**
     * @brief Whether the host is started (from a successful start() until stop() returns).
     * @return true if started.
     */
    bool is_started() const;

    /**
     * @brief Whether the host is synced with the controller: Gap may be used.
     * @return true between on_sync and a reset or stop().
     */
    bool is_synced() const;

    /**
     * @brief Start NimBLE with the database and callbacks given. Doesn't wait for sync.
     * @param[in] configuration Copied: it needn't outlive the call.
     * @return ESP_OK; ESP_ERR_INVALID_ARG for an invalid configuration (no
     * name or too long, an invalid UUID, a repeated characteristic id, a read
     * flag without on_read or a write flag without on_write, an unsupported
     * flag); ESP_ERR_INVALID_STATE if already started or Peripheral is
     * started; ESP_ERR_NO_MEM if the host task can't be created; otherwise
     * NimBLE's or on_configure's error. A failed start() leaves nothing
     * started.
     */
    esp_err_t start( const Configuration& configuration );

    /**
     * @brief Stop the host, ending advertising and every connection.
     *
     * on_disconnect is called for each connection before it returns; no
     * advertising callback is called. After it returns no callback runs, and
     * start() may be called again.
     * @return ESP_OK; ESP_ERR_INVALID_STATE if not started, while Peripheral
     * is started (use Peripheral::stop()), or from a callback on the host
     * task; otherwise NimBLE's error.
     */
    esp_err_t stop();

  private:
    Host() = default;
};

} // namespace esp32ble
