/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Hervey Wilson
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <vector>

#include "sdkconfig.h"

#if !defined( CONFIG_BT_NIMBLE_ENABLED )
#error "esp32ble needs NimBLE: set CONFIG_BT_ENABLED=y and CONFIG_BT_NIMBLE_ENABLED=y"
#endif

#include "host/ble_gatt.h"
#include "host/ble_uuid.h"

namespace esp32ble
{
/**
 * @brief Identifies one connection.
 *
 * Numbered from 1 and never reused while the program runs, so a stale id
 * can't reach a later peer that got the same NimBLE handle.
 */
using ConnectionId = uint32_t;

/** @brief No connection: an unknown handle, or a call made before one exists. */
inline constexpr ConnectionId NoConnection = 0;

/** @brief The longest characteristic value read or written, in bytes (the ATT limit). */
inline constexpr size_t MaxValueSize = 512;

/**
 * @brief The ATT result of a read or a write, returned by a ReadHandler or
 * a WriteHandler.
 * @note 0x80-0x9F are the application's own error codes: cast them to
 * AttStatus.
 */
enum class AttStatus : uint8_t
{
    Ok                     = 0x00, ///< Success
    ReadNotPermitted       = 0x02, ///< The characteristic can't be read
    WriteNotPermitted      = 0x03, ///< The characteristic can't be written
    InvalidAttributeLength = 0x0D, ///< The value written has the wrong length
    Unlikely               = 0x0E, ///< The request couldn't be completed
    InsufficientResources  = 0x11, ///< Out of memory or another resource
};

/** @brief A read of a characteristic, passed to its ReadHandler. */
struct ReadRequest
{
    /** @brief The characteristic's id (Characteristic::id). */
    uint16_t characteristic = 0;

    /** @brief The connection reading it. */
    ConnectionId connection = NoConnection;
};

/**
 * @brief Collects the value of a characteristic being read, at most
 * MaxValueSize bytes.
 *
 * The library creates one for each read and passes it to the ReadHandler,
 * which appends the value.
 */
class ReadResponse
{
  public:
    /**
     * @brief Append bytes to the value.
     * @param[in] data The bytes to append.
     * @return true if they were appended; false if the value would exceed
     * MaxValueSize bytes, in which case nothing is appended.
     */
    bool append( std::span<const uint8_t> data );

    /**
     * @brief The value appended so far.
     * @return A view of the value, valid until the response is changed or
     * destroyed.
     */
    std::span<const uint8_t> data() const;

  private:
    std::array<uint8_t, MaxValueSize> _data = {};
    size_t                            _size = 0;
};

/** @brief A write to a characteristic, passed to its WriteHandler. */
struct WriteRequest
{
    /** @brief The characteristic's id (Characteristic::id). */
    uint16_t characteristic = 0;

    /** @brief The connection writing it. */
    ConnectionId connection = NoConnection;

    /** @brief The value written; valid only during the call to the handler. */
    std::span<const uint8_t> data = {};
};

/** @brief A change to a connection's subscription to a characteristic. */
struct Subscription
{
    /** @brief The characteristic's id (Characteristic::id). */
    uint16_t characteristic = 0;

    /** @brief The connection that subscribed or unsubscribed. */
    ConnectionId connection = NoConnection;

    /** @brief Whether the connection now receives indications. */
    bool indicate = false;

    /** @brief Whether the connection now receives notifications. */
    bool notify = false;
};

/**
 * @brief Supplies the value of a characteristic being read.
 * @param[in] request What is being read, and by which connection.
 * @param[out] response Where the handler appends the value.
 * @return AttStatus::Ok, or the error the central receives.
 * @note Runs on NimBLE's host task: it must not block.
 */
using ReadHandler = std::function<AttStatus( const ReadRequest& request, ReadResponse& response )>;

/**
 * @brief Told when a connection subscribes to a characteristic or
 * unsubscribes.
 * @param[in] subscription The new state of the subscription.
 * @note Runs on NimBLE's host task: it must not block. Not called when a
 * subscription ends because the connection ended: Host's on_disconnect
 * reports that.
 */
using SubscriptionHandler = std::function<void( const Subscription& subscription )>;

/**
 * @brief Receives a value written to a characteristic.
 * @param[in] request What is being written, by which connection, and the value.
 * @return AttStatus::Ok, or the error the central receives.
 * @note Runs on NimBLE's host task: it must not block. For a write without
 * response the result never reaches the central: NimBLE gives the handler no
 * way to tell the two kinds of write apart.
 */
using WriteHandler = std::function<AttStatus( const WriteRequest& request )>;

/** @brief A characteristic of a Service, with its handlers. */
struct Characteristic
{
    /**
     * @brief Its properties: BLE_GATT_CHR_F_READ, BLE_GATT_CHR_F_WRITE,
     * BLE_GATT_CHR_F_WRITE_NO_RSP and BLE_GATT_CHR_F_NOTIFY; Host::start()
     * refuses any other flag.
     */
    ble_gatt_chr_flags flags = 0;

    /**
     * @brief The application's id for it, unique in the database: requests,
     * subscriptions and GattServer::notify() name the characteristic by it.
     */
    uint16_t id = 0;

    /** @brief Supplies the value; required with BLE_GATT_CHR_F_READ. */
    ReadHandler on_read = {};

    /** @brief Told of subscriptions; optional. */
    SubscriptionHandler on_subscribe = {};

    /** @brief Receives writes; required with either write flag. */
    WriteHandler on_write = {};

    /** @brief Its UUID: 16, 32 or 128 bits. */
    ble_uuid_any_t uuid = {};
};

/** @brief A primary service and its characteristics. */
struct Service
{
    /** @brief Its characteristics, in the order they are registered. */
    std::vector<Characteristic> characteristics = {};

    /** @brief Its UUID: 16, 32 or 128 bits. */
    ble_uuid_any_t uuid = {};
};

/**
 * @brief What is advertised: connectable and general discoverable.
 *
 * Legacy advertising sends two packets of at most 31 bytes each:
 * - **Advertisement:** the flags (3 bytes), `service_uuid` (4, 6 or 18
 *   bytes, for a 16, 32 or 128-bit UUID) and, if not empty, the manufacturer
 *   data (4 bytes and its length).
 * - **Scan response:** the complete device name (2 bytes and its length) and
 *   `scan_response_uuid`.
 *
 * Gap::validate() checks both.
 */
struct Advertising
{
    /** @brief The company id sent before the manufacturer data; 0xFFFF is reserved for tests and internal use. */
    uint16_t company_id = 0xFFFF;

    /** @brief The manufacturer data after the company id; empty: none is sent. */
    std::vector<uint8_t> manufacturer_data = {};

    /** @brief A service UUID for the scan response; none by default. */
    std::optional<ble_uuid_any_t> scan_response_uuid = {};

    /**
     * @brief The service UUID in the advertisement; none by default. Scans
     * filtered by service (and background scans on iOS) match this one.
     */
    std::optional<ble_uuid_any_t> service_uuid = {};
};

/** @brief Advertising stopped without a connection. */
struct AdvertisingEnd
{
    /** @brief Why: a BLE_HS_* code from NimBLE. */
    int reason = 0;
};

/** @brief Peripheral couldn't start advertising; it retries after a second. */
struct AdvertisingFailure
{
    /** @brief Why: a BLE_HS_* code, or BLE_HS_EUNKNOWN when the library refused. */
    int reason = 0;
};

/** @brief Peripheral started advertising. */
struct AdvertisingStart
{
};

/** @brief A connection was made. */
struct Connection
{
    /** @brief The new connection. */
    ConnectionId connection = NoConnection;
};

/** @brief A central connected but the connection failed before it was set up; advertising has ended. */
struct ConnectionFailure
{
    /** @brief Why: a BLE_HS_* code (an HCI status as BLE_HS_ERR_HCI_BASE + status). */
    int reason = 0;
};

/** @brief A connection ended. */
struct Disconnection
{
    /** @brief The connection that ended; its id is not used again. */
    ConnectionId connection = NoConnection;

    /** @brief Why: a BLE_HS_* code (an HCI status as BLE_HS_ERR_HCI_BASE + status). */
    int reason = 0;
};

/** @brief A connection's ATT MTU changed. */
struct MtuChange
{
    /** @brief The connection. */
    ConnectionId connection = NoConnection;

    /** @brief The new MTU, in bytes; a notification carries at most MTU - 3. */
    uint16_t mtu = 0;
};

/** @brief NimBLE's host reset itself; it syncs again when it has recovered. */
struct Reset
{
    /** @brief Why: a BLE_HS_* code. */
    int reason = 0;
};

} // namespace esp32ble
