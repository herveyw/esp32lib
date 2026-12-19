# esp32ble design

How esp32ble's API (version 0.2.0, the API meant for 1.0) works and why. It
was written as a proposal and implemented on 6 December 2026, replacing
`GAPServer`, `GATTServer` and the `GATTService` classes. NimBLE file and line
references are to ESP-IDF 6.1's copy
(`components/bt/host/nimble/nimble/nimble/host/src/`).

## Goals

1. An API that can grow (security, several connections, descriptors,
   indications, a central role) without breaking existing applications.
2. No lifetime or start-order rules for the application to know: where an
   order matters, the API makes the wrong order impossible or returns an
   error.
3. Every failure is reported: a returned `esp_err_t`, or a callback.
4. Nothing the library doesn't support yet is blocked: an application can
   use a lower layer, or NimBLE itself, alongside the library.
5. Like the other esp32lib components: a `Configuration`, timeouts in
   milliseconds, `get_instance()`.

## Principles

- Callbacks, set in a `Configuration` and passed library values. BLE delivers notifications (something happened; the state can be
  queried) and requests (a read or write needing a reply), not messages
  someone must take, so there is no `EventSink` or queue.
- The public headers keep two NimBLE types: the property flags
  (`ble_gatt_chr_flags`) and `ble_uuid_any_t`. Apart from the native escape
  hatches below, no other NimBLE type appears.
- Connections are named by a `ConnectionId` in every callback and call, so
  several can be supported later.

## Why layers, not one `Ble` object

GAP (advertising, scanning, connections, security) and GATT (attributes read
and written over a connection) are separate in the specification because
their roles are independent: a peripheral can be a GATT client, a central a
GATT server, a beacon uses GAP without GATT. NimBLE and ESP-IDF follow the
specification. NimBLE's start-order rule is real: the GATT database (its
handles) is fixed when the host starts, because clients cache handles.

One object covering everything would be simple for today's application, but
it would be a bottleneck: whatever it doesn't support, an application can't
do, and every new capability would reshape the one object. So the library
has three layers, and each new capability lands in the layer it belongs to:

| Layer | Classes | For |
|---|---|---|
| Role | `Peripheral` | The common case: advertise, accept a connection, serve GATT, re-advertise. |
| Core | `Host`, `Gap`, `GattServer` | The stack's lifecycle and the GATT database; advertising and connections; notifications. Follows the specification's split. |
| Native | NimBLE | Anything the library doesn't wrap yet, through the escape hatches below. |

Apple's CoreBluetooth makes the same choice at the role layer
(`CBPeripheralManager`, `CBCentralManager`). A central role later is a
sibling: `Central` on `Gap` and a `GattClient`, with no change to what
exists.

All four classes are singletons, because the chip has one NimBLE host.

## Shared types (`esp32ble/types.h`)

A sketch: the real headers document every member. Handlers and callbacks
take one struct, passed by reference, so information can be added to it
later without changing any signature (an empty struct where there is
nothing yet). The exceptions are fixed on purpose: `on_sync()` (the host is
ready; nothing more to say) and the native `on_configure()` and
`on_gap_event()`. The library creates these structs;
applications only read them.

```cpp
namespace esp32ble
{
// Identifies one connection. Numbered from 1 and never reused, so a stale id
// can't reach a later peer.
using ConnectionId = uint32_t;
inline constexpr ConnectionId NoConnection = 0;

// ATT result of a read or write; 0x80-0x9F are the application's own
enum class AttStatus : uint8_t
{
    Ok                     = 0x00,
    ReadNotPermitted       = 0x02,
    WriteNotPermitted      = 0x03,
    InvalidAttributeLength = 0x0D,
    Unlikely               = 0x0E,
    InsufficientResources  = 0x11,
};

struct ReadRequest
{
    uint16_t     characteristic = 0; // its id
    ConnectionId connection     = NoConnection;
};

// Collects the value being read; at most 512 bytes
class ReadResponse
{
  public:
    bool append( std::span<const uint8_t> data ); // false: doesn't fit
};

struct WriteRequest
{
    uint16_t                 characteristic = 0;
    ConnectionId             connection     = NoConnection;
    std::span<const uint8_t> data           = {}; // valid during the call
};

struct Subscription
{
    uint16_t     characteristic = 0;
    ConnectionId connection     = NoConnection;
    bool         indicate       = false;
    bool         notify         = false;
};

using ReadHandler         = std::function<AttStatus( const ReadRequest&, ReadResponse& )>;
using SubscriptionHandler = std::function<void( const Subscription& )>;
using WriteHandler        = std::function<AttStatus( const WriteRequest& )>;

struct Characteristic
{
    ble_gatt_chr_flags  flags        = 0;  // 1.0: READ, WRITE, WRITE_NO_RSP, NOTIFY
    uint16_t            id           = 0;  // the application's, unique in the database
    ReadHandler         on_read      = {};
    SubscriptionHandler on_subscribe = {};
    WriteHandler        on_write     = {};
    ble_uuid_any_t      uuid         = {};
};

struct Service // primary
{
    std::vector<Characteristic> characteristics = {};
    ble_uuid_any_t              uuid            = {};
};

struct Advertising
{
    uint16_t                      company_id         = 0xFFFF;
    std::vector<uint8_t>          manufacturer_data  = {}; // empty: none
    std::optional<ble_uuid_any_t> scan_response_uuid = {};
    std::optional<ble_uuid_any_t> service_uuid       = {};
};

struct AdvertisingEnd    { int reason = 0; }; // advertising stopped without a connection
struct AdvertisingFailure{ int reason = 0; }; // Peripheral couldn't start advertising
struct AdvertisingStart  { };
struct Connection        { ConnectionId connection = NoConnection; };
struct ConnectionFailure { int reason = 0; };
struct Disconnection     { ConnectionId connection = NoConnection; int reason = 0; };
struct MtuChange         { ConnectionId connection = NoConnection; uint16_t mtu = 0; };
struct Reset             { int reason = 0; };
} // namespace esp32ble
```

`reason` values are NimBLE's `BLE_HS_*` codes. A reason that comes from the
controller (an HCI status, a disconnect reason) is always given as
`BLE_HS_ERR_HCI_BASE + status`: the library normalises the places where
NimBLE passes a raw HCI status (`ble_gap.c:3619`, `:3622`).

UUIDs are built with NimBLE: `ble_uuid_from_str( &uuid, "6e400001-..." )`, or
`{ .u128 = BLE_UUID128_INIT( ... ) }` for a constant.

## Core layer

### `Host` (`esp32ble/host.h`)

Owns NimBLE's lifecycle, the GATT database, and the connections. The
database is part of its `Configuration` because NimBLE fixes it when the
host starts: there is no way to register services too late. Connection
callbacks are here too, because the library tracks every connection, however
it was made (see *Connections*).

```cpp
class Host
{
  public:
    struct Configuration
    {
        std::string device_name        = {}; // required
        uint8_t     host_task_priority = 0;  // 0: NimBLE's own
        std::span<const ble_gatt_svc_def* const> native_services = {}; // see Native

        // Callbacks, all optional
        std::function<esp_err_t()>                  on_configure   = {}; // see Native
        std::function<void( const Connection& )>    on_connect     = {};
        std::function<void( const Disconnection& )> on_disconnect  = {}; // ends its subscriptions
        std::function<int( ble_gap_event& )>        on_gap_event   = {}; // see Native
        std::function<void( const MtuChange& )>     on_mtu_changed = {};
        std::function<void( const Reset& )>         on_reset       = {};
        std::function<void()>                       on_sync        = {}; // ready: Gap may be used

        std::vector<Service> services = {};
    };

    static Host& get_instance();

    esp_err_t start( const Configuration& configuration ); // copies it
    esp_err_t stop();
    bool      is_started() const;
    bool      is_synced() const;
};
```

#### start()

- Validates everything before touching NimBLE, then copies it and, in this
  order: initialises the port; resets the GATT server and registers the
  standard GAP (0x1800) and GATT (0x1801) services and sets the device name
  (checked); builds the library's NimBLE tables in storage it owns and
  registers them, then the native tables (`ble_gatts_count_cfg()` and
  `ble_gatts_add_svcs()`, whose errors are returned); sets `ble_hs_cfg`'s
  `sync_cb` and `reset_cb` (the only fields it sets); registers its GAP
  listener; calls `on_configure`; and starts the host task. It doesn't wait
  for sync. The database order is therefore GAP, GATT, the library's
  services, the native tables, then anything `on_configure` registers; the
  same on every `start()`, so handles don't move.
- `start()` and `stop()` are serialised by a lifecycle lock of their own,
  which no callback takes.
- `ESP_ERR_INVALID_ARG`: no name or one longer than NimBLE allows; an invalid
  UUID; a repeated characteristic `id`; a read flag without `on_read`, a
  write flag without `on_write`; any flag other than the four supported (so
  supporting more later changes nothing for existing applications).
  `ESP_ERR_INVALID_STATE`: already started, or `Peripheral` is started.
  Other errors are NimBLE's, logged with its code. A failed `start()` leaves
  nothing started.
- Two kinds of failure can't be returned, because NimBLE asserts: the
  standard services' init functions (`SYSINIT_PANIC_ASSERT`,
  `ble_svc_gap.c:598-611`, `ble_svc_gatt.c:247-251`), which fail only when
  NimBLE is out of its configured resources; and starting the GATT server on
  the host task (`ble_hs.c:704-709`). The library's own tables are validated
  so the second can't happen for them; a native table that fails there (an
  included service that isn't registered, for example) aborts.
- `#error` unless `CONFIG_BT_NIMBLE_ENABLE_CONN_REATTEMPT` is off. With it on
  (the Kconfig default on the S3 and C3), a peripheral link that fails early
  is deleted and advertising restarted inside NimBLE, with no connect or
  disconnect event (`ble_hs_hci_evt.c:489-572`): the library would keep a
  connection that no longer exists, and advertising it didn't start.
- NVS isn't required. If the application has called `nvs_flash_init()`, the
  PHY keeps its calibration there and starts faster; without it the PHY does
  a full calibration (`esp_phy/src/phy_init.c:952-956`). Bonding, when added,
  will need NVS.

#### stop()

- Returns `ESP_ERR_INVALID_STATE` from a callback on the host task (it would
  deadlock), and while `Peripheral` is started (use `Peripheral::stop()`).
- First waits until the host task has finished starting the host: NimBLE
  refuses to stop a host that hasn't started (`ble_hs_stop.c:246-248`) and
  would then start it anyway, and its enabled state is set before the GATT
  server starts and before sync (`ble_hs.c:787`, `:815`, `:821`), so it
  isn't the signal. The library queues its own event on NimBLE's default
  queue after the port's start event, which queues a second; when that runs,
  the start (stage 1 and the stage 2 it queues) has returned. This doesn't
  wait for sync, which may never come.
- Then marks the library stopping (from then on every public call that
  would reach NimBLE returns `ESP_ERR_INVALID_STATE`), waits for those in
  progress, and stops the host, which ends advertising and connections.
- `on_disconnect` is called for every connection before `stop()` returns,
  with the reason NimBLE gives; if NimBLE's stop times out without
  disconnect events (`ble_hs_stop.c:167-173`), the library calls it itself
  with `BLE_HS_ETIMEOUT`. No advertising callback is called: the
  advertising-complete event NimBLE delivers on the stopping task
  (`ble_gap.c:10127-10137`) is swallowed. After `stop()` returns no callback
  runs, and `start()` works again.

#### Stack reset

`on_disconnect` for each connection first (NimBLE delivers them before its
reset callback, `ble_hs.c:517-523`), then `on_reset`, then `on_sync` again
when NimBLE has recovered.

#### Connections

The library registers its own GAP event listener in `start()` (listeners
are reset by `ble_gap_init()`, `ble_gap.c:10455`, so this must follow port
initialisation). Listeners receive connect, disconnect, subscribe, MTU and
notification events for every connection, whoever made it: through `Gap`,
through `Peripheral`, or natively with `ble_gap_adv_start()` or
`ble_gap_connect()`. So every connection gets a `ConnectionId`, its
subscriptions are known, and `notify()` can reach it.

NimBLE reports a connection as a peripheral only after exchanging version
and feature information with the central (`ble_gap.c:3529`, `:3654`,
`:3619`), and the central can exchange the MTU, read, write or subscribe
meanwhile (a subscription is handled inside NimBLE and arrives only as a
subscribe event). So the library creates the `ConnectionId`, and calls
`on_connect`, the first time it sees a live connection handle on the host
task: in any GAP event (connect, MTU, subscribe, or one it forwards to
`on_gap_event`) or a GATT access to its services. `BLE_HS_CONN_HANDLE_NONE`
is ignored, and so is `BLE_GAP_EVENT_LINK_ESTAB`, which NimBLE sends after
every connect event, failed ones included (`ble_gap.c:3541-3575`): it never
creates an id and is consumed, not forwarded. `on_connect` therefore always
comes first for a connection.

A connect event that reports a failure has two forms, handled differently:

| NimBLE | Link | Library |
|---|---|---|
| Link lost during the exchanges (`ble_gap.c:1894-1896`); no disconnect follows | Gone, but still in NimBLE's table until the event returns (`:1909`) | The handle is *closing*. With an id: `on_disconnect`. Without: `on_connection_failed` (advertising callback). |
| Feature exchange failed (`ble_gap.c:3619-3620`); a disconnect follows | Still up | Terminates the link; the handle is *closing*, so later events for it create no id. With an id: `on_disconnect` when the real disconnect arrives. Without: `on_connection_failed` then. |

A closing handle creates no id, whatever arrives for it. The mark is
cleared by that handle's disconnect event (second form) or by the next
successful connect event for the same handle, which NimBLE can only send
once it has deleted the old connection and reused the handle (first form).

The first form is recognised by its `BLE_HS_EAGAIN` status (a raw HCI status
of 1, unknown command, can't come from a feature exchange), or by the handle
no longer being in NimBLE's table; any other status is the second form. The
library knows which form it has, so it normalises the reason: the first
carries a `BLE_HS_*` code, the second a raw HCI status (made
`BLE_HS_ERR_HCI_BASE + status`). When the failed connection already has an
id, `on_disconnect` gets the failure's reason, not the termination's.

A connect event for a handle that still has a confirmed id (a missed
disconnect) closes the old id first, with `on_disconnect` and
`BLE_HS_ENOTCONN`.

#### Host task

The library creates it, running `nimble_port_run()`, with the stack size and
core from NimBLE's Kconfig and priority `host_task_priority` (0:
`configMAX_PRIORITIES - 4`, as NimBLE would). NimBLE's own
`nimble_port_freertos_init()` ignores a failure to create the task
(`esp_nimble_enable()` returns `ESP_OK` regardless), which would leave
`start()` succeeding with nothing ever synced and `stop()` waiting for ever;
the library checks it, undoes the start and returns `ESP_ERR_NO_MEM`. The
task ends when `stop()` stops the port.

### `Gap` (`esp32ble/gap.h`)

Advertising and connection queries. Usable after `on_sync`; calls before it
return `ESP_ERR_INVALID_STATE`.

```cpp
class Gap
{
  public:
    struct AdvertisingConfiguration
    {
        Advertising advertising = {};
        // Callbacks, all optional
        std::function<void( const AdvertisingEnd& )>    on_advertising_complete = {};
        std::function<void( const ConnectionFailure& )> on_connection_failed    = {}; // advertising has ended
    };

    static Gap& get_instance();
    static esp_err_t validate( const Advertising& advertising, const std::string& device_name );

    bool      is_advertising() const;
    esp_err_t start_advertising( const AdvertisingConfiguration& configuration ); // copies it
    esp_err_t stop_advertising();

    ConnectionId              connection_id( uint16_t native_handle ) const; // NoConnection: unknown
    std::vector<ConnectionId> connections() const;
    uint16_t                  mtu( ConnectionId connection ) const;           // 0: unknown
    uint16_t                  native_handle( ConnectionId connection ) const; // see Native
};
```

- Connectable and general discoverable, until a connection or
  `stop_advertising()`. The advertisement holds the flags, `service_uuid` and
  the manufacturer data; the scan response the complete name and
  `scan_response_uuid` (a 128-bit UUID there leaves 11 bytes for the name).
  `validate()` checks both against 31 bytes without the host running (it
  takes the device name, which the scan response carries):
  `ESP_ERR_INVALID_SIZE`, logged with which packet. `start_advertising()`
  validates first, so a bad configuration is reported before
  `ESP_ERR_INVALID_STATE`.
- A successful connection is reported through `Host`'s `on_connect`; the
  advertising callbacks only report how the advertising ended.
- A connection is taken to come from the library's advertising when a
  peripheral-role connection appears while that advertising runs: the
  controller has one legacy advertiser, so native advertising can't be
  running too. That connection carries the advertising's callbacks, and
  `Peripheral` counts it.
- Each advertising keeps its own copy of its configuration (shared with
  the connection it creates), so `start_advertising()` from a callback
  doesn't destroy the one running. The encoded fields NimBLE keeps pointers
  to (`ble_gap_adv_set_fields()` keeps a shallow copy, `ble_gap.c:4533-4535`)
  live in library storage until the next advertising or `stop()`.
- A second connection is accepted only if the application advertises again
  while connected; `CONFIG_BT_NIMBLE_MAX_CONNECTIONS` limits it.
- `start_advertising()` and `stop_advertising()` return
  `ESP_ERR_INVALID_STATE` while `Peripheral` is started. The queries are safe
  from any task: they read the library's own state (the MTU is kept from MTU
  events, 23 until one arrives) and never call NimBLE.
- `connection_id()` on the host task creates the id for a live handle not
  seen yet (calling `on_connect` first), so a native access callback always
  gets one; from another task it returns `NoConnection` for such a handle.

### `GattServer` (`esp32ble/gattserver.h`)

The running database: notifications and subscriptions. The database itself
is given to `Host::start()`.

```cpp
class GattServer
{
  public:
    static GattServer& get_instance();

    // To every connection subscribed to the characteristic
    esp_err_t notify( uint16_t characteristic, std::span<const uint8_t> data );
    // To one connection
    esp_err_t notify( ConnectionId connection, uint16_t characteristic, std::span<const uint8_t> data );

    bool is_subscribed( uint16_t characteristic ) const; // any connection
    bool is_subscribed( ConnectionId connection, uint16_t characteristic ) const;
};
```

`notify()` is callable from any task, not from an ISR; the library owns the
mbuf. No library lock is held while it calls NimBLE: NimBLE reports the
notification to listeners and the connection callback on the calling task
(`ble_gattc.c:5393`), and those must be free to take the library's lock.
Every public call that reaches NimBLE (`notify()`, `start_advertising()`,
`stop_advertising()`) counts itself in an atomic in-flight count, checked
against the stopping flag, so `stop()` waits for them and none runs into a
host being torn down.

| Result | Meaning |
|---|---|
| `ESP_OK` | Handed to NimBLE (for every subscriber, in the broadcast form); delivery isn't confirmed |
| `ESP_ERR_INVALID_STATE` | Host not started or stopping, or nobody (that connection) subscribed |
| `ESP_ERR_NOT_FOUND` | Unknown connection (usually: just disconnected) or characteristic |
| `ESP_ERR_INVALID_SIZE` | Longer than MTU − 3: not sent to that connection, rather than truncated |
| `ESP_ERR_NO_MEM` | No mbuf free; try later |
| `ESP_FAIL` | NimBLE refused (code logged) |

The broadcast form tries every subscriber and returns the first failure, so
a failure for one connection is never reported as success.

Reads and writes:

- NimBLE calls the access callback once per Read or Read Blob request and
  strips the offset itself (`ble_gatts.c:570-622`), so a value read in
  several requests could mix two values. The library calls `on_read` for a
  read at offset 0; if the value is MTU − 1 bytes or longer (the central
  then asks for the rest, even when it is empty), it keeps the value for
  that connection and characteristic and serves Read Blob requests from the
  copy. The copy is dropped at the next offset-0 read of that
  characteristic on that connection, and on disconnect: one copy per
  connection and characteristic at most. A Read Blob with no copy calls
  `on_read` and serves the offset from its value.
- A write arrives as one contiguous span (the library flattens NimBLE's mbuf
  chain); more than 512 bytes is refused with `InvalidAttributeLength`.
- A handler can't tell a write from a write without response: NimBLE gives
  both the same operation (`ble_att_svr.c:671-672`, `ble_gatts.c:509-518`).
  For a write without response the returned `AttStatus` never reaches the
  central. `WriteRequest` can gain the distinction if NimBLE exposes it.

## Role layer: `Peripheral` (`esp32ble/peripheral.h`)

Starts the host and keeps advertising: when the stack syncs, after a
disconnect, a failed connection, an advertising timeout and a stack reset.
When starting fails it calls `on_advertising_failed` and retries every
second, on a NimBLE callout so the retry runs on the host task like every
callback.

Advertising starts again as soon as a connection ends, with no delay; on 6
December 2026 iOS reconnected cleanly with it.

```cpp
class Peripheral
{
  public:
    struct Configuration
    {
        Advertising         advertising = {};
        Host::Configuration host        = {}; // its callbacks are called as usual
        // Callbacks, all optional
        std::function<void( const AdvertisingFailure& )> on_advertising_failed  = {}; // retried after 1 s
        std::function<void( const AdvertisingStart& )>   on_advertising_started = {};
        std::function<void( const ConnectionFailure& )>  on_connection_failed   = {};
    };

    static Peripheral& get_instance();

    esp_err_t start( const Configuration& configuration ); // copies it
    esp_err_t stop();
    bool      is_started() const;
};
```

- `start()` validates the advertising (`Gap::validate()`) and then calls
  `Host::start()`, returning its errors; an advertisement that can never fit
  is reported there, not retried for ever.
- Everything `Host` offers is in `host`, including the native services and
  `on_gap_event`, so a future `Host::Configuration` member is available here
  without changing `Peripheral`.
- One connection at a time: it counts only connections its own advertising
  created, and advertises again when that one ends. Native connections
  don't affect it. Re-advertising is always deferred to a NimBLE event
  on the default queue (NimBLE queues an event once however often it is
  put, so it runs once per trigger), so it never runs inside an event before
  NimBLE has deleted the old connection (`ble_gap.c:1909`, `:4288`). If something else holds the
  advertiser (native advertising), it reports `on_advertising_failed` and
  retries: don't advertise natively while it is started. Several
  connections later are a new member, `max_connections`.
- While it is started it owns the host and advertising: `Host::start()`,
  `Host::stop()`, `Gap::start_advertising()` and `stop_advertising()` return
  `ESP_ERR_INVALID_STATE`. It uses the same core as an application, through a
  private interface that lets it past that check; the queries, `GattServer`
  and the native escape hatches work as usual.
- `stop()` stops advertising and the retry, then the host as `Host::stop()`
  does.

## Native layer: escape hatches

For what the library doesn't support yet, an application uses NimBLE
directly, alongside the library:

- **Connections:** `Gap::native_handle( id )` gives NimBLE's connection handle
  (`BLE_HS_CONN_HANDLE_NONE` if unknown) and `Gap::connection_id( handle )`
  the reverse, for `ble_gap_*` calls the library doesn't wrap (connection
  parameters, PHY, RSSI, the peer's address, native advertising and
  connections).
- **Setup:** `on_configure` runs in `start()` on the calling task, after the
  library's and native services are registered and before the host task
  starts, which is the only window for NimBLE's built-in services
  (`ble_svc_dis_init()`, `ble_svc_bas_init()`, whose tables are `static` and
  can't be passed as native tables), the bond store
  (`ble_store_config_init()`, which must precede sync), the security fields
  of `ble_hs_cfg`, and settings port initialisation resets (the preferred
  MTU). Its error fails `start()`, which then undoes everything. It must
  not change `sync_cb` or `reset_cb`.
- **GAP events:** `on_gap_event` receives every event on a connection or
  advertising the library made that the library doesn't consume itself
  (passkey actions, connection parameter requests, encryption changes,
  repeat pairing, and events NimBLE adds later), and its return value is
  NimBLE's reply. It runs on the host task, with one exception: the
  library consumes notification-sent events, but forwards those for
  indications (native ones, until the library supports them), and NimBLE
  delivers the first of these on the task that sent the indication (the
  confirmation or timeout comes on the host task). Without it the library replies as NimBLE does for a
  connection without a callback (`ble_gap.c:1123-1131`: accept the
  parameters; 0 otherwise). Many of these events reach only the connection
  callback, not NimBLE's listeners, so this is the way to answer them,
  including for pairing before the library supports it. NimBLE's own
  listeners (`ble_gap_event_listener_register()`) are not recommended: they
  are cleared by every `Host::start()` and registering one from another task
  races the host task.
- **GATT:** `native_services` registers NimBLE service tables as they are,
  after the library's services, with the application's own access callbacks:
  for descriptors, indications or encrypted characteristics before the
  library supports them. NimBLE's rules apply: the tables must outlive the
  host, and a table NimBLE rejects when the host starts aborts (see
  `start()`).

What the library promises about these: `native_handle()`,
`connection_id()`, `on_configure`, `on_gap_event` and `native_services` stay; what NimBLE
does with them is NimBLE's API.

## Where later capabilities go (all additive)

| Capability | Where |
|---|---|
| Pairing, bonding, encryption | `Gap` calls, `Host::Configuration` callbacks and bond storage; then the encrypted flags in `Characteristic`. Until then, `on_gap_event` and native services. |
| Indications with confirmation; descriptors; secondary services | `Characteristic`, `Service` members |
| More advertising fields; intervals; non-connectable (beacons) | `Advertising` members |
| Several connections | `Peripheral::Configuration::max_connections`; everything else already takes a `ConnectionId` |
| Connection parameters, PHY, disconnecting a peer, the peer address | `Gap` calls; members of `Connection` |
| More detail in a request or event (offset, security state, why a subscription changed) | Members of the request and event structs |
| Scanning, the central role, a GATT client | New `Central` and `GattClient`, on `Gap` and `Host` |
| A characteristic whose value the library stores and notifies (`set_value()`) | `GattServer`, `Characteristic` |

## Implementation

- Headers in `include/esp32ble/`: `types.h`, `host.h`, `gap.h`,
  `gattserver.h`, `peripheral.h`, and `ble.h` including them all.
- `Host`, `Gap` and `GattServer` are thin: their state and logic are in a
  private `Core` singleton (`private/core.h`, `src/core.cpp`), which also
  records whether the application or `Peripheral` owns the host and
  advertising. `Peripheral` (`src/peripheral.cpp`) uses `Core` as the
  application would, through that owner check.
- `REQUIRES bt`, `PRIV_REQUIRES esp32sys`; `#error` unless
  `CONFIG_BT_NIMBLE_ENABLED`.
- Callbacks and handlers run on NimBLE's host task, one at a time and in the
  order things happen, with `on_connect` first for each connection (see
  *Connections*); the exceptions are `on_configure` (the `start()` caller's
  task) and indication-sent events in `on_gap_event` (see *Native*). They must not block or call `stop()`; they may call
  `notify()`, the queries and `Gap`. State already reflects a change when its
  callback runs; `on_disconnect` ends the connection's subscriptions without
  `on_subscribe`.
- State read by other tasks is guarded by an `esp32sys::Mutex`, held only
  for short sections: never while a callback or handler runs, and never
  while calling NimBLE.
- Every NimBLE and `nimble_port` result is checked.
