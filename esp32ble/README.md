# esp32ble

NimBLE's host, GAP and GATT server for ESP-IDF applications, as an ESP-IDF
component:

| Class | Header | For |
|---|---|---|
| `Peripheral` | `esp32ble/peripheral.h` | The common case: start the host, advertise, accept a connection, serve GATT, advertise again when it ends |
| `Host` | `esp32ble/host.h` | NimBLE's lifecycle, the GATT database and the connections |
| `Gap` | `esp32ble/gap.h` | Advertising and connection queries |
| `GattServer` | `esp32ble/gattserver.h` | Notifications and subscriptions |

`esp32ble/types.h` has the shared types, and `esp32ble/ble.h` includes
everything. For what the library doesn't wrap yet, NimBLE can be used
alongside it through escape hatches (`native_services`, `on_configure`,
`on_gap_event` in `Host::Configuration`, and `Gap::native_handle()`). How it
works and why is in [docs/DESIGN.md](docs/DESIGN.md).

## Requirements

- ESP-IDF 6.1 or later.
- `CONFIG_BT_ENABLED` and `CONFIG_BT_NIMBLE_ENABLED`; the component stops
  the build with an `#error` otherwise.
- `CONFIG_BT_NIMBLE_ENABLE_CONN_REATTEMPT` off (it is on by default on the
  ESP32-S3 and C3); also checked by an `#error`.
- `esp32sys`, which its `idf_component.yml` takes from a sibling directory
  (`../esp32sys`).
- NVS isn't required: with `nvs_flash_init()` called first, the PHY keeps
  its calibration there and starts faster.

## Adding it to an application

Add the component's directory (and `esp32sys`'s), for example as a `path:`
dependency in `main/idf_component.yml`, or in the project's
`EXTRA_COMPONENT_DIRS`. Headers are included through the component's
directory: `#include "esp32ble/ble.h"`.

## A Nordic UART service

```cpp
#include "esp_log.h"

#include "esp32ble/ble.h"

// The application's ids for its characteristics
enum : uint16_t
{
    Receive = 1,
    Transmit,
};

static ble_uuid_any_t uuid( const char* text )
{
    ble_uuid_any_t value = {};

    ::ble_uuid_from_str( &value, text );
    return value;
}

void start_ble()
{
    using namespace esp32ble;

    // Peripheral starts the host and advertises again whenever its
    // connection ends; the configuration is copied
    Peripheral::get_instance().start(
        { .advertising = { .service_uuid = uuid( "6e400001-b5a3-f393-e0a9-e50e24dcca9e" ) },
          .host        = { .device_name   = "my-device",
                           .on_disconnect = []( const Disconnection& ) { ESP_LOGI( "app", "disconnected" ); },
                           .services      = { { .characteristics = { { .flags    = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                                                                       .id       = Receive,
                                                                       .on_write = []( const WriteRequest& request )
                                                                       {
                                                                           ESP_LOGI( "app", "received %u bytes", static_cast<unsigned>( request.data.size() ) );
                                                                           return AttStatus::Ok;
                                                                       },
                                                                       .uuid = uuid( "6e400002-b5a3-f393-e0a9-e50e24dcca9e" ) },
                                                                     { .flags = BLE_GATT_CHR_F_NOTIFY,
                                                                       .id    = Transmit,
                                                                       .uuid  = uuid( "6e400003-b5a3-f393-e0a9-e50e24dcca9e" ) } },
                                                .uuid            = uuid( "6e400001-b5a3-f393-e0a9-e50e24dcca9e" ) } } } } );
}

// From any task: to every connection subscribed to Transmit
void send( std::span<const uint8_t> data )
{
    esp32ble::GattServer::get_instance().notify( Transmit, data );
}
```

Callbacks and handlers run on NimBLE's host task: they must not block. For
more control, use `Host` and `Gap` directly instead of `Peripheral`.

## Tests

On-target Unity tests are in `test/` (`Host`, `Gap`, `GattServer` and
`Peripheral`, with no central connected).

## Licence

GPL-3.0-or-later; see [LICENSE.md](LICENSE.md).
