# esp32lib

C++ wrappers for ESP-IDF and FreeRTOS on ESP32 chips, packaged as ESP-IDF
components. They are thin wrappers that add RAII ownership and type safety
over the ESP-IDF C APIs without hiding what those APIs do.

The library is meant to be used as a git submodule of an application. It has
no build of its own: the components are built by the application that uses
them, or by [test_app/](test_app/) to run their tests.

## Components

| Component | Provides | Version and tests |
|---|---|---|
| [esp32sys](esp32sys/) | FreeRTOS wrappers: `Task`, `Mutex`, `LockGuard`, `BinarySemaphore`, `Queue<T>`, and the event classes `EventSink<T>` and `EventDispatcher<T>` that the other components post to | 0.3.0; 46 on-target tests |
| [esp32twai](esp32twai/) | The TWAI (CAN) on-chip driver as an event source: `Twai`, `ITwai`, `TwaiMessage`, `TwaiAcceptFilter`; `TwaiReceiver`, a receive pipeline | 0.4.0; 50 on-target tests |
| [esp32ble](esp32ble/) | NimBLE's host, GAP and GATT server: `Host`, `Gap`, `GattServer`, and a `Peripheral` role that keeps advertising | 0.2.0; 40 on-target tests, no central |
| [esp32gnss](esp32gnss/) | A GNSS receiver on a UART as an event source: `Gnss`, `GnssFix` and `SatelliteView` | 0.2.0; 106 host tests (parser, setup), 11 on-target tests (driver) |

Every component is self-contained, so it can be used on its own (with
`esp32sys`, which the others depend on) and could later move to a repository
of its own. Each has the same documents:

| Document | What it holds |
|---|---|
| `README.md` | What the component does, its requirements, how to add it, and examples |
| `docs/DESIGN.md` | How it works and why: the structure, the threading, the decisions and the ESP-IDF behaviour they rely on |
| `docs/proposals/` | Designs under review, not yet built (where there are any) |

| | README | Design |
|---|---|---|
| esp32sys | [README](esp32sys/README.md) | [DESIGN](esp32sys/docs/DESIGN.md) |
| esp32twai | [README](esp32twai/README.md) | [DESIGN](esp32twai/docs/DESIGN.md) |
| esp32ble | [README](esp32ble/README.md) | [DESIGN](esp32ble/docs/DESIGN.md) |
| esp32gnss | [README](esp32gnss/README.md) | [DESIGN](esp32gnss/docs/DESIGN.md) |

## Design in brief

The components share a few ideas, described in full in
[esp32sys's design](esp32sys/docs/DESIGN.md):

- **Configuration structs.** Each component is started with a plain
  `Configuration` struct passed to `start()`, written with designated
  initializers, and stopped with `stop()`; a restart applies a new
  configuration.
- **Message sources post to a sink.** A component that produces data someone
  must take (a CAN frame, a GNSS fix) posts each message to an
  `esp32sys::EventSink` the application gives it, usually an
  `EventDispatcher`. The application, not the component, chooses the task,
  priority, core and queue the messages are handled on. Notifications and
  requests (a BLE connection, a BLE read) are callbacks instead.
- **Timeouts in milliseconds,** never ticks, and no assumed tick rate.
- **Failures are returned,** as `esp_err_t`, `bool` or `std::optional`;
  there are no exceptions.
- **Instances follow the hardware:** a singleton where the chip has one of
  something (the BLE host), one object per unit otherwise (a TWAI
  controller).

## Requirements

- ESP-IDF 6.1 or later, for every component.
- Tested on the ESP32-S3 and, for some components, the original ESP32.
- `esp32sys` depends on the `cppcore` library, which its `idf_component.yml`
  fetches from git: the component manager needs access to that repository.

## Adding the library to an application

Add the repository as a submodule, for example under `local_components/`:

```sh
git submodule add <url> local_components/esp32lib
```

Then reference the components you need by directory, either in the
project's `CMakeLists.txt`:

```cmake
set(EXTRA_COMPONENT_DIRS
    "local_components/esp32lib/esp32sys"
    "local_components/esp32lib/esp32twai"
)
```

or as `path:` dependencies in `main/idf_component.yml`:

```yaml
dependencies:
  esp32twai:
    path: ../local_components/esp32lib/esp32twai
```

Add each component's own directory, never the repository root. With the
root, ESP-IDF would treat `test_app/` as a component. The components that
depend on `esp32sys` find it in the sibling directory. Headers are included
through the component's directory: `#include "esp32twai/twai.h"`.

Applications should set `CONFIG_FREERTOS_HZ=1000`: at ESP-IDF's default of
100 Hz, `pdMS_TO_TICKS()` rounds any wait under 10 ms down to no wait at
all. The components don't assume a tick rate.

Each component's README has an example to start from.

## Tests

The components' Unity tests run on a board through [test_app/](test_app/):

```sh
source ~/.espressif/tools/activate_idf_v6.1.sh
cd test_app
python run_tests.py --flash     # build, flash and run every test on an ESP32-S3
python run_tests.py "[queue]"   # run the tests with one tag, without reflashing
```

`test_app` currently covers `esp32sys` and `esp32twai`; it runs at a 100 Hz
tick on purpose, to expose code that assumes a tick rate. See
[test_app/README.md](test_app/README.md) for how to select boards and tests.
`esp32gnss`'s parser is tested on the host with GoogleTest (see its README).

## Status

Every component is at version 0.x: its API may still change between releases.

## Licence

GPL-3.0-or-later; see [LICENSE.md](LICENSE.md).
