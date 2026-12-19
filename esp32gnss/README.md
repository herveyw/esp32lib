# esp32gnss

A GNSS receiver on a UART as an event source, as an ESP-IDF component:
`Gnss` reads the receiver's NMEA and posts one `GnssFix` (position, time,
speed) per epoch, and optionally one `SatelliteView` per set of GSV
sentences, to `esp32sys::EventSink`s the application supplies. A
`SkyTraqSetup` finds a SkyTraq receiver (such as the SUP500F) at whatever
serial rate it is and brings it to a wanted serial rate and update rate.
Planned: PPS-to-UTC timekeeping.

| Header | Provides |
|---|---|
| `esp32gnss/gnss.h` | `Gnss`: the driver, with `start( Configuration )`, `stop()`, `statistics()`, `receiver_status()` |
| `esp32gnss/gnssstatistics.h` | `GnssStatistics`: the driver's counters |
| `esp32gnss/receiversetup.h` | `ReceiverSetup`, `ReceiverPort`, `ReceiverStatus`: the interface for configuring a receiver |
| `esp32gnss/skytraqsetup.h` | `SkyTraqSetup`: detection, configuration and supervision of a SkyTraq receiver |
| `esp32gnss/gnssfix.h` | `GnssFix`: one epoch's position, time and speed, with validity flags |
| `esp32gnss/satelliteview.h` | `SatelliteView`: the satellites in view and which are used |

The NMEA parser and the SkyTraq setup are plain C++, tested on the host
with GoogleTest.

ESP-IDF 6.1 is the minimum version. It depends on `esp_driver_uart`,
`esp_driver_gpio` and `esp32sys`, which its `idf_component.yml` takes from a
sibling directory (`../esp32sys`).

## Adding it to an application

Add the component's directory (and `esp32sys`'s), for example as a `path:`
dependency in `main/idf_component.yml`. Headers are included through the
component's directory: `#include "esp32gnss/gnss.h"`.

```cpp
#include "esp32gnss/gnss.h"
#include "esp32gnss/skytraqsetup.h"
#include "esp32sys/eventdispatcher.h"

static esp32sys::EventDispatcher<esp32gnss::GnssFix> fixes( 4 );
static esp32gnss::SkyTraqSetup                       setup( { .baud_rate = 115200, .update_rate_hz = 10 } );
static esp32gnss::Gnss                               gnss;

void start_gnss()
{
    fixes.start( { .handler = []( const esp32gnss::GnssFix& fix )
                   {
                       if ( fix.has_position )
                           ESP_LOGI( "gps", "%.6f %.6f", fix.latitude_deg, fix.longitude_deg );
                   },
                   .settings = { .priority = 4 } } );

    gnss.start( { .baud_rate = 9600,
                  .rx_pin    = GPIO_NUM_17,
                  .setup     = &setup,
                  .sink      = &fixes,
                  .tx_pin    = GPIO_NUM_18,
                  .uart      = UART_NUM_1 } );
}
```

Unlike other event sources, `Gnss` owns one reader task (ESP-IDF's UART
driver has no per-message callback); its priority, core and stack come from
`Configuration::settings`. With a setup, `baud_rate` is only where the
receiver is likely to be (its factory rate): the setup finds it wherever it
is, and `receiver_status()` reports its serial rate, update rate and state.
Without one, the receiver is read at `baud_rate` as it is. Validity comes
from each fix's flags, never from
the time or date looking plausible: receivers report a default date before
they have satellite time.

## Design and tests

How it works is in [docs/DESIGN.md](docs/DESIGN.md). What was measured on the
SkyTraq SUP500F is at the end of that document.

The parser's and the setup's host tests (GoogleTest) are in `host/`; the
setup's run against a simulated receiver. From this directory:

```sh
cmake -S host -B host/build -DCMAKE_SCRIPTS_DIR=<cmake_scripts>
cmake --build host/build
ctest --test-dir host/build --output-on-failure
```

The host build needs the shared `cmake_scripts`: pass `-DCMAKE_SCRIPTS_DIR`,
or put a checkout at `cmake_scripts` in this directory, or let it fetch them
from GitHub (the `GIT_URL_SHARED` variable overrides where from). Debug builds
use AddressSanitizer.

The driver's on-target Unity tests are in `test/`, tagged `[esp32gnss]`; they
use the UART's loopback and need no receiver.

## Licence

GPL-3.0-or-later; see [LICENSE.md](LICENSE.md).
