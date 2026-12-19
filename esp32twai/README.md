# esp32twai

ESP-IDF's TWAI (CAN) on-chip driver as an event source, as an ESP-IDF
component: `Twai`, its interface `ITwai`, `TwaiMessage`, `TwaiAcceptFilter`,
and an optional receive pipeline, `TwaiReceiver`.

The RX ISR turns each accepted frame into a `TwaiMessage` and posts it to an
`esp32sys::EventSink<TwaiMessage>` that the application supplies in the
start `Configuration`, usually an `esp32sys::EventDispatcher`, so the
application chooses the task, priority and queue that handle the frames.
`Twai` owns no task or queue.

ESP-IDF 6.1 is the minimum version. It depends on `esp_driver_twai`,
`esp_driver_gpio` and `esp32sys`, which its `idf_component.yml` takes from a
sibling directory (`../esp32sys`).

## Adding it to an application

Add the component's directory (and `esp32sys`'s), for example in the
project's `CMakeLists.txt`:

```cmake
set(EXTRA_COMPONENT_DIRS
    "local_components/esp32lib/esp32sys"
    "local_components/esp32lib/esp32twai"
)
```

or as a `path:` dependency in `main/idf_component.yml`. Headers are included
through the component's directory: `#include "esp32twai/twai.h"`.

## CAN messages through a dispatcher

```cpp
#include "esp32sys/eventdispatcher.h"
#include "esp32twai/twai.h"

static esp32sys::EventDispatcher<esp32twai::TwaiMessage> can_events( 32 );
static esp32twai::Twai                                    twai;

static void on_can_message( const esp32twai::TwaiMessage& message )
{
    ESP_LOGI( "can", "0x%03" PRIx32 " [%u]", message.header.id, message.data_length() );
}

void start_can()
{
    can_events.start( { .handler  = on_can_message,
                        .settings = { .priority = 5 } } );

    esp32twai::TwaiAcceptFilter filter;
    filter.add( 0x100, 0x1FF );    // only frames with IDs 0x100 to 0x1FF

    twai.start( { .accept_filter = filter,
                  .mode          = esp32twai::Twai::Mode::ListenOnly,
                  .rx            = GPIO_NUM_5,
                  .tx            = GPIO_NUM_4,
                  .sink          = &can_events } );
}
```

`start()` creates the TWAI node from its configuration each time, so a
restart applies the new settings. `stop()` deletes the node and stops
posting frames; after it returns, the dispatcher may be destroyed.
`pause()` and `resume()` stop and continue receiving, keeping the node and
its configuration. `Mode::SelfTest` receives the frames it sends.

The accept filter is applied in software, in the RX ISR: frames outside it
are never posted. The bit rate is fixed at 500 kbit/s for now.

Wiring `Twai` to a sink yourself means getting the order right: the
dispatcher before the node on start, undone if the node fails; the node
before the dispatcher on stop, then `purge()`, so a restart doesn't deliver
the last run's frames. `src/twaireceiver.cpp` is the reference for it.

## CAN messages through a TwaiReceiver

`TwaiReceiver` does that wiring: it owns the queue and task, takes any
`ITwai` as its source, and keeps the accept filter across stop and start.

```cpp
#include "esp32twai/twai.h"
#include "esp32twai/twaireceiver.h"

static esp32twai::Twai         twai;                  // declared first: it outlives the receiver
static esp32twai::TwaiReceiver receiver( twai, 32 );  // queue length

void start_can()
{
    esp32twai::TwaiAcceptFilter filter;
    filter.add( 0x100, 0x1FF );
    receiver.set_accept_filter( filter );   // kept across stop() and start()

    receiver.start( { .handler = []( const esp32twai::TwaiMessage& message )
                      {
                          ESP_LOGI( "can", "0x%03" PRIx32, message.header.id );
                      },
                      .mode = esp32twai::ITwai::Mode::ListenOnly,
                      .rx   = GPIO_NUM_5,
                      .tx   = GPIO_NUM_4,
                      .task = { .priority = 5 } } );
}
```

`stop()` stops the node, waits for the handler and discards frames still
queued. `dropped()` counts frames lost to a full queue. Send through the
source (`twai.send()`): the receiver only receives.

## Design and tests

How it works is in [docs/DESIGN.md](docs/DESIGN.md). On-target Unity tests
are in `test/`, tagged `[esp32twai]`. They put TX and RX on one GPIO (18),
so a bare board needs no wiring.

## Licence

GPL-3.0-or-later; see [LICENSE.md](LICENSE.md).
