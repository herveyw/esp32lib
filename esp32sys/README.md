# esp32sys

C++ wrappers for FreeRTOS on ESP32 chips, as an ESP-IDF component: thin
wrappers that add RAII ownership and type safety without hiding what
FreeRTOS does.

| Header | Provides |
|---|---|
| `esp32sys/task.h` | `Task`: a FreeRTOS task with `start( Configuration )`, `stop()`, `pause()`, `resume()` |
| `esp32sys/mutex.h` | `Mutex`, `LockGuard`, `BinarySemaphore` |
| `esp32sys/queue.h` | `Queue<T>`: a FreeRTOS queue of trivially copyable values |
| `esp32sys/eventsink.h` | `EventSink<T>`: where a message source posts its events |
| `esp32sys/eventdispatcher.h` | `EventDispatcher<T>`: an `EventSink` that queues events and calls a handler on a task of its own |
| `esp32sys/timeout.h` | `WaitForever`, and the conversion of millisecond timeouts to ticks |

ESP-IDF 6.1 is the minimum version. It depends on the `cppcore` library,
which its `idf_component.yml` fetches from git: the component manager needs
access to that repository.

## Adding it to an application

Add the component's directory, for example in the project's
`CMakeLists.txt`:

```cmake
set(EXTRA_COMPONENT_DIRS "local_components/esp32lib/esp32sys")
```

or as a `path:` dependency in `main/idf_component.yml`. Headers are included
through the component's directory: `#include "esp32sys/task.h"`.

The component doesn't assume a FreeRTOS tick rate. Applications should still
set `CONFIG_FREERTOS_HZ=1000`: at ESP-IDF's default of 100 Hz,
`pdMS_TO_TICKS()` rounds any wait under 10 ms down to no wait at all.

## Timeouts

Every timeout is in milliseconds, with `esp32sys::WaitForever` for "until it
happens". Only the FreeRTOS wrappers (`Queue`, `BinarySemaphore`, `Task`)
convert them to ticks, rounding up, so a non-zero timeout never becomes 0
ticks.

## Events

A component that delivers messages (a CAN frame, a GNSS fix) is a message
source: its driver callbacks and ISRs only turn driver data into an event and
post it to an `EventSink<Event>` that the application supplies when it
starts the component. The component owns no queue.

The usual sink is an `EventDispatcher`. It queues each event and calls a
handler with it on a task of its own, so the application chooses the task's
priority, core and stack size, and the queue length:

```
driver callback ──► EventSink::post() ──► queue ──► dispatcher task ──► handler
```

`post()` is safe from both a task and an ISR. Event types that own memory
define `void dispose()`, which the dispatcher calls once for each event,
after the handler returns or when it discards an event that was never
delivered. `dropped()` counts the events refused because the queue was full.

```cpp
#include "esp32sys/eventdispatcher.h"

struct Reading
{
    uint32_t value;
};

static esp32sys::EventDispatcher<Reading> readings( 16 );

void start_readings()
{
    readings.start( { .handler  = []( const Reading& reading ) { ESP_LOGI( "app", "%" PRIu32, reading.value ); },
                      .settings = { .priority = 5 } } );
}

// From a task or an ISR
void on_reading( uint32_t value )
{
    readings.post( { .value = value } );
}
```

## A task

```cpp
#include "esp32sys/task.h"

static esp32sys::Task blink;

void start_blink()
{
    blink.start( { .function    = []( void* ) { toggle_led(); },
                   .interval_ms = 500 } );
    blink.resume();
}
```

## Design and tests

The conventions every class follows, and why, are in
[docs/DESIGN.md](docs/DESIGN.md). On-target Unity tests are in `test/`,
tagged `[esp32sys]`.

## Licence

GPL-3.0-or-later; see [LICENSE.md](LICENSE.md).
