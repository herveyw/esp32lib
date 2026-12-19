# esp32sys design

esp32sys isn't a wrapper for one ESP32 capability. It is the small
foundation the other components are built on: FreeRTOS's primitives with
ownership made explicit, and one event pattern that every message source
uses. What holds it together is a set of conventions, and each class is
there because a component or application needed that convention in code.

| Header | Classes | Role |
|---|---|---|
| `timeout.h` | `WaitForever`, `to_ticks()` | The one place milliseconds become ticks |
| `mutex.h` | `Mutex`, `LockGuard`, `BinarySemaphore` | Locking and signalling |
| `queue.h` | `Queue<T>` | Values passed between tasks and ISRs |
| `task.h` | `Task` | A FreeRTOS task with a lifecycle |
| `eventsink.h` | `EventSink<T>` | Where a message source posts |
| `eventdispatcher.h` | `EventDispatcher<T>` | The usual sink: a queue and a task calling a handler |

## Conventions

These are the parts of the design that every class follows, and that
components built on esp32sys follow too.

### Thin, owning wrappers

Each class owns one FreeRTOS object: it creates the object in its
constructor (or `start()`), deletes it in its destructor, and can't be copied
or moved, because a copy would mean two owners. The classes don't hide
FreeRTOS's behaviour: a `Queue` is a FreeRTOS queue with the same blocking
and ordering, and the documentation says which FreeRTOS call each method
makes where that matters.

### Failures are values

There are no exceptions on the ESP32, so a constructor can't fail visibly.
A class whose constructor creates a FreeRTOS object (`Queue`, `Mutex`,
`BinarySemaphore`) reports a failed creation with `valid()`, and every
method on an invalid object does nothing and returns a failure. Owners check
`valid()` in their `start()` and fail there. `LockGuard` asserts it, since a
mutex that locks nothing would silently remove the protection it exists
for. Every other operation returns `bool`, `std::optional` or `esp_err_t`;
none aborts on misuse.

### Timeouts in milliseconds

Every timeout in the public API is in milliseconds, with `WaitForever` for
"until it happens". Ticks never appear: their length depends on
`CONFIG_FREERTOS_HZ`, which the library doesn't choose. `to_ticks()` is the
only conversion, and only the classes that wait in FreeRTOS (`Queue`,
`BinarySemaphore`, `Task`) call it; anything that passes a timeout on passes
the milliseconds. It rounds up, so a non-zero timeout is never 0 ticks, which
`pdMS_TO_TICKS()` gives for anything under one tick (under 10 ms at 100 Hz).
It also maps `WaitForever` to `portMAX_DELAY`, and keeps a long finite
timeout just below it.

### Task and ISR context

There are two rules, depending on the layer:

- **Direct wrappers keep FreeRTOS's split.** `Queue` and `BinarySemaphore`
  wrap types that have separate task and ISR functions, so they have
  separate methods too: `send()` and `send_from_isr()`, `give()` and
  `give_from_isr()`. An ISR method reports "higher-priority task woken" for
  the caller's `portYIELD_FROM_ISR()`, as FreeRTOS's documentation describes.
  A task method returns a failure when it is called from an ISR (checked with
  `xPortInIsrContext()`), so a call from the wrong context is caught rather
  than corrupting the scheduler.
- **Classes above them have one method for both.** `EventSink::post()` is
  called from driver callbacks, which may be ISRs or tasks depending on the
  driver. It checks its context itself, and in an ISR it requests the task
  switch itself. This relies on two ESP-IDF guarantees: the context check is
  cheap (it reads the core's interrupt nesting count), and
  `portYIELD_FROM_ISR()` may be called anywhere in an ISR (it only sets a
  "switch on exit" flag). Callers never handle a "task woken" flag.

### Configuration structs

Anything with settings is started with a plain `Configuration` struct passed
to `start()`, never with setters, so settings can't change on something
already running. Every member has a default, and callers use designated
initializers, naming only what they change. `Task::Settings` (core,
priority, stack size) is the shared piece: every class that owns a task,
here or in another component, takes one, so the application always chooses
how the task is created.

## Task

A `Task` is a loop that calls one function, with explicit states:

- `start()` creates the FreeRTOS task **paused**, so an owner can finish
  setting up before anything runs, and `resume()` starts the calls.
- After each call it waits `interval_ms`, then checks for a pause or stop
  request. A request takes effect between calls, never in the middle of one,
  so the function never sees itself interrupted. With an interval of 0 the
  function must block on something itself, with a finite timeout, so a
  request is noticed.
- `stop()` makes the task leave its loop and delete itself; `start()` can
  then create it again, with a new configuration.
- `pause()`, `resume()` and `stop()` can be called from the run function: they
  then return at once and the request takes effect when the run returns,
  because waiting there would deadlock. From another task, `pause()`,
  `resume()` and `stop()` wait until the task has reached the state; the
  `_nowait` forms don't, for callers that mustn't block (such as a callback
  on another library's task).
- The task's state is an atomic it writes; the handle is guarded by a mutex.
  The waiting forms poll every 50 ms, a known cost.

The destructor stops the task, so an owner declares its `Task` last: it is
then destroyed first, before anything the run function uses.

## The event pattern

Components that produce **messages** (data someone must take: a CAN frame,
a GNSS fix) are message sources. A source doesn't own a queue or a task: its
driver callbacks turn driver data into an event and post it to one
`EventSink<T>`, given in its start `Configuration` and detached by its
`stop()`. The application decides what the sink is.

```
driver callback ──► EventSink::post() ──► queue ──► dispatcher task ──► handler
```

Why a sink rather than a queue or a callback:

- **One consumer per message.** Each message has one owner, which sees the
  stream in order and feels back-pressure (a full queue, a drop count). With
  several receivers, nobody owns a message.
- **The application chooses the threading.** The source runs in a driver
  callback, often an ISR, where a handler can't run. The sink moves the
  message to a task whose priority, core and queue length the application
  chooses, not the component.
- **It can be replaced.** A test can pass a sink that records messages, and
  an application can drain a plain queue in its own loop, with no change to
  the source.

**Notifications** (something happened, and the state can be queried) and
**requests** (a read needing a reply) aren't messages: components deliver
them as callbacks in their `Configuration`.

### Ownership

When `post()` returns true, the sink owns the event and anything it holds;
when it returns false, nothing was taken and the caller still owns it. Events
pass through FreeRTOS queues, which copy bytes, so an event type must be
trivially copyable and can't have a destructor. A type that owns a resource
(a pointer to a malloc'd payload) releases it in a member `dispose()`
instead. The dispatcher calls it exactly once per event: after the handler
returns, or when the event is discarded undelivered (by `purge()` or the
destructor). `cppcore::is_disposable_v` detects the member, so plain values
need nothing. `dispose()` is a convention, not a virtual base, because a
virtual function would make the type non-trivially-copyable.

### EventDispatcher

`EventDispatcher<T>` is an `EventSink<T>` built from a `Queue<T>` and a
`Task`: `post()` queues the event, and the task takes events one at a time,
in order, and calls the handler. Its task waits on the queue with a poll
timeout (never `WaitForever`), so `pause()` and `stop()` take effect even when
nothing arrives. A full queue refuses the event and counts it in
`dropped()`. Events can be posted before `start()`; they are delivered once
it runs. `stop()` leaves queued events queued, and `purge()` disposes of
them, so an owner can make sure events from one run aren't delivered after
the next `start()`.

## What isn't here

- **No locking in ISRs:** FreeRTOS mutexes can't be used from an ISR.
  Spinlocks (`portMUX_TYPE`) are used directly where an ISR shares state.
- **No queue of owning objects yet:** `Queue<T>` copies bytes, so
  `std::unique_ptr` can't pass through it. `OwningQueue` and a byte ring
  buffer are not provided yet.
