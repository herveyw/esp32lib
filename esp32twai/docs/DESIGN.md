# esp32twai design

esp32twai turns ESP-IDF's TWAI (CAN) node driver (`esp_twai_onchip.h`) into an event source: each received frame becomes a
`TwaiMessage` posted to the application's `esp32sys::EventSink`. It also
sends frames.

## Types

| Type | What it is |
|---|---|
| `TwaiMessage` | One classic CAN frame by value: the driver's header (ID, DLC, flags, timestamp), up to 8 data bytes, and the transmit queue priority |
| `TwaiAcceptFilter` | Up to 16 inclusive ID spans; empty accepts every frame |
| `ITwai` | The interface: `start()`, `stop()`, `pause()`, `resume()`, `send()`, `set_accept_filter()`, `print_can_info()`, and the `Mode` and `Configuration` they take |
| `Twai` | The implementation on ESP-IDF's node driver |
| `TwaiReceiver` | An optional receive pipeline over an `ITwai`: its own queue and task, the accept filter kept across runs, the dropped-frame count |

`TwaiMessage` and `TwaiAcceptFilter` are trivially copyable, so they pass
through queues and are stored by value. A message keeps its three length
fields in step (the driver's DLC code, the bytes held, and the length the
DLC stands for), because the driver refuses a frame where they disagree. A
received DLC code above 8, legal in classic CAN, is lowered to 8.

`ITwai` exists so something other than the chip's controller can be the
source: an application's mock that generates frames without a bus, or
another controller such as an external MCP2515. It is a pure interface:
only pure virtual methods and the types they take, with no data members or
implementation, so an implementation depends on nothing but the contract.
Each implementation keeps its own state (the accept filter, the sink).

Each type has its own header: `twaimessage.h`, `twaiacceptfilter.h`
(with `TwaiIdSpan`), `itwai.h`, `twai.h` and `twaireceiver.h`. `twai.h`
includes the first three, so an application using `Twai` includes only it;
an implementation of `ITwai` includes `itwai.h`. `twai.h` doesn't include
`twaireceiver.h`, so an application that only wants `Twai` doesn't get
`EventDispatcher`.

## Receiving

```
TWAI RX ISR ──► accept filter ──► EventSink::post() ──► (application's queue and task)
```

The receive callback runs in the driver's ISR. It reads the frame into a
`TwaiMessage` on its stack, applies the accept filter, and posts the message
to the sink. It does nothing else: it doesn't allocate, block or log. The
sink's `post()` requests any task switch itself, so the callback returns
false to the driver. `Twai` owns no task or queue, so the application chooses
the task, priority, core and queue length (usually with an
`esp32sys::EventDispatcher`).

The callback finds its object through the driver's `user_ctx` pointer, so
the design allows one `Twai` per controller.

### The accept filter is in software

The original ESP32 has one acceptance mask, which can't express a list of
IDs, so the filter is checked in the ISR after the frame is read. A refused
frame never reaches the sink, which keeps it out of the application's queue
(the expensive part). The check is a short loop over the spans, safe in an
ISR. Only the ID is compared: a standard and an extended frame with the same
numeric ID are treated alike. `set_accept_filter()` replaces the filter
while running or paused, without losing frames.

The controller's hardware filter isn't used for exclusion: applications
change the software filter at run time instead.

### The ISR lock

Disabling a node doesn't wait for its ISR: `twai_node_disable()` calls
`esp_intr_disable()`, which only reroutes the interrupt, so the ISR can still
be running on the other core. The ISR therefore reads the filter and the
sink under a spinlock (`_isr_lock`) that `set_accept_filter()` and `stop()`
also take. The ISR never sees a half-written filter, and once `stop()` has
cleared the sink under the lock, nothing more is posted: the sink may be
destroyed when `stop()` returns. Deleting the node does wait for the ISR:
`esp_intr_free()` from another core runs on the owning core through an IPC
call.

## The receive pipeline (TwaiReceiver)

`Twai` leaves the queue and task to the application, and every application
then wires the same pieces together: an `ITwai`, an
`esp32sys::EventDispatcher<TwaiMessage>` as its sink, and a frame handler.
`TwaiReceiver` is that wiring, once:

```
ITwai source ──► TwaiReceiver's EventDispatcher (queue, task) ──► handler
```

- **It takes an `ITwai&`**, so the source can be `Twai`, an application's
  mock or another controller. The application owns the source, which must
  outlive the receiver: the receiver's destructor stops it.
- **It owns the dispatcher**, built with the queue length given to the
  constructor (the queue is allocated then, so the length isn't a `start()`
  setting).
- **One receiver per source.** While it is used, only the receiver calls
  the source's `start()`, `stop()` and `set_accept_filter()`; the
  application may call `send()`, `pause()`, `resume()` and
  `print_can_info()` on the source directly. The receiver has no `send()`,
  so a listen-only application can't transmit through it.

**Start.** Rejected, changing nothing, if started or without a handler.
Then the dispatcher first, so the source has somewhere to post from its
first frame; then the source, with the configuration's mode and pins, the
dispatcher as sink, and the kept accept filter (none in `Mode::SelfTest`,
so a self-test frame comes back whatever the filter). If the source fails,
the dispatcher is stopped again: a failed `ITwai::start()` leaves no node,
so the receiver is back where it was and `start()` can be retried.

**Stop.** The source first: once `ITwai::stop()` returns nothing more is
posted, even from an ISR on the other core. Then the dispatcher, which
waits for the handler in progress. Then the frames still queued are
discarded, so the next run never delivers this run's frames. When `stop()`
returns the handler isn't running, so whatever it captures may be released;
for the same reason it must not be called from the handler, or while
holding a lock the handler takes.

**The accept filter is kept across runs.** `ITwai::set_accept_filter()`
refuses a stopped node, and `start()` takes the filter in its
`Configuration`, so an application that changes the filter at run time
would otherwise keep its own copy. The receiver accepts a filter at any
time: while started it is applied to the source first and kept only if the
source takes it, so the kept filter is the one in use; while stopped, or
in a self-test run, it is kept for the next start.

**The dropped-frame count** is the dispatcher's, since construction,
across runs.

### Why it owns a task and queue

The library's components post messages to a sink the application owns, and
own no task or queue. `Twai` keeps that rule. `TwaiReceiver` is an optional
layer above it, the application's half of the wiring packaged once: an
application that wants its own sink, or several consumers, uses `Twai`
directly. A receiver that took an `EventDispatcher&` the application owns
would keep the letter of the rule, but split one object's lifetime and start
order across two owners, which is what the class exists to hide.

### Reference wiring

An application that connects `Twai` to its own sink has to get the same
things right. `twaireceiver.cpp` is written to be read for that: a comment
at each step says why it comes where it does.

### Its configuration mirrors ITwai's

`TwaiReceiver::Configuration` repeats `ITwai::Configuration`'s `mode`,
`rx` and `tx`, and adds the handler, the dispatcher's poll timeout and its
task settings. The other two `ITwai` members, the sink and the accept
filter, are the receiver's own. Nesting an `ITwai::Configuration` instead
would leave two members that look settable and are ignored. So a member
added to `ITwai::Configuration` is added to the receiver's too and passed
on by `start()`; the comments on both structs say so.

## Lifecycle

| State | Entered by | Node |
|---|---|---|
| Stopped | construction, `stop()` | none |
| Running | `start()`, `resume()` | created and enabled |
| Paused | `pause()` | created, disabled |

- `start()` creates the node from its `Configuration` every time, and
  `stop()` deletes it, so a restart always applies the configuration it is
  given (mode, pins, filter, sink). A failed `start()` leaves the node
  stopped.
- `pause()` and `resume()` keep the node and its configuration. Frames on
  the bus while paused are lost; frames queued for transmit are sent after
  `resume()`.
- A call in the wrong state returns `ESP_ERR_INVALID_STATE` and changes
  nothing.
- **`Twai` tracks its own state** rather than asking the driver. ESP-IDF
  6.1's driver records a disabled node as bus-off (`_node_disable()` stores
  `TWAI_ERROR_BUS_OFF`, and `_node_enable()` accepts any node in that
  state), so the driver can't tell the two apart. For the same reason
  `resume()` isn't a way out of BUS_OFF: that is `twai_node_recover()`, not
  done yet. `stop()` still works on a bus-off node. Only modes that transmit
  can go bus-off; `Mode::ListenOnly` never does.
- The calls aren't thread-safe: the caller serialises them (one task, or its
  own lock). They may come from either core; the ISR runs on the core that
  called `start()`.

## Modes

`Mode` is fixed for a run:

- **`ListenOnly`** receives only. It never transmits or acknowledges, so it
  can't disturb the bus; `send()` returns `ESP_ERR_NOT_SUPPORTED`.
- **`Normal`** receives, transmits and acknowledges.
- **`SelfTest`** sets the driver's self-test and loopback flags: a transmit
  succeeds without an acknowledgement, and the frame sent is also received.
  On the ESP32 the frame still arrives through the RX pin, so the pins (and a
  transceiver's loopback, if it has one) are part of the path tested. The
  component's tests tie TX and RX to one GPIO for this.

## Sending

The driver keeps pointers to a frame and its data until the frame is done,
which may be after `send()` returns. So `send()` copies the frame into one of
a fixed set of slots that `Twai` owns, and the transmit-done ISR frees the
slot, sent or not. A bitmask of free slots is guarded by the same ISR lock.
There are more slots than the driver's queue depth (5), so the driver's
queue fills first and `send()`'s timeout is what limits a caller. `stop()`
frees the slots only after the node is deleted.

## Fixed for now

The bit rate (500 kbit/s), the transmit queue depth (5) and the controller
(0) are fixed, and frame timestamps are off. They may become
`Configuration` members.
