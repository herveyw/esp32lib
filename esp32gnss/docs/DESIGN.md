# esp32gnss design

esp32gnss reads a GNSS receiver's NMEA on a UART and turns it into events:
one `GnssFix` per epoch (one position solution) and, optionally, one
`SatelliteView` per set of satellites in view. An optional receiver setup
finds the receiver at whatever serial rate it is and brings it to a wanted
serial rate, update rate and sentence set (`SkyTraqSetup` for SkyTraq
receivers). What was measured on the SkyTraq SUP500F is at the end of this
document, *Findings: SkyTraq SUP500F*. Not built yet: PPS-to-UTC.

## Principles

- **Generic core, vendor edges.** NMEA in, fixes out, for any receiver.
  Vendor-specific configuration (SkyTraq's binary protocol first; u-blox UBX
  could follow) stays separate from the NMEA side, so a receiver that only
  speaks NMEA works with the core alone.
- **An event source:** fixes and views are posted to the application's
  `esp32sys::EventSink`s, so the application chooses the task, priority and
  queue that handle them.
- **Testable without a receiver.** The parser is plain C++ over bytes, with
  no ESP-IDF, tested on the host against sentences recorded from real
  receivers.
- **Honest data.** Validity comes from the receiver's status fields, never
  from values looking plausible: before it has satellite time a receiver
  reports its own clock (a SUP500F starts from 28 June 2006) and zero
  positions. UTC is only marked trustworthy when it is (`utc_trusted`, always
  false until the leap-second work is done).

## Structure

```
UART ──► reader task ──► ReceiverStream ─┬─► NmeaReader ──► FixAssembler ──► fix sink
                                         │              └─► ViewAssembler ──► view sink (optional)
                                         └─► ReceiverSetup (optional) ──► UART (requests, serial rate)
```

| Part | Where | Does |
|---|---|---|
| `Gnss` | public, `gnss.cpp` | Installs the UART driver, runs the reader task, posts events, publishes the statistics and the receiver's status |
| `ReceiverSetup`, `ReceiverPort`, `ReceiverStatus` | public, portable (`receiversetup.h`) | The vendor-neutral interface between the reader and a receiver setup |
| `SkyTraqSetup` | public, portable | Detection, configuration and supervision of a SkyTraq receiver |
| `ReceiverStream` | private, portable | The work on one read: feeds the setup and the parser, passes fixes and views on, keeps the counters |
| `SkyTraqReader` | private, portable | SkyTraq binary frames from the byte stream |
| `SkyTraqMessage` | private, portable | The SkyTraq requests, framed |
| `NmeaReader` | private, portable | Bytes to checked sentences: framing (`$` to `*hh`), checksum, counts of errors |
| `NmeaSentence` | private, portable | One sentence split into fields, with helpers that parse coordinates, times, dates and numbers |
| `FixAssembler` | private, portable | The sentences of one epoch to a `GnssFix` |
| `ViewAssembler` | private, portable | GSV sequences and GSA to a `SatelliteView` |

The portable parts include nothing from ESP-IDF or FreeRTOS, so the same
sources build for the ESP32 and for the host tests. Moving the per-read work
into `ReceiverStream` lets the host tests drive the whole chain, setup
included, against a simulated receiver. An application sees only `Gnss`,
`GnssFix`, `SatelliteView`, `GnssStatistics` and the setup interface. Each
is fixed-size, with no allocation while running (`SkyTraqSetup` allocates
its state once, when constructed).

## The reader task

The component owns one task, an exception to the rule that message sources
own none. ESP-IDF's UART driver has no per-message callback, only its event
queue and `uart_read_bytes()`, so something must block on the UART. The
alternative, a `process()` the application calls from its own task, kept the
rule but put the same loop in every application. The task's core, priority
and stack come from `Configuration::settings`, so the application still
chooses them.

Each run waits up to 100 ms for one byte, then takes whatever else the
driver has buffered, stamps it with `esp_timer_get_time()`, and feeds it to
the stream byte by byte. Waiting for a single byte, rather than for a full
buffer, keeps an epoch at 10 Hz from waiting most of its own period. Each
sentence takes the time stamp of the read that brought its `$`, and an epoch
takes its first sentence's. The driver's RX FIFO threshold is lowered from
120 bytes to 32, which bounds how late a burst's bytes are read to 32
character times (33 ms at 9600 baud, 3 ms at 115200). Events are posted
without waiting; a sink that is full refuses them, and they are counted.

The UART driver buffers 4 KB, 350 ms at 115200 baud. There is no transmit
buffer: requests are under 24 bytes, one at a time, and fit the hardware
FIFO.

## Receiver setup

A receiver setup (`ReceiverSetup`) brings the receiver to a wanted state and
keeps it there. It is the vendor edge: `Gnss` knows nothing of SkyTraq, and
reads any NMEA receiver without one.

- **The calls.** The stream passes the setup every byte (`receive()`), every
  checksum-valid sentence's type (`sentence()`), and calls `tick()` after
  every read, with or without data. Only `tick()` uses the port, after the
  read's bytes have all been passed on, so a change of serial rate never
  leaves bytes read at the old rate still to be passed on.
- **The port.** `ReceiverPort` is what a setup may do to the UART: change
  its rate (wait for pending output, change, discard unread input) and
  write. The stream wraps it so a rate change also discards the partial
  sentence read at the old rate, without counting it as an error.
- **Its status.** `Gnss::receiver_status()` gives the serial rate, update
  rate, firmware version, the last failed request and the state (None,
  Detecting, Configuring, Running, Degraded), copied under the statistics
  lock after each read. `Gnss` logs each change: the setup is portable and
  can't log.
- **Statistics.** Errors seen while the setup searches its first pass of
  serial rates (reading at the wrong rate makes them) are counted in
  `search_errors`, not in the usual counters; after a full pass without
  success they count normally, so a bad link stays visible.

### SkyTraqSetup

Settings go to the receiver's SRAM, never its flash, so they are made again
after it loses power. The sentence set is fixed by the parser: GGA and RMC
every epoch, GSA and GSV once a second, GLL, VTG and ZDA off. The protocol
and what was measured on the SUP500F are in *Findings: SkyTraq SUP500F*,
at the end of this document.

**Requests.** One is outstanding at a time. It succeeds on an ACK carrying
its ID (and, for a query, the response), fails on a NACK, and is sent again
after 1 s without either, three attempts in all. Requests sent without
expecting a reply ("blind") are spaced 1 s apart. Every change of state or
serial rate resets the binary reader, the sentence count and the silence
timer.

**Detecting.** Candidates in order: the wanted rate, the port's starting
rate, then 115200, 38400, 57600, 19200 and 4800. At each, it sends a
version query and listens for 1.2 s; a valid frame or two valid sentences
accept the rate. After a full pass without success it sets the port to the
wanted rate and, blind, asks for 1 Hz and then for the starting rate: this
brings back a receiver that hears at the wanted rate but can't be read
there, including after an ESP32 reset.

**Configuring**, at the detected rate:

1. **Version.** Without a reply, either the receiver can't hear (a loose TX
   wire) or its output exceeds the serial rate and replies queue behind it
   for seconds. Once, blind, it asks for 1 Hz and for GLL, VTG and ZDA off,
   then stays quiet for 20 s so the queue drains, and asks again. Still no
   reply: Degraded. A NACK proves the receiver hears; it carries on.
2. **Serial rate**, if it isn't the wanted one and no failed change is
   remembered. Lowering it first sets 1 Hz. It sends the change once; on an
   ACK or 1 s without a reply it changes the port and verifies (a frame or
   two sentences within 1.5 s). If that fails it remembers the failure and,
   still at the new rate, asks blind for 1 Hz and the old rate, then changes
   the port back and verifies there; failing that too, Detecting. The memory
   is cleared by the Degraded retry, by `begin()` and by a confirmed change.
3. **Sentences**, before the update rate, so the extra sentences are off
   before epochs speed up.
4. **Update rate**: the wanted one, or 1 Hz if the serial rate can't carry
   it (or all seven default sentences, when step 3 failed). Then it queries
   the rate, which becomes the supervision baseline.

**Running** if the serial rate and the confirmed update rate are the wanted
ones and steps 3 and 4 were accepted; otherwise **Degraded**.

**Silence.** In Configuring, Running and Degraded, no sentence and no frame
for 3 s means Detecting (a serial rate change has its own verification
instead). It is checked before request timeouts, so a receiver that restarts
as a request is sent goes to Detecting, not to Degraded. A receiver that
restarts at 9600 is found again within 8 s.

**Supervision.** Every 10 s it queries the update rate: a change from the
baseline means Configuring. A GLL, VTG or ZDA sentence in Running means the
sentence settings were lost (a restart when the wanted rates are the
defaults): Configuring, at most once a minute. Degraded retries Configuring
every 60 s.

**Why this shape.** Whatever fails, NMEA the receiver still sends keeps being
read, so fixes keep arriving; no failure disturbs reception more than once
per retry period. `start()` never waits on the receiver: the setup runs on
the reader task.

## Epochs and fixes

A receiver reports each epoch in several sentences carrying the same time.
`FixAssembler` takes GGA (position, quality, satellites, altitude, HDOP) and
RMC (status, date, speed, course), and a change of time starts a new epoch.
When an epoch has both its GGA and its RMC, it emits one fix; the order
within the epoch doesn't matter. An epoch that ends without both is counted,
not emitted. GSA has no time, so the fix type comes from the latest GSA,
which a receiver may send after the epoch it belongs to. Time keeps its
milliseconds, because a receiver can report a fractional epoch time at its
first fix.

## Satellite views

A receiver lists the satellites in view over several GSV sentences ("1 of
3", "2 of 3", ...), one sequence per constellation. `ViewAssembler` collects
complete sequences, and records the used satellites and DOP values from GSA.
A view is complete at the first non-GSV sentence after the GSV sentences, or
when a sequence starts for a constellation the view already has. A sequence
with a part missing, out of order or interrupted is dropped and counted;
the view keeps the other complete sequences. Satellites are marked used by
number, which is ambiguous when two constellations both number from 1 (NMEA
4.10); a GPS-only receiver can't hit this.

## Two sinks and a query

Fixes go to the required `EventSink<GnssFix>`, views to an optional
`EventSink<SatelliteView>` (none given: no views), and the counters are read
with `statistics()`.

- **Not one variant event:** every consumer would then copy and skip the
  other type, and a view (16 satellites) is far bigger than a fix.
- **Not a query for the view:** it would need a lock between the reader task
  and the caller, and the caller couldn't tell when a view is new.
- **Statistics are a query:** they are counters that only grow, so reading
  them under a short lock has neither problem.

`GnssFix` and `SatelliteView` are trivially copyable and pass through queues
by value. Fields the receiver left empty are zero, and flags (`has_position`,
`has_date`, `position_known`, `tracked`) say which values are real.

## Lifecycle

`start()` checks the configuration (a sink and an RX pin are required; a
setup also needs a TX pin and must be `valid()`), installs the UART driver,
resets the parser and statistics, begins the setup, and starts the reader
task; a failure leaves the UART uninstalled. `stop()` stops the task and
uninstalls the driver; when it returns, nothing more is posted and the sinks
and the setup may be destroyed. The receiver is left as configured.

## Findings: SkyTraq SUP500F

Measured on the Autosport Labs GPS bolt-on stacked on an ESP32-CAN-X2,
15–17 November 2026, with `CANRideFirmware`'s temporary echo (`gpstest.cpp`).

- **Defaults:** 9600 baud, 8N1, one epoch per second. Sentences, all with the
  `GP` talker: `GGA`, `GLL`, `GSA`, `GSV` (only once satellites are in view),
  `RMC`, `VTG`, `ZDA`.
- **Before it has satellite time** it runs its own clock from a default of
  28 June 2006, about 11:59:47 at power-up, and reports empty or zero
  fields:

  ```
  $GPGGA,115949.000,0000.0000,N,00000.0000,E,0,00,0.0,0.0,M,0.0,M,,0000*6C
  $GPGSA,A,1,,,,,,,,,,,,,0.0,0.0,0.0*30
  $GPRMC,115949.000,V,0000.0000,N,00000.0000,E,000.0,000.0,280606,,,N*7D
  $GPVTG,000.0,T,,M,000.0,N,000.0,K,N*02
  $GPZDA,115949.000,28,06,2006,00,00*5F
  $GPGLL,0000.0000,N,00000.0000,E,115949.000,V,N*40
  ```

  So validity comes from the status fields (`RMC` `V`/`A`, `GGA` quality,
  `GSA` mode), never from the time or date looking plausible.
- **Time before position:** the correct date and time appear as soon as one
  satellite is tracked, before there is a fix.
- **No week-rollover problem:** the date is correct (2026), not ~19.6 years
  early.
- **Leap second: UTC runs 1 s fast after a cold start.** The firmware's
  built-in GPS–UTC offset is out of date until the satellites' UTC data
  arrives (broadcast every 12.5 minutes); in the one measurement, about 6–7
  minutes after the fix, the reported time stepped back by exactly 1 s.
  Before that, each epoch's sentences arrive ~0.7 s *before* the labelled
  second (by an NTP-synchronised clock); after it, ~0.3 s after it. A backup
  battery on VBAT should keep the offset across power-ups (untested).
- **First fix:** a cold start (no backup battery) reached a 3D fix in about a
  minute near a window, 4 satellites at first, 8–9 with HDOP ~1.4 after 15
  minutes, signals 33–41 dB-Hz. Indoors in a basement: 2 satellites at 17–32
  dB-Hz, time but no fix. At the first fix one `GGA` carried a fractional
  epoch time (`214832.437`) before the epochs settled on whole seconds, so
  the parser keeps milliseconds.
- **SBAS:** it uses WAAS when it can: `GGA` fix quality 2, alternating with 1.
- **GSV before an almanac** reports elevation and azimuth 0 for every
  satellite (`$GPGSV,1,1,02,20,00,000,32,14,00,000,27*78`); only the SNR is
  meaningful then.
- **PPS:** a rising edge each second once it has a fix, ~55 ms wide. At
  9600 baud the `GGA` line ends 245–330 ms after the rising edge (it varied
  between sessions, steady within one), so the parser takes the epoch's
  time from the sentence, not from a fixed delay after PPS. The pulse
  marks the second's edge, not which second it is: before the leap-second
  correction the `GGA` follows the pulse by the same time, only labelled
  1 s too high.
- **Binary protocol:** SkyTraq's application note AN0003, *Binary Messages of
  SkyTraq Venus 6 GPS Receiver*, version 1.4.19 (26 October 2011), from
  [SparkFun's copy](https://cdn.sparkfun.com/datasheets/Sensors/GPS/AN0003_v1.4.19.pdf)
  (SkyTraq's copyright, so not committed). The SUP500F is taken to be a Venus
  6 module in its listings (they refer to the Venus634 datasheet), but the one
  measured behaves like the newer Venus 8 (AN0028 1.4.39, *Binary Messages of
  SkyTraq Venus 8 GNSS Receiver*): it accepts 25 and 50 Hz. What was measured
  is in *Measured for the configuration*, below.
  - **Frame:** `A0 A1`, a 2-byte payload length, the payload (message ID, then
    body), an XOR checksum of the payload bytes, `0D 0A`; big-endian.
  - **Replies:** every request gets an ACK (`0x83`) or NACK (`0x84`) carrying
    the request's message ID.
  - **Serial port (`0x05`):** `05 <port 0> <code> <attributes>`; codes 0–5 are
    4800, 9600, 19200, 38400, 57600 and 115200 baud.
  - **Update rate (`0x0E`):** `0E <Hz> <attributes>`; 1, 2, 4, 5, 8, 10 or
    20 Hz (some of these need firmware kernel 1.6.0). 4–10 Hz need at least
    38400 baud, 20 Hz 115200. Query: `0x10`, answered by `0x86`. Measured: 3 Hz
    refused; 5, 10, 20, 25 and 50 Hz accepted.
  - **NMEA sentences (`0x08`):** `08 <GGA> <GSA> <GSV> <GLL> <RMC> <VTG>
    <ZDA> <attributes>`, each an interval of 0–255, 0 = off. The notes give
    the unit as seconds; measured, `GGA` and `RMC` count epochs and `GSA` and
    `GSV` seconds.
  - **1PPS mode (`0x3E`):** off, on with a 3D fix, or on with one satellite;
    query `0x3F`, answered by `0xB6`. Measured, this doesn't hold: setting 1
    or 2 is acknowledged but the query still answers 0, and pulses came once a
    second during a steady fix (none in some shorter windows with a fix).
  - **Attributes:** 0 = SRAM only, 1 = SRAM and flash.
- **Power cycle without a backup battery:** SRAM settings are lost: 9600
  baud, 1 Hz, all seven sentences, the 2006 clock (3 December 2026).

### Measured for the configuration

SUP500F on the ESP32-CAN-X2, kernel 2.2.0, ODM 1.7.27, revision 12 May 2015,
no backup battery (3 December 2026, local time), through a throwaway serial bridge. All
settings written to SRAM.

| Question | Result |
|---|---|
| 10 Hz | accepted; `GGA` and `RMC` every 100 ms |
| Other rates | 3 Hz refused; 5, 20, 25 and 50 Hz accepted (output counted at 5 and 20) |
| `GGA`, `RMC` interval | counts epochs: 5 gives 2 a second at 10 Hz, 1 a second at 5 Hz |
| `GSA`, `GSV` interval | counts seconds: 1 gives once a second at 1, 10 and 20 Hz; 10 gives once in 10 s |
| `0x05` ACK | sent at the old rate, then the receiver switches |
| ACK and NACK message ID | the request's; a bad baud code or rate is refused with a NACK |
| Reply delay | 3–17 ms at 115200; 180–560 ms at 9600 with default or 1 Hz output |
| Reply inside an NMEA sentence | none in 40 requests at 10 Hz |
| Output at 10 Hz | `GGA` 77, `RMC` 72, `GSA` 46, `GSV` 67 bytes each: about 1.75 kB/s; complete at 38400 |
| 10 Hz at 9600 (over capacity) | about half the epochs lost, every sentence received intact; replies queue behind the output, arriving 4 s to more than 8 s late, so later requests see earlier replies. A blind `0x0E` for 1 Hz takes effect, and replies were prompt again 20 s later (not timed more closely) |
| Power cycle, no battery | back to 9600, 1 Hz, all seven sentences, clock at 28 June 2006 |

Not measured: what a backup battery preserves; how `GLL`, `VTG` and `ZDA`
intervals count (they are turned off).

### Measured: binary output

The same receiver, through a serial bridge, with a 3D fix (6 SVs), at
115200 and 10 Hz (14 December 2026). Run twice, with the same result.

| Question | Result |
|---|---|
| `0x09` type 2 (binary), SRAM | no reply: neither ACK nor NACK, though the `0x0E` before it and the `0x11` after it were ACKed |
| Output after it | NMEA unchanged (`GGA` and `RMC` at 10 Hz) |
| `0x11` navigation data interval 1 | ACKed, but no `0xA8` (navigation data) in over a minute |

So this receiver has no binary navigation data, and with it no Doppler
vertical velocity: AN0003, its version of the protocol, describes none. A
vertical speed has to come from the `GGA` altitude's rate of change, which
needs smoothing. Newer SkyTraq firmware (AN0028, Venus 8) sends `0xA8`
with ECEF velocity.
