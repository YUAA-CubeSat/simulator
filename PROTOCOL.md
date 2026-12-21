# ADCS binary protocol v1

This is the shared simulator ↔ YUAA development board ↔ OBC wire contract.
It replaces the ASCII line protocol completely. Upgrade both endpoints together;
there is no automatic fallback or negotiation. `M/C/G/S/B/T/A/U/N/R/K` below are names
for numeric identifiers, **not transmitted ASCII characters**.

## Framing

A frame is `COBS(header || payload || crc16_le) || 0x00`. COBS removes all zero
bytes from the encoded body; zero is the frame delimiter. The one-byte header
contains `version=1` in bits 7–3 and the **3-bit type** in bits 2–0. Type 7 carries autonomous output. Payload sizes are fixed by type except for the legacy/indexed G variants; no length field is needed.

CRC is CRC-16/CCITT-FALSE: polynomial `0x1021`, initial `0xffff`, no reflection,
no final XOR. It covers the unencoded header and payload; its two bytes are
little endian. COBS encodes those CRC bytes too. The maximum accepted encoded
body is 64 bytes, excluding the delimiter. Empty delimiters are ignored.

Firmware buffers a complete frame and verifies framing, version, length, CRC,
and field constraints before publishing data. Corrupt/oversized frames are
ignored through the next delimiter. A lost delimiter can discard two frames;
the following valid frame resynchronizes. No sensor retransmission occurs; cached readings retain their freshness limits.
Lockstep stops on corrupt or wrong-tick replies. Autonomous reception discards
corrupt frames and expires stale commands. UART/USB diagnostics must use a
separate channel. Serial configuration is 8N1, no flow control.

## Payloads and units

All integers are little endian, signed integers use two's complement, and fields
are packed without padding. `uN/iN` indicate N-bit unsigned/signed integers.
Vector components are ordered x, y, z. Sensor values include configured bias/noise
and remain in the sensor frame; calibration/fusion still belongs to firmware.

| Type | ID | Payload in transmission order | Payload bytes | Complete frame bytes |
| --- | --- | --- | ---: | ---: |
| M | 0 | time_ms:u32, sensor_id:u8, magnetic_xyz:3×i24 | 14 | 19 |
| C | 1 | time_ms:u32, sensor_id:u8, acceleration_xyz:3×i32 | 17 | 22 |
| G | 2 | time_ms:u32, sensor_id:u8, angular_rate_xyz:3×i24 | 14 | 19 |
| G (legacy) | 2 | time_ms:u32, angular_rate_xyz:3×i24 | 13 | 18 |
| S | 3 | time_ms:u32, valid:u8, sun_xyz:3×i16 | 11 | 16 |
| B | 4 | time_ms:u32, voltage_mV:u16, power_mW:i32 | 10 | 15 |
| T | 5 | tick:u32, time_ms:u32, period_ms:u16 | 10 | 15 |
| A | 6 | tick:u32, dipole_xyz:3×i24, boom_mm:u16, rate_time_ms:u32, rate_valid:u8, rate_xyz:3×i24 | 29 | 34 |

| U | 7 | sequence:u32, dipole_xyz:3×i24, boom_mm:u16, rate_time_ms:u32, rate_valid:u8, rate_xyz:3×i24, local_ms:u32, sync_tick:u32, sync_host_ms:u32, sync_local_ms:u32, sync_valid:u8 | 46 | 51 |

Quantization rounds to nearest integer, ties **away from zero**. Values outside
the representable range cause a host error rather than wrapping or saturating.

- Magnetic field: 1 nT/LSB, range −8,388,608…8,388,607 nT.
- Acceleration: 1 µm/s²/LSB, signed 32-bit range (approximately ±2147 m/s²).
- Gyroscope and estimated rates: 1 µrad/s/LSB, approximately ±8.3886 rad/s.
- Dipole: 1 µA·m²/LSB, approximately ±8.3886 A·m². Actuator limits remain lower.
- Boom: absolute extension in millimetres, 0…65535; not an increment.
- Sun: signed integer scaled by 32767; `valid` is 0 or 1. Invalid vectors are zero.
- Battery: terminal voltage 3200…4200 mV (provisional linear model: V = 3.2 + SOC, SOC in [0, 1]). Signed mW is net battery power: positive charging,
  negative discharging. Power describes the last completed dynamics step.
- M/C IDs are zero-based, separate namespaces; firmware rejects IDs beyond its
  configured capacity. The wire supports 256 IDs per sensor family.
- `period_ms` must be 1…65535. Millisecond timestamps and ticks wrap modulo 2³²;
  firmware uses unsigned elapsed-time arithmetic. Avoid gaps approaching 2³¹ ms.
- A rate validity is 0 or 1. Invalid or unrepresentable estimates have validity
  zero and all three rate components zero. Estimated rates are inertial angular
  velocity expressed in body axes. The preserved controller only estimates rates
  in pointing mode, so invalid telemetry during detumbling/deployment is expected.

## HITL antenna status extension (N)

The v1 type space is full. `N` uses header **0x10** (version 2, type 0);
all existing v1 messages keep their original headers and payloads.
The reset exchange below uses v2 types 1 and 2. The same COBS framing and CRC apply. This extension is for
hitl-platform → simulator only; the v1-only C/SITL endpoints are unchanged.

Payload: `local_ms:u32, status:u8, heaters:u8, timer_s:u8, switches:u8`
(8 payload bytes; 13 bytes including header, CRC, COBS and delimiter).
The four status bytes are the EnduroSat UHF Antenna III direct I²C read reply:

- Status: bits 7–4 are doors 4–1 (1=open), bit 3 reserved zero, bit 2 test mode,
  bits 1–0 algorithm (0=off, 1=algorithm 1, 2=algorithm 2).
- Heaters: bits 7–4 primary heaters 4–1, bits 3–0 backup heaters 4–1.
- Timer: elapsed seconds for the active rod; zero when idle in this emulator.
- Switches: paired bits 1–0 for rod 1, 3–2 for rod 2, etc.; both bits must be
  set for that rod to be open.

HITL sends its initial status and subsequent changes independently of T anchors
or valid magnetorquer inputs. There is no periodic replay. The simulator resets
HITL automatically at the beginning of each run using the exchange below.
Wait for its antenna-wait message before starting OBC deployment.

The simulator holds simulation time at zero and listens indefinitely until a
CRC-valid N indicates all four doors and all eight switches open in normal
mode, with the algorithm and heaters off. Partial deployment and test mode do not start the simulation. Ctrl-C
cancels the wait; serial disconnection remains an error. No sensor traffic,
T anchors, or actuator watchdog runs during the antenna wait. After deployment,
autonomous HITL starts real-time physics and sends sensors, EPS voltage and T
anchors even when SAFE suppresses U. Until the first fresh synchronized U and
whenever the latest U expires, use zero dipole, hold the current boom length
and report no estimate. Continue sequence validation across gaps. A fresh U
restores control. Silence does not identify the OBC mode.

With `hitl.require_actuator_stream: true`, autonomous HITL instead sends frozen
initial sensors and T anchors until the first fresh synchronized U starts
physics and pacing. Subsequent stream expiry stops the run. Transport errors
and write timeouts still apply in either configuration.
Lockstep HITL has no unsolicited U stream and keeps its normal post-deployment
request/reply timeout.
Subsequent N messages never refresh that watchdog; only fresh synchronized U
commands do so in autonomous mode. SITL startup is unchanged.

## HITL session reset (R/K)

Every HITL simulator run, after opening/flushing serial and the configured boot
grace period, sends **R**: header `0x11` (v2/type 1), payload `session:u32`.
HITL replies **K**: header `0x12` (v2/type 2), with the same token. Both frames
are 9 bytes including COBS delimiter and CRC. A fresh random token identifies
each run. The host prefixes requests with a zero delimiter to discard any
partial previous-session input, retries every 250 ms, and requires a matching
acknowledgement within 5 seconds. Old telemetry and acknowledgements with other
tokens cannot complete the reset. Missing support produces an explicit reset
error; update both simulator and hitl-platform firmware together.

HITL applies reset between addressed I²C transactions and complete UART frames.
It does not wait for the global I²C BUSY flag or for the OBC to make its first
transaction; a fresh boot can acknowledge reset with no sensor traffic. It clears
sensor values/registers, EPS state, boom position/session/faults (retracted and
disarmed), antenna deployment (all doors closed, heaters off), actuator caches,
clock anchors, report sequence, parsers and diagnostic counters. It then sends
K, followed by the initial antenna status. Its MCU clock keeps running; this is
a simulated-state reset, not a power cycle. Repeated R with the latest token
only resends K and does not reset again. K is ignored during ordinary streaming.

The host waits for reset acknowledgement before accepting antenna deployment.
The reset does not reset the separate OBC or its controller state. For a fully
fresh run, start the simulator, wait for the antenna-wait message, then reset
the OBC so it reinitializes sensors and reissues antenna/boom commands.

## Exchange and clocks

### Real-time autonomous mode

Both firmwares run control on the RTOS clock and emit U commands without waiting
for T. The simulator batches due sensor packets into one write, drains available
output without blocking for a reply, and holds the newest fresh command between
updates. This introduces normal sample/hold latency rather than same-step pairing.
Before the first synchronized U, the simulator applies zero commands.

`hitl.exchange: autonomous` is the default. Set `sync_period_s: 1.0` (default)
to send occasional T anchors. T contains a session-randomized, incrementing token
in `tick`, simulator time in `time_ms`, and the configured control period.
Firmware records the T receipt RTOS time and echoes that anchor in every U.
T never triggers output, changes control cadence, or resets/advances the RTOS clock.
U.sequence is a firmware output counter, not a T token; sync_valid is 0 until the
first T and 1 thereafter. U.local_ms is the RTOS transmit timestamp. The first
29 payload bytes have A's layout, with sequence replacing tick.

The simulator maps firmware epochs using
`simulation_time = sync_host_time + signed32(epoch - sync_local_ms)/1000`.
It checks command age against the host monotonic time at anchor transmission,
including outbound transit conservatively. Random session tokens reject buffered
previous-run output; ordered sequences reject duplicates. The latest 16 anchors
are retained. A lost occasional T does not interrupt output or invalidate the
previous anchor immediately. Startup retries T at most every timeout/3 until a
synchronized U arrives. This is timestamp alignment, not oscillator discipline.

`timeout_s` bounds writes and the age/silence of fresh synchronized output, not
an individual T reply. Bad CRC/oversized frames are discarded and counted; a stale
stream stops autonomous SITL and strict HITL only. Firmware sensor freshness and pulse limits remain
active without T. OBC development mode also inhibits motion after one second
without sensor input; periodic cache publication does not renew that watchdog.

### Simulated-clock lockstep mode

Use `exchange: lockstep` (the SITL default and required for the native example).
The simulator batches M/C/G/S, B and T. Each valid T commits the preceding sensor
snapshot and produces one A with the same tick. The simulator waits for A before
advancing dynamics. Host timestamps advance firmware simulated time; pauses freeze
it. The response deadline covers the whole frame and fragments never restart it.
Use `sitl.exchange: autonomous` for real-time Renode firmware instead.

Sensor batches are bounded to 4096 bytes. Neither mode acknowledges individual
sensor packets or guarantees atomic receipt of the entire batch. Real-time firmware
stamps sensor receipt with RTOS time. Both endpoints must be updated together for
U; receiving A while configured autonomous is an explicit mode mismatch.

Binary encoding reduces traffic but cannot eliminate host/USB scheduling jitter
or oscillator differences. The simulator uses absolute monotonic deadlines
(`start + simulated_time`), never a cumulative per-step sleep. It stops when lag
exceeds `simulation.max_realtime_lag_s` (default **0.25 s**, positive finite),
rather than silently running the plant slower than the firmware clock. Choose a
smaller bound for stricter experiments; this is a detection limit, not automatic
clock synchronization. No physics steps or sensor samples are skipped to catch up.

A lockstep cycle with two M, two C, G, B, T and A uses **164 bytes**.
An autonomous cycle with those sensors and U uses **166 bytes**, plus a 15-byte T
once per synchronization interval (and 16 bytes for each sun update). At 921600
baud, 166 bytes occupy about 1.80 ms; at 115200, 14.41 ms. Autonomous streaming
removes the round-trip wait; it does not reduce the byte count. **Binary alone still cannot fit that full exchange
into 10 ms at 115200.** Retain 921600 for the OBC 100 Hz experiment, with matching
`YUAA_ADCS_UART_BAUDRATE` and `hitl.baudrate`; leave `hitl.log_usb_rx: false`.
YUAA UART speed remains its configured board speed; native USB CDC baud settings
do not determine USB throughput. RTOS scheduling and host work consume the rest
of the cycle budget. Magnetic gaps over the development estimator's 20 ms limit
can still reset the derivative and keep commands zero.

## Implementations and verification

`adcs_wire.h` is an identical, bounded, allocation-free C codec in all projects.
`sim_protocol.c` applies decoded payloads to each firmware's sensor state and
encodes command snapshots. Python's `cubesat_sim/protocol.py` implements the same
contract. Simulator tests compile the C codec and compare its frames with Python,
including signed limits, CRC errors, fragmentation and resynchronization. Native
algorithm fixtures may still use text adapters; no live transport accepts text.

## Golden frame

A T request with tick=1, time_ms=1000, period_ms=10 is exactly these bytes:

```text
03 0d 01 01 01 03 e8 03 01 02 0a 03 a9 17 00
```

The unencoded header is `0x0d` (version 1, type 5). The final zero is the
frame delimiter, not part of the CRC input.

## Indexed gyroscopes

The simulator sends one G frame per configured gyroscope, with IDs 0 and 1.
The indexed form adds one byte after time_ms; the decoded frame length distinguishes
it from the legacy form, which means sensor 0. Framing/version/CRC and all other
message layouts are unchanged. Older receivers that only accept 13-byte G payloads
must be updated before using the new simulator.

The sensor-hitl BNO055 emulator routes IDs 0/1 to 0x28/0x29. Existing OBC/YUAA
controllers have a single gyro cache and intentionally accept only ID 0; secondary
frames do not change primary data or freshness. The C Wire_Encode helper continues
to emit legacy G frames; Wire_Feed accepts both lengths.

Battery migration: B retains its type, size and CRC framing, but its second field
is now millivolts, not SOC permille. Update/rebuild both peers together; legacy
SOC-based firmware adapters are incompatible. Internal energy accounting and
CSV `battery_soc` remain available; CSV also includes `battery_voltage_V`.
