# UAV Warm-Boot Recovery

**Board status · December 4, 2026.** The NUCLEO-F446RE boots through a custom bootloader into a FreeRTOS flight application. A laptop sends synthetic sensor packets at 200 Hz. The STM32 validates them, estimates relative attitude, and shows the decoded readings and estimated roll, pitch, and yaw on the ST-LINK serial console. To reproduce the hardware demonstration, see [Build and flash](#build-and-flash-the-two-images) and [Watch the live console](#watch-the-live-console).

The research question is how quickly a flight computer can resume valid control after a watchdog reset while the simulated aircraft keeps moving. The current bench establishes the cold-start baseline. The flashed control build supports Phoenix motor replies. Hardware closed-loop validation, ground-truth comparisons and watchdog experiments remain pending. The application-level software-reset experiment below has been built offline.

## Running system

```mermaid
flowchart LR
    B["Bootloader"] -->|"Cold handoff"| A["Flight app"]
    A --> E["FreeRTOS attitude task"]
    S["Laptop sensor sender"] -->|"USART1 · 200 Hz"| R["RX DMA ring and packet parser"]
    R -->|"Latest valid sample"| E
    E -->|"Decoded sample and relative attitude"| C["USART2 · ST-LINK console"]
    E -->|"Optional binary telemetry"| T["USART1 TX DMA to laptop"]
```

The [bootloader project](bootloader/) owns reset entry. The [flight application](flight-app/) owns the UARTs, DMA, parser, estimator, and console. The [host tools](tools/) generate inputs and check serial replies. The [host tests](tests/) exercise packet parsing, estimator math, and telemetry encoding.

## Implementation and verification status

| Hardware or host check | Recorded result |
| --- | --- |
| Cold handoff | CubeProgrammer verified both ELFs. After reset, SWD traced the bootloader reset handler, the app reset handler with MSP `0x20020000`, and the FreeRTOS heartbeat task. Live VTOR read back `0x08008000`. |
| Partitioned app, 200 Hz | SWD showed the sequence-42 fixture and all 400 synthetic yaw samples used, zero skipped or rejected, and final sequence 442. Measured relative yaw was 1.99499964 rad against 1.995 rad expected. UART/DMA error counts, link retries, and the RTOS fault reason were zero in this run. |
| Live console | A separate run with the console enabled showed 401 valid frames used, one deliberately malformed frame counted as invalid, and final relative yaw of 114.3°. After the sender stopped, the console showed `stale`. |
| USART1 loopback and optional telemetry | Earlier bench builds echoed 513-byte and 16,384-byte transfers byte for byte. The telemetry build returned 1,600 of 1,600 estimates over eight seconds. A separate run verified telemetry resumption across three hardware resets while the sender kept streaming. |
| UART fault recovery | Fresh telemetry resumed after an injected framing error. Four closely spaced faults triggered three restart attempts and then link shutdown. |
| Estimator timing and host tests | Earlier Debug runs recorded up to 2,191 DWT cycles (22.8 µs at 96 MHz) per propagation and at least 544 bytes of unused estimator stack. All 16 host tests passed: four parser, nine estimator, and three telemetry tests. |

## Boot and memory layout

| Region | Address range (inclusive) | Size |
| --- | --- | ---: |
| Bootloader flash, sectors 0–1 | `0x08000000–0x08007FFF` | 32 KiB |
| Application flash, sectors 2–7 | `0x08008000–0x0807FFFF` | 480 KiB |
| Shared checkpoint reservation in SRAM1 | `0x20000000–0x200003FF` | 1 KiB |
| Ordinary working SRAM | `0x20000400–0x2001FFFF` | 127 KiB |

Both images place the checkpoint reservation in a `NOLOAD` section outside the startup data copy and BSS clear. Both start with the stack pointer at `0x20020000`. The current firmware reserves the space for future recovery records. [Bootloader linker script](bootloader/STM32F446RETX_FLASH.ld) · [Flight app linker script](flight-app/STM32F446RETX_FLASH.ld)

Before HAL initialization, the bootloader reads the app’s first two vector words. It checks that the initial stack pointer is 8-byte aligned and within the working stack range, and that the reset vector has the Thumb bit set and points into app flash. Invalid vectors leave the MCU in the bootloader until reset. On a valid pair, it masks interrupts, stops SysTick, disables and clears external interrupts, clears pending SysTick and PendSV, sets VTOR, loads MSP, reenables interrupts, and branches to the app reset handler. The partitioned app also selects its relocated vector table during startup. [Handoff implementation](bootloader/Core/Src/main.c)

## HIL sensor protocol v1

The simulator sends one binary sensor frame per sample over **USART1 at 921600 baud, 8N1, with no flow control**. Start at a configurable **200 Hz** (one sample every 5 ms). All three vectors in each frame share the same sample time. Keep streaming through an MCU reset, with sample sequence and time continuing from the same simulation run.

| Decoded byte offset | Field | Encoding |
| ---: | --- | --- |
| 0 | Protocol version | `uint8`, value `1` |
| 1 | Message type | `uint8`, value `1` for a sensor sample |
| 2–3 | Sensor payload length | `uint16`, value `36` for the nine sensor floats |
| 4–7 | Sample sequence | `uint32`, starts at zero and increments per sample |
| 8–15 | Sample timestamp | `uint64`, microseconds since simulation start |
| 16–27 | Gyro X, Y, Z | Three IEEE 754 `float32` values in rad/s |
| 28–39 | Accel X, Y, Z | Three IEEE 754 `float32` values in m/s² of specific force |
| 40–51 | Mag X, Y, Z | Three IEEE 754 `float32` values in µT |
| 52–55 | CRC-32 | `uint32`, Python `zlib.crc32` over decoded bytes 0–51 |

Use **little-endian** encoding throughout. In Python, the header and sensor payload match `struct.pack("<BBHIQ9f", ...)`. The 36-byte payload length counts only the nine sensor floats. The sequence and timestamp are metadata. Append the CRC as a little-endian `uint32`, COBS-encode the resulting 56 bytes, and append a `0x00` delimiter. The receiver uses the delimiter to regain alignment after an incomplete frame. It checks the version, type, length, and CRC before publishing a sample.

All vectors use **body axes (X forward, Y right, Z down)**. For a level, stationary vehicle pointing north, an example decoded sample is:

```text
sample_seq     = 42
sample_time_us = 210000
gyro_rad_s     = [0.0, 0.0, 0.0]
accel_m_s2     = [0.0, 0.0, -9.80665]
mag_uT         = [22.0, 0.0, 44.0]
```

The 58-byte wire frame for this sample, including the final delimiter, is:

```text
04 01 01 24 02 2a 01 01 04 50 34 03 01 01 01 01
01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01
01 01 01 01 05 0a e8 1c c1 01 03 b0 41 01 01 01
01 01 07 30 42 9f d6 62 fc 00
```

The stationary accelerometer reads negative Z because it measures upward specific force. The simulator's reference magnetic field is `[22, 0, 44] µT` in North-East-Down (NED), rotated into the body frame. Use timestamp differences for propagation. The live simulator currently timestamps sequence zero at 5000 µs, while its offline reference log starts at zero.

The control-mode wire format and Phoenix hold behavior are described in the closed-loop baseline and recovery sections below.

## Attitude estimator

[`attitude_estimator.c`](flight-app/Core/Src/attitude_estimator.c) is standalone C. Its [public API](flight-app/Core/Inc/attitude_estimator.h) uses scalar-first `[w, x, y, z]` quaternions that rotate body vectors into NED.

1. `AttitudeEstimator_QuaternionFromAccelMag()` estimates an initial attitude from one stationary sample. Negative specific force gives down, and the horizontal magnetic field gives north. The caller establishes stationarity. Zero, nonfinite, or nearly collinear vectors fail without changing the output quaternion.
2. `AttitudeEstimator_Init()` takes that quaternion or another caller-supplied starting attitude, a fixed gyro bias in rad/s, and a maximum sample gap in microseconds.
3. `AttitudeEstimator_Update()` uses the first sample to store the timestamp and corrected rate. For each subsequent sample, it forms a delta quaternion from the previous sample's bias-corrected rate and the elapsed time, right-multiplies the current attitude, and normalizes the result. Duplicate and backward timestamps leave the state unchanged. A gap above the configured limit preserves the last attitude and requires reinitialization.

The `attitude` task owns the estimator in the default HIL build. It polls the latest sample once per 1 ms FreeRTOS tick, tracks sequence gaps and wraparound, and uses sensor timestamp differences for propagation. Repeated snapshots are ignored. Backward sequences, nonincreasing timestamps on new samples, and invalid gyro updates are rejected. The task marks the estimate stale after 25 ms of MCU time without a usable advance. It reports link loss when the transport invalidates the sample during recovery. A simulator restart that resets sequence and time still requires an MCU reset until a simulator run handshake is defined.

Each bench segment starts at identity with zero gyro bias. The first usable sample after startup, transport link loss, or a sensor-time gap greater than 25 ms primes a new segment. The MCU-time stale timeout only marks output freshness. After a receive delay, an advancing sample within the sensor-time gap limit resumes propagation from the existing attitude. The quaternion represents rotation relative to that segment's starting attitude. The live simulator starts in flight, so the task leaves absolute initialization and bias calibration for later. Its separate reference log begins with a stationary segment for offline bias calibration, then covers yaw, roll, and horizontal acceleration.

## Planned watchdog recovery

The application-level software-reset trial uses two committed SRAM slots. The watchdog experiments below remain planned.

| Reset path | Planned behavior |
| --- | --- |
| Cold start | Read and clear the RCC reset flags. Use normal application initialization on power-on or external reset. |
| Watchdog warm start | Distinguish IWDG and WWDG resets and evaluate them separately. Select the newest intact checkpoint. Bring up USART1/DMA, obtain a fresh sample, and use a conservative age bound and sensor observations to accept, correct, or reject the saved attitude. Check gyro bias separately. |
| Warm fallback | If the saved attitude is unusable, attempt reinitialization from usable accelerometer and magnetometer measurements. Reuse saved gyro bias only if it passes its own checks. |

The current experiment follows normal bootloader handoff and application startup. A dedicated warm entry is deferred until reset-to-command measurements justify it.

The sensor CRC is implemented. The application also verifies a CRC for each candidate checkpoint.

| CRC | Writer | Reader |
| --- | --- | --- |
| Sensor-frame CRC | The simulator computes it over the serialized header and readings. | The STM32 parser recalculates it after receiving the packet. |
| Checkpoint CRC | The flight application computes it over the retained state when saving. | The recovery code recalculates it after reset to detect torn writes or corruption. |

A valid checkpoint CRC verifies integrity. A stale attitude can still pass it, so recovery also considers the checkpoint age and fresh sensor data.

### Evaluation

Compare cold boot, blind warm restore, sensor-based reinitialization, and the proposed recovery rule. Inject IWDG starvation, WWDG deadline overruns, and software resets during checkpoint writes. Use DWT cycle counts and GPIO scope markers to measure **watchdog detection latency** separately from **reset release to first valid control output**. Use simulator ground truth to measure attitude error and false-accept and false-reject rates.

Brownout, main-power loss, preserving live FreeRTOS task stacks, and bootloader MPU setup are out of scope.

## Build and bench test

### Host tests

From the repository root, use Python 3 and a C compiler with the math library to run the parser and estimator tests.

```sh
python3 tests/hil_sensor_test.py -v
python3 tests/hil_bench_attitude_test.py -v

cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 \
  -Iflight-app/Core/Inc \
  tests/attitude_estimator_test.c \
  flight-app/Core/Src/attitude_estimator.c \
  -lm -o /tmp/warmboot-attitude-test
/tmp/warmboot-attitude-test
```

The parser suite runs four tests using Python-generated frames. The estimator prints `9 attitude estimator tests passed` after checking quaternion propagation, bias subtraction, timestamp handling, stationary heading and tilt, and rejection of unusable sensor vectors.

### Build and flash the two images

1. Import the sibling `bootloader` and `flight-app` projects into STM32CubeIDE as existing projects. Their CubeMX configurations are [bootloader.ioc](bootloader/bootloader.ioc) and [flight-app.ioc](flight-app/flight-app.ioc).
2. Under **Build Configurations → Set Active**, select **Debug** for both projects. Build each project with the bundled GNU Tools for STM32.
3. Connect the Nucleo over ST-LINK USB. In STM32CubeProgrammer, connect via SWD and download the following ELFs in order. Enable verification and use sector erase. A full-chip erase during the second download would remove the bootloader.
4. Reset the board after both downloads verify. On subsequent application updates, program just the flight-app ELF with sector erase.

| Order | ELF relative to repository root | Flash base |
| --- | --- | --- |
| 1 | `bootloader/Debug/bootloader.elf` | `0x08000000` |
| 2 | `flight-app/Debug/flight-app.elf` | `0x08008000` |

Both flight-app configurations, **Debug** and **Release**, link at `0x08008000`. Clean and rebuild before flashing if a local ELF predates this layout. Check that CubeProgrammer reports address `0x08008000` for the app before downloading.

### Watch the live console

Connect a **3.3 V logic** FTDI adapter for USART1: TXD → D2 (PA10), RXD → D8 (PA9), and GND → GND. Leave FTDI VCC disconnected when powering via ST-LINK. USART2 uses the ST-LINK virtual COM port. Use `ls -l /dev/serial/by-id/` to identify both devices and substitute the local paths below.

1. In one terminal, open the USART2 console at 115200 baud:

   ```sh
   picocom -b 115200 /dev/ttyACM0
   ```

2. From the repository root in a second terminal, let the sender open the FTDI port at 921600 baud:

   ```sh
   python3 tools/send_hil_sensor.py /dev/ttyUSB0 --bench
   ```

3. When the sender says FTDI is open, press **RESET**. USART2 prints `flight-app boot` and the expected USART1 settings. LD2 blinks once per second. Press **Enter** in the sender terminal to send the stationary fixture. Look for `valid=1`, `seq=42`, and `t=0.210s`.
4. Press **Enter** again to stream synthetic yaw at 1 rad/s. The console shows about 200 valid frames per second, `tracking`, and changing relative yaw. Press **Ctrl+C** in the sender terminal to stop. The estimator marks its last sample `stale` after 25 ms without a usable advance. The console reports the change on its next update. Exit Picocom with **Ctrl+A**, then **Ctrl+X**.

For a two-laptop simulator run, use Phoenix with `HIL_PORT` set to the FTDI port on the simulator laptop in place of the bench sender. Keep the USART2 console on the debugging laptop. During streaming, USART2 prints one status line per second:

```text
USART1 OK 200 valid/s | valid=200 used=200 | tracking | seq=199 t=1.000s | rel R/P/Y(deg)=+0.0/+0.0/+0.0 | gyro(rad/s)=[0 0 0] accel(m/s2)=[0 0 -9.8] mag(uT)=[22 0 44]
```

`USART1 OK` confirms receipt of CRC-valid HIL v1 frames at the configured UART settings. `valid` counts accepted frames and `used` counts samples consumed by the estimator. The sequence, time, three vectors, and relative attitude describe the last sample used. An isolated fixture can already be `stale` by the time the console prints it.

Additional lines appear for frame-size, COBS, sensor-header, or CRC failures and for samples skipped or rejected by the estimator. UART and DMA faults report the specific hardware error and whether the receiver is restarting or stopped. A framing error can indicate a baud, 8N1, or wiring problem. The console also distinguishes an idle input from bytes that never produce a valid HIL frame.

### Check USART1 transmit before streaming

Set `HIL_LINK_CONTROL=0` and rebuild for the startup text check. Open a serial terminal on the simulator laptop's FTDI port at 921600 baud, 8N1, no flow control, then reset the Nucleo. The normal HIL build prints `USART1 TX ready | waiting for HIL input` once at boot. This checks D8/PA9 → FTDI RXD and the shared ground. Close the terminal before opening the port with Phoenix. Reception in the other direction is confirmed by `USART1 OK` on USART2 once the simulator sends valid sensor frames.

### Optional USART1 loopback

Set `HIL_LINK_CONTROL=0` and `HIL_LINK_LOOPBACK=1` in the active app configuration and rebuild for an echo-only bench session. USART1 echoes input bytes. The startup message is disabled in loopback and binary bench-telemetry builds. Close any serial terminals on both ports before running the checker.

For the DMA wrap test, run the following command with the loopback build already running. Substitute the port paths from `/dev/serial/by-id/` as needed.

```sh
python3 tools/check_usart1_echo.py /dev/ttyUSB0 /dev/ttyACM0
```

The script sends a 513-byte burst followed by a 16,384-byte stream, compares both echoes byte for byte, and checks USART2 for loopback errors. [`hil_link.c`](flight-app/Core/Src/hil_link.c) uses a 512-byte circular RX DMA buffer and a separate staging buffer.

On a transport fault, the link discards the published sensor and pending telemetry, aborts USART1 transfers, and attempts to restart RX from a clean DMA cursor and parser. The link waits 10 ms before each attempt and allows up to three restarts in a series of faults less than one second apart. USART2 reports whether it is restarting or stopping. A failed abort or exhausted budget stops the link until MCU reset.

The Nucleo recovered from an injected framing error during a 200 Hz stream and returned fresh estimates again without an MCU reset. Four closely spaced test faults produced three restarts and then stopped the link.

Inspect `hil_link_debug` over SWD for UART error counts, ring overruns, restart attempts, replacement of unread samples, and the link task's unused-stack low-water mark. FreeRTOS stack overflow, allocation failure, and assertion handlers record their reason in `rtos_fault` before stopping for debug. This record uses ordinary RAM.

### Binary receive and estimator bench test

For debugger inspection, follow the [live console procedure](#watch-the-live-console) with the normal partitioned HIL build. After the fixture, inspect `latest_sensor_valid` and `latest_sensor` over SWD. Expect sequence 42, timestamp 210000 µs, and the vectors in the protocol example. If you halt the MCU to inspect it, resume before pressing Enter to stream.

The stream starts at sequence 43, advances sensor time by 5000 µs per sequence, and sends a level yaw at 1 rad/s. Observe `latest_sensor` and `attitude_debug` with a running SWD watch. Keep the sender running while pressing Nucleo RESET. Check that the USART2 boot banner reappears, that no USART1 HIL fault follows, and that both the receiver sequence and timestamp advance past their pre-reset values. If the watch reads during an update, resample until the sequence and timestamp agree.

Within each uninterrupted segment, expect `attitude_debug.status` to be `ATTITUDE_TRACKING_RELATIVE` and the quaternion to follow `[cos(t/2), 0, 0, sin(t/2)]` for elapsed sensor time `t` in seconds since priming on the yaw stream. If the fixture and stream arrive within the same segment, the estimator first integrates the fixture's zero rate over the interval to the first yaw sample. Stop the sender and check that status changes to `ATTITUDE_STALE`. Compare `samples_used` and `samples_skipped` while streaming. Divide `last_update_cycles` and `max_update_cycles` by 96 to convert DWT cycles to µs at 96 MHz. These counts cover successful propagation calls and include any interrupt or task preemption during a call. Read `stack_low_water_bytes` for the minimum unused estimator stack observed so far, out of 1024 bytes.

### Bidirectional HIL bench test

Set `HIL_LINK_CONTROL=0` and `HIL_LINK_BENCH_TELEMETRY=1` in the active app configuration with loopback disabled, rebuild, and flash the corresponding ELF. Use a single FTDI adapter connected to both USART1 pins and leave USART2 open for diagnostics. Run the checker and reset the MCU after it opens FTDI.

```sh
python3 tools/check_hil_telemetry.py /dev/ttyUSB0
```

The checker sends the README fixture, verifies the returned sequence, timestamp and identity quaternion, and waits for the stale status. It then runs a 200 Hz yaw test and checks source sample IDs, quaternion motion, and stream-loss reporting. The normal HIL and loopback builds retain their existing interfaces.

Bench messages use version 1, type `0x7f`, and 39 wire bytes with COBS and a trailing zero. The 37 decoded bytes are little-endian and match `struct.pack("<BBHIQ4fBI", ...)`. Payload length `17` counts the four scalar-first quaternion floats and one fresh flag. The sequence and timestamp identify the sensor sample used. Fresh is `1` on accepted samples and `0` on a stale transition, with the last accepted sample and quaternion retained. The CRC covers bytes 0–32. USART1 DMA transmits the latest pending estimate and continues receiving sensor bytes during transmission. The bench format is provisional and carries no actuator commands.

### Phoenix closed-loop baseline

The flight app's Debug and Release CubeIDE configurations define
`HIL_LINK_CONTROL=1`. Clean-build the app in the active configuration. Use this
mode with the partitioned bootloader and the same USART1 wiring. Enable only
one of control, loopback, and bench telemetry. USART1 is binary-only in control
mode, and USART2 remains available for the console.

Start the board before starting a fresh Phoenix server with `HIL_PORT` set
to the FTDI port. This baseline assumes Phoenix's level, north-facing start and
its configured constant gyro bias `[0.020, -0.015, 0.010] rad/s`. The board
primes only from the first five live sensor samples (up to 25 ms of simulator
time) and sends the first motor commands after the first attitude propagation.
Phoenix applies hover until it receives a command and holds the last applied
command during silence. After a sensor-time discontinuity or a mid-run MCU
reset, restart the board and Phoenix together to establish a fresh baseline.

The controller uses Phoenix's outer attitude P loop, inner rate PI loop, and
fixed hover collective, with the integral advanced by the sensor time delta.
Commands are normalized thrust in **FR, RL, FL, RR** order. The type `2`
return frame is 48 bytes on the wire. Its decoded header is version 1,
type 2, and little-endian payload length 38. The payload is
`<I4f4fBB`: source sensor sequence, four motor commands, scalar-first
body-to-NED quaternion, boot path, and flags. The original baseline sent path 0 and flags 1. The recovery firmware uses the path and epoch fields described below.
A little-endian CRC-32 covers the header and payload. COBS and the trailing
zero use the same convention as the sensor stream.

Run the host mixer and actuator-frame regression from the repository root:

```sh
cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 -Iflight-app/Core/Inc \
  tests/hil_control_test.c flight-app/Core/Src/hil_control.c -lm -o /tmp/warmboot-control-test
/tmp/warmboot-control-test
```

### Application-level warm recovery (Phoenix hover experiment)

The recovery build retains two versioned CRC-32 checkpoints in the reserved SRAM.
After a software reset it checks the newest committed record and the first live
sample. A full restore requires a finite unit-length quaternion (1% tolerance),
finite bias within 0.1 rad/s per axis, ten consecutive quiet samples before reset
and a quiet first sample afterwards (bias-corrected rate magnitude below 0.2 rad/s).
At 200 Hz the source sequence and clock must advance consistently (100 µs tolerance)
within 250 ms. Keep the **same Phoenix run** alive and verify the hover against
simulator truth. HIL v1 has no run ID and cannot prove continuity across two
overlapping runs. The experiment uses the configured Phoenix gyro bias. Control
restarts with zero rate integral and zero integration time on the first warm reply.

Cold starts within the original five-sample Phoenix start window retain the level,
north-facing seed. Later cold starts and failed restores send inactive type 2
replies. Phoenix must apply motors only when flags bit 0 is set. Bits 1–7 carry the
boot epoch modulo 128. Path 1 means COLD, 2 means WARM_FULL. USART2 reports raw
RCC flags, the selected checkpoint slot and source sequence, and the decision.
Power resets and pin-only resets start cold. No watchdog is enabled for this trial.

The CubeIDE Debug and Release builds enable `HIL_FAULT_INJECTION=1` for
Phoenix HIL fault trials. On an active
stream send one CRC-valid v1 type 3 frame with payload `<BH>` (fault ID, zero delay).
ID 5 resets after the next active checkpoint, ID 4 clears the records at the
same point and resets, and ID 3 resets before publishing the next commit marker.
Set `HIL_FAULT_INJECTION=0` in CubeIDE to disable the commands. Use the same binary for all three trials.

Keep the original flashed baseline until the 60 s two-laptop capture is recorded.
For every reset trial capture NRST, USART1 RX and TX together. Verify that NRST
provides the reset-release edge on the chosen setup. Match the first complete
active reply from the new boot to an RX frame sent after that edge. Report the
elapsed time, peak tilt and altitude loss over a fixed observation window.
Record an inhibited cold run with its window length and no recovery time.

### Bootloader recovery handoff

Build the sibling bootloader and flight-app projects with the shared headers in
the adjacent `shared/` directory. The bootloader checks the RCC flags and both
retained slots before jumping to the normal app reset vector. It publishes the
candidate slot and flags at 0x200003F0. The app consumes this handoff once and
checks the slot and fresh sensor sample before enabling warm control. Use the
matching pair for recovery trials. A missing handoff gives a cold start.
