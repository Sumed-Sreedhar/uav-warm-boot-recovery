# UAV Warm-Boot Recovery

Embedded C firmware for an **STM32F446RE** flight computer. The project measures how quickly the MCU can resume valid control after a watchdog reset and whether its saved attitude is still usable. A separate Python simulator supplies sensor readings and ground truth for closed-loop hardware-in-the-loop (HIL) tests.

## Planned system overview

```mermaid
flowchart LR
    subgraph SIM["Laptop · Python simulator"]
        D["Vehicle dynamics"]
        S["Simulated gyro, accelerometer, magnetometer"]
        G["Ground truth and test log"]
        D --> S
        D --> G
    end

    subgraph MCU["STM32F446RE"]
        subgraph APP["Flight application"]
            A["Cold startup or warm entry"]
            R["USART1 RX · circular DMA and frame parser"]
            F["Periodic FreeRTOS task · attitude estimator and PID"]
            T["USART1 TX · control output"]
            A --> F
            R --> F --> T
        end
        C[("Retained SRAM1 · two checkpoint slots")]
        B["Future bootloader · reset classification and recovery"]
        F -->|"Save after control update"| C
        C -->|"Read retained checkpoint"| B
        B -->|"Application handoff"| A
    end

    S -->|"Sensor frames · 921600 baud"| R
    T -->|"Control frame with source sample sequence"| D
```

The simulator advances in real time, including during MCU resets. In the planned closed loop, a periodic flight task will consume the latest fresh sensor sample, update the attitude estimate, and run PID. Ground truth stays on the laptop for evaluation. USART2 provides the debug console.

## Implementation and verification status

| Component | Current status |
| --- | --- |
| NUCLEO-F446RE bring-up | Verified the USART2 boot banner and FreeRTOS LD2 heartbeat on the board. |
| USART1 DMA transport | Verified the startup banner and short echo in the loopback build. At 921600 baud the board echoed 513-byte and 16,384-byte bursts byte for byte, with no USART2 loopback errors. |
| HIL sensor receive path | The NUCLEO-F446RE decoded the 58-byte fixture and resumed publishing advancing sequences and timestamps after a hardware reset during a synthetic 200 Hz stream. Host tests cover decoded values, split frames, simulated ring wraps, and resynchronization. |
| Attitude estimator | The FreeRTOS task tracked synthetic yaw at 1 rad/s on the NUCLEO-F446RE and marked the estimate stale when the stream stopped. The Debug bench runs recorded up to 2191 DWT cycles (22.8 µs) per propagation and at least 544 bytes of unused task stack. The standalone estimator has nine host tests. |
| Flight control and recovery | The control return frame, PID, checkpointing, watchdog fault injection, and bootloader remain planned. |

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

The proposed control return frame carries the source sensor sequence, estimated quaternion, boot path, and a flag indicating whether the MCU is producing control output. Motor command fields, order, units, and fault and boot-path IDs are open. The proposed reset behavior is to hold the last valid motor command consistently across recovery tests. The command applied before the first valid output still needs agreement.

## Attitude estimator

[`attitude_estimator.c`](flight-app/Core/Src/attitude_estimator.c) is standalone C. Its [public API](flight-app/Core/Inc/attitude_estimator.h) uses scalar-first `[w, x, y, z]` quaternions that rotate body vectors into NED.

1. `AttitudeEstimator_QuaternionFromAccelMag()` estimates an initial attitude from one stationary sample. Negative specific force gives down, and the horizontal magnetic field gives north. The caller establishes stationarity. Zero, nonfinite, or nearly collinear vectors fail without changing the output quaternion.
2. `AttitudeEstimator_Init()` takes that quaternion or another caller-supplied starting attitude, a fixed gyro bias in rad/s, and a maximum sample gap in microseconds.
3. `AttitudeEstimator_Update()` uses the first sample to store the timestamp and corrected rate. For each subsequent sample, it forms a delta quaternion from the previous sample's bias-corrected rate and the elapsed time, right-multiplies the current attitude, and normalizes the result. Duplicate and backward timestamps leave the state unchanged. A gap above the configured limit preserves the last attitude and requires reinitialization.

The `attitude` task owns the estimator in the default HIL build. It polls the latest sample once per 1 ms FreeRTOS tick, tracks sequence gaps and wraparound, and uses sensor timestamp differences for propagation. Repeated snapshots are ignored. Backward sequences, nonincreasing timestamps on new samples, and invalid gyro updates are rejected. The task marks the estimate stale after 25 ms of MCU time without a usable advance. It reports link loss when the transport invalidates the sample during recovery. A simulator restart that resets sequence and time still requires an MCU reset until a simulator run handshake is defined.

Each bench segment starts at identity with zero gyro bias. The first usable sample after startup, a stale period, or a sensor-time gap greater than 25 ms primes a new segment. The quaternion represents rotation relative to that segment's starting attitude. The live simulator starts in flight, so the task leaves absolute initialization and bias calibration for later. Its separate reference log begins with a stationary segment for offline bias calibration, then covers yaw, roll, and horizontal acceleration.

## Planned bootloader and warm recovery

The flight task will write and commit a checkpoint late in each control iteration, alternating between two slots in a fixed `.noinit` region of SRAM1. Each checkpoint holds the attitude quaternion, gyro bias, arming state, GPS lock validity, sequence ID, sentinel, and CRC. DMA buffers sit outside the retained region.

| Reset path | Planned behavior |
| --- | --- |
| Cold start | Read and clear the RCC reset flags. Use normal application initialization on power-on or external reset. |
| Watchdog warm start | Distinguish IWDG and WWDG resets and evaluate them separately. Select the newest intact checkpoint. Bring up USART1/DMA, obtain a fresh sample, and use a conservative age bound and sensor observations to accept, correct, or reject the saved attitude. Check gyro bias separately. |
| Warm fallback | If the saved attitude is unusable, attempt reinitialization from usable accelerometer and magnetometer measurements. Reuse saved gyro bias only if it passes its own checks. |

The warm handoff will set the application vector table and stack pointer, then jump to a warm entry point that starts fresh FreeRTOS tasks. The build order is **flight application and HIL**, then **application-level warm recovery**, then **bootloader integration and final timing measurements**.

Two CRCs protect separate data:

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

### Nucleo bench

1. In STM32CubeIDE, use **File → Import → Existing Projects into Workspace** and select [`flight-app/`](flight-app/). Build **Debug** with CubeIDE's bundled GNU Tools for STM32. Open [`flight-app.ioc`](flight-app/flight-app.ioc) to inspect or regenerate the CubeMX configuration.
2. Connect the Nucleo over ST-LINK USB and run or debug to flash it. Resume execution if the debugger stops at `main()`.
3. Connect a **3.3 V logic** USB-to-UART adapter. Wire **TXD → D2 (PA10)**, **RXD → D8 (PA9)**, and **GND → GND**. Leave VCC disconnected with the Nucleo powered through ST-LINK.

On Linux, find the ports with `ls -l /dev/serial/by-id/`. Open each in a separate terminal, substituting the device names on your machine:

```sh
picocom -b 115200 /dev/ttyACM0  # ST-LINK debug console
picocom -b 921600 /dev/ttyUSB0  # External adapter
```

Open the USART2 port before pressing **RESET**. Expect `flight-app boot` on ST-LINK and one full LD2 blink cycle per second. The default firmware receives binary HIL frames on USART1. The transport publishes the latest complete sample through `HilLink_GetLatestSensor` for a task to read and check for freshness.

In the normal HIL build, USART2 prints a live summary four times per second. Open only the ST-LINK console in Picocom. In a second terminal run `python3 tools/send_hil_sensor.py /dev/ttyUSB0 --stream`. Each summary shows cumulative RX bytes, valid and invalid frame counts, estimator state, and the decoded values and relative roll/pitch/yaw for the last used sample. Ctrl+C stops the sender. Reset the board when restarting a sender whose sequence and timestamp return to the beginning.

Define `HIL_LINK_LOOPBACK=1` in the CubeIDE C compiler's preprocessor settings and rebuild for the echo bench test. This build echoes bytes on USART1. In the adapter terminal, type `hello` with local echo off and expect it back once. Exit both Picocom sessions with **Ctrl+A**, then **Ctrl+X**.

For the DMA wrap test, run the following command with the loopback build already running. Substitute the port paths from `/dev/serial/by-id/` as needed.

```sh
python3 tools/check_usart1_echo.py /dev/ttyUSB0 /dev/ttyACM0
```

The script sends a 513-byte burst followed by a 16,384-byte stream, compares both echoes byte for byte, and checks USART2 for loopback errors. [`hil_link.c`](flight-app/Core/Src/hil_link.c) uses a 512-byte circular RX DMA buffer and a separate staging buffer.

On a transport fault, the link discards the published sensor and pending telemetry, aborts USART1 transfers, and attempts to restart RX from a clean DMA cursor and parser. The link waits 10 ms before each attempt and allows up to three restarts in a series of faults less than one second apart. USART2 reports whether it is restarting or stopping. A failed abort or exhausted budget stops the link until MCU reset.

The Nucleo recovered from an injected framing error during a 200 Hz stream and returned fresh estimates again without an MCU reset. Four closely spaced test faults produced three restarts and then stopped the link.

Inspect `hil_link_debug` over SWD for UART error counts, ring overruns, restart attempts, replacement of unread samples, and the link task's unused-stack low-water mark. FreeRTOS stack overflow, allocation failure, and assertion handlers record their reason in `rtos_fault` before stopping for debug. This record uses ordinary RAM.

### Binary receive and estimator bench test

Flash the default HIL build and leave USART2 open for diagnostics. Close any terminal on the FTDI port and run the bench sender from the repository root:

```sh
python3 tools/send_hil_sensor.py /dev/ttyUSB0 --bench
```

The sender keeps FTDI open for the whole test. After it opens the port, reset the Nucleo and wait for the USART2 boot banner before pressing Enter to send the fixture. In a bench run that opened FTDI after startup, USART1 reported a UART/DMA fault. Opening FTDI before reset resolved it.

Inspect `latest_sensor_valid` and `latest_sensor` over SWD. Expect a valid sample with sequence 42, time 210000 µs, and the gyro, accel and mag vectors listed in the protocol section. You can halt briefly after this one-shot transmission to inspect the sample. Resume the MCU before pressing Enter again to start the stream.

The stream starts at sequence 43, advances sensor time by 5000 µs per sequence, and sends a level yaw at 1 rad/s. Observe `latest_sensor` and `attitude_debug` with a running SWD watch. Keep the sender running while pressing Nucleo RESET. Check that the USART2 boot banner reappears, that no USART1 HIL fault follows, and that both the receiver sequence and timestamp advance past their pre-reset values. If the watch reads during an update, resample until the sequence and timestamp agree.

Within each uninterrupted segment, expect `attitude_debug.status` to be `ATTITUDE_TRACKING_RELATIVE` and the quaternion to follow `[cos(t/2), 0, 0, sin(t/2)]` for elapsed sensor time `t` in seconds since priming on the yaw stream. If the fixture and stream arrive within the same segment, the estimator first integrates the fixture's zero rate over the interval to the first yaw sample. Stop the sender and check that status changes to `ATTITUDE_STALE`. Compare `samples_used` and `samples_skipped` while streaming. Divide `last_update_cycles` and `max_update_cycles` by 96 to convert DWT cycles to µs at 96 MHz. These counts cover successful propagation calls and include any interrupt or task preemption during a call. Read `stack_low_water_bytes` for the minimum unused estimator stack observed so far, out of 1024 bytes.

### Bidirectional HIL bench test

Set `HIL_LINK_BENCH_TELEMETRY=1` in the CubeIDE Debug C preprocessor settings and flash the build. Use a single FTDI adapter connected to both USART1 pins and leave USART2 open for diagnostics. Run the checker and reset the MCU after it opens FTDI.

```sh
python3 tools/check_hil_telemetry.py /dev/ttyUSB0
```

The checker sends the README fixture, verifies the returned sequence, timestamp and identity quaternion, and waits for the stale status. It then runs a 200 Hz yaw test and checks source sample IDs, quaternion motion, and stream-loss reporting. The normal HIL and loopback builds retain their existing interfaces.

Bench messages use version 1, type `0x7f`, and 39 wire bytes with COBS and a trailing zero. The 37 decoded bytes are little-endian and match `struct.pack("<BBHIQ4fBI", ...)`. Payload length `17` counts the four scalar-first quaternion floats and one fresh flag. The sequence and timestamp identify the sensor sample used. Fresh is `1` on accepted samples and `0` on a stale transition, with the last accepted sample and quaternion retained. The CRC covers bytes 0–32. USART1 DMA transmits the latest pending estimate and continues receiving sensor bytes during transmission. The bench format is provisional and carries no actuator commands.
