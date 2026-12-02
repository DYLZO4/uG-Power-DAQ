# uG-Power-DAQ

Firmware for a distributed power data acquisition node for the QUT microgrid. Each node samples
three-phase voltage and current at about 30 kHz and timestamps every sample to sub-microsecond
accuracy using IEEE 1588 Precision Time Protocol (PTP). It then publishes the data over MQTT to the
[uG-Historian](https://github.com/DYLZO4/uG-Historian) stack, which stores it in InfluxDB and shows
it in Grafana.

The firmware runs on an STM32C5A3ZGT6 (NUCLEO-C5A3ZG board) fitted with the analogue front-end
shield from the companion hardware thesis. It is built on FreeRTOS and lwIP. The PTP slave, the
acquisition pipeline and the publishing pipeline are written for this project and are described in
[Custom firmware](#custom-firmware).

```
 grandmaster clock ──┐                         ┌───────────── historian server ─────────────┐
 (IEEE 1588, TAI)    │   PTP-aware switch      │ Mosquitto ─► Telegraf ─► InfluxDB ◄─ Grafana │
                     ├──(transparent clock)────┤     │                       ▲               │
 node_01 (this) ─────┤                         │     └──────► daq2-ingest ────┘               │
 node_02 (this) ─────┘                         └──────────────────────────────────────────────┘
        │ 1 PPS (PB5) for oscilloscope comparison
```

## Contents

- [What a node does](#what-a-node-does)
- [Hardware](#hardware)
- [Software prerequisites](#software-prerequisites)
- [Quick start](#quick-start)
- [Configuration](#configuration)
- [Network and PTP setup](#network-and-ptp-setup)
- [Verifying a node](#verifying-a-node)
- [Custom firmware](#custom-firmware)
  - [Boot sequence and tasks](#boot-sequence-and-tasks)
  - [PTP slave](#ptp-slave-appptp)
  - [Acquisition pipeline](#acquisition-pipeline-appdaq)
  - [MQTT publishing](#mqtt-publishing-appmqtt)
  - [Ethernet and lwIP changes](#ethernet-and-lwip-changes)
  - [RTOS configuration and fault handling](#rtos-configuration-and-fault-handling)
- [Wire formats](#wire-formats)
- [UART diagnostics](#uart-diagnostics)
- [API documentation](#api-documentation)
- [Regenerating code with STM32CubeMX2](#regenerating-code-with-stm32cubemx2)
- [Repository layout](#repository-layout)
- [Known limitations](#known-limitations)

## What a node does

- **Continuously scans six inputs:** VA, VB, VC together, then IA, IB, IC together, plus optionally
  a third rank for the neutral voltage/current and one discarded result.
  - One hardware trigger starts all three ADCs together; complete scans then repeat without guard gaps.
  - The DAQ task averages 26 successive scans into each 30,048 Hz output frame (17 scans and
    30,637 Hz with neutral), while DMA continues acquiring.
- **Timestamps every frame in PTP time.**
  - The node's Ethernet MAC clock is disciplined to a grandmaster by a hardware-timestamping PTP
    slave.
  - Sample times are derived in hardware from a timer that shares the PTP clock's source, not from
    interrupt timing.
- **Publishes over MQTT:**
  - a JSON snapshot of one 50 Hz cycle per channel every 5 s;
  - the servo's synchronisation state on every Sync;
  - every sample at full rate as compact binary packets (~6.3 Mbit/s).
- **Outputs a 1 pulse-per-second signal** on PB5, generated from the disciplined PTP clock. This
  lets the synchronisation between nodes be measured with an oscilloscope.

## Hardware

| Item | Notes |
|------|-------|
| [NUCLEO-C5A3ZG](https://www.st.com/en/evaluation-tools/nucleo-c5a3zg.html) | STM32C5A3ZGT6 (Cortex-M33, FPU), on-board LAN8742 RMII Ethernet PHY and ST-LINK. |
| Analogue front-end shield (rev 1) | Conditions the mains-level voltage and current signals into the ADC range. Without it, the node still runs and publishes, but the inputs float. |
| Ethernet switch | For more than one node, it should be a PTP transparent clock (peer-to-peer by default; see [Network and PTP setup](#network-and-ptp-setup)). |
| PTP grandmaster | IEEE 1588-2008, Layer 2 (Ethernet) transport, domain 0. Ideally a hardware grandmaster disciplined to GPS that transmits TAI. |
| Historian server | Runs [uG-Historian](https://github.com/DYLZO4/uG-Historian), which provides the MQTT broker. |
| USB cable | To the ST-LINK, for flashing and for the UART console. |

**ADC input pins** (shield rev 1). The ADC assignment is fixed by the scan layout in
`app/daq/daq_layout.h`.

| Signal | Pin | ADC, channel | ADC slot |
|--------|-----|--------------|----------|
| VA | PC2 | ADC1 IN10 | 1 |
| VB | PC3 | ADC2 IN11 | 1 |
| VC | PB0 | ADC3 IN0 | 1 |
| IA | PC0 | ADC1 IN8 | 2 |
| IB | PH5 | ADC2 IN13 | 2 |
| IC | PH4 | ADC3 IN12 | 2 |
| IN (neutral current, optional) | PA4 | ADC1 IN4 | 3 |
| VN (neutral voltage, optional) | PE13 | ADC3 IN9 | 3 |

**Other pins:**
- **PB5:** 1 PPS output (`ETH1_PPS_OUT`, AF10).
- **PA2/PA3:** USART2, routed to the ST-LINK virtual COM port.
- The Ethernet RMII pins are configured by the generated code (`generated/hal/mx_eth1.c`).

**Clocks:** HCLK is 100 MHz, derived from the 48 MHz HSE crystal. The acquisition timing, the
TIM2-to-PTP mapping and the PTP addend all assume HCLK = 100 MHz. Capture refuses to start
otherwise (see `DAQ_TIMER_HZ`).

## Software prerequisites

- **[STM32CubeCLT](https://www.st.com/en/development-tools/stm32cubeclt.html) 1.22.0 or later.**
  It provides everything the build and flash need:
  - Arm GNU toolchain 14.3.1 (`arm-none-eabi-gcc`);
  - CMake ≥ 3.30 and Ninja;
  - `STM32_Programmer_CLI`.

  Add its `GNU-tools-for-STM32/bin`, `CMake/bin`, `Ninja/bin` and `STM32CubeProgrammer/bin`
  directories to `PATH`.
- **A serial terminal** for the UART console, such as `picocom`, `minicom` or PuTTY.
- **Optional:**
  - [STM32CubeMX2](https://www.st.com/en/development-tools/stm32cubemx2.html), only to change the
    peripheral configuration (`Power-DAQ.ioc2`);
  - VS Code with the STM32Cube extension, for debugging;
  - `mosquitto-clients`, to watch the MQTT output;
  - [Doxygen](https://www.doxygen.nl/) 1.9 or later and Graphviz, to build the
    [API documentation](#api-documentation).

## Quick start

```sh
git clone git@github.com:DYLZO4/uG-Power-DAQ.git
cd uG-Power-DAQ/Power-DAQ_cmake

# 1. Configure one build directory per node, giving each a unique name and IP address and the
#    shield version for its input scaling (see Per-node settings; the full-rate DAQ2 stream is on
#    by default)
cmake --preset debug_GCC_NUCLEO-C5A3ZG -B build/node_01 -DNODE_ID=node_01 -DNODE_IP_LAST=50 -DNODE_SHIELD_VERSION=24V
cmake --preset debug_GCC_NUCLEO-C5A3ZG -B build/node_02 -DNODE_ID=node_02 -DNODE_IP_LAST=51 -DNODE_SHIELD_VERSION=24V

# 2. Build
cmake --build build/node_01

# 3. Flash over the ST-LINK and reset
STM32_Programmer_CLI -c port=SWD mode=UR -w build/node_01/Power-DAQ.elf -v -rst

# 4. Watch the console (115200 8N1)
picocom -b 115200 /dev/serial/by-id/*STLINK*
```

Every node is built from the same source; the identity comes only from the CMake options. The
build embeds the firmware version from `git describe` (for example `8338d6b`, or `8338d6b-dirty`
with uncommitted changes). Flash from a clean checkout when the version needs to be traceable, such
as for a test record.

To build without the full-rate stream (JSON snapshots and PTP status only), add
`-DMQTT_PUBLISH_DAQ2=OFF` to the configure step. A build directory remembers the option, so pass
it again to switch back.

The node sends to an MQTT broker at `192.168.99.1:1883` by default. To receive and store the data,
deploy [uG-Historian](https://github.com/DYLZO4/uG-Historian) on that machine; its README covers the
server side.

## Configuration

### Per-node settings

Set the identity and input scaling with CMake options, one build directory per node (see [Quick start](#quick-start)):

| CMake option | Default | Meaning |
|--------------|---------|---------|
| `NODE_ID` | `node_01` | Used in every MQTT topic and in the client ID. It must be unique, and may contain only letters, digits, `_` and `-`. It's fixed at build time on purpose, so a replaced board can keep its historical identity. |
| `NODE_IP_LAST` | `50` | Last octet of the node's static IP address (2–254). There is no DHCP. |
| `NODE_SHIELD_VERSION` | `240V` | Input scaling: `24V` (30 V/V, 495 A/V), `240V` (not set yet; the build stops until it's filled in, in `app/node_config.h`) or `manual`. The scaling is shared by phases A–C and the neutral. |
| `NODE_VOLTAGE_SCALE` | – | `manual` only: volts measured per volt at a voltage ADC pin. |
| `NODE_CURRENT_SCALE` | – | `manual` only: amps measured per volt at a current ADC pin. |

The rest of the network settings are shared by every node, in `Power-DAQ_cmake/app/node_config.h`:

| Setting | Default | Meaning |
|---------|---------|---------|
| `NODE_IP_ADDR0..2` | `192.168.99` | Node subnet. |
| `NODE_NETMASK_ADDR*`, `NODE_GW_ADDR*` | `255.255.255.0`, `192.168.99.1` | |
| `BROKER_IP_ADDR*`, `BROKER_PORT` | `192.168.99.1`, `1883` | MQTT broker (the historian server). |

The Ethernet MAC address is built from the node's IP address: `02:00` followed by the four IP
bytes, so `node_01` at 192.168.99.50 is `02:00:C0:A8:63:32`. It's locally administered, the same on
every boot, and unique wherever the IP addresses are; the PTP clock identity is derived from it.
`main.c` writes it over the generated code's address, which was derived from the chip's unique ID
and came out different on every boot.

### Build options (pass to CMake as `-D<option>=<value>`)

| Option | Default | Meaning |
|--------|---------|---------|
| `MQTT_PUBLISH_DAQ2` | `ON` | Publish every acquisition packet in binary on `daq2/<node>/samples`: ~470 packets/s, ~6.3 Mbit/s. Required to store full-rate data. Turn it off to send only the JSON snapshots and PTP status. |
| `DAQ_SHIELD_PROFILE` | `six` | `six`: VA–VC and IA–IC. `mcu`: eight inputs with neutral subtracted on the node before averaging; use this for phase-to-neutral measurements with the existing historian. `backend`: eight raw inputs without subtraction (requires a receiver implementing it; the current historian stores those voltages unchanged). Neutral profiles average 17 continuous three-rank scans into each 30,637 Hz output frame. |
| `PTP_VERBOSE` | `0` | Logs every PTP message and PI term. It floods the UART, so use it for debugging only. Enable it with `-DCMAKE_C_FLAGS=-DPTP_VERBOSE=1`. |

### Compile-time constants worth knowing

| Constant | File | Default |
|----------|------|---------|
| `PTP_ACTIVE_DELAY_MECHANISM` | `app/ptp/ptp_slave.h` | `PTP_DELAY_MECHANISM_P2P`. Set it to `..._E2E` for an end-to-end network (no peer-to-peer transparent clock). |
| `PTP_SLAVE_DOMAIN` | `app/ptp/ptp_slave.h` | `0` |
| `PTP_DEFAULT_UTC_OFFSET_S` | `app/ptp/ptp_slave.h` | `37`: the TAI − UTC offset used until the grandmaster announces one. |
| Servo gains, step and lock thresholds | `app/ptp/ptp_servo.c` | See [Servo](#servo-ptp_servoc). |
| Channel zero codes, VREF, aperture | `app/daq/daq_task.c` (`SHIELD_INPUTS`, `shield_defaults`) | Nominal schematic values. See [Known limitations](#known-limitations). The gains come from `NODE_SHIELD_VERSION` above. |
| `JSON_INTERVAL_MS`, `SAMPLES_PER_MSG` | `app/mqtt/mqtt_task.c` | 5000 ms, 20 samples |

## Network and PTP setup

1. **Addressing.** Put the nodes and the historian server on one subnet: by default, nodes on
   `192.168.99.50`, `.51` and so on, and the server on `192.168.99.1`. The node never needs a
   route beyond this subnet.
2. **Grandmaster.** It must send IEEE 1588-2008 messages:
   - over Layer 2 (EtherType 0x88F7; UDP transport is not supported);
   - in domain 0;
   - with a 1 s Sync interval, which the servo gains are tuned for.

   One-step and two-step clocks both work, as do 802.1Q VLAN-tagged frames. The node takes the
   TAI − UTC offset from the grandmaster's Announce messages. A grandmaster sending TAI with a
   valid `currentUtcOffset` gives correct UTC timestamps.
3. **Delay mechanism.** By default, the node measures path delay peer-to-peer (Pdelay). Every hop
   between the grandmaster and the node must therefore support it:
   - a direct cable to the grandmaster, or
   - a switch acting as a peer-to-peer transparent clock (the lab uses an FS IES3110-8TFP-R).

   With an end-to-end network, rebuild with `PTP_ACTIVE_DELAY_MECHANISM` set to
   `PTP_DELAY_MECHANISM_E2E`. An ordinary switch that isn't PTP-aware adds variable queueing delay
   and degrades accuracy.
4. **Historian server clock.** Keep it on UTC, preferably synced to the same grandmaster (for
   example with `ptp4l` and `phc2sys`). This keeps the stored timestamps and Grafana's time ranges
   consistent.

## Verifying a node

Work through these checks after flashing:

1. **UART boot output.** Expect lines in this order:
   - `Firmware 8338d6b, node_01 at 192.168.99.50`: check the version, name and address.
   - `PTP: kernel clock 100000000 Hz, nominal addend 0x80000000`
   - `PTP: board MAC = 02:00:C0:A8:63:32` (`02:00` plus the node's IP address)
   - `MQTT connected`
2. **PTP.** Within a few seconds of the first Sync, expect:
   - `PTP: master timescale PTP, UTC offset 37 s (valid)`
   - `PTP servo: measuring frequency offset`
   - `PTP servo: frequency offset = ... ppb`
   - `PTP servo: STEP applied`
   - `PTP: PPS armed, first edge at sec=...`

   After that it prints one `PTP offset (P2P) = 0.000000008 s` line per Sync. Through a transparent clock,
   expect offsets of tens of nanoseconds. Once 8 consecutive offsets are under 1 µs, the `DAQ ...`
   stats line shows `lock=1`.
3. **Acquisition.** In the once-a-second `DAQ` line:
   - `run=1`;
   - `blocks` increasing by ~470 per second;
   - `ov`, `dma` and `drop` staying at 0.

   `tsbad` increases by about 1 per second. That's expected: it's the packet in flight when each
   Sync adjusts the clock rate (see [Timestamps](#timestamps)).
4. **MQTT.** From the server, run:
   ```sh
   mosquitto_sub -h 192.168.99.1 -t 'microgrid/#' -v
   ```
   You should see six waveform messages every 5 s, a `ptp_status/servo` message every second, and
   the retained `status/firmware` message with the version the node runs.
   The full-rate stream: `mosquitto_sub -h 192.168.99.1 -t 'daq2/#' -C 470 | wc -c` should
   print about 780 kB, which is one second of packets.
5. **Synchronisation between nodes.** Probe PB5 on two nodes with identical short leads on a
   2-channel oscilloscope, triggering on one. The skew between the rising edges is the
   node-to-node time error.

## Custom firmware

Everything under `Power-DAQ_cmake/app/` is project code. The STM32CubeMX2-generated code was
changed in a few places, each marked `local edit` and listed under
[Regenerating code](#regenerating-code-with-stm32cubemx2).

This section gives the design. Per-function details (parameters, return values, locking rules,
struct fields) are in Doxygen comments in the source; see [API documentation](#api-documentation).

### Boot sequence and tasks

`main.c`:
1. initialises the system (clocks, HAL, USART2, Ethernet);
2. initialises the PTP hardware clock (`ptp_core_init`) and the servo;
3. starts lwIP with the static address from the build options and `node_config.h`;
4. starts FreeRTOS.

The PTP slave attaches to the network interface when lwIP brings it up.

| Task | Priority | Role |
|------|----------|------|
| `DAQTask` | 26 | Processes completed ADC blocks into timestamped packets. |
| ETH data worker | 18 | Ethernet RX/TX; dispatches PTP frames to the slave. |
| TCPIP | 17 | lwIP core. |
| Timer service | 10 | PTP Delay_Req and Pdelay_Req timers and response timeouts. |
| `MQTTTask` | 8 | Consumes packets, publishes JSON, PTP status and DAQ2. |
| Link monitor | 5 | PHY link state. |
| `DAQStats` | 1 | Prints the counters to the UART once a second. |

Sampling preempts networking on purpose. PTP timestamps are captured in hardware, so delaying
the processing of a PTP message doesn't affect accuracy.

### PTP slave (`app/ptp/`)

A minimal IEEE 1588-2008 ordinary clock (slave only), written directly against the STM32 Ethernet
MAC's timestamping unit.

#### Hardware clock (`eth_ptp.c`)

- **Clock setup.** The MAC's system time runs in digital-rollover (nanosecond) format with a
  20 ns sub-second increment. A 32-bit addend sets the rate:
  - the nominal addend is `2^32 × 50 MHz / f_ptp`, which is `0x80000000` at 100 MHz;
  - it is derived from the actual ETH1PTP kernel clock, so the driver keeps working if SYSCLK
    changes.
- **Timestamping.** Enabled for all received frames. Perfect MAC filters match the PTP multicast
  addresses `01:1B:19:00:00:00` and `01:80:C2:00:00:0E` (peer delay), so the MAC doesn't need
  promiscuous mode.
- **Rate and time changes:**
  - `ptp_set_addend()` applies a fine frequency adjustment.
  - `ptp_step_time()` steps the clock, positive or negative. Negative steps use the two's-complement
    encoding the MAC needs in rollover mode (the same as Linux `stmmac`). Steps were verified at
    +10 s, −3 s, −1.5 s and −250 ms.
  - Every register handshake is bounded. Timeouts are counted in `g_ptp_update_timeouts`.
- **Coherent snapshots for the DAQ.** `ptp_clock_snapshot()` returns, together:
  - the PTP time;
  - the current addend;
  - a step **epoch**;
  - the TIM2 count at which the last rate or phase change took effect.

  A flag held across every register update makes a snapshot taken mid-update report itself
  invalid, rather than pairing the old rate with the new time.
- **1 PPS output.** PB5 is driven by the MAC's flexible PPS output:
  - a 1 Hz, 100 ms-high pulse train whose rising edge falls on each whole PTP second, with 20 ns
    resolution;
  - the pulses are counted from the disciplined clock itself, so they track it exactly;
  - the train is re-armed after every clock step;
  - before the first step, the output is the reset-default pulse of the free-running clock.

#### Protocol and slave state machine (`ptp_protocol.c`, `ptp_slave.c`, `ptp_eth_hooks.c`)

- **Receive path.** The Ethernet driver passes every received frame to `ptp_eth_try_handle_rx()`.
  - The hook recognises EtherType 0x88F7, including frames with a single 802.1Q VLAN tag.
  - It parses the 34-byte common header and dispatches by message type.
  - PTP frames are consumed there and never reach lwIP.
- **Sync / Follow_Up:**
  - The slave follows the master whose Sync it receives in domain 0.
  - With one-step Sync, t1 comes from the Sync itself; with two-step, from the Follow_Up.
  - The `correctionField` values of both messages (transparent-clock residence time and upstream
    link delay) are summed and subtracted.
- **Peer delay (default):**
  - A Pdelay_Req is sent every second to `01:80:C2:00:00:0E`.
  - Pdelay_Resp and Pdelay_Resp_Follow_Up are matched by sequence number and requesting port
    identity, for both one-step and two-step responders.
  - Mean link delay = `((t4 − t1) − (t3 − t2) − correction) / 2`.
  - Each completed Sync then gives `offset = (t2 − t1) − meanPathDelay − correction`.
- **End-to-end delay (compile-time option):** a Delay_Req is sent after each Sync, at a random
  time within a 1 s window, and matched to its Delay_Resp. Responses time out after 500 ms.
- **Transmit timestamps.** Delay_Req and Pdelay_Req are sent through the Ethernet worker with
  TX-timestamp capture requested. The TX-complete callback hands the timestamp back to the slave.
  Only PTP frames request a timestamp.
- **Announce.** The slave reads `currentUtcOffset`, `currentUtcOffsetValid` and `ptpTimescale` from
  the followed master's Announce messages.
  - This offset converts PTP (TAI) time to UTC for publishing, so a leap second needs no firmware
    change.
  - On an ARB timescale, no offset is applied.
  - Until a valid Announce arrives, `PTP_DEFAULT_UTC_OFFSET_S` (37 s) is used.
  - A change of master clears the stored value.
- **No best master clock algorithm.** The node assumes one grandmaster per domain.

#### Servo (`ptp_servo.c`)

A proportional-integral (PI) servo acting on the addend:

1. **Frequency estimate.** On the first offset, the addend is held at nominal. Over a 4 s baseline
   of master time, the drift in offset gives the oscillator's frequency error. The integral term
   is pre-loaded with that error.
2. **Step.** The clock is stepped to remove the initial offset, so the PI loop starts close to
   lock.
3. **PI loop.**
   - The gains (Kp = 15/16, Ki = 2/15 in addend units per ns) place both closed-loop poles at
     about 0.75 for a 1 s Sync interval. This balances rejection of timestamp noise against
     tracking of temperature-driven drift.
   - The gains are scaled by `nominal_addend / 2^31`, so the poles hold at other clock frequencies.
   - Anti-windup: the integral and the total correction are clamped to ±1/128 of nominal.
   - Offsets above 1 ms step the clock again.
   - An implausible frequency estimate, or master time going backwards, restarts the estimate.
4. **Lock indication.** `ptp_servo_is_locked()` is true when all of these hold:
   - the PI loop is running;
   - the last 8 offsets were within 1 µs;
   - a Sync arrived within the last 3 s.

   It flags data timestamps only and doesn't change the loop.
5. **Status.** Every update records the offset, path delay, frequency correction (ppb), state,
   lock and step. The MQTT task publishes this record.

Measured in the lab, through a peer-to-peer transparent-clock switch with a hardware grandmaster:
- servo offsets of +1.7 ± 19.8 ns;
- the node's PPS within 130 ± 30 ns of the grandmaster's. That figure is an upper bound, because
  the probe leads were mismatched.

### Acquisition pipeline (`app/daq/`)

#### Sampling

- **Triggering.** TIM1 uses HCLK and `ADSYNC`. One TRGO2 update starts ADC1, ADC2 and ADC3 on
  the same clock edge; TIM1 then stops in one-pulse mode. The ADCs remain in continuous scan
  mode, with discontinuous mode and hardware oversampling disabled.
- **Raw scans.** Each ADC performs one conversion per rank at 1.5625 MSPS, with no programmed
  guard gaps: 64 HCLK ticks (3 sampling + 13 SAR clocks at HCLK/4) per conversion.

  | Rank | ADC1 | ADC2 | ADC3 |
  |------|------|------|------|
  | 1 | VA | VB | VC |
  | 2 | IA | IB | IC |
  | 3, neutral profiles only | IN | IB (discarded) | VN |

  Six-input scans repeat every 1.28 µs; eight-input scans repeat every 1.92 µs. All phase
  voltages share an instant, as do all phase currents. Currents follow voltages by **640 ns**;
  neutral readings follow voltages by **1280 ns**. These offsets are transmitted in every packet.
- **Output frames.** Software averages successive same-channel samples across 26 complete raw
  scans in six-input mode (33.28 µs, **30,048 frames/s**) or 17 scans in neutral mode (32.64 µs,
  **30,637 frames/s**). Accumulators carry across DMA blocks, and output packets still contain
  64 frames by default. This is block averaging, with the limited alias rejection of a boxcar filter.
- **DMA.** Each ADC has a linked-list ring of 4 blocks, each holding **256 complete raw scans**.
  The three rings reserve 36 KiB in total. The task averages one completed block while DMA writes
  the next. The interrupt queues a block once all three ADCs have completed it, checking
  that:
  - the completion arrived on time against TIM2;
  - the ring slot wasn't reused before processing;
  - the ADC hasn't flagged an overrun.

#### Timestamps

- **TIM2.** It runs free from HCLK, the same clock as the PTP counter. One TIM2 tick is therefore
  `20 ns × addend / 2^32` of PTP time.
- **Start phase.** At capture start, TIM1's actual start phase is measured against TIM2 rather than
  assumed.
- **Packet mapping.** When a packet is complete, a coherent PTP snapshot is taken alongside a
  TIM2 reading. Every frame's time is computed as the **centre of its contributing same-channel
  samples**, in PTP time. A fixed trigger-to-sampling aperture (~150 ns, uncalibrated) is included.
- **`TIME_VALID`.** A packet is marked time-valid only if no PTP rate or phase change happened
  since its earliest contributing sample. In practice, the packet in flight when each Sync adjusts
  the rate (about 1 in 470) is flagged. Its timestamps are still continuous to within nanoseconds,
  and the historian keeps it after checking.
- **Packet metadata.** Each packet carries:
  - the **PTP epoch**, so consumers never interpolate across a clock step;
  - a **timing uncertainty** (mapping + aperture);
  - `PTP_LOCKED`;
  - the grandmaster's timescale and UTC offset.

#### Processing and recovery

- **Scaling.** Each sum is scaled to volts or amps:
  `(sum − zero_code × accumulation) × −units_per_volt × VREF / (4096 × accumulation)`.
  The minus sign is there because the shield's front end inverts.
- **Neutral (`mcu` profile).** At each raw phase-voltage instant, VN is interpolated as
  `(2 × previous_scan_VN + current_scan_VN) / 3`, then subtracted from VA, VB and VC before
  averaging. The preceding VN is 640 ns before V; the current VN is 1280 ns after it. The first
  raw scan supplies history; subsequent scans all contribute to contiguous averaging groups.
  Raw averaged VN and IN are also transmitted. `PHASE_NEUTRAL` and `NEUTRAL_INTERPOLATED`
  identify the corrected phase voltages. No historian changes are needed.
- **Buffering.** Packets come from a 12-slot pool and go to a ready queue. The DAQ task never
  blocks: with no free slot, one output packet's frames are dropped and counted. Averaging and
  neutral history continue, so the drop also shows as a gap in
  `first_output_index`.
- **Ring ownership.** It is checked both before and after processing, so data that DMA has
  already overwritten is never published.
- **Fault recovery.** On a DMA error or overrun, ADC stop requests are issued immediately in the interrupt.
  The DAQ task then stops the ADCs and DMA (with bounded waits), waits 10 ms, and restarts
  capture.
- **Stall detection.** The interrupt's checks only run when a block completes, so they can't see
  the interrupts stopping altogether (a lost IRQ, a hung DMA channel, a stopped trigger). The DAQ
  task therefore also checks, every time it wakes (at least every 20 ms), that a block has arrived
  within the last 100 ms (`DAQ_STALL_MS`) while capture is running. If not, it counts
  a stall, sets fault 5, and takes the same restart path.
- **Reconfiguration at run time.** `daq_request_config()` validates a new configuration (pins,
  channels, accumulation, frames per packet, gains, aperture) and applies it with a controlled
  restart. Each restart increments `config_epoch`.
- **Host-testable maths.** `daq_layout.h` and `daq_math.h` hold the scan layout and timing
  arithmetic with no hardware access. Run the continuous-scan, DMA-boundary, neutral-alignment
  and timestamp tests using a native compiler:

  ```sh
  cmake -S Power-DAQ_cmake/tests -B Power-DAQ_cmake/build/host-tests
  cmake --build Power-DAQ_cmake/build/host-tests
  ctest --test-dir Power-DAQ_cmake/build/host-tests --output-on-failure
  python Power-DAQ_cmake/tests/test_historian_compat.py ../uG-Historian
  ```

  The compatibility test uses NumPy and reads the historian's existing decoder without modifying it.

### MQTT publishing (`app/mqtt/`)

The MQTT task is the only consumer of the ready queue, and it releases every packet as soon as it
has used it.

- **Connection:**
  - lwIP MQTT client with client ID `mqttc-<NODE_ID>` and a 60 s keep-alive;
  - connection attempts at most once a second, with a 10 s deadline;
  - automatic reconnection after the broker is lost;
  - the session is dropped when the Ethernet link goes down.
- **QoS and drops.** Everything is published at QoS 0: a stale retransmitted sample is of no use.
  A publish that can't be queued is dropped and counted, never waited for.
- **JSON waveforms.** Every 5 s, the task collects one 50 Hz cycle per channel across consecutive
  packets: 20 samples, one every 30th frame, so `dt_ns` = 998,424.
  - A cycle starts only on a time-valid packet.
  - It restarts on a frame gap or a PTP step, so the 20 samples are contiguous and share one time
    base.
  - Each of the six channels is published to its own topic.
- **PTP status.** Published once per servo update.
- **DAQ2.** Every packet's bytes, published as-is (unless built with `MQTT_PUBLISH_DAQ2=OFF`).
- **Old heartbeat topic.** On connect, the node publishes an empty retained message to the old
  heartbeat topic, which clears what earlier firmware left on the broker. The node has no
  heartbeat or Last Will: the historian judges node health from the age of its data.
- **Number formatting.** newlib-nano's `printf` has no `%f` or `%lld`, so the payloads are built
  with small fixed-point and 64-bit formatting helpers.

### Ethernet and lwIP changes

These are fixes and tuning in the Ethernet glue (`middleware/lwip/interfaces/ethernet/`), the HAL
Ethernet driver and `lwipopts_user.h`, needed to sustain the full-rate stream:

- **Memory bugs:**
  - Fixed an undersized TX buffer allocation that wrote past its heap block.
  - Fixed pbuf leaks on chained TX, on failed or errored TX, and on RX.
- **Reliability:**
  - RX on a full TCPIP mailbox is dropped and counted, instead of re-feeding a modified chain.
  - Hardware RX/TX events are coalesced into a flag plus a 1 ms worker poll, so they can't be lost
    when a queue fills.
  - TX `HAL_BUSY` retries are bounded at 20 ms.
  - TX chains longer than the DMA descriptor limit are sent as one contiguous copy. They
    previously caused endless TCP retransmission.
  - A received timestamped frame whose context descriptor isn't ready yet is kept, instead of
    being lost.
- **lwIP sizing:**
  - `MEM_SIZE` 32 KB, `TCP_SND_BUF` 12 × MSS, `TCP_SND_QUEUELEN` 48, `MEMP_NUM_TCP_SEG` 64;
  - MQTT output ring 8 KB (it fits one maximum DAQ2 packet), with 16 publishes in flight;
  - a full TX queue returns `ERR_MEM` immediately instead of blocking for up to 1 s.
- **Counters** are kept in `g_eth_pipeline_stats` (`app/eth_stats.h`).

Verified with a 10 ms MQTT publish flood: 36,000 publishes in 90 s with no failures, while PTP held
±61 ns.

### RTOS configuration and fault handling

- **FPU context saving** (`configENABLE_FPU = 1`) is on. The build is hard-float, and without it
  tasks using floats corrupt each other's registers.
- **Stack-overflow (method 2) and malloc-failed hooks** are in `app/rtos_hooks.c`. They record
  the fault and task name in `g_rtos_fault` and `g_rtos_fault_task`, break into an attached
  debugger, and halt.
- **Heap** is 48 KB. The DAQ and MQTT tasks have 1024-word stacks.
- **UART output** waits at most 2 ms per byte, so a stuck UART can't hang the system.

## Wire formats

### JSON waveform: `microgrid/<node>/<voltage|current>/phase_<a|b|c>`

```json
{"ts":1791696297692880523,"sync":1,"dt_ns":998424,"v":[230.12,229.80, ... 20 values]}
```

| Field | Meaning |
|-------|---------|
| `ts` | UTC Unix time in nanoseconds of the first averaged sample. It is the centre of its contributing same-channel conversions, in PTP time minus the TAI − UTC offset. Currents are stamped 640 ns after their voltages. |
| `sync` | `1` if the PTP servo was locked when the cycle started. Integers are used because Telegraf drops JSON booleans. |
| `dt_ns` | Sample spacing. Sample *k* was taken at `ts + k × dt_ns`. |
| `v` | Volts or amps, with 2 decimal places. |

### PTP status: `microgrid/<node>/ptp_status/servo`

```json
{"ts":1791696297692880523,"offset_ns":12,"path_delay_ns":355,"freq_ppb":18010,"state":2,"locked":1,"stepped":0,"utc_offset_s":37,"utc_announced":1}
```

| Field | Meaning |
|-------|---------|
| `ts` | The grandmaster's time (t1) of that Sync, in UTC ns. |
| `offset_ns`, `path_delay_ns` | The measured offset from the grandmaster, and the path delay used for it. |
| `freq_ppb` | Frequency correction applied, relative to nominal. |
| `state` | `0` no Sync yet, `1` estimating frequency, `2` PI loop running. |
| `locked`, `stepped` | Lock indication; whether this update stepped the clock. |
| `utc_offset_s`, `utc_announced` | TAI − UTC applied to all timestamps, and `1` if it came from the grandmaster's Announce rather than the 37 s default. |

### Firmware version: `microgrid/<node>/status/firmware`

```json
{"ts":1791782417800117923,"firmware":"8338d6b"}
```

Published once per MQTT connection, after the first PTP clock step so that `ts` is real time. It's
retained, so `mosquitto_sub -t 'microgrid/+/status/firmware' -v` shows what every node runs. The
historian's Telegraf keeps `firmware` as a string field.

### DAQ2 binary packet: `daq2/<node>/samples`

A 128-byte little-endian header followed by `frames × channels` `float32` values in row order. The
structure is `daq_packet_t` in `app/daq/daq_task.h`, and [uG-Historian's
`daq2-ingest/daq2.py`](https://github.com/DYLZO4/uG-Historian) is a reference decoder.

| Field | Type | Meaning |
|-------|------|---------|
| `magic`, `version`, `header_bytes` | u32, u16, u16 | `"DAQ2"` (0x32514144), 2, 128 |
| `sequence` | u64 | +1 per packet built. |
| `first_output_index` | u64 | Frame index since capture start; gaps mean dropped data. |
| `first_time_ns` | u64 | PTP (TAI) time of frame 0, column 0. |
| `period_q32_ns` | u64 | Frame period in ns × 2³². |
| `decimation`, `frames` | u16, u16 | Raw conversions per frame; frames in this packet. |
| `flags` | u32 | 1 `PTP_LOCKED`, 2 `TIME_VALID`, 4 `APERTURE_CALIBRATED`, 8 `PTP_TIMESCALE`, 16 `UTC_OFFSET` (bits 16–31 then hold TAI − UTC as int16 seconds), 32 `NEUTRAL`, 64 `PHASE_NEUTRAL`, 128 `NEUTRAL_INTERPOLATED`. |
| `ptp_epoch` | u32 | Changes on every clock step; don't interpolate across one. |
| `uncertainty_ns` | u32 | Mapping + aperture uncertainty. It excludes PTP and analogue error. |
| `config_epoch` | u32 | Changes on every capture (re)start. |
| `nominal_raw_hz` | u32 | Conversion rate per ADC. |
| `channels`, `ranks`, `neutral_mode` | u16, u8, u8 | 6 or 8 columns; ranks per raw scan; profile. |
| `rank_period_ticks`, `accumulation`, `reserved` | u32, u16, u16 | 64 ticks per raw conversion; complete scans averaged per output frame; 0. |
| `value_ids[8]` | u8 | Signal in each column (VA, VB, VC, IA, IB, IC, VN, IN = 0–7; 255 unused). |
| `offset_ns[8]` | u32 | Sampling offset of each column from column 0. |
| `frame_period_ticks`, `reserved_tail[2]` | u32 | |

Column *c* of frame *i* was sampled at
`first_time_ns + ((i × period_q32_ns) >> 32) + offset_ns[c]`.

## UART diagnostics

USART2 runs at 115200 8N1 on the ST-LINK virtual COM port (`/dev/serial/by-id/*STLINK*` on Linux).
Besides the PTP lines described under [Verifying a node](#verifying-a-node), `DAQStats` prints
three lines every second:

```
DAQ run=1 mode=0 cols=6 accum=26 blocks=... ov=0 dma=0 drop=0 tsbad=... cycles=... fault=0 restarts=0 stalls=0 lock=1
MQTT conn=1 connfail=0 json=... json_drop=0 ptp=... daq2=... daq2_drop=0 cbfail=0
SYS ETH full=0 txerr=0 rxdrop=0 lin=... readymax=... heapmin=... daqstack=... ptp_timeouts=0
```

| Counter | Meaning |
|---------|---------|
| `ov`, `dma`, `drop` | ADC/DMA overruns, DMA errors, and output packets dropped for lack of a packet slot. All should stay at 0. |
| `blocks` | Processed raw DMA blocks, about 3052/s for six inputs or 2035/s with neutral. |
| `tsbad` | Packets not time-valid. About 1 per second is normal. |
| `cycles` | Worst raw-block processing time, in CPU cycles, including preemption. Blocks arrive every 32,768 cycles (six inputs) or 49,152 cycles (neutral). Sustained processing must keep up with that cadence. |
| `fault` | Last fault: 1 DMA, 2 overrun, 3 raw queue full, 4 start failed, 5 stall, 7 stop unconfirmed. |
| `restarts`, `stalls` | Capture restarts after a fault, and how many of them were stalls (see [Processing and recovery](#processing-and-recovery)). All should stay at 0. |
| `json_drop`, `daq2_drop`, `cbfail` | Publishes that couldn't be queued, or that failed later. |
| `full`, `txerr`, `rxdrop`, `lin` | Ethernet queue-full events, TX errors, RX drops, and TX chains sent as a contiguous copy. |
| `readymax`, `heapmin`, `daqstack` | Ready-queue high-water mark, minimum free heap, and DAQ task free stack (words). |

## API documentation

Everything under `Power-DAQ_cmake/app/` has Doxygen comments: each file, function, struct field,
enum value and macro. Public functions are documented in their headers. Static helpers and
file-scope variables are documented in the `.c` files. `Power-DAQ_cmake/Doxyfile` turns them into
browsable HTML with a search box, a file tree, include graphs and cross-linked source.

Install Doxygen and Graphviz (for the graphs), for example:

```sh
sudo pacman -S doxygen graphviz        # Arch
sudo apt install doxygen graphviz      # Debian/Ubuntu
brew install doxygen graphviz          # macOS
```

On Windows, use the installers from [doxygen.nl](https://www.doxygen.nl/download.html) and
[graphviz.org](https://graphviz.org/download/), and make sure both are on `PATH`.

Then, from `Power-DAQ_cmake/`:

```sh
doxygen Doxyfile
xdg-open docs/html/index.html          # macOS: open, Windows: start
```

The output goes to `Power-DAQ_cmake/docs/`, which git ignores. Regenerate it after changing the code;
it takes a few seconds. Without Graphviz, set `HAVE_DOT = NO` in the `Doxyfile`.

Warnings go to `docs/doxygen-warnings.log` instead of the terminal. The code currently builds with
none, so anything in that file comes from a recent change: usually a new function, field or
parameter without a comment. When adding code, follow the existing style:

```c
/**
 * @brief One-line summary.
 *
 * Optional detail: units, locking rules, what callers must do.
 *
 * @param offset_ns   What it is, with units.
 * @param[out] status Filled in on success.
 * @return What true/false or the value means.
 */
bool example(int64_t offset_ns, example_status_t *status);

typedef struct {
  uint32_t count;   /**< Trailing comments for struct fields and enum values */
} example_t;
```

`PREDEFINED` in the `Doxyfile` stands in for the CMake definitions, so Doxygen sees a valid
shield configuration in `node_config.h`. It also hides `__attribute__((...))` so aligned buffers
parse correctly. Add to it if a new compile-time option makes Doxygen skip or misread code.

## Regenerating code with STM32CubeMX2

`Power-DAQ.ioc2` is the STM32CubeMX2 project. Regenerating code overwrites `generated/`, so these
local edits (all marked `local edit` in the source) must be re-applied:

| File | Edit |
|------|------|
| `generated/middleware/FreeRTOSConfig.h` | `configENABLE_FPU 1`, `configCHECK_FOR_STACK_OVERFLOW 2`, `configUSE_MALLOC_FAILED_HOOK 1`, `configTIMER_TASK_PRIORITY 10`, `configTOTAL_HEAP_SIZE 49152` |
| `generated/middleware/mx_freertos_app.c` | DAQ task at priority 26 with a 1024-word stack, MQTT task at priority 8, and the `DAQStats` task |
| `generated/middleware/mx_lwip.h` | Data worker priority 18, link monitor priority 5, TX queue timeout 0 |

`generated/middleware/lwipopts_user.h` is generated only once and is not overwritten. The PTP hooks
and fixes in `middleware/lwip/interfaces/ethernet/eth_interface_freertos.c` and
`stm32c5xx_drivers/hal/stm32c5xx_hal_eth.c` are outside `generated/`. Check them with `git diff`
after regenerating anyway.

## Repository layout

```
Power-DAQ.ioc2                 STM32CubeMX2 project (peripherals, clocks, middleware)
Power-DAQ_cmake/
├── main.c                     Boot: system init, PTP clock, lwIP, tasks
├── app/                       Project code
│   ├── node_config.h          Per-node ID, IP and broker
│   ├── ptp/                   PTP hardware clock, protocol, slave, servo, Ethernet hooks
│   ├── daq/                   ADC/DMA acquisition, timestamping, packet format
│   ├── mqtt/                  MQTT client, JSON, PTP status and DAQ2 publishing
│   ├── eth_stats.h            Ethernet pipeline counters
│   └── rtos_hooks.c           FreeRTOS fault hooks
├── generated/                 STM32CubeMX2 output (see local edits above)
├── middleware/                FreeRTOS, lwIP and the Ethernet interface glue
├── stm32c5xx_drivers/         ST HAL/LL drivers
├── cmake/                     Toolchain, generated source lists, fw_version.cmake (build version)
├── CMakeLists.txt             Project files and build options
├── CMakePresets.json          debug_GCC_NUCLEO-C5A3ZG preset
└── Doxyfile                   API documentation config (output in docs/, not committed)
```

## Known limitations

- **Calibration.**
  - Channel zero codes and VREF (3.3 V) are the shield's nominal schematic values, and the
    per-version gains are nominal too.
  - The trigger-to-sampling aperture (~150 ± 500 ns) and the front end's phase response are not
    calibrated.
  - Absolute amplitude, phase and power accuracy depend on a calibration that hasn't been done yet.
- **Path asymmetry.** PTP assumes equal delays in both directions. Fixed asymmetry in the PHYs and
  cabling appears as a constant offset that the servo can't see.
- **PTP scope.**
  - Slave only.
  - Layer 2 transport only.
  - No best master clock algorithm.
  - Delay_Req and Pdelay_Req are sent untagged, even on a VLAN-tagged network.
- **Network.** The IP address is static and the node ID is fixed at build time. MQTT has no
  authentication or TLS, which is acceptable only on an isolated network.
- **Loss is silent at QoS 0.** If the broker or historian can't keep up, data is dropped without
  the node knowing. The loss shows only in the historian's completeness measure and counters.

## License

Project code is licensed under the [MIT License](LICENSE). Bundled third-party components retain
their respective licenses and copyright notices.
