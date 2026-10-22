# Drone Charging Station Monitor

Firmware that simulates a 4-pad drone wireless charging station on an **ESP32-S3**. Each pad runs a full charge-cycle state machine (docking, constant-current, constant-voltage, full, fault, recovery) and streams live telemetry over TCP in the **socketcand ASCII protocol**. Any socketcand-compatible tool, such as `python-can` or `candump`, can read it without CAN hardware.

**Status:** the firmware is complete and runnable. The Python client tooling is planned, not written (see [Roadmap](#roadmap)).

**Stack:** C, ESP-IDF, FreeRTOS (tasks and queues), lwIP sockets, Wi-Fi.

## Quick start

```bash
cd firmware
# 1. Put your Wi-Fi name and password in sdkconfig.defaults (see below)
# 2. Build, flash and watch the log
idf.py set-target esp32s3
idf.py build flash monitor
```

The monitor log prints the board's IP address once Wi-Fi connects. Then connect from any machine on the same network:

```bash
nc <board-ip> 29536
< hi >
< open can0 >
< ok >
< rawmode >
< frame 10010002 23.424242 FF3C805002040101 >   # telemetry now streams
```

Requires [ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/get-started/) v5.x.

---

## Architecture

```
┌─────────────────────────────────────────────────────┐
│                    ESP32-S3                          │
│                                                      │
│  pad_task_0 ─┐                                       │
│  pad_task_1 ─┤──► FreeRTOS Queue ──► broadcast_task ──► TCP :29536
│  pad_task_2 ─┤         (depth 40)        │            │
│  pad_task_3 ─┘                      accept_task       │
└─────────────────────────────────────────────────────┘
                                           │
                                    Python client(s)
                                      (up to 4)
```

---

## Firmware

### Build & Flash (ESP-IDF)

```bash
# Activate ESP-IDF environment (path depends on your install)
. $HOME/esp/esp-idf/export.sh

# Build
idf.py build

# Flash to board
idf.py flash

# Open serial monitor
idf.py monitor

# List connected serial devices (macOS: /dev/cu.*, Linux: /dev/ttyUSB* or /dev/ttyACM*)
ls /dev/cu.* /dev/tty{USB,ACM}* 2>/dev/null
```

Wi-Fi credentials are set in `firmware/sdkconfig.defaults`. Do not commit real credentials. If you already built once, delete `firmware/sdkconfig` so the new defaults are picked up.

```
CONFIG_EXAMPLE_WIFI_SSID="your_ssid"
CONFIG_EXAMPLE_WIFI_PASSWORD="your_password"
```

---

### File Overview

| File                          | Purpose                                                              |
| ----------------------------- | -------------------------------------------------------------------- |
| `main/main.c`                 | Entry point — init NVS, Wi-Fi, queue, start server and pad simulator |
| `main/pad_sim.c/.h`           | 4-pad state machine simulation, fault injection                      |
| `main/can_frame.c/.h`         | CAN frame struct, socketcand frame encoder/decoder                   |
| `main/socketcand_server.c/.h` | TCP server, client management, broadcast loop                        |

---

### Pad Simulator (`pad_sim`)

Four FreeRTOS tasks (`pad_0`–`pad_3`), each ticking every **100 ms**. Pads stagger their startup by `pad_id × 3 s` so they don't all cycle in lockstep.

#### State Machine

```
EMPTY ──(2s)──► DOCKING ──(aligned)──► CHARGING_CC ──(80% SoC)──► CHARGING_CV ──(100%)──► FULL ──(3s)──► EMPTY
                                              ▲                                                │
                                              │                                                │
                                         RECOVERING ◄──(5s)── FAULT ◄──── inject_fault()
```

| State         | Voltage   | Current  | Notes                                              |
| ------------- | --------- | -------- | -------------------------------------------------- |
| `EMPTY`       | 0 V       | 0 A      | No drone; transitions to DOCKING after 2 s         |
| `DOCKING`     | 40 V      | ramps up | `alignment_mm` decreases 8 mm/tick from 80 → 0     |
| `CHARGING_CC` | 40–56.4 V | 5 A      | Constant current; SoC 0 → 80 % in ~120 ticks       |
| `CHARGING_CV` | 58.4 V    | decays   | Exponential decay: `5 × e^(-0.5t)`; SoC 80 → 100 % |
| `FULL`        | 58.4 V    | 0 A      | Holds for 3 s then drone departs                   |
| `FAULT`       | —         | 0 A      | Holds 5 s, then transitions to RECOVERING          |
| `RECOVERING`  | —         | 0 A      | Holds 3 s, then resumes CHARGING_CC                |

#### Fault Injection

Faults are injected externally (via the Python client or `socketcand_server`) by calling:

```c
pad_sim_inject_fault(uint8_t pad_id, uint8_t fault_type);
```

| `fault_type` | Flag set           | Meaning                    |
| ------------ | ------------------ | -------------------------- |
| `3`          | `FLAG_OVERCURRENT` | Overcurrent                |
| `4`          | `FLAG_OVERTEMP`    | Overtemperature            |
| `5`          | `FLAG_MISALIGN`    | Misalignment               |
| any          | `FLAG_FAULT`       | General fault (always set) |

---

### CAN Frame (`can_frame`)

Every pad emits one 8-byte telemetry frame per tick.

#### `pad_telemetry_t` layout (packed, 8 bytes)

| Bytes | Field          | Type       | Example                            |
| ----- | -------------- | ---------- | ---------------------------------- |
| 0–1   | `voltage_mv`   | `uint16_t` | `48200` → 48.200 V                 |
| 2–3   | `current_ma`   | `uint16_t` | `5000` → 5.000 A                   |
| 4     | `soc`          | `uint8_t`  | `0`–`100` %                        |
| 5     | `pad_state`    | `uint8_t`  | `pad_state_t` enum                 |
| 6     | `alignment_mm` | `uint8_t`  | `0`=perfect, `80`=max misalignment |
| 7     | `flags`        | `uint8_t`  | `FLAG_*` bitmask                   |

#### Flag bitmask

| Bit | Constant             | Meaning               |
| --- | -------------------- | --------------------- |
| 0   | `FLAG_FAULT`         | General fault active  |
| 1   | `FLAG_RECOVERING`    | Pad in recovery       |
| 2   | `FLAG_DRONE_PRESENT` | Drone is on pad       |
| 3   | `FLAG_OVERCURRENT`   | Overcurrent fault     |
| 4   | `FLAG_OVERTEMP`      | Overtemperature fault |
| 5   | `FLAG_MISALIGN`      | Misalignment fault    |

#### CAN IDs

```
Pad 0 → 0x10010000
Pad 1 → 0x10010001
Pad 2 → 0x10010002
Pad 3 → 0x10010003
```

---

### Socketcand Server (`socketcand_server`)

TCP server on **port 29536** (standard socketcand port). Supports up to **4 simultaneous clients**.

Two FreeRTOS tasks:

- **`accept_task`** (priority 6) — `socket → bind → listen → accept` loop. Sends `< hi >` on new connection.
- **`broadcast_task`** (priority 5) — reads `can_frame_t` from the queue, formats and broadcasts to all clients. Also polls for incoming commands using `MSG_DONTWAIT` so it never blocks on a slow client.

#### Wire Protocol

Frames are streamed as socketcand ASCII:

```
< frame 10010002 23.424242 FF3C805002040101 >
         ^CAN ID ^timestamp  ^8 bytes hex
```

#### Supported Commands (client → ESP32)

| Command                   | Response   | Effect                     |
| ------------------------- | ---------- | -------------------------- |
| `< open can0 >`           | `< ok >`   | Acknowledge channel open   |
| `< rawmode >`             | —          | Enable raw frame streaming |
| `< echo >`                | `< echo >` | Ping / keepalive           |
| `< send CANID DLC DATA >` | —          | Inject fault into a pad    |

Fault injection via send:

```
< send 10010002 2 0400 >
                  ^ fault_type=4 (overtemp) to pad 2 (low nibble of CAN ID)
```

---

## Roadmap

The Python side has not been started. Planned:

| Module | Description |
|---|---|
| `client.py` | TCP client that connects to the socketcand server |
| `decoder.py` | Parse socketcand ASCII frames into structured telemetry |
| `dashboard.py` | Live display of pad states |
| `logger.py` | Record telemetry to file |
| `inject_fault.py` | CLI to send fault-injection commands |
| `test_suite.py` | Automated tests against the simulator |

---

## Hardware

- **Board**: ESP32-S3-DevKit
- **Transport**: Wi-Fi (TCP)
- **FreeRTOS tick rate**: 1000 Hz (1 ms resolution)
- **Main task stack**: 8192 bytes
