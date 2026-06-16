# AO SLP 010 — Bench Test Build (Board A)

> **BENCH USE ONLY — NOT FIELD-SAFE.**
> Use `AO_SLP_010.ino` for deployed units.

## Overview

This is the Arduino sketch for **Board A** (master) of the AO SLP 010 trailer system. It runs on an **ESP32-S3-ETH-8DI-8RO** and is responsible for all motion control, I/O, and cloud telemetry. Board B (unchanged sketch) is a subordinate node connected via RS485.

The bench build differs from production in three deliberate ways:

- Mast and panel controls are **momentary** (hold-to-run) — no motion latch
- Mast interlocks are **removed** — moves on button press; stops only at limits or timeout
- Anti-theft is **disabled** — the unwired tracker line (DI01) won't lock the bench

---

## Hardware

| Component | Detail |
|---|---|
| MCU | ESP32-S3-ETH-8DI-8RO |
| Local I/O expander | TCA9534 at I2C address `0x20` (SDA=42, SCL=41) |
| Board B link | RS485 via Serial1 (TX=17, RX=18), 115200 baud |
| Cloud | Datacake via MQTT (`mqtt.datacake.co`) |

### Input map (DI 1–16)

| DI | Signal |
|---|---|
| 1 | Alarm input |
| 2 | Panel open switch |
| 3 | Panel close switch |
| 4 | Panel closed — left sensor |
| 5 | Panel closed — right sensor |
| 6 | Mast up limit (0V = limit reached) |
| 7 | Mast lower / seated limit (0V = seated) |
| 8 | Brake lock switch (HIGH = lock, LOW = return) |
| 9 | Brake pull-limit (0V = limit reached) |
| 10 | Right light button |
| 11 | Left light button |
| 12 | Mast up button |
| 13 | Mast down button |
| 14 | Brake pull-limit sensor |
| 15 | E-stop / lockout (NC — wire-break = active) |
| 16 | Shore power plug sense |

### Output map (Relay 1–16)

| CH | Function |
|---|---|
| 1 | Mast up (H-bridge A) |
| 2 | Mast down (H-bridge B) |
| 3 | Panel open (H-bridge A) |
| 4 | Panel close (H-bridge B) |
| 5 | Right light |
| 6 | Left light |
| 7 | Siren |
| 8 | Ambient light |
| 9 | Buzzer |
| 10 | Brake lock (H-bridge A) |
| 11 | Brake unlock (H-bridge B) |
| 16 | Park / courtesy light |

---

## Per-Trailer Configuration

Before flashing, edit the top of the sketch:

```cpp
const char* WIFI_SSID   = "REPLACE_WIFI_SSID";
const char* WIFI_PASS   = "REPLACE_WIFI_PASS";
const char* DEVICE_UUID = "...";        // unique per trailer
const char* MQTT_TOKEN  = "...";        // Datacake API token (used as both username and password)
```

---

## Control Philosophy

Every remote (Datacake) command passes through the **same guards as the physical button**. There is no raw relay bypass. The only exception is the guarded emergency brake release (see below).

### Operating Modes

Set via the `MODE` Datacake field or saved to flash:

| Mode | Value | Behaviour |
|---|---|---|
| Normal | 0 | Standard guarded operation |
| Driving | 1 | Auto-stow: close panels, lower mast; lights disabled |
| Secure | 2 | Close panels at night (requires `isNight()` implementation) |
| Site | 3 | Auto-raise mast to limit; brake auto-locks |

---

## Motion Control

### Mast

The mast state machine (`mastSt`) has five states: `IDLE → PREBEEP_UP → UP → PREBEEP_DN → DOWN`.

Before any movement, the buzzer fires **3 pre-move beeps**. Movement stops on:
- limit switch (0V)
- timeout (`MAST_TIMEOUT_MS`, default 45 s)
- button/request released (bench mode, momentary)

H-bridge dead-time is enforced — the off-side relay is always de-energised before the on-side is set.

### Panels

Similar state machine (`pnlSt`): `IDLE → OPENING / CLOSING`. Stops on timeout (`PANEL_TIMEOUT_MS`, default 180 s) or when the request is released. Closed-panel sensors (DI 4 & 5, PNP-NC: LOW = closed) are monitoring-only in bench mode; actuators rely on their own internal limits.

### Lights

Right and left lights follow their buttons or remote requests, but are **disabled in Driving mode**.

---

## E-Brake (Bench Behaviour)

DI 08 (brake lock switch) controls direction:

- **HIGH** → lock: energise lock relay, drive actuator toward pull-limit (DI 14). Stop and hold when limit reached.
- **LOW** → return: energise unlock relay for `BRAKE_RETURN_MS` (60 s); actuator's own internal limit ends travel.

On boot, `brakeInit()` reads the switch position and drives to match immediately.

### Emergency Brake Release

A two-step, time-limited override:

1. Arm: send `BRAKE_EMERG_ARM=1` via Datacake
2. Fire within 30 s: send `BRAKE_EMERGENCY_RELEASE=1`

This forces the unlock relay for 60 s regardless of all other interlocks. It overrides anti-theft brake logic too.

---

## RS485 Board B Link

Board A polls Board B every 40 ms. Frame format:

| Byte | A→B | B→A |
|---|---|---|
| 0 | `0xA5` header | `0x5A` header |
| 1 | `0x01` (master) | `0x02` (slave) |
| 2 | Output byte (relays 9–16) | Input byte (DI 9–16) |
| 3 | CRC-8 | CRC-8 |

If no valid response is received within 1 s (`LINK_TIMEOUT_MS`), `linkLost` is set. In that state: motion stops, lights flash, and Board A continues operating safely without Board B's inputs.

---

## Datacake MQTT

**Publish:** `dtck-pub/<slug>/<UUID>/<FIELD>`
**Subscribe:** `dtck/<slug>/<UUID>/+`

Telemetry is published **on change** for low datapoint consumption, plus a full snapshot every **20 minutes** (`HEARTBEAT_MS`). `ALARM_ACTIVE` publishes immediately on state change.

### Datacake fields to create

| Field | Type | Notes |
|---|---|---|
| `DI_1` … `DI_16` | Boolean | Mirror of physical inputs |
| `RELAY_1` … `RELAY_16` | Boolean | Mirror of output states |
| `RELAY_1_CMD` … `RELAY_16_CMD` | Boolean | Downlink commands |
| `REMOTE_LOCKOUT` | Boolean | Disables all remote commands |
| `MODE` | Integer | 0–3 (see modes above) |
| `NIGHT_SHOW` | Boolean | Auto ambient at night |
| `BRAKE_EMERG_ARM` | Boolean | Step 1 of emergency release |
| `BRAKE_EMERGENCY_RELEASE` | Boolean | Step 2 of emergency release |
| `MAST_TIMEOUT` | Integer | ms (persisted to flash) |
| `PANEL_TIMEOUT` | Integer | ms (persisted to flash) |
| `BRAKE_UNLOCK` | Integer | ms (persisted to flash) |
| `ALARM_ACTIVE` | Boolean | Anti-theft state |

---

## Main Loop Priority

Each `loop()` tick processes in this order, highest priority first:

1. **E-stop** (`DI_15`, NC) — kills all outputs immediately
2. **Board B link lost** — stops motion, flashes lights, keeps ambient
3. **Anti-theft** — siren + flashing lights + ordered stow + brake lock *(disabled in bench build)*
4. **Normal operation** — modes, brake, buzzer, mast, panels, lights

---

## Tunable Parameters (persisted to flash via `Preferences`)

| Key | Default | Datacake field |
|---|---|---|
| `mast` | 45 000 ms | `MAST_TIMEOUT` |
| `panel` | 180 000 ms | `PANEL_TIMEOUT` |
| `bunlk` | 60 000 ms | `BRAKE_UNLOCK` |
| `nshow` | false | `NIGHT_SHOW` |
| `rlock` | false | `REMOTE_LOCKOUT` |
| `mode` | 0 | `MODE` |

---

## Known TODOs

- `isNight()` always returns `false` — seasonal sunset calculation from RTC + coordinates is not yet implemented (see `// TODO[DAYLIGHT]`).

---

## Arduino IDE Settings

| Setting | Value |
|---|---|
| Board | ESP32S3 Dev Module |
| USB CDC On Boot | Enabled |
| Upload speed / Monitor | 115200 |
| Library required | PubSubClient |
