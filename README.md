# Smart Classroom Air Quality

Classroom air-quality monitoring with automatic, AI-assisted fan control.
Two ESP32-S3 boards (a sensor **node** and a **gateway**) publish data to ThingsBoard over MQTT with TLS.

> Wiring rev. f · Gateway firmware **v1.6.0**

---

## Table of contents

1. [System overview](#system-overview)
2. [Repository layout](#repository-layout)
3. [Hardware and wiring](#hardware-and-wiring)
4. [Setup and flashing](#setup-and-flashing)
5. [Node → Gateway protocol](#node--gateway-protocol)
6. [Fan AI](#fan-ai)
7. [Telemetry sent to ThingsBoard](#telemetry-sent-to-thingsboard)
8. [Fan control (RPC and button)](#fan-control-rpc-and-button)
9. [Robustness](#robustness)
10. [OTA firmware update](#ota-firmware-update)
11. [Tools and tests](#tools-and-tests)
12. [24-hour field test results](#24-hour-field-test-results)
13. [Known issues](#known-issues)
14. [Security](#security)

---

## System overview

```
┌─────────────────────────┐   UART 115200, every 10 s (CRC8 + ACK)    ┌──────────────────────────────┐
│ NODE (ESP32-S3)         │ ─────────────────────────────────────────► │ GATEWAY (ESP32-S3)           │
│ • SCD41   CO2 / T / RH  │ ◄───────────────────────────────────────── │ • BME280  T / RH / pressure  │
│ • PMS5003 PM2.5         │                                            │ • BH1750  light, MAX4466 mic │
│ • BH1750  light         │                                            │ • Button, 12 V fan (PWM)     │
└─────────────────────────┘                                            │ • FanAI (12-16-2 network)    │
                                                                       └──────────────┬───────────────┘
                                                                                      │ Wi-Fi 2.4 GHz
                                                                                      │ MQTT over TLS (8883)
                                                                                      ▼
                                                                       ThingsBoard (dashboard / RPC / OTA)
```

- The **node** reads the room sensors and sends one frame to the gateway every 10 seconds.
- The **gateway** reads its own sensors, runs the fan AI, and publishes everything to ThingsBoard.
- Up to **3 nodes** are supported. Node 1 drives the fan AI and keeps the original dashboard keys;
  nodes 2 and 3 are published as `n2_*` and `n3_*`.

## Repository layout

```
smart_classroom_air_quality/
├── node_main_1/
│   └── node_main_1.ino          Node firmware (SCD41, PMS5003, BH1750)
├── gateway_main_1/
│   ├── gateway_main_1.ino       Gateway firmware
│   ├── fan_ai.h                 Predictive fan controller (12-16-2 network)
│   ├── fan_ai_weights.h         Trained weights (generated, do not edit by hand)
│   ├── ota_tb.h                 OTA via ThingsBoard (MQTT chunk protocol)
│   ├── telemetry_buffer.h       RAM store-and-forward buffer
│   ├── tb_root_ca.h             Root CA for TLS
│   ├── secrets_example.h        Template for secrets.h
│   └── secrets.h                Wi-Fi + ThingsBoard token (private, do not commit)
├── tools/
│   └── analyze_24h.py           24 h field-test analysis (standard library only)
├── tests/                       Hardware diagnostic sketches (i2c_scan, node_scan, pin_test,
│                                pms_sniff, scd41_test, wifi_check)
├── summary_metrics/
│   └── metrics_summary.csv      Summary of the 24 h field test
└── docs/
    └── Wiring_rev_f_2pages.pdf  Wiring diagram and connection checklist
```

## Hardware and wiring

The full diagram is in [`docs/Wiring_rev_f_2pages.pdf`](docs/Wiring_rev_f_2pages.pdf).

### Node

| Device | Connection |
|---|---|
| SCD41 (CO2, T, RH) | I2C0: SDA **GPIO8**, SCL **GPIO9**, address `0x62`, 3.3 V |
| BH1750 / GY-302 (light) | I2C1: SDA **GPIO40**, SCL **GPIO39**, ADDR → GND (`0x23`) |
| PMS5003 (dust) | VCC 5 V, GND, **TXD → GPIO1** (UART2, 9600 baud); RXD / SET / RST left open |
| Link to gateway | TX **GPIO17**, RX **GPIO18** (UART1, 115200) + common GND |

> Never use GPIO35–37 on R8 modules (reserved for PSRAM).

### Gateway

| Device | Connection |
|---|---|
| BME280 (GY-BME280) | I2C0: SDA **GPIO8**, SCL **GPIO9**, CSB → 3V3, SDO → GND (`0x76`) |
| BH1750 / GY-302 (light) | I2C1: SDA **GPIO10**, SCL **GPIO11**, ADDR → GND (`0x23`) |
| MAX4466 (microphone) | OUT → **GPIO4** (ADC1) |
| Push button | **GPIO6** → button → GND (toggles auto / manual fan) |
| Fan (12 V) | **GPIO5** → MOSFET module PWM (500 Hz), flyback diode across the fan; tach (GPIO7) unused |
| Link to node | RX **GPIO18** ← node GPIO17, TX **GPIO17** → node GPIO18, common GND |

12 V supply → buck converter → 5 V for the gateway board.

### Notes on wiring rev. f

- The node dust sensor is a **PMS5003** (not the GP2Y1014): remove R1, R2 and Q1 of the old dust circuit.
  The node page of the PDF still shows the old GP2Y1014 circuit; follow the table above.
- The light sensors are swapped: GY-302 on the node, BH1750 module on the gateway.
  Always wire by the **pin names printed on the module**, because the two modules have different pin orders.
- The fan has no tach wire, so `fan_rpm` is estimated from the duty cycle (`FAN_MAX_RPM`).
- While USB is plugged in, unplug the 5 V wire from the buck converter (keep GND).

## Setup and flashing

### Arduino IDE (both boards)

- Board: **ESP32S3 Dev Module**, PSRAM: **OPI PSRAM**, Flash Size: **16MB**
- **Erase All Flash Before Sketch Upload: Enabled**
  (required: the flash chip on these boards ignores 4 KB sector erase, so uploads otherwise fail with
  "MD5 of file does not match")
- **USB CDC On Boot**: Enabled when the cable is in the board's "USB" port, Disabled when it is in the "UART" port
- OTA needs a partition scheme with **two OTA slots**
- Gateway libraries: `PubSubClient`, `Adafruit BME280` (the node needs no extra libraries)

### Steps

1. Copy `gateway_main_1/secrets_example.h` to `gateway_main_1/secrets.h` and fill in your values:

   ```cpp
   #define WIFI_SSID "your-2.4GHz-wifi"
   #define WIFI_PASS "your-wifi-password"
   #define TB_HOST   "mqtt.thingsboard.cloud"   // or your own server
   #define TB_PORT   8883                        // TLS
   #define TB_TOKEN  "your-device-access-token"
   ```

2. Flash `node_main_1/node_main_1.ino` to the node board.
3. Flash `gateway_main_1/gateway_main_1.ino` to the gateway board.
4. Open the Serial Monitor at 115200 baud to watch the status output.

| Board | MAC |
|---|---|
| Node | `28:84:85:5D:2C:24` |
| Gateway | `68:EE:8F:4D:4E:6C` |

### Gateway options (top of `gateway_main_1.ino`)

| Option | Default | Meaning |
|---|---|---|
| `PUBLISH_MS` | 10000 | Publish telemetry every 10 s |
| `NODE_TIMEOUT_MS` | 35000 | A node is offline after 35 s without a frame |
| `MAX_NODES` | 3 | Maximum number of nodes (IDs 1–3) |
| `AI_CO2_LIMIT` | 1000 ppm | CO2 target for the AI |
| `AI_DUST_LIMIT` | 37.5 µg/m³ | PM2.5 target (Thai 24 h standard) |
| `AI_CO2_FALLBACK` | 420 ppm | Substitute value when the CO2 reading is invalid (< 300 ppm) |
| `SEND_CO2` | 1 | 0 = do not send CO2-related keys (use if the SCD41 is unavailable) |
| `FAN_MAX_RPM` | 1500 | Fan rpm at 100 % (from the fan label); used to estimate `fan_rpm` |
| `FAN_PWM_FREQ` | 500 | PWM frequency (MOSFET module with opto-coupler; 25000 only for a 4-pin PWM fan) |
| `FAN_MIN_THRESHOLD` | 5 | Duty below 5 % is treated as 0 |
| `FW_VERSION` | 1.6.0 | Raise for every build uploaded as a new OTA package |

Node options (top of `node_main_1.ino`): `NODE_ID`, `REPORT_MS` (10 s), `ACK_TIMEOUT_MS`, `MAX_TRIES`,
`SCD_SELFTEST` (runs the SCD41 self test at boot, about 10 s), and `SIM_NODES`
(1 = also send simulated nodes 2 and 3 for a scalability demo; **keep 0 for real measurements**).

## Node → Gateway protocol

Data frame (one text line):

```
D,<node>,<seq>,<co2>,<temp>,<rh>,<dust>,<lux>,<flags>,<CRC8>\n
```

Gateway acknowledgement:

```
A,<node>,<seq>,<CRC8>\n
```

- A missing value is sent as `nan`.
- `flags`: bit0 = SCD41 error, bit1 = dust error, bit2 = BH1750 error.
- `dust` is PMS5003 PM2.5 (atmospheric), averaged over the 10 s report period.
- CRC8: polynomial `0x31`, init `0xFF`, computed over the text before the last comma.
- If the node gets no ACK within 300 ms it resends the frame, up to 3 tries.
- The gateway ACKs every valid frame (retries included), drops duplicates by `seq`,
  and counts frames that never arrived from gaps in `seq` (`link_lost`).

## Fan AI

[`fan_ai.h`](gateway_main_1/fan_ai.h) is a small **12-16-2** neural network (tanh) that runs on the ESP32-S3, one step per minute.

- **12 inputs**: current CO2 and dust with their changes over 5 / 15 / 30 minutes, sound, light,
  the candidate fan speed, and the average fan speed of the last 15 minutes.
- **2 outputs**: the change in CO2 (ppm) and dust (µg/m³) over the next 15 minutes.
- **Speed selection**: the network is asked about 5 fan speeds (0, 30, 50, 75, 100 %) and the controller picks the
  **lowest speed whose forecast stays under both limits**. The choice uses sigmoid weights, so the file contains
  no `if` / `else` / `?:` / `switch`. If no speed is sufficient, the result is 100 %.
- **Adaptation**: a slow bias term follows the forecast error (actual change minus predicted change, 15 minutes later).
- The output is smoothed with an EMA (0.3 per minute).
- Weights live in `fan_ai_weights.h` (generated by `tools/train_fan_ai.py`; constants must match the training script).

**Fan control priority (auto mode)**

1. Once the AI has at least one minute of data, its output is used.
2. Before that, if the node is online and CO2 is valid, a rule-based fallback applies:
   800 / 1000 / 1200 ppm → 40 / 70 / 100 % (with 50 ppm hysteresis).
3. With no data yet, the fan stays off.

## Telemetry sent to ThingsBoard

Topic `v1/devices/me/telemetry` (MQTT username = device access token), every 10 s, with `ts` (UTC, milliseconds).

| Group | Keys |
|---|---|
| Node 1 | `co2`*, `node_temp`, `node_rh`, `dust`, `node_lux`, `node_flags`, `node_online`, `node_age_s` |
| Link | `link_frames`, `link_bad`, `link_lost` |
| Nodes 2–3 | `n2_co2`*, `n2_temp`, `n2_rh`, `n2_dust`, `n2_lux`, `n2_online`, `n2_frames`, `n2_lost` (and `n3_*`) |
| Gateway | `gw_temp`, `gw_rh`, `gw_pressure`, `gw_lux`, `sound` |
| Fan | `fan_duty`, `fan_rpm` (estimated), `fan_mode` |
| AI | `ai_fan`, `ai_pred_dust`, `ai_samples`, `ai_pred_co2`*, `ai_bias_co2`*, `ai_co2_valid`* |
| System | `rssi`, `uptime_s`, `heap_kb`, `mqtt_reconnects`, `wifi_drops`, `pub_fail`, `buffered`, `buf_dropped`, `reset_reason` |

\* Sent only when `SEND_CO2 = 1`.

`sound` is a relative loudness (ADC peak-to-peak over about 45 ms), not a dB value.

## Fan control (RPC and button)

ThingsBoard RPC methods:

| Method | Params | Effect |
|---|---|---|
| `setFan` | 0–100 | Switch to manual mode and set the duty |
| `setAuto` | `true` / `false` | Enable / disable automatic (AI) mode |
| `getState` | – | Replies with `{"mode": ..., "duty": ...}` |

The gateway button (GPIO6) toggles between **auto** and **manual 100 %**.

## Robustness

- **Store-and-forward**: while MQTT is down, the gateway keeps up to 90 records in RAM (one every 30 s, about 45 minutes).
  Each record carries its own `ts`, and the records are sent oldest first after reconnecting, so the graphs have no hole.
  When the buffer is full or free heap drops below 70 KB, the **oldest** record is dropped.
  The buffer lives in RAM only: records are lost on reboot or power loss.
- **Watchdogs**: task watchdog (gateway 60 s, node 30 s) and a network watchdog
  (no MQTT connection for 30 minutes → reboot).
- **Automatic reconnection**: Wi-Fi retries every 15 s, MQTT every 5 s, and NTP time sync happens before the MQTT connection.
- **Sensors**: SCD41, BH1750 and BME280 are re-initialised automatically when they stop responding.
- `reset_reason` in the telemetry tells why the board last restarted
  (1 power-on, 3 software, 4 panic, 5–7 watchdog, 9 brownout).

## OTA firmware update

[`ota_tb.h`](gateway_main_1/ota_tb.h) updates the gateway firmware through ThingsBoard on the existing MQTT/TLS connection.

1. Set `FW_TITLE` to match the **Title** of the package in ThingsBoard (currently `gateway`).
2. Raise `FW_VERSION`, export the binary, and upload it as a new package
   (checksum algorithm = **MD5**; the Version in ThingsBoard must match).
3. Assign the package to the device. The gateway downloads it chunk by chunk (4096 bytes),
   verifies the MD5, and reboots into the new firmware.
4. Progress is reported in the `fw_state` attribute
   (DOWNLOADING → DOWNLOADED → VERIFIED → UPDATING → UPDATED); failures are reported in `fw_error`.

OTA covers the gateway only; the node is updated over the cable.

## Tools and tests

### `tools/analyze_24h.py`

Analyses data exported from ThingsBoard (wide CSV: one timestamp column plus one column per telemetry key).
No `pip install` needed.

```bash
python tools/analyze_24h.py export.csv
python tools/analyze_24h.py export.csv --start "2026-12-08 09:00" --end "2026-12-09 09:00" --window 60
python tools/analyze_24h.py export.csv --map dust="PM2.5" --map ai_pred_dust="AI forecast"
```

Output: a table on screen and `metrics_summary.csv` (mean / min / max over the 1-hour rounds).

Metrics:

1. Packet delivery rate node → gateway = frames / (frames + lost)
2. Data completeness gateway → cloud = received samples / expected samples (10 s period)
3. AI dust forecast error (15 min), MAE, compared with the naive "no change" forecast
4. Availability (time without a gap longer than 60 s) and number of restarts

Latency is not measured by the current firmware (it would need a timestamp in the node frame).

### `tests/` diagnostic sketches

| Sketch | Purpose |
|---|---|
| `i2c_scan` | Gateway I2C scan and pull-up check |
| `node_scan` | Node I2C scan (SCD41, BH1750) |
| `pin_test` | Checks GPIO10/11/12 (floating / pulled high / held low) |
| `pms_sniff` | Listens for PMS5003 data on GPIO1 and GPIO2 (in case TXD/RXD are swapped) |
| `scd41_test` | SCD41 diagnostics: serial, self test, single-shot measurements |
| `wifi_check` | Wi-Fi scan and connection test (needs a `secrets.h` in its folder) |

## 24-hour field test results

From [`summary_metrics/metrics_summary.csv`](summary_metrics/metrics_summary.csv) (statistics over 1-hour rounds).

| Metric | Mean | Min | Max |
|---|---|---|---|
| Packet delivery rate node → gateway | 100.00 % | 100.00 % | 100.00 % |
| Data completeness gateway → cloud | 86.39 % | 0.28 % | 100.00 % |
| AI dust forecast error (15 min), MAE | 3.01 µg/m³ | 0.98 | 7.59 |
| Naive "no change" forecast, MAE (baseline) | 1.80 µg/m³ | 0.85 | 3.36 |
| Availability (no gap > 60 s) | 92.26 % | 63.47 % | 100.00 % |

- Over the whole run: availability 85.93 %, 51 gaps, longest gap 45.5 minutes.
- 6,772 forecast/actual pairs were used for the forecast error.
- The node → gateway link lost no packets.
- In this run the AI dust forecast has a **higher MAE than the naive "no change" baseline**, so the model or its
  training data needs improvement before the forecast can be said to add value.
- The cloud-side gaps (the worst round kept only 0.28 % of samples) are probably caused by Wi-Fi/MQTT outages longer than
  the 45-minute buffer or by gateway reboots. This is not confirmed; check `wifi_drops`, `mqtt_reconnects`,
  `buf_dropped` and `reset_reason`.

## Known issues

- Data in the store-and-forward buffer is lost on reboot or power loss.
- OTA supports the gateway only.
- The node page of the wiring PDF still shows the old GP2Y1014 dust circuit (see
  [Notes on wiring rev. f](#notes-on-wiring-rev-f)).
- `tools/train_fan_ai.py` and `tools/test_buffer.cpp` are referenced in the source comments but are not in this repository.

## Security

- `secrets.h` contains Wi-Fi credentials and the ThingsBoard device token. **Never commit or share it.**
  It is excluded by `.gitignore`; `secrets_example.h` is explicitly kept in git.
- `tests/wifi_check/secrets.h` should contain placeholder values only.
