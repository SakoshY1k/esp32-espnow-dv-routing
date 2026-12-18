# Indoor Multi-Hop ESP-NOW Mesh: Distance Vector vs. Controlled Flooding

**CSCI 437: Internet of Things – Technologies and Applications** (Nazarbayev University)  
**Group 8 — Sensor Node 8 (MPU-6050 Accelerometer):** Bekzat Torekhan, Sultan Yershuak, Miras Tuleubayev

An encrypted, dual-threaded MicroPython implementation of a self-organizing multi-hop wireless sensor network over **ESP-NOW** (Wi-Fi Channel 1, no access point required). Built and evaluated indoors across an 11-node + 1-root campus deployment to quantitatively compare **Distance Vector (DV) routing** against **Controlled Flooding**.

---

## System Overview

| Component | Specification |
| :--- | :--- |
| **Microcontroller** | ESP32 DevKit (MicroPython, ESP-NOW broadcast on Channel 1, STA mode) |
| **Sensor (Node 8)** | InvenSense MPU-6050 3-axis accelerometer (`sensor_code = 5`) via I2C (`SDA → GPIO 21`, `SCL → GPIO 22`, 400 kHz, addr `0x68`) |
| **Sensing Pipeline** | Non-blocking finite state machine sampling at ~100 Hz over a 2 s window (`±2 g`, reporting mean acceleration magnitude in m/s²) |
| **Concurrency** | Dual-thread `_thread` architecture (8 KB RX thread + main worker loop) protected by 4 locks (`tx_lock`, `state_lock`, `log_lock`, `ev_lock`) |
| **Security** | Application-layer **AES-128-CTR** (built over `cryptolib` ECB) + **CRC-32** integrity check over `(outer_header || inner_packet)` |
| **Nonce Safety** | Monotonic 32-bit `tx_counter` persisted to flash (`ctr.txt`) before every transmission |
| **Experiment Schedule** | 420 s per run: 60 s warm-up → 300 s measured data run (10 s + 0–10% jitter) → 60 s drain |

---

## Routing Protocols Compared

* **Distance Vector (`MODE = "dv"`):** Periodic 5 s advertisements carrying hop count and current parent ID; EMA-smoothed RSSI ($\alpha = 0.3$); 15 s neighbor expiry; 1-hop split horizon; minimum-hop-first parent selection with RSSI tie-breaking.
* **Controlled Flooding (`MODE = "flood"`):** Zero control beacons (`dest_id = 255`); 200-entry / 60 s `(origin_id, seq)` duplicate suppression cache; TTL decrement (`INITIAL_TTL = 10`, originated at `9`); 50–150 ms random rebroadcast jitter.

---

## Key Experimental Results (Indoor Campus Corridor)

Field calibration settled on **17.5 dBm TX power** and a **-90 dBm RSSI cutoff** spanning campus Blocks 6–7 up to the upper Atrium Root (Node 0).

| Metric | Distance Vector (DV) | Controlled Flooding | Takeaway |
| :--- | :---: | :---: | :--- |
| **Node 8 PDR** | 11.5% ± 17.0% | **56.9% ± 17.1%** | **~5.0×** higher delivery |
| **11-Node Fleet PDR** | 18.7% ± 3.9% | **62.5% ± 10.1%** | **3.34×** more telemetry (199.3 vs. 59.7 pkts/run) |
| **Node 8 Relays / Run** | **8.5 ± 6.4** | 235.3 ± 11.0 | **27.7×** higher relay cost under Flooding |
| **Node 8 Duplicate Drops / Run** | ~0–1 | 675.3 ± 11.9 | Heavy radio airtime trade-off |
| **MPU-6050 Acquisition** | 0 failures | 0 failures | 100% capture across 138 windows (91.5–94.0 Hz) |

### Why Distance Vector Struggled Indoors
1. **Gray-Zone Link Churn:** Nearly half of Node 8's selected parents (47.5%–57.7%) operated between -85 and -90 dBm, triggering frequent 15 s expirations (up to 37 route flips in DV Run 3).
2. **Hop-First Switching:** Strict minimum-hop priority caused Node 8 to drop strong 2-hop parents (e.g., -76.7 dBm) for fragile 1-hop links (-90 dBm) that quickly expired.
3. **Transient Multi-Hop Loops:** 1-hop split horizon could not block 3-node cycles (e.g., `8 → 10 → 7 → 8`), causing returning frames to be silently dropped by the duplicate cache.

> **Flash Recovery Note:** Raw 512-block LittleFS v2 flash forensics recovered 100% of Node 8's `flood_run3` session after a MicroPython USB auto-boot overwrite.

---

## Quick Setup & Flashing

1. **Wire the MPU-6050 to the ESP32:** `VCC → 3.3V`, `GND → GND`, `SDA → GPIO 21`, `SCL → GPIO 22`.
2. **Provision the Pre-Shared Key:** Copy `firmware/keys.example.py` to `keys.py` and insert your network's 16-byte AES-128 key. Never commit `keys.py`.
3. **Configure Run Parameters:** Edit `DEVICE_ID`, `MODE` (`"dv"` or `"flood"`), `RUN_ID`, `TX_POWER_DBM` (field value: `17.5`), and `RSS_THRESHOLD` (field value: `-90.0`) at the top of `firmware/main.py`.
4. **Upload to ESP32:** Copy `main.py` and `keys.py` to the board using Thonny or VS Code (MicroPico). Reset the board; you have a 3-second boot window (`Ctrl+C`) to enter the REPL before logging starts.

---

## Repository Structure

* `firmware/main.py` — Complete Node 8 MicroPython firmware (MPU-6050 FSM, AES-128-CTR + CRC-32, DV & Flooding, dual-thread logging).
* `firmware/keys.example.py` — Placeholder PSK configuration template.
* `docs/Group8_Report.pdf` — Full technical report, experimental analysis, and figures.
* `docs/Group8_Presentation.pdf` — Project presentation deck.

---

## Team Contributions

* **Bekzat Torekhan** — Embedded Firmware & Concurrency Lead (MPU-6050 non-blocking driver, `_thread` locking, buffered flash logging)
* **Sultan Yershuak** — Routing Protocol & Security Lead (DV neighbor table, EMA RSSI, split horizon, AES-128-CTR + CRC-32, `ctr.txt` persistence)
* **Miras Tuleubayev** — Field Deployment, Recovery & Analysis Lead (campus calibration, 512-block LittleFS recovery, statistical analysis & report)