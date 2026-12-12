# Dual-Pass Adaptive RF Survey (`__RF_SURVEY__`)

Standalone two-pass RF spectrum survey mode for **tinySA Ultra / Ultra+ (ZS-405 / ZS-406 / ZS-407, `TARGET=F303`)** with direct MicroSD CSV logging, adaptive RBW, dual averaging/peak detection, full-range overview display, and an interactive touch dashboard.

---

## 1. Overview

Scanning the full `100 kHz – 7.3 GHz` range of the **tinySA Ultra+ (ZS-407)** at a narrow RBW takes too long, while a single wide-RBW sweep loses fine signal detail.

**RF Survey** solves this directly inside the instrument (no PC required):
1. **Pass 1 (Overview):** Splits the target range into segments (450 points each), sweeps each segment `N` times to compute both **Averaged (`Avg`)** and **MaxHold (`Peak`)** traces simultaneously (reusing existing `TRACE_TEMP` and `TRACE_STORED` buffers with zero extra `ram0`), estimates the **local noise floor** per segment, detects active zones exceeding `NoiseFloor + Threshold_dB`, builds a 450-bin **full-range overview** in `.ram4`, and streams the overview trace to MicroSD.
2. **Pass 2 (High-Resolution Detail):** Sorts detected zones (up to 80 in `.ram4`) by descending `peak_snr` so the strongest signals are captured first, dynamically adapts `RBW2` to each zone's bandwidth, sub-chunks wide zones (up to `P2 CHUNKS`), and appends high-resolution measurements to the same CSV file.
3. **Final Screen:** Displays the **entire scanned range overview** (`f_min – f_max`) so all detected signals remain visible at a glance.

---

## 2. Controls & Settings Reference

Open via: **`MEASURE` → `MORE` → `RF SURVEY` → `OPEN SURVEY`**

### Main Dashboard Controls

| Control | Options / Behavior | Description |
| :--- | :--- | :--- |
| **Top Header (`Thr` / `Spur`)** | Tap left/mid: `Thr`, tap right: `Spur` | Quick-toggle detection threshold and internal spur removal without leaving the plot. |
| **`START FREQ` / `STOP FREQ`** | Native numeric keypad | Set custom scan boundaries directly from the panel (automatically switches `RANGE` to `SPAN`). |
| **`[SCAN / STOP]`** | Green while scanning | Starts a new survey (new `SR_YYMMDD_HHMMSS.CSV` file) or cleanly aborts and saves partial data. |
| **`[RANGE]`** | `FULL` / `SPAN` | `FULL`: `100 kHz – 7.3 GHz` (with Ultra ON) or `100 kHz – 900 MHz` (Normal). `SPAN`: uses `START–STOP`. |
| **`[AVG]`** | `1x`, `4x`, `8x` *(default)*, `16x`, `32x`, `64x`, `INF` | Number of sweeps averaged per segment on Pass 1. **`INF`** runs continuous live integration on `SPAN` until `[STOP]`. |
| **`[PROF]`** | `FAST`, `BAL` *(default)*, `DEEP`, `SENS` | Adaptive RBW profile (see table below). |
| **`[SETUP / PLOT]`** | Tab toggle | Switches between the live spectrum plot and the **Fine Settings (`SETUP`)** tab. |
| **`[EXIT]`** | Exit | Restores original analyzer settings and returns to normal spectrum analyzer mode. |
| **Jog Wheel Click** | Start / Abort | One-handed walk-test trigger: starts the next scan when idle, or stops & saves when running. |

### Adaptive RBW Profiles (`[PROF]`)

| Profile | Pass 1 Segment | Pass 1 RBW | Pass 2 RBW | Best For |
| :--- | :---: | :---: | :---: | :--- |
| **`FAST`** | 250 MHz | up to 600 kHz | 30 – 100 kHz *(top 20 zones, 2× avg)* | Rapid full-band recon (`0.1 – 7.3 GHz` in ~1.7 min, `2 – 3 GHz` in ~38 s) |
| **`BAL`** *(default)* | 125 MHz | up to 300 kHz | 10 – 30 kHz | Balanced speed and channel detail |
| **`DEEP`** | 45 MHz | up to 100 kHz | 1 – 10 kHz | Detailed band inspection |
| **`SENS`** | 10 MHz *(auto-capped on >100 MHz)* | 1 – 30 kHz | 200 Hz – 3 kHz | Maximum sensitivity: forces **`LNA ON`**, **`Atten 0 dB`**, and **`4σ` CFAR** threshold |

### Fine Settings Tab (`[SETUP]`)

| Setting | Options | Default | Description |
| :--- | :--- | :---: | :--- |
| **`AVG MODE`** | `UNIFORM` / `ADAPT` | `UNIFORM` | `UNIFORM`: equal sweeps on every segment (flat, comparable noise floor). `ADAPT`: early-stops empty segments (`SNR < thresh - 3 dB`) after 2 sweeps for 2–3× faster recon. |
| **`DETECT MODE`** | `AVG + PEAK` / `AVG ONLY` / `PEAK ONLY` | `AVG + PEAK` | `AVG + PEAK` catches both continuous carriers and short bursts (Wi-Fi/BT/LoRa/FPV). `AVG ONLY` ignores brief spikes. |
| **`THRESHOLD`** | `+3`, `+6`, `+10`, `+15`, `+20 dB` | `+10 dB` | Signal detection threshold above the local segment noise floor. |
| **`SPUR REMOVAL`** | `OFF (fast)` / `ON (2x slower)` | `OFF` | Enables tinySA dual-IF spur suppression during the survey (helpful above 4 GHz, doubles sweep time). |
| **`PASS 2 AVG`** | `max 1x`, `2x`, `4x`, `8x` | `max 4x` | Caps Pass 2 averaging independently of Pass 1 (set `1x`–`2x` for faster Pass 2). |
| **`PASS 2 CHUNKS`** | `max 1`, `2`, `3`, `5 / zone` | `max 3` | Maximum sub-sweeps for wide bands (LTE/Wi-Fi). Set `1` for fastest Pass 2, `5` for highest resolution. |
| **`LNA FORCE`** | `AUTO (keep)` / `ON (forced)` | `AUTO` | Forces internal +20 dB LNA ON during the survey (restored on exit). |

### Recommended Quick Presets
* **Fast full-band recon (`0.1 – 7.3 GHz`):** `RANGE: FULL`, `PROF: FAST`, `AVG: 4x`, `MODE: ADAPT`, `SPUR: OFF`, `P2 AVG: 2x`, `P2 CHUNKS: 1`.
* **Clean urban RF pollution map:** `RANGE: FULL` (or `SPAN`), `PROF: BAL`, `AVG: 8x`, `MODE: UNIFORM`, `THRESH: +10 dB`.
* **Ultra-sensitive weak-signal hunt (narrow band):** `RANGE: SPAN` (set `START`/`STOP` 2–10 MHz wide), `PROF: SENS`, `AVG: INF` (watch noise melt live, tap `[STOP]` to save).

---

## 3. SD Card Output Format

Saved automatically as `SR_YYMMDD_HHMMSS.CSV` (RTC timestamp) in analyzer ASCII CSV format with `#` metadata header:

```csv
# Instrument: Zeenko ZS-407 (tinySA Ultra+)
# Mode: Dual-Pass Adaptive RF Survey
# File: SR_261212_180112.CSV
# Range_Hz: 2000000000 - 3000000000
# Profile: BALANCED (Adaptive RBW)
# Averaging: 8 (UNIFORM)
# Threshold_dB: 10
# DetectMode: AVG+PEAK
# LNA: ON
# SpurRemoval: OFF
# Atten_dB: -1
# Unit: dBm
Freq_Hz,Avg_dBm,Peak_dBm,RBW_Hz,Pass,Zone_ID,NoiseFloor_dBm
2000000000,-101.81,-97.31,300000,1,0,-105.91
```

---

## 4. USB Serial Console Command

```text
survey [full|span] [fast|bal|deep|sens] [uni|adp] [inf] [avg|peak|both] [avg=0..128] [thr=3..40] [spur=0|1]
survey help
```

*(Note: VNAShell accepts up to 4 arguments per command, e.g. `survey span bal avg=8 thr=10`.)*

---

## 5. PC Visualizer & Baseline Diff Tool (`python/rf_survey_plot.py`)

```bash
# Full overview + Top 6 Pass 2 zones with CW/MOD/PLS classification
python3 python/rf_survey_plot.py SR_261212_180112.CSV

# Differential mode (subtract 50-ohm dummy load or background baseline)
python3 python/rf_survey_plot.py SR_antenna.CSV --baseline SR_50ohm.CSV --delta-thr 6
```

---

## 6. Build Integration & Resource Footprint

* Guarded by `#define __RF_SURVEY__` inside `#ifdef TINYSA4` in `nanovna.h`.
* **`TARGET=F072` (tinySA basic):** `+0 bytes` Flash/RAM, zero impact.
* **`TARGET=F303` (tinySA Ultra / Ultra+):** `flash0` `88.77%` (`218 172 B / 240 KB`), `ram0` `+0 bytes`, `ram4` `91.41%` (`7 488 B / 8 KB`). Persistent `config_t` / `setting_t` are untouched so calibration is preserved across updates.
