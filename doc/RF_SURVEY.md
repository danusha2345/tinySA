# Dual-Pass Adaptive RF Survey (`__RF_SURVEY__`)

Standalone two-pass RF spectrum survey mode for **tinySA Ultra / Ultra+ (ZS-405 / ZS-406 / ZS-407, `TARGET=F303`)** with direct MicroSD CSV logging, adaptive RBW, dual averaging/peak detection, and an interactive touch dashboard.

---

## 1. Overview & Motivation

Scanning the full `100 kHz – 7.3 GHz` range of the **tinySA Ultra+ (ZS-407)** at a narrow RBW takes too long, while a single wide-RBW sweep loses fine signal detail.

**RF Survey** solves this directly inside the instrument (no PC required):
1. **Pass 1 (Overview):** Splits the target range into segments (450 points each), sweeps each segment `N` times to compute both **Averaged (`Avg`)** and **MaxHold (`Peak`)** traces simultaneously (reusing existing `TRACE_TEMP` and `TRACE_STORED` buffers with zero extra `ram0`), estimates the **local noise floor** per segment, detects active zones exceeding `NoiseFloor + Threshold_dB`, and streams the overview trace to MicroSD.
2. **Pass 2 (High-Resolution Detail):** Sorts detected zones (up to 80 in `.ram4` CCM-SRAM) by descending `peak_snr` so the strongest signals are captured first, dynamically adapts `RBW2` to each zone's bandwidth, sub-chunks wide zones to guarantee `step <= RBW2 / 2`, and appends high-resolution measurements to the same CSV file.

---

## 2. User Interface & Controls

### Menu Path
`MEASURE` → `MORE` → `RF SURVEY`
* **`OPEN SURVEY`** — opens the full-screen interactive RF Survey dashboard.
* **`RANGE`**: `FULL` (`100 kHz – 7.3 GHz` with Ultra enabled, or `100 kHz – 900 MHz` in Normal mode) / `SPAN` (current `START–STOP`).
* **`AVERAGE`**: `1x` / `4x` / `8x` (default) / `16x` / `32x` / `64x` / `INF` (continuous live integration until Stop).
* **`AVG MODE`**:
  * `UNIF` (default) — identical `avg_count` on every Pass 1 segment for a uniform noise floor and consistent `Peak` envelope.
  * `ADAPT` — early-stops clearly empty segments (`SNR < thresh - 3 dB`) after 2 sweeps for 2–3× faster field recon.
* **`THRESH`**: `+6 dB` / `+10 dB` (default) / `+15 dB` / `+20 dB` above local segment noise floor.
* **`PROFILE`** (Adaptive RBW bounds):
  * `FAST`: Pass 1 up to `600 kHz` (250 MHz/seg), Pass 2 `3–30 kHz` (`100 kHz` for wide `>10 MHz` bands).
  * `BAL` (default): Pass 1 up to `300 kHz` (125 MHz/seg), Pass 2 `1–10 kHz` (`30 kHz` for wide bands).
  * `DEEP`: Pass 1 up to `100 kHz` (45 MHz/seg), Pass 2 `200 Hz–3 kHz` (`10 kHz` for wide bands).
  * `SENS` (Max Sensitivity): auto-enables `LNA ON` & `Atten 0 dB` (restored on exit), `RBW1` down to `1 kHz`, `RBW2` down to `200 Hz`, and `4σ` CFAR statistical detection threshold.
* **`DETECT`**: `AVG+PK` (default, catches both continuous carriers and short bursts) / `AVG` / `PEAK`.

### Interactive Dashboard (`rf_survey_ui`)
* Remains open after each scan for rapid walk-testing (point-by-point measurements).
* **Top header touch:** tap left/middle (`Thr:+10dB`) to cycle detection threshold (`+6 / +10 / +15 / +20 dB`), tap right (`Spur:ON`) to toggle internal spur removal during survey.
* **Large live spectrum plot (170 px tall):** 1-pixel continuous averaged trace (`Avg`), peak dots (`Peak`), threshold line (`NoiseFloor + Thresh`), and progress bar.
* **Frequency buttons (`START FREQ` / `STOP FREQ`):** tap either button to open the native frequency keypad and automatically switch to `SPAN` mode.
* **Bottom touch bar (6 buttons):** `[SCAN / STOP]` (lights up **bright green** while scanning), `[RANGE]`, `[AVG]`, `[MODE]`, `[PROF]`, `[EXIT]`.
* **Jog wheel click:** immediately starts the next survey (one-handed operation) or aborts a running survey cleanly while saving partial results.

---

## 3. SD Card Output Format

Saved automatically as `SR_YYMMDD_HHMMSS.CSV` (RTC timestamp) in standard analyzer ASCII CSV format with a `#` metadata header:

```csv
# Instrument: Zeenko ZS-407 (tinySA Ultra+)
# Mode: Dual-Pass Adaptive RF Survey
# File: SR_261211_232911.CSV
# Range_Hz: 100000 - 7300000000
# Profile: FAST (Adaptive RBW)
# Averaging: 8 (UNIFORM)
# Threshold_dB: 12
# DetectMode: AVG+PEAK
# LNA: ON
# Atten_dB: -1
# Unit: dBm
Freq_Hz,Avg_dBm,Peak_dBm,RBW_Hz,Pass,Zone_ID,NoiseFloor_dBm
100000,-74.50,-73.38,600000,1,0,-113.63
...
949039000,-63.47,-57.84,30000,2,13,-107.28
```

---

## 4. USB Serial Console Command

```text
survey [full|span] [fast|bal|deep|sens] [uni|adp] [inf] [avg|peak|both] [avg=0..128] [thr=3..40] [spur=0|1]
survey help
```

*(Note: VNAShell accepts up to 4 arguments per command, e.g. `survey full fast avg=8 thr=10`.)*

---

## 5. PC Visualizer & Baseline Diff Tool (`python/rf_survey_plot.py`)

```bash
# Full overview + Top 6 Pass 2 zones
python3 python/rf_survey_plot.py SR_261211_232911.CSV

# Differential mode (subtract background baseline to highlight new transmitters)
python3 python/rf_survey_plot.py SR_new.CSV --baseline SR_bg.CSV --delta-thr 6
```

---

## 5. Build Integration & Resource Footprint

* Guarded by `#define __RF_SURVEY__` inside `#ifdef TINYSA4` in `nanovna.h`.
* **`TARGET=F072` (tinySA basic):** `+0 bytes` Flash/RAM, zero impact.
* **`TARGET=F303` (tinySA Ultra / Ultra+):**
  * Flash overhead: ~8 KB (`flash0`: `87.86%` used, `>30 KB` still free).
  * Main RAM (`ram0`): `+0 bytes` (reuses `measured[TRACE_TEMP]` / `measured[TRACE_STORED]` and `spi_buffer`).
  * CCM-SRAM (`ram4`): `~2.2 KB` (`survey_zones[80]`, `survey_top_peaks[4]`, `survey_line[64]`, `survey_last_file[32]`; `82.03%` total used).
  * No changes to persistent Flash structs (`config_t` / `setting_t`), preserving user calibration across updates.
