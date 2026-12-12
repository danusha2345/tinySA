#ifdef __RF_SURVEY__
#include "rf_survey.h"

#define SURVEY_MAX_ZONES   80
#define SURVEY_SD_CHUNK    1536
#define SURVEY_TOP_PEAKS   4

typedef struct {
  freq_t start;
  freq_t stop;
  float peak_snr;
} survey_zone_t;

typedef struct {
  freq_t freq;
  float peak_dbm;
  float avg_dbm;
  float snr;
} survey_peak_t;

rf_survey_cfg_t rf_survey_cfg = {
  .range_mode = SURVEY_RANGE_FULL,
  .avg_count = 8,
  .thresh_db = 10,
  .profile = SURVEY_PROF_BALANCED,
  .detect_mode = SURVEY_DET_AVG_PEAK,
  .avg_mode = SURVEY_AVG_UNIFORM,
  .spur_removal = 1,
};

static survey_zone_t __attribute__((section(".ram4"))) survey_zones[SURVEY_MAX_ZONES];
static uint16_t survey_zone_count = 0;
static survey_peak_t __attribute__((section(".ram4"))) survey_top_peaks[SURVEY_TOP_PEAKS];
static uint8_t survey_top_count = 0;
static char __attribute__((section(".ram4"))) survey_last_file[32];
static char __attribute__((section(".ram4"))) survey_line[64];
static bool survey_has_file = false;
static bool survey_last_aborted = false;
static bool survey_has_plot = false;
static float survey_last_nf = -100.0f;
static freq_t survey_last_freq = 0;
static uint32_t survey_last_rbw = 0;

// Adaptive RBW selector: picks smallest supported RBW >= step_hz (Pass 1)
// or scales RBW to zone width within profile limits (Pass 2, faster on wide >10MHz bands)
static uint32_t survey_pick_rbw_x10(freq_t span_hz, uint8_t pass, uint8_t profile)
{
  static const uint32_t rbw_tbl_x10[] = { 2, 10, 30, 100, 300, 1000, 3000, 6000 };
  const int tbl_len = (int)(sizeof(rbw_tbl_x10) / sizeof(rbw_tbl_x10[0]));

  freq_t step_hz = span_hz / (POINTS_COUNT - 1);
  if (step_hz < 200) step_hz = 200;

  uint32_t min_x10 = 2, max_x10 = 6000;
  if (pass == 1) {
    if (profile == SURVEY_PROF_SENS) {
      min_x10 = 10;   max_x10 = 300;  // 1 kHz .. 30 kHz for max sensitivity
    } else {
      max_x10 = (profile == SURVEY_PROF_FAST) ? 6000 :
                (profile == SURVEY_PROF_DEEP) ? 1000 : 3000;
      min_x10 = 100; // >= 10 kHz for Pass 1 overview
    }
  } else {
    bool wide_zone = (span_hz > 10000000ULL); // > 10 MHz (LTE, Wi-Fi, TV, broadband)
    if (profile == SURVEY_PROF_FAST) {
      min_x10 = 30;
      max_x10 = wide_zone ? 1000 : 300;   // 3..30 kHz (100 kHz for wide)
    } else if (profile == SURVEY_PROF_DEEP) {
      min_x10 = 2;
      max_x10 = wide_zone ? 100 : 30;     // 200Hz..3 kHz (10 kHz for wide)
    } else if (profile == SURVEY_PROF_SENS) {
      min_x10 = 2;
      max_x10 = wide_zone ? 30 : 10;      // 200Hz..1 kHz (3 kHz for wide)
    } else {
      min_x10 = 10;
      max_x10 = wide_zone ? 300 : 100;    // 1..10 kHz (30 kHz for wide)
    }
  }

  for (int i = 0; i < tbl_len; i++) {
    uint32_t r_x10 = rbw_tbl_x10[i];
    if (r_x10 < min_x10) continue;
    if (r_x10 >= max_x10) return max_x10;
    if ((freq_t)r_x10 * 100ULL >= step_hz)
      return r_x10;
  }
  return max_x10;
}

static float survey_estimate_noise_stats(const float *avg_trace, uint16_t points, float *out_sigma)
{
  if (points == 0) {
    if (out_sigma) *out_sigma = 1.5f;
    return -100.0f;
  }

  float sum = 0.0f;
  for (uint16_t i = 0; i < points; i++)
    sum += avg_trace[i];
  float mean = sum / (float)points;

  for (int iter = 0; iter < 2; iter++) {
    float cut = mean + (iter == 0 ? 3.0f : 2.5f);
    float s2 = 0.0f;
    uint16_t cnt = 0;
    for (uint16_t i = 0; i < points; i++) {
      if (avg_trace[i] <= cut) {
        s2 += avg_trace[i];
        cnt++;
      }
    }
    if (cnt > 0)
      mean = s2 / (float)cnt;
  }

  if (out_sigma) {
    float cut = mean + 2.5f;
    float var = 0.0f;
    uint16_t cnt = 0;
    for (uint16_t i = 0; i < points; i++) {
      if (avg_trace[i] <= cut) {
        float d = avg_trace[i] - mean;
        var += d * d;
        cnt++;
      }
    }
    *out_sigma = (cnt > 1) ? sqrtf(var / (float)(cnt - 1)) : 1.5f;
  }
  return mean;
}

static void survey_record_top_peak(freq_t f, float pk, float av, float snr)
{
  // Update if within 5 MHz of an existing top peak
  for (uint8_t i = 0; i < survey_top_count; i++) {
    freq_t diff = (f > survey_top_peaks[i].freq) ? (f - survey_top_peaks[i].freq)
                                                 : (survey_top_peaks[i].freq - f);
    if (diff < 5000000ULL) {
      if (pk > survey_top_peaks[i].peak_dbm) {
        survey_top_peaks[i].freq = f;
        survey_top_peaks[i].peak_dbm = pk;
        survey_top_peaks[i].avg_dbm = av;
        survey_top_peaks[i].snr = snr;
      }
      return;
    }
  }
  if (survey_top_count < SURVEY_TOP_PEAKS) {
    survey_top_peaks[survey_top_count].freq = f;
    survey_top_peaks[survey_top_count].peak_dbm = pk;
    survey_top_peaks[survey_top_count].avg_dbm = av;
    survey_top_peaks[survey_top_count].snr = snr;
    survey_top_count++;
    return;
  }
  // Replace weakest top peak
  uint8_t min_i = 0;
  for (uint8_t i = 1; i < SURVEY_TOP_PEAKS; i++) {
    if (survey_top_peaks[i].peak_dbm < survey_top_peaks[min_i].peak_dbm)
      min_i = i;
  }
  if (pk > survey_top_peaks[min_i].peak_dbm) {
    survey_top_peaks[min_i].freq = f;
    survey_top_peaks[min_i].peak_dbm = pk;
    survey_top_peaks[min_i].avg_dbm = av;
    survey_top_peaks[min_i].snr = snr;
  }
}

static void survey_sort_top_peaks(void)
{
  for (uint8_t i = 0; i + 1 < survey_top_count; i++) {
    for (uint8_t j = i + 1; j < survey_top_count; j++) {
      if (survey_top_peaks[j].peak_dbm > survey_top_peaks[i].peak_dbm) {
        survey_peak_t tmp = survey_top_peaks[i];
        survey_top_peaks[i] = survey_top_peaks[j];
        survey_top_peaks[j] = tmp;
      }
    }
  }
}

static void survey_add_zone(freq_t z_start, freq_t z_stop, float peak_snr, freq_t merge_gap)
{
  // Merge with any existing overlapping/adjacent zone
  for (uint16_t i = 0; i < survey_zone_count; i++) {
    survey_zone_t *z = &survey_zones[i];
    if (z_start <= z->stop + merge_gap && z_stop + merge_gap >= z->start) {
      if (z_start < z->start) z->start = z_start;
      if (z_stop > z->stop) z->stop = z_stop;
      if (peak_snr > z->peak_snr) z->peak_snr = peak_snr;
      return;
    }
  }

  if (survey_zone_count < SURVEY_MAX_ZONES) {
    survey_zones[survey_zone_count].start = z_start;
    survey_zones[survey_zone_count].stop = z_stop;
    survey_zones[survey_zone_count].peak_snr = peak_snr;
    survey_zone_count++;
    return;
  }

  // Buffer full: replace weakest zone if new one is stronger
  uint16_t min_idx = 0;
  for (uint16_t i = 1; i < SURVEY_MAX_ZONES; i++) {
    if (survey_zones[i].peak_snr < survey_zones[min_idx].peak_snr)
      min_idx = i;
  }
  if (peak_snr > survey_zones[min_idx].peak_snr) {
    survey_zones[min_idx].start = z_start;
    survey_zones[min_idx].stop = z_stop;
    survey_zones[min_idx].peak_snr = peak_snr;
  }
}

// Sort zones by peak_snr descending so strongest signals are detailed first
static void survey_sort_zones_by_snr(void)
{
  for (uint16_t i = 0; i + 1 < survey_zone_count; i++) {
    uint16_t best = i;
    for (uint16_t j = i + 1; j < survey_zone_count; j++) {
      if (survey_zones[j].peak_snr > survey_zones[best].peak_snr)
        best = j;
    }
    if (best != i) {
      survey_zone_t tmp = survey_zones[i];
      survey_zones[i] = survey_zones[best];
      survey_zones[best] = tmp;
    }
  }
}

static FRESULT survey_write_buf(const char *buf, int len)
{
  if (len <= 0)
    return FR_OK;
  UINT written = 0;
#ifdef __WATCHDOG__
  wdgReset(&WDGD1);
#endif
  return f_write(fs_file, buf, (UINT)len, &written);
}

static bool survey_write_trace_csv(uint32_t rbw_hz, uint8_t pass, uint16_t zone_id, float noise_floor)
{
  char *buf = (char *)spi_buffer;
  for (uint16_t i = 0; i < POINTS_COUNT; i++) {
    buf += plot_printf(buf, 96, "%U,%.2f,%.2f,%u,%u,%u,%.2f\r\n",
                       getFrequency(i),
                       measured[TRACE_TEMP][i],
                       measured[TRACE_STORED][i],
                       rbw_hz,
                       (uint32_t)pass,
                       (uint32_t)zone_id,
                       noise_floor);
    if ((buf - (char *)spi_buffer) >= SURVEY_SD_CHUNK || i == POINTS_COUNT - 1) {
      if (survey_write_buf((char *)spi_buffer, buf - (char *)spi_buffer) != FR_OK)
        return false;
      buf = (char *)spi_buffer;
    }
  }
  return true;
}

// ---------------- Full-Screen Interactive Dashboard UI ----------------

#define SB_BTN_Y    266
#define SB_BTN_H    48
#define SB_BTN_W    76
#define SB_BTN_GAP  4
#define SB_BTN_X(i) (2 + (i) * (SB_BTN_W + SB_BTN_GAP))

static void survey_draw_btn(int idx, const char *l1, const char *l2, bool active)
{
  int x = SB_BTN_X(idx);
  ili9341_set_background(active ? LCD_MENU_ACTIVE_COLOR : LCD_MENU_COLOR);
  ili9341_fill(x, SB_BTN_Y, SB_BTN_W, SB_BTN_H);
  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  ili9341_drawstring_7x13(l1, x + 6, SB_BTN_Y + 8);
  if (l2 && l2[0])
    ili9341_drawstring_7x13(l2, x + 6, SB_BTN_Y + 26);
}

static void survey_draw_buttons(bool running)
{
#ifdef __UI_OFF__
  if (ui_off) return;
#endif
  char b2[16];
  survey_draw_btn(0, running ? "STOP" : "SCAN", running ? "ABORT" : "START", running);
  survey_draw_btn(1, "RANGE", rf_survey_cfg.range_mode == SURVEY_RANGE_FULL ? "FULL" : "SPAN", false);
  if (rf_survey_cfg.avg_count == 0)
    survey_draw_btn(2, "AVG", "INF", false);
  else {
    plot_printf(b2, sizeof(b2), "%ux", rf_survey_cfg.avg_count);
    survey_draw_btn(2, "AVG", b2, false);
  }
  survey_draw_btn(3, "MODE", rf_survey_cfg.avg_mode == SURVEY_AVG_ADAPTIVE ? "ADAPT" : "UNIF", false);
  survey_draw_btn(4, "PROF",
                  rf_survey_cfg.profile == SURVEY_PROF_FAST ? "FAST" :
                  rf_survey_cfg.profile == SURVEY_PROF_DEEP ? "DEEP" :
                  rf_survey_cfg.profile == SURVEY_PROF_SENS ? "SENS" : "BAL", false);
  survey_draw_btn(5, "EXIT", "BACK", false);
}

static void survey_draw_top_peaks(void)
{
#ifdef __UI_OFF__
  if (ui_off) return;
#endif
  const int y0 = 186;
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(6, y0, LCD_WIDTH - 12, 74);
  ili9341_set_foreground(LCD_FG_COLOR);

  if (survey_top_count == 0) {
    ili9341_drawstring_7x13("Tap START/STOP above to set span, or RANGE:FULL", 10, y0 + 8);
    ili9341_set_foreground(LCD_TRACE_1_COLOR);
    ili9341_drawstring_7x13("Tap SCAN or Click Jog to start survey", 10, y0 + 30);
    return;
  }

  survey_sort_top_peaks();
  for (uint8_t i = 0; i < survey_top_count; i++) {
    uint32_t mhz = (uint32_t)(survey_top_peaks[i].freq / 1000000ULL);
    uint32_t khz = (uint32_t)((survey_top_peaks[i].freq % 1000000ULL) / 1000ULL);
    float delta = survey_top_peaks[i].peak_dbm - survey_top_peaks[i].avg_dbm;
    const char *kind = (delta < 3.0f) ? "CW" : (delta > 8.0f) ? "PLS" : "MOD";
    plot_printf(survey_line, sizeof(survey_line), "#%u %4u.%03uMHz %6.1fdBm SNR+%2.0f [%s]",
                (uint32_t)(i + 1), mhz, khz,
                survey_top_peaks[i].peak_dbm, survey_top_peaks[i].snr, kind);
    ili9341_drawstring_7x13(survey_line, 10, y0 + i * 17);
  }
}

static void survey_draw_dashboard(uint8_t pass, uint16_t step_idx, uint16_t step_total,
                                  freq_t f_cur, uint32_t rbw_hz, float noise_floor,
                                  uint16_t zones, bool full_redraw, bool draw_plot, bool running)
{
#ifdef __UI_OFF__
  if (ui_off) return;
#endif
  if (full_redraw) {
    ili9341_set_background(LCD_BG_COLOR);
    ili9341_fill(0, 0, LCD_WIDTH, LCD_HEIGHT);
    ili9341_set_background(LCD_MENU_COLOR);
    ili9341_fill(0, 0, LCD_WIDTH, 24);
    ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
    ili9341_drawstring_7x13("RF SURVEY", 8, 5);
    survey_draw_buttons(running);
  }

  // Header status right side (kept compact so it never overflows 480px)
  ili9341_set_background(LCD_MENU_COLOR);
  ili9341_fill(96, 0, LCD_WIDTH - 96, 24);
  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  if (running) {
    plot_printf(survey_line, sizeof(survey_line), "P%d/2 [%u/%u] %s", pass, step_idx, step_total, survey_last_file);
  } else if (survey_has_file) {
    plot_printf(survey_line, sizeof(survey_line), "%s:%s(%uz) +%udB S:%s",
                survey_last_aborted ? "ABT" : "OK", survey_last_file, zones,
                rf_survey_cfg.thresh_db, rf_survey_cfg.spur_removal ? "ON" : "OFF");
  } else {
    plot_printf(survey_line, sizeof(survey_line), "Thr:+%udB  Spur:%s  Ultra:%s",
                rf_survey_cfg.thresh_db, rf_survey_cfg.spur_removal ? "ON" : "OFF",
                config.ultra ? "ON" : "OFF");
  }
  ili9341_drawstring_7x13(survey_line, 100, 5);

  // Second bar (y=26..44): clickable START / STOP pills when idle, live metrics when running
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(0, 25, LCD_WIDTH, 20);
  if (running) {
    ili9341_set_foreground(LCD_FG_COLOR);
    uint32_t mhz = (uint32_t)(f_cur / 1000000ULL);
    plot_printf(survey_line, sizeof(survey_line), "F:%4uMHz RBW:%3u.%uk NF:%4.0fdBm Z:%2u",
                mhz, rbw_hz / 1000, (rbw_hz % 1000) / 100, noise_floor, zones);
    ili9341_drawstring_7x13(survey_line, 8, 28);
  } else {
    freq_t f1, f2;
    if (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL) {
      f1 = (minFreq < 100000ULL) ? 100000ULL : minFreq;
      freq_t ultra_cap = config.ultra ? 7300000000ULL : 900000000ULL;
      f2 = (maxFreq > ultra_cap) ? ultra_cap : maxFreq;
    } else {
      f1 = get_sweep_frequency(ST_START);
      f2 = get_sweep_frequency(ST_STOP);
    }
    ili9341_set_background(LCD_MENU_COLOR);
    ili9341_fill(10, 26, 224, 18);
    ili9341_fill(246, 26, 224, 18);
    ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
    plot_printf(survey_line, sizeof(survey_line), "START: %u.%u MHz",
                (uint32_t)(f1 / 1000000ULL), (uint32_t)((f1 % 1000000ULL) / 100000ULL));
    ili9341_drawstring_7x13(survey_line, 18, 28);
    plot_printf(survey_line, sizeof(survey_line), "STOP:  %u.%u MHz",
                (uint32_t)(f2 / 1000000ULL), (uint32_t)((f2 % 1000000ULL) / 100000ULL));
    ili9341_drawstring_7x13(survey_line, 254, 28);
  }

  // Spectrum plot area
  const int px = 10, py = 46, pw = LCD_WIDTH - 20, ph = 122;
  if (draw_plot || full_redraw) {
    ili9341_set_background(LCD_BG_COLOR);
    ili9341_fill(px, py, pw, ph);
    // Border
    ili9341_set_background(LCD_GRID_COLOR);
    ili9341_fill(px, py, pw, 1);
    ili9341_fill(px, py + ph - 1, pw, 1);
  }

  if (draw_plot) {
    float vmin = noise_floor - 10.0f;
    float vmax = vmin + 80.0f;
    for (uint16_t i = 0; i < POINTS_COUNT; i++) {
      if (measured[TRACE_STORED][i] > vmax) vmax = measured[TRACE_STORED][i];
    }
    float span_db = vmax - vmin;
    if (span_db < 20.0f) span_db = 20.0f;

    // Threshold line
    float thr_lvl = noise_floor + (float)rf_survey_cfg.thresh_db;
    int ty = py + ph - 2 - (int)(((thr_lvl - vmin) / span_db) * (float)(ph - 4));
    if (ty > py && ty < py + ph - 1) {
      ili9341_set_background(LCD_GRID_COLOR);
      ili9341_fill(px, ty, pw, 1);
    }

    int prev_y_av = -1;
    for (int x = 0; x < pw; x++) {
      uint16_t idx = (uint16_t)(((uint32_t)x * POINTS_COUNT) / (uint32_t)pw);
      if (idx >= POINTS_COUNT) idx = POINTS_COUNT - 1;
      float pk = measured[TRACE_STORED][idx];
      float av = measured[TRACE_TEMP][idx];

      int y_pk = py + ph - 2 - (int)(((pk - vmin) / span_db) * (float)(ph - 4));
      int y_av = py + ph - 2 - (int)(((av - vmin) / span_db) * (float)(ph - 4));
      if (y_pk < py + 1) y_pk = py + 1;
      if (y_pk >= py + ph - 1) y_pk = py + ph - 2;
      if (y_av < py + 1) y_av = py + 1;
      if (y_av >= py + ph - 1) y_av = py + ph - 2;

      if (y_pk < y_av) {
        ili9341_set_background(LCD_TRACE_2_COLOR);
        ili9341_fill(px + x, y_pk, 1, 1);
      }
      ili9341_set_background(LCD_TRACE_1_COLOR);
      if (prev_y_av >= 0) {
        int y0 = (prev_y_av < y_av) ? prev_y_av : y_av;
        int h = (prev_y_av < y_av) ? (y_av - prev_y_av + 1) : (prev_y_av - y_av + 1);
        ili9341_fill(px + x, y0, 1, h);
      } else {
        ili9341_fill(px + x, y_av, 1, 1);
      }
      prev_y_av = y_av;
    }
  }

  // Progress bar
  const int bar_y = py + ph + 5;
  int fill_w = (step_total > 0) ? ((int)step_idx * pw) / (int)step_total : 0;
  if (fill_w > pw) fill_w = pw;
  ili9341_set_background(LCD_MENU_COLOR);
  if (fill_w > 0) ili9341_fill(px, bar_y, fill_w, 8);
  ili9341_set_background(LCD_GRID_COLOR);
  if (pw > fill_w) ili9341_fill(px + fill_w, bar_y, pw - fill_w, 8);
}

static bool survey_run_avg_segment(freq_t seg_start, freq_t seg_stop, uint16_t points,
                                   uint8_t avg_n, bool allow_early_stop)
{
  set_frequencies(seg_start, seg_stop, points);
  uint8_t done_n = 0;
  for (uint8_t a = 0; a < avg_n; a++) {
    if (ui_survey_abort_requested() || operation_requested != OP_NONE)
      return false;
    setting.sweep = true;
    sweep(true);
    setting.sweep = false;
    if (operation_requested != OP_NONE)
      return false;
    for (uint16_t i = 0; i < points; i++) {
      float v = value(measured[TRACE_ACTUAL][i]);
      if (a == 0) {
        measured[TRACE_TEMP][i] = v;
        measured[TRACE_STORED][i] = v;
      } else {
        measured[TRACE_TEMP][i] += v;
        if (v > measured[TRACE_STORED][i])
          measured[TRACE_STORED][i] = v;
      }
    }
    done_n = a + 1;

    // Optional Adaptive Early-Stop: if segment is clearly empty after 2 sweeps, skip remaining
    if (allow_early_stop && done_n == 2 && avg_n > 2) {
      float inv2 = 0.5f;
      float mean = 0.0f, max_pk = -200.0f;
      for (uint16_t i = 0; i < points; i++) {
        float av = measured[TRACE_TEMP][i] * inv2;
        mean += av;
        if (measured[TRACE_STORED][i] > max_pk) max_pk = measured[TRACE_STORED][i];
      }
      mean /= (float)points;
      if ((max_pk - mean) < ((float)rf_survey_cfg.thresh_db - 3.0f))
        break;
    }
  }
  float inv_n = 1.0f / (float)done_n;
  for (uint16_t i = 0; i < points; i++)
    measured[TRACE_TEMP][i] *= inv_n;
  return true;
}

void rf_survey_run(bool from_console)
{
#ifdef __DISABLE_HOT_INSERT__
  if (!sd_card_inserted_at_boot) {
    if (from_console)
      shell_printf("Error: Restart tinySA to use SD card\r\n");
    else
      drawMessageBox("Warning:", "Restart tinySA to use SD card", 2000);
    return;
  }
#endif

  freq_t seg_span = (rf_survey_cfg.profile == SURVEY_PROF_FAST) ? 250000000ULL :
                    (rf_survey_cfg.profile == SURVEY_PROF_DEEP) ?  45000000ULL :
                    (rf_survey_cfg.profile == SURVEY_PROF_SENS) ?  10000000ULL : 125000000ULL;

  freq_t f_min, f_max;
  if (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL) {
    f_min = (minFreq < 100000ULL) ? 100000ULL : minFreq;
    freq_t ultra_cap = config.ultra ? 7300000000ULL : 900000000ULL;
    f_max = (maxFreq > ultra_cap) ? ultra_cap : maxFreq;
  } else {
    f_min = get_sweep_frequency(ST_START);
    f_max = get_sweep_frequency(ST_STOP);
  }
  if (f_max <= f_min) {
    f_min = 100000ULL;
    f_max = config.ultra ? 7300000000ULL : 900000000ULL;
  }

  operation_requested = OP_NONE;
  pause_sweep();

  uint32_t old_points = sweep_points;
  uint32_t old_rbw = setting.rbw_x10;
  uint8_t old_avg = setting.average[TRACE_ACTUAL];
  bool old_stored0 = setting.stored[TRACE_ACTUAL];
  bool old_stored1 = setting.stored[TRACE_STORED];
  bool old_stored3 = setting.stored[TRACE_TEMP];
#ifdef __BANDS__
  uint8_t old_multi_band = setting.multi_band;
  setting.multi_band = false;
#endif
#ifdef __SPUR__
  uint8_t old_spur = setting.spur_removal;
  setting.spur_removal = rf_survey_cfg.spur_removal;
#endif
  uint8_t old_lna = setting.lna;
  uint8_t old_auto_atten = setting.auto_attenuation;
  float old_atten = get_attenuation();
  if (rf_survey_cfg.profile == SURVEY_PROF_SENS) {
    setting.lna = true;
    setting.auto_attenuation = false;
    set_attenuation(0.0f);
  }

  setting.average[TRACE_ACTUAL] = AV_OFF;
  setting.stored[TRACE_ACTUAL] = false;
  setting.stored[TRACE_STORED] = true;
  setting.stored[TRACE_TEMP] = true;
  sweep_points = POINTS_COUNT;

  FRESULT res = f_mount(fs_volume, "", 1);
  if (res != FR_OK) {
    if (from_console) shell_printf("SD mount failed (%d)\r\n", res);
    else drawMessageBox("RF SURVEY", "SD mount failed", 2000);
    goto restore;
  }

  uint32_t tr = rtc_get_tr_bcd();
  uint32_t dr = rtc_get_dr_bcd();
  plot_printf(survey_last_file, sizeof(survey_last_file), "SR_%06x_%06x.CSV", dr, tr);
  survey_has_file = true;
  res = f_open(fs_file, survey_last_file, FA_CREATE_ALWAYS | FA_READ | FA_WRITE);
  if (res != FR_OK) {
    if (from_console) shell_printf("SD open failed (%d)\r\n", res);
    else drawMessageBox("RF SURVEY", "SD open failed", 2000);
    goto restore;
  }

  bool aborted = false;
  survey_zone_count = 0;
  survey_top_count = 0;
  survey_has_plot = false;

  // Write metadata header
  {
    char *buf = (char *)spi_buffer;
    const char *det_name = (rf_survey_cfg.detect_mode == SURVEY_DET_AVG_ONLY) ? "AVG" :
                           (rf_survey_cfg.detect_mode == SURVEY_DET_PEAK_ONLY) ? "PEAK" : "AVG+PEAK";
    const char *prof_name = (rf_survey_cfg.profile == SURVEY_PROF_FAST) ? "FAST" :
                            (rf_survey_cfg.profile == SURVEY_PROF_DEEP) ? "DEEP" :
                            (rf_survey_cfg.profile == SURVEY_PROF_SENS) ? "SENS" : "BALANCED";
    const char *avg_mode_s = (rf_survey_cfg.avg_mode == SURVEY_AVG_ADAPTIVE) ? "ADAPTIVE" : "UNIFORM";
    const char *lna_str = setting.lna ? "ON" : "OFF";
    int atten_db = setting.auto_attenuation ? -1 : (int)get_attenuation();
    buf += plot_printf(buf, 512,
      "# Instrument: Zeenko ZS-407 (tinySA Ultra+)\r\n"
      "# Mode: Dual-Pass Adaptive RF Survey\r\n"
      "# File: %s\r\n"
      "# Range_Hz: %U - %U\r\n"
      "# Profile: %s (Adaptive RBW)\r\n"
      "# Averaging: %u (%s)\r\n"
      "# Threshold_dB: %u\r\n"
      "# DetectMode: %s\r\n"
      "# LNA: %s\r\n"
      "# SpurRemoval: %s\r\n"
      "# Atten_dB: %d\r\n"
      "# Unit: dBm\r\n"
      "Freq_Hz,Avg_dBm,Peak_dBm,RBW_Hz,Pass,Zone_ID,NoiseFloor_dBm\r\n",
      survey_last_file, f_min, f_max, prof_name,
      rf_survey_cfg.avg_count, avg_mode_s, rf_survey_cfg.thresh_db, det_name,
      lna_str, rf_survey_cfg.spur_removal ? "ON" : "OFF", atten_db);
    res = survey_write_buf((char *)spi_buffer, buf - (char *)spi_buffer);
    if (res != FR_OK) { aborted = true; goto close_file; }
  }

  uint16_t total_segs = (uint16_t)(((f_max - f_min) + seg_span - 1) / seg_span);
  if (total_segs == 0) total_segs = 1;

  uint32_t last_rbw_x10 = 0;
  bool allow_early = (rf_survey_cfg.avg_mode == SURVEY_AVG_ADAPTIVE);

  if (!from_console) {
    survey_draw_dashboard(1, 0, total_segs, f_min, 0, -100.0f, 0, true, false, true);
    survey_draw_top_peaks();
  } else {
    shell_printf("Survey started: %s (%u segs)\r\n", survey_last_file, total_segs);
  }

  // ---------------- INF LIVE INTEGRATION MODE (avg_count == 0) ----------------
  if (rf_survey_cfg.avg_count == 0) {
    freq_t int_stop = f_max;
    uint32_t rbw_x10 = survey_pick_rbw_x10(int_stop - f_min, 1, rf_survey_cfg.profile);
    uint32_t rbw_hz = rbw_x10 * 100;
    set_RBW(rbw_x10);
    set_frequencies(f_min, int_stop, POINTS_COUNT);
    if (!from_console)
      survey_draw_dashboard(1, 0, 100, f_min, rbw_hz, -100.0f, 0, true, false, true);
    else
      shell_printf("Live integration started: %s (send any key to stop & save)\r\n", survey_last_file);

    uint32_t n = 0;
    float nf = -100.0f, sigma = 1.5f;
    while (1) {
      if (ui_survey_abort_requested() || operation_requested != OP_NONE)
        break;
      setting.sweep = true;
      sweep(true);
      setting.sweep = false;
      if (operation_requested != OP_NONE)
        break;
      n++;
      float inv_n = 1.0f / (float)n;
      for (uint16_t i = 0; i < POINTS_COUNT; i++) {
        float v = value(measured[TRACE_ACTUAL][i]);
        if (n == 1) {
          measured[TRACE_TEMP][i] = v;
          measured[TRACE_STORED][i] = v;
        } else {
          measured[TRACE_TEMP][i] += (v - measured[TRACE_TEMP][i]) * inv_n;
          if (v > measured[TRACE_STORED][i])
            measured[TRACE_STORED][i] = v;
        }
      }
      nf = survey_estimate_noise_stats(measured[TRACE_TEMP], POINTS_COUNT, &sigma);
      survey_has_plot = true;
      survey_last_nf = nf;
      survey_last_freq = int_stop;
      survey_last_rbw = rbw_hz;
      if (!from_console)
        survey_draw_dashboard(1, (uint16_t)(n > 999 ? 999 : n), 999, int_stop, rbw_hz, nf, (uint16_t)(sigma * 10.0f), false, true, true);
    }

    if (n > 0) {
      float eff_thr = (rf_survey_cfg.profile == SURVEY_PROF_SENS)
                        ? fminf((float)rf_survey_cfg.thresh_db, fmaxf(2.5f, 4.0f * sigma))
                        : (float)rf_survey_cfg.thresh_db;
      for (uint16_t i = 0; i < POINTS_COUNT; i++) {
        float snr = measured[TRACE_STORED][i] - nf;
        if (snr >= eff_thr)
          survey_record_top_peak(getFrequency(i), measured[TRACE_STORED][i], measured[TRACE_TEMP][i], snr);
      }
      survey_write_trace_csv(rbw_hz, 1, (uint16_t)(n > 65535 ? 65535 : n), nf);
      if (from_console)
        shell_printf("Integrated N=%u sweeps, NF=%.2f dBm, sigma=%.2f dB\r\n", n, nf, sigma);
    }
    aborted = false;
    goto close_file;
  }

  // ---------------- PASS 1: Overview ----------------
  for (uint16_t s = 0; s < total_segs; s++) {
    freq_t seg_start = f_min + (freq_t)s * seg_span;
    freq_t seg_stop = seg_start + seg_span;
    if (seg_stop > f_max || s == total_segs - 1)
      seg_stop = f_max;

    uint32_t rbw1_x10 = survey_pick_rbw_x10(seg_stop - seg_start, 1, rf_survey_cfg.profile);
    if (rbw1_x10 != last_rbw_x10) {
      set_RBW(rbw1_x10);
      last_rbw_x10 = rbw1_x10;
    }
    uint32_t rbw1_hz = rbw1_x10 * 100;

    if (!survey_run_avg_segment(seg_start, seg_stop, POINTS_COUNT, rf_survey_cfg.avg_count, allow_early)) {
      aborted = true;
      break;
    }

    float noise_sigma = 1.5f;
    float noise_floor = survey_estimate_noise_stats(measured[TRACE_TEMP], POINTS_COUNT, &noise_sigma);
    float eff_thresh = (float)rf_survey_cfg.thresh_db;
    if (rf_survey_cfg.profile == SURVEY_PROF_SENS) {
      float cfar_thr = 4.0f * noise_sigma;
      if (cfar_thr < 2.5f) cfar_thr = 2.5f;
      if (cfar_thr < eff_thresh) eff_thresh = cfar_thr;
    }
    freq_t step_hz = (seg_stop - seg_start) / (POINTS_COUNT - 1);
    freq_t guard = step_hz * 2;
    if (guard < 100000ULL) guard = 100000ULL;

    bool in_zone = false;
    uint8_t gap = 0;
    freq_t z_start = 0, z_stop = 0;
    float z_peak_snr = 0.0f;

    for (uint16_t i = 0; i < POINTS_COUNT; i++) {
      float avg_v = measured[TRACE_TEMP][i];
      float peak_v = measured[TRACE_STORED][i];
      float metric = (rf_survey_cfg.detect_mode == SURVEY_DET_AVG_ONLY) ? avg_v :
                     (rf_survey_cfg.detect_mode == SURVEY_DET_PEAK_ONLY) ? peak_v :
                     (peak_v > avg_v ? peak_v : avg_v);
      float snr = metric - noise_floor;
      bool active = (snr >= eff_thresh);

      if (active) {
        freq_t f = getFrequency(i);
        survey_record_top_peak(f, peak_v, avg_v, snr);
        if (!in_zone) {
          in_zone = true;
          z_start = (f > f_min + guard) ? (f - guard) : f_min;
          z_stop = (f + guard < f_max) ? (f + guard) : f_max;
          z_peak_snr = snr;
        } else {
          z_stop = (f + guard < f_max) ? (f + guard) : f_max;
          if (snr > z_peak_snr) z_peak_snr = snr;
        }
        gap = 0;
      } else if (in_zone) {
        gap++;
        if (gap > 2) {
          survey_add_zone(z_start, z_stop, z_peak_snr, guard);
          in_zone = false;
        }
      }
    }
    if (in_zone)
      survey_add_zone(z_start, z_stop, z_peak_snr, guard);

    if (!survey_write_trace_csv(rbw1_hz, 1, 0, noise_floor)) {
      aborted = true;
      break;
    }

    survey_has_plot = true;
    survey_last_nf = noise_floor;
    survey_last_freq = seg_stop;
    survey_last_rbw = rbw1_hz;

    if (!from_console) {
      survey_draw_dashboard(1, s + 1, total_segs, seg_stop, rbw1_hz, noise_floor, survey_zone_count, false, true, true);
      survey_draw_top_peaks();
    }
  }

  // ---------------- PASS 2: Strongest Zones First ----------------
  if (!aborted && survey_zone_count > 0) {
    survey_sort_zones_by_snr();
    uint8_t p2_avg = (rf_survey_cfg.avg_count > 8) ? 8 : rf_survey_cfg.avg_count;
    if (!from_console)
      survey_draw_dashboard(2, 0, survey_zone_count, survey_zones[0].start, 0, -100.0f, survey_zone_count, false, false, true);
    else
      shell_printf("Pass 2: %u zones (sorted by SNR)\r\n", survey_zone_count);

    for (uint16_t z = 0; z < survey_zone_count; z++) {
      freq_t zs = survey_zones[z].start;
      freq_t ze = survey_zones[z].stop;
      if (ze <= zs) continue;

      uint32_t rbw2_x10 = survey_pick_rbw_x10(ze - zs, 2, rf_survey_cfg.profile);
      if (rbw2_x10 != last_rbw_x10) {
        set_RBW(rbw2_x10);
        last_rbw_x10 = rbw2_x10;
      }
      uint32_t rbw2_hz = rbw2_x10 * 100;

      freq_t max_p2_span = (freq_t)(POINTS_COUNT - 1) * (freq_t)(rbw2_hz / 2);
      if (max_p2_span < 200000ULL) max_p2_span = 200000ULL;

      float last_nf = -100.0f;
      freq_t cur = zs;
      while (cur < ze) {
        freq_t sub_end = cur + max_p2_span;
        if (sub_end > ze) sub_end = ze;

        if (!survey_run_avg_segment(cur, sub_end, POINTS_COUNT, p2_avg, false)) {
          aborted = true;
          break;
        }

        last_nf = survey_estimate_noise_stats(measured[TRACE_TEMP], POINTS_COUNT, NULL);
        // Refine top peak list with high-resolution Pass 2 frequency/level
        uint16_t best_i = 0;
        for (uint16_t i = 1; i < POINTS_COUNT; i++) {
          if (measured[TRACE_STORED][i] > measured[TRACE_STORED][best_i])
            best_i = i;
        }
        float p2_snr = measured[TRACE_STORED][best_i] - last_nf;
        if (p2_snr >= (float)rf_survey_cfg.thresh_db) {
          survey_record_top_peak(getFrequency(best_i), measured[TRACE_STORED][best_i],
                                 measured[TRACE_TEMP][best_i], p2_snr);
        }
        if (!survey_write_trace_csv(rbw2_hz, 2, z + 1, last_nf)) {
          aborted = true;
          break;
        }
        cur = sub_end;
      }
      if (aborted) break;

      survey_has_plot = true;
      survey_last_nf = last_nf;
      survey_last_freq = ze;
      survey_last_rbw = rbw2_hz;

      if (!from_console) {
        survey_draw_dashboard(2, z + 1, survey_zone_count, ze, rbw2_hz, last_nf, survey_zone_count, false, true, true);
        survey_draw_top_peaks();
      }
    }
  }

close_file:
  f_close(fs_file);
  survey_last_aborted = aborted;
  if (from_console) {
    shell_printf("Survey %s: %s, zones=%u\r\n",
                 aborted ? "aborted" : "done", survey_last_file, survey_zone_count);
  }

restore:
#ifdef __BANDS__
  setting.multi_band = old_multi_band;
#endif
#ifdef __SPUR__
  setting.spur_removal = old_spur;
#endif
  setting.lna = old_lna;
  setting.auto_attenuation = old_auto_atten;
  if (!old_auto_atten)
    set_attenuation(old_atten);
  setting.average[TRACE_ACTUAL] = old_avg;
  setting.stored[TRACE_ACTUAL] = old_stored0;
  setting.stored[TRACE_STORED] = old_stored1;
  setting.stored[TRACE_TEMP] = old_stored3;
  sweep_points = old_points;
  set_RBW(old_rbw);
  update_frequencies();
  dirty = true;
  if (from_console)
    resume_sweep();
}

// Interactive screen: stays open between scans for rapid walk-testing
void rf_survey_ui(void)
{
  if (!survey_has_file)
    survey_last_file[0] = '\0';
  pause_sweep();
  redraw_request = 0;
  survey_draw_dashboard(0, 0, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                        survey_zone_count, true, survey_has_plot, false);
  survey_draw_top_peaks();

  bool exit_by_console = false;
  while (1) {
#ifdef __WATCHDOG__
    wdgReset(&WDGD1);
#endif
    int tx = 0, ty = 0;
    int evt = ui_survey_poll_input(&tx, &ty);
    if (evt == 3) { // USB console command arrived (e.g. capture)
      exit_by_console = true;
      break;
    }

    if (evt == 2) { // Jog click -> immediate scan
      rf_survey_run(false);
      if (operation_requested & OP_CONSOLE) break;
      survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                            survey_zone_count, true, survey_has_plot, false);
      survey_draw_top_peaks();
      continue;
    }

    if (evt == 1 && ty <= 24 && tx >= 0 && tx < LCD_WIDTH) {
      if (tx < 310) { // Tap left/mid header -> cycle Threshold (+6/+10/+15/+20 dB)
        if (rf_survey_cfg.thresh_db == 6) rf_survey_cfg.thresh_db = 10;
        else if (rf_survey_cfg.thresh_db == 10) rf_survey_cfg.thresh_db = 15;
        else if (rf_survey_cfg.thresh_db == 15) rf_survey_cfg.thresh_db = 20;
        else rf_survey_cfg.thresh_db = 6;
      } else { // Tap right header -> toggle Spur Removal (ON/OFF)
        rf_survey_cfg.spur_removal = !rf_survey_cfg.spur_removal;
      }
      survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                            survey_zone_count, false, false, false);
    } else if (evt == 1 && ty > 24 && ty <= 48 && tx >= 0 && tx < LCD_WIDTH) {
      // Tap START (left) or STOP (right) -> open native frequency keypad
      ui_survey_edit_freq(tx < (LCD_WIDTH / 2));
      rf_survey_cfg.range_mode = SURVEY_RANGE_SPAN;
      pause_sweep();
      survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                            survey_zone_count, true, survey_has_plot, false);
      survey_draw_top_peaks();
    } else if (evt == 1 && ty >= SB_BTN_Y - 6 && tx >= 0 && tx < LCD_WIDTH) {
      int btn = (tx - 2) / (SB_BTN_W + SB_BTN_GAP);
      if (btn < 0) btn = 0;
      if (btn == 0) { // SCAN
        rf_survey_run(false);
        if (operation_requested & OP_CONSOLE) break;
        survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                              survey_zone_count, true, survey_has_plot, false);
        survey_draw_top_peaks();
      } else if (btn == 1) { // RANGE
        rf_survey_cfg.range_mode = (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL)
                                     ? SURVEY_RANGE_SPAN : SURVEY_RANGE_FULL;
        survey_draw_buttons(false);
        survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                              survey_zone_count, false, false, false);
      } else if (btn == 2) { // AVG (1, 4, 8, 16, 32, 64, INF)
        if (rf_survey_cfg.avg_count == 1) rf_survey_cfg.avg_count = 4;
        else if (rf_survey_cfg.avg_count == 4) rf_survey_cfg.avg_count = 8;
        else if (rf_survey_cfg.avg_count == 8) rf_survey_cfg.avg_count = 16;
        else if (rf_survey_cfg.avg_count == 16) rf_survey_cfg.avg_count = 32;
        else if (rf_survey_cfg.avg_count == 32) rf_survey_cfg.avg_count = 64;
        else if (rf_survey_cfg.avg_count == 64) rf_survey_cfg.avg_count = 0; // INF
        else rf_survey_cfg.avg_count = 1;
        survey_draw_buttons(false);
      } else if (btn == 3) { // AVG MODE (UNIFORM / ADAPTIVE)
        rf_survey_cfg.avg_mode = (rf_survey_cfg.avg_mode == SURVEY_AVG_UNIFORM)
                                   ? SURVEY_AVG_ADAPTIVE : SURVEY_AVG_UNIFORM;
        survey_draw_buttons(false);
      } else if (btn == 4) { // PROFILE
        rf_survey_cfg.profile = (rf_survey_cfg.profile + 1) % 4;
        survey_draw_buttons(false);
      } else if (btn == 5) { // EXIT
        break;
      }
    }
    chThdSleepMilliseconds(30);
  }

  if (!exit_by_console) {
    dirty = true;
    resume_sweep();
    ui_mode_normal();
  } else {
    redraw_request = 0;
  }
}

#endif // __RF_SURVEY__
