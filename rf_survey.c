#ifdef __RF_SURVEY__
#include "rf_survey.h"

#define SURVEY_MAX_ZONES   80
#define SURVEY_SD_CHUNK    1536

typedef struct {
  freq_t start;
  freq_t stop;
  float peak_snr;
} survey_zone_t;

rf_survey_cfg_t rf_survey_cfg = {
  .range_mode = SURVEY_RANGE_FULL,
  .avg_count = 8,
  .thresh_db = 10,
  .profile = SURVEY_PROF_BALANCED,
  .detect_mode = SURVEY_DET_AVG_PEAK,
  .avg_mode = SURVEY_AVG_UNIFORM,
  .spur_removal = 0,
  .p2_max_avg = 4,
  .p2_max_chunks = 3,
  .force_lna = 0,
};

volatile bool rf_survey_open_req = false;

typedef struct {
  freq_t f_min;
  freq_t f_max;
  freq_t seg_span;
  uint16_t total_segs;
  uint32_t old_points;
  uint32_t old_rbw;
  float old_atten;
  uint8_t old_avg;
  uint8_t old_lna;
  uint8_t old_auto_atten;
  uint8_t old_multi_band;
  uint8_t old_spur;
  bool old_stored0;
  bool old_stored1;
  bool old_stored3;
} survey_ctx_t;

static survey_ctx_t __attribute__((section(".ram4"))) survey_ctx;

static survey_zone_t __attribute__((section(".ram4"))) survey_zones[SURVEY_MAX_ZONES];
static uint16_t survey_zone_count = 0;
static int8_t __attribute__((section(".ram4"))) survey_ov_avg[POINTS_COUNT];
static int8_t __attribute__((section(".ram4"))) survey_ov_pk[POINTS_COUNT];
static char __attribute__((section(".ram4"))) survey_last_file[32];
static char __attribute__((section(".ram4"))) survey_line[64];
static bool survey_has_file = false;
static bool survey_last_aborted = false;
static bool survey_has_plot = false;
static bool survey_has_overview = false;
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
      min_x10 = 10;
      max_x10 = (span_hz > 20000000ULL) ? 3000 : 300; // 1..30 kHz narrow, up to 300 kHz wide
    } else {
      max_x10 = (profile == SURVEY_PROF_FAST) ? 6000 :
                (profile == SURVEY_PROF_DEEP) ? 1000 : 3000;
      min_x10 = 100; // >= 10 kHz for Pass 1 overview
    }
  } else {
    bool wide_zone = (span_hz > 10000000ULL); // > 10 MHz (LTE, Wi-Fi, TV, broadband)
    if (profile == SURVEY_PROF_FAST) {
      min_x10 = 300;
      max_x10 = wide_zone ? 1000 : 300;   // 30..100 kHz
    } else if (profile == SURVEY_PROF_DEEP) {
      min_x10 = 10;
      max_x10 = wide_zone ? 100 : 30;     // 1..10 kHz
    } else if (profile == SURVEY_PROF_SENS) {
      min_x10 = 2;
      max_x10 = wide_zone ? 30 : 10;      // 200Hz..3 kHz
    } else {
      min_x10 = 100;
      max_x10 = wide_zone ? 300 : 100;    // 10..30 kHz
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

#define SB_FREQ_Y   214
#define SB_FREQ_H   44
#define SB_BTN_Y    264
#define SB_BTN_H    50
#define SB_BTN_W    76
#define SB_BTN_GAP  4
#define SB_BTN_X(i) (2 + (i) * (SB_BTN_W + SB_BTN_GAP))

static void survey_draw_rect_btn(int x, int y, int w, int h, const char *l1, const char *l2, bool active)
{
  ili9341_set_background(LCD_GRID_COLOR);
  ili9341_fill(x, y, w, h);
  ili9341_set_background(active ? LCD_BRIGHT_COLOR_GREEN : LCD_MENU_COLOR);
  ili9341_fill(x + 1, y + 1, w - 2, h - 2);
  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  ili9341_drawstring_7x13(l1, x + 6, y + 6);
  if (l2 && l2[0])
    ili9341_drawstring_7x13(l2, x + 6, y + 24);
}

static void survey_draw_freq_buttons(void)
{
#ifdef __UI_OFF__
  if (ui_off) return;
#endif
  freq_t f1, f2;
  if (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL) {
    f1 = (minFreq < 100000ULL) ? 100000ULL : minFreq;
    freq_t ultra_cap = config.ultra ? 7300000000ULL : 900000000ULL;
    f2 = (maxFreq > ultra_cap) ? ultra_cap : maxFreq;
  } else {
    f1 = get_sweep_frequency(ST_START);
    f2 = get_sweep_frequency(ST_STOP);
  }
  plot_printf(survey_line, sizeof(survey_line), "%u.%02u MHz",
              (uint32_t)(f1 / 1000000ULL), (uint32_t)((f1 % 1000000ULL) / 10000ULL));
  survey_draw_rect_btn(2, SB_FREQ_Y, 236, SB_FREQ_H, "START FREQ (tap)", survey_line, false);

  plot_printf(survey_line, sizeof(survey_line), "%u.%02u MHz",
              (uint32_t)(f2 / 1000000ULL), (uint32_t)((f2 % 1000000ULL) / 10000ULL));
  survey_draw_rect_btn(242, SB_FREQ_Y, 236, SB_FREQ_H, "STOP FREQ (tap)", survey_line, false);
}

static void survey_draw_buttons(bool running, bool in_setup)
{
#ifdef __UI_OFF__
  if (ui_off) return;
#endif
  survey_draw_rect_btn(SB_BTN_X(0), SB_BTN_Y, SB_BTN_W, SB_BTN_H,
                       running ? "STOP" : "SCAN", running ? "ABORT" : "START", running);
  survey_draw_rect_btn(SB_BTN_X(1), SB_BTN_Y, SB_BTN_W, SB_BTN_H,
                       "RANGE", rf_survey_cfg.range_mode == SURVEY_RANGE_FULL ? "FULL" : "SPAN", false);
  if (rf_survey_cfg.avg_count == 0)
    survey_draw_rect_btn(SB_BTN_X(2), SB_BTN_Y, SB_BTN_W, SB_BTN_H, "AVG", "INF", false);
  else {
    plot_printf(survey_line, sizeof(survey_line), "%ux", rf_survey_cfg.avg_count);
    survey_draw_rect_btn(SB_BTN_X(2), SB_BTN_Y, SB_BTN_W, SB_BTN_H, "AVG", survey_line, false);
  }
  survey_draw_rect_btn(SB_BTN_X(3), SB_BTN_Y, SB_BTN_W, SB_BTN_H, "PROF",
                       rf_survey_cfg.profile == SURVEY_PROF_FAST ? "FAST" :
                       rf_survey_cfg.profile == SURVEY_PROF_DEEP ? "DEEP" :
                       rf_survey_cfg.profile == SURVEY_PROF_SENS ? "SENS" : "BAL", false);
  survey_draw_rect_btn(SB_BTN_X(4), SB_BTN_Y, SB_BTN_W, SB_BTN_H,
                       in_setup ? "PLOT" : "SETUP", in_setup ? "BACK" : "MORE", in_setup);
  survey_draw_rect_btn(SB_BTN_X(5), SB_BTN_Y, SB_BTN_W, SB_BTN_H, "EXIT", "BACK", false);
}

#define SB_SET_Y0   30
#define SB_SET_H    52
#define SB_SET_GAP  6
#define SB_SET_W    234

static void survey_draw_setup_tab(void)
{
#ifdef __UI_OFF__
  if (ui_off) return;
#endif
  ili9341_set_background(LCD_BG_COLOR);
  ili9341_fill(0, 24, LCD_WIDTH, SB_BTN_Y - 24);
  ili9341_set_background(LCD_MENU_COLOR);
  ili9341_fill(0, 0, LCD_WIDTH, 24);
  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  ili9341_drawstring_7x13("RF SURVEY - FINE SETTINGS", 8, 5);

  const int x0 = 4, x1 = 242;
  int y = SB_SET_Y0;

  survey_draw_rect_btn(x0, y, SB_SET_W, SB_SET_H, "AVG MODE",
                       rf_survey_cfg.avg_mode == SURVEY_AVG_ADAPTIVE ? "ADAPT (fast)" : "UNIFORM", false);
  survey_draw_rect_btn(x1, y, SB_SET_W, SB_SET_H, "DETECT MODE",
                       rf_survey_cfg.detect_mode == SURVEY_DET_AVG_ONLY ? "AVG ONLY" :
                       rf_survey_cfg.detect_mode == SURVEY_DET_PEAK_ONLY ? "PEAK ONLY" : "AVG + PEAK", false);

  y += SB_SET_H + SB_SET_GAP;
  plot_printf(survey_line, sizeof(survey_line), "+%u dB", rf_survey_cfg.thresh_db);
  survey_draw_rect_btn(x0, y, SB_SET_W, SB_SET_H, "THRESHOLD", survey_line, false);
  survey_draw_rect_btn(x1, y, SB_SET_W, SB_SET_H, "SPUR REMOVAL",
                       rf_survey_cfg.spur_removal ? "ON (2x slower)" : "OFF (fast)", rf_survey_cfg.spur_removal != 0);

  y += SB_SET_H + SB_SET_GAP;
  plot_printf(survey_line, sizeof(survey_line), "max %ux", rf_survey_cfg.p2_max_avg);
  survey_draw_rect_btn(x0, y, SB_SET_W, SB_SET_H, "PASS 2 AVG", survey_line, false);
  plot_printf(survey_line, sizeof(survey_line), "max %u / zone", rf_survey_cfg.p2_max_chunks);
  survey_draw_rect_btn(x1, y, SB_SET_W, SB_SET_H, "PASS 2 CHUNKS", survey_line, false);

  y += SB_SET_H + SB_SET_GAP;
  survey_draw_rect_btn(x0, y, SB_SET_W, SB_SET_H, "LNA FORCE",
                       rf_survey_cfg.force_lna ? "ON (forced)" : "AUTO (keep)", rf_survey_cfg.force_lna != 0);
  survey_draw_rect_btn(x1, y, SB_SET_W, SB_SET_H, "DONE", "RETURN TO PLOT", false);

  survey_draw_buttons(false, true);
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
    survey_draw_freq_buttons();
    survey_draw_buttons(running, false);
  }

  // Header status right side
  ili9341_set_background(LCD_MENU_COLOR);
  ili9341_fill(96, 0, LCD_WIDTH - 96, 24);
  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  if (running) {
    uint32_t mhz = (uint32_t)(f_cur / 1000000ULL);
    plot_printf(survey_line, sizeof(survey_line), "P%d[%u/%u] %uM %u.%uk NF:%.0f",
                pass, step_idx, step_total, mhz, rbw_hz / 1000, (rbw_hz % 1000) / 100, noise_floor);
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

  // Large spectrum plot area (y=28..198, height 170px)
  const int px = 8, py = 28, pw = LCD_WIDTH - 16, ph = 170;
  if (draw_plot || full_redraw) {
    ili9341_set_background(LCD_BG_COLOR);
    ili9341_fill(px, py, pw, ph);
    ili9341_set_background(LCD_GRID_COLOR);
    ili9341_fill(px, py, pw, 1);
    ili9341_fill(px, py + ph - 1, pw, 1);
  }

  if (draw_plot) {
    bool use_ov = (!running && survey_has_overview);
    float vmin = noise_floor - 10.0f;
    float vmax = vmin + 80.0f;
    for (uint16_t i = 0; i < POINTS_COUNT; i++) {
      float pk_i = use_ov ? (float)survey_ov_pk[i] : measured[TRACE_STORED][i];
      if (pk_i > vmax) vmax = pk_i;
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
      if (use_ov && survey_ov_avg[idx] == -128) {
        prev_y_av = -1;
        continue;
      }
      float pk = use_ov ? (float)survey_ov_pk[idx] : measured[TRACE_STORED][idx];
      float av = use_ov ? (float)survey_ov_avg[idx] : measured[TRACE_TEMP][idx];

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
                                   uint32_t rbw_x10, uint8_t avg_n, bool allow_early_stop)
{
  // CRITICAL: set_frequencies() MUST be called BEFORE set_RBW() so update_rbw()
  // computes vbwSteps from THIS segment's frequency_step, not a stale wider span!
  set_frequencies(seg_start, seg_stop, points);
  set_RBW(rbw_x10);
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

static __attribute__((noinline)) FRESULT survey_write_header(void)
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
    survey_last_file, survey_ctx.f_min, survey_ctx.f_max, prof_name,
    rf_survey_cfg.avg_count, avg_mode_s, rf_survey_cfg.thresh_db, det_name,
    lna_str, rf_survey_cfg.spur_removal ? "ON" : "OFF", atten_db);
  return survey_write_buf((char *)spi_buffer, buf - (char *)spi_buffer);
}

static __attribute__((noinline)) void survey_run_inf(bool from_console)
{
  freq_t f_min = survey_ctx.f_min;
  freq_t int_stop = survey_ctx.f_max;
  uint32_t rbw_x10 = survey_pick_rbw_x10(int_stop - f_min, 1, rf_survey_cfg.profile);
  uint32_t rbw_hz = rbw_x10 * 100;
  set_frequencies(f_min, int_stop, POINTS_COUNT);
  set_RBW(rbw_x10);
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
    survey_write_trace_csv(rbw_hz, 1, (uint16_t)(n > 65535 ? 65535 : n), nf);
    if (from_console)
      shell_printf("Integrated N=%u sweeps, NF=%.2f dBm, sigma=%.2f dB\r\n", n, nf, sigma);
  }
}

static __attribute__((noinline)) bool survey_run_pass1(bool from_console)
{
  freq_t f_min = survey_ctx.f_min;
  freq_t f_max = survey_ctx.f_max;
  freq_t seg_span = survey_ctx.seg_span;
  uint16_t total_segs = survey_ctx.total_segs;
  bool allow_early = (rf_survey_cfg.avg_mode == SURVEY_AVG_ADAPTIVE);

  for (uint16_t s = 0; s < total_segs; s++) {
    freq_t seg_start = f_min + (freq_t)s * seg_span;
    freq_t seg_stop = seg_start + seg_span;
    if (seg_stop > f_max || s == total_segs - 1)
      seg_stop = f_max;

    uint32_t rbw1_x10 = survey_pick_rbw_x10(seg_stop - seg_start, 1, rf_survey_cfg.profile);
    uint32_t rbw1_hz = rbw1_x10 * 100;

    if (!survey_run_avg_segment(seg_start, seg_stop, POINTS_COUNT, rbw1_x10, rf_survey_cfg.avg_count, allow_early))
      return false;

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

    if (!survey_write_trace_csv(rbw1_hz, 1, 0, noise_floor))
      return false;

    // Accumulate into full-range 450-bin overview (so final screen shows entire spectrum!)
    freq_t total_span = f_max - f_min;
    for (uint16_t i = 0; i < POINTS_COUNT; i++) {
      uint16_t oi;
      if (total_segs == 1) {
        oi = i;
      } else {
        freq_t f = getFrequency(i);
        oi = (total_span > 0 && f >= f_min)
               ? (uint16_t)(((f - f_min) * (POINTS_COUNT - 1) + (total_span >> 1)) / total_span)
               : 0;
        if (oi >= POINTS_COUNT) oi = POINTS_COUNT - 1;
      }
      int av_i = (int)measured[TRACE_TEMP][i];
      int pk_i = (int)measured[TRACE_STORED][i];
      if (av_i < -127) av_i = -127;
      if (av_i > 120) av_i = 120;
      if (pk_i < -127) pk_i = -127;
      if (pk_i > 120) pk_i = 120;
      if ((int8_t)av_i > survey_ov_avg[oi]) survey_ov_avg[oi] = (int8_t)av_i;
      if ((int8_t)pk_i > survey_ov_pk[oi]) survey_ov_pk[oi] = (int8_t)pk_i;
    }
    survey_has_overview = true;

    survey_has_plot = true;
    survey_last_nf = noise_floor;
    survey_last_freq = seg_stop;
    survey_last_rbw = rbw1_hz;

    if (!from_console) {
      survey_draw_dashboard(1, s + 1, total_segs, seg_stop, rbw1_hz, noise_floor, survey_zone_count, false, true, true);
    }
  }

  // Fill any single-bin rounding gaps in the 450-bin overview so the plot is a smooth line
  if (survey_has_overview) {
    uint16_t last_valid = POINTS_COUNT;
    for (uint16_t i = 0; i < POINTS_COUNT; i++) {
      if (survey_ov_avg[i] != -128) last_valid = i;
    }
    if (last_valid < POINTS_COUNT) {
      for (uint16_t i = 1; i <= last_valid; i++) {
        if (survey_ov_avg[i] == -128 && survey_ov_avg[i - 1] != -128) {
          survey_ov_avg[i] = survey_ov_avg[i - 1];
          survey_ov_pk[i] = survey_ov_pk[i - 1];
        }
      }
      for (int i = (int)last_valid - 1; i >= 0; i--) {
        if (survey_ov_avg[i] == -128 && survey_ov_avg[i + 1] != -128) {
          survey_ov_avg[i] = survey_ov_avg[i + 1];
          survey_ov_pk[i] = survey_ov_pk[i + 1];
        }
      }
    }
  }
  return true;
}

static __attribute__((noinline)) bool survey_run_pass2(bool from_console)
{
  survey_sort_zones_by_snr();
  uint8_t p2_cap = (rf_survey_cfg.p2_max_avg > 0) ? rf_survey_cfg.p2_max_avg : 4;
  uint8_t p2_avg = (rf_survey_cfg.avg_count > p2_cap) ? p2_cap : rf_survey_cfg.avg_count;
  uint8_t max_ch = (rf_survey_cfg.p2_max_chunks > 0) ? rf_survey_cfg.p2_max_chunks : 3;
  uint16_t p2_zones = survey_zone_count;
  if (rf_survey_cfg.profile == SURVEY_PROF_FAST) {
    if (p2_zones > 20) p2_zones = 20;
    if (p2_avg > 2) p2_avg = 2;
    if (max_ch > 2) max_ch = 2;
  }
  if (!from_console)
    survey_draw_dashboard(2, 0, p2_zones, survey_zones[0].start, 0, -100.0f, p2_zones, false, false, true);
  else
    shell_printf("Pass 2: %u/%u zones (sorted by SNR)\r\n", p2_zones, survey_zone_count);

  for (uint16_t z = 0; z < p2_zones; z++) {
    freq_t zs = survey_zones[z].start;
    freq_t ze = survey_zones[z].stop;
    if (ze <= zs) continue;

    freq_t z_span = ze - zs;
    uint32_t rbw2_x10 = survey_pick_rbw_x10(z_span, 2, rf_survey_cfg.profile);
    uint32_t rbw2_hz = rbw2_x10 * 100;
    freq_t max_p2_span = (freq_t)(POINTS_COUNT - 1) * (freq_t)(rbw2_hz / 2);
    if (max_p2_span < 200000ULL) max_p2_span = 200000ULL;
    if (z_span > max_p2_span * (freq_t)max_ch) {
      max_p2_span = (z_span + (freq_t)(max_ch - 1)) / (freq_t)max_ch;
      rbw2_x10 = survey_pick_rbw_x10(max_p2_span, 1, rf_survey_cfg.profile);
      rbw2_hz = rbw2_x10 * 100;
    }

    float last_nf = -100.0f;
    freq_t cur = zs;
    while (cur < ze) {
      freq_t sub_end = cur + max_p2_span;
      if (sub_end > ze) sub_end = ze;

      if (!survey_run_avg_segment(cur, sub_end, POINTS_COUNT, rbw2_x10, p2_avg, false))
        return false;

      last_nf = survey_estimate_noise_stats(measured[TRACE_TEMP], POINTS_COUNT, NULL);
      if (!survey_write_trace_csv(rbw2_hz, 2, z + 1, last_nf))
        return false;

      survey_has_plot = true;
      survey_last_nf = last_nf;
      survey_last_freq = sub_end;
      survey_last_rbw = rbw2_hz;
      if (!from_console)
        survey_draw_dashboard(2, z + 1, p2_zones, sub_end, rbw2_hz, last_nf, p2_zones, false, true, true);
      cur = sub_end;
    }
  }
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

  if (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL) {
    survey_ctx.f_min = (minFreq < 100000ULL) ? 100000ULL : minFreq;
    freq_t ultra_cap = config.ultra ? 7300000000ULL : 900000000ULL;
    survey_ctx.f_max = (maxFreq > ultra_cap) ? ultra_cap : maxFreq;
  } else {
    survey_ctx.f_min = get_sweep_frequency(ST_START);
    survey_ctx.f_max = get_sweep_frequency(ST_STOP);
  }
  if (survey_ctx.f_max <= survey_ctx.f_min) {
    survey_ctx.f_min = 100000ULL;
    survey_ctx.f_max = config.ultra ? 7300000000ULL : 900000000ULL;
  }

  survey_ctx.seg_span = (rf_survey_cfg.profile == SURVEY_PROF_FAST) ? 250000000ULL :
                        (rf_survey_cfg.profile == SURVEY_PROF_DEEP) ?  45000000ULL :
                        (rf_survey_cfg.profile == SURVEY_PROF_SENS) ?  10000000ULL : 125000000ULL;
  if (rf_survey_cfg.profile == SURVEY_PROF_SENS && (survey_ctx.f_max - survey_ctx.f_min) > 100000000ULL)
    survey_ctx.seg_span = (survey_ctx.f_max - survey_ctx.f_min) / 10;

  operation_requested = OP_NONE;
  pause_sweep();

  survey_ctx.old_points = sweep_points;
  survey_ctx.old_rbw = setting.rbw_x10;
  survey_ctx.old_avg = setting.average[TRACE_ACTUAL];
  survey_ctx.old_stored0 = setting.stored[TRACE_ACTUAL];
  survey_ctx.old_stored1 = setting.stored[TRACE_STORED];
  survey_ctx.old_stored3 = setting.stored[TRACE_TEMP];
#ifdef __BANDS__
  survey_ctx.old_multi_band = setting.multi_band;
  setting.multi_band = false;
#endif
#ifdef __SPUR__
  survey_ctx.old_spur = setting.spur_removal;
  setting.spur_removal = rf_survey_cfg.spur_removal;
#endif
  survey_ctx.old_lna = setting.lna;
  survey_ctx.old_auto_atten = setting.auto_attenuation;
  survey_ctx.old_atten = get_attenuation();
  if (rf_survey_cfg.profile == SURVEY_PROF_SENS || rf_survey_cfg.force_lna) {
    setting.lna = true;
    if (rf_survey_cfg.profile == SURVEY_PROF_SENS) {
      setting.auto_attenuation = false;
      set_attenuation(0.0f);
    }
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

  plot_printf(survey_last_file, sizeof(survey_last_file), "SR_%06x_%06x.CSV",
              rtc_get_dr_bcd(), rtc_get_tr_bcd());
  survey_has_file = true;
  res = f_open(fs_file, survey_last_file, FA_CREATE_ALWAYS | FA_READ | FA_WRITE);
  if (res != FR_OK) {
    if (from_console) shell_printf("SD open failed (%d)\r\n", res);
    else drawMessageBox("RF SURVEY", "SD open failed", 2000);
    goto restore;
  }

  bool aborted = false;
  survey_zone_count = 0;
  survey_has_plot = false;
  survey_has_overview = false;
  for (uint16_t i = 0; i < POINTS_COUNT; i++) {
    survey_ov_avg[i] = -128;
    survey_ov_pk[i] = -128;
  }

  if (survey_write_header() != FR_OK) {
    aborted = true;
    goto close_file;
  }

  survey_ctx.total_segs = (uint16_t)(((survey_ctx.f_max - survey_ctx.f_min) + survey_ctx.seg_span - 1) / survey_ctx.seg_span);
  if (survey_ctx.total_segs == 0) survey_ctx.total_segs = 1;

  if (!from_console)
    survey_draw_dashboard(1, 0, survey_ctx.total_segs, survey_ctx.f_min, 0, -100.0f, 0, true, false, true);
  else
    shell_printf("Survey started: %s (%u segs)\r\n", survey_last_file, survey_ctx.total_segs);

  if (rf_survey_cfg.avg_count == 0) {
    survey_run_inf(from_console);
    aborted = false;
  } else {
    if (!survey_run_pass1(from_console))
      aborted = true;
    else if (survey_zone_count > 0 && !survey_run_pass2(from_console))
      aborted = true;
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
  setting.multi_band = survey_ctx.old_multi_band;
#endif
#ifdef __SPUR__
  setting.spur_removal = survey_ctx.old_spur;
#endif
  setting.lna = survey_ctx.old_lna;
  setting.auto_attenuation = survey_ctx.old_auto_atten;
  if (!survey_ctx.old_auto_atten)
    set_attenuation(survey_ctx.old_atten);
  setting.average[TRACE_ACTUAL] = survey_ctx.old_avg;
  setting.stored[TRACE_ACTUAL] = survey_ctx.old_stored0;
  setting.stored[TRACE_STORED] = survey_ctx.old_stored1;
  setting.stored[TRACE_TEMP] = survey_ctx.old_stored3;
  sweep_points = survey_ctx.old_points;
  set_RBW(survey_ctx.old_rbw);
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

  bool exit_by_console = false;
  bool in_setup = false;
  while (1) {
#ifdef __WATCHDOG__
    wdgReset(&WDGD1);
#endif
    int tx = 0, ty = 0;
    int evt = ui_survey_poll_input(&tx, &ty);
    if (evt == 0) {
      chThdSleepMilliseconds(10);
      continue;
    }
    if (evt == 3) { // USB console command arrived (e.g. capture)
      exit_by_console = true;
      break;
    }

    if (evt == 2) { // Jog click -> immediate scan
      in_setup = false;
      rf_survey_run(false);
      if (operation_requested & OP_CONSOLE) { exit_by_console = true; break; }
      survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                            survey_zone_count, true, survey_has_plot, false);
      continue;
    }

    if (evt == 1 && tx >= 0 && tx < LCD_WIDTH) {
      if (ty >= SB_BTN_Y - 4) {
        int btn = (tx - 2) / (SB_BTN_W + SB_BTN_GAP);
        if (btn < 0) btn = 0;
        if (btn == 0) { // SCAN
          in_setup = false;
          rf_survey_run(false);
          if (operation_requested & OP_CONSOLE) { exit_by_console = true; break; }
          survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                                survey_zone_count, true, survey_has_plot, false);
        } else if (btn == 1) { // RANGE
          rf_survey_cfg.range_mode = (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL)
                                       ? SURVEY_RANGE_SPAN : SURVEY_RANGE_FULL;
          if (!in_setup) survey_draw_freq_buttons();
          survey_draw_buttons(false, in_setup);
        } else if (btn == 2) { // AVG (1, 4, 8, 16, 32, 64, INF)
          if (rf_survey_cfg.avg_count == 1) rf_survey_cfg.avg_count = 4;
          else if (rf_survey_cfg.avg_count == 4) rf_survey_cfg.avg_count = 8;
          else if (rf_survey_cfg.avg_count == 8) rf_survey_cfg.avg_count = 16;
          else if (rf_survey_cfg.avg_count == 16) rf_survey_cfg.avg_count = 32;
          else if (rf_survey_cfg.avg_count == 32) rf_survey_cfg.avg_count = 64;
          else if (rf_survey_cfg.avg_count == 64) rf_survey_cfg.avg_count = 0; // INF
          else rf_survey_cfg.avg_count = 1;
          survey_draw_buttons(false, in_setup);
        } else if (btn == 3) { // PROFILE
          rf_survey_cfg.profile = (rf_survey_cfg.profile + 1) % 4;
          survey_draw_buttons(false, in_setup);
        } else if (btn == 4) { // SETUP / PLOT tab toggle
          in_setup = !in_setup;
          if (in_setup)
            survey_draw_setup_tab();
          else
            survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                                  survey_zone_count, true, survey_has_plot, false);
        } else if (btn == 5) { // EXIT
          break;
        }
      } else if (in_setup && ty >= SB_SET_Y0 && ty < SB_BTN_Y - 2) {
        int row = (ty - SB_SET_Y0) / (SB_SET_H + SB_SET_GAP);
        int col = (tx >= 240) ? 1 : 0;
        if (row == 0 && col == 0) { // AVG MODE
          rf_survey_cfg.avg_mode = (rf_survey_cfg.avg_mode == SURVEY_AVG_UNIFORM)
                                     ? SURVEY_AVG_ADAPTIVE : SURVEY_AVG_UNIFORM;
          survey_draw_setup_tab();
        } else if (row == 0 && col == 1) { // DETECT MODE
          rf_survey_cfg.detect_mode = (rf_survey_cfg.detect_mode + 1) % 3;
          survey_draw_setup_tab();
        } else if (row == 1 && col == 0) { // THRESHOLD
          if (rf_survey_cfg.thresh_db == 3) rf_survey_cfg.thresh_db = 6;
          else if (rf_survey_cfg.thresh_db == 6) rf_survey_cfg.thresh_db = 10;
          else if (rf_survey_cfg.thresh_db == 10) rf_survey_cfg.thresh_db = 15;
          else if (rf_survey_cfg.thresh_db == 15) rf_survey_cfg.thresh_db = 20;
          else rf_survey_cfg.thresh_db = 3;
          survey_draw_setup_tab();
        } else if (row == 1 && col == 1) { // SPUR REMOVAL
          rf_survey_cfg.spur_removal = !rf_survey_cfg.spur_removal;
          survey_draw_setup_tab();
        } else if (row == 2 && col == 0) { // PASS 2 AVG
          if (rf_survey_cfg.p2_max_avg == 1) rf_survey_cfg.p2_max_avg = 2;
          else if (rf_survey_cfg.p2_max_avg == 2) rf_survey_cfg.p2_max_avg = 4;
          else if (rf_survey_cfg.p2_max_avg == 4) rf_survey_cfg.p2_max_avg = 8;
          else rf_survey_cfg.p2_max_avg = 1;
          survey_draw_setup_tab();
        } else if (row == 2 && col == 1) { // PASS 2 CHUNKS
          if (rf_survey_cfg.p2_max_chunks == 1) rf_survey_cfg.p2_max_chunks = 2;
          else if (rf_survey_cfg.p2_max_chunks == 2) rf_survey_cfg.p2_max_chunks = 3;
          else if (rf_survey_cfg.p2_max_chunks == 3) rf_survey_cfg.p2_max_chunks = 5;
          else rf_survey_cfg.p2_max_chunks = 1;
          survey_draw_setup_tab();
        } else if (row == 3 && col == 0) { // LNA FORCE
          rf_survey_cfg.force_lna = !rf_survey_cfg.force_lna;
          survey_draw_setup_tab();
        } else if (row == 3 && col == 1) { // BACK TO PLOT
          in_setup = false;
          survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                                survey_zone_count, true, survey_has_plot, false);
        }
      } else if (!in_setup && ty <= 24) {
        if (tx < 310) { // Tap left/mid header -> cycle Threshold
          if (rf_survey_cfg.thresh_db == 3) rf_survey_cfg.thresh_db = 6;
          else if (rf_survey_cfg.thresh_db == 6) rf_survey_cfg.thresh_db = 10;
          else if (rf_survey_cfg.thresh_db == 10) rf_survey_cfg.thresh_db = 15;
          else if (rf_survey_cfg.thresh_db == 15) rf_survey_cfg.thresh_db = 20;
          else rf_survey_cfg.thresh_db = 3;
        } else { // Tap right header -> toggle Spur Removal
          rf_survey_cfg.spur_removal = !rf_survey_cfg.spur_removal;
        }
        survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                              survey_zone_count, false, false, false);
      } else if (!in_setup && ty >= SB_FREQ_Y - 4 && ty < SB_BTN_Y - 2) {
        // Tap START (left) or STOP (right) button -> open native frequency keypad
        ui_survey_edit_freq(tx < (LCD_WIDTH / 2));
        rf_survey_cfg.range_mode = SURVEY_RANGE_SPAN;
        pause_sweep();
        redraw_request = 0;
        survey_draw_dashboard(0, 1, 1, survey_last_freq, survey_last_rbw, survey_last_nf,
                              survey_zone_count, true, survey_has_plot, false);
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
