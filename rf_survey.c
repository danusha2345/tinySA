#ifdef TINYSA4
#include "rf_survey.h"

#define SURVEY_MAX_ZONES 80
#define SURVEY_SD_CHUNK  1536

typedef struct {
  freq_t start;
  freq_t stop;
  float peak_snr;
} survey_zone_t;

rf_survey_cfg_t rf_survey_cfg = {
  .range_mode = SURVEY_RANGE_FULL,
  .avg_count = 4,
  .thresh_db = 10,
  .profile = SURVEY_PROF_BALANCED,
  .detect_mode = SURVEY_DET_AVG_PEAK,
};

static survey_zone_t __attribute__((section(".ram4"))) survey_zones[SURVEY_MAX_ZONES];
static uint16_t survey_zone_count = 0;

static float survey_estimate_noise_floor(const float *avg_trace, uint16_t points)
{
  if (points == 0)
    return -100.0f;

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

static void survey_draw_progress(uint8_t pass, uint16_t step_idx, uint16_t step_total,
                                 freq_t f_cur, uint16_t zones, bool draw_bg)
{
#ifdef __UI_OFF__
  if (ui_off)
    return;
#endif
  char line[48];
  const int box_w = 300;
  const int box_h = 110;
  const int bx = (LCD_WIDTH - box_w) / 2;
  const int by = (LCD_HEIGHT - box_h) / 2;

  if (draw_bg) {
    ili9341_set_background(LCD_MENU_COLOR);
    ili9341_fill(bx, by, box_w, box_h);
    ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
    ili9341_drawstring_7x13("RF SURVEY (2-PASS)", bx + 12, by + 8);
    ili9341_set_background(LCD_FG_COLOR);
    ili9341_fill(bx + 3, by + 26, box_w - 6, box_h - 29);
  }

  ili9341_set_foreground(LCD_MENU_TEXT_COLOR);
  ili9341_set_background(LCD_FG_COLOR);

  plot_printf(line, sizeof(line), "Pass %d/2  [%d/%d]   ", pass, step_idx, step_total);
  ili9341_drawstring_7x13(line, bx + 14, by + 34);

  uint32_t mhz = (uint32_t)(f_cur / 1000000ULL);
  plot_printf(line, sizeof(line), "Freq: %u MHz  Zones: %d   ", mhz, zones);
  ili9341_drawstring_7x13(line, bx + 14, by + 54);

  // Progress bar
  int bar_w = box_w - 28;
  int fill_w = (step_total > 0) ? ((int)step_idx * bar_w) / (int)step_total : 0;
  if (fill_w > bar_w) fill_w = bar_w;
  ili9341_set_background(LCD_MENU_COLOR);
  ili9341_fill(bx + 14, by + 76, fill_w, 10);
  ili9341_set_background(LCD_BG_COLOR);
  if (bar_w > fill_w)
    ili9341_fill(bx + 14 + fill_w, by + 76, bar_w - fill_w, 10);

  ili9341_set_background(LCD_FG_COLOR);
  ili9341_drawstring_7x13("Touch / Click to Abort", bx + 14, by + 91);
}

static bool survey_run_avg_segment(freq_t seg_start, freq_t seg_stop, uint16_t points,
                                   uint8_t avg_n, bool from_console)
{
  set_frequencies(seg_start, seg_stop, points);
  for (uint8_t a = 0; a < avg_n; a++) {
    if (ui_survey_abort_requested() || (from_console && operation_requested))
      return false;
    setting.sweep = true;
    sweep(true);
    setting.sweep = false;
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
  }
  float inv_n = 1.0f / (float)avg_n;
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

  // Profile parameters
  uint32_t rbw1_x10, rbw2_x10;
  freq_t seg_span;
  if (rf_survey_cfg.profile == SURVEY_PROF_FAST) {
    rbw1_x10 = 6000; rbw2_x10 = 300; seg_span = 250000000ULL;
  } else if (rf_survey_cfg.profile == SURVEY_PROF_DEEP) {
    rbw1_x10 = 1000; rbw2_x10 = 30;  seg_span = 45000000ULL;
  } else {
    rbw1_x10 = 3000; rbw2_x10 = 100; seg_span = 125000000ULL;
  }
  uint32_t rbw1_hz = rbw1_x10 * 100;
  uint32_t rbw2_hz = rbw2_x10 * 100;

  freq_t f_min = (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL) ? minFreq : get_sweep_frequency(ST_START);
  freq_t f_max = (rf_survey_cfg.range_mode == SURVEY_RANGE_FULL) ? maxFreq : get_sweep_frequency(ST_STOP);
  if (f_max <= f_min) {
    f_min = minFreq;
    f_max = maxFreq;
  }

  // Save current instrument state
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

  setting.average[TRACE_ACTUAL] = AV_OFF;
  setting.stored[TRACE_ACTUAL] = false;
  setting.stored[TRACE_STORED] = true;
  setting.stored[TRACE_TEMP] = true;
  sweep_points = POINTS_COUNT;

  // Open SD file
  char filename[32];
  FRESULT res = f_mount(fs_volume, "", 1);
  if (res != FR_OK) {
    if (from_console) shell_printf("SD mount failed (%d)\r\n", res);
    else drawMessageBox("RF SURVEY", "SD mount failed", 2000);
    goto restore;
  }

  uint32_t tr = rtc_get_tr_bcd();
  uint32_t dr = rtc_get_dr_bcd();
  plot_printf(filename, sizeof(filename), "SR_%06x_%06x.CSV", dr, tr);
  res = f_open(fs_file, filename, FA_CREATE_ALWAYS | FA_READ | FA_WRITE);
  if (res != FR_OK) {
    if (from_console) shell_printf("SD open failed (%d)\r\n", res);
    else drawMessageBox("RF SURVEY", "SD open failed", 2000);
    goto restore;
  }

  bool aborted = false;
  survey_zone_count = 0;

  // Write professional metadata header
  {
    char *buf = (char *)spi_buffer;
    const char *det_name = (rf_survey_cfg.detect_mode == SURVEY_DET_AVG_ONLY) ? "AVG" :
                           (rf_survey_cfg.detect_mode == SURVEY_DET_PEAK_ONLY) ? "PEAK" : "AVG+PEAK";
    const char *lna_str = setting.lna ? "ON" : "OFF";
    int atten_db = setting.auto_attenuation ? -1 : (int)get_attenuation();
    buf += plot_printf(buf, 512,
      "# Instrument: Zeenko ZS-407 (tinySA Ultra+)\r\n"
      "# Mode: Dual-Pass RF Survey\r\n"
      "# File: %s\r\n"
      "# Range_Hz: %U - %U\r\n"
      "# Pass1_RBW_Hz: %u\r\n"
      "# Pass2_RBW_Hz: %u\r\n"
      "# Averaging: %u\r\n"
      "# Threshold_dB: %u\r\n"
      "# DetectMode: %s\r\n"
      "# LNA: %s\r\n"
      "# Atten_dB: %d\r\n"
      "# Unit: dBm\r\n"
      "Freq_Hz,Avg_dBm,Peak_dBm,RBW_Hz,Pass,Zone_ID,NoiseFloor_dBm\r\n",
      filename, f_min, f_max,
      rbw1_hz, rbw2_hz,
      rf_survey_cfg.avg_count, rf_survey_cfg.thresh_db, det_name,
      lna_str, atten_db);
    res = survey_write_buf((char *)spi_buffer, buf - (char *)spi_buffer);
    if (res != FR_OK) { aborted = true; goto close_file; }
  }

  uint16_t total_segs = (uint16_t)(((f_max - f_min) + seg_span - 1) / seg_span);
  if (total_segs == 0) total_segs = 1;

  set_RBW(rbw1_x10);
  if (!from_console)
    survey_draw_progress(1, 0, total_segs, f_min, 0, true);
  else
    shell_printf("Survey started: %s (%u segs)\r\n", filename, total_segs);

  // ---------------- PASS 1: Overview ----------------
  for (uint16_t s = 0; s < total_segs; s++) {
    freq_t seg_start = f_min + (freq_t)s * seg_span;
    freq_t seg_stop = seg_start + seg_span;
    if (seg_stop > f_max || s == total_segs - 1)
      seg_stop = f_max;

    if (!survey_run_avg_segment(seg_start, seg_stop, POINTS_COUNT, rf_survey_cfg.avg_count, from_console)) {
      aborted = true;
      break;
    }

    float noise_floor = survey_estimate_noise_floor(measured[TRACE_TEMP], POINTS_COUNT);
    freq_t step_hz = (seg_stop - seg_start) / (POINTS_COUNT - 1);
    freq_t guard = step_hz * 2;
    if (guard < 100000ULL) guard = 100000ULL;

    // Detect active zones in this segment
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
      bool active = (snr >= (float)rf_survey_cfg.thresh_db);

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

    if (!survey_write_trace_csv(rbw1_hz, 1, 0, noise_floor)) {
      aborted = true;
      break;
    }

    if (!from_console)
      survey_draw_progress(1, s + 1, total_segs, seg_stop, survey_zone_count, false);
  }

  // ---------------- PASS 2: Detailed Zones (with sub-chunking for wide zones) ----------------
  if (!aborted && survey_zone_count > 0) {
    uint8_t p2_avg = (rf_survey_cfg.avg_count > 4) ? 4 : rf_survey_cfg.avg_count;
    // Guarantee bin step <= RBW2 / 2 so narrow signals inside wide zones are never missed
    freq_t max_p2_span = (freq_t)(POINTS_COUNT - 1) * (freq_t)(rbw2_hz / 2);
    if (max_p2_span < 500000ULL) max_p2_span = 500000ULL;

    set_RBW(rbw2_x10);
    if (!from_console)
      survey_draw_progress(2, 0, survey_zone_count, survey_zones[0].start, survey_zone_count, true);
    else
      shell_printf("Pass 2: %u zones\r\n", survey_zone_count);

    for (uint16_t z = 0; z < survey_zone_count; z++) {
      freq_t zs = survey_zones[z].start;
      freq_t ze = survey_zones[z].stop;
      if (ze <= zs) continue;

      freq_t cur = zs;
      while (cur < ze) {
        freq_t sub_end = cur + max_p2_span;
        if (sub_end > ze) sub_end = ze;

        if (!survey_run_avg_segment(cur, sub_end, POINTS_COUNT, p2_avg, from_console)) {
          aborted = true;
          break;
        }

        float noise_floor = survey_estimate_noise_floor(measured[TRACE_TEMP], POINTS_COUNT);
        if (!survey_write_trace_csv(rbw2_hz, 2, z + 1, noise_floor)) {
          aborted = true;
          break;
        }
        cur = sub_end;
      }
      if (aborted) break;

      if (!from_console)
        survey_draw_progress(2, z + 1, survey_zone_count, ze, survey_zone_count, false);
    }
  }

close_file:
  f_close(fs_file);
  if (from_console) {
    shell_printf("Survey %s: %s, zones=%u\r\n",
                 aborted ? "aborted" : "done", filename, survey_zone_count);
  } else {
    char msg[40];
    plot_printf(msg, sizeof(msg), "%s (%u zones)", filename, survey_zone_count);
    drawMessageBox(aborted ? "SURVEY ABORTED" : "SURVEY DONE", msg, 2500);
  }

restore:
#ifdef __BANDS__
  setting.multi_band = old_multi_band;
#endif
  setting.average[TRACE_ACTUAL] = old_avg;
  setting.stored[TRACE_ACTUAL] = old_stored0;
  setting.stored[TRACE_STORED] = old_stored1;
  setting.stored[TRACE_TEMP] = old_stored3;
  sweep_points = old_points;
  set_RBW(old_rbw);
  update_frequencies();
  dirty = true;
  resume_sweep();
}

#endif // TINYSA4
