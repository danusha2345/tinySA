#ifndef __RF_SURVEY_H__
#define __RF_SURVEY_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __RF_SURVEY__

enum {
  SURVEY_RANGE_FULL = 0,
  SURVEY_RANGE_SPAN = 1,
};

enum {
  SURVEY_PROF_FAST = 0,     // Pass1 RBW 600k, Pass2 3k..30k (wide -> 100k)
  SURVEY_PROF_BALANCED = 1, // Pass1 RBW 300k, Pass2 1k..10k (wide -> 30k)
  SURVEY_PROF_DEEP = 2,     // Pass1 RBW 100k, Pass2 200Hz..3k (wide -> 10k)
  SURVEY_PROF_SENS = 3,     // Max sensitivity: LNA ON, Atten 0dB, RBW down to 200Hz, 4-sigma CFAR
};

enum {
  SURVEY_DET_AVG_PEAK = 0,
  SURVEY_DET_AVG_ONLY = 1,
  SURVEY_DET_PEAK_ONLY = 2,
};

enum {
  SURVEY_AVG_UNIFORM = 0,   // Same avg_count on every Pass 1 segment (uniform noise floor)
  SURVEY_AVG_ADAPTIVE = 1,  // Early-stop empty segments after 2 sweeps (2-3x faster)
};

typedef struct {
  uint8_t range_mode;   // SURVEY_RANGE_FULL or SURVEY_RANGE_SPAN
  uint8_t avg_count;    // 0 (INF), 1, 4, 8, 16, 32, 64
  uint8_t thresh_db;    // 3, 6, 10, 15, 20 dB above local noise floor
  uint8_t profile;      // SURVEY_PROF_FAST / BALANCED / DEEP / SENS
  uint8_t detect_mode;  // SURVEY_DET_AVG_PEAK / AVG_ONLY / PEAK_ONLY
  uint8_t avg_mode;     // SURVEY_AVG_UNIFORM / SURVEY_AVG_ADAPTIVE
  uint8_t spur_removal; // 0 = OFF, 1 = ON (suppress internal spurs during survey)
  uint8_t p2_max_avg;   // 1, 2, 4, 8 (max averaging passes on Pass 2)
  uint8_t p2_max_chunks;// 1, 2, 3, 5 (max sub-chunks per wide zone on Pass 2)
  uint8_t force_lna;    // 0 = AUTO (keep current), 1 = force LNA ON during survey
} rf_survey_cfg_t;

extern rf_survey_cfg_t rf_survey_cfg;
extern volatile bool rf_survey_open_req;

void rf_survey_run(bool from_console);
void rf_survey_ui(void);

#endif // __RF_SURVEY__
#endif // __RF_SURVEY_H__
