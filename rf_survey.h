#ifndef __RF_SURVEY_H__
#define __RF_SURVEY_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef TINYSA4

enum {
  SURVEY_RANGE_FULL = 0,
  SURVEY_RANGE_SPAN = 1,
};

enum {
  SURVEY_PROF_FAST = 0,     // Pass1 RBW 600k, Pass2 RBW 30k
  SURVEY_PROF_BALANCED = 1, // Pass1 RBW 300k, Pass2 RBW 10k
  SURVEY_PROF_DEEP = 2,     // Pass1 RBW 100k, Pass2 RBW 3k
};

enum {
  SURVEY_DET_AVG_PEAK = 0,
  SURVEY_DET_AVG_ONLY = 1,
  SURVEY_DET_PEAK_ONLY = 2,
};

typedef struct {
  uint8_t range_mode;   // SURVEY_RANGE_FULL or SURVEY_RANGE_SPAN
  uint8_t avg_count;    // 1, 4, 8, 16
  uint8_t thresh_db;    // 6, 10, 15, 20 dB above local noise floor
  uint8_t profile;      // SURVEY_PROF_FAST / BALANCED / DEEP
  uint8_t detect_mode;  // SURVEY_DET_AVG_PEAK / AVG_ONLY / PEAK_ONLY
} rf_survey_cfg_t;

extern rf_survey_cfg_t rf_survey_cfg;

void rf_survey_run(bool from_console);

#endif // TINYSA4
#endif // __RF_SURVEY_H__
