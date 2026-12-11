// ---------------------------------------------------------------------------
// FM7 shared data model -- EL6-style Programs -> Cycles -> Steps.
//
// Compiled identically on the ESP32-S3 HMI and the STM32H563 controller so
// both sides agree on byte layout; step definitions travel over the link raw.
//
//   PROGRAMS = an ordered list of cycles
//   CYCLES   = typed (Prewash / Wash / Rinse / Spin / Unroll) lists of steps,
//              shared by every program that references them (EL6 rule)
//   STEPS    = outputs (fill / drain / chemical) + ONE end-of-step condition
//              (LEVEL or TIME) + drum speed
// ---------------------------------------------------------------------------
#pragma once
#include <stdint.h>
#include "fm7_link.h"

enum Fm7EndType : uint8_t { END_TIME = 0, END_LEVEL = 1 };

// Sent raw over the link (T_CYCLE_STEP) -- keep packed and fixed-size.
struct __attribute__((packed)) Fm7StepDef {
  uint8_t  fill;      // cold water valve
  uint8_t  drain;     // drain valve
  uint8_t  chem;      // chemical signal 0 = none, 1..4
  uint8_t  end_type;  // Fm7EndType
  uint8_t  level_cm;  // END_LEVEL target (cm)
  uint16_t secs;      // END_TIME duration (s)
  uint16_t rpm;       // drum speed: 0 still, <=60 reversing, >60 forward
};
static_assert(sizeof(Fm7StepDef) == 9, "Unexpected step layout");

constexpr uint8_t FM7_MAX_STEPS  = 8;   // steps per cycle
constexpr uint8_t FM7_MAX_CYCLES = 12;  // cycles per program
constexpr uint8_t FM7_MAX_CYCLE_LIBRARY = 24;

struct Fm7CycleDef {
  char     name[16];  // display only, never sent over the link
  uint8_t  type;      // Fm7Cycle
  uint8_t  step_count;
  Fm7StepDef steps[FM7_MAX_STEPS];
};

struct Fm7ProgramDef {
  char    name[16];                // display only
  uint8_t count;                   // cycles used
  uint8_t cycles[FM7_MAX_CYCLES];  // indices into g_fm7Cycles[]
};

// ------------------------------------------------------------- cycle library
// "SPIN 9" is the reserved drain-only cycle, as in EL6.
static Fm7CycleDef g_fm7Cycles[FM7_MAX_CYCLE_LIBRARY] = {
  // 0                                  fill dr ch  end        cm  s  rpm
  {"PREWASH 1",  CY_PREWASH, 3, {{1,0,0, END_LEVEL, 12,  0, 45},
                                 {0,0,1, END_TIME,   0,  8, 45},
                                 {0,0,0, END_TIME,   0, 20, 45}}},
  // 1
  {"WASH 1",     CY_WASH,    3, {{1,0,0, END_LEVEL, 14,  0, 45},
                                 {0,0,2, END_TIME,   0,  8, 45},
                                 {0,0,0, END_TIME,   0, 40, 45}}},
  // 2
  {"WASH 2 HVY", CY_WASH,    4, {{1,0,0, END_LEVEL, 14,  0, 45},
                                 {0,0,2, END_TIME,   0, 10, 45},
                                 {0,0,3, END_TIME,   0, 10, 45},
                                 {0,0,0, END_TIME,   0, 60, 45}}},
  // 3
  {"RINSE 1",    CY_RINSE,   2, {{1,0,0, END_LEVEL, 16,  0, 45},
                                 {0,0,0, END_TIME,   0, 20, 45}}},
  // 4
  {"RINSE 2 SOFT", CY_RINSE, 3, {{1,0,0, END_LEVEL, 16,  0, 45},
                                 {0,0,4, END_TIME,   0,  8, 45},
                                 {0,0,0, END_TIME,   0, 20, 45}}},
  // 5 -- reserved drain cycle (EL6 "Spin 9"): drain, no extract
  {"SPIN 9 DRAIN", CY_SPIN,  2, {{0,1,0, END_LEVEL,  0,  0, 40},
                                 {0,1,0, END_TIME,   0,  6, 40}}},
  // 6
  {"SPIN 2 EXTR", CY_SPIN,   3, {{0,1,0, END_LEVEL,  0,  0, 80},
                                 {0,1,0, END_TIME,   0, 25, 800},
                                 {0,1,0, END_TIME,   0, 10, 0}}},
  // 7
  {"UNROLL 1",   CY_UNROLL,  1, {{0,0,0, END_TIME,   0, 15, 45}}},
};
constexpr uint8_t kFm7CycleCount = FM7_MAX_CYCLE_LIBRARY;
static uint8_t g_fm7CycleCount = 8;

// ----------------------------------------------------------------- programs
static Fm7ProgramDef g_fm7Programs[] = {
  {"NORMAL",       7, {1,5,3,5,3,6,7}},
  {"HEAVY SOIL",   9, {0,5,2,5,3,5,3,6,7}},
  {"DELICATE",     7, {1,5,3,5,4,6,7}},
  {"BULKY ITEMS",  7, {0,5,1,5,3,6,7}},
  {"QUICK WASH",   5, {1,5,3,6,7}},
  {"RINSE + SPIN", 5, {3,5,3,6,7}},
  {"EXTRACT ONLY", 2, {6,7}},
  {"SANITIZE",    11, {0,5,2,5,3,5,3,5,3,6,7}},
  {"PROGRAM 09",    0, {}},
  {"PROGRAM 10",    0, {}},
  {"PROGRAM 11",    0, {}},
  {"PROGRAM 12",    0, {}},
  {"PROGRAM 13",    0, {}},
  {"PROGRAM 14",    0, {}},
  {"PROGRAM 15",    0, {}},
  {"PROGRAM 16",    0, {}},
  {"PROGRAM 17",    0, {}},
  {"PROGRAM 18",    0, {}},
  {"PROGRAM 19",    0, {}},
  {"PROGRAM 20",    0, {}},
  {"PROGRAM 21",    0, {}},
  {"PROGRAM 22",    0, {}},
  {"PROGRAM 23",    0, {}},
  {"PROGRAM 24",    0, {}},
  {"PROGRAM 25",    0, {}},
  {"PROGRAM 26",    0, {}},
  {"PROGRAM 27",    0, {}},
  {"PROGRAM 28",    0, {}},
  {"PROGRAM 29",    0, {}},
  {"PROGRAM 30",    0, {}},
};
constexpr uint8_t kFm7ProgramCount = sizeof(g_fm7Programs) / sizeof(g_fm7Programs[0]);

static const char *kChemNames[5] = {"NONE", "CHEM 1", "CHEM 2", "CHEM 3", "CHEM 4"};

// Estimated seconds for a step (level steps estimated for time-remaining).
static inline int fm7StepEstSecs(const Fm7StepDef &s) {
  return (s.end_type == END_TIME) ? s.secs : 8;
}

// Human-readable step name derived from what the step does.
static inline const char *fm7StepName(const Fm7StepDef &s) {
  if (s.fill) return "FILLING";
  if (s.chem >= 1 && s.chem <= 4) return kChemNames[s.chem];
  if (s.drain && s.rpm > 100) return "EXTRACT";
  if (s.drain) return "DRAINING";
  if (s.rpm > 0) return "AGITATE";
  return "HOLD";
}
