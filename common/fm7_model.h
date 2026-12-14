// ---------------------------------------------------------------------------
// FM7 shared data model -- EL6-style Programs -> Cycles -> Steps.
//
// Compiled identically on the ESP32-S3 HMI and the STM32H563 controller so
// both sides agree on byte layout; step definitions travel over the link raw.
//
//   PROGRAMS = an ordered list of cycles
//   CYCLES   = typed (Prewash / Wash / Rinse / Spin / Unroll) lists of steps,
//              shared by every program that references them (EL6 rule)
//   STEPS    = outputs + ONE end-of-step condition (LEVEL or TIME) + motor timing
// ---------------------------------------------------------------------------
#pragma once
#include <stdint.h>
#include "fm7_link.h"

enum Fm7EndType : uint8_t { END_TIME = 0, END_LEVEL = 1 };
enum Fm7Fill : uint8_t { FILL_COLD = 1, FILL_HOT = 2 };
constexpr uint16_t FM7_MAX_STEP_SECS = 900;
constexpr uint16_t FM7_MAX_SPIN_RPM = 1250;
constexpr uint16_t FM7_MAX_AGITATION_RPM = 100;
constexpr uint16_t FM7_MIN_STOP_SECS = 4;

// Sent raw over the link (T_CYCLE_STEP) -- keep packed and fixed-size.
struct __attribute__((packed)) Fm7StepDef {
  uint8_t  fill;      // Fm7Fill flags
  uint8_t  drain;     // drain valve
  uint8_t  chem;      // chemical signal 0 = none, 1..4
  uint8_t  end_type;  // Fm7EndType
  uint8_t  level_cm;  // END_LEVEL target (cm)
  uint16_t secs;      // END_TIME duration (s)
  uint16_t rpm;
  uint16_t forward_secs;
  uint16_t reverse_secs;
  uint16_t stop_secs;

  constexpr Fm7StepDef(uint8_t fill_ = 0, uint8_t drain_ = 0, uint8_t chem_ = 0,
                       uint8_t end_type_ = 0, uint8_t level_cm_ = 0, uint16_t secs_ = 0,
                       uint16_t rpm_ = 0, uint16_t forward_ = 14, uint16_t reverse_ = 14,
                       uint16_t stop_ = 4)
      : fill(fill_), drain(drain_), chem(chem_), end_type(end_type_), level_cm(level_cm_),
        secs(secs_), rpm(rpm_), forward_secs(forward_), reverse_secs(reverse_), stop_secs(stop_) {}
};
static_assert(sizeof(Fm7StepDef) == 15, "Unexpected step layout");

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
static Fm7CycleDef g_fm7Cycles[FM7_MAX_CYCLE_LIBRARY] = {
  {"RINSE 1", CY_RINSE, 3, {{1,0,0,END_LEVEL,16, 0,45,14,14,4},
                             {0,0,4,END_TIME,  0, 8,45,14,14,4},
                             {0,0,0,END_TIME,  0,20,45,14,14,4}}},
  {"UNROLL 1", CY_UNROLL, 1, {{0,0,0,END_TIME,0,15,45,14,14,4}}},
  {"PREWASH 1", CY_PREWASH, 4, {{1,0,0,END_LEVEL,30, 10,40,16,16,4},
                                 {0,0,1,END_TIME, 30, 60,40,16,16,4},
                                 {1,0,0,END_LEVEL,30, 60,40,16,16,4},
                                 {0,0,0,END_TIME, 30,240,40,16,16,4}}},
  {"WASH 1", CY_WASH, 4, {{1,0,0,END_LEVEL,30, 10,40,16,16,4},
                           {0,0,1,END_TIME, 30, 60,40,16,16,4},
                           {1,0,0,END_LEVEL,30, 60,40,16,16,4},
                           {0,0,0,END_TIME, 30,240,40,16,16,4}}},
  {"WASH 2", CY_WASH, 4, {{3,0,0,END_LEVEL,30, 10,40,16,16,4},
                           {0,0,1,END_TIME, 30, 60,40,16,16,4},
                           {3,0,0,END_LEVEL,30, 60,40,16,16,4},
                           {0,0,0,END_TIME, 30,240,40,16,16,4}}},
  {"RINSE 2", CY_RINSE, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"SPIN 1", CY_SPIN, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"SPIN 2", CY_SPIN, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"PREWASH 2", CY_PREWASH, 4, {{3,0,0,END_LEVEL,30, 10,40,16,16,4},
                                 {0,0,1,END_TIME, 30, 60,40,16,16,4},
                                 {3,0,0,END_LEVEL,30, 60,40,16,16,4},
                                 {0,0,0,END_TIME, 30,240,40,16,16,4}}},
  {"PREWASH 3", CY_PREWASH, 4, {{2,0,0,END_LEVEL,30, 10,40,16,16,4},
                                 {0,0,1,END_TIME, 30, 60,40,16,16,4},
                                 {2,0,0,END_LEVEL,30, 60,40,16,16,4},
                                 {0,0,0,END_TIME, 30,240,40,16,16,4}}},
  {"PREWASH 4", CY_PREWASH, 4, {{1,0,0,END_LEVEL,30, 10,35,4,4,16},
                                 {0,0,1,END_TIME, 30, 30,35,4,4,16},
                                 {1,0,0,END_LEVEL,30, 30,35,4,4,16},
                                 {0,0,0,END_TIME, 30,240,35,4,4,16}}},
  {"WASH 3", CY_WASH, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"WASH 4", CY_WASH, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"RINSE 3", CY_RINSE, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"RINSE 4", CY_RINSE, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"SPIN 3", CY_SPIN, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"PREWASH 5", CY_PREWASH, 4, {{3,0,0,END_LEVEL,30, 10,35,4,4,16},
                                 {0,0,1,END_TIME, 30, 60,35,4,4,16},
                                 {3,0,0,END_LEVEL,30, 60,35,4,4,16},
                                 {0,0,0,END_TIME, 30,240,35,4,4,16}}},
  {"WASH 5", CY_WASH, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
  {"RINSE 5", CY_RINSE, 1, {{0,0,0,END_TIME,0,10,0,14,14,4}}},
};
constexpr uint8_t kFm7CycleCount = FM7_MAX_CYCLE_LIBRARY;
static uint8_t g_fm7CycleCount = 19;

// ----------------------------------------------------------------- programs
static Fm7ProgramDef g_fm7Programs[] = {
  {"PROGRAM 01",    6, {2,3,6,0,15,1}},
  {"PROGRAM 02",    6, {8,4,6,5,15,1}},
  {"PROGRAM 03",    6, {9,11,6,13,15,1}},
  {"PROGRAM 04",    6, {10,12,6,14,15,1}},
  {"PROGRAM 05",    6, {16,17,6,18,15,1}},
  {"PROGRAM 06",    6, {2,4,6,5,15,1}},
  {"PROGRAM 07",    6, {8,11,6,13,15,1}},
  {"PROGRAM 08",    6, {9,12,6,14,15,1}},
  {"PROGRAM 09",    5, {3,6,0,15,1}},
  {"PROGRAM 10",    5, {4,6,5,15,1}},
  {"PROGRAM 11",    5, {11,6,13,15,1}},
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
