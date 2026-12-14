#pragma once

#include "../../common/fm7_model.h"

struct Fm7ProgramTables {
  uint32_t version;
  uint8_t cycleCount;
  Fm7CycleDef cycles[FM7_MAX_CYCLE_LIBRARY];
  Fm7ProgramDef programs[kFm7ProgramCount];
};

static constexpr uint32_t kFm7ProgramTablesVersion = 2;

struct __attribute__((packed)) Fm7LegacyStepDef {
  uint8_t fill, drain, chem, end_type, level_cm;
  uint16_t secs, rpm;
};

struct Fm7LegacyCycleDef {
  char name[16];
  uint8_t type, step_count;
  Fm7LegacyStepDef steps[FM7_MAX_STEPS];
};

struct Fm7LegacyProgramTables {
  uint32_t version;
  uint8_t cycleCount;
  Fm7LegacyCycleDef cycles[FM7_MAX_CYCLE_LIBRARY];
  Fm7ProgramDef programs[kFm7ProgramCount];
};

static_assert(sizeof(Fm7LegacyStepDef) == 9, "Unexpected legacy step layout");
static_assert(sizeof(Fm7LegacyProgramTables) == 3036, "Unexpected legacy table layout");

class Fm7ProgramSaveState {
 public:
  void markDirty() { dirty_ = true; }
  bool pending() const { return dirty_; }
  bool saveIfNeeded(bool (*save)()) {
    if (!dirty_) return true;
    if (!save()) return false;
    dirty_ = false;
    return true;
  }

 private:
  bool dirty_ = false;
};

static inline int fm7CycleIndexForTypeAt(uint8_t type, int position) {
  if (position < 0) return -1;
  for (uint8_t idx = 0; idx < g_fm7CycleCount; idx++) {
    if (g_fm7Cycles[idx].type == type && position-- == 0) return idx;
  }
  return -1;
}

static inline bool fm7ValidName(const char (&name)[16]) {
  for (char c : name) {
    if (c == 0) return true;
    if (c < ' ' || c > '~') return false;
  }
  return false;
}

static inline bool fm7ValidProgramTables(const Fm7ProgramTables &tables) {
  if (tables.version != kFm7ProgramTablesVersion ||
      tables.cycleCount > FM7_MAX_CYCLE_LIBRARY) return false;
  for (uint8_t i = 0; i < tables.cycleCount; i++) {
    const Fm7CycleDef &cycle = tables.cycles[i];
    if (!fm7ValidName(cycle.name) || cycle.type < CY_PREWASH ||
        cycle.type > CY_UNROLL || cycle.step_count == 0 ||
        cycle.step_count > FM7_MAX_STEPS) return false;
    for (uint8_t j = 0; j < cycle.step_count; j++) {
      const Fm7StepDef &step = cycle.steps[j];
      if (step.fill > (FILL_COLD | FILL_HOT) || step.drain > 1 || step.chem > 4 ||
          step.end_type > END_LEVEL || step.level_cm > 30 || step.rpm > FM7_MAX_SPIN_RPM ||
          step.stop_secs < FM7_MIN_STOP_SECS)
        return false;
    }
  }
  for (const Fm7ProgramDef &program : tables.programs) {
    if (!fm7ValidName(program.name) || program.count > FM7_MAX_CYCLES) return false;
    for (uint8_t i = 0; i < program.count; i++)
      if (program.cycles[i] >= tables.cycleCount) return false;
  }
  return true;
}

static inline bool fm7ConvertLegacyProgramTables(const Fm7LegacyProgramTables &old,
                                                  Fm7ProgramTables &tables) {
  if (old.version != 1 || old.cycleCount > FM7_MAX_CYCLE_LIBRARY) return false;
  tables = {};
  tables.version = kFm7ProgramTablesVersion;
  tables.cycleCount = old.cycleCount;
  memcpy(tables.programs, old.programs, sizeof(tables.programs));
  for (uint8_t i = 0; i < FM7_MAX_CYCLE_LIBRARY; ++i) {
    const Fm7LegacyCycleDef &source = old.cycles[i];
    Fm7CycleDef &target = tables.cycles[i];
    memcpy(target.name, source.name, sizeof(target.name));
    target.type = source.type;
    target.step_count = source.step_count;
    for (uint8_t j = 0; j < FM7_MAX_STEPS; ++j) {
      const Fm7LegacyStepDef &s = source.steps[j];
      Fm7StepDef &t = target.steps[j];
      if (i < old.cycleCount && j < source.step_count && (s.fill > 1 || s.rpm > 1000))
        return false;
      t.fill = s.fill;
      t.drain = s.drain;
      t.chem = s.chem;
      t.end_type = s.end_type;
      t.level_cm = s.level_cm;
      t.secs = s.secs;
      t.rpm = s.rpm;
      if (i < old.cycleCount && j < source.step_count &&
          source.type != CY_SPIN && s.rpm > 60) {
        t.forward_secs = UINT16_MAX;
        t.reverse_secs = 0;
      }
    }
  }
  return fm7ValidProgramTables(tables);
}

static inline void fm7CaptureLegacyProgramTables(Fm7LegacyProgramTables &old) {
  memset(&old, 0, sizeof(old));
  old.version = 1;
  old.cycleCount = g_fm7CycleCount;
  memcpy(old.programs, g_fm7Programs, sizeof(old.programs));
  for (uint8_t i = 0; i < FM7_MAX_CYCLE_LIBRARY; ++i) {
    const Fm7CycleDef &source = g_fm7Cycles[i];
    Fm7LegacyCycleDef &target = old.cycles[i];
    memcpy(target.name, source.name, sizeof(target.name));
    target.type = source.type;
    target.step_count = source.step_count;
    for (uint8_t j = 0; j < FM7_MAX_STEPS; ++j) {
      const Fm7StepDef &s = source.steps[j];
      Fm7LegacyStepDef &t = target.steps[j];
      t.fill = s.fill;
      t.drain = s.drain;
      t.chem = s.chem;
      t.end_type = s.end_type;
      t.level_cm = s.level_cm;
      t.secs = s.secs;
      t.rpm = s.rpm;
    }
  }
}

static inline void fm7CaptureProgramTables(Fm7ProgramTables &tables) {
  memset(&tables, 0, sizeof(tables));
  tables.version = kFm7ProgramTablesVersion;
  tables.cycleCount = g_fm7CycleCount;
  memcpy(tables.cycles, g_fm7Cycles, sizeof(tables.cycles));
  memcpy(tables.programs, g_fm7Programs, sizeof(tables.programs));
}

static inline bool fm7ApplyProgramTables(const Fm7ProgramTables &tables) {
  if (!fm7ValidProgramTables(tables)) return false;
  g_fm7CycleCount = tables.cycleCount;
  memcpy(g_fm7Cycles, tables.cycles, sizeof(tables.cycles));
  memcpy(g_fm7Programs, tables.programs, sizeof(tables.programs));
  return true;
}
