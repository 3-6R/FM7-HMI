#pragma once

#include "../../common/fm7_model.h"

struct Fm7ProgramTables {
  uint32_t version;
  uint8_t cycleCount;
  Fm7CycleDef cycles[FM7_MAX_CYCLE_LIBRARY];
  Fm7ProgramDef programs[kFm7ProgramCount];
};

static constexpr uint32_t kFm7ProgramTablesVersion = 1;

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
      if (step.fill > 1 || step.drain > 1 || step.chem > 4 ||
          step.end_type > END_LEVEL || step.level_cm > 30 || step.rpm > 1000)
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
