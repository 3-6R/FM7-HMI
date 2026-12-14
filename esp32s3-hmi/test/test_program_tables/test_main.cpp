#include <Arduino.h>
#include <unity.h>
#include "../../src/fm7_program_tables.h"
#include "../../src/fm7_sim.h"
#include "../../src/fm7_sync_protocol.h"
#include "../../src/fm7_bluetooth.h"

static Fm7ProgramTables tables;

static void test_bluetooth_peer_labels_use_device_suffix() {
  const uint8_t first[] = {0xfc, 0xdd, 0x5d, 0x75, 0xdc, 0x3c};
  const uint8_t second[] = {0x7c, 0xee, 0x5d, 0x75, 0xdc, 0x3c};
  char label[16];
  fm7BluetoothFormatPeer(label, sizeof(label), 'b', 1, first);
  TEST_ASSERT_EQUAL_STRING("b1-5dddfc", label);
  fm7BluetoothFormatPeer(label, sizeof(label), 'b', 1, second);
  TEST_ASSERT_EQUAL_STRING("b1-5dee7c", label);
}

static void test_sync_transfer_and_rejection() {
  static Fm7SyncReceiver receiver;
  uint8_t packet[kFm7SyncHeaderSize + kFm7SyncChunkSize];
  fm7CaptureProgramTables(tables);
  const uint32_t hash = fm7SyncHash(&tables, sizeof(tables));
  receiver.reset();
  while (!receiver.complete()) {
    size_t size = fm7SyncMakeChunk(tables, hash, receiver.offset(), packet, sizeof(packet));
    TEST_ASSERT_GREATER_THAN(kFm7SyncHeaderSize, size);
    TEST_ASSERT_TRUE(receiver.accept(packet, size));
  }
  TEST_ASSERT_EQUAL_MEMORY(&tables, &receiver.tables(), sizeof(tables));

  receiver.reset();
  size_t size = fm7SyncMakeChunk(tables, hash, 0, packet, sizeof(packet));
  TEST_ASSERT_FALSE(receiver.accept(packet, kFm7SyncHeaderSize));
  fm7SyncPut16(packet, 1);
  TEST_ASSERT_FALSE(receiver.accept(packet, size));
  fm7SyncPut16(packet, 0);
  TEST_ASSERT_TRUE(receiver.accept(packet, size));
  size = fm7SyncMakeChunk(tables, hash + 1, receiver.offset(), packet, sizeof(packet));
  TEST_ASSERT_FALSE(receiver.accept(packet, size));
}

static void test_sync_rejects_corruption() {
  static Fm7SyncReceiver receiver;
  uint8_t packet[kFm7SyncHeaderSize + kFm7SyncChunkSize];
  fm7CaptureProgramTables(tables);
  const uint32_t hash = fm7SyncHash(&tables, sizeof(tables));
  receiver.reset();
  bool accepted = true;
  while (!receiver.complete() && accepted) {
    size_t size = fm7SyncMakeChunk(tables, hash, receiver.offset(), packet, sizeof(packet));
    if (receiver.offset() == 0) packet[kFm7SyncHeaderSize] ^= 1;
    accepted = receiver.accept(packet, size);
  }
  TEST_ASSERT_FALSE(accepted);
}

static int saveAttempts;
static bool saveSucceeds;

static bool fakeSave() {
  saveAttempts++;
  return saveSucceeds;
}

static void test_deferred_program_save() {
  Fm7ProgramSaveState state;
  saveAttempts = 0;
  saveSucceeds = true;
  TEST_ASSERT_TRUE(state.saveIfNeeded(fakeSave));
  TEST_ASSERT_EQUAL_INT(0, saveAttempts);

  state.markDirty();
  state.markDirty();
  TEST_ASSERT_TRUE(state.pending());
  TEST_ASSERT_EQUAL_INT(0, saveAttempts);
  TEST_ASSERT_TRUE(state.saveIfNeeded(fakeSave));
  TEST_ASSERT_EQUAL_INT(1, saveAttempts);
  TEST_ASSERT_FALSE(state.pending());
  TEST_ASSERT_TRUE(state.saveIfNeeded(fakeSave));
  TEST_ASSERT_EQUAL_INT(1, saveAttempts);
}

static void test_failed_program_save_can_retry() {
  Fm7ProgramSaveState state;
  saveAttempts = 0;
  saveSucceeds = false;
  state.markDirty();
  TEST_ASSERT_FALSE(state.saveIfNeeded(fakeSave));
  TEST_ASSERT_TRUE(state.pending());
  TEST_ASSERT_EQUAL_INT(1, saveAttempts);

  saveSucceeds = true;
  TEST_ASSERT_TRUE(state.saveIfNeeded(fakeSave));
  TEST_ASSERT_FALSE(state.pending());
  TEST_ASSERT_EQUAL_INT(2, saveAttempts);
}

static void test_round_trip() {
  fm7CaptureProgramTables(tables);
  TEST_ASSERT_TRUE(fm7ValidProgramTables(tables));
  uint16_t original = g_fm7Cycles[0].steps[0].rpm;
  g_fm7Cycles[0].steps[0].rpm = 999;
  TEST_ASSERT_TRUE(fm7ApplyProgramTables(tables));
  TEST_ASSERT_EQUAL_UINT16(original, g_fm7Cycles[0].steps[0].rpm);
}

static void test_saved_program_tables_override_defaults() {
  static Fm7ProgramTables defaults;
  fm7CaptureProgramTables(defaults);
  tables = defaults;
  strcpy(tables.programs[1].name, "SAVED PROGRAM");
  tables.programs[1].count = 1;
  tables.programs[1].cycles[0] = 3;
  TEST_ASSERT_TRUE(fm7ApplyProgramTables(tables));
  TEST_ASSERT_EQUAL_MEMORY(tables.programs, g_fm7Programs, sizeof(tables.programs));
  TEST_ASSERT_TRUE(fm7ApplyProgramTables(defaults));
}

static void test_reject_invalid_program_references() {
  fm7CaptureProgramTables(tables);
  tables.programs[0].cycles[0] = tables.cycleCount;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));
  uint8_t original = g_fm7Programs[0].cycles[0];
  TEST_ASSERT_FALSE(fm7ApplyProgramTables(tables));
  TEST_ASSERT_EQUAL_UINT8(original, g_fm7Programs[0].cycles[0]);

  fm7CaptureProgramTables(tables);
  tables.programs[0].count = FM7_MAX_CYCLES + 1;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));
}

static void test_reject_invalid_cycles_and_names() {
  fm7CaptureProgramTables(tables);
  tables.cycles[0].step_count = FM7_MAX_STEPS + 1;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));

  fm7CaptureProgramTables(tables);
  tables.cycles[0].steps[0].chem = 5;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));

  fm7CaptureProgramTables(tables);
  memset(tables.programs[0].name, 'X', sizeof(tables.programs[0].name));
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));
}

static void test_legacy_program_migration() {
  static Fm7LegacyProgramTables legacy;
  fm7CaptureLegacyProgramTables(legacy);
  for (uint8_t i = 0; i < legacy.cycleCount; ++i)
    for (uint8_t j = 0; j < legacy.cycles[i].step_count; ++j)
      legacy.cycles[i].steps[j].fill = legacy.cycles[i].steps[j].fill ? 1 : 0;
  legacy.cycles[0].steps[0].fill = 1;
  legacy.cycles[0].steps[0].rpm = 74;
  TEST_ASSERT_TRUE(fm7ConvertLegacyProgramTables(legacy, tables));
  TEST_ASSERT_EQUAL_UINT8(FILL_COLD, tables.cycles[0].steps[0].fill);
  TEST_ASSERT_EQUAL_UINT16(74, tables.cycles[0].steps[0].rpm);
  TEST_ASSERT_EQUAL_UINT16(UINT16_MAX, tables.cycles[0].steps[0].forward_secs);
  TEST_ASSERT_EQUAL_UINT16(0, tables.cycles[0].steps[0].reverse_secs);
  TEST_ASSERT_EQUAL_UINT16(4, tables.cycles[0].steps[0].stop_secs);
  TEST_ASSERT_EQUAL_MEMORY(legacy.programs, tables.programs, sizeof(legacy.programs));
  legacy.cycles[0].steps[0].fill = 2;
  TEST_ASSERT_FALSE(fm7ConvertLegacyProgramTables(legacy, tables));
}

static void test_new_program_fields_and_limits() {
  fm7CaptureProgramTables(tables);
  Fm7StepDef &step = tables.cycles[0].steps[0];
  step.fill = FILL_COLD | FILL_HOT;
  step.secs = 900;
  step.rpm = 100;
  step.forward_secs = 12;
  step.reverse_secs = 7;
  step.stop_secs = 4;
  tables.cycles[6].steps[0].rpm = 1250;
  TEST_ASSERT_TRUE(fm7ValidProgramTables(tables));
  step.fill = 4;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));
  step.fill = FILL_HOT;
  step.stop_secs = 3;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));
  step.stop_secs = 4;
  tables.cycles[6].steps[0].rpm = 1251;
  TEST_ASSERT_FALSE(fm7ValidProgramTables(tables));
}

static void test_default_programs_reference_expected_cycles() {
  const char *first[] = {"PREWASH 1", "WASH 1", "SPIN 1", "RINSE 1", "SPIN 3", "UNROLL 1"};
  const char *second[] = {"PREWASH 2", "WASH 2", "SPIN 1", "RINSE 2", "SPIN 3", "UNROLL 1"};
  for (int p = 0; p < 11; ++p) {
    const Fm7ProgramDef &program = g_fm7Programs[p];
    const int expectedCount = p < 8 ? 6 : 5;
    TEST_ASSERT_EQUAL_INT(expectedCount, program.count);
    for (int i = 0; i < program.count; ++i) {
      TEST_ASSERT_LESS_THAN(g_fm7CycleCount, program.cycles[i]);
      if (p < 2)
        TEST_ASSERT_EQUAL_STRING(p == 0 ? first[i] : second[i],
                                 g_fm7Cycles[program.cycles[i]].name);
    }
    TEST_ASSERT_EQUAL_UINT8(p < 8 ? CY_PREWASH : CY_WASH,
                            g_fm7Cycles[program.cycles[0]].type);
  }
  for (int p = 11; p < kFm7ProgramCount; ++p)
    TEST_ASSERT_EQUAL_UINT8(0, g_fm7Programs[p].count);
}

static void test_fill_outputs_and_agitation() {
  const Fm7CycleDef oldCycle = g_fm7Cycles[0];
  const Fm7ProgramDef oldProgram = g_fm7Programs[0];
  g_fm7Programs[0].count = 1;
  g_fm7Programs[0].cycles[0] = 0;
  g_fm7Cycles[0].type = CY_WASH;
  g_fm7Cycles[0].step_count = 1;
  g_fm7Cycles[0].steps[0] = {FILL_HOT, 0, 0, END_TIME, 0, 900, 100, 2, 3, 4};
  Fm7Sim sim;
  sim.begin();
  sim.command(C_START);
  sim.update(0.1f);
  TEST_ASSERT_BITS_HIGH(O_FILL_HOT | O_MOTOR_FWD, sim.st.outputs);
  TEST_ASSERT_BITS_LOW(O_FILL_COLD | O_MOTOR_REV, sim.st.outputs);
  sim.update(2.0f);
  TEST_ASSERT_BITS_LOW(O_MOTOR_FWD | O_MOTOR_REV, sim.st.outputs);
  sim.update(4.0f);
  TEST_ASSERT_BITS_HIGH(O_MOTOR_REV, sim.st.outputs);
  sim.update(3.0f);
  TEST_ASSERT_BITS_LOW(O_MOTOR_FWD | O_MOTOR_REV, sim.st.outputs);
  sim.update(4.0f);
  TEST_ASSERT_BITS_HIGH(O_MOTOR_FWD, sim.st.outputs);

  g_fm7Cycles[0].steps[0].fill = FILL_COLD | FILL_HOT;
  g_fm7Cycles[0].steps[0].forward_secs = 0;
  Fm7Sim reverseOnly;
  reverseOnly.begin();
  reverseOnly.command(C_START);
  reverseOnly.update(0.1f);
  TEST_ASSERT_BITS_HIGH(O_FILL_COLD | O_FILL_HOT | O_MOTOR_REV, reverseOnly.st.outputs);
  TEST_ASSERT_BITS_LOW(O_MOTOR_FWD, reverseOnly.st.outputs);
  g_fm7Cycles[0].steps[0].reverse_secs = 0;
  Fm7Sim stopped;
  stopped.begin();
  stopped.command(C_START);
  stopped.update(0.1f);
  TEST_ASSERT_BITS_LOW(O_MOTOR_FWD | O_MOTOR_REV, stopped.st.outputs);

  g_fm7Cycles[0].steps[0].forward_secs = 80;
  g_fm7Cycles[0].steps[0].reverse_secs = 20;
  Fm7Sim longPhase;
  longPhase.begin();
  longPhase.command(C_START);
  longPhase.update(45.0f);
  Fm7SimCheckpoint checkpoint = longPhase.checkpoint();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 45.0f, checkpoint.phase);
  Fm7Sim recovered;
  recovered.begin();
  TEST_ASSERT_TRUE(recovered.restoreCheckpoint(checkpoint));
  recovered.update(40.0f);
  TEST_ASSERT_BITS_HIGH(O_MOTOR_REV, recovered.st.outputs);
  g_fm7Cycles[0] = oldCycle;
  g_fm7Programs[0] = oldProgram;
}

static void test_long_step_and_high_speed_recovery() {
  const Fm7CycleDef oldCycle = g_fm7Cycles[0];
  const Fm7ProgramDef oldProgram = g_fm7Programs[0];
  g_fm7Programs[0].count = 1;
  g_fm7Programs[0].cycles[0] = 0;
  g_fm7Cycles[0].type = CY_SPIN;
  g_fm7Cycles[0].step_count = 1;
  g_fm7Cycles[0].steps[0] = {0, 0, 0, END_TIME, 0, 900, 1250};
  Fm7Sim sim;
  sim.begin();
  sim.command(C_START);
  sim.update(15.0f);
  TEST_ASSERT_EQUAL_UINT16(1250, sim.st.rpm_target);
  Fm7SimCheckpoint checkpoint = sim.checkpoint();
  TEST_ASSERT_TRUE(Fm7Controller::validCheckpoint(checkpoint));
  Fm7Sim restored;
  restored.begin();
  TEST_ASSERT_TRUE(restored.restoreCheckpoint(checkpoint));
  restored.update(884.0f);
  TEST_ASSERT_FALSE(restored.view.cooldown);
  TEST_ASSERT_EQUAL_UINT16(1, restored.st.step_secs_left);
  restored.update(1.0f);
  TEST_ASSERT_TRUE(restored.view.cooldown);
  g_fm7Cycles[0] = oldCycle;
  g_fm7Programs[0] = oldProgram;
}

static void test_extra_cycles_round_trip_and_selection() {
  static Fm7ProgramTables baseline;
  fm7CaptureProgramTables(baseline);
  const int initialCount = g_fm7CycleCount;
  int initialWashCount = 0;
  for (int i = 0; i < initialCount; ++i)
    if (g_fm7Cycles[i].type == CY_WASH) ++initialWashCount;
  for (int i = 0; i < 3; i++) {
    Fm7CycleDef &cycle = g_fm7Cycles[g_fm7CycleCount++];
    cycle = {};
    strcpy(cycle.name, "NEW WASH");
    cycle.type = CY_WASH;
    cycle.step_count = 1;
    cycle.steps[0] = {0, 0, 0, END_TIME, 0, (uint16_t)(10 + i), 0};
  }
  fm7CaptureProgramTables(tables);
  TEST_ASSERT_TRUE(fm7ValidProgramTables(tables));
  TEST_ASSERT_TRUE(fm7ApplyProgramTables(baseline));
  TEST_ASSERT_TRUE(fm7ApplyProgramTables(tables));
  TEST_ASSERT_EQUAL_INT(initialCount, fm7CycleIndexForTypeAt(CY_WASH, initialWashCount));
  TEST_ASSERT_EQUAL_INT(initialCount + 2, fm7CycleIndexForTypeAt(CY_WASH, initialWashCount + 2));
  TEST_ASSERT_EQUAL_INT(-1, fm7CycleIndexForTypeAt(CY_WASH, initialWashCount + 3));
  TEST_ASSERT_EQUAL_UINT16(12, g_fm7Cycles[initialCount + 2].steps[0].secs);
  TEST_ASSERT_TRUE(fm7ApplyProgramTables(baseline));
}

static void test_restore_running_wash() {
  Fm7Sim original;
  original.begin();
  original.command(C_START);
  for (int i = 0; i < 50; i++) original.update(0.1f);
  Fm7SimCheckpoint saved = original.checkpoint();
  TEST_ASSERT_TRUE(Fm7Controller::validCheckpoint(saved));

  Fm7Sim restored;
  restored.begin();
  TEST_ASSERT_TRUE(restored.restoreCheckpoint(saved));
  for (int i = 0; i < 100; i++) {
    original.update(0.1f);
    restored.update(0.1f);
  }
  TEST_ASSERT_EQUAL_UINT8(original.st.state, restored.st.state);
  TEST_ASSERT_EQUAL_UINT8(original.st.cycle_idx, restored.st.cycle_idx);
  TEST_ASSERT_EQUAL_UINT8(original.st.step, restored.st.step);
  TEST_ASSERT_EQUAL_UINT16(original.st.step_secs_left, restored.st.step_secs_left);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, original.view.level_actual, restored.view.level_actual);
}

static void test_restore_paused_and_alarm() {
  Fm7Sim original;
  original.begin();
  original.command(C_START);
  original.update(0.1f);
  original.command(C_PAUSE);
  Fm7SimCheckpoint saved = original.checkpoint();
  Fm7Sim restored;
  restored.begin();
  TEST_ASSERT_TRUE(restored.restoreCheckpoint(saved));
  restored.update(1.0f);
  TEST_ASSERT_EQUAL_UINT8(S_PAUSED, restored.st.state);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, saved.level, restored.view.level_actual);
  restored.command(C_START);
  TEST_ASSERT_EQUAL_UINT8(S_RUN, restored.st.state);

  original.injectAlarm(A_DOOR);
  saved = original.checkpoint();
  TEST_ASSERT_TRUE(restored.restoreCheckpoint(saved));
  TEST_ASSERT_EQUAL_UINT8(S_ALARM, restored.st.state);
  TEST_ASSERT_EQUAL_UINT8(A_DOOR, restored.st.alarm);
  restored.command(C_START);
  TEST_ASSERT_EQUAL_UINT8(S_ALARM, restored.st.state);
}

static void test_restore_paused_cooldown() {
  Fm7Sim original;
  original.begin();
  original.command(C_SELECT_PROG, 7);
  original.command(C_START);
  for (int i = 0; i < 10000 && !original.view.cooldown && original.st.state == S_RUN; i++)
    original.update(0.1f);
  TEST_ASSERT_TRUE(original.view.cooldown);
  original.command(C_PAUSE);
  original.update(0);
  Fm7SimCheckpoint saved = original.checkpoint();
  Fm7Sim restored;
  restored.begin();
  TEST_ASSERT_TRUE(restored.restoreCheckpoint(saved));
  TEST_ASSERT_EQUAL_UINT8(S_PAUSED, restored.st.state);
  TEST_ASSERT_TRUE(restored.view.cooldown);
  restored.command(C_START);
  restored.update(0.1f);
  TEST_ASSERT_TRUE(restored.view.cooldown);
}

static void test_reject_invalid_checkpoints() {
  Fm7Sim sim;
  sim.begin();
  sim.command(C_START);
  Fm7SimCheckpoint saved = sim.checkpoint();
  Fm7SimCheckpoint bad = saved;
  bad.program = 0;
  TEST_ASSERT_FALSE(sim.restoreCheckpoint(bad));
  bad = saved;
  bad.step = FM7_MAX_STEPS;
  TEST_ASSERT_FALSE(sim.restoreCheckpoint(bad));
  bad = saved;
  bad.level = NAN;
  TEST_ASSERT_FALSE(sim.restoreCheckpoint(bad));
  TEST_ASSERT_EQUAL_UINT8(S_RUN, sim.st.state);
}

void setup() {
  delay(1000);
  UNITY_BEGIN();
  RUN_TEST(test_bluetooth_peer_labels_use_device_suffix);
  RUN_TEST(test_sync_transfer_and_rejection);
  RUN_TEST(test_sync_rejects_corruption);
  RUN_TEST(test_deferred_program_save);
  RUN_TEST(test_failed_program_save_can_retry);
  RUN_TEST(test_round_trip);
  RUN_TEST(test_saved_program_tables_override_defaults);
  RUN_TEST(test_reject_invalid_program_references);
  RUN_TEST(test_reject_invalid_cycles_and_names);
  RUN_TEST(test_legacy_program_migration);
  RUN_TEST(test_new_program_fields_and_limits);
  RUN_TEST(test_default_programs_reference_expected_cycles);
  RUN_TEST(test_fill_outputs_and_agitation);
  RUN_TEST(test_long_step_and_high_speed_recovery);
  RUN_TEST(test_extra_cycles_round_trip_and_selection);
  RUN_TEST(test_restore_running_wash);
  RUN_TEST(test_restore_paused_and_alarm);
  RUN_TEST(test_restore_paused_cooldown);
  RUN_TEST(test_reject_invalid_checkpoints);
  UNITY_END();
}

void loop() {}
