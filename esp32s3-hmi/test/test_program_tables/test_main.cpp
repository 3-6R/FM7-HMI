#include <Arduino.h>
#include <unity.h>
#include "../../src/fm7_program_tables.h"
#include "../../src/fm7_sim.h"
#include "../../src/fm7_sync_protocol.h"

static Fm7ProgramTables tables;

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

static void test_extra_cycles_round_trip_and_selection() {
  static Fm7ProgramTables baseline;
  fm7CaptureProgramTables(baseline);
  for (int i = 0; i < 6; i++) {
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
  TEST_ASSERT_EQUAL_INT(1, fm7CycleIndexForTypeAt(CY_WASH, 0));
  TEST_ASSERT_EQUAL_INT(8, fm7CycleIndexForTypeAt(CY_WASH, 2));
  TEST_ASSERT_EQUAL_INT(13, fm7CycleIndexForTypeAt(CY_WASH, 7));
  TEST_ASSERT_EQUAL_INT(-1, fm7CycleIndexForTypeAt(CY_WASH, 8));
  TEST_ASSERT_EQUAL_UINT16(15, g_fm7Cycles[13].steps[0].secs);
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
  RUN_TEST(test_sync_transfer_and_rejection);
  RUN_TEST(test_sync_rejects_corruption);
  RUN_TEST(test_deferred_program_save);
  RUN_TEST(test_failed_program_save_can_retry);
  RUN_TEST(test_round_trip);
  RUN_TEST(test_reject_invalid_program_references);
  RUN_TEST(test_reject_invalid_cycles_and_names);
  RUN_TEST(test_extra_cycles_round_trip_and_selection);
  RUN_TEST(test_restore_running_wash);
  RUN_TEST(test_restore_paused_and_alarm);
  RUN_TEST(test_restore_paused_cooldown);
  RUN_TEST(test_reject_invalid_checkpoints);
  UNITY_END();
}

void loop() {}
