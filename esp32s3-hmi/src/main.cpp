// ---------------------------------------------------------------------------
// FM7 HMI -- ESP32-S3 800x480 RGB touch panel
//
// Frame-based UI with slide transitions:
//   IDLE -> RUN -> DONE            (machine states)
//   IDLE -> MENU -> PROGRAM SETUP  (EL6-style: program -> cycles -> steps)
//                -> SETTINGS
//
// Programming follows the EL6 Win 2 model: a program is an ordered list of
// cycles; each cycle is a shared, typed list of steps; each step has outputs
// (fill / drain / chemical), one end-of-step condition (level or time) and a
// drum speed. Editing a cycle affects every program that uses it (EL6 rule).
//
// Runs standalone from the onboard simulator. The STM32 link is retained
// for future integration but is disabled while the UI is being developed.
// ---------------------------------------------------------------------------
#include <Arduino.h>
#include <nvs_flash.h>
#include <nvs.h>
#include "board_pins.h"
#include "fm7_sim.h"
#include "fm7_link_client.h"
#include "fm7_program_tables.h"
#include "fm7_bluetooth.h"
#include "bc_logo.h"

static LGFX gfx;
static lgfx::LGFX_Sprite canvas(&gfx);
static bool useCanvas = true;

static Fm7Sim sim;
static Fm7LinkClient g_link;
static constexpr bool kControllerLinkEnabled = false;
static bool linkUp = false;
static Fm7SimView linkView;      // view synthesized from remote status

// Active machine source: remote controller when the link is up, else sim.
static const Fm7Status  &ST() { return linkUp ? g_link.st : sim.st; }
static const Fm7SimView &VW() { return linkUp ? linkView : sim.view; }
static const Fm7ProgramDef &curProgram() {
  return g_fm7Programs[(ST().program - 1) % kFm7ProgramCount];
}
static bool doorLocked() { return ST().flags & FLG_DOOR_LOCKED; }
static void machineCmd(uint8_t c, uint8_t a = 0) {
  if (linkUp) g_link.sendCmd(c, a);
  else sim.command(c, a);
}

#define FW_VERSION "v0.6"

// ------------------------------------------------------------------ palette
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

static const uint16_t COL_BG       = RGB565(14, 18, 28);
static const uint16_t COL_HEADER   = RGB565(10, 13, 21);
static const uint16_t COL_PANEL    = RGB565(24, 30, 44);
static const uint16_t COL_PANEL_HI = RGB565(33, 41, 60);
static const uint16_t COL_EDGE     = RGB565(52, 63, 88);
static const uint16_t COL_TEXT     = RGB565(232, 238, 248);
static const uint16_t COL_DIM      = RGB565(120, 132, 156);
static const uint16_t COL_ACCENT   = RGB565(64, 156, 255);
static const uint16_t COL_LOGO     = RGB565(56, 130, 246);
static const uint16_t COL_GOOD     = RGB565(62, 200, 120);
static const uint16_t COL_WARN     = RGB565(255, 176, 48);
static const uint16_t COL_BAD      = RGB565(238, 70, 70);
static const uint16_t COL_START    = RGB565(36, 160, 92);

// ----------------------------------------------------------------- geometry
struct Rect { int x, y, w, h; bool contains(int px, int py) const {
  return px >= x && px < x + w && py >= y && py < y + h; } };

static const int SCR_W = 800, SCR_H = 480, HDR_H = 64;

// header
static const Rect R_SIMCHIP = {668, 14, 116, 36};

// idle frame
static const Rect R_I_CARD  = {16, 80, 512, 200};
static const Rect R_I_PREV  = {16, 292, 120, 64};
static const Rect R_I_NEXT  = {408, 292, 120, 64};
static const Rect R_I_START = {560, 80, 224, 276};
static const Rect R_I_INFO  = {16, 372, 512, 88};
static const Rect R_I_MENU  = {560, 372, 224, 88};

// run frame
static const Rect R_R_PILL  = {16, 76, 244, 52};
static const Rect R_R_TILE0 = {16, 140, 250, 120};
static const Rect R_R_TILE1 = {282, 140, 250, 120};
static const Rect R_R_TILE2 = {548, 140, 236, 120};
static const Rect R_R_BAR   = {16, 274, 768, 24};
static const Rect R_R_PAUSE = {16, 408, 184, 56};
static const Rect R_R_STOP  = {208, 408, 184, 56};
static const Rect R_R_ADV   = {400, 408, 184, 56};
static const Rect R_R_TIME  = {600, 408, 184, 56};

// done frame
static const Rect R_D_FINISH = {280, 384, 240, 64};

// shared top bar (menu-style frames)
static const Rect R_T_BACK  = {16, 76, 110, 54};

// menu frame
static const Rect R_M_PROG = {16, 150, 376, 112};
static const Rect R_M_CYC  = {408, 150, 376, 112};
static const Rect R_M_SET  = {16, 278, 376, 112};
static const Rect R_M_BT   = {408, 278, 376, 112};

// program setup frame
static const Rect R_P_PREV = {140, 76, 56, 54};
static const Rect R_P_NEXT = {728, 76, 56, 54};
static const Rect R_P_SCRUP = {696, 140, 88, 130};
static const Rect R_P_SCRDN = {696, 278, 88, 130};
static Rect progRow(int r) { return {16, 140 + r * 54, 668, 50}; }
static Rect progBtn(int i) { return {16 + i * 155, 414, 148, 56}; }
static const int PROG_VIS_ROWS = 5;

// cycle / step editor frame
static const Rect R_C_SPREV = {520, 76, 56, 54};
static const Rect R_C_SNEXT = {728, 76, 56, 54};
static Rect cycRow(int i) { return {248, 170 + i * 40, 536, 36}; }
static Rect cycStepRow(int i) { return {24, 178 + i * 28, 204, 24}; }
static const Rect R_C_SADD = {16, 430, 180, 44};
static const Rect R_C_SDEL = {204, 430, 180, 44};
static const Rect R_C_PARAM_PAGE = {400, 430, 200, 44};

// settings frame
static Rect setRow(int i) { return {16, 150 + i * 62, 768, 54}; }

static Rect rowMinus(const Rect &r) { return {r.x + r.w - 172, r.y + 4, 80, r.h - 8}; }
static Rect rowPlus (const Rect &r) { return {r.x + r.w - 86,  r.y + 4, 80, r.h - 8}; }

// ------------------------------------------------------------------- frames
enum Frame : int8_t {
  F_IDLE = 0, F_RUN = 1, F_DONE = 2,
  F_MENU = 3, F_PROG = 4, F_SETTINGS = 5, F_CYCLE = 6, F_CYCLES = 7,
  F_DIAGNOSTICS = 8, F_BLUETOOTH = 9
};

static int8_t curFrame = F_IDLE, prevFrame = F_IDLE;
static float  trans = 1.0f;        // 0..1, 1 = settled
static int8_t transDir = -1;
static int8_t menuTarget = -1;     // overrides F_IDLE while machine is idle

// ---------------------------------------------------------------- touch ids
enum : int {
  ID_START = 0, ID_PAUSE, ID_STOP, ID_ADVANCE, ID_PREV, ID_NEXT, ID_SIM, ID_FINISH,
  ID_MENU = 8, ID_BACK = 9, ID_M_PROG = 10, ID_M_SET = 11, ID_M_CYC = 18,
  ID_P_PREV = 12, ID_P_NEXT = 13,
  ID_SET_BASE = 24,                       // 24..29 settings rows (-,+ pairs)
  ID_ROW_BASE = 30,                       // 30..34 cycle list rows
  ID_SCROLL_UP = 35, ID_SCROLL_DN = 36,
  ID_CYC_PREV = 37, ID_CYC_NEXT = 38, ID_CYC_ADD = 39, ID_CYC_DEL = 40, ID_CYC_EDIT = 41,
  ID_STEP_PREV = 42, ID_STEP_NEXT = 43,
  ID_SP_BASE = 44,                        // 44..55 step param rows (-,+ pairs)
  ID_STEP_ADD = 56, ID_STEP_DEL = 57,
  ID_P_RENAME = 58, ID_C_RENAME = 59,
  ID_NAME_BACKSPACE = 60, ID_NAME_CANCEL = 61, ID_NAME_SAVE = 62,
  ID_KB_BASE = 63,
  ID_STEP_TAB_BASE = 103,
  ID_LIB_ROW_BASE = 112,
  ID_LIB_TYPE_BASE = 140,
  ID_DIAGNOSTICS = 145, ID_DIAG_OUTPUT_BASE = 146,
  ID_M_BT = 158, ID_BT_ROLE_BASE = 159, ID_BT_GROUP_BASE = 161,
  ID_RECOVER = 163, ID_DISCARD = 164,
  ID_LIB_UP = 165, ID_LIB_DN = 166,
  ID_LIB_ADD = 167, ID_LIB_DEL = 168, ID_LIB_EDIT = 169,
  ID_BT_PIN = 170, ID_BT_PEER_PREV = 171, ID_BT_PEER_NEXT = 172,
  ID_BT_FORGET = 173, ID_STEP_PARAM_PAGE = 174, ID_COUNT = 175
};
static float btnLit[ID_COUNT] = {};
static_assert(ID_LIB_ROW_BASE + FM7_MAX_CYCLE_LIBRARY <= ID_LIB_TYPE_BASE,
              "Cycle rows overlap other touch IDs");
static_assert(ID_LIB_UP > ID_DISCARD && ID_LIB_EDIT < ID_COUNT,
              "Cycle controls overlap other touch IDs");

// ----------------------------------------------------------------- settings
static bool useFahrenheit = true;
static bool keyBeep = false;            // placeholder, no buzzer fitted
static int  brightnessPct = 100;
// 0..5 are B0..B5; 6..10 are A1..A5.
static uint8_t bluetoothMode = 0;
static bool bluetoothStorageError = false;
static bool bluetoothLoadError = false;
static bool bluetoothReady = false;
static int bluetoothPeerPage = 0;
static bool bluetoothPinError = false;
static bool programStorageError = false;
static bool programLoadError = false;
static bool legacyCyclesUnavailable = false;
static bool legacyTablesLoaded = false;
static uint32_t legacyTablesHash = 0;
static Fm7ProgramTables programTablesBuffer;
static Fm7ProgramSaveState programSave;
struct StoredSimCheckpoint {
  uint32_t version;
  uint32_t tablesHash;
  Fm7SimCheckpoint sim;
  uint32_t checksum;
};
static StoredSimCheckpoint recoveryCheckpoint{};
static Fm7SimCheckpoint lastCheckpoint{};
static bool checkpointPresent = false;
static bool recoveryPending = false;
static bool recoveryValid = false;
static bool checkpointStorageError = false;
static uint32_t lastCheckpointMs = 0;
static uint32_t lastCheckpointAttemptMs = 0;
static const Rect R_RECOVER = {408, 338, 300, 70};
static const Rect R_DISCARD = {92, 338, 300, 70};
static const char *const kDiagnosticOutputs[] = {
  "COLD FILL", "HOT FILL", "DRAIN", "DOOR LOCK",
  "CHEM 1", "CHEM 2", "CHEM 3", "CHEM 4",
  "MOTOR FWD", "MOTOR REV", "HEAT", "BUZZER"
};
static const char *const kDiagnosticInputs[] = {
  "DOOR CLOSED", "DOOR LOCKED", "VIBRATION",
  "E-STOP", "SERVICE KEY", "ROTATION"
};

static Rect diagnosticOutputRect(int i) {
  return {16 + (i % 3) * 258, 164 + (i / 3) * 42, 252, 36};
}

static Rect diagnosticInputRect(int i) {
  return {16 + (i % 3) * 258, 370 + (i / 3) * 42, 252, 36};
}

// ----------------------------------------------------- program editor state
static uint8_t editProg = 0;            // 0-based program being edited
static int     progSel = 0;             // selected row in its cycle list
static int     progScroll = 0;
static uint8_t editCycleIdx = 0;        // library cycle open in step editor
static int     editStep = 0;
static uint8_t cycleParamPage = 0;
static int     cycleLibSel = 0;
static int     cycleLibScroll = 0;
static int8_t  cycleEditorReturn = F_PROG;
static uint8_t cycleLibType = CY_PREWASH;
static bool    displayDirty = true;

enum NameTarget : int8_t { NAME_NONE = -1, NAME_PROGRAM = 0, NAME_CYCLE = 1, NAME_BT_PIN = 2 };
static NameTarget nameTarget = NAME_NONE;
static char nameBuffer[16] = {};

// ------------------------------------------------------------------- lookup
static const char *kStateNames[] = {"READY", "RUNNING", "PAUSED", "COMPLETE", "ALARM"};
static const char *kAlarmNames[] = {"", "LEVEL SENSOR", "OVER TEMP", "TEMP WATCHDOG",
                                    "FILL WATCHDOG", "VFD FAULT", "DOOR FAULT",
                                    "DRAIN FAULT", "SERVICE DUE"};

// ----------------------------------------------------------------- smoothing
struct SmoothVal {
  float v = 0; bool init = false;
  float to(float target, float dt, float speed = 9.0f) {
    if (!init) { v = target; init = true; }
    float k = dt * speed; if (k > 1) k = 1;
    v += (target - v) * k;
    return v;
  }
};
static SmoothVal smRpm, smTemp, smLevel, smProgress;

static float easeSmooth(float t) { return t * t * (3 - 2 * t); }

// ------------------------------------------------------------- text helpers
static String fmtTime(int secs) {
  if (secs < 0) secs = 0;
  char b[8]; snprintf(b, sizeof(b), "%d:%02d", secs / 60, secs % 60);
  return String(b);
}

static const char *kCycleTypeNames[] = {"PREWASH", "WASH", "RINSE", "SPIN", "UNROLL"};

static uint8_t cycleTypeCount(uint8_t type) {
  uint8_t count = 0;
  for (uint8_t i = 0; i < g_fm7CycleCount; i++)
    if (g_fm7Cycles[i].type == type) count++;
  return count;
}

static String cycleDisplayName(uint8_t idx) {
  if (idx >= g_fm7CycleCount) return "CYCLE";
  uint8_t type = g_fm7Cycles[idx].type;
  uint8_t number = 1;
  for (uint8_t i = 0; i < idx; i++)
    if (g_fm7Cycles[i].type == type) number++;
  const char *prefix = type == CY_PREWASH ? "PREWASH"
                     : type == CY_WASH ? "WASH"
                     : type == CY_RINSE ? "RINSE"
                     : type == CY_SPIN ? "SPIN"
                     : type == CY_UNROLL ? "UNROLL"
                     : "CYCLE";
  char name[16];
  snprintf(name, sizeof(name), "%s %u", prefix, number);
  return String(name);
}

static void refreshCycleNames() {
  for (uint8_t i = 0; i < g_fm7CycleCount; i++) {
    Fm7CycleDef &c = g_fm7Cycles[i];
    uint8_t number = 1;
    for (uint8_t j = 0; j < i; j++)
      if (g_fm7Cycles[j].type == c.type) number++;
    const char *prefix = c.type == CY_PREWASH ? "PREWASH"
                       : c.type == CY_WASH ? "WASH"
                       : c.type == CY_RINSE ? "RINSE"
                       : c.type == CY_SPIN ? "SPIN"
                       : c.type == CY_UNROLL ? "UNROLL"
                       : "CYCLE";
    snprintf(c.name, sizeof(c.name), "%s %u", prefix, number);
  }
}

static uint8_t nextCycleIndex(uint8_t current, int direction) {
  if (g_fm7CycleCount == 0) return 0;
  int idx = current;
  for (uint8_t attempt = 0; attempt < g_fm7CycleCount; attempt++) {
    idx = (idx + direction + g_fm7CycleCount) % g_fm7CycleCount;
    if (idx >= 0 && idx < g_fm7CycleCount) return idx;
  }
  return 0;
}

static void loadNames() {
  esp_err_t err = nvs_flash_init();
  if (err != ESP_OK) {
    Serial.printf("NVS initialization failed: %s\n", esp_err_to_name(err));
    return;
  }
  nvs_handle_t nvs;
  if (nvs_open("fm7-hmi", NVS_READONLY, &nvs) != ESP_OK) return;
  uint8_t cycleCount = 8;
  if (nvs_get_u8(nvs, "ccount", &cycleCount) == ESP_OK) {
    legacyCyclesUnavailable = true;
    Serial.println("Legacy cycle definitions were not stored; using default cycles");
  }
  for (uint8_t i = 0; i < kFm7ProgramCount; i++) {
    char key[12];
    snprintf(key, sizeof(key), "pname%02u", i);
    char stored[16] = {};
    size_t len = sizeof(stored);
    if (nvs_get_str(nvs, key, stored, &len) == ESP_OK)
      strncpy(g_fm7Programs[i].name, stored, sizeof(g_fm7Programs[i].name) - 1);
    g_fm7Programs[i].name[sizeof(g_fm7Programs[i].name) - 1] = 0;
  }
  refreshCycleNames();
  nvs_close(nvs);
}

static void loadBluetoothMode() {
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READONLY, &nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) return;
  if (err == ESP_OK) {
    uint8_t stored = 0;
    err = nvs_get_u8(nvs, "bt_mode", &stored);
    nvs_close(nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err == ESP_OK && stored <= 10) {
      bluetoothMode = stored;
      return;
    }
    if (err == ESP_OK) err = ESP_ERR_INVALID_STATE;
  }
  bluetoothStorageError = bluetoothLoadError = true;
  Serial.printf("Bluetooth settings load failed: %s\n", esp_err_to_name(err));
}

static uint32_t hashBytes(const void *data, size_t size);

static void loadProgramTables() {
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READONLY, &nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) return;
  if (err == ESP_OK) {
    size_t size = sizeof(programTablesBuffer);
    err = nvs_get_blob(nvs, "tables-v2", &programTablesBuffer, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
      static Fm7LegacyProgramTables legacy;
      size = sizeof(legacy);
      err = nvs_get_blob(nvs, "tables-v1", &legacy, &size);
      if (err == ESP_ERR_NVS_NOT_FOUND) {
        fm7CaptureLegacyProgramTables(legacy);
        legacyTablesHash = hashBytes(&legacy, sizeof(legacy));
        legacyTablesLoaded = true;
      }
      if (err == ESP_OK && size == sizeof(legacy) &&
          fm7ConvertLegacyProgramTables(legacy, programTablesBuffer)) {
        legacyTablesHash = hashBytes(&legacy, sizeof(legacy));
        legacyTablesLoaded = true;
        size = sizeof(programTablesBuffer);
      } else if (err == ESP_OK) {
        err = ESP_ERR_INVALID_STATE;
      }
    }
    nvs_close(nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err == ESP_OK && size == sizeof(programTablesBuffer) &&
        fm7ApplyProgramTables(programTablesBuffer)) {
      legacyCyclesUnavailable = false;
      return;
    }
    if (err == ESP_OK) err = ESP_ERR_INVALID_STATE;
  }
  programStorageError = programLoadError = true;
  Serial.printf("Program tables load failed: %s\n", esp_err_to_name(err));
}

static uint32_t hashBytes(const void *data, size_t size) {
  const uint8_t *bytes = static_cast<const uint8_t *>(data);
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < size; i++) hash = (hash ^ bytes[i]) * 16777619u;
  return hash;
}

static uint32_t programTablesHash() {
  fm7CaptureProgramTables(programTablesBuffer);
  return hashBytes(&programTablesBuffer, sizeof(programTablesBuffer));
}

static void loadSimCheckpoint() {
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READONLY, &nvs);
  if (err == ESP_ERR_NVS_NOT_FOUND) return;
  if (err == ESP_OK) {
    size_t size = sizeof(recoveryCheckpoint);
    err = nvs_get_blob(nvs, "sim-wash-v1", &recoveryCheckpoint, &size);
    nvs_close(nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err == ESP_OK && size == sizeof(recoveryCheckpoint)) {
      recoveryValid = !programStorageError && recoveryCheckpoint.version == 1 &&
        recoveryCheckpoint.checksum == hashBytes(&recoveryCheckpoint, offsetof(StoredSimCheckpoint, checksum)) &&
        (recoveryCheckpoint.tablesHash == programTablesHash() ||
         (legacyTablesLoaded && recoveryCheckpoint.tablesHash == legacyTablesHash)) &&
        Fm7Controller::validCheckpoint(recoveryCheckpoint.sim);
      if (!recoveryValid) err = ESP_ERR_INVALID_STATE;
    } else if (err == ESP_OK) {
      err = ESP_ERR_INVALID_SIZE;
    }
  }
  checkpointPresent = recoveryPending = true;
  if (err != ESP_OK) {
    checkpointStorageError = true;
    Serial.printf("Wash checkpoint load failed: %s\n", esp_err_to_name(err));
  }
}

static bool eraseSimCheckpoint() {
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_erase_key(nvs, "sim-wash-v1");
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  checkpointStorageError = err != ESP_OK;
  if (checkpointStorageError) {
    Serial.printf("Wash checkpoint discard failed: %s\n", esp_err_to_name(err));
    return false;
  }
  checkpointPresent = false;
  return true;
}

static bool saveSimCheckpoint(uint32_t now) {
  StoredSimCheckpoint record{};
  record.version = 1;
  record.tablesHash = programTablesHash();
  record.sim = sim.checkpoint();
  if (!Fm7Controller::validCheckpoint(record.sim)) {
    checkpointStorageError = true;
    Serial.println("Wash checkpoint is invalid and was not saved");
    return false;
  }
  record.checksum = hashBytes(&record, offsetof(StoredSimCheckpoint, checksum));
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_set_blob(nvs, "sim-wash-v1", &record, sizeof(record));
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  checkpointStorageError = err != ESP_OK;
  if (checkpointStorageError) {
    Serial.printf("Wash checkpoint save failed: %s\n", esp_err_to_name(err));
    return false;
  }
  lastCheckpoint = record.sim;
  checkpointPresent = true;
  lastCheckpointMs = now;
  return true;
}

static void serviceSimCheckpoint(uint32_t now) {
  if (kControllerLinkEnabled || recoveryPending) return;
  const Fm7SimCheckpoint current = sim.checkpoint();
  const bool active = current.state == S_RUN || current.state == S_PAUSED ||
                      current.state == S_ALARM;
  const bool changed = !checkpointPresent || current.state != lastCheckpoint.state ||
    current.alarm != lastCheckpoint.alarm || current.program != lastCheckpoint.program ||
    current.cycle != lastCheckpoint.cycle || current.step != lastCheckpoint.step ||
    current.cooldown != lastCheckpoint.cooldown;
  if (checkpointStorageError && now - lastCheckpointAttemptMs < 5000) return;
  if (active && (changed || (current.state == S_RUN && now - lastCheckpointMs >= 30000))) {
    lastCheckpointAttemptMs = now;
    saveSimCheckpoint(now);
  } else if (!active && (checkpointPresent || checkpointStorageError)) {
    lastCheckpointAttemptMs = now;
    eraseSimCheckpoint();
  }
}

static bool storeProgramTables(const Fm7ProgramTables &tables) {
  if (programLoadError) return false;
  if (!fm7ValidProgramTables(tables)) {
    programStorageError = true;
    Serial.println("Program tables are invalid and were not saved");
    return false;
  }
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_set_blob(nvs, "tables-v2", &tables, sizeof(tables));
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  programStorageError = err != ESP_OK;
  if (programStorageError)
    Serial.printf("Program tables save failed: %s\n", esp_err_to_name(err));
  else
    legacyTablesLoaded = false;
  return !programStorageError;
}

static bool saveProgramTables() {
  fm7CaptureProgramTables(programTablesBuffer);
  if (!storeProgramTables(programTablesBuffer)) return false;
  if (bluetoothReady) fm7BluetoothPublish(programTablesBuffer);
  return true;
}

static void serviceBluetoothUpdate() {
  if (!bluetoothReady || programLoadError || recoveryPending ||
      ST().state != S_IDLE || programSave.pending()) return;
  if (curFrame == F_PROG || curFrame == F_CYCLE || curFrame == F_CYCLES ||
      menuTarget == F_PROG || menuTarget == F_CYCLE || menuTarget == F_CYCLES ||
      nameTarget != NAME_NONE) return;
  static Fm7ProgramTables update;
  if (!fm7BluetoothTakeUpdate(update, bluetoothMode)) return;
  if (!storeProgramTables(update)) {
    fm7BluetoothUpdateResult(false);
    return;
  }
  if (!fm7ApplyProgramTables(update)) {
    programStorageError = true;
    Serial.println("Saved Bluetooth program tables could not be applied");
    fm7BluetoothUpdateResult(false);
    return;
  }
  legacyCyclesUnavailable = false;
  g_link.markDirty();
  fm7BluetoothPublish(update);
  fm7BluetoothUpdateResult(true);
  displayDirty = true;
}

static void saveBluetoothMode(uint8_t mode) {
  if (bluetoothLoadError || mode > 10 || mode == bluetoothMode) return;
  nvs_handle_t nvs;
  esp_err_t err = nvs_open("fm7-hmi", NVS_READWRITE, &nvs);
  if (err == ESP_OK) {
    err = nvs_set_u8(nvs, "bt_mode", mode);
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
  }
  bluetoothStorageError = err != ESP_OK;
  if (bluetoothStorageError)
    Serial.printf("Bluetooth settings save failed: %s\n", esp_err_to_name(err));
  else {
    bluetoothMode = mode;
    bluetoothPeerPage = 0;
    if (bluetoothReady) fm7BluetoothSetMode(mode);
  }
}

static void saveName(NameTarget target) {
  if (target == NAME_PROGRAM) {
    Fm7ProgramDef &p = g_fm7Programs[editProg];
    strncpy(p.name, nameBuffer, sizeof(p.name) - 1);
    p.name[sizeof(p.name) - 1] = 0;
  }
  nameTarget = NAME_NONE;
}

static void startNameEdit(NameTarget target) {
  nameTarget = target;
  const char *name = target == NAME_PROGRAM
                   ? g_fm7Programs[editProg].name
                   : g_fm7Cycles[editCycleIdx].name;
  strncpy(nameBuffer, name, sizeof(nameBuffer) - 1);
  nameBuffer[sizeof(nameBuffer) - 1] = 0;
}
static String tempText(float f) {
  if (useFahrenheit) return String((int)lroundf(f)) + " F";
  return String((int)lroundf((f - 32.0f) * 5.0f / 9.0f)) + " C";
}

static String programSummary(const Fm7ProgramDef &p) {
  int pre = 0, wash = 0, rinse = 0, spin = 0;
  for (uint8_t i = 0; i < p.count; i++) {
    const Fm7CycleDef &c = g_fm7Cycles[p.cycles[i] % kFm7CycleCount];
    switch (c.type) {
      case CY_PREWASH: pre++; break;
      case CY_WASH:    wash++; break;
      case CY_RINSE:   rinse++; break;
      case CY_SPIN:
        for (uint8_t j = 0; j < c.step_count; j++)
          if (c.steps[j].rpm > spin) spin = c.steps[j].rpm;
        break;
    }
  }
  String s;
  if (pre)   s += String(pre) + " PREWASH  ";
  if (wash)  s += String(wash) + " WASH  ";
  if (rinse) s += String(rinse) + (rinse == 1 ? " RINSE  " : " RINSES  ");
  if (spin > 100) s += "SPIN " + String(spin);
  if (!s.length()) s = "EMPTY PROGRAM";
  s.trim();
  return s;
}

// --------------------------------------------------------------- primitives
static lgfx::LovyanGFX *D() { return useCanvas ? (lgfx::LovyanGFX *)&canvas : (lgfx::LovyanGFX *)&gfx; }

static uint16_t blend565(uint16_t a, uint16_t b, float t) {
  if (t <= 0) return a; if (t >= 1) return b;
  int ar = (a >> 11) & 31, ag = (a >> 5) & 63, ab = a & 31;
  int br = (b >> 11) & 31, bg = (b >> 5) & 63, bb = b & 31;
  return (uint16_t)((((int)(ar + (br - ar) * t)) << 11) |
                    (((int)(ag + (bg - ag) * t)) << 5) |
                     ((int)(ab + (bb - ab) * t)));
}

static void panel(lgfx::LovyanGFX *d, const Rect &r, int ox, uint16_t fill, uint16_t edge) {
  d->fillRoundRect(r.x + ox, r.y, r.w, r.h, 10, fill);
  d->drawRoundRect(r.x + ox, r.y, r.w, r.h, 10, edge);
}

static void drawButton(lgfx::LovyanGFX *d, const Rect &r, int ox, const char *label,
                       uint16_t color, int id, const lgfx::IFont *font, bool enabled = true) {
  float lit = (id >= 0 && id < ID_COUNT) ? btnLit[id] : 0;
  uint16_t fill = enabled ? blend565(color, COL_TEXT, lit * 0.35f)
                          : blend565(COL_PANEL, COL_BG, 0.3f);
  d->fillRoundRect(r.x + ox, r.y, r.w, r.h, 10, fill);
  d->drawRoundRect(r.x + ox, r.y, r.w, r.h, 10,
                   enabled ? blend565(color, COL_TEXT, 0.25f + lit * 0.4f) : COL_EDGE);
  d->setFont(font);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(enabled ? COL_TEXT : COL_DIM);
  d->drawString(label, r.x + ox + r.w / 2, r.y + r.h / 2 + 1);
}

static void label9(lgfx::LovyanGFX *d, int x, int y, const char *s, uint16_t c,
                   textdatum_t dat = textdatum_t::middle_left) {
  d->setFont(&fonts::FreeSansBold9pt7b);
  d->setTextDatum(dat);
  d->setTextColor(c);
  d->drawString(s, x, y);
}

// Output chip: small rounded status indicator.
static void drawChip(lgfx::LovyanGFX *d, const Rect &r, int ox, const char *label,
                     bool on, uint16_t onColor) {
  uint16_t fill = on ? blend565(COL_PANEL, onColor, 0.25f) : COL_PANEL;
  d->fillRoundRect(r.x + ox, r.y, r.w, r.h, 10, fill);
  d->drawRoundRect(r.x + ox, r.y, r.w, r.h, 10, on ? onColor : COL_EDGE);
  d->fillCircle(r.x + ox + 20, r.y + r.h / 2, 7, on ? onColor : RGB565(50, 58, 76));
  label9(d, r.x + ox + 38, r.y + r.h / 2 + 1, label, on ? COL_TEXT : COL_DIM);
}

// Motor chip with direction arrows (forward / reverse).
static void drawMotorChip(lgfx::LovyanGFX *d, const Rect &r, int ox, bool on, int dir) {
  uint16_t c = on ? COL_ACCENT : COL_EDGE;
  uint16_t fill = on ? blend565(COL_PANEL, COL_ACCENT, 0.25f) : COL_PANEL;
  d->fillRoundRect(r.x + ox, r.y, r.w, r.h, 10, fill);
  d->drawRoundRect(r.x + ox, r.y, r.w, r.h, 10, c);
  d->fillCircle(r.x + ox + 20, r.y + r.h / 2, 7, on ? COL_ACCENT : RGB565(50, 58, 76));
  const char *lbl = !on ? "MOTOR" : (dir < 0 ? "REV" : "FWD");
  label9(d, r.x + ox + 38, r.y + r.h / 2 + 1, lbl, on ? COL_TEXT : COL_DIM);
  // direction triangles: left = reverse, right = forward
  int cx = r.x + ox + r.w - 34, cy = r.y + r.h / 2;
  uint16_t fwdC = (on && dir > 0) ? COL_GOOD : RGB565(50, 58, 76);
  uint16_t revC = (on && dir < 0) ? COL_WARN : RGB565(50, 58, 76);
  d->fillTriangle(cx + 4, cy - 7, cx + 4, cy + 7, cx + 16, cy, fwdC);
  d->fillTriangle(cx - 4, cy - 7, cx - 4, cy + 7, cx - 16, cy, revC);
}

// Big readout tile.
static void drawTile(lgfx::LovyanGFX *d, const Rect &r, int ox, const char *label,
                     const String &value, const char *sub, uint16_t accent) {
  panel(d, r, ox, COL_PANEL, COL_EDGE);
  d->fillRoundRect(r.x + ox, r.y, 6, r.h, 3, accent);
  label9(d, r.x + ox + 20, r.y + 20, label, COL_DIM);
  d->setFont(&fonts::FreeSansBold24pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(COL_TEXT);
  d->drawString(value, r.x + ox + 20, r.y + r.h / 2 + 8);
  if (sub && sub[0]) label9(d, r.x + ox + 20, r.y + r.h - 18, sub, COL_DIM);
}

// Editable parameter row: label left, value + [-][+] right.
static void drawParamRow(lgfx::LovyanGFX *d, const Rect &r, int ox, const char *lbl,
                         const String &val, int idMinus) {
  panel(d, r, ox, COL_PANEL, COL_EDGE);
  label9(d, r.x + ox + 16, r.y + r.h / 2 + 1, lbl, COL_DIM);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextDatum(textdatum_t::middle_right);
  d->setTextColor(COL_TEXT);
  d->drawString(val, r.x + ox + r.w - 190, r.y + r.h / 2 + 1);
  drawButton(d, rowMinus(r), ox, "-", COL_PANEL_HI, idMinus, &fonts::FreeSansBold12pt7b);
  drawButton(d, rowPlus(r), ox, "+", COL_PANEL_HI, idMinus + 1, &fonts::FreeSansBold12pt7b);
}

// Build a UI view from the remote controller's status word, using the local
// tables for names (the HMI owns the tables and syncs them to the controller).
static void buildLinkView() {
  const Fm7Status &s = g_link.st;
  Fm7SimView &v = linkView;
  v.fill_valve  = s.outputs & (O_FILL_COLD | O_FILL_HOT);
  v.drain_valve = s.outputs & O_DRAIN;
  v.chem = 0;
  for (uint8_t c = 0; c < 4; c++)
    if (s.outputs & (uint16_t)(O_CHEM1 << c)) v.chem = c + 1;
  v.motor_on  = s.rpm > 5;
  v.motor_dir = s.motor_dir == 1 ? +1 : (s.motor_dir == 2 ? -1 : 0);
  v.cooldown  = s.flags & FLG_COOLDOWN;
  v.program_name = g_fm7Programs[(s.program - 1) % kFm7ProgramCount].name;
  v.rpm_target   = s.rpm_target;
  v.rpm_actual   = s.rpm;
  v.level_actual = s.level_cm;
  v.temp_actual  = s.temp_f;
  v.step_total   = s.step_total;
  v.step_name = ""; v.cycle_name = ""; v.level_target = 0;
  if (v.cooldown) {
    v.step_name = "COOL DOWN"; v.cycle_name = "SAFETY HOLD";
  } else if (s.state == S_RUN || s.state == S_PAUSED || s.state == S_ALARM) {
    const Fm7CycleDef &c = g_fm7Cycles[s.cycle_lib % kFm7CycleCount];
    v.cycle_name = c.name;
    if (s.step >= 1 && s.step <= c.step_count) {
      const Fm7StepDef &sd = c.steps[s.step - 1];
      v.step_name = fm7StepName(sd);
      v.level_target = (sd.fill && sd.end_type == END_LEVEL) ? sd.level_cm : 0;
    }
  }
}

// --------------------------------------------------------------- header bar
static void drawHeader(lgfx::LovyanGFX *d) {
  d->fillRect(0, 0, SCR_W, HDR_H, COL_HEADER);
  d->drawFastHLine(0, HDR_H - 1, SCR_W, COL_EDGE);
  d->drawBitmap(16, (HDR_H - BC_LOGO_H) / 2, bc_logo, BC_LOGO_W, BC_LOGO_H, COL_LOGO);
  label9(d, 148, HDR_H / 2 + 1, "FM7 WASHER-EXTRACTOR", COL_DIM);
  if (programStorageError)
    label9(d, 454, HDR_H / 2 + 1, "PROGRAM STORAGE ERROR", COL_BAD);
  else if (checkpointStorageError)
    label9(d, 454, HDR_H / 2 + 1, "WASH SAVE ERROR", COL_BAD);
  else if (programSave.pending())
    label9(d, 454, HDR_H / 2 + 1, "UNSAVED EDITS", COL_WARN);

  // Link chip: green when the STM32 controller is talking, otherwise the
  // onboard simulator badge (tap while running to inject a fault).
  bool canInject = !linkUp && (ST().state == S_RUN || ST().state == S_PAUSED);
  uint16_t c = linkUp ? COL_GOOD : (canInject ? COL_WARN : COL_DIM);
  d->drawRoundRect(R_SIMCHIP.x, R_SIMCHIP.y, R_SIMCHIP.w, R_SIMCHIP.h, 9,
                   blend565(c, COL_TEXT, btnLit[ID_SIM] * 0.5f));
  d->setFont(&fonts::FreeSansBold9pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(c);
  d->drawString(linkUp ? "LINK OK" : "SIM MODE",
                R_SIMCHIP.x + R_SIMCHIP.w / 2, R_SIMCHIP.y + R_SIMCHIP.h / 2 + 1);
}

// --------------------------------------------------------------- idle frame
static void drawIdleFrame(lgfx::LovyanGFX *d, int ox) {
  const Fm7ProgramDef &p = curProgram();

  panel(d, R_I_CARD, ox, COL_PANEL, COL_EDGE);
  label9(d, R_I_CARD.x + ox + 20, R_I_CARD.y + 26, "SELECTED PROGRAM", COL_DIM);
  d->setFont(&fonts::FreeSansBold24pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(COL_TEXT);
  d->drawString(String("P") + ST().program + "  " + p.name, R_I_CARD.x + ox + 20, R_I_CARD.y + 86);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextColor(COL_ACCENT);
  d->drawString(programSummary(p), R_I_CARD.x + ox + 20, R_I_CARD.y + 138);
  label9(d, R_I_CARD.x + ox + 20, R_I_CARD.y + 172,
         (String(p.count) + " CYCLES").c_str(), COL_DIM);

  drawButton(d, R_I_PREV, ox, "<", COL_PANEL_HI, ID_PREV, &fonts::FreeSansBold18pt7b);
  drawButton(d, R_I_NEXT, ox, ">", COL_PANEL_HI, ID_NEXT, &fonts::FreeSansBold18pt7b);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_DIM);
  d->drawString(String(ST().program) + " / " + kFm7ProgramCount,
                (R_I_PREV.x + R_I_NEXT.x + R_I_NEXT.w) / 2 + ox,
                R_I_PREV.y + R_I_PREV.h / 2 + 1);

  bool canStart = p.count > 0 && !programStorageError && !checkpointStorageError;
  drawButton(d, R_I_START, ox, "START", COL_START, ID_START, &fonts::FreeSansBold24pt7b, canStart);

  // live machine info strip
  panel(d, R_I_INFO, ox, COL_PANEL, COL_EDGE);
  int third = R_I_INFO.w / 3;
  for (int i = 0; i < 3; i++) {
    int cx = R_I_INFO.x + ox + third * i + third / 2;
    const char *lbl = i == 0 ? "TEMP" : (i == 1 ? "LEVEL" : "DOOR");
    String v = i == 0 ? tempText(smTemp.v)
             : i == 1 ? String((int)lroundf(smLevel.v)) + " cm"
                      : String(doorLocked() ? "LOCKED" : "UNLOCKED");
    label9(d, cx, R_I_INFO.y + 24, lbl, COL_DIM, textdatum_t::middle_center);
    d->setFont(&fonts::FreeSansBold12pt7b);
    d->setTextDatum(textdatum_t::middle_center);
    d->setTextColor(i == 2 && doorLocked() ? COL_WARN : COL_TEXT);
    d->drawString(v, cx, R_I_INFO.y + 58);
    if (i) d->drawFastVLine(R_I_INFO.x + ox + third * i, R_I_INFO.y + 14, R_I_INFO.h - 28, COL_EDGE);
  }

  drawButton(d, R_I_MENU, ox, "MENU", COL_PANEL_HI, ID_MENU, &fonts::FreeSansBold18pt7b);
}

static void drawRecovery(lgfx::LovyanGFX *d) {
  panel(d, Rect{48, 96, 704, 330}, 0, COL_PANEL, COL_EDGE);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(recoveryValid ? COL_TEXT : COL_BAD);
  d->drawString(recoveryValid ? "INTERRUPTED SIMULATED WASH" : "WASH CHECKPOINT INVALID", 400, 139);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextColor(COL_DIM);
  if (recoveryValid) {
    const Fm7SimCheckpoint &c = recoveryCheckpoint.sim;
    d->drawString(String("PROGRAM ") + c.program + "  -  " + g_fm7Programs[c.program - 1].name,
                  400, 193);
    d->drawString(c.state == S_ALARM ? "ALARM RESTORED; CLEAR ENDS WASH"
                  : c.state == S_PAUSED ? "WASH WILL REMAIN PAUSED"
                  : "CONTINUE FROM LAST SAVE", 400, 242);
    d->drawString("PROGRESS MAY BE UP TO 30 SECONDS OLD", 400, 286);
  } else {
    d->drawString("CANNOT CONTINUE THE SAVED WASH", 400, 205);
    d->drawString("DISCARD IT TO CONTINUE", 400, 251);
  }
  drawButton(d, R_DISCARD, 0, "DISCARD", COL_PANEL_HI, ID_DISCARD, &fonts::FreeSansBold18pt7b);
  drawButton(d, R_RECOVER, 0, "CONTINUE", COL_START, ID_RECOVER, &fonts::FreeSansBold18pt7b,
             recoveryValid);
}

// ---------------------------------------------------------------- run frame
static void drawRunFrame(lgfx::LovyanGFX *d, int ox) {
  const Fm7Status &st = ST();
  const Fm7SimView &v = VW();
  bool alarm = (st.state == S_ALARM);
  bool paused = (st.state == S_PAUSED);

  // state pill
  uint16_t pc = alarm ? COL_BAD : paused ? COL_WARN : v.cooldown ? COL_ACCENT : COL_GOOD;
  d->fillRoundRect(R_R_PILL.x + ox, R_R_PILL.y, R_R_PILL.w, R_R_PILL.h, 26,
                   blend565(COL_PANEL, pc, 0.3f));
  d->drawRoundRect(R_R_PILL.x + ox, R_R_PILL.y, R_R_PILL.w, R_R_PILL.h, 26, pc);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  const char *pill = alarm ? kAlarmNames[st.alarm]
                   : paused ? "PAUSED"
                   : v.cooldown ? "COOL DOWN" : "RUNNING";
  d->drawString(pill, R_R_PILL.x + ox + R_R_PILL.w / 2, R_R_PILL.y + R_R_PILL.h / 2 + 1);

  // program name right of pill
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(COL_DIM);
  d->drawString(String("P") + st.program + "  " + v.program_name, R_R_PILL.x + ox + R_R_PILL.w + 20,
                R_R_PILL.y + R_R_PILL.h / 2 + 1);

  // readout tiles
  String rpmSub = v.rpm_target > 0 ? "TARGET " + String((int)v.rpm_target) : "";
  drawTile(d, R_R_TILE0, ox, "DRUM SPEED", String((int)lroundf(smRpm.v)) + " RPM",
           rpmSub.c_str(), COL_ACCENT);
  drawTile(d, R_R_TILE1, ox, "WATER TEMP", tempText(smTemp.v),
           smTemp.v >= 100 ? "HOT" : "", smTemp.v >= 100 ? COL_WARN : COL_ACCENT);
  String lvlSub = v.level_target > 0 ? "TARGET " + String((int)v.level_target) + " cm" : "";
  drawTile(d, R_R_TILE2, ox, "WATER LEVEL", String((int)lroundf(smLevel.v)) + " cm",
           lvlSub.c_str(), COL_ACCENT);

  // progress bar with sweep
  const Rect &b = R_R_BAR;
  d->fillRoundRect(b.x + ox, b.y, b.w, b.h, 12, COL_PANEL);
  d->drawRoundRect(b.x + ox, b.y, b.w, b.h, 12, COL_EDGE);
  int pw = (int)(smProgress.v * (b.w - 8));
  if (pw > 4) {
    uint16_t pcol = alarm ? COL_BAD : COL_ACCENT;
    d->fillRoundRect(b.x + ox + 4, b.y + 4, pw, b.h - 8, 8, pcol);
    if (!alarm && !paused) {   // moving highlight sweep
      float s = fmodf(millis() / 1400.0f, 1.0f);
      int sx = b.x + ox + 4 + (int)(s * pw);
      int sw = 36; if (sx + sw > b.x + ox + 4 + pw) sw = b.x + ox + 4 + pw - sx;
      if (sw > 4) d->fillRoundRect(sx, b.y + 4, sw, b.h - 8, 8, blend565(pcol, COL_TEXT, 0.3f));
    }
  }

  // cycle / step strip
  String left = String(v.cycle_name);
  if (left.length() && v.step_name[0]) left += "   -   " + String(v.step_name);
  else if (v.step_name[0]) left = v.step_name;
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(alarm ? COL_BAD : COL_TEXT);
  d->drawString(left, b.x + ox, b.y + 44);
  if (!v.cooldown && st.cycle_total) {
    String right = "CYCLE " + String(st.cycle_idx) + "/" + st.cycle_total +
                   "   STEP " + st.step + "/" + v.step_total +
                   "   " + fmtTime(st.step_secs_left);
    d->setTextDatum(textdatum_t::middle_right);
    d->setTextColor(COL_DIM);
    d->drawString(right, b.x + ox + b.w, b.y + 44);
  } else if (v.cooldown) {
    d->setTextDatum(textdatum_t::middle_right);
    d->setTextColor(COL_ACCENT);
    d->drawString("SAFE HOLD " + fmtTime(st.step_secs_left), b.x + ox + b.w, b.y + 44);
  }

  // output chips
  const char *chemLbl = v.chem ? kChemNames[v.chem] : "CHEMICAL";
  Rect chip = {16, 340, 148, 52};
  drawChip(d, chip, ox, "FILL", v.fill_valve, COL_ACCENT);  chip.x += 155;
  drawChip(d, chip, ox, "DRAIN", v.drain_valve, COL_WARN);  chip.x += 155;
  drawChip(d, chip, ox, chemLbl, v.chem != 0, COL_GOOD);    chip.x += 155;
  drawMotorChip(d, chip, ox, v.motor_on, v.motor_dir);      chip.x += 155;
  drawChip(d, chip, ox, doorLocked() ? "LOCKED" : "DOOR", doorLocked(), COL_BAD);

  // controls
  if (alarm)
    drawButton(d, R_R_PAUSE, ox, "CLEAR", COL_BAD, ID_PAUSE, &fonts::FreeSansBold18pt7b);
  else
    drawButton(d, R_R_PAUSE, ox, paused ? "RESUME" : "PAUSE", COL_PANEL_HI, ID_PAUSE,
               &fonts::FreeSansBold18pt7b, !paused || !checkpointStorageError);
  drawButton(d, R_R_STOP, ox, "STOP", RGB565(120, 40, 40), ID_STOP, &fonts::FreeSansBold18pt7b);
  drawButton(d, R_R_ADV, ox, "ADVANCE", COL_PANEL_HI, ID_ADVANCE, &fonts::FreeSansBold18pt7b,
             !alarm && !v.cooldown);

  panel(d, R_R_TIME, ox, COL_PANEL, COL_EDGE);
  label9(d, R_R_TIME.x + ox + 14, R_R_TIME.y + 16, "TIME LEFT", COL_DIM);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_right);
  d->setTextColor(COL_TEXT);
  d->drawString(fmtTime(st.total_secs_left), R_R_TIME.x + ox + R_R_TIME.w - 14,
                R_R_TIME.y + R_R_TIME.h / 2 + 6);
}

// --------------------------------------------------------------- done frame
static void drawDoneFrame(lgfx::LovyanGFX *d, int ox) {
  int cx = SCR_W / 2 + ox;
  d->fillCircle(cx, 170, 56, blend565(COL_PANEL, COL_GOOD, 0.35f));
  d->drawCircle(cx, 170, 56, COL_GOOD);
  d->drawCircle(cx, 170, 55, COL_GOOD);
  // check mark
  d->drawWideLine(cx - 26, 172, cx - 8, 192, 6, COL_GOOD);
  d->drawWideLine(cx - 8, 192, cx + 30, 148, 6, COL_GOOD);

  d->setFont(&fonts::FreeSansBold24pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString("CYCLE COMPLETE", cx, 268);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextColor(COL_DIM);
  d->drawString(String("P") + ST().program + "  " + curProgram().name, cx, 312);
  d->setTextColor(COL_GOOD);
  d->drawString("DOOR UNLOCKED - READY TO UNLOAD", cx, 346);

  drawButton(d, R_D_FINISH, ox, "FINISH", COL_START, ID_FINISH, &fonts::FreeSansBold18pt7b);
}

// --------------------------------------------------------------- menu frame
static void menuCard(lgfx::LovyanGFX *d, const Rect &r, int ox, const char *title,
                     const char *sub, int id) {
  float lit = btnLit[id];
  d->fillRoundRect(r.x + ox, r.y, r.w, r.h, 14, blend565(COL_PANEL, COL_PANEL_HI, 0.5f + lit));
  d->drawRoundRect(r.x + ox, r.y, r.w, r.h, 14, blend565(COL_EDGE, COL_ACCENT, lit));
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString(title, r.x + ox + r.w / 2, r.y + r.h / 2 - 18);
  label9(d, r.x + ox + r.w / 2, r.y + r.h / 2 + 24, sub, COL_DIM, textdatum_t::middle_center);
}

static void drawMenuFrame(lgfx::LovyanGFX *d, int ox) {
  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString("MENU", SCR_W / 2 + ox, R_T_BACK.y + R_T_BACK.h / 2 + 1);

  menuCard(d, R_M_PROG, ox, "PROGRAMS", "BUILD CYCLE SEQUENCES", ID_M_PROG);
  menuCard(d, R_M_CYC, ox, "CYCLES", "CREATE AND EDIT CYCLES", ID_M_CYC);
  menuCard(d, R_M_SET, ox, "SETTINGS", "DISPLAY OPTIONS", ID_M_SET);
  menuCard(d, R_M_BT, ox, "BLUETOOTH", "ALPHA / BETA SETUP", ID_M_BT);

  label9(d, SCR_W / 2 + ox, 420, "FM7 HMI  " FW_VERSION "  -  SIMULATOR BUILD",
         COL_DIM, textdatum_t::middle_center);
}

// ------------------------------------------------------ program setup frame
static void drawProgFrame(lgfx::LovyanGFX *d, int ox) {
  Fm7ProgramDef &p = g_fm7Programs[editProg];

  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  drawButton(d, R_P_PREV, ox, "<", COL_PANEL_HI, ID_P_PREV, &fonts::FreeSansBold12pt7b);
  drawButton(d, R_P_NEXT, ox, ">", COL_PANEL_HI, ID_P_NEXT, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString(String("P") + (editProg + 1) + "  " + p.name,
                (R_P_PREV.x + R_P_PREV.w + R_P_NEXT.x) / 2 + ox,
                R_T_BACK.y + R_T_BACK.h / 2 + 1);
  label9(d, 400 + ox, 122, "TAP PROGRAM NAME TO RENAME", COL_DIM, textdatum_t::middle_center);

  // cycle list
  if (p.count == 0) {
    label9(d, 350 + ox, 250, "EMPTY PROGRAM - PRESS ADD TO INSERT A CYCLE",
           COL_DIM, textdatum_t::middle_center);
  }
  for (int r = 0; r < PROG_VIS_ROWS; r++) {
    int idx = progScroll + r;
    if (idx >= p.count) break;
    const Fm7CycleDef &c = g_fm7Cycles[p.cycles[idx] % kFm7CycleCount];
    Rect rr = progRow(r);
    bool sel = (idx == progSel);
    float lit = btnLit[ID_ROW_BASE + r];
    d->fillRoundRect(rr.x + ox, rr.y, rr.w, rr.h, 10,
                     sel ? blend565(COL_PANEL_HI, COL_ACCENT, 0.18f + lit * 0.3f)
                         : blend565(COL_PANEL, COL_PANEL_HI, lit));
    d->drawRoundRect(rr.x + ox, rr.y, rr.w, rr.h, 10, sel ? COL_ACCENT : COL_EDGE);
    d->setFont(&fonts::FreeSansBold12pt7b);
    d->setTextDatum(textdatum_t::middle_left);
    d->setTextColor(sel ? COL_TEXT : COL_DIM);
    d->drawString(String("[") + (idx + 1) + "]  " + c.name,
                  rr.x + ox + 18, rr.y + rr.h / 2 + 1);
    d->setTextDatum(textdatum_t::middle_right);
    d->setTextColor(COL_DIM);
    d->drawString(String(c.step_count) + (c.step_count == 1 ? " STEP" : " STEPS"),
                  rr.x + ox + rr.w - 18, rr.y + rr.h / 2 + 1);
  }

  bool canScroll = p.count > PROG_VIS_ROWS;
  drawButton(d, R_P_SCRUP, ox, "UP", COL_PANEL_HI, ID_SCROLL_UP,
             &fonts::FreeSansBold12pt7b, canScroll && progScroll > 0);
  drawButton(d, R_P_SCRDN, ox, "DN", COL_PANEL_HI, ID_SCROLL_DN,
             &fonts::FreeSansBold12pt7b, canScroll && progScroll < p.count - PROG_VIS_ROWS);

  bool hasSel = p.count > 0;
  drawButton(d, progBtn(0), ox, "< CYC", COL_PANEL_HI, ID_CYC_PREV, &fonts::FreeSansBold12pt7b, hasSel);
  drawButton(d, progBtn(1), ox, "CYC >", COL_PANEL_HI, ID_CYC_NEXT, &fonts::FreeSansBold12pt7b, hasSel);
  drawButton(d, progBtn(2), ox, "ADD", COL_START, ID_CYC_ADD, &fonts::FreeSansBold12pt7b,
             p.count < FM7_MAX_CYCLES);
  drawButton(d, progBtn(3), ox, "DELETE", RGB565(120, 40, 40), ID_CYC_DEL,
             &fonts::FreeSansBold12pt7b, hasSel);
  drawButton(d, progBtn(4), ox, "STEPS", COL_ACCENT, ID_CYC_EDIT, &fonts::FreeSansBold12pt7b, hasSel);
}

// --------------------------------------------------------- step editor frame
static void drawCycleFrame(lgfx::LovyanGFX *d, int ox) {
  Fm7CycleDef &c = g_fm7Cycles[editCycleIdx % kFm7CycleCount];
  if (editStep >= c.step_count) editStep = c.step_count - 1;
  if (editStep < 0) editStep = 0;
  Fm7StepDef &s = c.steps[editStep];

  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(COL_TEXT);
  d->drawString(c.name, 144 + ox, R_T_BACK.y + R_T_BACK.h / 2 + 1);

  for (uint8_t i = 0; i < c.step_count; i++) {
    Rect tr = {16 + ox + i * 78, 132, 72, 34};
    bool sel = (i == editStep);
    d->fillRoundRect(tr.x, tr.y, tr.w, tr.h, 8,
                     sel ? blend565(COL_ACCENT, COL_TEXT, 0.15f) : COL_PANEL);
    d->drawRoundRect(tr.x, tr.y, tr.w, tr.h, 8, sel ? COL_ACCENT : COL_EDGE);
    d->setFont(&fonts::FreeSansBold9pt7b);
    d->setTextDatum(textdatum_t::middle_center);
    d->setTextColor(sel ? COL_TEXT : COL_DIM);
    d->drawString(String("[") + (i + 1) + "]", tr.x + tr.w / 2, tr.y + tr.h / 2 + 1);
  }

  d->fillRoundRect(16 + ox, 170, 220, 236, 10, COL_PANEL);
  d->drawRoundRect(16 + ox, 170, 220, 236, 10, COL_EDGE);
  label9(d, 126 + ox, 164, "STEPS", COL_DIM, textdatum_t::middle_center);
  for (uint8_t i = 0; i < c.step_count; i++) {
    Rect sr = cycStepRow(i);
    sr.x += ox;
    bool sel = (i == editStep);
    d->fillRoundRect(sr.x, sr.y, sr.w, sr.h, 6,
                     sel ? blend565(COL_PANEL_HI, COL_ACCENT, 0.28f) : COL_PANEL);
    d->drawRoundRect(sr.x, sr.y, sr.w, sr.h, 6, sel ? COL_ACCENT : COL_EDGE);
    d->setFont(&fonts::FreeSansBold9pt7b);
    d->setTextDatum(textdatum_t::middle_left);
    d->setTextColor(sel ? COL_TEXT : COL_DIM);
    d->drawString(String("[") + (i + 1) + "]  " + fm7StepName(c.steps[i]),
                  sr.x + 10, sr.y + sr.h / 2 + 1);
  }

  drawButton(d, R_C_SPREV, ox, "<", COL_PANEL_HI, ID_STEP_PREV, &fonts::FreeSansBold12pt7b,
             editStep > 0);
  drawButton(d, R_C_SNEXT, ox, ">", COL_PANEL_HI, ID_STEP_NEXT, &fonts::FreeSansBold12pt7b,
             editStep < c.step_count - 1);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_ACCENT);
  d->drawString("STEP " + String(editStep + 1) + "/" + c.step_count,
                (R_C_SPREV.x + R_C_SPREV.w + R_C_SNEXT.x) / 2 + ox,
                R_T_BACK.y + R_T_BACK.h / 2 + 1);

  String endVal = (s.end_type == END_TIME) ? String(s.secs) + " s"
                                           : String(s.level_cm) + " cm";
  if (cycleParamPage == 0) {
    drawParamRow(d, cycRow(0), ox, "COLD FILL", (s.fill & FILL_COLD) ? "ON" : "OFF", ID_SP_BASE);
    drawParamRow(d, cycRow(1), ox, "HOT FILL", (s.fill & FILL_HOT) ? "ON" : "OFF", ID_SP_BASE + 2);
    drawParamRow(d, cycRow(2), ox, "DRAIN", s.drain ? "OPEN" : "CLOSED", ID_SP_BASE + 4);
    drawParamRow(d, cycRow(3), ox, "CHEMICAL SIGNAL", kChemNames[s.chem], ID_SP_BASE + 6);
    drawParamRow(d, cycRow(4), ox, "END OF STEP",
                 s.end_type == END_TIME ? "TIME" : "LEVEL", ID_SP_BASE + 8);
    drawParamRow(d, cycRow(5), ox,
                 s.end_type == END_TIME ? "STEP TIME" : "TARGET LEVEL", endVal, ID_SP_BASE + 10);
  } else {
    drawParamRow(d, cycRow(0), ox, "DRUM SPEED (RPM)", String(s.rpm), ID_SP_BASE);
    drawParamRow(d, cycRow(1), ox, "FORWARD TIME",
                 s.forward_secs == UINT16_MAX ? "CONTINUOUS" : String(s.forward_secs) + " s", ID_SP_BASE + 2);
    drawParamRow(d, cycRow(2), ox, "REVERSE TIME", String(s.reverse_secs) + " s", ID_SP_BASE + 4);
    drawParamRow(d, cycRow(3), ox, "STOP TIME", String(s.stop_secs) + " s", ID_SP_BASE + 6);
    if (c.type == CY_SPIN && s.rpm > 60)
      label9(d, 516 + ox, 360, "SPIN RUNS FORWARD", COL_DIM, textdatum_t::middle_center);
  }

  drawButton(d, R_C_SADD, ox, "ADD STEP", COL_START, ID_STEP_ADD,
             &fonts::FreeSansBold9pt7b, c.step_count < FM7_MAX_STEPS);
  drawButton(d, R_C_SDEL, ox, "DEL STEP", RGB565(120, 40, 40), ID_STEP_DEL,
             &fonts::FreeSansBold9pt7b, c.step_count > 1);
  drawButton(d, R_C_PARAM_PAGE, ox, cycleParamPage ? "STEP SETTINGS" : "MOTOR SETTINGS",
             COL_PANEL_HI, ID_STEP_PARAM_PAGE, &fonts::FreeSansBold9pt7b);
  label9(d, 784 + ox, R_C_SADD.y + R_C_SADD.h / 2 + 1,
         "SHARED CYCLE", COL_DIM, textdatum_t::middle_right);
}

// ------------------------------------------------------------ name keyboard
static void drawNameKeyboard(lgfx::LovyanGFX *d) {
  d->fillRoundRect(8, 64, 784, 408, 16, blend565(COL_BG, COL_PANEL, 0.35f));
  d->drawRoundRect(8, 64, 784, 408, 16, COL_EDGE);

  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(COL_TEXT);
  d->drawString(nameTarget == NAME_PROGRAM ? "RENAME PROGRAM" :
                nameTarget == NAME_BT_PIN ? "ENTER ALPHA PIN" : "RENAME CYCLE",
                30, 92);

  d->fillRoundRect(30, 112, 740, 54, 10, COL_PANEL_HI);
  d->drawRoundRect(30, 112, 740, 54, 10, COL_ACCENT);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_left);
  d->setTextColor(COL_TEXT);
  d->drawString(nameBuffer, 48, 139);

  static const char chars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-. ";
  for (uint8_t i = 0; i < 40; i++) {
    int col = i % 8;
    int row = i / 8;
    Rect r = {30 + col * 92, 174 + row * 48, 84, 42};
    bool enabled = nameTarget != NAME_BT_PIN || (i >= 26 && i < 36);
    drawButton(d, r, 0, String(chars[i]).c_str(), COL_PANEL_HI, ID_KB_BASE + i,
               &fonts::FreeSansBold12pt7b, enabled);
  }
  if (nameTarget == NAME_BT_PIN && bluetoothPinError)
    label9(d, 760, 139, "ENTER SIX DIGITS", COL_BAD, textdatum_t::middle_right);

  drawButton(d, {30, 422, 180, 44}, 0, "BACKSPACE", COL_PANEL_HI, ID_NAME_BACKSPACE,
             &fonts::FreeSansBold12pt7b);
  drawButton(d, {310, 422, 180, 44}, 0, "CANCEL", RGB565(120, 40, 40), ID_NAME_CANCEL,
             &fonts::FreeSansBold12pt7b);
  drawButton(d, {590, 422, 180, 44}, 0, "DONE", COL_START, ID_NAME_SAVE,
             &fonts::FreeSansBold12pt7b);
}

// ---------------------------------------------------------- cycle library
static Rect libRow(int column, int row) { return {16 + column * 154, 180 + row * 42, 146, 38}; }

static int visibleCycleIndex(uint8_t type, int row) {
  return fm7CycleIndexForTypeAt(type, row + (type == cycleLibType ? cycleLibScroll : 0));
}

static void drawCycleLibraryFrame(lgfx::LovyanGFX *d, int ox) {
  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString("CYCLE LIBRARY", SCR_W / 2 + ox, R_T_BACK.y + R_T_BACK.h / 2 + 1);

  static const uint8_t types[] = {CY_PREWASH, CY_WASH, CY_RINSE, CY_SPIN, CY_UNROLL};
  for (int col = 0; col < 5; col++) {
    Rect cr = {16 + col * 154, 140, 146, 34};
    bool typeSel = types[col] == cycleLibType;
    d->fillRoundRect(cr.x + ox, cr.y, cr.w, cr.h, 8,
                     typeSel ? blend565(COL_PANEL_HI, COL_ACCENT, 0.25f) : COL_PANEL);
    d->drawRoundRect(cr.x + ox, cr.y, cr.w, cr.h, 8, typeSel ? COL_ACCENT : COL_EDGE);
    d->setFont(&fonts::FreeSansBold9pt7b);
    d->setTextDatum(textdatum_t::middle_center);
    d->setTextColor(typeSel ? COL_TEXT : COL_DIM);
    d->drawString(kCycleTypeNames[col], cr.x + ox + cr.w / 2, cr.y + cr.h / 2 + 1);

    d->fillRoundRect(cr.x + ox, 180, cr.w, 224, 8, COL_PANEL);
    d->drawRoundRect(cr.x + ox, 180, cr.w, 224, 8, typeSel ? COL_ACCENT : COL_EDGE);

    for (int row = 0; row < 5; row++) {
      int idx = visibleCycleIndex(types[col], row);
      if (idx < 0) break;
      Rect rr = libRow(col, row);
      bool sel = idx == cycleLibSel;
      d->fillRoundRect(rr.x + ox, rr.y, rr.w, rr.h, 6,
                       sel ? blend565(COL_PANEL_HI, COL_ACCENT, 0.25f) : COL_PANEL_HI);
      d->drawRoundRect(rr.x + ox, rr.y, rr.w, rr.h, 6, sel ? COL_ACCENT : COL_EDGE);
      d->setFont(&fonts::FreeSansBold9pt7b);
      d->setTextDatum(textdatum_t::middle_center);
      d->setTextColor(sel ? COL_TEXT : COL_DIM);
      d->drawString(g_fm7Cycles[idx].name, rr.x + ox + rr.w / 2, rr.y + rr.h / 2 + 1);
    }
  }

  bool hasSel = g_fm7CycleCount > 0 &&
                cycleLibSel < g_fm7CycleCount &&
                g_fm7Cycles[cycleLibSel].type == cycleLibType;
  drawButton(d, {16, 414, 148, 56}, ox, "ADD", COL_START, ID_LIB_ADD,
             &fonts::FreeSansBold12pt7b, g_fm7CycleCount < FM7_MAX_CYCLE_LIBRARY);
  drawButton(d, {176, 414, 148, 56}, ox, "DELETE", RGB565(120, 40, 40), ID_LIB_DEL,
             &fonts::FreeSansBold12pt7b, hasSel);
  drawButton(d, {336, 414, 148, 56}, ox, "EDIT", COL_ACCENT, ID_LIB_EDIT,
             &fonts::FreeSansBold12pt7b, hasSel);
  drawButton(d, {500, 414, 136, 56}, ox, "UP", COL_PANEL_HI, ID_LIB_UP,
             &fonts::FreeSansBold12pt7b, cycleLibScroll > 0);
  drawButton(d, {648, 414, 136, 56}, ox, "DOWN", COL_PANEL_HI, ID_LIB_DN,
             &fonts::FreeSansBold12pt7b, cycleLibScroll + 5 < cycleTypeCount(cycleLibType));
  if (legacyCyclesUnavailable) {
    label9(d, 784 + ox, 122, "OLD CUSTOM CYCLES NOT SAVED - RECREATE THEM",
           COL_WARN, textdatum_t::middle_right);
  }
}

// ----------------------------------------------------------- settings frame
static void drawSettingsFrame(lgfx::LovyanGFX *d, int ox) {
  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString("SETTINGS", SCR_W / 2 + ox, R_T_BACK.y + R_T_BACK.h / 2 + 1);

  drawParamRow(d, setRow(0), ox, "BRIGHTNESS", String(brightnessPct) + " %", ID_SET_BASE + 0);
  drawParamRow(d, setRow(1), ox, "TEMPERATURE UNITS",
               useFahrenheit ? "FAHRENHEIT" : "CELSIUS", ID_SET_BASE + 2);
  drawParamRow(d, setRow(2), ox, "KEY BEEP", keyBeep ? "ON" : "OFF", ID_SET_BASE + 4);

  drawButton(d, Rect{16, 348, 768, 54}, ox, "DIAGNOSTICS",
             COL_PANEL_HI, ID_DIAGNOSTICS, &fonts::FreeSansBold12pt7b);
}

static void drawDiagnosticsFrame(lgfx::LovyanGFX *d, int ox) {
  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString("DIAGNOSTICS", SCR_W / 2 + ox, R_T_BACK.y + R_T_BACK.h / 2 + 1);
  label9(d, 16 + ox, 148, "SIMULATED SIGNALS ONLY - CLEARED ON EXIT", COL_WARN);
  for (int i = 0; i < 12; i++) {
    bool on = sim.diagnosticOutputs() & (1u << i);
    drawButton(d, diagnosticOutputRect(i), ox, kDiagnosticOutputs[i],
               on ? COL_GOOD : COL_PANEL_HI, ID_DIAG_OUTPUT_BASE + i,
               &fonts::FreeSansBold9pt7b);
  }
  label9(d, 16 + ox, 350, "SIMULATOR INPUT STATUS", COL_DIM);
  for (int i = 0; i < 6; i++)
    drawChip(d, diagnosticInputRect(i), ox, kDiagnosticInputs[i],
             (sim.st.inputs & (1u << i)) != 0, COL_GOOD);
}

static void drawBluetoothFrame(lgfx::LovyanGFX *d, int ox) {
  drawButton(d, R_T_BACK, ox, "BACK", COL_PANEL_HI, ID_BACK, &fonts::FreeSansBold12pt7b);
  d->setFont(&fonts::FreeSansBold18pt7b);
  d->setTextDatum(textdatum_t::middle_center);
  d->setTextColor(COL_TEXT);
  d->drawString("BLUETOOTH", SCR_W / 2 + ox, R_T_BACK.y + R_T_BACK.h / 2 + 1);

  bool alpha = bluetoothMode >= 6;
  uint8_t group = alpha ? bluetoothMode - 5 : bluetoothMode;
  drawParamRow(d, setRow(0), ox, "ROLE",
               bluetoothLoadError ? "UNKNOWN" : (alpha ? "ALPHA" : "BETA"), ID_BT_ROLE_BASE);
  drawParamRow(d, setRow(1), ox, "NUMBER",
               bluetoothLoadError ? String("--") : String(group), ID_BT_GROUP_BASE);

  Fm7BluetoothStatus bt{};
  if (bluetoothReady) fm7BluetoothGetStatus(bt);
  const char *identifier = bluetoothReady && !bluetoothLoadError ? bt.identifier : "UNAVAILABLE";
  panel(d, Rect{16, 280, 768, 58}, ox, COL_PANEL, COL_EDGE);
  label9(d, 32 + ox, 309, "MACHINE ID", COL_DIM);
  d->setFont(&fonts::FreeSansBold12pt7b);
  d->setTextDatum(textdatum_t::middle_right);
  d->setTextColor(COL_TEXT);
  d->drawString(identifier, 760 + ox, 309);

  const char *message = "BLUETOOTH UNAVAILABLE";
  if (bluetoothReady && !bluetoothLoadError) {
    switch (bt.state) {
      case Fm7BluetoothState::Disabled: message = "BETA 0 - SYNC DISABLED"; break;
      case Fm7BluetoothState::Starting: message = "STARTING"; break;
      case Fm7BluetoothState::Advertising: message = "ALPHA READY"; break;
      case Fm7BluetoothState::Searching: message = "SEARCHING FOR ALPHA"; break;
      case Fm7BluetoothState::NeedPin: message = "ALPHA FOUND - ENTER PIN"; break;
      case Fm7BluetoothState::Connecting: message = "CONNECTING"; break;
      case Fm7BluetoothState::Synced: message = "PROGRAMS SYNCED"; break;
      case Fm7BluetoothState::UpdatePending: message = "UPDATE WAITING FOR IDLE"; break;
      case Fm7BluetoothState::Conflict: message = "MULTIPLE ALPHAS - CHECK NUMBER"; break;
      case Fm7BluetoothState::Retrying: message = "SYNC FAILED - RETRYING"; break;
      case Fm7BluetoothState::Error: message = "BLUETOOTH ERROR"; break;
    }
  }
  label9(d, SCR_W / 2 + ox, 350, message,
         bt.state == Fm7BluetoothState::Error || bt.state == Fm7BluetoothState::Conflict
           ? COL_BAD : COL_DIM, textdatum_t::middle_center);
  if (alpha && bluetoothReady) {
    char pin[32];
    snprintf(pin, sizeof(pin), "ALPHA PIN: %06lu", static_cast<unsigned long>(bt.alphaPin));
    label9(d, SCR_W / 2 + ox, 375, pin, COL_ACCENT, textdatum_t::middle_center);
    label9(d, 24 + ox, 403, "LINKED BETAS:", COL_DIM);
    int start = bluetoothPeerPage * 3;
    for (int i = 0; i < 3 && start + i < bt.betaCount; ++i)
      label9(d, 205 + i * 190 + ox, 403, bt.betas[start + i], COL_TEXT);
    drawButton(d, {16, 422, 148, 42}, ox, "PREV", COL_PANEL_HI,
               ID_BT_PEER_PREV, &fonts::FreeSansBold9pt7b, bluetoothPeerPage > 0);
    drawButton(d, {176, 422, 148, 42}, ox, "NEXT", COL_PANEL_HI,
               ID_BT_PEER_NEXT, &fonts::FreeSansBold9pt7b,
               (bluetoothPeerPage + 1) * 3 < bt.betaCount);
  } else if (bluetoothReady) {
    if (bt.alpha[0]) label9(d, SCR_W / 2 + ox, 375, bt.alpha, COL_TEXT,
                            textdatum_t::middle_center);
    drawButton(d, {120, 405, 240, 56}, ox, "ENTER PIN", COL_ACCENT, ID_BT_PIN,
               &fonts::FreeSansBold12pt7b, bt.state == Fm7BluetoothState::NeedPin);
    drawButton(d, {440, 405, 240, 56}, ox, "CHANGE ALPHA", COL_PANEL_HI, ID_BT_FORGET,
               &fonts::FreeSansBold12pt7b, bluetoothMode > 0 && bluetoothMode <= 5);
  }
  if (bluetoothStorageError)
    label9(d, SCR_W / 2 + ox, 455,
           bluetoothLoadError ? "STORAGE ERROR - SETTINGS LOCKED" : "SAVE FAILED - TRY AGAIN",
           COL_BAD, textdatum_t::middle_center);
}

// -------------------------------------------------------------- compositing
static void drawFrame(lgfx::LovyanGFX *d, int8_t f, int ox) {
  switch (f) {
    case F_IDLE:     drawIdleFrame(d, ox); break;
    case F_RUN:      drawRunFrame(d, ox); break;
    case F_DONE:     drawDoneFrame(d, ox); break;
    case F_MENU:     drawMenuFrame(d, ox); break;
    case F_PROG:     drawProgFrame(d, ox); break;
    case F_SETTINGS: drawSettingsFrame(d, ox); break;
    case F_CYCLE:    drawCycleFrame(d, ox); break;
    case F_CYCLES:   drawCycleLibraryFrame(d, ox); break;
    case F_DIAGNOSTICS: drawDiagnosticsFrame(d, ox); break;
    case F_BLUETOOTH: drawBluetoothFrame(d, ox); break;
  }
}

static int8_t frameForState() {
  switch (ST().state) {
    case S_RUN: case S_PAUSED: case S_ALARM: return F_RUN;
    case S_DONE: return F_DONE;
    default: return (menuTarget >= 0) ? menuTarget : F_IDLE;
  }
}

static void drawScreen(float dt) {
  static bool libraryFrameReady = false;
  static bool libraryFeedbackPending = false;
  static bool shownProgramStorageError = false;
  static bool shownCheckpointStorageError = false;
  static bool shownProgramSavePending = false;

  // machine activity closes menus
  if (ST().state != S_IDLE) {
    menuTarget = -1;
    sim.clearDiagnosticOutputs();
  }

  int8_t want = frameForState();
  if (want != curFrame && trans >= 1.0f) {
    prevFrame = curFrame;
    curFrame = want;
    trans = 0;
    transDir = (want > prevFrame) ? -1 : 1;
  }
  if (trans < 1.0f) {
    trans += dt / 0.28f;
    if (trans > 1) trans = 1;
  }

  smRpm.to(VW().rpm_actual, dt);
  smTemp.to(VW().temp_actual, dt);
  smLevel.to(VW().level_actual, dt);
  smProgress.to(ST().progress_pct / 100.0f, dt, 4.0f);
  for (float &l : btnLit) { l -= dt * 4.0f; if (l < 0) l = 0; }

  bool librarySettled = curFrame == F_CYCLES && want == F_CYCLES &&
                        trans >= 1.0f && !recoveryPending && nameTarget == NAME_NONE;
  bool headerChanged = shownProgramStorageError != programStorageError ||
                       shownCheckpointStorageError != checkpointStorageError ||
                       shownProgramSavePending != programSave.pending();
  bool libraryFeedback = btnLit[ID_BACK] > 0;
  for (int id = ID_LIB_UP; id <= ID_LIB_EDIT; id++)
    libraryFeedback = libraryFeedback || btnLit[id] > 0;
  bool partialLibrary = librarySettled && libraryFrameReady;
  if (partialLibrary && !displayDirty && !headerChanged &&
      !(libraryFeedbackPending && !libraryFeedback)) return;

  if (librarySettled)
    libraryFeedbackPending = libraryFeedback;
  else
    libraryFeedbackPending = false;

  lgfx::LovyanGFX *d = D();
  d->fillRect(0, HDR_H, SCR_W, SCR_H - HDR_H, COL_BG);

  if (recoveryPending) {
    drawRecovery(d);
  } else if (trans < 1.0f) {
    float e = easeSmooth(trans);
    drawFrame(d, prevFrame, (int)(transDir * e * SCR_W));
    drawFrame(d, curFrame, (int)(transDir * (e - 1.0f) * SCR_W));
  } else {
    drawFrame(d, curFrame, 0);
  }

  drawHeader(d);
  if (nameTarget != NAME_NONE) drawNameKeyboard(d);
  if (useCanvas && partialLibrary) {
    gfx.setClipRect(16, 140, 768, 330);
    canvas.pushSprite(0, 0);
    if (headerChanged) {
      gfx.setClipRect(0, 0, SCR_W, HDR_H);
      canvas.pushSprite(0, 0);
    }
    gfx.clearClipRect();
  } else if (useCanvas) {
    canvas.pushSprite(0, 0);
  }
  libraryFrameReady = librarySettled;
  shownProgramStorageError = programStorageError;
  shownCheckpointStorageError = checkpointStorageError;
  shownProgramSavePending = programSave.pending();
  displayDirty = false;
}

// ------------------------------------------------------------------- editing
static int adjustStepValue(int current, int delta, int minimum, int maximum) {
  if (current > maximum && delta > 0) return current;
  int value = current + delta;
  if (value < minimum) return minimum;
  if (current <= maximum && value > maximum) return maximum;
  return value;
}

static void editStepParam(int row, int dir, int multiplier) {
  Fm7CycleDef &c = g_fm7Cycles[editCycleIdx % kFm7CycleCount];
  Fm7StepDef &s = c.steps[editStep];
  if (cycleParamPage == 1) {
    const int delta = dir * multiplier;
    switch (row) {
      case 0:
        s.rpm = adjustStepValue(s.rpm, delta, 0,
                               c.type == CY_SPIN ? FM7_MAX_SPIN_RPM : FM7_MAX_AGITATION_RPM);
        break;
      case 1:
        s.forward_secs = s.forward_secs == UINT16_MAX
                           ? (dir < 0 ? FM7_MAX_STEP_SECS : UINT16_MAX)
                           : adjustStepValue(s.forward_secs, delta, 0, FM7_MAX_STEP_SECS);
        break;
      case 2:
        s.reverse_secs = adjustStepValue(s.reverse_secs, delta, 0, FM7_MAX_STEP_SECS);
        break;
      case 3:
        s.stop_secs = adjustStepValue(s.stop_secs, delta, FM7_MIN_STOP_SECS, FM7_MAX_STEP_SECS);
        break;
    }
    return;
  }
  switch (row) {
    case 0: s.fill ^= FILL_COLD; break;
    case 1: s.fill ^= FILL_HOT; break;
    case 2: s.drain = !s.drain; break;
    case 3: { int v = s.chem + dir; s.chem = v < 0 ? 0 : (v > 4 ? 4 : v); } break;
    case 4: s.end_type = (s.end_type == END_TIME) ? END_LEVEL : END_TIME; break;
    case 5:
      if (s.end_type == END_TIME) {
        s.secs = adjustStepValue(s.secs, dir * multiplier, 1, FM7_MAX_STEP_SECS);
      } else {
        s.level_cm = adjustStepValue(s.level_cm, dir * multiplier, 0, 30);
      }
      break;
  }
}

static void editSettings(int row, int dir) {
  switch (row) {
    case 0:
      brightnessPct += dir * 10;
      if (brightnessPct < 20) brightnessPct = 20;
      if (brightnessPct > 100) brightnessPct = 100;
      gfx.setBrightness((uint8_t)(brightnessPct * 255 / 100));
      break;
    case 1: useFahrenheit = !useFahrenheit; break;
    case 2: keyBeep = !keyBeep; break;
  }
}

static void clampProgView(const Fm7ProgramDef &p) {
  if (progSel >= p.count) progSel = p.count - 1;
  if (progSel < 0) progSel = 0;
  int maxScroll = p.count > PROG_VIS_ROWS ? p.count - PROG_VIS_ROWS : 0;
  if (progScroll > maxScroll) progScroll = maxScroll;
  if (progScroll < 0) progScroll = 0;
  if (progSel < progScroll) progScroll = progSel;
  if (progSel >= progScroll + PROG_VIS_ROWS) progScroll = progSel - PROG_VIS_ROWS + 1;
}

// -------------------------------------------------------------- interaction
static int hitTest(int x, int y) {
  if (recoveryPending) {
    if (R_DISCARD.contains(x, y)) return ID_DISCARD;
    if (recoveryValid && R_RECOVER.contains(x, y)) return ID_RECOVER;
    return -1;
  }
  if (nameTarget != NAME_NONE) {
    if (Rect{30, 422, 180, 44}.contains(x, y)) return ID_NAME_BACKSPACE;
    if (Rect{310, 422, 180, 44}.contains(x, y)) return ID_NAME_CANCEL;
    if (Rect{590, 422, 180, 44}.contains(x, y)) return ID_NAME_SAVE;
    for (uint8_t i = 0; i < 40; i++) {
      Rect r = {30 + (i % 8) * 92, 174 + (i / 8) * 48, 84, 42};
      if (r.contains(x, y)) return ID_KB_BASE + i;
    }
    return -1;
  }

  if (R_SIMCHIP.contains(x, y)) return ID_SIM;

  switch (curFrame) {
    case F_IDLE:
      if (R_I_START.contains(x, y)) return ID_START;
      if (R_I_PREV.contains(x, y)) return ID_PREV;
      if (R_I_NEXT.contains(x, y)) return ID_NEXT;
      if (R_I_MENU.contains(x, y)) return ID_MENU;
      break;
    case F_RUN:
      if (R_R_PAUSE.contains(x, y)) return ID_PAUSE;
      if (R_R_STOP.contains(x, y)) return ID_STOP;
      if (R_R_ADV.contains(x, y)) return ID_ADVANCE;
      break;
    case F_DONE:
      if (R_D_FINISH.contains(x, y)) return ID_FINISH;
      break;
    case F_MENU:
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      if (R_M_PROG.contains(x, y)) return ID_M_PROG;
      if (R_M_CYC.contains(x, y)) return ID_M_CYC;
      if (R_M_SET.contains(x, y)) return ID_M_SET;
      if (R_M_BT.contains(x, y)) return ID_M_BT;
      break;
    case F_PROG: {
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      if (R_P_PREV.contains(x, y)) return ID_P_PREV;
      if (R_P_NEXT.contains(x, y)) return ID_P_NEXT;
      if (R_P_SCRUP.contains(x, y)) return ID_SCROLL_UP;
      if (R_P_SCRDN.contains(x, y)) return ID_SCROLL_DN;
      if (Rect{140, 76, 588, 54}.contains(x, y)) return ID_P_RENAME;
      for (int r = 0; r < PROG_VIS_ROWS; r++)
        if (progRow(r).contains(x, y)) return ID_ROW_BASE + r;
      for (int i = 0; i < 5; i++)
        if (progBtn(i).contains(x, y)) return ID_CYC_PREV + i;
      break;
    }
    case F_CYCLE: {
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      if (R_C_SPREV.contains(x, y)) return ID_STEP_PREV;
      if (R_C_SNEXT.contains(x, y)) return ID_STEP_NEXT;
      if (R_C_SADD.contains(x, y)) return ID_STEP_ADD;
      if (R_C_SDEL.contains(x, y)) return ID_STEP_DEL;
      if (R_C_PARAM_PAGE.contains(x, y)) return ID_STEP_PARAM_PAGE;
      Fm7CycleDef &c = g_fm7Cycles[editCycleIdx];
      for (uint8_t i = 0; i < c.step_count; i++)
        if (cycStepRow(i).contains(x, y))
          return ID_STEP_TAB_BASE + i;
      for (uint8_t i = 0; i < c.step_count; i++)
        if (Rect{16 + i * 78, 132, 72, 34}.contains(x, y))
          return ID_STEP_TAB_BASE + i;
      for (int i = 0; i < (cycleParamPage == 0 ? 6 : 4); i++) {
        Rect r = cycRow(i);
        if (rowMinus(r).contains(x, y)) return ID_SP_BASE + i * 2;
        if (rowPlus(r).contains(x, y)) return ID_SP_BASE + i * 2 + 1;
      }
      break;
    }
    case F_CYCLES: {
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      static const uint8_t types[] = {CY_PREWASH, CY_WASH, CY_RINSE, CY_SPIN, CY_UNROLL};
      for (int col = 0; col < 5; col++) {
        Rect cr = {16 + col * 154, 140, 146, 34};
        if (cr.contains(x, y)) return ID_LIB_TYPE_BASE + col;
        for (int row = 0; row < 5; row++) {
          int idx = visibleCycleIndex(types[col], row);
          if (idx < 0) break;
          if (libRow(col, row).contains(x, y)) return ID_LIB_ROW_BASE + idx;
        }
      }
      if (Rect{16, 414, 148, 56}.contains(x, y)) return ID_LIB_ADD;
      if (Rect{176, 414, 148, 56}.contains(x, y)) return ID_LIB_DEL;
      if (Rect{336, 414, 148, 56}.contains(x, y)) return ID_LIB_EDIT;
      if (Rect{500, 414, 136, 56}.contains(x, y)) return ID_LIB_UP;
      if (Rect{648, 414, 136, 56}.contains(x, y)) return ID_LIB_DN;
      break;
    }
    case F_SETTINGS: {
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      if (Rect{16, 348, 768, 54}.contains(x, y)) return ID_DIAGNOSTICS;
      for (int i = 0; i < 3; i++) {
        Rect r = setRow(i);
        if (rowMinus(r).contains(x, y)) return ID_SET_BASE + i * 2;
        if (rowPlus(r).contains(x, y)) return ID_SET_BASE + i * 2 + 1;
      }
      break;
    }
    case F_DIAGNOSTICS:
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      for (int i = 0; i < 12; i++)
        if (diagnosticOutputRect(i).contains(x, y)) return ID_DIAG_OUTPUT_BASE + i;
      break;
    case F_BLUETOOTH:
      if (R_T_BACK.contains(x, y)) return ID_BACK;
      if (Rect{120, 405, 240, 56}.contains(x, y) && bluetoothMode > 0 &&
          bluetoothMode <= 5 && bluetoothReady) {
        Fm7BluetoothStatus bt{};
        fm7BluetoothGetStatus(bt);
        if (bt.state == Fm7BluetoothState::NeedPin) return ID_BT_PIN;
      }
      if (Rect{440, 405, 240, 56}.contains(x, y) && bluetoothMode > 0 &&
          bluetoothMode <= 5 && bluetoothReady) return ID_BT_FORGET;
      if (bluetoothMode >= 6) {
        if (Rect{16, 422, 148, 42}.contains(x, y)) return ID_BT_PEER_PREV;
        if (Rect{176, 422, 148, 42}.contains(x, y)) return ID_BT_PEER_NEXT;
      }
      for (int i = 0; i < 2; i++) {
        Rect r = setRow(i);
        if (rowMinus(r).contains(x, y)) return ID_BT_ROLE_BASE + i * 2;
        if (rowPlus(r).contains(x, y)) return ID_BT_ROLE_BASE + i * 2 + 1;
      }
      break;
  }
  return -1;
}

static bool repeatable(int id) {
  return id == ID_PREV || id == ID_NEXT ||
         id == ID_SET_BASE || id == ID_SET_BASE + 1 ||       // brightness
         id == ID_SCROLL_UP || id == ID_SCROLL_DN ||
         (id >= ID_SP_BASE && id < ID_SP_BASE + 12 &&
          (cycleParamPage == 1 || id >= ID_SP_BASE + 10));
}

static void activate(int id, int multiplier = 1) {
  if (id < 0 || id >= ID_COUNT) return;
  btnLit[id] = 1.0f;

  switch (id) {
    // ---- name keyboard
    case ID_NAME_BACKSPACE: {
      size_t n = strlen(nameBuffer);
      if (n) nameBuffer[n - 1] = 0;
      break;
    }
    case ID_NAME_CANCEL:
      nameTarget = NAME_NONE;
      break;
    case ID_NAME_SAVE:
      if (nameTarget == NAME_BT_PIN) {
        if (strlen(nameBuffer) != 6 || !bluetoothReady ||
            !fm7BluetoothSubmitPin(static_cast<uint32_t>(strtoul(nameBuffer, nullptr, 10)))) {
          bluetoothPinError = true;
          break;
        }
        nameTarget = NAME_NONE;
        bluetoothPinError = false;
        break;
      }
      if (nameTarget == NAME_PROGRAM) programSave.markDirty();
      saveName(nameTarget);
      break;
    case ID_P_RENAME:
      startNameEdit(NAME_PROGRAM);
      break;

    // ---- machine control
    case ID_RECOVER:
      if (recoveryValid && sim.restoreCheckpoint(recoveryCheckpoint.sim)) {
        recoveryPending = false;
        lastCheckpoint = recoveryCheckpoint.sim;
        lastCheckpointMs = millis();
        checkpointStorageError = false;
      } else {
        recoveryValid = false;
        checkpointStorageError = true;
        Serial.println("Wash checkpoint could not be restored");
      }
      break;
    case ID_DISCARD:
      if (eraseSimCheckpoint()) recoveryPending = false;
      break;
    case ID_START:
      if (!programStorageError && !checkpointStorageError) machineCmd(C_START);
      break;
    case ID_PAUSE:
      if (ST().state == S_ALARM) machineCmd(C_CLEAR_ALARM);
      else if (ST().state == S_PAUSED) {
        if (!checkpointStorageError) machineCmd(C_START);
      }
      else machineCmd(C_PAUSE);
      break;
    case ID_STOP:    machineCmd(C_STOP); break;
    case ID_ADVANCE: machineCmd(C_ADVANCE); break;
    case ID_FINISH:  machineCmd(C_STOP); break;
    case ID_PREV: {
      int p = ST().program - 1; if (p < 1) p = kFm7ProgramCount;
      machineCmd(C_SELECT_PROG, (uint8_t)p);
      break;
    }
    case ID_NEXT: {
      int p = ST().program + 1; if (p > kFm7ProgramCount) p = 1;
      machineCmd(C_SELECT_PROG, (uint8_t)p);
      break;
    }
    case ID_SIM: {   // inject a demo fault (onboard sim only)
      if (linkUp) break;
      static uint8_t next = 0;
      static const uint8_t faults[] = {A_LEVEL, A_VFD, A_DOOR, A_DRAIN};
      sim.injectAlarm(faults[next++ % 4]);
      break;
    }

    // ---- navigation
    case ID_MENU:   menuTarget = F_MENU; break;
    case ID_M_PROG:
      editProg = ST().program - 1;
      progSel = 0; progScroll = 0;
      menuTarget = F_PROG;
      break;
    case ID_M_CYC:
      cycleLibSel = 0;
      cycleLibScroll = 0;
      if (g_fm7CycleCount) cycleLibType = g_fm7Cycles[0].type;
      menuTarget = F_CYCLES;
      break;
    case ID_M_SET:  menuTarget = F_SETTINGS; break;
    case ID_M_BT:   menuTarget = F_BLUETOOTH; break;
    case ID_DIAGNOSTICS: menuTarget = F_DIAGNOSTICS; break;
    case ID_BT_PIN:
      nameTarget = NAME_BT_PIN;
      nameBuffer[0] = 0;
      bluetoothPinError = false;
      break;
    case ID_BT_FORGET:
      if (bluetoothReady) fm7BluetoothForgetAlpha();
      break;
    case ID_BT_PEER_PREV:
      if (bluetoothPeerPage > 0) --bluetoothPeerPage;
      break;
    case ID_BT_PEER_NEXT:
      if (bluetoothReady) {
        Fm7BluetoothStatus bt{};
        fm7BluetoothGetStatus(bt);
        if ((bluetoothPeerPage + 1) * 3 < bt.betaCount) ++bluetoothPeerPage;
      }
      break;
    case ID_BACK:
      if (curFrame == F_DIAGNOSTICS) {
        sim.clearDiagnosticOutputs();
        menuTarget = F_SETTINGS;
      } else if (curFrame == F_CYCLE) menuTarget = cycleEditorReturn;
      else if (curFrame == F_CYCLES || curFrame == F_PROG) {
        if (programSave.saveIfNeeded(saveProgramTables)) menuTarget = F_MENU;
      } else if (curFrame == F_SETTINGS || curFrame == F_BLUETOOTH)
        menuTarget = F_MENU;
      else menuTarget = -1;
      break;

    // ---- program setup
    case ID_P_PREV:
      editProg = (editProg + kFm7ProgramCount - 1) % kFm7ProgramCount;
      progSel = 0; progScroll = 0;
      break;
    case ID_P_NEXT:
      editProg = (editProg + 1) % kFm7ProgramCount;
      progSel = 0; progScroll = 0;
      break;
    case ID_SCROLL_UP: progScroll--; clampProgView(g_fm7Programs[editProg]); break;
    case ID_SCROLL_DN: progScroll++; clampProgView(g_fm7Programs[editProg]); break;
    case ID_CYC_PREV: case ID_CYC_NEXT: {
      Fm7ProgramDef &p = g_fm7Programs[editProg];
      if (p.count) {
        int d = (id == ID_CYC_NEXT) ? 1 : -1;
        p.cycles[progSel] = nextCycleIndex(p.cycles[progSel], d);
      }
      break;
    }
    case ID_CYC_ADD: {
      Fm7ProgramDef &p = g_fm7Programs[editProg];
      if (p.count < FM7_MAX_CYCLES) {
        // insert after the selection (or at 0 when empty)
        int at = p.count ? progSel + 1 : 0;
        for (int i = p.count; i > at; i--) p.cycles[i] = p.cycles[i - 1];
        p.cycles[at] = p.count ? p.cycles[progSel] : 1;   // default WASH 1
        p.count++;
        progSel = at;
        clampProgView(p);
      }
      break;
    }
    case ID_CYC_DEL: {
      Fm7ProgramDef &p = g_fm7Programs[editProg];
      if (p.count) {
        for (int i = progSel; i < p.count - 1; i++) p.cycles[i] = p.cycles[i + 1];
        p.count--;
        clampProgView(p);
      }
      break;
    }
    case ID_CYC_EDIT: {
      Fm7ProgramDef &p = g_fm7Programs[editProg];
      if (p.count) {
        editCycleIdx = p.cycles[progSel] % kFm7CycleCount;
        editStep = 0;
        cycleParamPage = 0;
        cycleEditorReturn = F_PROG;
        menuTarget = F_CYCLE;
      }
      break;
    }

    // ---- cycle library
    case ID_LIB_UP:
      if (cycleLibScroll > 0) cycleLibScroll--;
      break;
    case ID_LIB_DN:
      if (cycleLibScroll + 5 < cycleTypeCount(cycleLibType)) cycleLibScroll++;
      break;
    case ID_LIB_ADD: {
      if (g_fm7CycleCount < FM7_MAX_CYCLE_LIBRARY) {
        uint8_t idx = g_fm7CycleCount++;
        Fm7CycleDef &c = g_fm7Cycles[idx];
        c.type = cycleLibType;
        c.step_count = 1;
        c.steps[0] = {0, 0, 0, END_TIME, 0, 10, 0};
        for (uint8_t s = 1; s < FM7_MAX_STEPS; s++)
          c.steps[s] = {0, 0, 0, END_TIME, 0, 0, 0};
        cycleLibSel = idx;
        int count = cycleTypeCount(cycleLibType);
        cycleLibScroll = count > 5 ? count - 5 : 0;
        refreshCycleNames();
      }
      break;
    }
    case ID_LIB_DEL: {
      if (g_fm7CycleCount > 0 && cycleLibSel < g_fm7CycleCount) {
        uint8_t removed = cycleLibSel;
        for (uint8_t i = removed; i + 1 < g_fm7CycleCount; i++)
          g_fm7Cycles[i] = g_fm7Cycles[i + 1];
        g_fm7CycleCount--;
        g_fm7Cycles[g_fm7CycleCount] = {};

        for (uint8_t p = 0; p < kFm7ProgramCount; p++) {
          Fm7ProgramDef &pd = g_fm7Programs[p];
          uint8_t out = 0;
          for (uint8_t i = 0; i < pd.count; i++) {
            if (pd.cycles[i] == removed) continue;
            if (pd.cycles[i] > removed) pd.cycles[i]--;
            pd.cycles[out++] = pd.cycles[i];
          }
          pd.count = out;
        }
        if (cycleLibSel >= g_fm7CycleCount) cycleLibSel = g_fm7CycleCount ? g_fm7CycleCount - 1 : 0;
        int count = cycleTypeCount(cycleLibType);
        if (cycleLibScroll > count - 5) cycleLibScroll = count > 5 ? count - 5 : 0;
        refreshCycleNames();
      }
      break;
    }
    case ID_LIB_EDIT:
      if (g_fm7CycleCount > 0) {
        editCycleIdx = cycleLibSel;
        editStep = 0;
        cycleParamPage = 0;
        cycleEditorReturn = F_CYCLES;
        menuTarget = F_CYCLE;
      }
      break;
    // ---- step editor
    case ID_STEP_PREV: if (editStep > 0) editStep--; break;
    case ID_STEP_NEXT:
      if (editStep < g_fm7Cycles[editCycleIdx].step_count - 1) editStep++;
      break;
    case ID_STEP_PARAM_PAGE:
      cycleParamPage = 1 - cycleParamPage;
      break;
    case ID_STEP_ADD: {
      Fm7CycleDef &c = g_fm7Cycles[editCycleIdx % kFm7CycleCount];
      if (c.step_count < FM7_MAX_STEPS) {
        for (int i = c.step_count; i > editStep + 1; i--) c.steps[i] = c.steps[i - 1];
        c.steps[editStep + 1] = c.steps[editStep];   // duplicate current step
        c.step_count++;
        editStep++;
      }
      break;
    }
    case ID_STEP_DEL: {
      Fm7CycleDef &c = g_fm7Cycles[editCycleIdx % kFm7CycleCount];
      if (c.step_count > 1) {
        for (int i = editStep; i < c.step_count - 1; i++) c.steps[i] = c.steps[i + 1];
        c.step_count--;
        if (editStep >= c.step_count) editStep = c.step_count - 1;
      }
      break;
    }

    default:
      if (id == ID_BT_ROLE_BASE || id == ID_BT_ROLE_BASE + 1) {
        uint8_t group = bluetoothMode >= 6 ? bluetoothMode - 5 : bluetoothMode;
        uint8_t mode = bluetoothMode >= 6 ? group : 5 + (group ? group : 1);
        saveBluetoothMode(mode);
      } else if (id == ID_BT_GROUP_BASE || id == ID_BT_GROUP_BASE + 1) {
        bool alpha = bluetoothMode >= 6;
        int group = alpha ? bluetoothMode - 5 : bluetoothMode;
        group += id == ID_BT_GROUP_BASE ? -1 : 1;
        if (group >= (alpha ? 1 : 0) && group <= 5)
          saveBluetoothMode((uint8_t)(alpha ? group + 5 : group));
      } else if (id >= ID_DIAG_OUTPUT_BASE && id < ID_DIAG_OUTPUT_BASE + 12) {
        sim.toggleDiagnosticOutput((uint8_t)(id - ID_DIAG_OUTPUT_BASE));
      } else if (id >= ID_LIB_ROW_BASE && id < ID_LIB_ROW_BASE + FM7_MAX_CYCLE_LIBRARY) {
        int idx = id - ID_LIB_ROW_BASE;
        if (idx < g_fm7CycleCount) {
          cycleLibSel = idx;
          if (cycleLibType != g_fm7Cycles[idx].type) {
            cycleLibType = g_fm7Cycles[idx].type;
            cycleLibScroll = 0;
          }
        }
      } else if (id >= ID_LIB_TYPE_BASE && id < ID_LIB_TYPE_BASE + 5) {
        static const uint8_t types[] = {CY_PREWASH, CY_WASH, CY_RINSE, CY_SPIN, CY_UNROLL};
        cycleLibType = types[id - ID_LIB_TYPE_BASE];
        cycleLibScroll = 0;
        cycleLibSel = 0;
        for (uint8_t i = 0; i < g_fm7CycleCount; i++)
          if (g_fm7Cycles[i].type == cycleLibType) { cycleLibSel = i; break; }
      } else if (id >= ID_KB_BASE && id < ID_KB_BASE + 40) {
        static const char chars[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-. ";
        size_t n = strlen(nameBuffer);
        int index = id - ID_KB_BASE;
        bool validPinChar = nameTarget != NAME_BT_PIN || (index >= 26 && index < 36 && n < 6);
        if (validPinChar && n < sizeof(nameBuffer) - 1) {
          nameBuffer[n] = chars[index];
          nameBuffer[n + 1] = 0;
          bluetoothPinError = false;
        }
      } else if (id >= ID_STEP_TAB_BASE && id < ID_STEP_TAB_BASE + FM7_MAX_STEPS) {
        int tab = id - ID_STEP_TAB_BASE;
        Fm7CycleDef &c = g_fm7Cycles[editCycleIdx];
        if (tab < c.step_count) editStep = tab;
      } else if (id >= ID_ROW_BASE && id < ID_ROW_BASE + PROG_VIS_ROWS) {
        int idx = progScroll + (id - ID_ROW_BASE);
        if (idx < g_fm7Programs[editProg].count) progSel = idx;
      } else if (id >= ID_SP_BASE && id < ID_SP_BASE + 12) {
        int rel = id - ID_SP_BASE;
        editStepParam(rel / 2, (rel & 1) ? +1 : -1, multiplier);
      } else if (id >= ID_SET_BASE && id < ID_SET_BASE + 6) {
        int rel = id - ID_SET_BASE;
        editSettings(rel / 2, (rel & 1) ? +1 : -1);
      }
      break;
  }

  // table edits must be re-synced to the STM32 controller
  if ((id >= ID_CYC_PREV && id <= ID_CYC_DEL) ||
      id == ID_LIB_ADD || id == ID_LIB_DEL ||
      id == ID_STEP_ADD || id == ID_STEP_DEL ||
      (id >= ID_SP_BASE && id < ID_SP_BASE + 12)) {
    g_link.markDirty();
    programSave.markDirty();
  }
}

static void pollTouch() {
  static bool wasDown = false;
  static int heldId = -1;
  static uint32_t pressMs = 0, lastRepeat = 0;

  int32_t tx, ty;
  bool down = gfx.getTouch(&tx, &ty);
  uint32_t now = millis();

  if (down && !wasDown) {
    if (trans >= 1.0f) {                 // ignore touches mid-transition
      heldId = hitTest(tx, ty);
      if (heldId >= 0) {
        activate(heldId);
        displayDirty = true;
        pressMs = now;
        lastRepeat = now;
      }
    }
  } else if (down && heldId >= 0 && repeatable(heldId)) {
    if (now - pressMs > 450 && now - lastRepeat > 140) {
      if (hitTest(tx, ty) == heldId) {
        const uint32_t held = now - pressMs;
        activate(heldId, held > 4000 ? 20 : held > 2000 ? 5 : 1);
        displayDirty = true;
        lastRepeat = now;
      }
    }
  } else if (!down) {
    heldId = -1;
  }
  wasDown = down;
}

// -------------------------------------------------------------------- setup
void setup() {
  Serial.begin(115200);
  gfx.init();
  gfx.setRotation(0);
  gfx.setBrightness((uint8_t)(brightnessPct * 255 / 100));

  canvas.setPsram(true);
  canvas.setColorDepth(16);
  if (!canvas.createSprite(SCR_W, SCR_H)) {
    useCanvas = false;
    Serial.println("Sprite alloc failed, drawing direct");
  }

  sim.begin();
  if (kControllerLinkEnabled) g_link.begin();
  loadNames();
  loadProgramTables();
  loadBluetoothMode();
  if (!kControllerLinkEnabled) loadSimCheckpoint();
  fm7CaptureProgramTables(programTablesBuffer);
  if (!bluetoothLoadError)
    bluetoothReady = fm7BluetoothBegin(bluetoothMode, programTablesBuffer, !programLoadError);
  Serial.println("FM7 HMI " FW_VERSION " (standalone simulator)");
}

void loop() {
  static uint32_t lastMs = millis();
  uint32_t now = millis();
  float dt = (now - lastMs) / 1000.0f;
  lastMs = now;
  if (dt > 0.1f) dt = 0.1f;

  if (kControllerLinkEnabled) {
    g_link.poll();
    linkUp = g_link.up();
    if (linkUp) buildLinkView();
  }

  sim.update(dt);          // onboard sim stays warm as the fallback source
  serviceSimCheckpoint(now);
  serviceBluetoothUpdate();
  pollTouch();
  serviceSimCheckpoint(millis());
  drawScreen(dt);

  uint32_t elapsed = millis() - now;
  if (elapsed < 33) delay(33 - elapsed);
}
