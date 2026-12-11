// ---------------------------------------------------------------------------
// FM7 controller firmware -- NUCLEO-H563ZI (STM32H563ZIT6, 144-pin).
//
// Runs the same EL6-style executor as the HMI's onboard simulator
// (common/fm7_controller.h), so behavior is identical on either side of the
// link. The resulting output states are driven onto real pins (relay/SSR
// drivers), and inputs/analogs are read back and reported in every status
// frame. Physics stay bench-simulated (FLG_BENCH_SIM) until real sensors are
// wired and FM7_USE_REAL_* are enabled in fm7_io_pins.h.
//
// Link: USART2 (PD5 TX / PD6 RX) to the ESP32-S3 HMI at 115200 8N1.
// The HMI owns the program tables and syncs cycles/programs over the link;
// definitions are applied only while the machine is idle.
//
// Full wiring and I/O map: common/fm7_link.h and src/fm7_io_pins.h.
// ---------------------------------------------------------------------------
#include <Arduino.h>

#include "../../common/fm7_link.h"
#include "../../common/fm7_model.h"
#include "../../common/fm7_controller.h"
#include "fm7_io_pins.h"

// HardwareSerial constructor arguments: RX, TX.
HardwareSerial Link(PIN_LINK_RX, PIN_LINK_TX);

static Fm7Controller ctl;
static Fm7Parser parser;

static uint32_t lastUpdate = 0;
static uint32_t lastTransmit = 0;
static uint32_t lastByte = 0;
static uint32_t ledFlash = 0;
static uint8_t lastAlarm = A_NONE;

struct AlarmLogEntry {
  uint32_t ms;
  uint8_t alarm;
};
static AlarmLogEntry alarmLog[32];
static uint8_t alarmLogCount = 0;
static uint8_t alarmLogNext = 0;

static char terminalLine[64];
static uint8_t terminalLineLen = 0;

static const uint8_t kOutPins[12] = {
  PIN_OUT_FILL_COLD, PIN_OUT_FILL_HOT, PIN_OUT_DRAIN, PIN_OUT_DOOR_LOCK,
  PIN_OUT_CHEM1, PIN_OUT_CHEM2, PIN_OUT_CHEM3, PIN_OUT_CHEM4,
  PIN_OUT_MOTOR_FWD, PIN_OUT_MOTOR_REV, PIN_OUT_HEAT, PIN_OUT_BUZZER
};

static void sendFrame(uint8_t type, const void *payload, uint8_t length) {
  uint8_t frame[FM7L_MAX_PAYLOAD + 5];
  const size_t count = fm7l_encode(type, payload, length, frame);
  if (count) Link.write(frame, count);
}

static void sendAck(uint8_t command, uint8_t result) {
  const uint8_t acknowledgement[2] = {command, result};
  sendFrame(T_ACK, acknowledgement, sizeof(acknowledgement));
}

static const char *alarmName(uint8_t alarm) {
  static const char *names[] = {
    "NONE", "LEVEL SENSOR", "OVER TEMP", "TEMP WATCHDOG",
    "FILL WATCHDOG", "VFD FAULT", "DOOR FAULT",
    "DRAIN FAULT", "SERVICE DUE"
  };
  if (alarm < sizeof(names) / sizeof(names[0])) return names[alarm];
  return "UNKNOWN";
}

static void addAlarmLog(uint8_t alarm) {
  if (alarm == A_NONE) return;
  alarmLog[alarmLogNext] = {millis(), alarm};
  alarmLogNext = (alarmLogNext + 1) % 32;
  if (alarmLogCount < 32) alarmLogCount++;
  Serial.print("[ALARM ");
  Serial.print(millis());
  Serial.print(" ms] ");
  Serial.println(alarmName(alarm));
}

static void printAlarmLog() {
  Serial.print("ALARM LOG: ");
  Serial.print(alarmLogCount);
  Serial.println(" entries");
  if (alarmLogCount == 0) {
    Serial.println("(empty)");
    return;
  }
  uint8_t start = alarmLogCount < 32 ? 0 : alarmLogNext;
  for (uint8_t i = 0; i < alarmLogCount; i++) {
    uint8_t index = (start + i) % 32;
    Serial.print("  ");
    Serial.print(alarmLog[index].ms);
    Serial.print(" ms  ");
    Serial.println(alarmName(alarmLog[index].alarm));
  }
}

static void printStatus() {
  Serial.println("FM7 STATUS");
  Serial.print("  state=");
  Serial.print(ctl.st.state);
  Serial.print(" alarm=");
  Serial.print(alarmName(ctl.st.alarm));
  Serial.print(" program=");
  Serial.print(ctl.st.program);
  Serial.print(" cycle=");
  Serial.print(ctl.st.cycle_idx);
  Serial.print("/");
  Serial.print(ctl.st.cycle_total);
  Serial.print(" step=");
  Serial.print(ctl.st.step);
  Serial.print("/");
  Serial.println(ctl.st.step_total);
  Serial.print("  rpm=");
  Serial.print(ctl.st.rpm);
  Serial.print(" rpm target=");
  Serial.print(ctl.st.rpm_target);
  Serial.print(" level=");
  Serial.print(ctl.st.level_cm);
  Serial.print(" temp=");
  Serial.print(ctl.st.temp_f);
  Serial.print(" progress=");
  Serial.print(ctl.st.progress_pct);
  Serial.println("%");
  Serial.print("  outputs=0x");
  Serial.println(ctl.st.outputs, HEX);
  Serial.print("  inputs=0x");
  Serial.print(ctl.st.inputs, HEX);
  Serial.print(" level_raw=");
  Serial.print(ctl.st.level_raw);
  Serial.print(" temp_raw=");
  Serial.println(ctl.st.temp_raw);
}

static void printTerminalHelp() {
  Serial.println("FM7 TERMINAL COMMANDS");
  Serial.println("  help                 show commands");
  Serial.println("  status               print machine status");
  Serial.println("  start                start selected program");
  Serial.println("  stop                 stop/return to idle");
  Serial.println("  pause                pause or resume");
  Serial.println("  advance              advance to next cycle");
  Serial.println("  prog <1..30>        select program");
  Serial.println("  alarm <1..8>        inject alarm");
  Serial.println("  clear                clear active alarm");
  Serial.println("  output <0..11> <0|1> set idle service output");
  Serial.println("  ping                 ping controller");
  Serial.println("  log                  print alarm log");
  Serial.println("  logclear             clear alarm log");
  Serial.println("  raw                  print raw status values");
}

static void handleTerminalLine() {
  terminalLine[terminalLineLen] = 0;
  if (terminalLineLen == 0) return;

  int a = 0, b = 0;
  if (!strcmp(terminalLine, "help")) {
    printTerminalHelp();
  } else if (!strcmp(terminalLine, "status")) {
    printStatus();
  } else if (!strcmp(terminalLine, "start")) {
    ctl.command(C_START);
    Serial.println("OK start");
  } else if (!strcmp(terminalLine, "stop")) {
    ctl.command(C_STOP);
    Serial.println("OK stop");
  } else if (!strcmp(terminalLine, "pause")) {
    if (ctl.st.state == S_PAUSED) {
      ctl.command(C_START);
      Serial.println("OK resume");
    } else {
      ctl.command(C_PAUSE);
      Serial.println("OK pause");
    }
  } else if (!strcmp(terminalLine, "advance")) {
    ctl.command(C_ADVANCE);
    Serial.println("OK advance");
  } else if (sscanf(terminalLine, "prog %d", &a) == 1) {
    if (a >= 1 && a <= kFm7ProgramCount) {
      ctl.command(C_SELECT_PROG, (uint8_t)a);
      Serial.print("OK program=");
      Serial.println(a);
    } else {
      Serial.println("ERROR program out of range");
    }
  } else if (sscanf(terminalLine, "alarm %d", &a) == 1) {
    if (a >= 1 && a <= A_SERVICE) {
      ctl.injectAlarm((uint8_t)a);
      lastAlarm = (uint8_t)a;
      addAlarmLog((uint8_t)a);
      Serial.print("OK alarm=");
      Serial.println(alarmName((uint8_t)a));
    } else {
      Serial.println("ERROR alarm out of range");
    }
  } else if (!strcmp(terminalLine, "clear")) {
    ctl.command(C_CLEAR_ALARM);
    Serial.println("OK alarm clear");
  } else if (sscanf(terminalLine, "output %d %d", &a, &b) == 2) {
    if (a >= 0 && a <= 11 && (b == 0 || b == 1)) {
      ctl.command(C_SET_OUTPUT, (uint8_t)((a << 1) | b));
      Serial.println("OK output set");
    } else {
      Serial.println("ERROR output syntax");
    }
  } else if (!strcmp(terminalLine, "ping")) {
    ctl.command(C_PING);
    Serial.println("OK ping");
  } else if (!strcmp(terminalLine, "log")) {
    printAlarmLog();
  } else if (!strcmp(terminalLine, "logclear")) {
    alarmLogCount = 0;
    alarmLogNext = 0;
    Serial.println("OK alarm log cleared");
  } else if (!strcmp(terminalLine, "raw")) {
    Serial.print("level_raw=");
    Serial.print(ctl.st.level_raw);
    Serial.print(" temp_raw=");
    Serial.print(ctl.st.temp_raw);
    Serial.print(" inputs=0x");
    Serial.print(ctl.st.inputs, HEX);
    Serial.print(" outputs=0x");
    Serial.println(ctl.st.outputs, HEX);
  } else {
    Serial.println("ERROR unknown command (type help)");
  }
}

static void pollTerminal() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      handleTerminalLine();
      terminalLineLen = 0;
    } else if (terminalLineLen < sizeof(terminalLine) - 1) {
      terminalLine[terminalLineLen++] = c;
    }
  }
}

// Drive every output bit onto its pin; DAC follows the commanded drum speed.
static void applyOutputs() {
  for (uint8_t i = 0; i < 12; i++)
    digitalWrite(kOutPins[i], (ctl.st.outputs >> i) & 1 ? HIGH : LOW);
  analogWrite(PIN_DAC_SPEED, (uint8_t)min(255L, (long)ctl.st.rpm_target * 255 / 1000));
}

// Read back the physical inputs/analogs and fold them into the status frame.
static void readInputs() {
#if FM7_USE_REAL_INPUTS
  uint16_t in = 0;
  if (digitalRead(PIN_IN_DOOR_CLOSED) == LOW) in |= I_DOOR_CLOSED;
  if (digitalRead(PIN_IN_DOOR_LOCKED) == LOW) in |= I_DOOR_LOCKED;
  if (digitalRead(PIN_IN_VIBRATION) == LOW)   in |= I_VIBRATION;
  if (digitalRead(PIN_IN_ESTOP) == LOW)       in |= I_ESTOP;
  if (digitalRead(PIN_IN_SERVICE) == LOW)     in |= I_SERVICE_KEY;
  if (digitalRead(PIN_IN_ROTATION) == LOW)    in |= I_ROTATION;
  ctl.st.inputs = in;
#endif
#if FM7_USE_REAL_ANALOG
  ctl.st.level_raw = analogRead(PIN_ADC_LEVEL);
  ctl.st.temp_raw  = analogRead(PIN_ADC_TEMP);
#endif

  // Bench aid: on-board button simulates the door opening mid-cycle.
  if (digitalRead(USER_BTN) == HIGH) {
    ctl.st.inputs &= ~(uint16_t)I_DOOR_CLOSED;
    if (ctl.st.state == S_RUN || ctl.st.state == S_PAUSED) ctl.injectAlarm(A_DOOR);
  }
}

static void handleFrame() {
  ledFlash = millis();

  switch (parser.type) {
    case T_CMD:
      if (parser.len == 2) {
        ctl.command(parser.payload[0], parser.payload[1]);
        sendAck(parser.payload[0], 0);
        sendFrame(T_STATUS, &ctl.st, sizeof(ctl.st));  // immediate feedback
      }
      break;

    case T_CYCLE_META:   // {cycle_idx, type, step_count}
      if (parser.len == 3 && ctl.st.state == S_IDLE) {
        uint8_t c = parser.payload[0];
        if (c < kFm7CycleCount) {
          g_fm7Cycles[c].type = parser.payload[1];
          uint8_t n = parser.payload[2];
          g_fm7Cycles[c].step_count = (n >= 1 && n <= FM7_MAX_STEPS) ? n : 1;
        }
      }
      break;

    case T_CYCLE_STEP:   // {cycle_idx, step_idx, Fm7StepDef}
      if (parser.len == 2 + sizeof(Fm7StepDef) && ctl.st.state == S_IDLE) {
        uint8_t c = parser.payload[0], s = parser.payload[1];
        if (c < kFm7CycleCount && s < FM7_MAX_STEPS)
          memcpy(&g_fm7Cycles[c].steps[s], parser.payload + 2, sizeof(Fm7StepDef));
      }
      break;

    case T_PROG_DEF:     // {prog_idx, count, cycles[FM7_MAX_CYCLES]}
      if (parser.len == 2 + FM7_MAX_CYCLES && ctl.st.state == S_IDLE) {
        uint8_t p = parser.payload[0];
        if (p < kFm7ProgramCount) {
          uint8_t n = parser.payload[1];
          g_fm7Programs[p].count = (n <= FM7_MAX_CYCLES) ? n : FM7_MAX_CYCLES;
          memcpy(g_fm7Programs[p].cycles, parser.payload + 2, FM7_MAX_CYCLES);
        }
      }
      break;
  }
}

void setup() {
  for (uint8_t i = 0; i < 12; i++) {
    pinMode(kOutPins[i], OUTPUT);
    digitalWrite(kOutPins[i], LOW);
  }
  pinMode(PIN_IN_DOOR_CLOSED, INPUT_PULLUP);
  pinMode(PIN_IN_DOOR_LOCKED, INPUT_PULLUP);
  pinMode(PIN_IN_VIBRATION, INPUT_PULLUP);
  pinMode(PIN_IN_ESTOP, INPUT_PULLUP);
  pinMode(PIN_IN_SERVICE, INPUT_PULLUP);
  pinMode(PIN_IN_ROTATION, INPUT_PULLUP);

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(USER_BTN, INPUT_PULLDOWN);

  analogReadResolution(12);
  analogWriteResolution(8);

  Serial.begin(115200);
  Link.begin(FM7L_BAUD);
  ctl.begin();
  Serial.println("FM7 STM32 terminal ready");
  printTerminalHelp();
}

void loop() {
  const uint32_t now = millis();

  pollTerminal();
  if (now - lastByte > 100) parser.reset();

  while (Link.available()) {
    lastByte = millis();
    if (parser.feed((uint8_t)Link.read())) handleFrame();
  }

  if (now - lastUpdate >= 20) {            // 50 Hz machine update
    float dt = (now - lastUpdate) / 1000.0f;
    if (dt > 0.1f) dt = 0.1f;
    lastUpdate = now;

    ctl.update(dt);
    readInputs();
    applyOutputs();

    if (ctl.st.alarm != A_NONE && ctl.st.alarm != lastAlarm)
      addAlarmLog(ctl.st.alarm);
    lastAlarm = ctl.st.alarm;

    digitalWrite(LED_GREEN, ctl.st.state == S_RUN ? HIGH : LOW);
    digitalWrite(LED_RED, ctl.st.state == S_ALARM ? HIGH : LOW);
    digitalWrite(LED_YELLOW, (millis() - ledFlash < 60) ? HIGH : LOW);
  }

  if (now - lastTransmit >= 200) {         // 5 Hz status stream
    lastTransmit = now;
    sendFrame(T_STATUS, &ctl.st, sizeof(ctl.st));
  }
}
