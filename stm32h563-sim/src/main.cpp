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

  Link.begin(FM7L_BAUD);
  ctl.begin();
}

void loop() {
  const uint32_t now = millis();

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

    digitalWrite(LED_GREEN, ctl.st.state == S_RUN ? HIGH : LOW);
    digitalWrite(LED_RED, ctl.st.state == S_ALARM ? HIGH : LOW);
    digitalWrite(LED_YELLOW, (millis() - ledFlash < 60) ? HIGH : LOW);
  }

  if (now - lastTransmit >= 200) {         // 5 Hz status stream
    lastTransmit = now;
    sendFrame(T_STATUS, &ctl.st, sizeof(ctl.st));
  }
}
