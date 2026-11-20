// ---------------------------------------------------------------------------
// FM7 link client (HMI side) -- UART1 on GPIO17 (TX) / GPIO18 (RX) to the
// STM32H563ZI controller (USART2, PD6 RX / PD5 TX). See common/fm7_link.h
// for the full wiring and I/O map.
//
// - Listens for T_STATUS frames; the link counts as "up" while they arrive.
// - Forwards operator commands as T_CMD.
// - Owns the program tables: streams cycle/program definitions to the
//   controller whenever the link comes up or the operator edits a program
//   (one frame per 10 ms so the UI never stalls).
// ---------------------------------------------------------------------------
#pragma once
#include <Arduino.h>
#include "board_pins.h"
#include "fm7_link.h"
#include "fm7_model.h"

class Fm7LinkClient {
public:
  Fm7Status st{};

  void begin() {
    Serial1.begin(FM7L_BAUD, SERIAL_8N1, PIN_LINK_RX, PIN_LINK_TX);
  }

  bool up() const {
    return lastStatusMs_ != 0 && (millis() - lastStatusMs_) < 1200;
  }

  void sendCmd(uint8_t cmd, uint8_t arg = 0) {
    uint8_t p[2] = {cmd, arg};
    send(T_CMD, p, sizeof(p));
  }

  // Call after any program/cycle table edit.
  void markDirty() { dirty_ = true; }

  void poll() {
    uint32_t now = millis();

    if (now - lastByteMs_ > 100) parser_.reset();

    while (Serial1.available()) {
      lastByteMs_ = now;
      if (!parser_.feed((uint8_t)Serial1.read())) continue;
      if (parser_.type == T_STATUS && parser_.len == sizeof(Fm7Status)) {
        bool wasUp = up();
        memcpy(&st, parser_.payload, sizeof(Fm7Status));
        lastStatusMs_ = now;
        if (!wasUp) { dirty_ = true; syncPos_ = -1; }   // fresh link: full sync
      }
      // T_ACK frames are informational; nothing to do yet.
    }

    // table sync, one frame per tick
    if (dirty_ && up() && (now - lastSyncMs_) >= 10) {
      lastSyncMs_ = now;
      if (syncPos_ < 0) syncPos_ = 0;
      if (!sendSyncMessage(syncPos_)) { dirty_ = false; syncPos_ = -1; }
      else syncPos_++;
    }
  }

private:
  Fm7Parser parser_;
  uint32_t lastStatusMs_ = 0, lastByteMs_ = 0, lastSyncMs_ = 0;
  bool dirty_ = false;
  int  syncPos_ = -1;

  void send(uint8_t type, const void *payload, uint8_t len) {
    uint8_t frame[FM7L_MAX_PAYLOAD + 5];
    size_t n = fm7l_encode(type, payload, len, frame);
    if (n) Serial1.write(frame, n);
  }

  // Sync sequence: per cycle (meta + its steps), then the programs.
  // Returns false when pos is past the end of the sequence.
  bool sendSyncMessage(int pos) {
    for (uint8_t c = 0; c < kFm7CycleCount; c++) {
      const Fm7CycleDef &cd = g_fm7Cycles[c];
      if (pos == 0) {
        uint8_t p[3] = {c, cd.type, cd.step_count};
        send(T_CYCLE_META, p, sizeof(p));
        return true;
      }
      pos--;
      if (pos < cd.step_count) {
        uint8_t p[2 + sizeof(Fm7StepDef)] = {c, (uint8_t)pos};
        memcpy(p + 2, &cd.steps[pos], sizeof(Fm7StepDef));
        send(T_CYCLE_STEP, p, sizeof(p));
        return true;
      }
      pos -= cd.step_count;
    }
    if (pos < kFm7ProgramCount) {
      const Fm7ProgramDef &pd = g_fm7Programs[pos];
      uint8_t p[2 + FM7_MAX_CYCLES] = {(uint8_t)pos, pd.count};
      memcpy(p + 2, pd.cycles, FM7_MAX_CYCLES);
      send(T_PROG_DEF, p, sizeof(p));
      return true;
    }
    return false;
  }
};
