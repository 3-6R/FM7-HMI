#pragma once

#include "fm7_program_tables.h"
#include <stdio.h>

enum class Fm7BluetoothState : uint8_t {
  Disabled, Starting, Advertising, Searching, NeedPin, Connecting,
  Synced, UpdatePending, Conflict, Retrying, Error
};

static inline void fm7BluetoothFormatPeer(char *out, size_t size, char role, uint8_t group,
                                          const uint8_t *nativeAddress) {
  snprintf(out, size, "%c%u-%02x%02x%02x", role, static_cast<unsigned>(group),
           static_cast<unsigned>(nativeAddress[2]), static_cast<unsigned>(nativeAddress[1]),
           static_cast<unsigned>(nativeAddress[0]));
}

struct Fm7BluetoothStatus {
  Fm7BluetoothState state;
  uint8_t mode;
  uint32_t alphaPin;
  char identifier[16];
  char alpha[16];
  char betas[15][16];
  uint8_t betaCount;
};

bool fm7BluetoothBegin(uint8_t mode, const Fm7ProgramTables &tables, bool tablesAvailable);
void fm7BluetoothSetMode(uint8_t mode);
void fm7BluetoothForgetAlpha();
void fm7BluetoothPublish(const Fm7ProgramTables &tables);
void fm7BluetoothGetStatus(Fm7BluetoothStatus &status);
bool fm7BluetoothSubmitPin(uint32_t pin);
bool fm7BluetoothTakeUpdate(Fm7ProgramTables &tables, uint8_t mode);
void fm7BluetoothUpdateResult(bool saved);
