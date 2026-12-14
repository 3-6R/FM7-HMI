#pragma once

#include "fm7_program_tables.h"

enum class Fm7BluetoothState : uint8_t {
  Disabled, Starting, Advertising, Searching, NeedPin, Connecting,
  Synced, UpdatePending, Conflict, Error
};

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
