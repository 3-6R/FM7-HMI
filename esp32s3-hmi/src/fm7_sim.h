// ---------------------------------------------------------------------------
// FM7 onboard simulator for the HMI.
//
// The simulator is the shared controller core from common/fm7_controller.h;
// the STM32H563 firmware runs the exact same executor, so the HMI behaves
// identically whether the link is connected or the onboard sim is in charge.
// ---------------------------------------------------------------------------
#pragma once
#include "../../common/fm7_controller.h"

class Fm7Sim : public Fm7Controller {
public:
  uint16_t diagnosticOutputs() const { return diagnosticOutputs_; }

  void toggleDiagnosticOutput(uint8_t index) {
    if (st.state == S_IDLE && index < 12)
      diagnosticOutputs_ ^= (uint16_t)(1u << index);
  }

  void clearDiagnosticOutputs() { diagnosticOutputs_ = 0; }

  void update(float dt) {
    Fm7Controller::update(dt);
    if (st.state == S_IDLE) st.outputs |= diagnosticOutputs_;
    else diagnosticOutputs_ = 0;
  }

private:
  uint16_t diagnosticOutputs_ = 0;
};
