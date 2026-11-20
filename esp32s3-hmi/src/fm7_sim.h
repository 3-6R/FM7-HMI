// ---------------------------------------------------------------------------
// FM7 onboard simulator for the HMI.
//
// The simulator is the shared controller core from common/fm7_controller.h;
// the STM32H563 firmware runs the exact same executor, so the HMI behaves
// identically whether the link is connected or the onboard sim is in charge.
// ---------------------------------------------------------------------------
#pragma once
#include "fm7_controller.h"

using Fm7Sim = Fm7Controller;
