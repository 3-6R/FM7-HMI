// ---------------------------------------------------------------------------
// FM7 controller core -- shared by the ESP32-S3 onboard simulator and the
// STM32H563 controller firmware so both execute programs identically.
//
// Executes the EL6-style model from fm7_model.h: steps drive outputs (fill,
// drain, chemical, motor) until their end condition (LEVEL or TIME) is met;
// LEVEL steps carry a 45 s watchdog that raises a fill/drain alarm.
// A non-skippable safety cool-down holds the end of every program until the
// drum is stopped, drained and below 100 F.
//
// Physics are bench-compressed simulations (FLG_BENCH_SIM). On the STM32 the
// resulting output bits are driven onto real pins and real inputs/ADCs are
// reported alongside -- see stm32h563-sim/src/main.cpp and fm7_link.h.
// ---------------------------------------------------------------------------
#pragma once
#include <Arduino.h>
#include "fm7_link.h"
#include "fm7_model.h"

// Convenience view for UI rendering (HMI side; ignored by the controller).
struct Fm7SimView {
  bool  fill_valve   = false;
  bool  drain_valve  = false;
  uint8_t chem       = 0;      // active chemical signal, 0 = none
  bool  motor_on     = false;
  int   motor_dir    = 0;      // +1 fwd, -1 rev, 0 stopped
  bool  cooldown     = false;  // end-of-program safety hold
  const char *step_name    = "";
  const char *cycle_name   = "";
  const char *program_name = "";
  uint8_t step_total = 0;
  float level_target = 0;      // cm, 0 = none
  float rpm_target   = 0;
  float rpm_actual   = 0;
  float level_actual = 0;
  float temp_actual  = 72;
};

struct Fm7SimCheckpoint {
  uint8_t state, alarm, program, cycle, step, cooldown;
  int8_t lastDir;
  float level, temp, rpm, phase, stepTimer, watchdogTimer, coolTimer, stepLevel;
};

class Fm7Controller {
public:
  Fm7Status  st{};
  Fm7SimView view;

  void begin() {
    st.state = S_IDLE; st.program = 1; st.alarm = A_NONE;
    temp_ = 72.0f;
    update(0.0f);
  }

  void command(uint8_t type, uint8_t p0 = 0) {
    switch (type) {
      case C_START:
        if (st.state == S_IDLE) startProgram();
        else if (st.state == S_PAUSED) st.state = S_RUN;
        break;
      case C_PAUSE:
        if (st.state == S_RUN) st.state = S_PAUSED;
        break;
      case C_STOP:
        if (st.state == S_RUN || st.state == S_PAUSED || st.state == S_DONE)
          abortToIdle();
        break;
      case C_ADVANCE:
        if (st.state == S_RUN && !cooldown_) nextCycle();
        break;
      case C_SELECT_PROG:
        if (st.state == S_IDLE && p0 >= 1 && p0 <= kFm7ProgramCount) st.program = p0;
        break;
      case C_CLEAR_ALARM:
        if (st.state == S_ALARM) { st.alarm = A_NONE; abortToIdle(); }
        break;
      case C_SET_OUTPUT:          // service output test, idle only
        if (st.state == S_IDLE) {
          uint16_t bit = 1u << (p0 >> 1);
          if (p0 & 1) manualOut_ |= bit; else manualOut_ &= ~bit;
        }
        break;
      case C_PING:
        break;
    }
  }

  void injectAlarm(uint8_t code) {
    if (st.state == S_RUN || st.state == S_PAUSED) { st.alarm = code; st.state = S_ALARM; }
  }

  const Fm7ProgramDef &program() const { return g_fm7Programs[(st.program - 1) % kFm7ProgramCount]; }

  Fm7SimCheckpoint checkpoint() const {
    Fm7SimCheckpoint c{};
    c.state = st.state; c.alarm = st.alarm; c.program = st.program;
    c.cycle = ci_; c.step = si_; c.cooldown = cooldown_;
    c.lastDir = lastDir_;
    c.level = level_; c.temp = temp_; c.rpm = rpm_;
    c.phase = phase_; c.stepTimer = maxF(stepTimer_, 0);
    c.watchdogTimer = wdTimer_;
    c.coolTimer = constrainF(coolTimer_, 0, kCoolDownHold); c.stepLevel = stepLevel0_;
    return c;
  }

  static bool validCheckpoint(const Fm7SimCheckpoint &c) {
    if ((c.state != S_RUN && c.state != S_PAUSED && c.state != S_ALARM) ||
        (c.state == S_ALARM ? (c.alarm == A_NONE || c.alarm > A_SERVICE)
                            : c.alarm != A_NONE) ||
        c.program < 1 || c.program > kFm7ProgramCount || c.cooldown > 1 ||
        c.lastDir < -1 || c.lastDir > 1) return false;
    const Fm7ProgramDef &p = g_fm7Programs[c.program - 1];
    if (!p.count || p.count > FM7_MAX_CYCLES || c.cycle >= p.count ||
        p.cycles[c.cycle] >= g_fm7CycleCount) return false;
    const Fm7CycleDef &cy = g_fm7Cycles[p.cycles[c.cycle]];
    if (!cy.step_count || cy.step_count > FM7_MAX_STEPS || c.step >= cy.step_count)
      return false;
    return isfinite(c.level) && c.level >= 0 && c.level <= 30 &&
           isfinite(c.temp) && c.temp >= 0 && c.temp <= 180 &&
           isfinite(c.rpm) && c.rpm >= 0 && c.rpm <= FM7_MAX_SPIN_RPM &&
           isfinite(c.phase) && c.phase >= 0 && c.phase <= 262140 &&
           isfinite(c.stepTimer) && c.stepTimer >= 0 && c.stepTimer <= 65535 &&
           isfinite(c.watchdogTimer) && c.watchdogTimer >= 0 && c.watchdogTimer <= 46 &&
           isfinite(c.coolTimer) && c.coolTimer >= 0 && c.coolTimer <= kCoolDownHold &&
           isfinite(c.stepLevel) && c.stepLevel >= 0 && c.stepLevel <= 30;
  }

  bool restoreCheckpoint(const Fm7SimCheckpoint &c) {
    if (!validCheckpoint(c)) return false;
    st = {};
    st.state = c.state; st.alarm = c.alarm; st.program = c.program;
    ci_ = c.cycle; si_ = c.step; cooldown_ = c.cooldown;
    lastDir_ = c.lastDir; manualOut_ = 0;
    level_ = c.level; temp_ = c.temp; rpm_ = c.rpm; phase_ = c.phase;
    stepTimer_ = c.stepTimer; wdTimer_ = c.watchdogTimer;
    coolTimer_ = c.coolTimer; stepLevel0_ = c.stepLevel;
    st.cycle_idx = ci_ + 1; st.cycle_total = program().count;
    st.cycle_lib = program().cycles[ci_];
    if (!cooldown_) {
      st.cycle_type = cycle().type;
      st.step = si_ + 1; st.step_total = cycle().step_count;
    }
    update(0);
    return true;
  }

  void update(float dt) {
    const bool running = (st.state == S_RUN);

    // ---- resolve active step outputs
    uint8_t fill = 0;
    bool drain = false;
    uint8_t chem = 0;
    float rpmTarget = 0;
    bool  reversing = false;
    const Fm7StepDef *motorStep = nullptr;

    if (running && cooldown_) {
      drain = true;                                   // keep drain open on hold
    } else if (running) {
      const Fm7StepDef &s = stepDef();
      fill  = s.fill;
      drain = s.drain;
      chem  = s.chem;
      rpmTarget = s.rpm;
      reversing = s.rpm > 0 && (cycle().type != CY_SPIN || s.rpm <= 60);
      motorStep = &s;
    } else if (st.state == S_IDLE || st.state == S_DONE) {
      drain = (level_ > 0.05f);                       // machine rests drained
      if (st.state == S_IDLE) {                       // service output tests
        if (manualOut_ & O_FILL_COLD) fill |= FILL_COLD;
        if (manualOut_ & O_FILL_HOT) fill |= FILL_HOT;
        drain = drain || (manualOut_ & O_DRAIN);
        for (uint8_t c = 0; c < 4; c++)
          if (manualOut_ & (O_CHEM1 << c)) chem = c + 1;
      }
    }

    // ---- reversing wash pattern (fwd / pause / rev, EL6 motor mode style)
    float motorTarget = 0;
    int dir = 0;
    if (reversing && motorStep) {
      const float forward = motorStep->forward_secs;
      const float reverse = motorStep->reverse_secs;
      const float stop = motorStep->stop_secs;
      const float forwardPart = forward > 0 ? forward + stop : 0;
      const float reversePart = reverse > 0 ? reverse + stop : 0;
      const float period = forwardPart + reversePart;
      if (period > 0) {
        phase_ = fmodf(phase_ + dt, period);
        if (forward > 0 && phase_ < forward) {
          motorTarget = rpmTarget; dir = +1;
        } else if (reverse > 0 && phase_ >= forwardPart &&
                   phase_ < forwardPart + reverse) {
          motorTarget = rpmTarget; dir = -1;
        }
      } else {
        phase_ = 0;
      }
    } else if (rpmTarget > 0) {
      motorTarget = rpmTarget; dir = +1;
    }

    // ---- physics (bench-compressed)
    float rpmRate = (motorTarget > rpm_) ? 90.0f : 140.0f;
    rpm_ += constrainF((motorTarget - rpm_), -rpmRate * dt, rpmRate * dt);
    if (rpm_ < 0.5f && motorTarget <= 0) rpm_ = 0;
    if (rpm_ > 0.5f && dir == 0) dir = lastDir_;       // coasting keeps direction
    if (rpm_ <= 0.5f) dir = 0;
    if (dir != 0) lastDir_ = dir;

    float levelCap = 30.0f;
    if (running && !cooldown_ && fill && stepDef().end_type == END_LEVEL)
      levelCap = stepDef().level_cm;
    if (fill  && level_ < levelCap) level_ = minF(levelCap, level_ + 2.0f * dt);
    if (drain && level_ > 0)        level_ = maxF(0.0f,    level_ - 2.5f * dt);

    // passive temperature: warm supply water, drifts to ambient when empty
    float anchor = (level_ > 1.0f) ? 108.0f : 72.0f;
    temp_ += (anchor - temp_) * minF(1.0f, 0.03f * dt * 10.0f) * 0.1f;

    // ---- sequencing
    if (running && cooldown_) {
      bool safe = (level_ <= 0.05f) && (rpm_ <= 1.0f) && (temp_ < 100.0f);
      if (safe) coolTimer_ -= dt;
      if (coolTimer_ <= 0) { st.state = S_DONE; cooldown_ = false; }
    } else if (running) {
      const Fm7StepDef &s = stepDef();
      if (s.end_type == END_TIME) {
        stepTimer_ -= dt;
        if (stepTimer_ <= 0) nextStep();
      } else {  // END_LEVEL with watchdog
        bool reached = s.fill ? (level_ >= s.level_cm - 0.05f)
                              : (level_ <= s.level_cm + 0.05f);
        if (reached) nextStep();
        else {
          wdTimer_ += dt;
          if (wdTimer_ > 45.0f) { st.alarm = s.fill ? A_FILL_WDT : A_DRAIN; st.state = S_ALARM; }
        }
      }
    }

    // ---- door interlock
    bool doorLocked = (st.state == S_RUN || st.state == S_PAUSED || st.state == S_ALARM)
                      || level_ > 2.0f || rpm_ > 1.0f || temp_ >= 100.0f;

    // ---- publish status
    uint16_t out = 0;
    if (fill & FILL_COLD) out |= O_FILL_COLD;
    if (fill & FILL_HOT) out |= O_FILL_HOT;
    if (drain) out |= O_DRAIN;
    if (chem >= 1 && chem <= 4) out |= (uint16_t)(O_CHEM1 << (chem - 1));
    if (doorLocked) out |= O_DOOR_LOCK;
    if (motorTarget > 0 && dir > 0) out |= O_MOTOR_FWD;
    if (motorTarget > 0 && dir < 0) out |= O_MOTOR_REV;
    if (st.state == S_IDLE) out |= (manualOut_ & (O_HEAT | O_BUZZER));
    st.outputs = out;

    uint16_t in = I_DOOR_CLOSED;                      // bench default
    if (doorLocked) in |= I_DOOR_LOCKED;
    if (rpm_ > 1.0f) in |= I_ROTATION;
    st.inputs = in;

    st.flags = FLG_BENCH_SIM
             | ((cooldown_ && (running || st.state == S_PAUSED || st.state == S_ALARM)) ? FLG_COOLDOWN : 0)
             | (doorLocked ? FLG_DOOR_LOCKED : 0);

    st.motor_dir = (rpm_ > 0.5f) ? (lastDir_ < 0 ? 2 : 1) : 0;
    st.level_cm  = (uint8_t)(level_ + 0.5f);
    st.temp_f    = (uint8_t)(temp_ + 0.5f);
    st.rpm       = (uint16_t)(rpm_ + 0.5f);
    st.rpm_target = (uint16_t)(motorTarget + 0.5f);
    st.level_raw = (uint16_t)constrainF(level_ / 30.0f * 4095.0f, 0, 4095);
    st.temp_raw  = (uint16_t)constrainF((temp_ - 32.0f) / 180.0f * 4095.0f, 0, 4095);

    if (st.state == S_RUN || st.state == S_PAUSED || st.state == S_ALARM) {
      st.step_secs_left = cooldown_ ? (uint16_t)ceilf(maxF(coolTimer_, 0.0f))
                                    : (uint16_t)stepSecsLeftNow();
      const int total = cooldown_ ? st.step_secs_left : totalSecsLeft();
      st.total_secs_left = static_cast<uint16_t>(total > UINT16_MAX ? UINT16_MAX : total);
    } else {
      st.step_secs_left = 0;
      st.total_secs_left = 0;
    }

    float prog = 0;
    if (cooldown_ && (running || st.state == S_PAUSED || st.state == S_ALARM)) prog = 1.0f;
    else if (st.state == S_RUN || st.state == S_PAUSED || st.state == S_ALARM) {
      float cycFrac = (si_ + stepFrac()) / maxF(1.0f, cycle().step_count);
      prog = (ci_ + cycFrac) / maxF(1.0f, program().count);
    } else if (st.state == S_DONE) prog = 1.0f;
    st.progress_pct = (uint8_t)(constrainF(prog, 0, 1) * 100.0f + 0.5f);

    // ---- view extras (HMI rendering convenience)
    view.fill_valve  = fill != 0;
    view.drain_valve = drain;
    view.chem        = chem;
    view.motor_on    = rpm_ > 0.5f;
    view.motor_dir   = (rpm_ > 0.5f) ? lastDir_ : 0;
    view.cooldown    = cooldown_ && (running || st.state == S_PAUSED || st.state == S_ALARM);
    view.program_name = program().name;
    view.rpm_target  = motorTarget;
    view.rpm_actual  = rpm_;
    view.level_actual = level_;
    view.temp_actual  = temp_;

    if (view.cooldown) {
      view.step_name  = "COOL DOWN";
      view.cycle_name = "SAFETY HOLD";
      view.step_total = 0;
      view.level_target = 0;
    } else if (running || st.state == S_PAUSED || st.state == S_ALARM) {
      const Fm7CycleDef &c = cycle();
      const Fm7StepDef  &s = stepDef();
      view.step_name  = fm7StepName(s);
      view.cycle_name = c.name;
      view.step_total = c.step_count;
      view.level_target = (s.fill && s.end_type == END_LEVEL) ? s.level_cm : 0;
    } else {
      view.step_name = ""; view.cycle_name = ""; view.step_total = 0;
      view.level_target = 0;
    }
  }

private:
  float level_ = 0, temp_ = 72.0f, rpm_ = 0;
  float phase_ = 0, stepTimer_ = 0, wdTimer_ = 0, coolTimer_ = 0;
  float stepLevel0_ = 0;
  int   lastDir_ = 0;
  uint8_t ci_ = 0, si_ = 0;
  bool  cooldown_ = false;
  uint16_t manualOut_ = 0;
  static constexpr float kCoolDownHold = 8.0f;

  static float minF(float a, float b) { return a < b ? a : b; }
  static float maxF(float a, float b) { return a > b ? a : b; }
  static float constrainF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

  const Fm7CycleDef &cycle() const { return g_fm7Cycles[program().cycles[ci_] % kFm7CycleCount]; }
  const Fm7StepDef  &stepDef() const { return cycle().steps[si_]; }

  void startProgram() {
    if (program().count == 0) return;          // empty program, nothing to run
    st.state = S_RUN; st.alarm = A_NONE;
    cooldown_ = false; ci_ = 0;
    manualOut_ = 0;
    beginCycle();
  }
  void beginCycle() {
    st.cycle_type  = cycle().type;
    st.cycle_idx   = ci_ + 1;
    st.cycle_total = program().count;
    st.cycle_lib   = program().cycles[ci_] % kFm7CycleCount;
    st.step_total  = cycle().step_count;
    si_ = 0;
    beginStep();
  }
  void beginStep() {
    const Fm7StepDef &s = stepDef();
    st.step = si_ + 1;
    stepTimer_ = s.secs;
    wdTimer_ = 0;
    stepLevel0_ = level_;
    phase_ = 0;
  }
  void nextStep() {
    if (si_ + 1 < cycle().step_count) { si_++; beginStep(); }
    else nextCycle();
  }
  void nextCycle() {
    if (ci_ + 1 < program().count) { ci_++; beginCycle(); }
    else {                                      // program finished -> safety hold
      cooldown_ = true;
      coolTimer_ = kCoolDownHold;
      st.cycle_type = CY_NONE; st.step = 0; st.step_total = 0;
    }
  }
  void abortToIdle() {
    st.state = S_IDLE; st.cycle_type = CY_NONE;
    st.cycle_idx = 0; st.cycle_total = 0; st.step = 0; st.step_total = 0;
    st.cycle_lib = 0;
    cooldown_ = false;
    manualOut_ = 0;
  }

  float stepFrac() const {
    const Fm7StepDef &s = stepDef();
    if (s.end_type == END_TIME)
      return (s.secs > 0) ? constrainF(1.0f - stepTimer_ / s.secs, 0, 1) : 1.0f;
    float denom = fabsf((float)s.level_cm - stepLevel0_);
    if (denom < 0.5f) return 1.0f;
    return constrainF(fabsf(level_ - stepLevel0_) / denom, 0, 1);
  }

  int stepSecsLeftNow() const {
    const Fm7StepDef &s = stepDef();
    if (s.end_type == END_TIME) return (int)ceilf(maxF(stepTimer_, 0.0f));
    float d = s.fill ? ((float)s.level_cm - level_) / 2.0f
                     : (level_ - (float)s.level_cm) / 2.5f;
    return (int)ceilf(maxF(d, 0.0f));
  }

  int totalSecsLeft() const {
    const Fm7ProgramDef &p = program();
    int total = stepSecsLeftNow();
    const Fm7CycleDef &c = cycle();
    for (uint8_t j = si_ + 1; j < c.step_count; j++) total += fm7StepEstSecs(c.steps[j]);
    for (uint8_t i = ci_ + 1; i < p.count; i++) {
      const Fm7CycleDef &cc = g_fm7Cycles[p.cycles[i] % kFm7CycleCount];
      for (uint8_t j = 0; j < cc.step_count; j++) total += fm7StepEstSecs(cc.steps[j]);
    }
    return total + (int)kCoolDownHold;
  }
};
