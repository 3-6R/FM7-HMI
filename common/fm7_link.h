// ---------------------------------------------------------------------------
// FM7 link protocol v2 -- ESP32-S3 N16R8 HMI  <-->  STM32H563ZI controller
//
// =============================== WIRING ====================================
// UART link, 115200 8N1, 3.3V logic, common ground required.
//
//   ESP32-S3 N16R8 (HMI)                 NUCLEO-H563ZI (controller)
//   --------------------                 --------------------------
//   GPIO17  UART1 TX  ------------------>  PD6  USART2 RX   (Zio CN9)
//   GPIO18  UART1 RX  <------------------  PD5  USART2 TX   (Zio CN9)
//   GND     ----------------------------  GND
//
//   (NUCLEO PD8/PD9 = USART3 are reserved for the ST-LINK virtual COM port.)
//
// ================== STM32H563ZI CONTROLLER I/O MAP (FM7-style) =============
// Digital outputs (relay / SSR drivers, active HIGH):
//   PE2  O_FILL_COLD   cold water fill valve          (Zio D31)
//   PE4  O_FILL_HOT    hot water fill valve, reserved (Zio D57)
//   PE5  O_DRAIN       drain valve                    (Zio D58)
//   PE6  O_DOOR_LOCK   door lock solenoid             (Zio D38)
//   PF0  O_CHEM1       chemical supply signal 1       (Zio D68)
//   PF1  O_CHEM2       chemical supply signal 2       (Zio D69)
//   PF2  O_CHEM3       chemical supply signal 3       (Zio D70)
//   PF3  O_CHEM4       chemical supply signal 4       (Zio D8)
//   PG0  O_MOTOR_FWD   VFD run forward                (Zio D65)
//   PG1  O_MOTOR_REV   VFD run reverse                (Zio D64)
//   PE3  O_HEAT        heater contactor, reserved     (Zio D60)
//   PE0  O_BUZZER      buzzer, reserved               (Zio D34)
//
// Analog output:
//   PA4  DAC1_OUT1     VFD speed reference 0-3.3V (scale to 0-10V externally)
//
// Digital inputs (internal pull-up, switch to GND = active):
//   PD0  I_DOOR_CLOSED door closed switch             (Zio D67)
//   PD1  I_DOOR_LOCKED door lock feedback switch      (Zio D66)
//   PD3  I_VIBRATION   out-of-balance / vibration sw  (Zio D55)
//   PD4  I_ESTOP       emergency stop chain           (Zio D54)
//   PD7  I_SERVICE_KEY service key switch             (Zio D51)
//   PC6  I_ROTATION    drum rotation tach pulse       (Zio D16, TIM3_CH1)
//
// Analog inputs (ADC, 12-bit):
//   PA6  A0  water level pressure transducer
//   PC0  A1  temperature probe (thermistor divider)
//   PC3  A2  spare analog, reserved
//   PB1  A3  VFD speed feedback 0-3.3V, reserved
//
// On-board bench aids:
//   PB0  LD1 green  = machine running     PC13 B1 user button = door-open test
//   PF4  LD2 yellow = link RX activity
//   PG4  LD3 red    = alarm active
//
// ============================== FRAMING ====================================
// 0x7E | payload length | type | payload | CRC high | CRC low
//
// CRC16-CCITT, initial value 0xFFFF; CRC covers length, type and payload.
// SOF is recognized only while waiting for a frame.
// Call reset() after an inter-byte timeout.
//
// Messages:
//   T_STATUS      controller -> HMI, 5 Hz: full Fm7Status (I/O, analogs, state)
//   T_CMD         HMI -> controller: {command, argument}
//   T_ACK         controller -> HMI: {command, result} (0 = ok)
//   T_CYCLE_META  HMI -> controller: {cycle_idx, cycle_type, step_count}
//   T_CYCLE_STEP  HMI -> controller: {cycle_idx, step_idx, Fm7StepDef (9 B)}
//   T_PROG_DEF    HMI -> controller: {prog_idx, count, cycle_idx[12]}
// The HMI owns the program tables and re-syncs them whenever the link comes
// up or the operator edits a program; the controller applies them when idle.
// ---------------------------------------------------------------------------
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define FM7L_SOF 0x7E
#define FM7L_MAX_PAYLOAD 32
#define FM7L_BAUD 115200

enum Fm7Type : uint8_t {
  T_STATUS     = 0x01,
  T_CMD        = 0x10,
  T_ACK        = 0x11,
  T_CYCLE_META = 0x20,
  T_CYCLE_STEP = 0x21,
  T_PROG_DEF   = 0x22
};

enum Fm7Cmd : uint8_t {
  C_START = 1,
  C_STOP = 2,
  C_PAUSE = 3,
  C_ADVANCE = 4,
  C_SELECT_PROG = 5,
  C_CLEAR_ALARM = 6,
  C_SET_OUTPUT = 7,   // service mode, idle only: arg = (output index << 1) | on
  C_PING = 8
};

enum Fm7State : uint8_t {
  S_IDLE = 0,
  S_RUN = 1,
  S_PAUSED = 2,
  S_DONE = 3,
  S_ALARM = 4
};

enum Fm7Alarm : uint8_t {
  A_NONE = 0,
  A_LEVEL,
  A_TEMP,
  A_TEMP_WDT,
  A_FILL_WDT,
  A_VFD,
  A_DOOR,
  A_DRAIN,
  A_SERVICE
};

enum Fm7Cycle : uint8_t {
  CY_NONE = 0,
  CY_PREWASH,
  CY_WASH,
  CY_RINSE,
  CY_SPIN,
  CY_UNROLL
};

// Output bits (Fm7Status.outputs). Bit index doubles as the C_SET_OUTPUT index.
enum Fm7Out : uint16_t {
  O_FILL_COLD = 1 << 0,
  O_FILL_HOT  = 1 << 1,
  O_DRAIN     = 1 << 2,
  O_DOOR_LOCK = 1 << 3,
  O_CHEM1     = 1 << 4,
  O_CHEM2     = 1 << 5,
  O_CHEM3     = 1 << 6,
  O_CHEM4     = 1 << 7,
  O_MOTOR_FWD = 1 << 8,
  O_MOTOR_REV = 1 << 9,
  O_HEAT      = 1 << 10,
  O_BUZZER    = 1 << 11
};

// Input bits (Fm7Status.inputs), 1 = active/made.
enum Fm7In : uint16_t {
  I_DOOR_CLOSED = 1 << 0,
  I_DOOR_LOCKED = 1 << 1,
  I_VIBRATION   = 1 << 2,
  I_ESTOP       = 1 << 3,
  I_SERVICE_KEY = 1 << 4,
  I_ROTATION    = 1 << 5
};

enum Fm7Flags : uint8_t {
  FLG_COOLDOWN    = 1 << 0,  // end-of-program safety hold active
  FLG_BENCH_SIM   = 1 << 1,  // physics simulated (no real sensors fitted)
  FLG_DOOR_LOCKED = 1 << 2   // door interlock engaged
};

// Both target processors use little-endian integers.
struct __attribute__((packed)) Fm7Status {
  uint8_t state;            // Fm7State
  uint8_t alarm;            // Fm7Alarm
  uint8_t program;          // 1-based selected program
  uint8_t cycle_type;       // Fm7Cycle

  uint8_t cycle_idx;        // 1-based position within the program
  uint8_t cycle_total;      // cycles in the program
  uint8_t step;             // 1-based step within the cycle, 0 in cooldown
  uint8_t step_total;       // steps in the current cycle

  uint8_t cycle_lib;        // library index of the executing cycle
  uint8_t motor_dir;        // 0 stop, 1 forward, 2 reverse
  uint8_t level_cm;         // scaled water level
  uint8_t temp_f;           // scaled temperature, degrees Fahrenheit

  uint16_t rpm;             // actual drum speed
  uint16_t rpm_target;      // commanded drum speed
  uint16_t step_secs_left;
  uint16_t total_secs_left;

  uint16_t level_raw;       // level transducer, raw ADC counts (0..4095)
  uint16_t temp_raw;        // temp probe, raw ADC counts (0..4095)
  uint16_t outputs;         // Fm7Out bits
  uint16_t inputs;          // Fm7In bits

  uint8_t flags;            // Fm7Flags
  uint8_t progress_pct;     // whole-program progress 0..100
};

static_assert(sizeof(Fm7Status) == 30, "Unexpected status layout");

static inline uint16_t fm7l_crc(const uint8_t *data, size_t count) {
  uint16_t crc = 0xFFFF;

  while (count--) {
    crc ^= uint16_t(*data++) << 8;

    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000)
          ? (crc << 1) ^ 0x1021
          : crc << 1;
    }
  }

  return crc;
}

// out must have room for length + 5 bytes.
// Returns zero for invalid arguments.
static inline size_t fm7l_encode(
    uint8_t type,
    const void *payload,
    uint8_t length,
    uint8_t *out) {

  if (!out ||
      length > FM7L_MAX_PAYLOAD ||
      (length && !payload)) {
    return 0;
  }

  out[0] = FM7L_SOF;
  out[1] = length;
  out[2] = type;

  if (length) {
    memcpy(out + 3, payload, length);
  }

  const uint16_t crc = fm7l_crc(out + 1, length + 2);

  out[3 + length] = crc >> 8;
  out[4 + length] = crc & 0xFF;

  return length + 5;
}

struct Fm7Parser {
  uint8_t buf[FM7L_MAX_PAYLOAD + 4] = {};

  uint8_t pos = 0;
  uint8_t type = 0;
  uint8_t len = 0;

  uint8_t payload[FM7L_MAX_PAYLOAD] = {};

  void reset() {
    pos = 0;
  }

  bool feed(uint8_t byte) {
    if (pos == 0) {
      if (byte == FM7L_SOF) {
        pos = 1;
      }

      return false;
    }

    buf[pos - 1] = byte;
    ++pos;

    if (pos == 2 && byte > FM7L_MAX_PAYLOAD) {
      reset();
      return false;
    }

    if (pos >= 3 && pos == buf[0] + 5) {
      reset();

      const uint8_t length = buf[0];
      const uint16_t crc = fm7l_crc(buf, length + 2);

      if ((crc >> 8) != buf[length + 2] ||
          (crc & 0xFF) != buf[length + 3]) {
        return false;
      }

      len = length;
      type = buf[1];

      memcpy(payload, buf + 2, length);
      return true;
    }

    return false;
  }
};
