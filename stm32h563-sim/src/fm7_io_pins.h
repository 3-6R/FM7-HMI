// ---------------------------------------------------------------------------
// FM7 controller I/O map -- NUCLEO-H563ZI (STM32H563ZIT6, 144-pin).
//
// Mirrors the full map documented in common/fm7_link.h. All pins are on the
// Zio/Arduino headers except the on-board LEDs and user button.
// Pin names are STM32duino (variant_NUCLEO_H563ZI) definitions.
// ---------------------------------------------------------------------------
#pragma once

// ---- UART link to the ESP32-S3 HMI (USART2, Zio CN9) ----------------------
#define PIN_LINK_TX   PD5   // -> ESP32 GPIO18 (RX)
#define PIN_LINK_RX   PD6   // <- ESP32 GPIO17 (TX)

// ---- terminal on NUCLEO ST-LINK virtual COM (USART3, PD8/PD9) --------------
// Arduino Serial uses PD8 TX / PD9 RX on COM3 at 115200 baud.

// ---- digital outputs (relay / SSR drivers, active HIGH) -------------------
#define PIN_OUT_FILL_COLD  PE2   // cold water fill valve
#define PIN_OUT_FILL_HOT   PE4   // hot water fill valve (reserved)
#define PIN_OUT_DRAIN      PE5   // drain valve
#define PIN_OUT_DOOR_LOCK  PE6   // door lock solenoid
#define PIN_OUT_CHEM1      PF0   // chemical supply signal 1
#define PIN_OUT_CHEM2      PF1   // chemical supply signal 2
#define PIN_OUT_CHEM3      PF2   // chemical supply signal 3
#define PIN_OUT_CHEM4      PF3   // chemical supply signal 4
#define PIN_OUT_MOTOR_FWD  PG0   // VFD run forward
#define PIN_OUT_MOTOR_REV  PG1   // VFD run reverse
#define PIN_OUT_HEAT       PE3   // heater contactor (reserved)
#define PIN_OUT_BUZZER     PE0   // buzzer (reserved)

// ---- analog output --------------------------------------------------------
#define PIN_DAC_SPEED      PA4   // DAC1_OUT1, VFD speed reference 0-3.3V

// ---- digital inputs (internal pull-up, switch to GND = active) ------------
#define PIN_IN_DOOR_CLOSED PD0   // door closed switch
#define PIN_IN_DOOR_LOCKED PD1   // door lock feedback switch
#define PIN_IN_VIBRATION   PD3   // out-of-balance / vibration switch
#define PIN_IN_ESTOP       PD4   // emergency stop chain
#define PIN_IN_SERVICE     PD7   // service key switch
#define PIN_IN_ROTATION    PC6   // drum rotation tach pulse (TIM3_CH1)

// ---- analog inputs (12-bit ADC) -------------------------------------------
#define PIN_ADC_LEVEL      A0    // PA6, water level pressure transducer
#define PIN_ADC_TEMP       A1    // PC0, temperature probe (thermistor divider)
#define PIN_ADC_SPARE      A2    // PC3, spare (reserved)
#define PIN_ADC_VFD_FB     A3    // PB1, VFD speed feedback (reserved)

// ---- on-board bench aids ---------------------------------------------------
// LED_GREEN  (LD1, PB0)  = machine running
// LED_YELLOW (LD2, PF4)  = link RX activity
// LED_RED    (LD3, PG4)  = alarm active
// USER_BTN   (B1, PC13)  = door-open test (press while running -> door alarm)

// Set to 1 once real switches / transducers are wired to the input pins.
#ifndef FM7_USE_REAL_INPUTS
#define FM7_USE_REAL_INPUTS 0
#endif
#ifndef FM7_USE_REAL_ANALOG
#define FM7_USE_REAL_ANALOG 0
#endif
