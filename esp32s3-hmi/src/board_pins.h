#pragma once

#define LGFX_USE_V1

#include <LovyanGFX.hpp>
#include <lgfx/v1/platforms/esp32s3/Panel_RGB.hpp>
#include <lgfx/v1/platforms/esp32s3/Bus_RGB.hpp>

// Confirmed wiring for the 800x480 RGB board (H070-G2372V01 panel):
// - GT911 touch: SDA 19, SCL 20
// - SPI (SD card): CS 10, MOSI 11, SCK 12, MISO 13
// - STM32 link UART: RX 18, TX 17

#define PIN_LINK_RX 18
#define PIN_LINK_TX 17

#define PIN_SPI_CS   10
#define PIN_SPI_MOSI 11
#define PIN_SPI_SCK  12
#define PIN_SPI_MISO 13

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_RGB panel;
  lgfx::Bus_RGB bus;
  lgfx::Light_PWM light;
  lgfx::Touch_GT911 touch;

public:
  LGFX() {
    {
      auto config = panel.config();

      config.memory_width = 800;
      config.memory_height = 480;
      config.panel_width = 800;
      config.panel_height = 480;

      config.offset_x = 0;
      config.offset_y = 0;

      panel.config(config);
    }

    {
      auto config = panel.config_detail();
      config.use_psram = 1;
      panel.config_detail(config);
    }

    {
      auto config = bus.config();

      config.panel = &panel;

      config.pin_d0 = 15;
      config.pin_d1 = 7;
      config.pin_d2 = 6;
      config.pin_d3 = 5;
      config.pin_d4 = 4;

      config.pin_d5 = 9;
      config.pin_d6 = 46;
      config.pin_d7 = 3;
      config.pin_d8 = 8;
      config.pin_d9 = 16;
      config.pin_d10 = 1;

      config.pin_d11 = 14;
      config.pin_d12 = 21;
      config.pin_d13 = 47;
      config.pin_d14 = 48;
      config.pin_d15 = 45;

      config.pin_henable = 41;
      config.pin_vsync = 40;
      config.pin_hsync = 39;
      config.pin_pclk = 42;

      config.freq_write = 12000000;

      config.hsync_polarity = 0;
      config.hsync_front_porch = 40;
      config.hsync_pulse_width = 48;
      config.hsync_back_porch = 40;

      config.vsync_polarity = 0;
      config.vsync_front_porch = 1;
      config.vsync_pulse_width = 31;
      config.vsync_back_porch = 13;

      config.pclk_active_neg = 1;
      config.de_idle_high = 0;
      config.pclk_idle_high = 0;

      bus.config(config);
      panel.setBus(&bus);
    }

    {
      auto config = light.config();
      config.pin_bl = 2;
      config.freq = 1200;

      light.config(config);
      panel.light(&light);
    }

    {
      auto config = touch.config();

      config.x_min = 0;
      config.x_max = 799;
      config.y_min = 0;
      config.y_max = 479;

      config.pin_int = -1;
      config.pin_rst = 38;

      config.bus_shared = false;
      config.offset_rotation = 0;

      config.i2c_port = 1;
      config.pin_sda = 19;
      config.pin_scl = 20;
      config.freq = 400000;
      config.i2c_addr = 0x5D;

      touch.config(config);
      panel.setTouch(&touch);
    }

    setPanel(&panel);
  }
};