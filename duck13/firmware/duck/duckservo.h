// Servo pulses that never make the program wait, and that start switched off.  Up to 16 servos.
// Why not ESP32Servo/ledcWrite: on this chip a second duty change within one 20 ms pulse period blocks the caller until the period
// is over (measured 2026-12-27: single steps of 40 ms instead of 20).  Here a new angle is remembered and handed to the pulse
// hardware as soon as it is ready; flush() is called on every pass of loop().
#pragma once
#include <Arduino.h>
#include "driver/ledc.h"
#include "hal/ledc_ll.h"

struct DuckServo {
  uint8_t ch = 255; uint32_t want = 0; bool dirty = false;        // want 0: no pulse at all, the servo is limp
  static uint32_t duty(float d) { return (uint32_t)((500.0f + constrain(d, 0.0f, 180.0f) * (1900.0f / 180.0f)) * 65536.0f / 20000.0f + 0.5f); }   // 500-2400 us
  bool attach(int pin, uint8_t channel) { if (!ledcAttachChannel(pin, 50, 16, channel)) return false; ch = channel; return true; }   // pin stays low
  void set(uint32_t d) { if (d == want) return; want = d; dirty = true; flush(); }
  void write(float d) { if (!isnan(d)) set(duty(d)); }
  void off() { set(0); }
  void flush() {
    if (!dirty || ch > 15) return;
    ledc_mode_t g = (ledc_mode_t)(ch / 8); ledc_channel_t c = (ledc_channel_t)(ch % 8); ledc_dev_t *hw = LEDC_LL_GET_HW(0);
    if (!ledc_ll_is_duty_update_done(hw, g, c)) return;            // the last change is still on its way: next pass
    dirty = false; ledc_ll_set_duty_int_part(hw, g, c, want); ledc_ll_set_duty_start(hw, g, c);
    if (g == LEDC_LOW_SPEED_MODE) ledc_ll_ls_channel_update(hw, g, c);
  }
};
