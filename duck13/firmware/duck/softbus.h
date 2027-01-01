// The duck's own I2C, for the display and the MPU6050.
// Why not Wire: with a crackling contact, Espressif's I2C driver (Arduino core 4.0.0) writes through a stale pointer in its
// interrupt and the whole ESP32 restarts (reproduced on the real board, 2026-12-27).  This one uses no interrupts: a bad wire
// can only make a transfer fail.  About 400 kHz.  One transfer at a time, shared by both processor cores.
#pragma once
#include <Arduino.h>
#include "soc/gpio_struct.h"
#include "esp_rom_sys.h"

struct SoftBus {
  uint32_t sda, scl; int pSda, pScl; SemaphoreHandle_t lock; volatile uint32_t fails = 0;
  volatile int urgent = 0;                                // somebody needs the bus now: the display steps aside

  void begin(int d, int c) {
    pSda = d; pScl = c; sda = 1u << d; scl = 1u << c; lock = xSemaphoreCreateMutex();
    digitalWrite(d, HIGH); digitalWrite(c, HIGH);
    pinMode(d, INPUT_PULLUP | OUTPUT_OPEN_DRAIN); pinMode(c, INPUT_PULLUP | OUTPUT_OPEN_DRAIN);
    digitalWrite(d, HIGH); digitalWrite(c, HIGH); esp_rom_delay_us(50); free();
  }
  inline void hi(uint32_t m) { GPIO.out_w1ts = m; }
  inline void lo(uint32_t m) { GPIO.out_w1tc = m; }
  inline bool up(uint32_t m) { return GPIO.in & m; }
  inline void w() { esp_rom_delay_us(1); }
  bool rise() { hi(scl); for (int i = 0; i < 300; i++) if (up(scl)) return true; else esp_rom_delay_us(1); return false; }  // a wire held low
  void free() { for (int i = 0; i < 10 && !up(sda); i++) { lo(scl); w(); hi(scl); w(); } stop(); }                          // un-stick a chip
  bool start() { hi(sda); if (!rise()) return false; w(); if (!up(sda)) { free(); if (!up(sda)) return false; } lo(sda); w(); lo(scl); return true; }
  void stop() { lo(sda); w(); hi(scl); w(); hi(sda); w(); }
  bool put(uint8_t b) {                                   // true = the chip acknowledged
    for (int i = 0; i < 8; i++, b <<= 1) { if (b & 0x80) hi(sda); else lo(sda); w(); if (!rise()) return false; w(); lo(scl); }
    hi(sda); w(); if (!rise()) return false; w(); bool ok = !up(sda); lo(scl); return ok;
  }
  int get(bool more) {
    int b = 0; hi(sda);
    for (int i = 0; i < 8; i++) { w(); if (!rise()) return -1; w(); b = b << 1 | (up(sda) ? 1 : 0); lo(scl); }
    if (more) lo(sda); w(); if (!rise()) return -1; w(); lo(scl); hi(sda); return b;
  }
  bool take() { urgent = urgent + 1; bool ok = xSemaphoreTake(lock, pdMS_TO_TICKS(20)) == pdTRUE; urgent = urgent - 1; return ok; }
  bool takeLow() {                                        // for the display
    for (int i = 0; i < 1000 && urgent; i++) esp_rom_delay_us(20);
    return xSemaphoreTake(lock, pdMS_TO_TICKS(20)) == pdTRUE;
  }
  void give() { xSemaphoreGive(lock); }

  bool here(uint8_t a) { if (!take()) return false; bool ok = start() && put(a << 1); stop(); give(); return ok; }
  bool write(uint8_t a, uint8_t reg, uint8_t v) {
    if (!take()) return false; bool ok = start() && put(a << 1) && put(reg) && put(v); stop(); give(); if (!ok) fails++; return ok;
  }
  bool read(uint8_t a, uint8_t reg, uint8_t *out, int n) {
    if (!take()) return false;
    bool ok = start() && put(a << 1) && put(reg); if (ok) { hi(scl); w(); ok = start() && put(a << 1 | 1); }
    for (int i = 0; ok && i < n; i++) { int b = get(i < n - 1); if (b < 0) ok = false; else out[i] = b; }
    stop(); give(); if (!ok) fails++; return ok;
  }
};
extern SoftBus bus;
