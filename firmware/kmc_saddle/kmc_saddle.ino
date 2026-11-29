// KMC Saddle v1 firmware for PCB-A (RP2040, Arduino-Pico core). WO-4.
// Board: Raspberry Pi Pico (rp2040:rp2040:rpipico), CPU 48 MHz (WO-11 A8: 24 h budget), Flash 16 MB, FS 14 MB (voice clips).
// The firmware logic is in src/ and is the same code the browser simulator runs (06_firmware/sim/).
#include <hardware/watchdog.h>
#include "src/config.h"
#include "src/fw.h"

void hal_board_begin();

static void drdy_isr() { fw_on_drdy(); }

void setup() {
  uint8_t cause = watchdog_caused_reboot() ? fw::RC_WATCHDOG : fw::RC_POWER_ON;
  Serial.begin(115200);
  hal_board_begin();
  rp2040.wdt_begin(cfg::WATCHDOG_MS);   // SR-47
  fw_setup(cause, millis());
  attachInterrupt(digitalPinToInterrupt(cfg::PIN_ADS_DRDY), drdy_isr, FALLING);
}

void loop() {
  static uint32_t next = 0;
  uint32_t now = millis();
  if ((int32_t)(now - next) >= 0) {
    next = now + cfg::LOOP_MS;
    fw_loop(now);
  }
}
