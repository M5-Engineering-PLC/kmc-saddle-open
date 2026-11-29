// Chip drivers on top of hal.h: ADS1292R (SPI), DS18B20 (1-Wire on J1 pin 7), LIS2DH12 (I2C0), 2 x 74HC595.
#pragma once
#include <stdint.h>

namespace drv {

// ------------------------------------------------------------------ ADS1292R
struct AdsSample {
  int32_t ch1;        // respiration (demodulated), signed 24-bit code
  int32_t ch2;        // ECG, signed 24-bit code
  uint8_t loff;       // LOFF_STAT[4:0]: bit4 RLD, bit3 IN2N (RA), bit2 IN2P (LA), bit1 IN1N, bit0 IN1P
};
struct Ads1292r {
  uint8_t id;         // ID register, 0x73 for the ADS1292R
  uint8_t regs[12];   // configuration written at init (0x01..0x0B), for telemetry
  uint8_t ok;
  void init();        // reset, SDATAC, write the registers, START, RDATAC
  void read_sample(AdsSample &s);   // on DRDY low: clock out 9 bytes
  void power_down();
  static double code_to_uv(int32_t code, uint8_t gain);
};

// ------------------------------------------------------------------ DS18B20
enum TempResult : uint8_t { T_OK = 0, T_NO_PRESENCE = 1, T_CRC = 2, T_POWER_ON_VALUE = 3, T_BUSY = 4 };
struct Ds18b20 {
  uint8_t phase;      // 0 idle, 1 converting
  uint32_t t_start_ms;
  uint8_t start(uint32_t now_ms);              // returns T_OK or T_NO_PRESENCE
  TempResult read(double &temp_c);             // read scratchpad, check CRC
  static uint8_t crc8(const uint8_t *p, uint8_t n);
};

// ------------------------------------------------------------------ LIS2DH12
struct Lis2dh12 {
  uint8_t ok;
  int16_t last[3];
  uint8_t have_last;
  void init();
  uint8_t motion();   // 1 when the acceleration changed by more than the motion threshold since the last call
};

// ------------------------------------------------------------------ 74HC595 chain
// Bit i of the word drives: 0..7 = U10 QA..QH (D1..D8), 8..10 = U11 QA..QC (D9, D10, D11).
void leds_write(uint16_t word);

}  // namespace drv
