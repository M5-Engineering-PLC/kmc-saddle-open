#include "drivers.h"
#include "config.h"
#include "hal.h"

namespace drv {

// ------------------------------------------------------------------ ADS1292R (TI SBAS502C)
enum : uint8_t { ADS_RESET = 0x06, ADS_START = 0x08, ADS_STOP = 0x0A, ADS_RDATAC = 0x10, ADS_SDATAC = 0x11,
                 ADS_RREG = 0x20, ADS_WREG = 0x40 };

static uint8_t gain_bits(uint8_t g) {   // CHnSET GAIN[2:0]
  switch (g) { case 1: return 1; case 2: return 2; case 3: return 3; case 4: return 4;
               case 8: return 5; case 12: return 6; default: return 0; /* 6 */ }
}

static void ads_cmd(uint8_t c) {
  hal_gpio_put(cfg::PIN_ADS_CS, 0);
  hal_spi_xfer(c);
  hal_gpio_put(cfg::PIN_ADS_CS, 1);
  hal_delay_us(4);
}

static void ads_wreg(uint8_t reg, uint8_t val) {
  hal_gpio_put(cfg::PIN_ADS_CS, 0);
  hal_spi_xfer(ADS_WREG | reg);
  hal_spi_xfer(0);
  hal_spi_xfer(val);
  hal_gpio_put(cfg::PIN_ADS_CS, 1);
  hal_delay_us(4);
}

static uint8_t ads_rreg(uint8_t reg) {
  hal_gpio_put(cfg::PIN_ADS_CS, 0);
  hal_spi_xfer(ADS_RREG | reg);
  hal_spi_xfer(0);
  uint8_t v = hal_spi_xfer(0);
  hal_gpio_put(cfg::PIN_ADS_CS, 1);
  return v;
}

void Ads1292r::init() {
  hal_gpio_put(cfg::PIN_ADS_CS, 1);
  hal_gpio_put(cfg::PIN_ADS_START, 0);
  hal_gpio_put(cfg::PIN_ADS_RESET, 1);
  hal_delay_us(100000);                 // tPOR after power-up
  hal_gpio_put(cfg::PIN_ADS_RESET, 0);  // reset pulse
  hal_delay_us(10);
  hal_gpio_put(cfg::PIN_ADS_RESET, 1);
  hal_delay_us(100);
  ads_cmd(ADS_SDATAC);
  id = ads_rreg(0x00);
  regs[0x01] = 0x01;                    // CONFIG1: continuous, 250 SPS (SR-06)
  regs[0x02] = 0xE0;                    // CONFIG2: lead-off comparators on, reference buffer on, VREF 2.42 V
  regs[0x03] = 0x10;                    // LOFF: comparator 95 %, DC lead-off (external 10 M bias, TI Fig 68)
  regs[0x04] = (uint8_t)(gain_bits(cfg::RESP_PGA_GAIN) << 4);   // CH1SET: respiration, normal input
  regs[0x05] = (uint8_t)(gain_bits(cfg::ECG_PGA_GAIN) << 4);    // CH2SET: ECG, gain 1 (WO-11 B-ECG)
  regs[0x06] = 0x3C;                    // RLD_SENS: RLD on, RLD lead-off sense, RLD from CH2 P and N
  regs[0x07] = 0x0C;                    // LOFF_SENS: lead-off on IN2P (LA) and IN2N (RA)
  regs[0x08] = 0x00;                    // LOFF_STAT: clock divider 0
  regs[0x09] = 0xF2;                    // RESP1: demodulation and modulation on, phase 135 deg (ProtoCentral v3)
  regs[0x0A] = 0x03;                    // RESP2: 32 kHz excitation, RLDREF internal
  regs[0x0B] = 0x0C;                    // GPIO: both inputs
  for (uint8_t r = 0x01; r <= 0x0B; r++) ads_wreg(r, regs[r]);
  ok = (id & 0xF0) == 0x70;
  hal_gpio_put(cfg::PIN_ADS_START, 1);
  ads_cmd(ADS_RDATAC);
}

static int32_t s24(uint8_t a, uint8_t b, uint8_t c) {
  int32_t v = ((int32_t)a << 16) | ((int32_t)b << 8) | c;
  if (v & 0x800000) v -= 0x1000000;
  return v;
}

void Ads1292r::read_sample(AdsSample &s) {
  uint8_t b[9];
  hal_gpio_put(cfg::PIN_ADS_CS, 0);
  for (int i = 0; i < 9; i++) b[i] = hal_spi_xfer(0);
  hal_gpio_put(cfg::PIN_ADS_CS, 1);
  uint32_t status = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
  s.loff = (uint8_t)((status >> 15) & 0x1F);
  s.ch1 = s24(b[3], b[4], b[5]);
  s.ch2 = s24(b[6], b[7], b[8]);
}

void Ads1292r::power_down() {
  ads_cmd(ADS_SDATAC);
  ads_cmd(ADS_STOP);
  hal_gpio_put(cfg::PIN_ADS_START, 0);
  hal_gpio_put(cfg::PIN_ADS_RESET, 0);  // /PWDN low: power down
}

double Ads1292r::code_to_uv(int32_t code, uint8_t gain) {
  return code * (cfg::ADS_VREF_V / (gain * 8388607.0)) * 1e6;
}

// ------------------------------------------------------------------ DS18B20 (Maxim 19-7487)
uint8_t Ds18b20::crc8(const uint8_t *p, uint8_t n) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < n; i++) {
    uint8_t in = p[i];
    for (uint8_t j = 0; j < 8; j++) {
      uint8_t mix = (crc ^ in) & 1;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      in >>= 1;
    }
  }
  return crc;
}

uint8_t Ds18b20::start(uint32_t now_ms) {
  if (!hal_ow_reset()) { phase = 0; return T_NO_PRESENCE; }
  hal_ow_write(0xCC);   // skip ROM: one sensor on the bus
  hal_ow_write(0x44);   // convert T, 12 bit, 750 ms, powered from 3V3_SENS (not parasite)
  phase = 1;
  t_start_ms = now_ms;
  return T_OK;
}

TempResult Ds18b20::read(double &temp_c) {
  phase = 0;
  if (!hal_ow_reset()) return T_NO_PRESENCE;
  hal_ow_write(0xCC);
  hal_ow_write(0xBE);   // read scratchpad
  uint8_t sp[9];
  for (int i = 0; i < 9; i++) sp[i] = hal_ow_read();
  if (crc8(sp, 8) != sp[8]) return T_CRC;
  int16_t raw = (int16_t)((sp[1] << 8) | sp[0]);
  if (raw == 0x0550) return T_POWER_ON_VALUE;   // 85.0 C: the sensor reset during the conversion (supply dip)
  temp_c = raw / 16.0;
  return T_OK;
}

// ------------------------------------------------------------------ LIS2DH12 (ST DocID025056)
static const uint8_t LIS_ADDR = 0x18;   // SA0 to GND (netlist)

void Lis2dh12::init() {
  uint8_t who = 0;
  ok = hal_i2c0_read(LIS_ADDR, 0x0F, &who, 1) && who == 0x33;
  if (ok) {
    hal_i2c0_write(LIS_ADDR, 0x20, 0x27);   // CTRL_REG1: 10 Hz, X Y Z on
    hal_i2c0_write(LIS_ADDR, 0x23, 0x00);   // CTRL_REG4: +/-2 g
  }
  have_last = 0;
}

uint8_t Lis2dh12::motion() {
  if (!ok) return 0;
  uint8_t b[6];
  if (!hal_i2c0_read(LIS_ADDR, 0x28 | 0x80, b, 6)) return 0;
  int16_t a[3];
  int32_t d = 0;
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2 * i + 1] << 8) | b[2 * i]) >> 6;   // 10-bit normal mode, 4 mg per count
    if (have_last) { int32_t x = a[i] - last[i]; d += x < 0 ? -x : x; }
    last[i] = a[i];
  }
  uint8_t was = have_last;
  have_last = 1;
  return was && d > 25;   // about 0.1 g summed change in 100 ms
}

// ------------------------------------------------------------------ 74HC595 x 2
void leds_write(uint16_t word) {
  // 16 bits, most significant first: bit 15 ends in U11 QH, bit 0 in U10 QA.
  for (int i = 15; i >= 0; i--) {
    hal_gpio_put(cfg::PIN_LED_SER, (word >> i) & 1);
    hal_gpio_put(cfg::PIN_LED_SRCLK, 1);
    hal_gpio_put(cfg::PIN_LED_SRCLK, 0);
  }
  hal_gpio_put(cfg::PIN_LED_RCLK, 1);
  hal_gpio_put(cfg::PIN_LED_RCLK, 0);
}

}  // namespace drv
