// hal.h on the real PCB-A: RP2040 with the Arduino-Pico core (earlephilhower/arduino-pico).
// Built only for the RP2040 target. The simulator provides its own HAL (06_firmware/sim/).
#ifdef ARDUINO_ARCH_RP2040
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <I2S.h>
#include <LittleFS.h>
#include "hal.h"
#include "config.h"

static I2S i2s(OUTPUT);
static const uint32_t AUDIO_FS = 16000;

// ------------------------------------------------------------------ GPIO, ADC, PWM
extern "C" void hal_gpio_put(uint8_t pin, uint8_t level) { digitalWrite(pin, level ? HIGH : LOW); }
extern "C" uint8_t hal_gpio_get(uint8_t pin) { return digitalRead(pin) == HIGH; }
extern "C" void hal_led_oe_duty(uint8_t pct) {
  // /OE is active low: 100 % on = PWM low all the time
  if (pct == 0) { pinMode(cfg::PIN_LED_OE, OUTPUT); digitalWrite(cfg::PIN_LED_OE, HIGH); return; }
  analogWrite(cfg::PIN_LED_OE, 255 - (uint16_t)pct * 255 / 100);
}
extern "C" uint16_t hal_adc_read(uint8_t ch) { return (uint16_t)analogRead(26 + ch); }
extern "C" void hal_delay_us(uint32_t us) { if (us > 16000) delay(us / 1000); else delayMicroseconds(us); }

// ------------------------------------------------------------------ SPI0 (ADS1292R, mode 1)
extern "C" uint8_t hal_spi_xfer(uint8_t b) { return SPI.transfer(b); }

// ------------------------------------------------------------------ 1-Wire on SDA_X (GPIO2, R120 4.7k to 3V3_SENS)
static inline void ow_low() { pinMode(cfg::PIN_SDA_X, OUTPUT); digitalWrite(cfg::PIN_SDA_X, LOW); }
static inline void ow_release() { pinMode(cfg::PIN_SDA_X, INPUT); }
extern "C" uint8_t hal_ow_reset(void) {
  noInterrupts();
  ow_low(); delayMicroseconds(480); ow_release(); delayMicroseconds(70);
  uint8_t presence = digitalRead(cfg::PIN_SDA_X) == LOW;
  interrupts();
  delayMicroseconds(410);
  return presence;
}
static void ow_bit(uint8_t b) {
  noInterrupts();
  ow_low();
  if (b) { delayMicroseconds(6); ow_release(); delayMicroseconds(64); }
  else { delayMicroseconds(60); ow_release(); delayMicroseconds(10); }
  interrupts();
}
static uint8_t ow_rbit() {
  noInterrupts();
  ow_low(); delayMicroseconds(3); ow_release(); delayMicroseconds(10);
  uint8_t b = digitalRead(cfg::PIN_SDA_X);
  interrupts();
  delayMicroseconds(53);
  return b;
}
extern "C" void hal_ow_write(uint8_t b) { for (int i = 0; i < 8; i++) ow_bit((b >> i) & 1); }
extern "C" uint8_t hal_ow_read(void) { uint8_t v = 0; for (int i = 0; i < 8; i++) v |= ow_rbit() << i; return v; }

// ------------------------------------------------------------------ I2C0 (LIS2DH12)
extern "C" uint8_t hal_i2c0_write(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
extern "C" uint8_t hal_i2c0_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(addr, n) != n) return 0;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return 1;
}

// ------------------------------------------------------------------ audio: core 1 streams samples to I2S
static volatile uint8_t a_kind;          // 0 none, 1 tone, 2 clip, 3 placeholder beep for a missing clip
static volatile uint16_t a_freq;
static volatile float a_level;
static volatile uint32_t a_phase, a_count;
static File a_file;

extern "C" void hal_audio_tone(uint16_t hz, float level) { a_freq = hz; a_level = level; a_phase = 0; a_kind = 1; }
extern "C" void hal_audio_clip(uint8_t id, uint8_t lang, float level) {
  char name[16];
  snprintf(name, sizeof(name), "/P%02u_%s.raw", id, lang ? "sw" : "en");
  a_kind = 0;
  if (a_file) a_file.close();
  a_file = LittleFS.open(name, "r");
  a_level = level; a_count = 0;
  // no recorded clip yet (WO-7 not started): play two short 1 kHz beeps so the bring-up still hears the event
  a_kind = a_file ? 2 : 3;
}
extern "C" void hal_audio_stop(void) { a_kind = 0; }
extern "C" uint8_t hal_audio_busy(void) { return a_kind == 2 || a_kind == 3; }

void setup1() {
  i2s.setBCLK(cfg::PIN_I2S_BCLK);   // LRCLK = BCLK + 1 = GPIO14
  i2s.setDATA(cfg::PIN_I2S_DIN);
  i2s.setBitsPerSample(16);
  i2s.begin(AUDIO_FS);
}

void loop1() {
  int16_t s = 0;
  float lvl = a_level;
  switch (a_kind) {
    case 1: {   // square-rounded tone: triangle wave is gentle on the 8 ohm speaker
      uint32_t period = AUDIO_FS / (a_freq ? a_freq : 1);
      uint32_t p = a_phase++ % period;
      float tri = p < period / 2 ? (4.0f * p / period - 1.0f) : (3.0f - 4.0f * p / period);
      s = (int16_t)(tri * lvl * 32767);
      break;
    }
    case 2: {
      int16_t v;
      if (a_file.read((uint8_t *)&v, 2) == 2) s = (int16_t)(v * lvl);
      else { a_file.close(); a_kind = 0; }
      break;
    }
    case 3: {
      uint32_t c = a_count++;
      uint32_t ms = c / 16;
      if (ms >= 450) { a_kind = 0; break; }
      if (ms < 150 || (ms >= 300 && ms < 450)) s = (int16_t)(((c / 8) & 1 ? 1 : -1) * lvl * 32767);
      break;
    }
  }
  i2s.write(s);   // left slot (SD_MODE through R133 selects left)
  i2s.write(s);
}

// ------------------------------------------------------------------ serial, watchdog
extern "C" void hal_serial_write(const char *s, uint16_t n) { if (Serial) Serial.write((const uint8_t *)s, n); }
extern "C" void hal_wdt_feed(void) { rp2040.wdt_reset(); }

// ------------------------------------------------------------------ board bring-up used by the .ino
void hal_board_begin() {
  const uint8_t outs[] = {cfg::PIN_ADS_CS, cfg::PIN_ADS_START, cfg::PIN_ADS_RESET, cfg::PIN_PUCK_OFF, cfg::PIN_AUDIO_SD,
                          cfg::PIN_LED_SER, cfg::PIN_LED_SRCLK, cfg::PIN_LED_RCLK, cfg::PIN_CHG_EN1, cfg::PIN_CHG_EN2,
                          cfg::PIN_CHG_CE};
  // Drive the safe levels before switching each pin to output (WO-11 A1)
  digitalWrite(cfg::PIN_PUCK_OFF, HIGH); digitalWrite(cfg::PIN_CHG_CE, HIGH); digitalWrite(cfg::PIN_ADS_CS, HIGH);
  for (uint8_t p : outs) pinMode(p, OUTPUT);
  pinMode(cfg::PIN_LED_OE, OUTPUT); digitalWrite(cfg::PIN_LED_OE, HIGH);
  pinMode(cfg::PIN_ACK_BUTTON, INPUT);   // R146 100k pull-up on the board
  pinMode(cfg::PIN_CHG_PGOOD, INPUT_PULLUP);
  pinMode(cfg::PIN_CHG_STATUS, INPUT_PULLUP);
  pinMode(cfg::PIN_ADS_DRDY, INPUT);
  pinMode(cfg::PIN_SDA_X, INPUT);
  analogReadResolution(12);
  analogWriteFreq(2000);
  analogWriteRange(255);
  SPI.setRX(cfg::PIN_SPI_MISO); SPI.setSCK(cfg::PIN_SPI_SCK); SPI.setTX(cfg::PIN_SPI_MOSI);
  SPI.begin(false);
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE1));
  Wire.setSDA(cfg::PIN_SDA_0); Wire.setSCL(cfg::PIN_SCL_0);
  Wire.begin();
  Wire.setClock(400000);
  LittleFS.begin();
}
#endif
