// Hardware abstraction layer. The firmware core (everything else in src/) talks to the board only through
// these functions. hal_rp2040.cpp implements them on the real PCB-A. The browser simulator implements the
// same functions in JavaScript against a model of PCB-A, so the simulator runs this exact core code.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// GPIO. level 0 or 1. Pin numbers are RP2040 GPIO numbers (config.h).
void     hal_gpio_put(uint8_t pin, uint8_t level);
uint8_t  hal_gpio_get(uint8_t pin);
// LED_OE PWM duty in percent (0 = dark). /OE is active low; the HAL inverts.
void     hal_led_oe_duty(uint8_t pct);
// 12-bit ADC, channel 0..3 = GPIO26..29, reference 3.3 V.
uint16_t hal_adc_read(uint8_t ch);
// SPI0 to the ADS1292R, mode 1. The core drives ADS_CS itself.
uint8_t  hal_spi_xfer(uint8_t b);
void     hal_delay_us(uint32_t us);
// 1-Wire on SDA_X (J1 pin 7). reset returns 1 when a device answers with a presence pulse.
uint8_t  hal_ow_reset(void);
void     hal_ow_write(uint8_t b);
uint8_t  hal_ow_read(void);
// I2C0 to the LIS2DH12. Return 1 on ACK.
uint8_t  hal_i2c0_write(uint8_t addr, uint8_t reg, uint8_t val);
uint8_t  hal_i2c0_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t n);
// Audio over I2S to the MAX98357A. level is the linear amplitude, 0..1 of full scale, already capped by the core.
void     hal_audio_tone(uint16_t freq_hz, float level);
void     hal_audio_clip(uint8_t prompt_id, uint8_t lang, float level);   // P01..P35, lang 0 = en, 1 = sw
void     hal_audio_stop(void);
uint8_t  hal_audio_busy(void);   // 1 while a clip is still playing
// USB serial
void     hal_serial_write(const char *s, uint16_t n);
// Watchdog
void     hal_wdt_feed(void);

#ifdef __cplusplus
}
#endif
