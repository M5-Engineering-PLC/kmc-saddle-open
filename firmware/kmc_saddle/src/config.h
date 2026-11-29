// KMC Saddle v1 firmware: the one configuration file (SR-30).
// Every threshold, persistence time and hysteresis lives here. The firmware never changes them at run time.
// Thresholds marked DESIGN VALUE come from the bring-up record (SR-20, SR-21, SR-22) and need clinical review.
// Values marked FW CHOICE are firmware decisions that the record leaves open; the lead should confirm them.
#pragma once
#include <stdint.h>

namespace cfg {

// ---------------------------------------------------------------- firmware identity
static const char FW_VERSION[] = "kmc-saddle-fw 1.0.0-sim";

// ---------------------------------------------------------------- RP2040 pins (05_electronics/PCB-A/gpio_allocation.json)
enum Pin : uint8_t {
  PIN_SDA_0 = 0, PIN_SCL_0 = 1,          // LIS2DH12 (I2C0)
  PIN_SDA_X = 2, PIN_SCL_X = 3,          // J1 pins 7 and 8. v1: DS18B20 1-Wire on SDA_X (J1.7), SCL_X unused
  PIN_SPI_MISO = 4, PIN_ADS_CS = 5, PIN_SPI_SCK = 6, PIN_SPI_MOSI = 7,
  PIN_ADS_DRDY = 8, PIN_ADS_START = 9, PIN_ADS_RESET = 10,
  PIN_PUCK_OFF = 11,                      // Q1 AO3401A gate, high = 3V3_SENS off (R118 4.7k pull-up)
  PIN_I2S_DIN = 12, PIN_I2S_BCLK = 13, PIN_I2S_LRCLK = 14,
  PIN_AUDIO_SD = 15,                      // MAX98357A SD_MODE through R133 2k: high = on, left slot
  PIN_LED_SER = 16, PIN_LED_SRCLK = 17, PIN_LED_RCLK = 18,
  PIN_LED_OE = 19,                        // both 74HC595 /OE, active low, R134 4.7k pull-up (dark at reset)
  PIN_ACK_BUTTON = 20,                    // SW1 to GND, R146 100k pull-up: low = pressed
  PIN_CHG_EN1 = 21, PIN_CHG_EN2 = 22,     // BQ24074 input current mode
  PIN_CHG_CE = 23,                        // BQ24074 /CE, active low, R110 4.7k pull-up (charge off at reset)
  PIN_CHG_PGOOD = 24,                     // BQ24074 /PGOOD, low = VBUS good
  PIN_CHG_STATUS = 25,                    // BQ24074 /CHG, low = charging
  PIN_PIEZO_ADC = 26,                     // UNUSED: piezo chain DNP (M5, 21 Oct)
  PIN_CELL_TEMP_ADC = 27, PIN_VBAT_ADC = 28, PIN_VBUS_ADC = 29,
};
enum AdcCh : uint8_t { ADC_PIEZO = 0, ADC_CELL_TEMP = 1, ADC_VBAT = 2, ADC_VBUS = 3 };

// ---------------------------------------------------------------- analog front end (ADS1292R, D3)
static const uint16_t ECG_FS_HZ = 250;           // SR-06: 250 samples per second or more
static const uint8_t  ECG_PGA_GAIN = 1;          // WO-11 B-ECG: gain 2 and 6 clip on the 32 kHz carrier; gain 1 = LIMIT
static const uint8_t  RESP_PGA_GAIN = 1;
static const double   ADS_VREF_V = 2.42;
static const uint16_t RESP_DECIM = 2;            // respiration detector runs at 125 Hz (WO-11 Part B)

// ---------------------------------------------------------------- ECG detector (same as simulation/vitals_sim.py)
static const uint16_t QRS_INTEGRATION_MS = 120;
static const uint16_t QRS_THRESH_WINDOW_MS = 2000;
static const double   QRS_THRESH_FRACTION = 0.35;
static const uint16_t QRS_REFRACTORY_MS = 150;
static const uint8_t  HR_MEDIAN_BEATS = 8;
static const uint16_t HR_NO_BEAT_MS = 3000;      // FW CHOICE: no beat for 3 s with leads on -> HR falls (asystole is a brady alarm)
static const uint16_t HR_MIN_BPM = 40, HR_MAX_BPM = 250;   // SR-07 range

// ---------------------------------------------------------------- respiration detector (same as vitals_sim.py)
static const double   RESP_ENV_TAU_S = 30.0;
static const double   RESP_THRESH_FRACTION = 0.30;
static const double   RESP_NOISE_FLOOR_UV = 4 * 0.2615;  // 4 x in-band noise of the ADS1292R at 125 SPS
static const uint8_t  RR_MEDIAN_BREATHS = 5;

// ---------------------------------------------------------------- alarm thresholds (SR-20, SR-21, SR-22) DESIGN VALUES
static const double   T_HIGH_LO_C = 36.0;   // T <  36.0       high   (P12)
static const double   T_MED_LO_C  = 36.5;   // 36.0 <= T < 36.5 medium (P20)
static const double   T_MED_HI_C  = 37.5;   // 37.5 < T <= 38.0 medium (P21)
static const double   T_HIGH_HI_C = 38.0;   // T >  38.0       high   (P13)
static const double   T_HYST_C    = 0.1;    // FW CHOICE: a band clears only 0.1 C inside the normal side
static const uint16_t T_PERSIST_MS = 2000;  // FW CHOICE: two consecutive 1 s conversions
static const uint16_t HR_LOW_BPM = 100;     // high after 10 s (P11)
static const uint32_t HR_LOW_PERSIST_MS = 10000;
static const uint16_t HR_HIGH_BPM = 200;    // medium after 30 s (P22)
static const uint32_t HR_HIGH_PERSIST_MS = 30000;
static const uint16_t HR_HYST_BPM = 5;      // FW CHOICE
static const uint32_t APNOEA_MS = 20000;    // SR-05, high (P10)
static const uint32_t LEADOFF_PERSIST_MS = 2000;   // SR-08 asks for 10 s or less; medium (P30)
static const uint32_t TEMP_STALE_MS = 5000;        // SR-09; medium (P31)
static const double   CONTACT_RATE_C_PER_S = 0.02; // PROPOSED rule (PCB-B note 6.6, alarm_spec.py): falling faster = probe off skin
static const uint16_t CONTACT_WINDOW_S = 3;
static const uint16_t VBAT_LOW_MV = 3600;          // FW CHOICE: low priority (P33)
static const uint16_t VBAT_RESERVE_MV = 3500;      // FW CHOICE: medium priority (P34)
static const uint16_t VBAT_SHUTDOWN_MV = 3400;     // WO-11 A3: monitoring never runs on an unregulated 3V3 rail
static const uint16_t VBAT_HYST_MV = 50;
static const uint32_t VBAT_PERSIST_MS = 5000;
static const uint16_t VBUS_PRESENT_MV = 4000;
static const uint32_t ACQ_RECOVER_MS = 10000;      // SR-47: readings marked invalid after a watchdog restart

// ---------------------------------------------------------------- alarm behaviour (SR-23, SR-24, SR-27, D7)
static const uint32_t ESCALATE_MS = 30000;         // medium and low go to tones if not acknowledged in 30 s
static const uint32_t AUDIO_PAUSE_MS = 120000;     // acknowledge pauses audio for 120 s
static const uint32_t PROMPT_REPEAT_MS = 15000;    // FW CHOICE: quiet prompt repeats every 15 s until acknowledged
static const uint16_t BUTTON_DEBOUNCE_MS = 30;

// ---------------------------------------------------------------- audio (MAX98357A, 6 dB, 8 ohm FS1511)
// WO-11 A7: full scale at VBAT 4.2 V is about 1.1 W, 4 x the speaker rating. The firmware caps every sound at 250 mW.
static const double   SPEAKER_CAP_W = 0.25;
static const double   AMP_FULLSCALE_W_AT_4V2 = 1.1;
static const uint16_t TONE_HIGH_HZ = 880, TONE_MED_HZ = 660, TONE_LOW_HZ = 520;   // FW CHOICE, IEC 60601-1-8 timing open
// Levels are fractions of the capped amplitude (power goes with the square).
static const double   VOICE_QUIET_LEVEL = 0.25;    // -12 dB: quiet prompt for medium and low before escalation
static const double   VOICE_LOUD_LEVEL = 0.71;     // -3 dB: prompt after a high tone burst
static const double   TONE_LEVEL = 1.0;            // tone at the cap

// ---------------------------------------------------------------- LEDs (SR-28, SR-29)
static const uint16_t LED_HIGH_PERIOD_MS = 500;    // red flash 2 Hz (IEC 60601-1-8: 1.4 to 2.8 Hz)
static const uint16_t LED_MED_PERIOD_MS = 1600;    // yellow flash 0.625 Hz (0.4 to 0.8 Hz)
static const uint32_t STATUS_FLASH_PERIOD_MS = 10000;   // dim green flash every 10 s
static const uint16_t STATUS_FLASH_ON_MS = 80;
static const uint8_t  LED_DIM_DUTY_PCT = 15;       // LED_OE PWM duty for the dim status flash
static const uint8_t  LED_ALARM_DUTY_PCT = 100;

// ---------------------------------------------------------------- charging (D24, D28, WO-11 A2)
static const double   CHG_FULL_RATE_MIN_C = 16.0, CHG_FULL_RATE_MAX_C = 45.0;  // 0.5C allowed here, USB500
static const double   CHG_MIN_C = 5.0, CHG_MAX_C = 45.0;                      // 0.2C (USB100) here, off outside
static const double   CELL_TEMP_INVALID_C = -273.0;   // TH2 open or shorted; fails every charge window (fail safe)

// ---------------------------------------------------------------- dividers on PCB-A (netlist)
static const double   VBAT_DIV = 2.0;   // R113 100k / R114 100k
static const double   VBUS_DIV = 2.0;   // R115 100k / R116 100k
static const double   ADC_VREF_V = 3.3;
static const double   NTC_PULLUP_OHM = 10000.0;  // R117 to 3V3_MCU, TH2 10k B3380 to GND
static const double   NTC_R25_OHM = 10000.0, NTC_B = 3380.0;

// ---------------------------------------------------------------- timing
static const uint16_t LOOP_MS = 10;
static const uint16_t DS18B20_PERIOD_MS = 1000;
static const uint16_t DS18B20_CONVERT_MS = 750;
static const uint32_t WATCHDOG_MS = 2000;
static const uint16_t SUMMARY_PERIOD_MS = 1000;

}  // namespace cfg
