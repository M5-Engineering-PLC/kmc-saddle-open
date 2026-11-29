// KMC Saddle v1 firmware core: modes, alarm state machine (D14, SR-20 to SR-29), LEDs, audio, power, telemetry.
// Entry points: fw_setup() once after reset, fw_on_drdy() on every ADS1292R DRDY falling edge (250 Hz),
// fw_loop() every 10 ms. Everything below talks to the board through hal.h only.
#pragma once
#include <stdint.h>
#include "drivers.h"
#include "dsp.h"

namespace fw {

enum Mode : uint8_t { M_BOOT = 0, M_MONITOR = 1, M_CHARGING = 2, M_SHUTDOWN = 3 };
enum Prio : uint8_t { P_NONE = 0, P_LOW = 1, P_MED = 2, P_HIGH = 3 };
enum Icon : uint8_t { I_TEMP = 0, I_BREATH = 1, I_HEART = 2, I_SENSOR = 3, I_BATTERY = 4 };
enum Cond : uint8_t {
  C_APNOEA, C_HR_LOW, C_T_COLD_HIGH, C_T_HOT_HIGH,          // high (SR-20)
  C_HR_HIGH, C_T_COLD_MED, C_T_WARM_MED,                     // medium (SR-21)
  C_LEAD_OFF, C_PROBE_STALE, C_PROBE_CONTACT, C_USB_LEADS,   // technical, medium (SR-22)
  C_BATT_RESERVE, C_BATT_LOW, C_WDT_RESTART,                 // technical, medium / low / low
  N_COND
};
enum ResetCause : uint8_t { RC_POWER_ON = 0, RC_WATCHDOG = 1 };
enum AudioKind : uint8_t { AK_NONE = 0, AK_TONE = 1, AK_CLIP = 2 };

extern const uint8_t COND_PRIO[N_COND];
extern const uint8_t COND_PROMPT[N_COND];
extern const uint8_t COND_ICON[N_COND];
extern const char *const COND_NAME[N_COND];

struct State {
  uint32_t now_ms, boot_ms;
  uint8_t mode, reset_cause, lang;
  // acquisition
  uint32_t ecg_seq, ecg_lost, samples_seen;
  uint8_t loff;                // last LOFF_STAT
  uint8_t leads_ok;            // RA, LA and RLD all on (debounced 2 s for the alarm)
  uint8_t any_lead_on;
  uint32_t lead_off_since, all_off_since;
  double ecg_uv, ecg_filt_uv, resp_uv, resp_filt_uv, resp_thr_uv;
  uint8_t beat, breath;        // 1 on the loop that saw a beat or a breath
  int16_t hr_bpm, rr_bpm;      // -1 unknown
  uint32_t ms_since_breath, ms_since_beat;
  uint8_t motion;
  // temperature
  double temp_c;
  uint8_t temp_valid, temp_last_result, temp_contact_lost;
  uint8_t recovering;          // SR-47: within ACQ_RECOVER_MS of a watchdog restart; readings are reported invalid
  uint32_t temp_last_ok_ms, temp_reads, temp_errors;
  double temp_hist[8];
  uint8_t temp_hist_n;
  uint8_t temp_band;           // 0 cold high, 1 cold med, 2 normal, 3 warm med, 4 hot high
  // power
  uint16_t vbat_mv, vbus_mv;
  double cell_temp_c;          // CELL_TEMP_INVALID_C when TH2 reads open or shorted
  uint8_t usb, pgood, charging, charge_mode;   // charge_mode 0 off, 1 USB100 (0.2C), 2 USB500 (0.5C)
  // alarms
  uint8_t active[N_COND];
  uint32_t onset_ms[N_COND];
  uint8_t acked[N_COND];
  uint8_t top_prio, top_cond, escalated;
  uint32_t pause_until_ms;
  uint8_t any_sounded;
  // outputs
  uint16_t led_word;
  uint8_t led_duty, amp_on, puck_on;
  uint8_t audio_kind, audio_id;
  uint16_t audio_freq;
  float audio_level;           // capped amplitude 0..1 of full scale
  // chip status
  drv::Ads1292r ads;
  drv::Ds18b20 ds;
  drv::Lis2dh12 acc;
  // for the scope
  uint32_t beats_total, breaths_total;
  uint8_t telemetry;           // 0 off, 1 summary each second, 2 summary + every ECG sample (SR-06)
};

extern State g;

}  // namespace fw

extern "C" {
void fw_setup(uint8_t reset_cause, uint32_t now_ms);
void fw_on_drdy(void);
void fw_loop(uint32_t now_ms);
}
