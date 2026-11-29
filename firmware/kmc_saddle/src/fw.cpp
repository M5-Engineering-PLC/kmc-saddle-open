#include "fw.h"
#include "config.h"
#include "hal.h"

namespace fw {

State g;
static dsp::EcgDetector ecg;
static dsp::RespDetector resp;

const uint8_t COND_PRIO[N_COND] = {
  P_HIGH, P_HIGH, P_HIGH, P_HIGH,
  P_MED, P_MED, P_MED,
  P_MED, P_MED, P_MED, P_MED,
  P_MED, P_LOW, P_LOW};
// Voice prompt ids from 04_alerts/KMC-Vest_Voice_Prompts_2026-10-05.csv. P36 is NEW (no row in the script yet).
const uint8_t COND_PROMPT[N_COND] = {10, 11, 12, 13, 22, 20, 21, 30, 31, 36, 32, 34, 33, 35};
const uint8_t COND_ICON[N_COND] = {
  I_BREATH, I_HEART, I_TEMP, I_TEMP,
  I_HEART, I_TEMP, I_TEMP,
  I_SENSOR, I_SENSOR, I_SENSOR, I_BATTERY,
  I_BATTERY, I_BATTERY, I_SENSOR};
const char *const COND_NAME[N_COND] = {
  "apnoea", "hr_low", "temp_cold_high", "temp_hot_high",
  "hr_high", "temp_cold_med", "temp_warm_med",
  "lead_off", "probe_stale", "probe_contact", "usb_with_leads",
  "batt_reserve", "batt_low", "watchdog_restart"};

// ------------------------------------------------------------------ small helpers (no libc on the simulator build)
static void zero(void *p, uint32_t n) { uint8_t *b = (uint8_t *)p; while (n--) *b++ = 0; }

struct Out {
  char buf[256];
  uint16_t n;
  void clear() { n = 0; }
  void c(char ch) { if (n < sizeof(buf) - 1) buf[n++] = ch; }
  void s(const char *t) { while (*t) c(*t++); }
  void i(int32_t v) {
    if (v < 0) { c('-'); v = -v; }
    char t[12]; int k = 0;
    do { t[k++] = (char)('0' + v % 10); v /= 10; } while (v);
    while (k) c(t[--k]);
  }
  void f(double v, int dec) {
    if (v < 0) { c('-'); v = -v; }
    int32_t m = 1; for (int k = 0; k < dec; k++) m *= 10;
    int32_t x = (int32_t)(v * m + 0.5);
    i(x / m);
    if (dec) { c('.'); int32_t r = x % m; for (int32_t d = m / 10; d; d /= 10) { c((char)('0' + r / d)); r %= d; } }
  }
  void kv(const char *k) { c('"'); s(k); s("\":"); }
  void send() { c('\n'); hal_serial_write(buf, n); clear(); }
};
static Out out;

// ------------------------------------------------------------------ sample ring (filled in the DRDY interrupt)
static drv::AdsSample ring[32];
static volatile uint8_t ring_head, ring_tail;
static uint32_t acq_start_ms;
static uint8_t acq_on;

// ------------------------------------------------------------------ timers
static uint32_t t_last_summary, t_last_motion, t_ds_next, t_hr_low_since, t_hr_high_since;
static uint32_t t_vbat_low_since, t_vbat_res_since, t_vbat_off_since, t_band_since, t_btn_change;
static uint8_t btn_raw, btn_state, cand_band;
static uint32_t t_shutdown_at;

// audio sequencer
static uint8_t aud_prog;     // 0 idle, 1 high, 2 medium tone, 3 low tone, 4 quiet prompt only, 5 info clip
static uint8_t aud_step;
static uint32_t aud_next_ms, aud_last_prompt_ms, aud_idle_since;
static uint8_t info_queue;   // prompt id of a pending info clip (P01, P02, P03)

// ------------------------------------------------------------------ outputs
static double amp_cap() {   // largest amplitude that keeps the speaker at or under 250 mW (WO-11 A7)
  return dsp::sqrt_(cfg::SPEAKER_CAP_W / cfg::AMP_FULLSCALE_W_AT_4V2);
}

static void amp_enable(uint8_t on) {
  g.amp_on = on;
  hal_gpio_put(cfg::PIN_AUDIO_SD, on);
}

static void play_tone(uint16_t hz, double level) {
  amp_enable(1);
  g.audio_kind = AK_TONE; g.audio_freq = hz; g.audio_id = 0;
  g.audio_level = (float)(level * amp_cap());
  hal_audio_tone(hz, g.audio_level);
}

static void play_clip(uint8_t id, double level) {
  amp_enable(1);
  g.audio_kind = AK_CLIP; g.audio_id = id; g.audio_freq = 0;
  g.audio_level = (float)(level * amp_cap());
  hal_audio_clip(id, g.lang, g.audio_level);
}

static void audio_silence() {
  if (g.audio_kind != AK_NONE) hal_audio_stop();
  g.audio_kind = AK_NONE; g.audio_id = 0; g.audio_freq = 0; g.audio_level = 0;
}

static uint32_t t_puck_on;
static void set_puck(uint8_t on) {
  if (on && !g.puck_on) t_puck_on = g.now_ms;
  g.puck_on = on;
  hal_gpio_put(cfg::PIN_PUCK_OFF, on ? 0 : 1);
}

static void set_charger(uint8_t mode) {   // 0 off, 1 USB100, 2 USB500 (BQ24074 SLUS810 table 2)
  g.charge_mode = mode;
  hal_gpio_put(cfg::PIN_CHG_CE, mode ? 0 : 1);
  hal_gpio_put(cfg::PIN_CHG_EN1, mode == 2 ? 1 : 0);
  hal_gpio_put(cfg::PIN_CHG_EN2, 0);
}

// ------------------------------------------------------------------ telemetry
static void emit_event(const char *ev, const char *detail) {
  if (!g.telemetry) return;
  out.clear(); out.c('{'); out.kv("t_ms"); out.i((int32_t)g.now_ms); out.s(",\"event\":\"");
  out.s(ev); out.c('"');
  if (detail) { out.s(",\"detail\":\""); out.s(detail); out.c('"'); }
  out.c('}'); out.send();
}

static const char *prio_name(uint8_t p) {
  return p == P_HIGH ? "high" : p == P_MED ? "medium" : p == P_LOW ? "low" : "none";
}
static const char *mode_name(uint8_t m) {
  return m == M_BOOT ? "boot" : m == M_MONITOR ? "monitor" : m == M_CHARGING ? "charging" : "shutdown";
}

static void emit_summary() {
  out.clear(); out.c('{');
  out.kv("t_ms"); out.i((int32_t)g.now_ms);
  out.s(",\"mode\":\""); out.s(mode_name(g.mode)); out.c('"');
  out.c(','); out.kv("hr"); if (g.hr_bpm >= 0) out.i(g.hr_bpm); else out.s("null");
  out.c(','); out.kv("rr"); if (g.rr_bpm >= 0) out.i(g.rr_bpm); else out.s("null");
  out.c(','); out.kv("temp_c"); if (g.temp_valid && !g.recovering) out.f(g.temp_c, 2); else out.s("null");
  // temp_alarm and temp_reason follow the bench frame contract (10_verification/circuit_review/bench/dut.py)
  uint8_t tp = P_NONE; const char *why = "temperature";
  if (g.active[C_PROBE_STALE]) { tp = P_MED; why = "stale"; }
  else if (g.active[C_PROBE_CONTACT]) { tp = P_MED; why = "check sensor placement"; }
  else if (g.active[C_T_COLD_HIGH] || g.active[C_T_HOT_HIGH]) tp = P_HIGH;
  else if (g.active[C_T_COLD_MED] || g.active[C_T_WARM_MED]) tp = P_MED;
  out.s(",\"temp_alarm\":\""); out.s(prio_name(tp)); out.s("\",\"temp_reason\":\""); out.s(why); out.c('"');
  out.c(','); out.kv("leads"); out.i(g.leads_ok);
  out.c(','); out.kv("vbat_mv"); out.i(g.vbat_mv);
  out.c(','); out.kv("usb"); out.i(g.usb);
  out.c(','); out.kv("seq"); out.i((int32_t)g.ecg_seq);
  out.c(','); out.kv("lost"); out.i((int32_t)g.ecg_lost);
  out.s(",\"alarm\":\""); out.s(prio_name(g.top_prio)); out.c('"');
  if (g.top_prio) { out.s(",\"cond\":\""); out.s(COND_NAME[g.top_cond]); out.c('"'); }
  out.c('}'); out.send();
}

static void emit_sample(double ecg_uv, uint8_t lost) {
  out.clear(); out.c('{');
  out.kv("seq"); out.i((int32_t)g.ecg_seq);
  out.c(','); out.kv("t_ms"); out.i((int32_t)g.now_ms);
  out.c(','); out.kv("ecg"); out.f(ecg_uv, 1);
  out.s(",\"lost\":"); out.s(lost ? "true" : "false");
  out.c('}'); out.send();
}

// ------------------------------------------------------------------ acquisition
static void acquisition_start() {
  g.ads.init();
  ecg.init(cfg::ECG_FS_HZ);
  resp.init();
  ring_head = ring_tail = 0;
  acq_start_ms = g.now_ms;
  g.samples_seen = 0;
  acq_on = 1;
}

static void acquisition_stop() {
  g.ads.power_down();
  acq_on = 0;
}

static uint8_t pending_lost;

static void process_samples() {
  g.beat = 0; g.breath = 0;
  while (ring_tail != ring_head) {
    drv::AdsSample s = ring[ring_tail];
    ring_tail = (uint8_t)((ring_tail + 1) & 31);
    g.samples_seen++;
    g.ecg_seq++;
    g.loff = s.loff;
    uint8_t ra_off = (s.loff >> 3) & 1, la_off = (s.loff >> 2) & 1, rld_off = (s.loff >> 4) & 1;
    uint8_t on_now = !(ra_off || la_off || rld_off);
    g.any_lead_on = !(ra_off && la_off && rld_off);
    g.ecg_uv = drv::Ads1292r::code_to_uv(s.ch2, cfg::ECG_PGA_GAIN);
    g.resp_uv = drv::Ads1292r::code_to_uv(s.ch1, cfg::RESP_PGA_GAIN);
    if (on_now) {
      g.lead_off_since = 0;
      ecg.step(g.ecg_uv);
      if (ecg.beat_flag) { g.beat = 1; g.beats_total++; }
      if (resp.step(g.resp_uv) && resp.breath_flag) { g.breath = 1; g.breaths_total++; }
    } else {
      if (!g.lead_off_since) g.lead_off_since = g.now_ms ? g.now_ms : 1;
      ecg.reset_hr();
      resp.restart_timer();
    }
    if (g.any_lead_on) g.all_off_since = 0;
    else if (!g.all_off_since) g.all_off_since = g.now_ms ? g.now_ms : 1;
    g.ecg_filt_uv = ecg.y_last;
    g.resp_filt_uv = resp.y_last;
    g.resp_thr_uv = resp.thr_last;
    if (g.telemetry >= 2) emit_sample(g.ecg_uv, pending_lost);
    pending_lost = 0;
  }
  if (acq_on) {   // SR-06: every sample kept or flagged
    uint32_t expected = (g.now_ms - acq_start_ms) * cfg::ECG_FS_HZ / 1000;
    if (expected > g.samples_seen + g.ecg_lost + 3) {
      uint32_t d = expected - g.samples_seen - g.ecg_lost - 3;
      g.ecg_lost += d;
      g.ecg_seq += d;   // the sequence jumps; the next sample frame carries lost=true
      pending_lost = 1;
    }
  }
  g.leads_ok = !(g.lead_off_since && g.now_ms - g.lead_off_since >= cfg::LEADOFF_PERSIST_MS);
  g.hr_bpm = ecg.hr_bpm(cfg::ECG_FS_HZ);
  g.ms_since_beat = (ecg.n - ecg.last_peak_n) * 4;
  g.rr_bpm = resp.rr_bpm();
  g.ms_since_breath = resp.ms_since_breath();
}

// ------------------------------------------------------------------ power measurements
static void read_power() {
  uint16_t vb = (uint16_t)(hal_adc_read(cfg::ADC_VBAT) * cfg::ADC_VREF_V * cfg::VBAT_DIV * 1000.0 / 4095.0);
  uint16_t vu = (uint16_t)(hal_adc_read(cfg::ADC_VBUS) * cfg::ADC_VREF_V * cfg::VBUS_DIV * 1000.0 / 4095.0);
  g.vbat_mv = g.vbat_mv ? (uint16_t)((g.vbat_mv * 7u + vb) / 8u) : vb;
  g.vbus_mv = vu;
  double v = hal_adc_read(cfg::ADC_CELL_TEMP) * cfg::ADC_VREF_V / 4095.0;
  if (v > 0.01 && v < cfg::ADC_VREF_V - 0.01) {
    double r = cfg::NTC_PULLUP_OHM * v / (cfg::ADC_VREF_V - v);
    g.cell_temp_c = 1.0 / (1.0 / 298.15 + dsp::ln_(r / cfg::NTC_R25_OHM) / cfg::NTC_B) - 273.15;
  } else {
    g.cell_temp_c = cfg::CELL_TEMP_INVALID_C;   // TH2 open or shorted: outside every charge window, so charging stops
  }
  g.pgood = hal_gpio_get(cfg::PIN_CHG_PGOOD) == 0;
  g.charging = hal_gpio_get(cfg::PIN_CHG_STATUS) == 0;
  g.usb = g.vbus_mv >= cfg::VBUS_PRESENT_MV;
}

// ------------------------------------------------------------------ temperature (DS18B20 on J1 pin 7)
static uint8_t classify(double t) {
  if (t < cfg::T_HIGH_LO_C) return 0;
  if (t < cfg::T_MED_LO_C) return 1;
  if (t > cfg::T_HIGH_HI_C) return 4;
  if (t > cfg::T_MED_HI_C) return 3;
  return 2;
}

static uint8_t severity(uint8_t band) { return band == 0 || band == 4 ? 2 : band == 1 || band == 3 ? 1 : 0; }

static void temperature_task() {
  if (!g.puck_on) return;
  if (g.ds.phase == 0 && (int32_t)(g.now_ms - t_ds_next) >= 0) {
    t_ds_next = g.now_ms + cfg::DS18B20_PERIOD_MS;
    if (g.ds.start(g.now_ms) != drv::T_OK) { g.temp_last_result = drv::T_NO_PRESENCE; g.temp_errors++; }
  } else if (g.ds.phase == 1 && g.now_ms - g.ds.t_start_ms >= cfg::DS18B20_CONVERT_MS) {
    double t = 0;
    drv::TempResult r = g.ds.read(t);
    g.temp_last_result = r;
    g.temp_reads++;
    if (r == drv::T_OK) {
      g.temp_c = t;
      g.temp_last_ok_ms = g.now_ms;
      if (g.temp_hist_n < 8) g.temp_hist[g.temp_hist_n++] = t;
      else { for (int i = 0; i < 7; i++) g.temp_hist[i] = g.temp_hist[i + 1]; g.temp_hist[7] = t; }
    } else {
      g.temp_errors++;
    }
  }
  g.temp_valid = g.temp_last_ok_ms && g.now_ms - g.temp_last_ok_ms < cfg::TEMP_STALE_MS;
  if (!g.temp_valid) g.temp_hist_n = 0;
  // PROPOSED contact rule (alarm_spec.py): a fall faster than 0.02 C/s over 3 s means the probe left the skin
  g.temp_contact_lost = 0;
  uint8_t n = cfg::CONTACT_WINDOW_S;
  if (g.temp_valid && g.temp_hist_n >= n) {
    double rate = (g.temp_hist[g.temp_hist_n - n] - g.temp_hist[g.temp_hist_n - 1]) / (n - 1);
    g.temp_contact_lost = rate > cfg::CONTACT_RATE_C_PER_S;
  }
}

// ------------------------------------------------------------------ alarm conditions
static void set_cond(uint8_t c, uint8_t on) {
  if (on && !g.active[c]) {
    g.active[c] = 1; g.onset_ms[c] = g.now_ms; g.acked[c] = 0;
    // SR-27: a new high-priority condition stops the audio pause
    if (COND_PRIO[c] == P_HIGH && g.pause_until_ms) { g.pause_until_ms = 0; emit_event("pause_cancelled", COND_NAME[c]); }
    emit_event("alarm_on", COND_NAME[c]);
  } else if (!on && g.active[c]) {
    g.active[c] = 0;
    emit_event("alarm_off", COND_NAME[c]);
  }
}

static void clear_all_conds() { for (uint8_t c = 0; c < N_COND; c++) if (c != C_WDT_RESTART) set_cond(c, 0); }

static void evaluate_conditions() {
  uint8_t recovering = g.reset_cause == RC_WATCHDOG && g.now_ms - g.boot_ms < cfg::ACQ_RECOVER_MS;   // SR-47
  g.recovering = recovering;
  if (recovering) g.rr_bpm = -1;
  uint8_t contact = g.leads_ok && !g.lead_off_since;
  // technical: electrodes
  set_cond(C_LEAD_OFF, !g.leads_ok);
  // respiration (SR-05): only with valid contact. Invalid contact is the lead-off technical alarm instead.
  if (!contact || recovering) resp.restart_timer();
  set_cond(C_APNOEA, contact && !recovering && g.ms_since_breath >= cfg::APNOEA_MS);
  // heart rate (SR-20, SR-21)
  int16_t hr = g.hr_bpm;
  if (contact && g.ms_since_beat > cfg::HR_NO_BEAT_MS) {
    int16_t slow = (int16_t)(60000u / g.ms_since_beat);
    if (hr < 0 || slow < hr) hr = slow;   // no beats: the rate falls toward 0
  }
  if (!contact || recovering) hr = -1;
  g.hr_bpm = hr;
  if (hr >= 0 && hr < (int16_t)cfg::HR_LOW_BPM) { if (!t_hr_low_since) t_hr_low_since = g.now_ms; }
  else if (hr < 0 || hr >= (int16_t)(cfg::HR_LOW_BPM + (g.active[C_HR_LOW] ? cfg::HR_HYST_BPM : 0))) t_hr_low_since = 0;
  set_cond(C_HR_LOW, t_hr_low_since && g.now_ms - t_hr_low_since >= cfg::HR_LOW_PERSIST_MS);
  if (hr > (int16_t)cfg::HR_HIGH_BPM) { if (!t_hr_high_since) t_hr_high_since = g.now_ms; }
  else if (hr < 0 || hr <= (int16_t)(cfg::HR_HIGH_BPM - (g.active[C_HR_HIGH] ? cfg::HR_HYST_BPM : 0))) t_hr_high_since = 0;
  set_cond(C_HR_HIGH, t_hr_high_since && g.now_ms - t_hr_high_since >= cfg::HR_HIGH_PERSIST_MS);
  // temperature (SR-09, SR-20, SR-21, PCB-B note 6.6)
  uint8_t stale = g.puck_on && g.now_ms - t_puck_on > cfg::TEMP_STALE_MS && !g.temp_valid;
  set_cond(C_PROBE_STALE, stale);
  set_cond(C_PROBE_CONTACT, g.temp_valid && g.temp_contact_lost);
  uint8_t band = 2;
  if (g.temp_valid && !g.temp_contact_lost && !recovering) {
    uint8_t raw = classify(g.temp_c);
    if (severity(raw) < severity(g.temp_band)) {   // toward normal: needs the hysteresis margin
      double t = g.temp_band < 2 ? g.temp_c - cfg::T_HYST_C : g.temp_c + cfg::T_HYST_C;
      raw = classify(t);
      if (severity(raw) > severity(g.temp_band)) raw = g.temp_band;
    }
    if (raw != cand_band) { cand_band = raw; t_band_since = g.now_ms; }
    band = (g.now_ms - t_band_since >= cfg::T_PERSIST_MS) ? cand_band : g.temp_band;
  } else {
    cand_band = 2;
  }
  g.temp_band = band;
  set_cond(C_T_COLD_HIGH, band == 0);
  set_cond(C_T_COLD_MED, band == 1);
  set_cond(C_T_WARM_MED, band == 3);
  set_cond(C_T_HOT_HIGH, band == 4);
  // power (SR-22)
  uint16_t h = cfg::VBAT_HYST_MV;
  if (g.vbat_mv < cfg::VBAT_LOW_MV) { if (!t_vbat_low_since) t_vbat_low_since = g.now_ms; }
  else if (g.vbat_mv >= cfg::VBAT_LOW_MV + h) t_vbat_low_since = 0;
  if (g.vbat_mv < cfg::VBAT_RESERVE_MV) { if (!t_vbat_res_since) t_vbat_res_since = g.now_ms; }
  else if (g.vbat_mv >= cfg::VBAT_RESERVE_MV + h) t_vbat_res_since = 0;
  uint8_t reserve = t_vbat_res_since && g.now_ms - t_vbat_res_since >= cfg::VBAT_PERSIST_MS;
  uint8_t low = t_vbat_low_since && g.now_ms - t_vbat_low_since >= cfg::VBAT_PERSIST_MS;
  set_cond(C_BATT_RESERVE, reserve);
  set_cond(C_BATT_LOW, low && !reserve);
  set_cond(C_USB_LEADS, g.usb && g.any_lead_on);
}

// ------------------------------------------------------------------ arbitration and the acknowledge button
static void arbitrate() {
  g.top_prio = P_NONE; g.top_cond = 0;
  for (uint8_t c = 0; c < N_COND; c++) {
    if (!g.active[c]) continue;
    uint8_t p = COND_PRIO[c];
    if (p > g.top_prio || (p == g.top_prio && g.onset_ms[c] < g.onset_ms[g.top_cond])) { g.top_prio = p; g.top_cond = c; }
  }
  if (g.pause_until_ms && (int32_t)(g.now_ms - g.pause_until_ms) >= 0) {
    g.pause_until_ms = 0;
    for (uint8_t c = 0; c < N_COND; c++) if (g.active[c]) { g.acked[c] = 0; g.onset_ms[c] = g.now_ms; }   // escalation restarts
    emit_event("pause_end", 0);
  }
  if (g.top_prio == P_NONE) {
    if (g.any_sounded && g.mode == M_MONITOR) { info_queue = 3; g.any_sounded = 0; }   // P03 alarm cleared
    g.pause_until_ms = 0;
  }
  g.escalated = g.top_prio != P_NONE && g.top_prio != P_HIGH && !g.acked[g.top_cond] &&
                g.now_ms - g.onset_ms[g.top_cond] >= cfg::ESCALATE_MS;
}

static void on_ack() {
  emit_event("button", "ack");
  if (g.top_prio == P_NONE) return;
  g.pause_until_ms = g.now_ms + cfg::AUDIO_PAUSE_MS;
  for (uint8_t c = 0; c < N_COND; c++) if (g.active[c]) g.acked[c] = 1;
  if (g.active[C_WDT_RESTART]) set_cond(C_WDT_RESTART, 0);   // the restart notice latches until acknowledged
  audio_silence();
  aud_prog = 0;
  info_queue = 2;   // P02 sound paused for two minutes
}

static void button_task() {
  uint8_t raw = hal_gpio_get(cfg::PIN_ACK_BUTTON) == 0;
  if (raw != btn_raw) { btn_raw = raw; t_btn_change = g.now_ms; }
  if (raw != btn_state && g.now_ms - t_btn_change >= cfg::BUTTON_DEBOUNCE_MS) {
    btn_state = raw;
    if (btn_state && g.mode == M_MONITOR) on_ack();
  }
}

// ------------------------------------------------------------------ audio (SR-23, SR-24, SR-27, D7)
// Tone pattern: on/off times in ms. High = 3 + 2 pulses, medium = 3 pulses, low = 2 pulses (FW CHOICE;
// the IEC 60601-1-8 timing is open in the record, section 7).
static const uint16_t PAT_HIGH[] = {150, 100, 150, 100, 150, 400, 150, 100, 150, 0};
static const uint16_t PAT_MED[] = {200, 150, 200, 150, 200, 0};
static const uint16_t PAT_LOW[] = {200, 200, 200, 0};

static void audio_task() {
  // clip end
  if (g.audio_kind == AK_CLIP && !hal_audio_busy()) { g.audio_kind = AK_NONE; g.audio_id = 0; g.audio_level = 0; }
  uint8_t paused = g.pause_until_ms != 0;
  uint8_t want = 0;
  if (g.mode == M_MONITOR && g.top_prio && !paused) {
    if (g.top_prio == P_HIGH) want = 1;
    else if (g.escalated) want = g.top_prio == P_MED ? 2 : 3;
    else want = 4;
  }
  if (want != aud_prog) {
    // a change of program starts the new one at once, so a high alarm interrupts any prompt (SR-23)
    audio_silence();
    aud_prog = want; aud_step = 0; aud_next_ms = g.now_ms;
    if (want == 4) aud_last_prompt_ms = 0;
  }
  if (aud_prog == 0) {
    if (info_queue && g.audio_kind == AK_NONE) { play_clip(info_queue, cfg::VOICE_QUIET_LEVEL); info_queue = 0; }
  } else if (aud_prog == 4) {   // quiet prompt only, repeated
    uint32_t rep = g.top_prio == P_LOW ? 60000u : cfg::PROMPT_REPEAT_MS;
    if (g.audio_kind == AK_NONE && (!aud_last_prompt_ms || g.now_ms - aud_last_prompt_ms >= rep)) {
      play_clip(COND_PROMPT[g.top_cond], cfg::VOICE_QUIET_LEVEL);
      aud_last_prompt_ms = g.now_ms; g.any_sounded = 1;
    }
  } else if ((int32_t)(g.now_ms - aud_next_ms) >= 0) {
    const uint16_t *pat = aud_prog == 1 ? PAT_HIGH : aud_prog == 2 ? PAT_MED : PAT_LOW;
    uint16_t hz = aud_prog == 1 ? cfg::TONE_HIGH_HZ : aud_prog == 2 ? cfg::TONE_MED_HZ : cfg::TONE_LOW_HZ;
    uint8_t npat = 0; while (pat[npat]) npat++;
    if (aud_step < npat) {          // tone pulses: even steps on, odd steps off
      if ((aud_step & 1) == 0) play_tone(hz, cfg::TONE_LEVEL); else audio_silence();
      aud_next_ms = g.now_ms + pat[aud_step];
      aud_step++;
      g.any_sounded = 1;
    } else if (aud_step == npat) {  // burst done: silence, then the prompt (speech never masks the tone)
      audio_silence();
      aud_next_ms = g.now_ms + 300;
      aud_step++;
    } else if (aud_step == npat + 1) {
      play_clip(COND_PROMPT[g.top_cond], aud_prog == 1 ? cfg::VOICE_LOUD_LEVEL : cfg::VOICE_QUIET_LEVEL);
      aud_step++;
    } else if (aud_step == npat + 2) {
      if (g.audio_kind == AK_NONE) {   // wait for the clip to end, then the gap before the next burst
        aud_next_ms = g.now_ms + (aud_prog == 1 ? 1000 : aud_prog == 2 ? 5000 : 15000);
        aud_step++;
      }
    } else {
      aud_step = 0;
    }
  }
  // amplifier: shut down (AUDIO_SD low) after 0.5 s of silence to save its 2.4 mA
  if (g.audio_kind != AK_NONE) aud_idle_since = 0;
  else if (!aud_idle_since) aud_idle_since = g.now_ms ? g.now_ms : 1;
  if (g.amp_on && aud_idle_since && g.now_ms - aud_idle_since > 500) amp_enable(0);
}

// ------------------------------------------------------------------ LEDs (SR-28, SR-29)
static void led_task() {
  uint16_t w = 0;
  uint8_t duty = cfg::LED_ALARM_DUTY_PCT;
  uint32_t t = g.now_ms;
  if (g.mode == M_BOOT) {
    w = 0x07FF;   // lamp test: all eleven LEDs
  } else if (g.mode == M_MONITOR) {
    uint8_t icon_prio[5] = {0, 0, 0, 0, 0};
    for (uint8_t c = 0; c < N_COND; c++)
      if (g.active[c] && COND_PRIO[c] > icon_prio[COND_ICON[c]]) icon_prio[COND_ICON[c]] = COND_PRIO[c];
    uint8_t any = 0;
    for (uint8_t i = 0; i < 5; i++) {
      uint8_t p = icon_prio[i];
      if (!p) continue;
      any = 1;
      if (p == P_HIGH) { if ((t % cfg::LED_HIGH_PERIOD_MS) < cfg::LED_HIGH_PERIOD_MS / 2) w |= 1u << (2 * i); }       // red flash
      else if (p == P_MED) { if ((t % cfg::LED_MED_PERIOD_MS) < cfg::LED_MED_PERIOD_MS / 2) w |= 1u << (2 * i + 1); } // yellow flash
      else w |= 1u << (2 * i + 1);                                                                                        // yellow steady
    }
    if (!any) {   // dead front: only a dim green flash every 10 s
      duty = cfg::LED_DIM_DUTY_PCT;
      if (((t - g.boot_ms) % cfg::STATUS_FLASH_PERIOD_MS) < cfg::STATUS_FLASH_ON_MS) w |= 1u << 10;
    }
  } else if (g.mode == M_CHARGING) {
    duty = cfg::LED_DIM_DUTY_PCT;
    if (!g.charge_mode) w |= 1u << (2 * I_BATTERY + 1);          // charge held off by cell temperature (D28)
    else if (g.charging) { if ((t % 2000) < 1000) w |= 1u << 10; } // charging: slow green pulse
    else w |= 1u << 10;                                            // charge done: green steady
  } else if (g.mode == M_SHUTDOWN) {
    if (g.now_ms - t_shutdown_at < 3000) w |= 1u << (2 * I_BATTERY);   // battery red for 3 s, then dark
    else duty = 0;
  }
  if (w != g.led_word) { drv::leds_write(w); g.led_word = w; }
  if (duty != g.led_duty) { hal_led_oe_duty(duty); g.led_duty = duty; }
}

// ------------------------------------------------------------------ modes
static void enter_monitor() {
  g.mode = M_MONITOR;
  set_charger(0);
  set_puck(1);
  t_ds_next = g.now_ms;
  if (!acq_on) acquisition_start();
  info_queue = 1;   // P01 monitoring started
  emit_event("mode", "monitor");
}

static void enter_charging() {
  clear_all_conds();
  audio_silence(); aud_prog = 0; info_queue = 0; g.pause_until_ms = 0;
  set_puck(0);
  g.mode = M_CHARGING;   // ADS keeps running: lead-on during USB is the exclusion-failure alarm (SR-22)
  emit_event("mode", "charging");
}

static void enter_shutdown() {
  clear_all_conds();
  aud_prog = 0;
  audio_silence();
  play_clip(34, cfg::VOICE_LOUD_LEVEL);   // P34 battery very low
  set_puck(0);
  set_charger(0);
  acquisition_stop();
  t_shutdown_at = g.now_ms;
  g.mode = M_SHUTDOWN;
  emit_event("mode", "shutdown");
}

static void mode_task() {
  switch (g.mode) {
    case M_BOOT:
      if (g.now_ms - g.boot_ms >= 400) {
        if (g.usb && !g.any_lead_on) { if (!acq_on) acquisition_start(); enter_charging(); }
        else enter_monitor();
      }
      break;
    case M_MONITOR:
      if (g.usb && g.all_off_since && g.now_ms - g.all_off_since >= cfg::LEADOFF_PERSIST_MS) { enter_charging(); break; }
      if (g.vbat_mv < cfg::VBAT_SHUTDOWN_MV && !g.usb) {
        if (!t_vbat_off_since) t_vbat_off_since = g.now_ms;
        if (g.now_ms - t_vbat_off_since >= cfg::VBAT_PERSIST_MS) enter_shutdown();
      } else t_vbat_off_since = 0;
      break;
    case M_CHARGING: {
      if (!g.usb) { enter_monitor(); break; }
      if (g.any_lead_on) { enter_monitor(); break; }   // C_USB_LEADS fires in monitor
      uint8_t m = 0;
      if (g.cell_temp_c >= cfg::CHG_MIN_C && g.cell_temp_c <= cfg::CHG_MAX_C) {
        m = (g.cell_temp_c >= cfg::CHG_FULL_RATE_MIN_C && g.cell_temp_c <= cfg::CHG_FULL_RATE_MAX_C) ? 2 : 1;
      }
      if (m != g.charge_mode) set_charger(m);
      break;
    }
    case M_SHUTDOWN:
      if (g.audio_kind == AK_CLIP) break;
      if (g.amp_on) amp_enable(0);
      if (g.usb) { acquisition_start(); enter_charging(); }
      break;
  }
}

}  // namespace fw

using namespace fw;

extern "C" void fw_setup(uint8_t reset_cause, uint32_t now_ms) {
  zero(&g, sizeof(g));
  ring_head = ring_tail = 0; acq_on = 0; pending_lost = 0;
  t_last_summary = t_last_motion = t_ds_next = t_hr_low_since = t_hr_high_since = 0;
  t_vbat_low_since = t_vbat_res_since = t_vbat_off_since = t_band_since = t_btn_change = 0;
  btn_raw = btn_state = 0; cand_band = 2; t_shutdown_at = 0; t_puck_on = 0;
  aud_prog = aud_step = 0; aud_next_ms = aud_last_prompt_ms = aud_idle_since = 0; info_queue = 0;
  g.now_ms = now_ms; g.boot_ms = now_ms; g.reset_cause = reset_cause;
  g.hr_bpm = -1; g.rr_bpm = -1; g.temp_band = 2; g.telemetry = 2; g.cell_temp_c = cfg::CELL_TEMP_INVALID_C;
  // safe state first (WO-11 A1): puck off, amplifier off, charger off, LEDs dark
  hal_gpio_put(cfg::PIN_PUCK_OFF, 1);
  hal_gpio_put(cfg::PIN_AUDIO_SD, 0);
  hal_gpio_put(cfg::PIN_CHG_CE, 1);
  hal_gpio_put(cfg::PIN_CHG_EN1, 0);
  hal_gpio_put(cfg::PIN_CHG_EN2, 0);
  hal_gpio_put(cfg::PIN_LED_SER, 0);
  hal_gpio_put(cfg::PIN_LED_SRCLK, 0);
  hal_gpio_put(cfg::PIN_LED_RCLK, 0);
  hal_gpio_put(cfg::PIN_ADS_CS, 1);
  hal_led_oe_duty(0);
  g.acc.init();
  read_power();
  g.mode = M_BOOT;
  drv::leds_write(0x07FF);
  g.led_word = 0x07FF;
  hal_led_oe_duty(100);
  g.led_duty = 100;
  acquisition_start();
  if (reset_cause == RC_WATCHDOG) set_cond(C_WDT_RESTART, 1);
  out.clear(); out.s("{\"event\":\"boot\",\"fw\":\""); out.s(cfg::FW_VERSION);
  out.s("\",\"reset\":\""); out.s(reset_cause == RC_WATCHDOG ? "watchdog" : "power_on");
  out.s("\",\"ads_id\":"); out.i(g.ads.id);
  out.s(",\"ch2set\":"); out.i(g.ads.regs[5]);
  out.s(",\"lis2dh12\":"); out.i(g.acc.ok); out.c('}'); out.send();
}

extern "C" void fw_on_drdy(void) {
  if (!acq_on) return;
  uint8_t next = (uint8_t)((ring_head + 1) & 31);
  if (next == ring_tail) return;   // full: the loop will count the sample as lost
  g.ads.read_sample(ring[ring_head]);
  ring_head = next;
}

extern "C" void fw_loop(uint32_t now_ms) {
  g.now_ms = now_ms;
  hal_wdt_feed();
  process_samples();
  read_power();
  button_task();
  if (now_ms - t_last_motion >= 100) { t_last_motion = now_ms; g.motion = g.acc.motion(); }
  mode_task();
  if (g.mode == M_MONITOR) {
    temperature_task();
    evaluate_conditions();
  } else if (g.mode == M_CHARGING) {
    g.temp_valid = 0;
  }
  arbitrate();
  audio_task();
  led_task();
  if (g.telemetry && now_ms - t_last_summary >= cfg::SUMMARY_PERIOD_MS) { t_last_summary = now_ms; emit_summary(); }
}
