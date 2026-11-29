// Host tests for the KMC Saddle v1 firmware core (WO-4 acceptance: SR-20 to SR-30, including an audio pause
// interrupted by a new high-priority alarm). Evidence type: SOFTWARE. The fake board below models PCB-A at the
// HAL level: the 74HC595 chain, the ADS1292R SPI protocol, the DS18B20 1-Wire protocol, the ADC dividers.
// Build and run:  sh 06_firmware/tests/run_tests.sh
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <random>
#include "../kmc_saddle/src/config.h"
#include "../kmc_saddle/src/fw.h"
#include "../kmc_saddle/src/hal.h"

// ------------------------------------------------------------------ fake board
struct Board {
  uint8_t gpio[30];
  uint16_t sr = 0, latched = 0;   // 16-bit 74HC595 chain
  uint8_t prev_srclk = 0, prev_rclk = 0;
  uint8_t oe_duty = 0;
  uint16_t adc[4];
  // ADS1292R
  uint8_t regs[12] = {0x73};
  bool rdatac = false, cs = false;
  int idx = 0, mode = 0, reg = 0, cnt = 0;
  uint8_t frame[9];
  // DS18B20
  bool ds_attached = true, ds_crc_err = false, ds_por = false;
  double ds_temp = 36.8;
  int ow_state = 0, ow_rd = 0;
  uint8_t sp[9];
  // audio
  struct Ev { uint32_t t; int kind; int id; double level; };
  std::vector<Ev> audio;
  int a_kind = 0; uint32_t a_end = 0;
  // serial
  std::string serial;
  uint32_t now = 0;
  uint32_t wdt_last = 0;
  void reset() {
    memset(gpio, 0, sizeof(gpio)); sr = latched = 0; prev_srclk = prev_rclk = 0; oe_duty = 0;
    gpio[cfg::PIN_ACK_BUTTON] = 1; gpio[cfg::PIN_CHG_PGOOD] = 1; gpio[cfg::PIN_CHG_STATUS] = 1;
    rdatac = false; now = 0; ds_attached = true; ds_crc_err = ds_por = false; ds_temp = 36.8; audio.clear(); a_kind = 0; serial.clear();
    set_vbat(3.9); set_vbus(0); set_cell_temp(25);
  }
  static uint16_t code(double v) { int c = (int)(v / 3.3 * 4095 + 0.5); return c < 0 ? 0 : c > 4095 ? 4095 : c; }
  void set_vbat(double v) { adc[cfg::ADC_VBAT] = code(v / 2); }
  void set_vbus(double v) { adc[cfg::ADC_VBUS] = code(v / 2); gpio[cfg::PIN_CHG_PGOOD] = v > 4.0 ? 0 : 1; }
  void set_cell_temp(double t) {
    double r = 10000 * exp(3380 * (1 / (t + 273.15) - 1 / 298.15));
    adc[cfg::ADC_CELL_TEMP] = code(3.3 * r / (r + 10000));
  }
  void set_sample(int32_t ch1, int32_t ch2, uint8_t loff) {
    uint32_t st = 0xC00000u | ((uint32_t)loff << 15);
    frame[0] = st >> 16; frame[1] = st >> 8; frame[2] = st;
    frame[3] = ch1 >> 16; frame[4] = ch1 >> 8; frame[5] = ch1;
    frame[6] = ch2 >> 16; frame[7] = ch2 >> 8; frame[8] = ch2;
  }
  void build_sp() {
    int16_t raw = ds_por ? 0x0550 : (int16_t)lround(ds_temp * 16);
    sp[0] = raw & 0xFF; sp[1] = (raw >> 8) & 0xFF; sp[2] = 0x4B; sp[3] = 0x46; sp[4] = 0x7F; sp[5] = 0xFF; sp[6] = 0x0C; sp[7] = 0x10;
    sp[8] = drv::Ds18b20::crc8(sp, 8) ^ (ds_crc_err ? 0x5A : 0);
  }
  bool led(int d) const { return oe_duty > 0 && ((latched >> (d - 1)) & 1); }   // D1..D11
} B;

extern "C" {
void hal_gpio_put(uint8_t pin, uint8_t level) {
  B.gpio[pin] = level;
  if (pin == cfg::PIN_LED_SRCLK) { if (level && !B.prev_srclk) B.sr = (uint16_t)((B.sr << 1) | B.gpio[cfg::PIN_LED_SER]); B.prev_srclk = level; }
  if (pin == cfg::PIN_LED_RCLK) { if (level && !B.prev_rclk) B.latched = B.sr; B.prev_rclk = level; }
  if (pin == cfg::PIN_ADS_CS) { B.cs = !level; B.idx = 0; B.mode = 0; }
}
uint8_t hal_gpio_get(uint8_t pin) { return B.gpio[pin]; }
void hal_led_oe_duty(uint8_t pct) { B.oe_duty = pct; }
uint16_t hal_adc_read(uint8_t ch) { return B.adc[ch]; }
uint8_t hal_spi_xfer(uint8_t b) {
  int i = B.idx++;
  if (i == 0) {
    if (B.rdatac && b == 0) { B.mode = 9; return B.frame[0]; }
    if (b == 0x10) B.rdatac = true;
    if (b == 0x11) B.rdatac = false;
    if ((b & 0xE0) == 0x20) { B.mode = 2; B.reg = b & 0x1F; }
    if ((b & 0xE0) == 0x40) { B.mode = 4; B.reg = b & 0x1F; }
    return 0;
  }
  if (B.mode == 9) return i < 9 ? B.frame[i] : 0;
  if (B.mode == 2) return i >= 2 ? B.regs[B.reg + i - 2] : 0;
  if (B.mode == 4 && i >= 2) B.regs[B.reg + i - 2] = b;
  return 0;
}
void hal_delay_us(uint32_t) {}
uint8_t hal_ow_reset(void) {
  B.ow_state = 1;
  return B.ds_attached && B.gpio[cfg::PIN_PUCK_OFF] == 0;
}
void hal_ow_write(uint8_t b) {
  if (b == 0x44) B.build_sp();
  if (b == 0xBE) { B.ow_rd = 0; }
}
uint8_t hal_ow_read(void) {
  if (!B.ds_attached || B.gpio[cfg::PIN_PUCK_OFF]) return 0xFF;
  return B.ow_rd < 9 ? B.sp[B.ow_rd++] : 0xFF;
}
uint8_t hal_i2c0_write(uint8_t, uint8_t, uint8_t) { return 1; }
uint8_t hal_i2c0_read(uint8_t, uint8_t reg, uint8_t *buf, uint8_t n) {
  if (reg == 0x0F) { buf[0] = 0x33; return 1; }
  memset(buf, 0, n); return 1;
}
void hal_audio_tone(uint16_t hz, float level) { B.audio.push_back({B.now, 1, hz, level}); B.a_kind = 1; }
void hal_audio_clip(uint8_t id, uint8_t, float level) { B.audio.push_back({B.now, 2, id, level}); B.a_kind = 2; B.a_end = B.now + 3000; }
void hal_audio_stop(void) { B.a_kind = 0; }
uint8_t hal_audio_busy(void) { if (B.a_kind == 2 && B.now >= B.a_end) B.a_kind = 0; return B.a_kind == 2; }
void hal_serial_write(const char *s, uint16_t n) { if (B.serial.size() < 2000000) B.serial.append(s, n); }
void hal_wdt_feed(void) { B.wdt_last = B.now; }
}

// ------------------------------------------------------------------ vital-sign stimulus
struct Stim {
  double hr = 140, rr = 40, ecg_mv = 1.0, resp_uv = 20.0, noise_uv = 2.0;
  bool breathing = true, ra = true, la = true, rld = true, drop_drdy = false;
  std::mt19937 rng{7};
  std::normal_distribution<double> n01{0, 1};
  double next_beat = 0.5;
  std::vector<double> beats;
  double ecg_v(double t) {
    while (t > next_beat + 0.4) { beats.push_back(next_beat); next_beat += 60.0 / hr * (1 + 0.02 * n01(rng)); }
    double v = 0;
    const double w[5][3] = {{-0.20, 0.10, 0.025}, {-0.03, -0.12, 0.008}, {0.0, 1.0, 0.010}, {0.03, -0.20, 0.010}, {0.18, 0.25, 0.040}};
    for (double b : {beats.empty() ? -10.0 : beats.back(), next_beat})
      for (auto &x : w) v += x[1] * exp(-0.5 * pow((t - b - x[0]) / x[2], 2));
    return v * ecg_mv * 1000;   // uV
  }
} S;

static const double LSB_UV = 2.42 / 8388607.0 * 1e6;

static void step_to(uint32_t t_end) {
  for (; B.now < t_end; B.now++) {
    if (B.now % 4 == 0) {
      double t = B.now / 1000.0;
      double e = S.ecg_v(t) + S.noise_uv * S.n01(S.rng);
      double r = (S.breathing ? S.resp_uv * sin(2 * M_PI * S.rr / 60 * t) : 0) + 1.5 * S.n01(S.rng);
      uint8_t loff = (S.ra ? 0 : 0x08) | (S.la ? 0 : 0x04) | (S.rld ? 0 : 0x10);
      int32_t c2 = loff ? 0x7FFFFF : (int32_t)lround(e / LSB_UV);
      B.set_sample((int32_t)lround(r / LSB_UV), c2, loff);
      if (!(S.drop_drdy && (B.now / 4) % 50 == 0)) fw_on_drdy();
    }
    if (B.now % 10 == 0) fw_loop(B.now);
  }
}
static void press(uint32_t ms = 100) {
  B.gpio[cfg::PIN_ACK_BUTTON] = 0; step_to(B.now + ms);
  B.gpio[cfg::PIN_ACK_BUTTON] = 1; step_to(B.now + 100);
}
static void boot(uint8_t cause = fw::RC_POWER_ON) {
  B.reset();
  S = Stim();
  fw_setup(cause, B.now);
  fw::g.telemetry = 1;
}
static int first_audio(int kind, int id, uint32_t after) {
  for (auto &e : B.audio) if (e.t >= after && e.kind == kind && (id < 0 || e.id == id)) return (int)e.t;
  return -1;
}
static uint32_t onset(fw::Cond c) { return fw::g.active[c] ? fw::g.onset_ms[c] : 0; }

// ------------------------------------------------------------------ test runner
static int fails = 0, passes = 0;
static void check(bool ok, const char *id, const char *sr, const std::string &what) {
  printf("%-6s %-10s %s  %s\n", ok ? "PASS" : "FAIL", sr, id, what.c_str());
  (ok ? passes : fails)++;
}
static std::string fmt(const char *f, double a = 0, double b = 0, double c = 0) {
  char s[200]; snprintf(s, sizeof s, f, a, b, c); return s;
}

int main() {
  using namespace fw;
  // FT-01 LED chain and lamp test
  B.now = 0; boot();
  bool all = true; for (int d = 1; d <= 11; d++) all &= B.led(d);
  check(all && B.regs[5] == 0x10 && B.regs[1] == 0x01, "FT-01", "D13/SR-06",
        fmt("lamp test lights D1..D11 through U10/U11; CH2SET %g (gain 1), CONFIG1 %g (250 SPS)", B.regs[5], B.regs[1]));

  // FT-02 normal baby: no alarm, rates right, dead front with a green flash
  step_to(90000);
  bool none = g.top_prio == P_NONE;
  int hr = g.hr_bpm, rr = g.rr_bpm;
  int greens = 0, others = 0;
  for (uint32_t t = B.now, te = B.now + 20000; t < te; t += 10) { step_to(t); greens += B.led(11); for (int d = 1; d <= 10; d++) others += B.led(d); }
  check(none && std::abs(hr - 140) <= 7 && std::abs(rr - 40) <= 3 && greens > 0 && greens < 40 && others == 0, "FT-02", "SR-07/29",
        fmt("HR %g (140), RR %g (40), green on %g loops in 20 s, icons dark", hr, rr, greens) + (none ? ", no alarm" : ", ALARM"));
  check(first_audio(2, 1, 0) >= 0, "FT-03", "D7", "P01 'Monitoring started' at start");

  // FT-04 apnoea: high at 20 s, tone first, prompt after the burst (SR-05, SR-20, SR-23)
  uint32_t t0 = B.now; S.breathing = false;
  step_to(t0 + 26000);
  uint32_t on = onset(C_APNOEA);
  int tone = first_audio(1, -1, t0), clip = first_audio(2, 10, t0);
  check(on && on - t0 >= 18000 && on - t0 <= 22500 && tone >= (int)on && tone - (int)on < 50 && clip > tone, "FT-04", "SR-05/20/23",
        fmt("apnoea alarm at %.1f s, tone %+.0f ms after onset, P10 %.0f ms after the tone", (on - t0) / 1000.0, tone - (double)on, clip - (double)tone));
  int red = 0; for (uint32_t t = B.now, te = B.now + 2000; t < te; t += 10) { step_to(t); red += B.led(3); }
  check(red > 60 && red < 140 && !B.led(4), "FT-05", "SR-28", fmt("Breathing red D3 flashes (%g of 200 loops on), yellow D4 off", red));
  S.breathing = true; step_to(B.now + 15000);
  check(!g.active[C_APNOEA] && first_audio(2, 3, B.now - 15000) >= 0, "FT-06", "SR-27", "breathing back: apnoea clears, P03 'Alarm cleared'");

  // FT-07 bradycardia: HR 80, high after 10 s below 100
  boot(); step_to(60000); t0 = B.now; S.hr = 80; step_to(t0 + 30000);
  on = onset(C_HR_LOW);
  check(on && on - t0 >= 10000 && on - t0 <= 20000, "FT-07", "SR-20", fmt("HR 80: high alarm %.1f s after the change (10 s persistence + 8-beat median)", (on - t0) / 1000.0));
  // FT-08 tachycardia 220: medium after 30 s, quiet prompt, tones 30 s later
  boot(); step_to(60000); t0 = B.now; S.hr = 220; step_to(t0 + 75000);
  on = onset(C_HR_HIGH);
  int p22 = first_audio(2, 22, t0), tn = first_audio(1, -1, t0);
  check(on && on - t0 >= 30000 && on - t0 <= 40000 && p22 >= (int)on && tn - (int)on >= 30000 && tn - (int)on < 31000, "FT-08", "SR-21/24",
        fmt("HR 220: medium at %.1f s, quiet P22 at onset, tones %.1f s after onset", (on - t0) / 1000.0, (tn - (double)on) / 1000.0));
  int yel = 0; for (uint32_t t = B.now, te = B.now + 3200; t < te; t += 10) { step_to(t); yel += B.led(6); }
  check(yel > 120 && yel < 200 && !B.led(5), "FT-09", "SR-28", fmt("Heart yellow D6 flashes (%g of 320 loops on)", yel));

  // FT-10 temperature bands, the BT-02 cases of bench/testers.py
  struct TC { double t; int want; } tc[] = {{35.9, P_HIGH}, {36.0, P_MED}, {36.4, P_MED}, {36.5, P_NONE}, {37.5, P_NONE}, {37.6, P_MED}, {38.0, P_MED}, {38.1, P_HIGH}};
  std::string bad;
  for (auto &c : tc) {
    boot(); B.ds_temp = c.t; step_to(15000);
    int p = 0;
    for (int k : {C_T_COLD_HIGH, C_T_HOT_HIGH}) if (g.active[k]) p = P_HIGH;
    if (!p) for (int k : {C_T_COLD_MED, C_T_WARM_MED}) if (g.active[k]) p = P_MED;
    if (p != c.want) bad += fmt(" %.1f->%g", c.t, p);
  }
  check(bad.empty(), "FT-10", "SR-20/21", "temperature priorities at every threshold" + (bad.empty() ? std::string(" match alarm_spec.py") : ":" + bad));
  // FT-11 stale: probe unplugged
  boot(); step_to(10000); B.ds_attached = false; t0 = B.now; step_to(t0 + 8000);
  on = onset(C_PROBE_STALE);
  check(on && on - t0 <= 6500 && B.serial.find("\"temp_reason\":\"stale\"") != std::string::npos, "FT-11", "SR-09",
        fmt("probe unplugged: medium 'stale' after %.1f s", (on - t0) / 1000.0));
  // FT-12 CRC errors and the 85.0 C power-on value are rejected
  boot(); step_to(10000); B.ds_crc_err = true; step_to(13000); bool crc_rej = g.temp_c < 40;
  B.ds_crc_err = false; B.ds_por = true; step_to(16000); bool por_rej = g.temp_c < 40; B.ds_por = false;
  check(crc_rej && por_rej, "FT-12", "SR-09", "CRC errors and the 85.0 C reset value never reach the alarm logic");
  // FT-13 probe off the skin: falls toward 25 C with tau 60 s. No hypothermia high in the first 60 s; placement message
  boot(); step_to(20000); t0 = B.now; bool high = false, placement = false;
  for (uint32_t t = t0; t < t0 + 60000; t += 1000) { B.ds_temp = 25 + 11.8 * exp(-(double)(t - t0) / 60000.0); step_to(t + 1000);
    high |= g.active[C_T_COLD_HIGH]; placement |= g.active[C_PROBE_CONTACT]; }
  check(!high && placement, "FT-13", "PCB-B 6.6", std::string("probe off skin: ") + (high ? "HIGH cold alarm (wrong)" : "no high alarm") + (placement ? ", 'check sensor placement'" : ", no placement message"));

  // FT-14 lead off: medium within 10 s, no apnoea or HR alarm from a loose electrode
  boot(); step_to(30000); t0 = B.now; S.ra = false; step_to(t0 + 30000);
  on = onset(C_LEAD_OFF);
  check(on && on - t0 <= 10000 && !g.active[C_APNOEA] && !g.active[C_HR_LOW] && first_audio(2, 30, t0) >= 0, "FT-14", "SR-08/05",
        fmt("RA off: medium lead-off after %.1f s, P30, no apnoea or bradycardia", (on - t0) / 1000.0));

  // FT-15 acknowledge pauses 120 s; a new high alarm during the pause sounds at once (SR-27, WO-4 acceptance)
  boot(); B.ds_temp = 37.8; step_to(20000);
  bool med = g.active[C_T_WARM_MED];
  press(); uint32_t tp = B.now;
  step_to(tp + 20000);
  bool silent = first_audio(1, -1, tp) < 0 && first_audio(2, 21, tp) < 0 && first_audio(2, 2, tp - 200) >= 0;
  bool icon_on = false; for (uint32_t t = B.now, te = B.now + 2000; t < te; t += 10) { step_to(t); icon_on |= B.led(2); }
  S.breathing = false; uint32_t ta = B.now; step_to(ta + 24000);
  int tone_hi = first_audio(1, 880, ta);
  check(med && silent && icon_on && g.active[C_APNOEA] && tone_hi >= (int)onset(C_APNOEA) && tone_hi - (int)onset(C_APNOEA) < 50 && g.pause_until_ms == 0,
        "FT-15", "SR-27", fmt("ack: P02, silent, icon still on; apnoea during the pause sounds %.0f ms after onset", tone_hi - (double)onset(C_APNOEA)));
  // FT-16 pause expires: audio resumes for a condition that is still active
  boot(); B.ds_temp = 37.8; step_to(20000); press(); tp = B.now; step_to(tp + 119000);
  int before = first_audio(2, 21, tp); step_to(tp + 125000); int after = first_audio(2, 21, tp + 119000);
  check(before < 0 && after >= 0, "FT-16", "SR-27", fmt("medium alarm silent for the 120 s pause, prompt again at %.1f s", (after - (double)tp) / 1000.0));

  // FT-17 battery: low, reserve, shutdown at 3.4 V
  boot(); step_to(20000); B.set_vbat(3.55); step_to(30000); bool low = g.active[C_BATT_LOW];
  B.set_vbat(3.45); step_to(40000); bool res = g.active[C_BATT_RESERVE] && !g.active[C_BATT_LOW];
  B.set_vbat(3.35); step_to(48000); bool sd = g.mode == M_SHUTDOWN; step_to(52000);
  bool dark = true; for (int d = 1; d <= 11; d++) dark &= !B.led(d);
  check(low && res && sd && dark && B.gpio[cfg::PIN_PUCK_OFF] == 1 && B.gpio[cfg::PIN_AUDIO_SD] == 0 && first_audio(2, 34, 40000) >= 0, "FT-17", "SR-22/A3",
        "3.55 V low, 3.45 V reserve (P34), 3.35 V shutdown: LEDs dark, puck and amp off");
  // FT-18 USB with the sensor unplugged: charging state, charge rate by cell temperature (D24, D28)
  boot(); S.ra = S.la = S.rld = false; B.set_vbus(5.0); B.gpio[cfg::PIN_CHG_STATUS] = 0; step_to(5000);
  bool chg = g.mode == M_CHARGING && B.gpio[cfg::PIN_CHG_CE] == 0 && B.gpio[cfg::PIN_CHG_EN1] == 1 && g.top_prio == P_NONE;
  B.set_cell_temp(10); step_to(8000); bool slow = B.gpio[cfg::PIN_CHG_CE] == 0 && B.gpio[cfg::PIN_CHG_EN1] == 0;
  B.set_cell_temp(50); step_to(11000); bool off = B.gpio[cfg::PIN_CHG_CE] == 1;
  B.set_cell_temp(25); step_to(14000); bool back = B.gpio[cfg::PIN_CHG_CE] == 0;
  B.adc[cfg::ADC_CELL_TEMP] = 4095; step_to(17000); bool open_off = B.gpio[cfg::PIN_CHG_CE] == 1;
  B.adc[cfg::ADC_CELL_TEMP] = 0; step_to(20000); bool short_off = B.gpio[cfg::PIN_CHG_CE] == 1;
  check(chg && slow && off && back && open_off && short_off, "FT-18", "SR-41/D28",
        "USB, no sensor: charging, no alarms; 25 C USB500, 10 C USB100 (0.2C), 50 C off, TH2 open or shorted off");
  // FT-19 USB while electrodes read lead-on: exclusion failed, medium alarm, no charging
  boot(); step_to(20000); B.set_vbus(5.0); step_to(26000);
  check(g.active[C_USB_LEADS] && g.mode == M_MONITOR && B.gpio[cfg::PIN_CHG_CE] == 1 && first_audio(2, 32, 20000) >= 0, "FT-19", "SR-22/42",
        "USB with leads on: medium alarm P32, monitoring continues, charger held off");
  // FT-20 watchdog restart: low alarm, readings invalid for 10 s (SR-47)
  boot(RC_WATCHDOG); S.breathing = false; step_to(9000);
  bool supp = !g.active[C_APNOEA] && g.active[C_WDT_RESTART];
  bool invalid = g.recovering && g.hr_bpm < 0 && g.rr_bpm < 0;
  S.breathing = true; step_to(14000); bool valid_again = !g.recovering && g.hr_bpm > 0;
  check(supp && invalid && valid_again && first_audio(2, 35, 0) >= 0, "FT-20", "SR-47", "watchdog restart: low alarm P35, readings invalid and no vital alarms during the 10 s recovery");
  // FT-21 speaker cap: no sound above 250 mW at full-scale 1.1 W
  double mx = 0; for (auto &e : B.audio) mx = std::max(mx, e.level);
  boot(); S.breathing = false; step_to(40000); for (auto &e : B.audio) mx = std::max(mx, e.level);
  check(mx > 0 && mx * mx * 1.1 <= 0.2501, "FT-21", "A7", fmt("largest amplitude %.3f of full scale = %.0f mW (cap 250 mW)", mx, mx * mx * 1100));
  // FT-22 every ECG sample is kept or flagged (SR-06)
  boot(); g.telemetry = 2; step_to(4000); S.drop_drdy = true; step_to(8000);
  size_t lost = 0, p = 0; while ((p = B.serial.find("\"lost\":true", p)) != std::string::npos) { lost++; p++; }
  check(g.ecg_lost > 0 && lost > 0, "FT-22", "SR-06", fmt("dropped DRDY: %g samples counted lost, %g frames flagged", g.ecg_lost, lost));
  // FT-23 unacknowledged low escalates to tones after 30 s (SR-24)
  boot(RC_WATCHDOG); step_to(36000);
  check(first_audio(1, 520, 30000) >= 0, "FT-23", "SR-24", "low alarm not acknowledged: low tones from 30 s");

  printf("\n%d passed, %d failed\n", passes, fails);
  return fails ? 1 : 0;
}
