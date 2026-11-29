#include "dsp.h"
#include "config.h"

namespace dsp {

double fabs_(double x) { return x < 0 ? -x : x; }

double sqrt_(double x) {
  if (x <= 0) return 0;
  double r = x > 1 ? x : 1;
  for (int i = 0; i < 40; i++) r = 0.5 * (r + x / r);
  return r;
}

double ln_(double x) {
  if (x <= 0) return -1e300;
  // x = m * 2^k with m in [1, 2)
  int k = 0;
  while (x >= 2) { x *= 0.5; k++; }
  while (x < 1) { x *= 2; k--; }
  // ln(m) = 2 atanh((m-1)/(m+1))
  double t = (x - 1) / (x + 1), t2 = t * t, term = t, sum = 0;
  for (int i = 1; i < 40; i += 2) { sum += term / i; term *= t2; }
  return 2 * sum + k * 0.69314718055994531;
}

void Biquad::set(double b0_, double b1_, double b2_, double a1_, double a2_) {
  b0 = b0_; b1 = b1_; b2 = b2_; a1 = a1_; a2 = a2_; z1 = z2 = 0;
}

double Biquad::step(double x) {
  double y = b0 * x + z1;
  z1 = b1 * x - a1 * y + z2;
  z2 = b2 * x - a2 * y;
  return y;
}

// ------------------------------------------------------------------ ECG
// Coefficients: scipy.signal.butter(2, [0.5, 40], 'band', fs=250, output='sos') and iirnotch(50, 30, 250).
void EcgDetector::init(uint16_t fs) {
  bp1.set(0.142444245408, 0.284888490815, 0.142444245408, -0.685600053532, 0.260696032273);
  bp2.set(1.0, -2.0, 1.0, -1.982234750385, 0.982394846278);
  notch.set(0.979482760981, -0.605353637681, 0.979482760981, -0.605353637681, 0.958965521963);
  prev_y = 0;
  ma_len = (uint8_t)(cfg::QRS_INTEGRATION_MS * fs / 1000);   // 30 samples at 250 Hz
  if (ma_len > 32) ma_len = 32;
  for (int i = 0; i < 32; i++) ma_buf[i] = 0;
  ma_idx = 0; ma_sum = 0;
  e_prev = e_prev2 = 0;
  win_len = (uint32_t)cfg::QRS_THRESH_WINDOW_MS * fs / 1000;
  win_max = 0; thr = 1e300;   // no detection until the first 2 s window has set a threshold
  n = 0; last_peak_n = 0;
  refractory_n = (uint32_t)cfg::QRS_REFRACTORY_MS * fs / 1000;
  rr_count = 0; beats = 0; y_last = 0; e_last = 0; beat_flag = 0;
}

void EcgDetector::step(double x_uv) {
  beat_flag = 0;
  double y = notch.step(bp2.step(bp1.step(x_uv)));
  double d = y - prev_y;
  prev_y = y;
  ma_sum += d * d - ma_buf[ma_idx];
  ma_buf[ma_idx] = d * d;
  ma_idx = (uint8_t)((ma_idx + 1) % ma_len);
  double e = ma_sum / ma_len;
  n++;
  if (e > win_max) win_max = e;
  if (n % win_len == 0) { thr = cfg::QRS_THRESH_FRACTION * win_max; win_max = e; }
  // e_prev is a local maximum above the threshold, outside the refractory time
  uint32_t cand = n - 1;
  if (e_prev > thr && e_prev >= e_prev2 && e_prev > e && (beats == 0 || cand - last_peak_n > refractory_n)) {
    if (beats > 0) {
      if (rr_count < 16) rr_buf[rr_count++] = cand - last_peak_n;
      else { for (int i = 0; i < 15; i++) rr_buf[i] = rr_buf[i + 1]; rr_buf[15] = cand - last_peak_n; }
    }
    last_peak_n = cand;
    beats++;
    beat_flag = 1;
  }
  e_prev2 = e_prev; e_prev = e;
  y_last = y; e_last = e;
}

static uint32_t median_u32(const uint32_t *v, uint8_t k) {
  uint32_t t[16];
  for (uint8_t i = 0; i < k; i++) t[i] = v[i];
  for (uint8_t i = 1; i < k; i++) {
    uint32_t x = t[i]; int j = i - 1;
    while (j >= 0 && t[j] > x) { t[j + 1] = t[j]; j--; }
    t[j + 1] = x;
  }
  return (k % 2) ? t[k / 2] : (t[k / 2 - 1] + t[k / 2]) / 2;
}

int16_t EcgDetector::hr_bpm(uint16_t fs) const {
  uint8_t k = cfg::HR_MEDIAN_BEATS;
  if (rr_count < k) return -1;
  uint32_t m = median_u32(rr_buf + (rr_count - k), k);
  if (m == 0) return -1;
  return (int16_t)((60.0 * fs) / m + 0.5);
}

void EcgDetector::reset_hr() { rr_count = 0; beats = 0; last_peak_n = n; }

// ------------------------------------------------------------------ respiration
// Coefficients: scipy.signal.butter(2, [0.1, 2.0], 'band', fs=125, output='sos').
void RespDetector::init() {
  bp1.set(0.002134605928, 0.004269211855, 0.002134605928, -1.871177410645, 0.879823636656);
  bp2.set(1.0, -2.0, 1.0, -1.99296744983, 0.992995094222);
  env = 0;
  dec = 0.9997333688857286;   // exp(-1 / (30 s x 125 Hz))
  acc = 0; acc_n = 0; armed = 1; n = 0; last_breath_n = 0; ib_count = 0; breaths = 0;
  y_last = 0; thr_last = 0; breath_flag = 0;
}

uint8_t RespDetector::step(double x_uv) {
  acc += x_uv;
  if (++acc_n < cfg::RESP_DECIM) return 0;
  double x = acc / acc_n;
  acc = 0; acc_n = 0;
  breath_flag = 0;
  double y = bp2.step(bp1.step(x));
  double ay = fabs_(y);
  env = ay > env * dec ? ay : env * dec;
  double hi = cfg::RESP_THRESH_FRACTION * env;
  if (hi < cfg::RESP_NOISE_FLOOR_UV) hi = cfg::RESP_NOISE_FLOOR_UV;
  n++;
  if (armed && y > hi) {
    if (breaths > 0) {
      uint32_t ib = n - last_breath_n;
      if (ib_count < 8) ib_buf[ib_count++] = ib;
      else { for (int i = 0; i < 7; i++) ib_buf[i] = ib_buf[i + 1]; ib_buf[7] = ib; }
    }
    last_breath_n = n;
    breaths++;
    breath_flag = 1;
    armed = 0;
  } else if (!armed && y < -hi) {
    armed = 1;
  }
  y_last = y; thr_last = hi;
  return 1;
}

int16_t RespDetector::rr_bpm() const {
  uint8_t k = cfg::RR_MEDIAN_BREATHS;
  if (ib_count < k - 1) return -1;
  if (ib_count < k) k = ib_count;
  uint32_t m = median_u32(ib_buf + (ib_count - k), k);
  if (m == 0) return -1;
  return (int16_t)(60.0 * 125.0 / m + 0.5);
}

uint32_t RespDetector::ms_since_breath() const { return (n - last_breath_n) * 8; }   // 8 ms per sample at 125 Hz

void RespDetector::restart_timer() { last_breath_n = n; }

}  // namespace dsp
