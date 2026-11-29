// Signal processing: filters and the heart-rate and breath detectors.
// The algorithms copy the ones that WO-11 Part B simulated (05_electronics/simulation/vitals_sim.py),
// converted to sample-by-sample form so they run on the RP2040 as each ADS1292R sample arrives.
#pragma once
#include <stdint.h>

namespace dsp {

double fabs_(double x);
double ln_(double x);      // natural log, no libc (used for the NTC)
double sqrt_(double x);

// Direct form II transposed biquad, double precision (the respiration poles sit at 0.993).
struct Biquad {
  double b0, b1, b2, a1, a2, z1, z2;
  void set(double b0_, double b1_, double b2_, double a1_, double a2_);
  double step(double x);
};

// ECG: 0.5 to 40 Hz Butterworth band-pass (order 2), 50 Hz notch Q 30, then a simplified Pan-Tompkins
// detector: derivative, square, 120 ms moving average, threshold 0.35 x max of the last 2 s, 150 ms refractory.
struct EcgDetector {
  Biquad bp1, bp2, notch;
  double prev_y;
  double ma_buf[32];
  uint8_t ma_len, ma_idx;
  double ma_sum;
  double e_prev, e_prev2;     // last two integrator outputs, to find a local maximum one sample late
  double win_max, thr;
  uint32_t n, win_len, last_peak_n, refractory_n;
  uint32_t rr_buf[16];        // RR intervals in samples
  uint8_t rr_count;
  uint32_t beats;             // total beats detected
  double y_last;              // filtered ECG, uV (for telemetry and the scope)
  double e_last;
  uint8_t beat_flag;          // 1 on the sample a beat is detected
  void init(uint16_t fs);
  void step(double x_uv);
  int16_t hr_bpm(uint16_t fs) const;   // median of the last 8 RR, -1 until 9 beats
  void reset_hr();
};

// Respiration: decimate to 125 Hz, 0.1 to 2 Hz Butterworth band-pass (order 2), peak envelope with a 30 s decay,
// threshold max(0.3 x envelope, 4 x noise), hysteresis between +threshold and -threshold.
struct RespDetector {
  Biquad bp1, bp2;
  double env, dec, acc;
  uint8_t acc_n;
  uint8_t armed;
  uint32_t n;                 // samples at 125 Hz
  uint32_t last_breath_n;
  uint32_t ib_buf[8];         // breath intervals in samples
  uint8_t ib_count;
  uint32_t breaths;
  double y_last, thr_last;
  uint8_t breath_flag;
  void init();
  // returns 1 when a decimated sample was produced
  uint8_t step(double x_uv);
  int16_t rr_bpm() const;     // median of the last 5 intervals, -1 until 4 breaths
  uint32_t ms_since_breath() const;
  void restart_timer();
};

}  // namespace dsp
