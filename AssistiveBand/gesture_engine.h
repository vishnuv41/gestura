// ============================================================================
// gesture_engine.h  -  ARIES v3 Assistive Gesture Band
// Fixed-point (integer only) gesture matching. No floating point, no multiplies
// in the DTW inner loop (sum of absolute differences).
//
//  * 6 axes  : ax ay az gx gy gz  (int16)
//  * 64 samples per normalised template  -> 384 int16 = 768 bytes
//  * Banded DTW (Sakoe-Chiba band) with early abandon
// ============================================================================
#ifndef GESTURE_ENGINE_H
#define GESTURE_ENGINE_H

#include <stdint.h>
#include <string.h>

#define GE_AXES        6
#define GE_LEN         64
#define GE_TPL_WORDS   (GE_LEN * GE_AXES)   // 384 int16 per template
#define GE_MAX_TPL     5
#define GE_MIN_TPL     3
#define GE_BAND        8                    // +/- 8 samples (12.5 % warp)
#define GE_INF         0x7FFFFFFFUL
#define GE_NORM_SHIFT  7                    // divide by 2*GE_LEN = 128

// Threshold = looMax * FACTOR/10 + MARGIN   (units: mean |diff| summed over 6 axes)
#define GE_THR_FACTOR  20
#define GE_THR_MARGIN  150

// ---------------------------------------------------------------------------
// Resample n samples (interleaved 6 axes) to exactly 64 samples. Linear
// interpolation, 8.8 fixed point. Amplitude is NOT scaled (keeps tremor honest).
// ---------------------------------------------------------------------------
static void ge_resample(const int16_t *in, uint16_t n, int16_t *out) {
  if (n < 2) {                       // degenerate: replicate
    for (int i = 0; i < GE_LEN; i++)
      for (int k = 0; k < GE_AXES; k++) out[i * GE_AXES + k] = n ? in[k] : 0;
    return;
  }
  for (int i = 0; i < GE_LEN; i++) {
    uint32_t pos = ((uint32_t)i * (uint32_t)(n - 1) * 256UL) / (GE_LEN - 1);
    uint16_t idx = (uint16_t)(pos >> 8);
    int32_t fr = (int32_t)(pos & 0xFF);
    uint16_t idx2 = (idx + 1 < n) ? idx + 1 : idx;
    for (int k = 0; k < GE_AXES; k++) {
      int32_t a = in[idx * GE_AXES + k];
      int32_t b = in[idx2 * GE_AXES + k];
      out[i * GE_AXES + k] = (int16_t)(a + (((b - a) * fr) >> 8));
    }
  }
}

// ---------------------------------------------------------------------------
// Banded DTW between two 64x6 templates. Returns RAW cost (not normalised),
// or GE_INF if the early-abandon limit was exceeded / no path inside the band.
// ---------------------------------------------------------------------------
static uint32_t ge_dtw(const int16_t *a, const int16_t *b, uint32_t abandon) {
  uint32_t prev[GE_LEN], cur[GE_LEN];
  for (int j = 0; j < GE_LEN; j++) prev[j] = GE_INF;

  for (int i = 0; i < GE_LEN; i++) {
    int jlo = i - GE_BAND; if (jlo < 0) jlo = 0;
    int jhi = i + GE_BAND; if (jhi > GE_LEN - 1) jhi = GE_LEN - 1;
    for (int j = 0; j < GE_LEN; j++) cur[j] = GE_INF;

    uint32_t rowMin = GE_INF;
    const int16_t *pa = a + i * GE_AXES;

    for (int j = jlo; j <= jhi; j++) {
      const int16_t *pb = b + j * GE_AXES;
      uint32_t c = 0;
      for (int k = 0; k < GE_AXES; k++) {
        int32_t d = (int32_t)pa[k] - (int32_t)pb[k];
        c += (uint32_t)(d < 0 ? -d : d);
      }
      uint32_t best;
      if (i == 0 && j == 0) {
        best = 0;
      } else {
        best = GE_INF;
        if (i > 0 && prev[j] < best) best = prev[j];
        if (j > 0 && cur[j - 1] < best) best = cur[j - 1];
        if (i > 0 && j > 0 && prev[j - 1] < best) best = prev[j - 1];
      }
      if (best == GE_INF) continue;
      cur[j] = best + c;
      if (cur[j] < rowMin) rowMin = cur[j];
    }
    if (rowMin == GE_INF || rowMin > abandon) return GE_INF;
    for (int j = 0; j < GE_LEN; j++) prev[j] = cur[j];
  }
  return prev[GE_LEN - 1];
}

// Normalised DTW distance (average per-step 6-axis SAD). GE_INF if abandoned.
// limitNorm = abandon when it cannot beat this normalised value.
static uint32_t ge_dtw_norm(const int16_t *a, const int16_t *b, uint32_t limitNorm) {
  uint32_t raw;
  if (limitNorm >= (0x7FFFFFFFUL >> GE_NORM_SHIFT) - 1) raw = 0x7FFFFFFEUL;
  else raw = (limitNorm << GE_NORM_SHIFT) + ((1UL << GE_NORM_SHIFT) - 1);
  uint32_t d = ge_dtw(a, b, raw);
  if (d == GE_INF) return GE_INF;
  return d >> GE_NORM_SHIFT;
}

// Minimum normalised distance from candidate to any of `count` templates.
static uint32_t ge_class_dist(const int16_t *cand, const int16_t *tpls,
                              uint8_t count, uint32_t limitNorm) {
  uint32_t best = GE_INF;
  for (uint8_t t = 0; t < count; t++) {
    uint32_t lim = (best < limitNorm) ? best : limitNorm;
    uint32_t d = ge_dtw_norm(cand, tpls + (uint32_t)t * GE_TPL_WORDS, lim);
    if (d < best) best = d;
  }
  return best;
}

// Largest "nearest-neighbour inside the set" distance (leave-one-out).
static uint32_t ge_loo_max(const int16_t *tpls, uint8_t count) {
  uint32_t mx = 0;
  for (uint8_t i = 0; i < count; i++) {
    uint32_t mn = GE_INF;
    for (uint8_t j = 0; j < count; j++) {
      if (i == j) continue;
      uint32_t d = ge_dtw_norm(tpls + (uint32_t)i * GE_TPL_WORDS,
                               tpls + (uint32_t)j * GE_TPL_WORDS, GE_INF);
      if (d < mn) mn = d;
    }
    if (mn != GE_INF && mn > mx) mx = mn;
  }
  return mx;
}

static uint32_t ge_threshold(uint32_t looMax) {
  return (looMax * GE_THR_FACTOR) / 10 + GE_THR_MARGIN;
}

#endif
