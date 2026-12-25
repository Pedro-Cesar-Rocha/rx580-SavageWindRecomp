// Video > TAA strength: what 10% to 100% of it (s 0.1 .. 1) mean for the filter and the camera's jitter
// (tests/test_taa_strength.c)
#pragma once
#include <math.h>

#include "../../settings.h"  // TAA_STRENGTH_DEFAULT

// a from s = 0.1, b at the default, c at 1; straight lines between them
static inline float taa_strength_curve(float s, float a, float b, float c) {
    const float d = TAA_STRENGTH_DEFAULT / 10.0f;
    if (!(s > 0.1f)) return a;
    if (s >= 1) return c;
    return s <= d ? a + (b - a) * (s - 0.1f) / (d - 0.1f) : b + (c - b) * (s - d) / (1 - d);
}

// The filter's (shaders.c taa_fast.frag's pc.b): the new image's least share of a still pixel (1 / the frames blended)
// and of one in fast motion; the box the history is clipped to, in standard deviations, for each
static inline void taa_strength_params(float s, float o[4]) {
    o[0] = exp2f(taa_strength_curve(s, -1.3219f, -3.6439f, -4.6439f));  // 0.4, 0.08, 0.04
    o[1] = taa_strength_curve(s, 0.6f, 0.3f, 0.2f);
    o[2] = taa_strength_curve(s, 1.0f, 1.5f, 2.0f);
    o[3] = taa_strength_curve(s, 0.75f, 0.9f, 1.1f);
}

// How far the camera's jitter goes (1: half a pixel each way). Few frames blended can't hide a whole pixel's: it would
// show as a tremble.
static inline float taa_strength_jitter(float s) { return taa_strength_curve(s, 0.35f, 1.0f, 1.0f); }
