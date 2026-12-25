// vulkan/taa_strength.h: the default is the TAA as it was before the option, and each step up keeps more of the past
#include "../runtime/nvn/vulkan/taa_strength.h"
#include <stdio.h>

static int fails;
#define CHECK(c) do { if (!(c)) { printf("line %d: %s\n", __LINE__, #c); fails++; } } while (0)
static int near_(float a, float b) { return fabsf(a - b) < 1e-3f; }

int main(void) {
    float o[4], p[4];
    taa_strength_params(TAA_STRENGTH_DEFAULT / 100.0f, o);
    CHECK(near_(o[0], 0.08f) && near_(o[1], 0.3f) && near_(o[2], 1.5f) && near_(o[3], 0.9f));
    CHECK(near_(taa_strength_jitter(TAA_STRENGTH_DEFAULT / 100.0f), 1));
    for (int i = 0; i <= 100; i++) {  // (every percent the menu has)
        taa_strength_params(i / 100.0f, o);
        float j = taa_strength_jitter(i / 100.0f);
        CHECK(o[0] > 0.03f && o[0] <= 1 && o[1] >= o[0] && o[1] <= 1);  // (motion never keeps more than stillness)
        CHECK(o[2] >= o[3] && o[3] >= 0.7f && j >= 0 && j <= 1);
        if (i) CHECK(o[0] < p[0] && o[1] < p[1] && o[2] > p[2] && o[3] > p[3] && j >= taa_strength_jitter((i - 1) / 100.0f));
        for (int k = 0; k < 4; k++) p[k] = o[k];
    }
    taa_strength_params(0, o);  // (nothing of the past, no jitter: the image as it came)
    CHECK(o[0] == 1 && o[1] == 1 && taa_strength_jitter(0) == 0);
    taa_strength_params(0.1f, o);
    CHECK(near_(o[0], 0.4f) && near_(o[1], 0.6f) && near_(taa_strength_jitter(0.1f), 0.35f));
    taa_strength_params(-1, o), taa_strength_params(0, p);  // (out of range: the ends)
    CHECK(o[0] == p[0]);
    taa_strength_params(7, o), taa_strength_params(1, p);
    CHECK(o[0] == p[0]);
    printf(fails ? "test_taa_strength: %d failed\n" : "test_taa_strength: ok\n", fails);
    return fails != 0;
}
