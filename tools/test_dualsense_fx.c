// The DualSense's haptic effects (runtime/hle/dualsense_fx.c), synthetic: one made-up footstep sound (a heel's thud
// and a crunch of noise) through the step recipe on every ground, measured - how long it lasts, how high it sits
// (its spectral centroid), how much of it is texture (its energy above 250 Hz), how far a left foot leans left - and
// the grounds checked against what each should feel like; and the game's mix read as how close and to which side a
// sound is (a made-up MixRampGroupedCommand). No game files or controller. make test-dualsense-fx
#include <assert.h>
#include <stdio.h>
#include "../runtime/hle/dualsense_fx.c"

Settings g_settings = {.rumble = true, .rumble_strength = 100};
uint64_t plat_now_ns(void) { return 0; }
uint64_t rt_log_bytes;  // (rt.h's LOG: runtime/dispatch.c)
void rt_log_capped(void) {}
void dualsense_trigger_event(int ev, int arg) { (void)ev, (void)arg; }
void dualsense_glow(int kind, float strength) { (void)kind, (void)strength; }

// A made-up footstep at 48 kHz: a 70 Hz thud and, 40 ms later, a decaying crunch of white noise
static int fake_step(int16_t *pcm) {
    int n = 48000 * 3 / 10;
    uint32_t r = 12345;
    for (int i = 0; i < n; i++) {
        double t = i / 48000.0, v = .5 * exp(-t / .03) * sin(TAU * 70 * t);
        r = r * 1664525u + 1013904223u;
        if (t > .04) v += .4 * exp(-(t - .04) / .06) * ((int32_t)r / 2147483648.0);
        pcm[i] = (int16_t)(v * 30000);
    }
    return n;
}

typedef struct { double ms, centroid, texture, lean; } Measure;

static Measure measure(const Slot *s, int len) {
    Measure m = {0};
    double pk = 0, e[2] = {0};
    int last = 0;
    for (int i = 0; i < len; i++)
        for (int c = 0; c < 2; c++) pk = fmax(pk, fabs(s->buf[c][i])), e[c] += s->buf[c][i] * s->buf[c][i];
    for (int i = 0; i < len; i++)
        if (fabs(s->buf[0][i]) > pk * .05 || fabs(s->buf[1][i]) > pk * .05) last = i;
    m.ms = last * 1000.0 / FX_RATE;
    m.lean = e[0] / (e[0] + e[1] + 1e-12);
    double sum = 0, wsum = 0, hi = 0;  // (Goertzel per 10 Hz over the mix)
    for (int f = 20; f <= 1200; f += 10) {
        double w = TAU * f / FX_RATE, c = 2 * cos(w), s0 = 0, s1 = 0, s2 = 0;
        for (int i = 0; i < len; i++) s0 = s->buf[0][i] + s->buf[1][i] + c * s1 - s2, s2 = s1, s1 = s0;
        double p = s1 * s1 + s2 * s2 - c * s1 * s2;
        sum += p, wsum += p * f;
        if (f > 250) hi += p;
    }
    m.centroid = wsum / (sum + 1e-12), m.texture = hi / (sum + 1e-12);
    return m;
}

int main(void) {
    static int16_t pcm[48000];
    int n = fake_step(pcm);
    static const char *const gname[G_COUNT] = {"none", "grass", "soil", "sand", "snow", "stone", "metal", "wood",
                                               "ice", "cloth", "bone", "water"};
    // Each ground in full (an arrow striking it), and under Link's running feet (its texture only a touch: steps come
    // several a second)
    Measure m[G_COUNT], step[G_COUNT];
    printf("%-6s %8s %9s %8s %6s %8s %8s\n", "ground", "ms", "centroid", "texture", "left", "step ms", "texture");
    for (int g = 0; g < G_COUNT; g++) {
        for (int k = 0; k < 2; k++) {
            int fx = k ? FX_STEP_RUN : FX_ARROW_HIT;
            Snd snd = {.fx = (uint16_t)fx, .side = SIDE_L, .ground = (uint8_t)g, .rate = 48000};
            Slot *s = slot_take();
            assert(s);
            int o = analyse(pcm, n, 48000, 20);
            int len = make_impacts(&recipes[fx], &snd, o, s);
            assert(len > 0);
            (k ? step : m)[g] = measure(s, len);
            s->state = 0;
        }
        printf("%-6s %8.0f %8.0fHz %7.0f%% %5.0f%% %8.0f %7.0f%%\n", gname[g], m[g].ms, m[g].centroid, m[g].texture * 100,
               m[g].lean * 100, step[g].ms, step[g].texture * 100);
    }
    fflush(stdout);  // (the table, before any check fails)
    // What each ground should feel like, against the others
    assert(m[G_METAL].ms > 2 * m[G_STONE].ms);                // metal rings on, stone stops dead
    assert(m[G_SAND].texture > m[G_STONE].texture);           // sand is a hail of grains
    assert(m[G_SAND].ms > m[G_STONE].ms);                     // and it gives
    assert(m[G_CLOTH].texture < .05 && m[G_CLOTH].centroid < m[G_STONE].centroid);  // cloth: a muffled thud only
    assert(m[G_ICE].centroid > m[G_GRASS].centroid);          // ice is high and glassy, grass low
    assert(m[G_STONE].centroid > m[G_SOIL].centroid);         // stone knocks higher than soil
    assert(m[G_WATER].ms > m[G_STONE].ms);                    // water swells
    for (int g = 0; g < G_COUNT; g++) assert(step[g].lean > .65 && step[g].lean < .95);  // a left foot leans left, not alone
    static const int soft[] = {G_GRASS, G_SAND, G_SNOW};  // (their long rustle: not under each step; snow keeps its creak)
    for (int i = 0; i < 3; i++) {
        int g = soft[i];
        assert(step[g].texture < .5 * m[g].texture && step[g].ms < 170 && (g == G_SNOW || step[g].ms < .75 * m[g].ms));
    }
    // A tick: short, high; a blast: long, low
    Slot *s = slot_take();
    Snd none = {.fx = FX_UI_DECIDE};
    float bh, bm;
    const Timbre *t = timbre_of(&recipes[FX_UI_DECIDE], &none, &bh, &bm);
    int len = finish(s, impact(s, 0, 1, 1, 1, t, bh, bm, false, NULL, 0, 1), .3f, SIDE_BOTH);
    Measure tick = measure(s, len);
    s->state = 0;
    s = slot_take();
    Snd boom = {.fx = FX_EXPLODE, .rate = 48000};
    len = make_flow(&recipes[FX_EXPLODE], &boom, analyse(pcm, n, 48000, 60), s);
    Measure blast = measure(s, len);
    s->state = 0;
    printf("tick %0.f ms %0.f Hz, blast %0.f ms %0.f Hz\n", tick.ms, tick.centroid, blast.ms, blast.centroid);
    assert(tick.ms < 40 && blast.centroid < tick.centroid);
    // The game's mix: a footstep of Link's (.085 to each front channel) at full strength, in the middle; a sound to
    // the left leans left without leaving the right silent; a distant one softer, though more than the ear hears it;
    // one too far, nothing; a stereo sound's first channel (its left only) not taken for a sound to the left
    static uint8_t cmd[MIX_GROUPED_SIZE];
    float v[6] = {.085f, .085f, 0, 0, 0, 0};
    for (int k = 0; k < 6; k++) memcpy(cmd + 0x84 + 4 * k, &v[k], 4), memcpy(cmd + 0xE4 + 4 * k, &v[k], 4);
    Mix mid = mix_read(cmd), left = {.1f, .025f}, far = {.008f, .008f}, gone = {.002f, .002f}, chan0 = {.12f, 0};
    float gl, gr;
    assert(fabsf(mix_level(mid, 1, MIX_REF) - 1) < .02f);
    mix_sides(mid, 1, &gl, &gr);
    assert(fabsf(gl - 1) < 1e-3f && fabsf(gr - 1) < 1e-3f);
    mix_sides(left, 1, &gl, &gr);
    printf("mix: middle %.2f, left %.2f/%.2f, far %.2f, gone %.2f\n", mix_level(mid, 1, MIX_REF), gl, gr,
           mix_level(far, 1, MIX_REF), mix_level(gone, 1, MIX_REF));
    assert(fabsf(gl - 1) < 1e-3f && gr >= .25f && gr < .6f);
    assert(mix_level(far, 1, MIX_REF) < .4f && mix_level(far, 1, MIX_REF) > hypotf(far.l, far.r) / MIX_REF);
    assert(mix_level(gone, 1, MIX_REF) == 0);
    mix_sides(chan0, 2, &gl, &gr);
    assert(gl == 1 && gr == 1 && mix_level(chan0, 2, MIX_REF) > .9f);
    printf("dualsense effects: grounds, sides, ticks, blasts and the mix checks passed\n");
    return 0;
}
