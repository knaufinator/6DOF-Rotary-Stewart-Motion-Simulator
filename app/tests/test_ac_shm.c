/*
 * Unit tests for app/plugins/ac_shm.h: page layout, body-frame channels, the
 * scaling contract against a reference scaler, the 10 ms frame clock
 * and the raw-rate statistics. Console program, exit 0 = all passed.
 *   cl /W4 /I ..\plugins test_ac_shm.c
 */
#include "ac_shm.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

/* Reference scaler (the contract, written out independently): raw <0 maps min..0 to -100..0, raw >=0 maps 0..max to
 * 0..+100, clamped; a degenerate min / max counts as -1 / +1. */
static float ref_scale_asymmetric(float raw, float min_v, float max_v) {
    float pct;
    if (raw < 0.0f) { float denom = (min_v < -0.001f) ? min_v : -1.0f; pct = (raw / denom) * -100.0f; }
    else { float denom = (max_v > 0.001f) ? max_v : 1.0f; pct = (raw / denom) * 100.0f; }
    if (pct > 100.0f) pct = 100.0f;
    if (pct < -100.0f) pct = -100.0f;
    return pct;
}

static int g_checks = 0, g_fails = 0;
static const char* g_test = "";
#define CHECK(c) do { g_checks++; if (!(c)) { g_fails++; printf("  FAIL %s line %d: %s\n", g_test, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) do { double _a = (a), _b = (b); g_checks++; if (fabs(_a - _b) > (tol)) { g_fails++; \
    printf("  FAIL %s line %d: %s = %.9g, want %.9g\n", g_test, __LINE__, #a, _a, _b); } } while (0)
#define TEST(n) do { g_test = n; printf("[test] %s\n", n); } while (0)

static void test_layout(void) {
    TEST("physics page offsets (AC shared memory doc, pack 4)");
    CHECK(sizeof(AcPhysics) == 580);
    CHECK(offsetof(AcPhysics, packetId) == 0);
    CHECK(offsetof(AcPhysics, speedKmh) == 28);
    CHECK(offsetof(AcPhysics, velocity) == 32);
    CHECK(offsetof(AcPhysics, accG) == 44);
    CHECK(offsetof(AcPhysics, suspensionTravel) == 184);
    CHECK(offsetof(AcPhysics, heading) == 208);
    CHECK(offsetof(AcPhysics, pitch) == 212);
    CHECK(offsetof(AcPhysics, roll) == 216);
    CHECK(offsetof(AcPhysics, localAngularVel) == 296);
    CHECK(offsetof(AcPhysics, isAIControlled) == 416);
    CHECK(offsetof(AcPhysics, tyreContactPoint) == 420);
    CHECK(offsetof(AcPhysics, brakeBias) == 564);
    CHECK(offsetof(AcPhysics, localVelocity) == 568);
    CHECK(sizeof(AcRecord) == AC_REC_BYTES);
    CHECK(offsetof(AcRecord, t) == 8);
    CHECK(offsetof(AcRecord, n) == 24);
    CHECK(offsetof(AcRecord, payload) == 32);
}

static void test_channels(void) {
    AcPhysics p; AcMotion m; AcSigns s = AC_SIGNS_DEFAULT;
    int ch[6] = { AC_CH_SURGE_G, AC_CH_SWAY_G, AC_CH_HEAVE_G, AC_CH_ROLL, AC_CH_PITCH, AC_CH_YAW_RATE };
    float mn[6] = { -1.5f, -1.5f, -1.0f, -0.5f, -0.5f, -1.5f }, mx[6] = { 1.0f, 1.5f, 1.0f, 0.5f, 0.5f, 1.5f };
    float inv[6] = { 0, 0, 0, 0, 0, 0 }, pct[6], raw[6];
    TEST("channels and the scaling contract");
    memset(&p, 0, sizeof(p));
    p.accG.x = 0.75f; p.accG.y = -0.25f; p.accG.z = -0.6f; p.roll = 0.1f; p.pitch = -0.2f;
    p.localAngularVel.x = 0.3f; p.localAngularVel.y = 0.9f; p.localAngularVel.z = -0.4f;
    p.velocity.x = 3; p.velocity.z = 4;
    ac_to_motion(&p, &s, &m);
    NEAR(m.surge_g, -0.6, 1e-6); NEAR(m.sway_g, 0.75, 1e-6); NEAR(m.heave_g, -0.25, 1e-6);
    NEAR(m.roll, 0.1, 1e-6); NEAR(m.pitch, -0.2, 1e-6); NEAR(m.yaw_rate, 0.9, 1e-6);
    NEAR(m.pitch_rate, 0.3, 1e-6); NEAR(m.roll_rate, -0.4, 1e-6); NEAR(m.speed, 5.0, 1e-6);
    s.surge_from_accz = -1; s.yaw_from_angy = -1;
    ac_to_motion(&p, &s, &m);
    NEAR(m.surge_g, 0.6, 1e-6); NEAR(m.yaw_rate, -0.9, 1e-6);
    ac_to_motion(&p, NULL, &m);
    ac_scale_axes(&m, ch, mn, mx, inv, pct, raw);
    NEAR(pct[0], -40.0, 1e-4); NEAR(pct[1], 50.0, 1e-4); NEAR(pct[2], -25.0, 1e-4);
    NEAR(pct[3], 20.0, 1e-4); NEAR(pct[4], -40.0, 1e-4); NEAR(pct[5], 60.0, 1e-4);
    NEAR(raw[0], -0.6, 1e-6);
    inv[5] = 1; ac_scale_axes(&m, ch, mn, mx, inv, pct, raw);
    NEAR(pct[5], -60.0, 1e-4); NEAR(raw[5], 0.9, 1e-6);   /* raw is before invert */
    {   /* the scaler is the contract's, bit for bit */
        int i, j, same = 1;
        for (i = -3000; i <= 3000; i += 7)
            for (j = 0; j < 6; j++) {
                float v = (float)i * 0.001f;
                if (ac_scale_asymmetric(v, mn[j], mx[j]) != ref_scale_asymmetric(v, mn[j], mx[j])) same = 0;
            }
        CHECK(same);
    }
    NEAR(ac_scale_asymmetric(9.0f, -1.0f, 1.0f), 100.0, 0); NEAR(ac_scale_asymmetric(-9.0f, -1.0f, 1.0f), -100.0, 0);
    p.accG.x = (float)NAN; CHECK(!ac_finite_physics(&p)); p.accG.x = 0; CHECK(ac_finite_physics(&p));
    CHECK(ac_motion_channel(&m, AC_CH_UNUSED_9) == 0.0);
}

static void test_clock(void) {
    AcFrameClock c; uint64_t k = 99;
    TEST("10 ms frame clock: one take per tick, late ticks taken once, missed counted");
    ac_clock_reset(&c, 100.0);
    NEAR(ac_clock_next_s(&c), 100.0, 1e-12);
    CHECK(!ac_clock_take(&c, 99.999, &k));
    CHECK(ac_clock_take(&c, 100.0003, &k) && k == 0);
    CHECK(!ac_clock_take(&c, 100.005, &k));            /* same tick again: no */
    NEAR(ac_clock_next_s(&c), 100.010, 1e-9);
    CHECK(ac_clock_take(&c, 100.0101, &k) && k == 1);
    CHECK(c.missed == 0);
    CHECK(ac_clock_take(&c, 100.0452, &k) && k == 4);  /* 2 and 3 slept through */
    CHECK(c.missed == 2);
    NEAR(c.late_max_ms, 5.2, 1e-6);
    NEAR(ac_clock_next_s(&c), 100.050, 1e-9);
    CHECK(c.ticks == 3);
    {   /* 10 s of 1 ms polls with jitter: exactly 1000 takes, none missed */
        int i, takes = 0; double t;
        ac_clock_reset(&c, 0.0);
        for (i = 0; i < 10000; i++) {
            t = i * 0.001 + ((i * 7919) % 400) * 1e-6;
            if (t >= ac_clock_next_s(&c) && ac_clock_take(&c, t, &k)) takes++;
        }
        CHECK(takes == 1000); CHECK(c.missed == 0); CHECK(c.late_max_ms < 1.5);
    }
}

static void test_raw_stats(void) {
    AcRawStats s; int i;
    TEST("raw-rate statistics: rate, gaps, packetId skips");
    ac_raw_reset(&s);
    for (i = 0; i < 1000; i++) ac_raw_feed(&s, 10 + i, i * 0.003);   /* 333 Hz */
    NEAR(ac_raw_rate(&s, 2.997, 1.0), 334.0, 1.5);
    CHECK(s.pid_skips == 0 && s.gaps_over_20ms == 0);
    NEAR(s.gap_max_ms, 3.0, 1e-6);
    ac_raw_feed(&s, 1012, 3.06);                                     /* 63 ms gap, 2 ids missed */
    CHECK(s.pid_skips == 2 && s.gaps_over_20ms == 1 && s.gaps_over_50ms == 1);
    NEAR(s.gap_max_ms, 63.0, 1e-6);
    ac_raw_feed(&s, 5, 3.063);
    CHECK(s.pid_back == 1);
    CHECK(s.samples == 1002);
}

int main(void) {
    test_layout(); test_channels(); test_clock(); test_raw_stats();
    printf("%d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
