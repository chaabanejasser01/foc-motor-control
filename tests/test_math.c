#include "foc/foc_math.h"
#include "foc/foc_tuning.h"
#include "test_util.h"

static void test_wrap(void)
{
    CHECK_NEAR(foc_wrap_2pi(0.0f), 0.0f, 1e-6);
    CHECK_NEAR(foc_wrap_2pi(-0.5f), FOC_2PI - 0.5f, 1e-5);
    CHECK_NEAR(foc_wrap_2pi(7.0f * FOC_2PI + 1.0f), 1.0f, 1e-4);
    CHECK(foc_wrap_2pi(-1e-9f) < FOC_2PI);
    CHECK_NEAR(foc_wrap_pi(FOC_PI + 0.25f), -FOC_PI + 0.25f, 1e-5);
    CHECK_NEAR(foc_wrap_pi(-3.0f * FOC_2PI - 0.25f), -0.25f, 1e-4);
    for (float x = -50.0f; x < 50.0f; x += 0.37f) {
        const float w = foc_wrap_pi(x);
        CHECK(w >= -FOC_PI && w < FOC_PI);
    }
}

/* A balanced set of phase currents with peak I at angle th must map to
 * |i_ab| = I (amplitude-invariant) and to id = I, iq = 0 in a frame at th. */
static void test_clarke_park(void)
{
    const float amp = 1.7f;
    for (float th = 0.0f; th < FOC_2PI; th += 0.1f) {
        const float ia = amp * cosf(th);
        const float ib = amp * cosf(th - FOC_2PI / 3.0f);
        const float ic = amp * cosf(th + FOC_2PI / 3.0f);
        const foc_ab_t a3 = foc_clarke3(ia, ib, ic);
        const foc_ab_t a2 = foc_clarke2(ia, ib);
        CHECK_NEAR(a3.alpha, a2.alpha, 1e-5);
        CHECK_NEAR(a3.beta, a2.beta, 1e-5);
        CHECK_NEAR(hypotf(a3.alpha, a3.beta), amp, 1e-5);

        const foc_dq_t dq = foc_park(a3, sinf(th), cosf(th));
        CHECK_NEAR(dq.d, amp, 1e-5);
        CHECK_NEAR(dq.q, 0.0f, 1e-5);
    }
}

static void test_park_roundtrip(void)
{
    const foc_dq_t x = {0.3f, -1.2f};
    for (float th = -10.0f; th < 10.0f; th += 0.77f) {
        const float s = sinf(th);
        const float c = cosf(th);
        const foc_dq_t y = foc_park(foc_inv_park(x, s, c), s, c);
        CHECK_NEAR(y.d, x.d, 1e-5);
        CHECK_NEAR(y.q, x.q, 1e-5);

        float abc[3];
        foc_inv_clarke(foc_inv_park(x, s, c), abc);
        CHECK_NEAR(abc[0] + abc[1] + abc[2], 0.0f, 1e-5);
        const foc_ab_t back = foc_clarke3(abc[0], abc[1], abc[2]);
        const foc_dq_t z = foc_park(back, s, c);
        CHECK_NEAR(z.d, x.d, 1e-5);
        CHECK_NEAR(z.q, x.q, 1e-5);
    }
}

static void test_tuning(void)
{
    const foc_gains_t g = foc_tune(2.0f, 1e-3f, 0.05f, 1e-5f, 1000.0f, 20.0f);
    const float wc = FOC_2PI * 1000.0f;
    const float wv = FOC_2PI * 20.0f;
    CHECK_NEAR(g.cur_kp, 1e-3f * wc, 1e-4);
    CHECK_NEAR(g.cur_ki, 2.0f * wc, 1e-2);
    CHECK_NEAR(g.vel_kp, 1e-5f * wv / 0.05f, 1e-6);
    CHECK_NEAR(g.vel_ki, g.vel_kp * wv / 4.0f, 1e-5);

    /* 920 KV, 7 pole pairs -> about 0.856 mWb; Kt = 1.5 p flux */
    const float flux = foc_flux_from_kv(7, 920.0f);
    CHECK_NEAR(flux, 8.56e-4f, 5e-6);
    CHECK_NEAR(foc_kt_from_flux(7, flux), 1.5f * 7.0f * flux, 1e-9);
}

int main(void)
{
    RUN(test_wrap);
    RUN(test_clarke_park);
    RUN(test_park_roundtrip);
    RUN(test_tuning);
    TEST_MAIN_END();
}
