#include "foc/foc_math.h"
#include "foc/foc_svpwm.h"
#include "test_util.h"

static void test_zero_vector(void)
{
    float d[3];
    CHECK(foc_svpwm(0.0f, 0.0f, 12.0f, d) == 0);
    for (int k = 0; k < 3; ++k) {
        CHECK_NEAR(d[k], 0.5f, 1e-6);
    }
}

/* The averaged inverter output must reproduce the commanded vector over the
 * whole linear range |v| <= Vbus/sqrt(3), at every angle. */
static void test_reconstruction(void)
{
    const float vbus = 24.0f;
    const float vlin = vbus * FOC_INV_SQRT3;
    for (float mag = 0.0f; mag <= 0.999f * vlin; mag += 0.1f * vlin) {
        for (float th = 0.0f; th < FOC_2PI; th += 0.05f) {
            const float va = mag * cosf(th);
            const float vb = mag * sinf(th);
            float d[3];
            CHECK(foc_svpwm(va, vb, vbus, d) == 0);
            for (int k = 0; k < 3; ++k) {
                CHECK(d[k] >= 0.0f && d[k] <= 1.0f);
            }
            const float v0 = d[0] * vbus;
            const float v1 = d[1] * vbus;
            const float v2 = d[2] * vbus;
            CHECK_NEAR((2.0f * v0 - v1 - v2) / 3.0f, va, 1e-3);
            CHECK_NEAR((v1 - v2) * FOC_INV_SQRT3, vb, 1e-3);
        }
    }
}

static void test_overmodulation_flagged(void)
{
    const float vbus = 12.0f;
    float d[3];
    /* along a hexagon edge midpoint (30 deg) the linear limit is Vbus/sqrt(3) */
    const float th = FOC_PI / 6.0f;
    const float mag = 1.05f * vbus * FOC_INV_SQRT3;
    CHECK(foc_svpwm(mag * cosf(th), mag * sinf(th), vbus, d) == 1);
    for (int k = 0; k < 3; ++k) {
        CHECK(d[k] >= 0.0f && d[k] <= 1.0f);
    }
}

int main(void)
{
    RUN(test_zero_vector);
    RUN(test_reconstruction);
    RUN(test_overmodulation_flagged);
    TEST_MAIN_END();
}
