/**
 * @file foc_math.h
 * @brief Reference-frame transforms and small math helpers for FOC.
 *
 * Conventions (used everywhere in this project):
 *  - Amplitude-invariant Clarke transform: a phase current of peak I gives
 *    |i_alpha_beta| = I.
 *  - Park: d axis aligned with the rotor magnet flux, q axis 90 deg ahead.
 *  - Angles are in radians. "Electrical" angle = pole_pairs * mechanical angle.
 *
 * Everything is single precision (float) so it maps 1:1 onto the Cortex-M4F
 * FPU. Literals carry the 'f' suffix; the build uses -Wdouble-promotion to
 * catch accidental double math, which would run in software on the M4.
 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PI        3.14159265358979f
#define FOC_2PI       6.28318530717959f
#define FOC_SQRT3     1.73205080756888f
#define FOC_INV_SQRT3 0.57735026918963f

typedef struct {
    float alpha;
    float beta;
} foc_ab_t;

typedef struct {
    float d;
    float q;
} foc_dq_t;

static inline float foc_clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static inline float foc_signf(float x)
{
    return (x > 0.0f) ? 1.0f : ((x < 0.0f) ? -1.0f : 0.0f);
}

/** Wrap an angle to [0, 2*pi). */
static inline float foc_wrap_2pi(float x)
{
    x = fmodf(x, FOC_2PI);
    if (x < 0.0f) {
        x += FOC_2PI;
    }
    if (x >= FOC_2PI) { /* -tiny + 2*pi can round up to exactly 2*pi */
        x -= FOC_2PI;
    }
    return x;
}

/** Wrap an angle to [-pi, pi). */
static inline float foc_wrap_pi(float x)
{
    return foc_wrap_2pi(x + FOC_PI) - FOC_PI;
}

/** Clarke transform from three measured phase currents (uses all three,
 *  which averages measurement noise; exact when ia + ib + ic = 0). */
static inline foc_ab_t foc_clarke3(float ia, float ib, float ic)
{
    foc_ab_t r;
    r.alpha = (2.0f * ia - ib - ic) * (1.0f / 3.0f);
    r.beta  = (ib - ic) * FOC_INV_SQRT3;
    return r;
}

/** Clarke transform from two phase currents, assuming ia + ib + ic = 0. */
static inline foc_ab_t foc_clarke2(float ia, float ib)
{
    foc_ab_t r;
    r.alpha = ia;
    r.beta  = (ia + 2.0f * ib) * FOC_INV_SQRT3;
    return r;
}

/** Inverse Clarke: alpha/beta -> phase quantities a, b, c. */
static inline void foc_inv_clarke(foc_ab_t v, float abc[3])
{
    abc[0] = v.alpha;
    abc[1] = -0.5f * v.alpha + 0.5f * FOC_SQRT3 * v.beta;
    abc[2] = -0.5f * v.alpha - 0.5f * FOC_SQRT3 * v.beta;
}

/** Park transform (stationary -> rotor frame), given sin/cos of the angle. */
static inline foc_dq_t foc_park(foc_ab_t x, float s, float c)
{
    foc_dq_t r;
    r.d = x.alpha * c + x.beta * s;
    r.q = -x.alpha * s + x.beta * c;
    return r;
}

/** Inverse Park transform (rotor -> stationary frame). */
static inline foc_ab_t foc_inv_park(foc_dq_t x, float s, float c)
{
    foc_ab_t r;
    r.alpha = x.d * c - x.q * s;
    r.beta  = x.d * s + x.q * c;
    return r;
}

#ifdef __cplusplus
}
#endif

#endif /* FOC_MATH_H */
