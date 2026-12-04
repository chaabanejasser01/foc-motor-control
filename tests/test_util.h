/* Minimal test harness: no external dependency, works on host and in CI. */
#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include <math.h>
#include <stdio.h>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond)                                                                \
    do {                                                                           \
        ++g_checks;                                                                \
        if (!(cond)) {                                                             \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                          \
        }                                                                          \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                        \
    do {                                                                             \
        ++g_checks;                                                                  \
        const double a_ = (double)(a), b_ = (double)(b), t_ = (double)(tol);         \
        if (!(fabs(a_ - b_) <= t_)) {                                                \
            fprintf(stderr, "%s:%d: CHECK_NEAR failed: %s = %g, %s = %g, tol %g\n",  \
                    __FILE__, __LINE__, #a, a_, #b, b_, t_);                         \
            ++g_failures;                                                            \
        }                                                                            \
    } while (0)

#define CHECK_LT(a, b)                                                                     \
    do {                                                                                   \
        ++g_checks;                                                                        \
        const double a_ = (double)(a), b_ = (double)(b);                                   \
        if (!(a_ < b_)) {                                                                  \
            fprintf(stderr, "%s:%d: CHECK_LT failed: %s = %g, limit %s = %g\n", __FILE__,  \
                    __LINE__, #a, a_, #b, b_);                                             \
            ++g_failures;                                                                  \
        }                                                                                  \
    } while (0)

#define RUN(test)                      \
    do {                               \
        printf("[ RUN  ] %s\n", #test); \
        test();                        \
    } while (0)

#define TEST_MAIN_END()                                                          \
    do {                                                                         \
        printf("%d checks, %d failures\n", g_checks, g_failures);                \
        return g_failures ? 1 : 0;                                               \
    } while (0)

#endif /* TEST_UTIL_H */
