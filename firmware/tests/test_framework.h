/**
 * @file test_framework.h
 * @brief Lightweight zero-dependency C unit test assertion macros.
 */

#ifndef TEST_FRAMEWORK_H
#define TEST_FRAMEWORK_H

#include <math.h>
#include <stdio.h>

static int g_tests_run    = 0;
static int g_tests_failed = 0;

#define ASSERT_TRUE(expr)                                                              \
    do {                                                                               \
        if (!(expr)) {                                                                 \
            fprintf(stderr, "  [FAIL] %s:%d: expected true: %s\n", __FILE__, __LINE__, \
                    #expr);                                                            \
            return 1;                                                                  \
        }                                                                              \
    } while (0)

#define ASSERT_EQ_INT(expected, actual)                                                       \
    do {                                                                                      \
        long long _e = (long long)(expected);                                                 \
        long long _a = (long long)(actual);                                                   \
        if (_e != _a) {                                                                       \
            fprintf(stderr, "  [FAIL] %s:%d: expected %lld, got %lld (%s)\n", __FILE__,       \
                    __LINE__, _e, _a, #actual);                                               \
            return 1;                                                                         \
        }                                                                                     \
    } while (0)

#define ASSERT_NEAR(expected, actual, tol)                                                    \
    do {                                                                                      \
        double _e = (double)(expected);                                                       \
        double _a = (double)(actual);                                                         \
        if (fabs(_e - _a) > (double)(tol)) {                                                  \
            fprintf(stderr, "  [FAIL] %s:%d: expected %.5f +/- %.5f, got %.5f (%s)\n",        \
                    __FILE__, __LINE__, _e, (double)(tol), _a, #actual);                      \
            return 1;                                                                         \
        }                                                                                     \
    } while (0)

#define RUN_TEST(fn)                                     \
    do {                                                 \
        g_tests_run++;                                   \
        if ((fn)() == 0) {                               \
            printf("  [PASS] %s\n", #fn);                \
        } else {                                         \
            g_tests_failed++;                            \
        }                                                \
    } while (0)

#endif /* TEST_FRAMEWORK_H */
