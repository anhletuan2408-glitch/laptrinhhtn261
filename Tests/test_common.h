/**
 * @file test_common.h
 * @brief Khung unit test tối giản cho test chạy trên PC (không thư viện ngoài).
 *
 *   TEST(ten) { CHECK(x == 1); CHECK_NEAR(v, 1.0, 1e-3); }
 *   int main(void) { RUN(ten); return TEST_REPORT(); }
 */
#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <math.h>
#include <stdio.h>

static int g_tests_run = 0;
static int g_tests_failed = 0;
static int g_cur_failed = 0;

#define TEST(name) static void name(void)

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);             \
            g_cur_failed = 1;                                                    \
        }                                                                        \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
    do {                                                                         \
        double _a = (double)(a), _b = (double)(b);                               \
        if (fabs(_a - _b) > (double)(tol)) {                                     \
            printf("  FAIL %s:%d: %s = %g, expected %g (tol %g)\n", __FILE__,    \
                   __LINE__, #a, _a, _b, (double)(tol));                         \
            g_cur_failed = 1;                                                    \
        }                                                                        \
    } while (0)

#define RUN(name)                                                                \
    do {                                                                         \
        g_cur_failed = 0;                                                        \
        name();                                                                  \
        g_tests_run++;                                                           \
        if (g_cur_failed) {                                                      \
            g_tests_failed++;                                                    \
            printf("[FAIL] %s\n", #name);                                        \
        } else {                                                                 \
            printf("[ OK ] %s\n", #name);                                        \
        }                                                                        \
    } while (0)

#define TEST_REPORT()                                                            \
    (printf("%d/%d passed\n", g_tests_run - g_tests_failed, g_tests_run),        \
     g_tests_failed ? 1 : 0)

#endif /* TEST_COMMON_H */
