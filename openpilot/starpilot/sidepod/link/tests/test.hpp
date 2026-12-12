// test.hpp - a tiny self-contained test runner (no gtest). TEST(name) { CHECK(...); CHECK_EQ(a, b); }
#ifndef PL_TEST_HPP
#define PL_TEST_HPP

#include <stdio.h>
#include <string.h>

#include <vector>

namespace pltest {

struct Case { const char* name; void (*fn)(); };
inline std::vector<Case>& registry() { static std::vector<Case> r; return r; }
inline int& failures() { static int f = 0; return f; }
inline int& checks() { static int c = 0; return c; }
struct Reg { Reg(const char* n, void (*f)()) { registry().push_back({n, f}); } };

}  // namespace pltest

#define TEST(name)                                          \
    static void test_##name();                              \
    static pltest::Reg reg_##name(#name, test_##name);      \
    static void test_##name()

#define CHECK(c)                                                                                  \
    do {                                                                                          \
        pltest::checks()++;                                                                       \
        if (!(c)) { pltest::failures()++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } \
    } while (0)

#define CHECK_EQ(a, b)                                                                                              \
    do {                                                                                                            \
        pltest::checks()++;                                                                                         \
        const long long va_ = static_cast<long long>(a), vb_ = static_cast<long long>(b);                           \
        if (va_ != vb_) {                                                                                           \
            pltest::failures()++;                                                                                   \
            printf("  FAIL %s:%d: %s == %s (%lld vs %lld)\n", __FILE__, __LINE__, #a, #b, va_, vb_);               \
        }                                                                                                           \
    } while (0)

// |a - b| <= tol
#define CHECK_NEAR(a, b, tol)                                                                                       \
    do {                                                                                                            \
        pltest::checks()++;                                                                                         \
        const double va_ = static_cast<double>(a), vb_ = static_cast<double>(b);                                    \
        if (!(va_ - vb_ <= (tol) && vb_ - va_ <= (tol))) {                                                          \
            pltest::failures()++;                                                                                   \
            printf("  FAIL %s:%d: %s ~ %s (%g vs %g, tol %g)\n", __FILE__, __LINE__, #a, #b, va_, vb_, (double)(tol)); \
        }                                                                                                           \
    } while (0)

#endif
