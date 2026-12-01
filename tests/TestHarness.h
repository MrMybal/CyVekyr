#pragma once

// Minimal self-contained test harness (no external framework).

#if defined(_MSC_VER)
#pragma warning(disable : 4127) // constant conditions in CHECK() are intentional
#endif

#include <cyskalyr/core/Math.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

namespace cyvtest {

struct TestCase {
    const char* name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}

inline int& failures() {
    static int f = 0;
    return f;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) { registry().push_back({name, std::move(fn)}); }
};

inline int runAll(int argc, char** argv) {
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int ran = 0;
    for (const auto& t : registry()) {
        if (filter && std::string(t.name).find(filter) == std::string::npos) continue;
        const int before = failures();
        const auto t0 = std::chrono::steady_clock::now();
        std::printf("[ RUN  ] %s\n", t.name);
        std::fflush(stdout);
        t.fn();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::printf("[ %s ] %s (%.1f ms)\n", failures() == before ? " OK " : "FAIL", t.name, ms);
        std::fflush(stdout);
        ++ran;
    }
    std::printf("%d test(s), %d failure(s)\n", ran, failures());
    return failures() == 0 && ran > 0 ? 0 : 1;
}

inline double nowMs() {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

} // namespace cyvtest

#define CYV_CONCAT2(a, b) a##b
#define CYV_CONCAT(a, b) CYV_CONCAT2(a, b)
#define TEST_CASE(name)                                                                                           \
    static void CYV_CONCAT(cyvTest_, __LINE__)();                                                                 \
    static ::cyvtest::Registrar CYV_CONCAT(cyvReg_, __LINE__)(name, &CYV_CONCAT(cyvTest_, __LINE__));             \
    static void CYV_CONCAT(cyvTest_, __LINE__)()

#define CHECK(cond)                                                                                               \
    do {                                                                                                          \
        if (!(cond)) {                                                                                            \
            std::printf("  CHECK failed %s:%d: %s\n", __FILE__, __LINE__, #cond);                                 \
            ++::cyvtest::failures();                                                                              \
        }                                                                                                         \
    } while (0)

#define CHECK_MSG(cond, ...)                                                                                      \
    do {                                                                                                          \
        if (!(cond)) {                                                                                            \
            std::printf("  CHECK failed %s:%d: %s -- ", __FILE__, __LINE__, #cond);                               \
            std::printf(__VA_ARGS__);                                                                             \
            std::printf("\n");                                                                                    \
            ++::cyvtest::failures();                                                                              \
        }                                                                                                         \
    } while (0)

#define REQUIRE(cond)                                                                                             \
    do {                                                                                                          \
        if (!(cond)) {                                                                                            \
            std::printf("  REQUIRE failed %s:%d: %s\n", __FILE__, __LINE__, #cond);                               \
            ++::cyvtest::failures();                                                                              \
            return;                                                                                               \
        }                                                                                                         \
    } while (0)

#define CHECK_NEAR(a, b, eps) CHECK_MSG(cyskalyr::abs(static_cast<double>(a) - static_cast<double>(b)) <= (eps), "%g vs %g", static_cast<double>(a), static_cast<double>(b))

// Time limits (latency, frame budgets, cut times) hold for optimised builds only: Debug and
// AddressSanitizer runs check results, not speed (the probe takes 60-80 us there, 20-25 us in Release).
#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#define CYV_SANITIZED 1
#endif
#endif
#if defined(__SANITIZE_ADDRESS__)
#define CYV_SANITIZED 1
#endif
#if defined(NDEBUG) && !defined(CYV_SANITIZED)
#define CYV_CHECK_LATENCY(cond, ...) CHECK_MSG(cond, __VA_ARGS__)
#else
#define CYV_CHECK_LATENCY(cond, ...) ((void)(cond))
#endif

#define CYV_TEST_MAIN()                                                                                           \
    int main(int argc, char** argv) { return ::cyvtest::runAll(argc, argv); }
