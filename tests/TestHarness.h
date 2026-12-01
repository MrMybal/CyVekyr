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

inline int& latencyNotes() {
    static int n = 0;
    return n;
}

#if defined(__has_feature)
#if __has_feature(address_sanitizer)
#define CYV_SANITIZED 1
#endif
#endif
#if defined(__SANITIZE_ADDRESS__)
#define CYV_SANITIZED 1
#endif

/// CYVEKYR_STRICT_LATENCY=1: time limits fail (optimised, non-instrumented builds only).
inline bool strictLatency() {
#if defined(NDEBUG) && !defined(CYV_SANITIZED)
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4996) // getenv: read once, never written
#endif
    static const char* const value = std::getenv("CYVEKYR_STRICT_LATENCY");
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
    static const bool strict = value != nullptr && value[0] == '1';
    return strict;
#else
    return false;
#endif
}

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
    std::printf("%d test(s), %d failure(s)", ran, failures());
    if (latencyNotes() > 0) std::printf(", %d latency note(s)", latencyNotes());
    std::printf("\n");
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

// Time limits (latency, frame budgets, cut times) depend on the host: a loaded machine, a Debug or
// an AddressSanitizer build is slower without anything being wrong. They are REPORTED, never a
// failure by default: a "LATENCY note" line and a count in the summary. CYVEKYR_STRICT_LATENCY=1
// turns them into failures in optimised, non-instrumented builds (a dedicated, quiet machine).
#define CYV_CHECK_LATENCY(cond, ...)                                                                              \
    do {                                                                                                          \
        if (!(cond)) {                                                                                            \
            if (::cyvtest::strictLatency()) {                                                                     \
                CHECK_MSG(cond, __VA_ARGS__);                                                                     \
            } else {                                                                                              \
                std::printf("  LATENCY note %s:%d: %s -- ", __FILE__, __LINE__, #cond);                           \
                std::printf(__VA_ARGS__);                                                                         \
                std::printf(" (reported, not a failure: timings depend on the host)\n");                          \
                ++::cyvtest::latencyNotes();                                                                      \
            }                                                                                                     \
        }                                                                                                         \
    } while (0)

#define CYV_TEST_MAIN()                                                                                           \
    int main(int argc, char** argv) { return ::cyvtest::runAll(argc, argv); }
