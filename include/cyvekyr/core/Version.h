#pragma once

namespace cyvekyr {

inline constexpr int kVersionMajor = 0;
inline constexpr int kVersionMinor = 2;
inline constexpr int kVersionPatch = 1;
inline constexpr const char* kVersionString = "0.2.1";

/// False when CyVekyr's compiled library was built with floating-point contraction or fast-math
/// (the probe of CySkalyr, run inside the library). Results are reproducible only when true.
[[nodiscard]] bool libraryFloatEnvironmentIsStrict() noexcept;

} // namespace cyvekyr
