#pragma once

// Exact-ish geometric predicates shared by the three domains (double precision).

#include "cyvekyr/core/Types.h"

namespace cyvekyr::geom {

/// Separating-axis triangle / AABB overlap test (Akenine-Moller).
[[nodiscard]] bool triangleOverlapsAabb(const double3& a, const double3& b, const double3& c,
                                        const double3& boxCenter, const double3& boxHalf) noexcept;

/// Segment / triangle intersection (Moller-Trumbore). Returns t in [0,1] along a->b.
[[nodiscard]] bool segmentTriangle(const double3& a, const double3& b, const double3& v0, const double3& v1,
                                   const double3& v2, double& tOut) noexcept;

/// Closest point on triangle to p.
[[nodiscard]] double3 closestPointOnTriangle(const double3& p, const double3& a, const double3& b,
                                             const double3& c) noexcept;

/// Segment / AABB slab test; returns entry/exit parameters within [0,1].
[[nodiscard]] bool segmentAabb(const double3& a, const double3& b, const double3& bmin, const double3& bmax,
                               double& tEnter, double& tExit) noexcept;

/// Closest point on segment [a,b] to p, as parameter t in [0,1].
[[nodiscard]] double closestParamOnSegment(const double3& p, const double3& a, const double3& b) noexcept;

/// Distance between point and segment.
[[nodiscard]] double pointSegmentDistance(const double3& p, const double3& a, const double3& b) noexcept;

/// Unit normal of triangle (fallback +Y for degenerate).
[[nodiscard]] double3 triangleNormal(const double3& a, const double3& b, const double3& c) noexcept;

/// 2D signed area*2 in the plane orthogonal to `up` (positive = counter-clockwise seen from up).
[[nodiscard]] inline double triArea2(const double3& up, const double3& a, const double3& b, const double3& c) noexcept {
    return dot(up, cross(b - a, c - a));
}

} // namespace cyvekyr::geom
