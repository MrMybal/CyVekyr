#pragma once

// Gravity fields drive the "up" axis of Ground navigation: uniform (classic levels) or radial
// toward a planet centre (Ground tiles are then laid out on a cube-sphere in the local tangent
// frame of the planet).

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

enum class GravityKind : u8 { Uniform = 0, Radial = 1 };

class IGravityField {
public:
    virtual ~IGravityField() = default;
    [[nodiscard]] virtual GravityKind kind() const noexcept = 0;
    /// Unit "up" direction (opposite of gravity) at `p`.
    [[nodiscard]] virtual double3 up(const WorldPos& p) const noexcept = 0;
    /// Gravity magnitude (m/s^2) at `p`.
    [[nodiscard]] virtual double magnitude(const WorldPos& p) const noexcept = 0;
};

class UniformGravity final : public IGravityField {
public:
    explicit UniformGravity(const double3& upDir = {0.0, 1.0, 0.0}, double g = 9.81);
    [[nodiscard]] GravityKind kind() const noexcept override { return GravityKind::Uniform; }
    [[nodiscard]] double3 up(const WorldPos&) const noexcept override { return up_; }
    [[nodiscard]] double magnitude(const WorldPos&) const noexcept override { return g_; }
    [[nodiscard]] const double3& upDirection() const noexcept { return up_; }

private:
    double3 up_;
    double g_;
};

/// Radial gravity toward `center`; `surfaceRadius` is the reference ground radius used to lay
/// out Ground tiles on the cube-sphere; g follows the inverse-square law outside the radius.
class RadialGravity final : public IGravityField {
public:
    RadialGravity(const WorldPos& center, double surfaceRadius, double surfaceG = 9.81);
    [[nodiscard]] GravityKind kind() const noexcept override { return GravityKind::Radial; }
    [[nodiscard]] double3 up(const WorldPos& p) const noexcept override;
    [[nodiscard]] double magnitude(const WorldPos& p) const noexcept override;
    [[nodiscard]] const WorldPos& center() const noexcept { return center_; }
    [[nodiscard]] double surfaceRadius() const noexcept { return radius_; }

private:
    WorldPos center_;
    double radius_;
    double g_;
};

/// Orthonormal local frame (right, up, forward) with `up` given.
struct TangentFrame {
    double3 right{1.0, 0.0, 0.0};
    double3 up{0.0, 1.0, 0.0};
    double3 forward{0.0, 0.0, 1.0};
};

[[nodiscard]] TangentFrame makeTangentFrame(const double3& up, const double3& forwardHint = {0.0, 0.0, 1.0}) noexcept;

/// Projects `v` onto the plane orthogonal to unit `normal`.
[[nodiscard]] inline double3 projectOnPlane(const double3& v, const double3& normal) noexcept {
    return v - normal * dot(v, normal);
}

} // namespace cyvekyr
