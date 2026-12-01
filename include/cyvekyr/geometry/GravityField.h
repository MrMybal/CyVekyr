#pragma once

// Gravity fields drive the "up" axis of Ground navigation: uniform (classic levels) or radial
// toward a planet centre (Ground tiles are then laid out on a cube-sphere in the local tangent
// frame of the planet).

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

enum class GravityKind : cysokl::u8 { Uniform = 0, Radial = 1 };

class IGravityField {
public:
    virtual ~IGravityField() = default;
    [[nodiscard]] virtual GravityKind kind() const noexcept = 0;
    /// Unit "up" direction (opposite of gravity) at `p`.
    [[nodiscard]] virtual cyskalyr::DVec3 up(const cyskalyr::DVec3& p) const noexcept = 0;
    /// Gravity magnitude (cm/s^2) at `p`.
    [[nodiscard]] virtual double magnitude(const cyskalyr::DVec3& p) const noexcept = 0;
};

class UniformGravity final : public IGravityField {
public:
    explicit UniformGravity(const cyskalyr::DVec3& upDir = {0.0, 0.0, 1.0}, double g = 981.0);
    [[nodiscard]] GravityKind kind() const noexcept override { return GravityKind::Uniform; }
    [[nodiscard]] cyskalyr::DVec3 up(const cyskalyr::DVec3&) const noexcept override { return up_; }
    [[nodiscard]] double magnitude(const cyskalyr::DVec3&) const noexcept override { return g_; }
    [[nodiscard]] const cyskalyr::DVec3& upDirection() const noexcept { return up_; }

private:
    cyskalyr::DVec3 up_;
    double g_;
};

/// Radial gravity toward `center`; `surfaceRadius` is the reference ground radius used to lay
/// out Ground tiles on the cube-sphere; g follows the inverse-square law outside the radius.
class RadialGravity final : public IGravityField {
public:
    RadialGravity(const cyskalyr::DVec3& center, double surfaceRadius, double surfaceG = 981.0);
    [[nodiscard]] GravityKind kind() const noexcept override { return GravityKind::Radial; }
    [[nodiscard]] cyskalyr::DVec3 up(const cyskalyr::DVec3& p) const noexcept override;
    [[nodiscard]] double magnitude(const cyskalyr::DVec3& p) const noexcept override;
    [[nodiscard]] const cyskalyr::DVec3& center() const noexcept { return center_; }
    [[nodiscard]] double surfaceRadius() const noexcept { return radius_; }

private:
    cyskalyr::DVec3 center_;
    double radius_;
    double g_;
};

/// Orthonormal local frame (right, up, forward) with `up` given.
struct TangentFrame {
    cyskalyr::DVec3 right{0.0, 1.0, 0.0};
    cyskalyr::DVec3 up{0.0, 0.0, 1.0};
    cyskalyr::DVec3 forward{1.0, 0.0, 0.0};
};

[[nodiscard]] TangentFrame makeTangentFrame(const cyskalyr::DVec3& up, const cyskalyr::DVec3& forwardHint = {1.0, 0.0, 0.0}) noexcept;

} // namespace cyvekyr
