// ORCA linear programs (ported from the RVO2 / RVO2-3D formulations) and SIMD kernel wrappers.
#include "cyvekyr/crowd/OrcaAvoidance.h"

#include "simd/SimdKernels.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>

using cysokl::u32;
using cyskalyr::Vec2;
using cyskalyr::Vec3;

namespace cyvekyr {

namespace {

constexpr float kEps = 1e-5f;        // dimensionless (products of unit vectors)
constexpr float kEpsSpeedSq = 1e-1f; // a squared speed: 1e-5 m^2/s^2 in cm^2/s^2

inline float det(const Vec2& a, const Vec2& b) { return a.x * b.y - a.y * b.x; }
inline float dot2(const Vec2& a, const Vec2& b) { return a.x * b.x + a.y * b.y; }
inline float absSq(const Vec2& a) { return dot2(a, a); }
inline Vec2 normalize2(const Vec2& a) {
    const float l = cyskalyr::sqrt(absSq(a));
    return l > 0.0f ? Vec2{a.x / l, a.y / l} : Vec2{};
}

bool lp1(const OrcaLine* lines, u32 lineNo, float radius, const Vec2& opt, bool dirOpt, Vec2& result) {
    const float dp = dot2(lines[lineNo].point, lines[lineNo].direction);
    const float disc = dp * dp + radius * radius - absSq(lines[lineNo].point);
    if (disc < 0.0f) return false;
    const float sq = cyskalyr::sqrt(disc);
    float tLeft = -dp - sq, tRight = -dp + sq;
    for (u32 i = 0; i < lineNo; ++i) {
        const float den = det(lines[lineNo].direction, lines[i].direction);
        const float num = det(lines[i].direction, lines[lineNo].point - lines[i].point);
        if (cyskalyr::abs(den) <= kEps) {
            if (num < 0.0f) return false;
            continue;
        }
        const float t = num / den;
        if (den >= 0.0f) tRight = std::min(tRight, t);
        else tLeft = std::max(tLeft, t);
        if (tLeft > tRight) return false;
    }
    if (dirOpt) {
        result = dot2(opt, lines[lineNo].direction) > 0.0f ? lines[lineNo].point + lines[lineNo].direction * tRight
                                                          : lines[lineNo].point + lines[lineNo].direction * tLeft;
    } else {
        const float t = std::clamp(dot2(lines[lineNo].direction, opt - lines[lineNo].point), tLeft, tRight);
        result = lines[lineNo].point + lines[lineNo].direction * t;
    }
    return true;
}

u32 lp2(const OrcaLine* lines, u32 n, float radius, const Vec2& opt, bool dirOpt, Vec2& result) {
    if (dirOpt) result = opt * radius;
    else if (absSq(opt) > radius * radius) result = normalize2(opt) * radius;
    else result = opt;
    for (u32 i = 0; i < n; ++i) {
        if (det(lines[i].direction, lines[i].point - result) > 0.0f) {
            const Vec2 tmp = result;
            if (!lp1(lines, i, radius, opt, dirOpt, result)) {
                result = tmp;
                return i;
            }
        }
    }
    return n;
}

void lp3(const OrcaLine* lines, u32 n, u32 begin, float radius, Vec2& result, OrcaLine* proj) {
    float dist = 0.0f;
    for (u32 i = begin; i < n; ++i) {
        if (det(lines[i].direction, lines[i].point - result) <= dist) continue;
        u32 np = 0;
        for (u32 j = 0; j < i; ++j) {
            OrcaLine line;
            const float d = det(lines[i].direction, lines[j].direction);
            if (cyskalyr::abs(d) <= kEps) {
                if (dot2(lines[i].direction, lines[j].direction) > 0.0f) continue;
                line.point = (lines[i].point + lines[j].point) * 0.5f;
            } else {
                line.point = lines[i].point + lines[i].direction * (det(lines[j].direction, lines[i].point - lines[j].point) / d);
            }
            line.direction = normalize2(lines[j].direction - lines[i].direction);
            proj[np++] = line;
        }
        const Vec2 tmp = result;
        if (lp2(proj, np, radius, Vec2{-lines[i].direction.y, lines[i].direction.x}, true, result) < np) result = tmp;
        dist = det(lines[i].direction, lines[i].point - result);
    }
}

// ---- 3D ----
struct Line3 {
    Vec3 point, direction;
};

bool lp1_3(const OrcaPlane* planes, u32 planeNo, const Line3& line, float radius, const Vec3& opt, bool dirOpt, Vec3& result) {
    const float dp = dot(line.point, line.direction);
    const float disc = dp * dp + radius * radius - lengthSquared(line.point);
    if (disc < 0.0f) return false;
    const float sq = cyskalyr::sqrt(disc);
    float tLeft = -dp - sq, tRight = -dp + sq;
    for (u32 i = 0; i < planeNo; ++i) {
        const float num = dot(planes[i].point - line.point, planes[i].normal);
        const float den = dot(line.direction, planes[i].normal);
        if (den * den <= kEps) {
            if (num > 0.0f) return false;
            continue;
        }
        const float t = num / den;
        if (den >= 0.0f) tLeft = std::max(tLeft, t);
        else tRight = std::min(tRight, t);
        if (tLeft > tRight) return false;
    }
    if (dirOpt) {
        result = dot(opt, line.direction) > 0.0f ? line.point + line.direction * tRight : line.point + line.direction * tLeft;
    } else {
        const float t = std::clamp(dot(line.direction, opt - line.point), tLeft, tRight);
        result = line.point + line.direction * t;
    }
    return true;
}

bool lp2_3(const OrcaPlane* planes, u32 planeNo, float radius, const Vec3& opt, bool dirOpt, Vec3& result) {
    const float pd = dot(planes[planeNo].point, planes[planeNo].normal);
    const float pdSq = pd * pd, rSq = radius * radius;
    if (pdSq > rSq) return false;
    const float prSq = rSq - pdSq;
    const Vec3 pc = planes[planeNo].normal * pd;
    if (dirOpt) {
        const Vec3 po = opt - planes[planeNo].normal * dot(opt, planes[planeNo].normal);
        const float l2 = lengthSquared(po);
        result = l2 <= kEps ? pc : pc + po * cyskalyr::sqrt(prSq / l2);
    } else {
        const Vec3 po = opt + planes[planeNo].normal * dot(planes[planeNo].point - opt, planes[planeNo].normal);
        if (lengthSquared(po) > rSq) {
            const Vec3 pr = po - pc;
            const float l2 = lengthSquared(pr);
            result = l2 <= kEpsSpeedSq ? pc : pc + pr * cyskalyr::sqrt(prSq / l2);
        } else {
            result = po;
        }
    }
    for (u32 i = 0; i < planeNo; ++i) {
        if (dot(planes[i].normal, planes[i].point - result) > 0.0f) {
            const Vec3 cp = cross(planes[i].normal, planes[planeNo].normal);
            if (lengthSquared(cp) <= kEps) return false;
            Line3 line;
            line.direction = normalizeOr(cp, Vec3{}, 1e-12f);
            const Vec3 ln = cross(line.direction, planes[planeNo].normal);
            const float denom = dot(ln, planes[i].normal);
            if (cyskalyr::abs(denom) <= kEps) return false;
            line.point = planes[planeNo].point + ln * (dot(planes[i].point - planes[planeNo].point, planes[i].normal) / denom);
            if (!lp1_3(planes, i, line, radius, opt, dirOpt, result)) return false;
        }
    }
    return true;
}

u32 lp3_3(const OrcaPlane* planes, u32 n, float radius, const Vec3& opt, bool dirOpt, Vec3& result) {
    if (dirOpt) result = opt * radius;
    else if (lengthSquared(opt) > radius * radius) result = normalizeOr(opt, Vec3{}, 1e-12f) * radius;
    else result = opt;
    for (u32 i = 0; i < n; ++i) {
        if (dot(planes[i].normal, planes[i].point - result) > 0.0f) {
            const Vec3 tmp = result;
            if (!lp2_3(planes, i, radius, opt, dirOpt, result)) {
                result = tmp;
                return i;
            }
        }
    }
    return n;
}

void lp4_3(const OrcaPlane* planes, u32 n, u32 begin, float radius, Vec3& result, OrcaPlane* proj) {
    float dist = 0.0f;
    for (u32 i = begin; i < n; ++i) {
        if (dot(planes[i].normal, planes[i].point - result) <= dist) continue;
        u32 np = 0;
        for (u32 j = 0; j < i; ++j) {
            OrcaPlane pl;
            const Vec3 cp = cross(planes[j].normal, planes[i].normal);
            if (lengthSquared(cp) <= kEps) {
                if (dot(planes[i].normal, planes[j].normal) > 0.0f) continue;
                pl.point = (planes[i].point + planes[j].point) * 0.5f;
            } else {
                const Vec3 ln = cross(cp, planes[i].normal);
                const float denom = dot(ln, planes[j].normal);
                if (cyskalyr::abs(denom) <= kEps) continue;
                pl.point = planes[i].point + ln * (dot(planes[j].point - planes[i].point, planes[j].normal) / denom);
            }
            pl.normal = normalizeOr(planes[j].normal - planes[i].normal, Vec3{}, 1e-12f);
            proj[np++] = pl;
        }
        const Vec3 tmp = result;
        if (lp3_3(proj, np, radius, planes[i].normal, true, result) < np) result = tmp;
        dist = dot(planes[i].normal, planes[i].point - result);
    }
}

} // namespace

Vec2 solveOrca2D(const OrcaLine* lines, u32 count, float maxSpeed, const Vec2& pref, OrcaLine* scratch) {
    Vec2 result;
    const u32 fail = lp2(lines, count, maxSpeed, pref, false, result);
    if (fail < count) lp3(lines, count, fail, maxSpeed, result, scratch);
    return result;
}

Vec3 solveOrca3D(const OrcaPlane* planes, u32 count, float maxSpeed, const Vec3& pref, OrcaPlane* scratch) {
    Vec3 result;
    const u32 fail = lp3_3(planes, count, maxSpeed, pref, false, result);
    if (fail < count) lp4_3(planes, count, fail, maxSpeed, result, scratch);
    return result;
}

void buildOrcaLines(SimdLevel level, const OrcaNeighborBatch& b, const Vec2& vel, float timeHorizon, float timeStep,
                    OrcaLine* out) {
    if (b.count == 0) return;
    const simd::KernelTable& k = simd::kernelTable(level);
    const simd::OrcaLineInputs in{b.relPosX, b.relPosY, b.relVelX, b.relVelY, b.combinedRadius, vel.x, vel.y,
                                  1.0f / timeHorizon, 1.0f / timeStep};
    const simd::OrcaLineOutputs o{b.outA[0], b.outA[1], b.outA[2], b.outA[3]};
    k.orcaLines2D(in, o, simd::padCount(b.count));
    for (u32 i = 0; i < b.count; ++i) out[i] = {{b.outA[0][i], b.outA[1][i]}, {b.outA[2][i], b.outA[3][i]}};
}

void buildOrcaPlanes(SimdLevel level, const OrcaNeighborBatch& b, const Vec3& vel, float timeHorizon, float timeStep,
                     OrcaPlane* out) {
    if (b.count == 0) return;
    const simd::KernelTable& k = simd::kernelTable(level);
    const simd::OrcaPlaneInputs in{b.relPosX, b.relPosY, b.relPosZ, b.relVelX, b.relVelY, b.relVelZ, b.combinedRadius,
                                   vel.x,     vel.y,     vel.z,     1.0f / timeHorizon, 1.0f / timeStep};
    const simd::OrcaPlaneOutputs o{b.outA[0], b.outA[1], b.outA[2], b.outA[3], b.outA[4], b.outA[5]};
    k.orcaPlanes3D(in, o, simd::padCount(b.count));
    for (u32 i = 0; i < b.count; ++i) {
        out[i] = {{b.outA[0][i], b.outA[1][i], b.outA[2][i]}, {b.outA[3][i], b.outA[4][i], b.outA[5][i]}};
    }
}

} // namespace cyvekyr
