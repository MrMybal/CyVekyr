#pragma once

// INavGeometryProvider: the only door through which CyVekyr sees world geometry. Domains ask for
// triangles inside LWC AABBs (thread-safe, called from background tile builders).
// TriangleMeshProvider is the built-in in-memory implementation (BVH accelerated) used by tests,
// examples and simple integrations; CyVekyr::CyprismeBridge feeds .cyprisme assets.

#include "cyvekyr/core/Types.h"

#include <vector>

namespace cyvekyr {

enum NavTriangleFlags : u32 {
    NavTri_None = 0u,
    NavTri_NotWalkable = 1u << 0, ///< Never a Ground floor (still blocks).
    NavTri_NoSurface = 1u << 1,   ///< Excluded from the Surface graph (still blocks).
    NavTri_NoBlockVolume = 1u << 2, ///< Ignored by the SVO (e.g. water surface).
};

struct NavTriangle {
    WorldPos v[3]{};
    u32 flags = NavTri_None;
};

class INavGeometryProvider {
public:
    virtual ~INavGeometryProvider() = default;
    /// Bounds of navigable space (also bounds the optimistic "unknown" macro graph).
    [[nodiscard]] virtual Aabb3d worldBounds() const = 0;
    /// Appends every triangle overlapping `region` (thread-safe, read-only).
    virtual void collectTriangles(const Aabb3d& region, std::vector<NavTriangle>& out) const = 0;
    /// Fast presence test (default: collectTriangles not empty).
    [[nodiscard]] virtual bool hasGeometry(const Aabb3d& region) const;
    /// Bumped when geometry changes (domains rebuild affected tiles).
    [[nodiscard]] virtual u64 revision() const { return 0; }
};

/// In-memory triangle soup with a median-split BVH.
class TriangleMeshProvider final : public INavGeometryProvider {
public:
    TriangleMeshProvider() = default;

    void addTriangle(const WorldPos& a, const WorldPos& b, const WorldPos& c, u32 flags = NavTri_None);
    /// Planar quad a-b-c-d (counter-clockwise seen from the front) subdivided into a grid.
    void addQuad(const WorldPos& a, const WorldPos& b, const WorldPos& c, const WorldPos& d, u32 subdivU = 1,
                 u32 subdivV = 1, u32 flags = NavTri_None);
    /// Oriented box, each face subdivided `subdiv` x `subdiv`; outward normals unless `inward`.
    void addBox(const WorldPos& center, const double3& halfExtents, const Quatd& rotation = {}, u32 subdiv = 1,
                bool inward = false, u32 flags = NavTri_None);
    /// Icosphere (subdivisions 0..5).
    void addIcosphere(const WorldPos& center, double radius, u32 subdivisions = 2, bool inward = false,
                      u32 flags = NavTri_None);
    /// Indexed mesh with transform (p' = translation + rotation * (scale * p)).
    void addMesh(const double3* vertices, std::size_t vertexCount, const u32* indices, std::size_t indexCount,
                 const Quatd& rotation = {}, const WorldPos& translation = {}, double scale = 1.0,
                 u32 flags = NavTri_None);

    /// Overrides the automatic bounds (union of triangles inflated by `boundsPadding`).
    void setWorldBounds(const Aabb3d& bounds);
    void setBoundsPadding(double padding) { padding_ = padding; }

    /// Builds the BVH. Must be called after the last add*() and before queries.
    void build();

    [[nodiscard]] Aabb3d worldBounds() const override;
    void collectTriangles(const Aabb3d& region, std::vector<NavTriangle>& out) const override;
    [[nodiscard]] bool hasGeometry(const Aabb3d& region) const override;
    [[nodiscard]] u64 revision() const override { return revision_; }

    [[nodiscard]] std::size_t triangleCount() const noexcept { return triangles_.size(); }
    [[nodiscard]] const std::vector<NavTriangle>& triangles() const noexcept { return triangles_; }

private:
    struct BvhNode {
        Aabb3d bounds;
        u32 first = 0; ///< First child (internal) or first triangle index (leaf).
        u32 count = 0; ///< 0 => internal node with children first, first+1.
    };
    u32 buildNode(u32 begin, u32 end, std::vector<Aabb3d>& triBounds, std::vector<double3>& centroids);

    std::vector<NavTriangle> triangles_;
    std::vector<u32> order_;
    std::vector<BvhNode> nodes_;
    Aabb3d bounds_{};
    Aabb3d explicitBounds_{};
    bool hasExplicitBounds_ = false;
    double padding_ = 4.0;
    u64 revision_ = 0;
    bool built_ = false;
};

} // namespace cyvekyr
