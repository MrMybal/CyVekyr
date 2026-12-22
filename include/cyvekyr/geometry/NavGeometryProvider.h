#pragma once

// INavGeometryProvider: the only door through which CyVekyr sees world geometry. Domains ask for
// triangles inside LWC AABBs (thread-safe, called from background tile builders).
// TriangleMeshProvider is the built-in in-memory implementation (BVH accelerated) used by tests,
// examples and simple integrations; CyVekyr::CyprismeBridge feeds .cyprisme assets.

#include "cyvekyr/core/Types.h"

#include <vector>

namespace cyvekyr {

enum NavTriangleFlags : cysokl::u32 {
    NavTri_None = 0u,
    NavTri_NotWalkable = 1u << 0, ///< Never a Ground floor (still blocks).
    NavTri_NoSurface = 1u << 1,   ///< Excluded from the Surface graph (still blocks).
    NavTri_NoBlockVolume = 1u << 2, ///< Ignored by the SVO (e.g. water surface).
};

struct NavTriangle {
    cyskalyr::DVec3 v[3]{};
    cysokl::u32 flags = NavTri_None;
};

class INavGeometryProvider {
public:
    virtual ~INavGeometryProvider() = default;
    /// Bounds of navigable space (also bounds the optimistic "unknown" macro graph).
    [[nodiscard]] virtual cyskalyr::DAabb worldBounds() const = 0;
    /// Appends every triangle overlapping `region` (thread-safe, read-only).
    virtual void collectTriangles(const cyskalyr::DAabb& region, std::vector<NavTriangle>& out) const = 0;
    /// Fast presence test (default: collectTriangles not empty).
    [[nodiscard]] virtual bool hasGeometry(const cyskalyr::DAabb& region) const;
    /// Bumped when geometry changes: TileStreamer::update() then builds the affected tiles again. The geometry must
    /// not change while tiles are being built: call TileStreamer::waitForBuilds() first.
    [[nodiscard]] virtual cysokl::u64 revision() const { return 0; }
    /// Appends regions that hold every triangle added, removed or moved after `sinceRevision`, where they were and
    /// where they are. False when it cannot tell: every tile is built again. Thread-safe, read-only.
    [[nodiscard]] virtual bool changedRegionsSince(cysokl::u64 sinceRevision, std::vector<cyskalyr::DAabb>& out) const {
        (void)sinceRevision;
        (void)out;
        return false;
    }
};

/// In-memory triangle soup with a median-split BVH.
class TriangleMeshProvider final : public INavGeometryProvider {
public:
    TriangleMeshProvider() = default;

    void addTriangle(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const cyskalyr::DVec3& c, cysokl::u32 flags = NavTri_None);
    /// Planar quad a-b-c-d subdivided into a grid; its front is the side cross(b - a, c - a) points to
    /// (vertices clockwise seen from the front, Cyngine convention).
    void addQuad(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const cyskalyr::DVec3& c, const cyskalyr::DVec3& d, cysokl::u32 subdivU = 1,
                 cysokl::u32 subdivV = 1, cysokl::u32 flags = NavTri_None);
    /// Oriented box, each face subdivided `subdiv` x `subdiv`; outward normals unless `inward`.
    void addBox(const cyskalyr::DVec3& center, const cyskalyr::DVec3& halfExtents, const cyskalyr::DQuat& rotation = {}, cysokl::u32 subdiv = 1,
                bool inward = false, cysokl::u32 flags = NavTri_None);
    /// Icosphere (subdivisions 0..5).
    void addIcosphere(const cyskalyr::DVec3& center, double radius, cysokl::u32 subdivisions = 2, bool inward = false,
                      cysokl::u32 flags = NavTri_None);
    /// Indexed mesh with transform (p' = translation + rotation * (scale * p)).
    void addMesh(const cyskalyr::DVec3* vertices, std::size_t vertexCount, const cysokl::u32* indices, std::size_t indexCount,
                 const cyskalyr::DQuat& rotation = {}, const cyskalyr::DVec3& translation = {}, double scale = 1.0,
                 cysokl::u32 flags = NavTri_None);

    /// Overrides the automatic bounds (union of triangles inflated by `boundsPadding`).
    void setWorldBounds(const cyskalyr::DAabb& bounds);
    void setBoundsPadding(double padding) { padding_ = padding; }

    /// Builds the BVH. Must be called after the last add*() and before queries. May be called again after more
    /// add*(): the domains build again the tiles around what was added.
    void build();

    [[nodiscard]] cyskalyr::DAabb worldBounds() const override;
    void collectTriangles(const cyskalyr::DAabb& region, std::vector<NavTriangle>& out) const override;
    [[nodiscard]] bool hasGeometry(const cyskalyr::DAabb& region) const override;
    [[nodiscard]] cysokl::u64 revision() const override { return revision_; }
    [[nodiscard]] bool changedRegionsSince(cysokl::u64 sinceRevision, std::vector<cyskalyr::DAabb>& out) const override;

    [[nodiscard]] std::size_t triangleCount() const noexcept { return triangles_.size(); }
    [[nodiscard]] const std::vector<NavTriangle>& triangles() const noexcept { return triangles_; }

private:
    struct BvhNode {
        cyskalyr::DAabb bounds;
        cysokl::u32 first = 0; ///< First child (internal) or first triangle index (leaf).
        cysokl::u32 count = 0; ///< 0 => internal node with children first, first+1.
    };
    cysokl::u32 buildNode(cysokl::u32 begin, cysokl::u32 end, std::vector<cyskalyr::DAabb>& triBounds, std::vector<cyskalyr::DVec3>& centroids);

    std::vector<NavTriangle> triangles_;
    std::vector<cysokl::u32> order_;
    std::vector<BvhNode> nodes_;
    cyskalyr::DAabb bounds_{};
    cyskalyr::DAabb explicitBounds_{};
    bool hasExplicitBounds_ = false;
    double padding_ = 400.0; ///< cm
    struct Added {
        cysokl::u64 revision;
        cyskalyr::DAabb region;
    };
    static constexpr std::size_t kMaxAdded = 4096;
    std::vector<Added> added_;     ///< latest additions, oldest first
    cysokl::u64 addedStart_ = 0;   ///< added_ is complete after this revision
    std::size_t builtTriangles_ = 0;
    cysokl::u64 revision_ = 0;
    bool built_ = false;
};

} // namespace cyvekyr
