#pragma once

// Optional target CyVekyr::CyprismeBridge (CYVEKYR_ENABLE_CYPRISME=ON).
// Implements INavGeometryProvider on top of Cyprisme::extractCollisionSource: Ground tiles,
// Surface graphs and SVOs are built straight from cooked .cyprisme assets placed in the world
// with double-precision (LWC) transforms. Cyprisme and CyVekyr share Cyngine's frame, unit (cm)
// and front faces: positions are copied as they are, nothing is converted. CyVekyr::Core never
// depends on this header.

#include "cyvekyr/core/Status.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include "cyprisme/runtime/Asset.h"
#include "cyprisme/runtime/GeometryExtract.h"

#include <cyskalyr/linear/Mat4.h>

#include <string_view>

namespace cyvekyr::bridge {

struct CyprismeBridgeOptions {
    cyprisme::CollisionExtractOptions extract{}; ///< source mode (LOD0 / DAG / collision proxy)...
    bool excludeRenderOnly = true;               ///< skip SurfaceFlags::RenderOnly triangles
    bool requireBlocksCollision = true;          ///< keep only SurfaceFlags::BlocksCollision triangles
    double boundsPadding = 400.0; ///< cm
};

struct CyprismeBridgeStats {
    cysokl::u32 instances = 0;
    cysokl::u64 trianglesIn = 0;
    cysokl::u64 trianglesKept = 0;
};

class CyprismeGeometryProvider final : public INavGeometryProvider {
public:
    explicit CyprismeGeometryProvider(const CyprismeBridgeOptions& options = {});

    /// Adds one placed asset. `navFlags` (NavTriangleFlags) are applied to all its triangles.
    Status addInstance(const cyprisme::CyprismeAsset& asset, const cyskalyr::DMat4& worldTransform, cysokl::u32 navFlags = 0);
    /// Reads a .cyprisme file and adds it.
    Status addFile(std::string_view path, const cyskalyr::DMat4& worldTransform, cysokl::u32 navFlags = 0);
    /// Must be called after the last add*() (builds the BVH). May be called again after more add*(), see
    /// TriangleMeshProvider::build().
    void build();

    [[nodiscard]] cyskalyr::DAabb worldBounds() const override { return mesh_.worldBounds(); }
    void collectTriangles(const cyskalyr::DAabb& region, std::vector<NavTriangle>& out) const override {
        mesh_.collectTriangles(region, out);
    }
    [[nodiscard]] bool hasGeometry(const cyskalyr::DAabb& region) const override { return mesh_.hasGeometry(region); }
    [[nodiscard]] cysokl::u64 revision() const override { return mesh_.revision(); }
    [[nodiscard]] bool changedRegionsSince(cysokl::u64 sinceRevision, std::vector<cyskalyr::DAabb>& out) const override {
        return mesh_.changedRegionsSince(sinceRevision, out);
    }

    [[nodiscard]] const CyprismeBridgeStats& stats() const noexcept { return stats_; }
    [[nodiscard]] std::size_t triangleCount() const noexcept { return mesh_.triangleCount(); }

private:
    CyprismeBridgeOptions options_;
    TriangleMeshProvider mesh_;
    CyprismeBridgeStats stats_;
};

} // namespace cyvekyr::bridge
