#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/bridge/CyprismeBridge.h"

#include "cyprisme/runtime/Reader.h"

#include <string>

using cysokl::u32;
using cyskalyr::DVec3;

namespace cyvekyr::bridge {

CyprismeGeometryProvider::CyprismeGeometryProvider(const CyprismeBridgeOptions& options) : options_(options) {
    mesh_.setBoundsPadding(options.boundsPadding);
}

Status CyprismeGeometryProvider::addInstance(const cyprisme::CyprismeAsset& asset, const cyskalyr::DMat4& worldTransform,
                                             u32 navFlags) {
    CYI_SCOPE("CyVekyr.CyprismeGeometryProvider.addInstance");

    cyprisme::CollisionExtractOptions opt = options_.extract;
    opt.computeWorldPositions = true;
    opt.worldTransform = worldTransform;
    auto extracted = cyprisme::extractCollisionSource(asset, opt);
    if (!extracted.isOk()) return Status::Error(StatusCode::InvalidArgument, "Cyprisme extractCollisionSource failed");
    const cyprisme::ExtractedGeometry& geo = extracted.value();
    if (geo.worldPositions.size() != geo.positions.size()) {
        return Status::Error(StatusCode::InternalError, "Cyprisme did not provide world positions");
    }
    const std::size_t triCount = geo.indices.size() / 3u;
    for (std::size_t t = 0; t < triCount; ++t) {
        ++stats_.trianglesIn;
        const cyprisme::SurfaceFlags sf =
            t < geo.triangleFlags.size() ? geo.triangleFlags[t] : cyprisme::SurfaceFlags::DefaultOpaque;
        if (options_.excludeRenderOnly && cyprisme::hasFlag(sf, cyprisme::SurfaceFlags::RenderOnly)) continue;
        if (options_.requireBlocksCollision && !cyprisme::hasFlag(sf, cyprisme::SurfaceFlags::BlocksCollision)) continue;
        DVec3 v[3];
        bool ok = true;
        for (int k = 0; k < 3; ++k) {
            const u32 idx = geo.indices[t * 3u + static_cast<std::size_t>(k)];
            if (idx >= geo.worldPositions.size()) {
                ok = false;
                break;
            }
            v[k] = geo.worldPositions[idx]; // same frame and unit: no conversion
        }
        if (!ok) continue;
        mesh_.addTriangle(v[0], v[1], v[2], navFlags);
        ++stats_.trianglesKept;
    }
    ++stats_.instances;
    return Status::Ok();
}

Status CyprismeGeometryProvider::addFile(std::string_view path, const cyskalyr::DMat4& worldTransform, u32 navFlags) {
    CYI_SCOPE("CyVekyr.CyprismeGeometryProvider.addFile");

    auto asset = cyprisme::readCyprismeFromFile(path);
    if (!asset.isOk()) return Status::Error(StatusCode::NotFound, "cannot read .cyprisme file");
    return addInstance(asset.value(), worldTransform, navFlags);
}

void CyprismeGeometryProvider::build() {
    CYI_SCOPE("CyVekyr.CyprismeGeometryProvider.build");
    mesh_.build();
}

} // namespace cyvekyr::bridge
