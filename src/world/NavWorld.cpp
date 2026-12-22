#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/world/NavWorld.h"

#include <chrono>

using cysokl::u32;
using cysokl::u64;
using cyskalyr::DVec3;

namespace cyvekyr {

namespace {
CYI_COUNTER_DEFINE(tilesCut, "CyVekyr.World.tiles_cut", "tiles");
CYI_VALUE_DEFINE(pathTime, "CyVekyr.World.path_ms", "ms", Double);
CYI_VALUE_DEFINE(streamingTime, "CyVekyr.World.streaming_ms", "ms", Double);
}

struct NavWorld::Impl {
    NavWorldDesc desc;
    std::unique_ptr<UniformGravity> defaultGravity;
    DynamicObstacleSet obstacles;
    std::unique_ptr<GroundNavMesh> ground;
    std::unique_ptr<SurfaceNavGraph> surface;
    std::unique_ptr<VolumetricSvo> svo;
    std::unique_ptr<HpaGraph> hpa[kLocomotionDomainCount];
    std::unique_ptr<TileStreamer> streamer;
    std::unique_ptr<AnytimePathfinder> pathfinder;
    FlowFieldManager flows;
    std::unique_ptr<CrowdSimulator> crowd;
    LocalNavGridSystem grids;
    ZoneGraph zones;
    NavWorldFrameStats stats;
    u64 lastRevision[kLocomotionDomainCount] = {0, 0, 0};

    INavDomain* domain(LocomotionDomain d) {
        switch (d) {
        case LocomotionDomain::Ground: return ground.get();
        case LocomotionDomain::Surface: return surface.get();
        case LocomotionDomain::Volumetric3D: return svo.get();
        }
        return nullptr;
    }
};

using Clock = std::chrono::steady_clock;
static double msSince(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

NavWorld::NavWorld(const NavWorldDesc& desc) : impl_(std::make_unique<Impl>()) {
    Impl& s = *impl_;
    s.desc = desc;
    const IGravityField* g = desc.gravity;
    if (!g) {
        s.defaultGravity = std::make_unique<UniformGravity>();
        g = s.defaultGravity.get();
    }
    if (desc.geometry) {
        if (desc.enableGround) s.ground = std::make_unique<GroundNavMesh>(*desc.geometry, *g, desc.ground, &s.obstacles);
        if (desc.enableSurface) s.surface = std::make_unique<SurfaceNavGraph>(*desc.geometry, desc.surface, &s.obstacles);
        if (desc.enableVolumetric) s.svo = std::make_unique<VolumetricSvo>(*desc.geometry, desc.volumetric, &s.obstacles);
    }
    s.streamer = std::make_unique<TileStreamer>(desc.streaming, desc.jobs);
    s.pathfinder = std::make_unique<AnytimePathfinder>(desc.pathfinding);
    s.pathfinder->setStreamer(s.streamer.get());
    for (u32 i = 0; i < kLocomotionDomainCount; ++i) {
        INavDomain* d = s.domain(static_cast<LocomotionDomain>(i));
        if (!d) continue;
        s.hpa[i] = std::make_unique<HpaGraph>(*d);
        s.streamer->addDomain(d);
        s.pathfinder->setDomain(d, s.hpa[i].get());
    }
    if (desc.enableCrowd) {
        s.crowd = std::make_unique<CrowdSimulator>(desc.crowd, desc.jobs);
        s.crowd->setGround(s.ground.get());
        s.crowd->setSurface(s.surface.get());
        s.crowd->setVolumetric(s.svo.get());
        s.crowd->setFlowFields(&s.flows);
        s.flows.reserveRequests(std::max(4096u, desc.crowd.capacity));
    }
}

NavWorld::~NavWorld() = default;

GroundNavMesh* NavWorld::ground() noexcept { return impl_->ground.get(); }
SurfaceNavGraph* NavWorld::surface() noexcept { return impl_->surface.get(); }
VolumetricSvo* NavWorld::volumetric() noexcept { return impl_->svo.get(); }
INavDomain* NavWorld::domain(LocomotionDomain d) noexcept { return impl_->domain(d); }
HpaGraph* NavWorld::hpa(LocomotionDomain d) noexcept { return impl_->hpa[static_cast<u32>(d)].get(); }
DynamicObstacleSet& NavWorld::obstacles() noexcept { return impl_->obstacles; }
TileStreamer& NavWorld::streamer() noexcept { return *impl_->streamer; }
AnytimePathfinder& NavWorld::pathfinder() noexcept { return *impl_->pathfinder; }
FlowFieldManager& NavWorld::flowFields() noexcept { return impl_->flows; }
CrowdSimulator* NavWorld::crowd() noexcept { return impl_->crowd.get(); }
LocalNavGridSystem& NavWorld::localGrids() noexcept { return impl_->grids; }
ZoneGraph& NavWorld::zones() noexcept { return impl_->zones; }
const NavWorldFrameStats& NavWorld::frameStats() const noexcept { return impl_->stats; }

void NavWorld::update(double dt) {
    CYI_SCOPE("CyVekyr.NavWorld.update");

    Impl& s = *impl_;
    auto t = Clock::now();
    {
        CYI_SCOPE("CyVekyr.NavWorld.streaming");
        s.streamer->update(dt);
    }
    s.stats.streamingMs = msSince(t);
    t = Clock::now();
    s.stats.tilesCut = 0;
    for (u32 i = 0; i < kLocomotionDomainCount; ++i) {
        INavDomain* d = s.domain(static_cast<LocomotionDomain>(i));
        if (d) s.stats.tilesCut += d->syncObstacles();
    }
    // Connectivity components: rebuilt only after the domain changed (amortised).
    for (u32 i = 0; i < kLocomotionDomainCount; ++i) {
        INavDomain* d = s.domain(static_cast<LocomotionDomain>(i));
        if (d && d->revision() != s.lastRevision[i]) {
            s.hpa[i]->updateComponents();
            s.lastRevision[i] = d->revision();
        }
    }
    s.grids.step(dt);
    s.stats.obstacleMs = msSince(t);
    t = Clock::now();
    s.pathfinder->step(s.desc.pathBudgetMs);
    s.stats.pathMs = msSince(t);
    t = Clock::now();
    if (s.crowd) {
        s.crowd->prepare();
        s.crowd->updateCrowd(static_cast<float>(dt));
    }
    s.stats.crowdMs = msSince(t);
    s.obstacles.trimDirtyHistory(s.obstacles.revision()); // every consumer has seen the changes of this frame
    CYI_COUNTER_SET(tilesCut, s.stats.tilesCut);
    CYI_VALUE_SET(pathTime, s.stats.pathMs);
    CYI_VALUE_SET(streamingTime, s.stats.streamingMs);
}

PathRequestId NavWorld::requestPath(const PathRequestDesc& desc) {
    CYI_SCOPE("CyVekyr.NavWorld.requestPath");
    return impl_->pathfinder->request(desc);
}

FastEstimateResult NavWorld::quickProbe(const DVec3& from, const DVec3& to, const AgentProfile& profile,
                                        const INavKnowledgeView* view) const {
    CYI_SCOPE("CyVekyr.NavWorld.quickProbe");

    INavDomain* d = impl_->domain(profile.domain);
    if (!d) return {};
    return quickPassabilityProbe(*d, impl_->hpa[static_cast<u32>(profile.domain)].get(), from, to, profile, view);
}

ObservationResult NavWorld::observe(NavMemoryLayer& layer, LocomotionDomain dom, const DVec3& eye, double radius, double time) {
    CYI_SCOPE("CyVekyr.NavWorld.observe");

    INavDomain* d = impl_->domain(dom);
    if (!d) return {};
    return observeArea(layer, *d, eye, radius, time, &impl_->obstacles);
}

FlowFieldId NavWorld::createFlowField(LocomotionDomain dom, const DVec3& goal, const INavKnowledgeView* view) {
    CYI_SCOPE("CyVekyr.NavWorld.createFlowField");

    INavDomain* d = impl_->domain(dom);
    if (!d) return kNoFlowField;
    return impl_->flows.create(*d, goal, view);
}

void NavWorld::debugDraw(IDebugDraw& draw, u32 flags) const {
    for (u32 i = 0; i < kLocomotionDomainCount; ++i) {
        INavDomain* d = impl_->domain(static_cast<LocomotionDomain>(i));
        if (d) d->debugDraw(draw, flags);
    }
    if (flags & DebugDraw_Obstacles) {
        std::vector<ObstacleId> ids;
        impl_->obstacles.ids(ids);
        for (ObstacleId id : ids) {
            draw.box(impl_->obstacles.bounds(id), impl_->obstacles.blocks(id) ? debugColor(230, 40, 40) : debugColor(40, 200, 40));
        }
    }
    if (flags & DebugDraw_Lanes) impl_->zones.debugDraw(draw);
    if ((flags & DebugDraw_Agents) && impl_->crowd) {
        const AgentStorage& a = impl_->crowd->agents();
        for (u32 i = 0; i < a.count; ++i) {
            if (a.active(i)) draw.point(impl_->crowd->agentPosition(AgentId{i}), a.radius[i], debugColor(255, 255, 255));
        }
    }
}

} // namespace cyvekyr
