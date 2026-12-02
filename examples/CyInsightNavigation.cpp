// The application owns the session. CyVekyr only emits scopes, metrics and events.
#include <cyvekyr/CyVekyr.h>
#include <CyInsightLib/Macros.hpp>

#include <cstdio>
#include <filesystem>
#include <string>
#if CYINSIGHTLIB_ENABLED
#include <CyInsightLib/CyInsight.hpp>
#if defined(CYVEKYR_TRACE_VERIFY)
#include <CyInsightLib/Trace.hpp>
#include <map>
#include <set>
#endif
#endif

#if defined(CYVEKYR_TRACE_VERIFY)
static_assert(CYINSIGHTLIB_ENABLED == CYVEKYR_EXPECT_TRACE, "Unexpected instrumentation mode");
#endif

#if CYINSIGHTLIB_ENABLED && defined(CYVEKYR_TRACE_VERIFY)
namespace {
struct CaptureVisitor final : cyi::TraceVisitor {
    std::map<std::uint64_t, std::string> sites;
    std::set<std::string> scopes;
    std::set<std::uint32_t> producers;
    unsigned frames = 0;
    bool activeCounter = false;
    void Site(const cyi::SiteInfo& site) override { sites[site.id] = site.name; }
    void Event(const cyi::TraceEvent& event) override {
        if (event.kind == cyi::Kind::Scope) {
            scopes.insert(sites[event.site]);
            producers.insert(event.thread);
        }
        if (event.kind == cyi::Kind::FrameEnd) ++frames;
        if (event.kind == cyi::Kind::CounterSet && sites[event.site] == "CyVekyr.Crowd.active" &&
            event.value.AsSigned() == 64) activeCounter = true;
    }
};
}
#endif

int main(int argc, char** argv) {
    const std::string capture = argc > 1 ? argv[1] : "CyVekyr.cytrace";
#if CYINSIGHTLIB_ENABLED
    cyi::Session session;
    cyi::Config config;
    config.file = capture;
    config.max_threads = 8;
    config.events_per_thread = 16384;
    config.background_thread = false;
    std::string error;
    const bool tracing = session.Start(config, error);
    if (!tracing) std::fprintf(stderr, "CyInsightLib: %s\n", error.c_str());
#elif defined(CYVEKYR_TRACE_VERIFY)
    int evaluated = 0;
    CYI_COUNTER_SET(unusedMetric, ++evaluated);
    CYI_EVENT((++evaluated, "disabled"));
    if (evaluated != 0) return 2;
    const bool existedBefore = std::filesystem::exists(capture);
    const auto previousTime = existedBefore ? std::filesystem::last_write_time(capture) : std::filesystem::file_time_type{};
    const auto previousSize = existedBefore ? std::filesystem::file_size(capture) : 0;
#endif
    CYI_THREAD_NAME("CyVekyr.Example");
    std::uint64_t digest = 0;
    bool found = false;
    {
        cyvekyr::TriangleMeshProvider geometry;
        geometry.addQuad({0, 0, 0}, {6400, 0, 0}, {6400, 6400, 0}, {0, 6400, 0}, 4, 4);
        geometry.build();
        cyvekyr::WorkStealingJobSystem jobs(2);
        cyvekyr::NavWorldDesc desc;
        desc.geometry = &geometry;
        desc.jobs = &jobs;
        desc.streaming.deterministic = true;
        desc.enableCrowd = true;
        desc.crowd.capacity = 64;
        desc.crowd.grain = 8;
        cyvekyr::NavWorld world(desc);
        cyvekyr::NavInvokerDesc invoker;
        invoker.position = {3200, 3200, 0};
        invoker.radius = 5000;
        world.streamer().addInvoker(invoker);
        world.streamer().flush();
        world.update(0.0);
        const cyskalyr::DVec3 goal{5400, 5400, 0};
        const auto field = world.createFlowField(cyvekyr::LocomotionDomain::Ground, goal);
        for (unsigned i = 0; i < 64; ++i) {
            cyvekyr::CrowdAgentDesc agent;
            agent.position = {500.0 + (i % 8) * 100.0, 500.0 + (i / 8) * 100.0, 0};
            agent.target = goal;
            agent.flowField = field;
            if (!world.crowd()->addAgent(agent).valid()) return 3;
        }
        const cyskalyr::DVec3 viewer{1000, 1000, 0};
        world.crowd()->setViewers(&viewer, 1);
        cyvekyr::PathRequestDesc request;
        request.start = {1000, 1000, 0};
        request.goal = goal;
        request.profile.refineWindowTiles = 4;
        const auto id = world.requestPath(request);
        for (std::uint64_t frame = 0; frame < 16; ++frame) {
            CYI_FRAME_BEGIN(frame);
            world.update(1.0 / 60.0);
            CYI_FRAME_END();
#if CYINSIGHTLIB_ENABLED
            if (tracing) session.Pump(); // control work, outside the measured frame
#endif
        }
        const auto* path = world.pathfinder().get(id);
        found = path && path->stage == cyvekyr::PathStage::Complete;
        digest = world.crowd()->stateHash64();
    } // World and all producer workers are destroyed before Session::Stop.
    CYI_LOG(Info, "CyVekyr.Example", "Navigation sample completed");
    std::printf("CyVekyr: path=%d crowd_hash=%016llx\n", found, static_cast<unsigned long long>(digest));
#if CYINSIGHTLIB_ENABLED
    if (tracing) {
        session.Pump();
        const auto live = session.Read();
        std::printf("Trace: %llu events, %llu dropped, %s\n", static_cast<unsigned long long>(live.events),
                    static_cast<unsigned long long>(live.dropped), capture.c_str());
    }
    session.Stop();
#if defined(CYVEKYR_TRACE_VERIFY)
    if (!tracing) return 4;
    CaptureVisitor visitor;
    cyi::TraceSummary summary;
    if (!cyi::ReadTrace(capture, visitor, summary, error, false)) {
        std::fprintf(stderr, "Cannot read capture: %s\n", error.c_str());
        return 5;
    }
    for (const char* scope : {"CyVekyr.NavWorld.update", "CyVekyr.GroundNavMesh.buildTile",
                              "CyVekyr.CrowdSimulator.updateCrowd", "CyVekyr.AnytimePathfinder.step",
                              "CyVekyr.Jobs.worker"}) {
        if (!visitor.scopes.count(scope)) {
            std::fprintf(stderr, "Missing scope: %s\n", scope);
            return 6;
        }
    }
    if (!summary.complete || summary.dropped != 0 || summary.oversized != 0 ||
        visitor.frames != 16 || visitor.producers.size() < 2 || !visitor.activeCounter) return 7;
#endif
#elif defined(CYVEKYR_TRACE_VERIFY)
    if (std::filesystem::exists(capture) != existedBefore) return 8;
    if (existedBefore && (std::filesystem::last_write_time(capture) != previousTime ||
                          std::filesystem::file_size(capture) != previousSize)) return 8;
#endif
    return found ? 0 : 1;
}
