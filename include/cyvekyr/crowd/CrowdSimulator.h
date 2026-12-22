#pragma once

// Deterministic multi-threaded mass-crowd simulator (10k -> 100k+ agents).
//
// updateCrowd(dt) — the hot loop — is allocation free and deterministic:
//   1. spatial hash build (parallel keys + stable counting sort),
//   2. preferred velocity (shared flow fields / targets) + LOD-scheduled avoidance
//      (ORCA 2D tangent plane for Ground & Surface, ORCA 3D for flyers, simplified separation for
//      far agents, nothing for analytical ones) — reads old state, writes new velocities only,
//   3. integration with navigation constraints (NavMesh surface sliding, SVO blocked test),
//   4. LOD reassignment every few frames.
// Every agent's result depends only on the previous frame state and canonical neighbour order:
// stateHash64() is identical for 1 or N threads and for Scalar or any SIMD level.
// prepare() (outside the hot loop) processes flow-field tile requests, re-projects Surface agents and
// leads out those that an obstacle has just covered; it may allocate.

#include "cyvekyr/core/Cpu.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/crowd/AgentLod.h"
#include "cyvekyr/crowd/AgentStorage.h"
#include "cyvekyr/crowd/OrcaAvoidance.h"
#include "cyvekyr/crowd/SpatialGrid.h"
#include "cyvekyr/pathfinding/FlowField.h"

#include <memory>

namespace cyvekyr {

class GroundNavMesh;
class SurfaceNavGraph;
class VolumetricSvo;

struct CrowdConfig {
    cysokl::u32 capacity = 20000;
    cysokl::u32 maxNeighbors = 10;      ///< <= kMaxOrcaNeighbors
    float neighborRadius = 400.0f; ///< cm
    float timeHorizon = 2.0f;
    float arriveRadius = 100.0f;   ///< cm
    SimdLevel simd = SimdLevel::Automatic;
    AgentLodConfig lod{};
    cyskalyr::DVec3 origin{};          ///< LWC origin of the float positions
    cysokl::u32 grain = 256;            ///< parallelFor chunk
};

struct CrowdAgentDesc {
    cyskalyr::DVec3 position{};
    cyskalyr::DVec3 velocity{};
    float radius = 35.0f;    ///< cm
    float maxSpeed = 140.0f; ///< cm/s
    LocomotionDomain domain = LocomotionDomain::Ground;
    FlowFieldId flowField = kNoFlowField;
    cyskalyr::DVec3 target{};           ///< used when flowField == kNoFlowField
    cyskalyr::DVec3 up{0.0, 0.0, 1.0};
};

struct CrowdStats {
    cysokl::u32 active = 0;
    cysokl::u32 lodCount[4] = {0, 0, 0, 0};
    cysokl::u32 reached = 0;
    double lastUpdateMs = 0.0;
    cysokl::u64 frame = 0;
};

class CrowdSimulator {
public:
    explicit CrowdSimulator(const CrowdConfig& config, IJobSystem* jobs = nullptr);
    ~CrowdSimulator();
    CrowdSimulator(const CrowdSimulator&) = delete;
    CrowdSimulator& operator=(const CrowdSimulator&) = delete;

    void setGround(const GroundNavMesh* ground) noexcept;
    void setSurface(const SurfaceNavGraph* surface) noexcept;
    void setVolumetric(const VolumetricSvo* svo) noexcept;
    void setFlowFields(FlowFieldManager* flowFields) noexcept;
    /// Re-allocates per-worker scratch (not in the hot loop).
    void setJobSystem(IJobSystem* jobs);
    void setSimdLevel(SimdLevel level) noexcept;
    [[nodiscard]] SimdLevel simdLevel() const noexcept;

    AgentId addAgent(const CrowdAgentDesc& desc);
    /// Afterwards `id` reaches nobody, even once its index is used again. The other functions ignore such an id.
    bool removeAgent(AgentId id);
    [[nodiscard]] bool exists(AgentId id) const;
    /// The agent at an index of agents(), an invalid id if there is none.
    [[nodiscard]] AgentId agentAt(cysokl::u32 index) const;
    void setAgentTarget(AgentId id, const cyskalyr::DVec3& target);
    void setAgentFlowField(AgentId id, FlowFieldId field);
    void setViewers(const cyskalyr::DVec3* viewers, cysokl::u32 count);

    void prepare();
    void updateCrowd(float dt);

    [[nodiscard]] cysokl::u64 stateHash64() const;
    [[nodiscard]] const AgentStorage& agents() const noexcept;
    /// Zero if the agent does not exist.
    [[nodiscard]] cyskalyr::DVec3 agentPosition(AgentId id) const;
    [[nodiscard]] cyskalyr::DVec3 agentVelocity(AgentId id) const;
    [[nodiscard]] AgentLodLevel agentLod(AgentId id) const;
    [[nodiscard]] const CrowdStats& stats() const noexcept;
    [[nodiscard]] const CrowdConfig& config() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
