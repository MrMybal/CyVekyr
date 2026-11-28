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
// prepare() (outside the hot loop) processes flow-field tile requests and re-projects Surface
// agents; it may allocate.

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
    u32 capacity = 20000;
    u32 maxNeighbors = 10;      ///< <= kMaxOrcaNeighbors
    float neighborRadius = 4.0f;
    float timeHorizon = 2.0f;
    float arriveRadius = 1.0f;
    SimdLevel simd = SimdLevel::Automatic;
    AgentLodConfig lod{};
    WorldPos origin{};          ///< LWC origin of the float positions
    u32 grain = 256;            ///< parallelFor chunk
};

struct CrowdAgentDesc {
    WorldPos position{};
    double3 velocity{};
    float radius = 0.35f;
    float maxSpeed = 1.4f;
    LocomotionDomain domain = LocomotionDomain::Ground;
    FlowFieldId flowField = kNoFlowField;
    WorldPos target{};           ///< used when flowField == kNoFlowField
    double3 up{0.0, 1.0, 0.0};
};

struct CrowdStats {
    u32 active = 0;
    u32 lodCount[4] = {0, 0, 0, 0};
    u32 reached = 0;
    double lastUpdateMs = 0.0;
    u64 frame = 0;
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
    bool removeAgent(AgentId id);
    void setAgentTarget(AgentId id, const WorldPos& target);
    void setAgentFlowField(AgentId id, FlowFieldId field);
    void setViewers(const WorldPos* viewers, u32 count);

    void prepare();
    void updateCrowd(float dt);

    [[nodiscard]] u64 stateHash64() const;
    [[nodiscard]] const AgentStorage& agents() const noexcept;
    [[nodiscard]] WorldPos agentPosition(AgentId id) const;
    [[nodiscard]] double3 agentVelocity(AgentId id) const;
    [[nodiscard]] AgentLodLevel agentLod(AgentId id) const;
    [[nodiscard]] const CrowdStats& stats() const noexcept;
    [[nodiscard]] const CrowdConfig& config() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
