#pragma once

// KnowledgeView: how much of the world an agent (or a single request) is allowed to use.
//
//  Omniscient          : 100% of geometry and real-time obstacle states.
//  KnownMap_DynamicFog : static terrain known everywhere; dynamic obstacles (locked doors,
//                        rockfalls, barricades) only once perceived.
//  PartialMemory       : only the cells / obstacles present in its memory layers.
//  NaiveExplorer       : brand-new agent, no prior memory; optimistic freespace assumption
//                        weighted by unknownAreaCostMultiplier (0.8 curious, 1 neutral, 3 cautious).
//
// LayeredKnowledgeView stacks up to 4 NavMemoryLayers WITHOUT copying, e.g.
//   [0] personal -> [1] squad -> [2] faction -> [3] base map.
// Cell knowledge is the union of the layers; for an obstacle the freshest observation wins
// (ties: the lower layer, i.e. the most personal one).

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/memory/NavMemory.h"

#include <array>

namespace cyvekyr {

enum class KnowledgeMode : cysokl::u8 { Omniscient = 0, KnownMap_DynamicFog = 1, PartialMemory = 2, NaiveExplorer = 3 };

[[nodiscard]] constexpr const char* toString(KnowledgeMode m) {
    switch (m) {
    case KnowledgeMode::Omniscient: return "Omniscient";
    case KnowledgeMode::KnownMap_DynamicFog: return "KnownMap_DynamicFog";
    case KnowledgeMode::PartialMemory: return "PartialMemory";
    case KnowledgeMode::NaiveExplorer: return "NaiveExplorer";
    }
    return "?";
}

class LayeredKnowledgeView final : public INavKnowledgeView {
public:
    static constexpr cysokl::u32 kMaxLayers = 4;

    explicit LayeredKnowledgeView(KnowledgeMode mode = KnowledgeMode::Omniscient, const DynamicObstacleSet* truth = nullptr);

    void setMode(KnowledgeMode m) noexcept;
    [[nodiscard]] KnowledgeMode mode() const noexcept { return mode_; }
    void setTruth(const DynamicObstacleSet* truth) noexcept { truth_ = truth; }
    /// Appends a layer (personal first). Returns false when 4 layers are already stacked.
    bool pushLayer(const NavMemoryLayer* layer);
    void clearLayers() noexcept;
    [[nodiscard]] cysokl::u32 layerCount() const noexcept { return count_; }
    [[nodiscard]] const NavMemoryLayer* layer(cysokl::u32 i) const noexcept { return i < count_ ? layers_[i] : nullptr; }
    void setUnknownAreaCostMultiplier(float m) noexcept { unknownMult_ = m; ++localRevision_; }

    /// Freshest believed state across layers (Unknown if nobody saw it).
    [[nodiscard]] KnownState believedState(ObstacleId id) const;

    // INavKnowledgeView
    [[nodiscard]] bool obstacleBlocks(ObstacleId id) const override;
    [[nodiscard]] bool isOmniscient() const override { return mode_ == KnowledgeMode::Omniscient; }
    [[nodiscard]] bool knowsStaticMap() const override;
    [[nodiscard]] bool isCellKnown(LocomotionDomain domain, const MemoryCellKey& cell) const override;
    [[nodiscard]] cysokl::u32 knownCellCount(LocomotionDomain domain, const TileKey& tile) const override;
    [[nodiscard]] float unknownCostMultiplier() const override { return unknownMult_; }
    [[nodiscard]] float cellCostMultiplier(LocomotionDomain domain, const MemoryCellKey& cell) const override;
    void tileCostMultipliers(LocomotionDomain domain, const TileKey& tile, float* out, cysokl::u32 count) const override;
    [[nodiscard]] cysokl::u64 revision() const override;
    [[nodiscard]] cysokl::u64 dangerRevision() const override;

private:
    KnowledgeMode mode_;
    const DynamicObstacleSet* truth_;
    std::array<const NavMemoryLayer*, kMaxLayers> layers_{};
    cysokl::u32 count_ = 0;
    float unknownMult_ = 1.0f;
    cysokl::u64 localRevision_ = 1;
};

} // namespace cyvekyr
