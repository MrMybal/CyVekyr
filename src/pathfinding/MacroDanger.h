#pragma once

// What an agent remembers of the dangers (INavKnowledgeView::cellCostMultiplier), at the scale of the macro graph.
// The fine search multiplies the cost of every step by the danger of the cell it enters. The macro graph has one
// node per island: it takes the geometric mean over the cells that the island reaches, so that a zone under fire
// counts in full while a single deadly cell, which the fine search walks round, hardly does.

#include "cyvekyr/domains/NavDomain.h"

#include <cyskalyr/core/Math.h>

#include <algorithm>
#include <vector>

namespace cyvekyr {

/// Dangers count for agents that act on beliefs, as in the fine search.
[[nodiscard]] inline bool heedsDanger(const INavKnowledgeView* view) { return view && !view->isOmniscient(); }

/// Multipliers of the memory cells of a place (level-0 tile), never below 1. False: all of them are 1.
[[nodiscard]] inline bool placeDangers(const INavDomain& domain, const INavKnowledgeView& view, const TileKey& place, float (&cells)[64],
                                       cysokl::u32& count) {
    count = std::min(64u, domain.memoryCellsPerTile());
    view.tileCostMultipliers(domain.kind(), place, cells, count);
    bool any = false;
    for (cysokl::u32 i = 0; i < count; ++i) {
        cells[i] = std::max(1.0f, cells[i]); // the straight distance to the goal has to stay a lower bound
        any = any || cells[i] > 1.0f;
    }
    return any;
}

/// Multiplier of a macro node. Territory that is not known has none, as in the fine search.
[[nodiscard]] inline float macroDanger(const INavDomain& domain, const INavKnowledgeView& view, const MacroNodeId& node) {
    if (node.isUnknown()) return 1.0f;
    float cells[64];
    cysokl::u32 count = 0;
    const TileKey place = node.tile.withLevel(0);
    if (!placeDangers(domain, view, place, cells, count)) return 1.0f;
    std::vector<FineNodeRef> inside;
    double sum = 0.0;
    cysokl::u32 reached = 0;
    for (cysokl::u32 i = 0; i < count; ++i) {
        cyskalyr::DAabb box = domain.memoryCellBounds(MemoryCellKey{place, static_cast<cysokl::u8>(i)});
        box = cyskalyr::inflated(box, (box.lower.x - box.upper.x) * 0.01); // not the cells beside it
        inside.clear();
        domain.fineNodesInBox(box, node.tile.level, inside);
        if (std::none_of(inside.begin(), inside.end(), [&](const FineNodeRef& n) { return domain.macroNodeOf(n) == node; })) continue;
        ++reached;
        if (cells[i] > 1.0f) sum += cyskalyr::log(static_cast<double>(cells[i]));
    }
    return reached == 0 ? 1.0f : static_cast<float>(cyskalyr::exp(sum / reached));
}

/// Multiplier of an edge: half of the way is on either side.
[[nodiscard]] inline float edgeDanger(float from, float to) { return (from + to) * 0.5f; }

} // namespace cyvekyr
