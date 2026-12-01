#pragma once

// ZoneGraph: lanes / routes / corridors for high-density traffic (cities, stations, highways).
// Lanes are directed polylines with a width; bidirectional lanes get an implicit reverse lane.
// Far / analytical crowd LODs follow lanes instead of the fine NavMesh.

#include "cyvekyr/core/Types.h"
#include "cyvekyr/debug/DebugDraw.h"

#include <vector>

namespace cyvekyr {

using LaneId = cysokl::u32;
inline constexpr LaneId kInvalidLane = 0;

struct LaneDesc {
    std::vector<cyskalyr::DVec3> points;
    float width = 300.0f;    ///< cm
    bool bidirectional = false;
    float speedLimit = 0.0f; ///< cm/s, 0 = unlimited
    cysokl::u32 tags = 0;
};

struct LaneLocation {
    LaneId lane = kInvalidLane;
    double distance = 0.0; ///< Along the lane from its start.
    double lateral = 0.0;  ///< Signed offset from the centre line.
    [[nodiscard]] bool valid() const { return lane != kInvalidLane; }
};

struct LaneCursor {
    std::size_t routeIndex = 0;
    double s = 0.0;
};

class ZoneGraph {
public:
    /// Returns the forward lane id (the reverse lane of a bidirectional lane is reverseOf(id)).
    LaneId addLane(const LaneDesc& desc);
    /// Connects the end of `from` to the start of `to`.
    void connect(LaneId from, LaneId to);
    /// Connects every lane end to lane starts within `tolerance` cm. Returns connections made.
    cysokl::u32 autoConnect(double tolerance = 50.0);

    [[nodiscard]] LaneId reverseOf(LaneId id) const;
    [[nodiscard]] double laneLength(LaneId id) const;
    [[nodiscard]] cyskalyr::DVec3 positionAt(LaneId id, double s) const;
    [[nodiscard]] cyskalyr::DVec3 tangentAt(LaneId id, double s) const;
    [[nodiscard]] const LaneDesc* lane(LaneId id) const;
    [[nodiscard]] const std::vector<LaneId>& successors(LaneId id) const;
    [[nodiscard]] std::size_t laneCount() const noexcept { return lanes_.size(); }

    [[nodiscard]] LaneLocation nearest(const cyskalyr::DVec3& p, cysokl::u32 requiredTags = 0) const;
    /// Shortest lane route (A*); `route` starts with from.lane and ends with to.lane.
    bool findRoute(const LaneLocation& from, const LaneLocation& to, std::vector<LaneId>& route, double& length) const;
    /// Advances a cursor along a route; returns false once the end of the route is reached.
    bool advance(const std::vector<LaneId>& route, LaneCursor& cursor, double distance) const;
    [[nodiscard]] cyskalyr::DVec3 cursorPosition(const std::vector<LaneId>& route, const LaneCursor& cursor) const;

    void debugDraw(IDebugDraw& draw) const;

private:
    struct Lane {
        LaneDesc desc;
        std::vector<double> cumulative;
        std::vector<LaneId> next;
        LaneId reverse = kInvalidLane;
    };
    [[nodiscard]] const Lane* get(LaneId id) const;
    std::vector<Lane> lanes_;
};

} // namespace cyvekyr
