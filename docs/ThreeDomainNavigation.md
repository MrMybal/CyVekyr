# Three-domain navigation

## Ground (`GroundNavMesh`)

Per tile (32 m by default, identical at every resolution level):

1. Triangles of the padded tile region are mapped to **cell space** (u, v, h) and rasterised with
   polygon clipping into columns (Recast-style), producing solid spans.
2. Open walkable spans: walkable top (slope ≤ `maxSlopeDeg`), clearance ≥ `agentHeight`.
3. Connectivity between neighbouring columns (`stepHeight`, clearance overlap).
4. Erosion by the agent radius (Chebyshev BFS) over the padded region, so tile borders match.
5. *(commit)* Obstacle tagging → greedy convex rectangles (≤ `maxRectCells`) that never merge
   different obstacle tags → portals → islands (obstacle-separated) → off-mesh attachments →
   cross-tile portals with neighbours.

**Cell space.** Uniform gravity: a planar frame (right, up, forward) at `origin`. Radial gravity:
an equal-angle **cube-sphere** around the planet centre; columns follow the local up, tiles live in
the tangent frame of the planet and neighbours connect across cube faces (cells align exactly on
face edges). Paths are funnelled, shortcut with navmesh rays and densified so that they follow the
surface (relief, planet curvature).

**Levels.** Level L uses `cellSize·2^L`; high-speed invokers request coarse levels. The macro graph
uses the finest level built at each place; fine refinement uses `AgentProfile::resolutionLevel`.

**Off-mesh links** (`addOffMeshLink`): jumps, ladders, lifts, doors; one- or two-way, cost multiplier.

**Obstacle cutting** (`DynamicObstacleSet` + `syncObstacles`): re-tag + re-polygonise the affected
tiles only (no re-voxelisation), ~0.1–0.2 ms per tile. Changing only the *state* (door opened,
bridge destroyed) needs no cut at all.

## Surface (`SurfaceNavGraph`)

Every triangle of a 3D chunk is a candidate face whatever its orientation. A face is kept if it has
`agentHeight` of clearance along its normal. Faces connect through welded shared edges when the angle
between their normals is ≤ `maxDihedralDeg` (95–120° lets an agent go floor → wall → ceiling).
Chunks stitch through a global edge registry. Waypoints come from a geodesic edge relaxation
(closed-form unfolding) and carry `normal` and `tangentForward` for feet / wheel alignment.
ORCA for Surface agents runs in the tangent plane of the face normal.

## Volumetric3D (`VolumetricSvo`)

Each macro-tile (64 m default) is an octree subdivided only where triangles (inflated by the agent
radius) touch a node, down to `maxDepth` (1 m leaves by default). Empty space is a single root
leaf. Free leaves form the fine graph (face adjacency, cross-tile stitching through face rectangles).
Search is **Lazy Theta\*** with lazy line-of-sight checks; results are LOS-pruned. Fast agents can
use coarser levels (`maxDepth - L`). `isBlocked` / `leafAt` are allocation-free crowd queries.

## LocalNavGrid

`LocalNavGridSystem` manages nested moving frames (`FrameTransform` with linear and angular
velocities). Each grid owns its own domains built in local space: paths stay valid while the frame
moves; `localToWorld`, `worldToLocal`, `pointVelocityWorld`, `innermostGridAt`, `waypointsToWorld`.

## ZoneGraph

Directed lanes (polylines with width, speed limit, tags; bidirectional lanes get a reverse lane),
`autoConnect`, `nearest`, A* `findRoute`, `advance` cursors — used by far / analytical crowd LODs and
traffic.
