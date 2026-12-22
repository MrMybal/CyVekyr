# Three-domain navigation

Frame +X forward, +Y right, +Z up (left-handed); lengths in cm. Defaults below are those of the
configuration structures (`GroundNavConfig`, `SurfaceNavConfig`, `SvoConfig`).

## Ground (`GroundNavMesh`)

Per tile (3200 cm by default, identical at every resolution level; 50 cm cells, agent radius 40 cm,
height 180 cm, step 45 cm, slope 45°):

1. Triangles of the padded tile region are mapped to **cell space** (u, v, h) and rasterised with
   polygon clipping into columns (Recast-style), producing solid spans.
2. Open walkable spans: walkable top (slope ≤ `maxSlopeDeg`), clearance ≥ `agentHeight`; one per
   floor of a building, without a limit per column.
3. Connectivity between neighbouring columns (`stepHeight`, clearance overlap).
4. Erosion by the agent radius (Chebyshev BFS) over the padded region, so tile borders match.
5. *(commit)* Obstacle tagging → greedy convex rectangles (≤ `maxRectCells`) that never merge
   different obstacle tags → portals → islands (obstacle-separated) → off-mesh attachments →
   cross-tile portals with neighbours.

**Cell space.** Uniform gravity (up +Z by default): a planar frame (right, up, forward) at
`origin`. Radial gravity: an equal-angle **cube-sphere** around the planet centre; columns follow
the local up, tiles live in the tangent frame of the planet and neighbours connect across cube faces
(cells align exactly on face edges). Paths are funnelled, shortcut with navmesh rays and densified so that they follow the
surface (relief, planet curvature). The cube-sphere mapping uses CySkalyr's exact `tan` / `atan`,
so a planetary tile builds about 15 % slower than before the port to CySkalyr.

**Levels.** Level L uses `cellSize·2^L`; high-speed invokers request coarse levels. The macro graph
uses the finest level built at each place; fine refinement uses `AgentProfile::resolutionLevel`, or the
best level resident there. Raycasts and crowd moves go from one level to another.

**Off-mesh links** (`addOffMeshLink`): jumps, ladders, lifts, doors; one- or two-way, cost multiplier.
Paths and flow fields use them in their direction only.

**Obstacle cutting** (`DynamicObstacleSet` + `syncObstacles`): re-tag + re-polygonise the affected
tiles only (no re-voxelisation), ~0.1–0.2 ms per tile. Changing only the *state* (door opened,
bridge destroyed) needs no cut at all. Obstacles are boxes, cylinders and capsules (standing along
their local +Z) or convex volumes bounded by `cyskalyr::DPlane`s (`signedDistance(plane, p) <= 0`
inside).

## Surface (`SurfaceNavGraph`)

Every triangle of a 3D chunk (1600 cm by default) is a candidate face whatever its orientation. A
face is kept if it has `agentHeight` (50 cm by default) of clearance along its normal. Faces
connect through welded shared edges when the angle between their normals is ≤ `maxDihedralDeg`
(95–120° lets an agent go floor → wall → ceiling). Edges longer than `maxFaceSize` (400 cm by default)
are cut in the middle, the same way on both sides, so a hull of a few huge triangles works too. An
obstacle blocks every face it touches.
Chunks stitch through a global edge registry. Waypoints come from a geodesic edge relaxation
(closed-form unfolding) and carry `normal` and `tangentForward` for feet / wheel alignment.
ORCA for Surface agents runs in the tangent plane of the face normal.

## Volumetric3D (`VolumetricSvo`)

Each macro-tile (6400 cm by default) is an octree subdivided only where triangles (inflated by the
agent radius, 50 cm by default) touch a node, down to `maxDepth` (6: 100 cm leaves by default).
Empty space is a single root leaf. Free leaves form the fine graph (face adjacency, cross-tile
stitching through face rectangles). Search is **Lazy Theta\*** with lazy line-of-sight checks;
results are LOS-pruned. Fast agents can use coarser levels (`maxDepth - L`). `isBlocked` /
`leafAt` are allocation-free crowd queries. Line of sight and raycasts prepare the segment once
(CySkalyr ray slabs) and test it against every node box it crosses.
`syncObstacles` splits the free leaves touched by an obstacle down to `maxDepth` and tags those
parts, so a crate closes the air around it and not the whole leaf of an empty tile. The static
leaves keep their ids and links; the cost follows the obstacles, not the size of the tile.

## LocalNavGrid

`LocalNavGridSystem` manages nested moving frames (`FrameTransform`: a `cyskalyr::DRigidTransform
pose` relative to the parent, with `linearVelocity` and `angularVelocity` in the parent's space).
Each grid owns its own domains built in local space: paths stay valid while the frame moves;
`localToWorld`, `worldToLocal`, `pointVelocityWorld`, `innermostGridAt`, `waypointsToWorld`.

## ZoneGraph

Directed lanes (polylines with width, speed limit, tags; bidirectional lanes get a reverse lane),
`autoConnect`, `nearest`, A* `findRoute`, `advance` cursors — used by far / analytical crowd LODs and
traffic.
