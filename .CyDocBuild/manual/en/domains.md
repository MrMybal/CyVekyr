---
id: domains
title: Choose a locomotion domain
description: Ground, Surface, Volumetric3D, moving frames and directed lanes.
section: Manual
parent: overview
order: 2
revision: 1
---

## Ground {#ground}

`GroundNavMesh` generates tiled 2.5D navigation for terrain-supported agents. It rasterizes triangles, filters slope and clearance, connects steps and erodes the walkable surface by agent radius. `GroundNavConfig` defaults suit a human: 3200 cm tiles, 50 cm cells, 40 cm radius, 180 cm height, 45 cm step and 45° maximum slope. Match generation settings to the agents you want to route.

`UniformGravity` defaults to +Z up and 981 cm/s²; it supplies a planar frame. `RadialGravity` uses cube-sphere tiling around the planet center and tangent frames across cube faces. Paths follow relief and planetary curvature. Only triangles whose front faces up within the slope limit are walkable.

Use off-mesh links for jumps, ladders, lifts and doors, with direction and cost multipliers. Your movement controller performs the linked action; crowd agents cross in a straight line.

## Surface {#surface}

`SurfaceNavGraph` supports floors, walls, ceilings, hulls and spheres. Welded face edges connect when their normal angle respects `SurfaceNavConfig::maxDihedralDeg` (100° by default); clearance (`agentHeight`, 50 cm) is measured along the front normal. Other defaults: 1600 cm chunks, 25 cm radius, 0.1 cm weld tolerance. Agents walk on the front side, so an interior needs inward-facing geometry, as `addBox(..., inward = true)` produces. Triangles larger than `SurfaceNavConfig::maxFaceSize` (400 cm by default) are split at build; an obstacle blocks every face it touches, so smaller faces leave narrower detours.

Align characters from each `NavWaypoint` position, normal and tangent. Avoidance uses the local tangent plane. Surface has one resolution level in this version; crowd reprojection happens in `prepare()`.

## Volumetric3D {#volume}

`VolumetricSvo` supports flight, space and underwater movement. Empty tiles need one root leaf. Geometry subdivides occupied regions to the configured depth and is inflated by agent radius. Lazy Theta* uses line-of-sight checks to simplify routes.

Choose `tileSize` (6400 cm by default), `maxDepth` (6, hence 100 cm leaves) and `agentRadius` (50 cm) according to obstacle size and memory. A large empty world does not require uniformly dense voxels.

## Frames and lanes {#frames}

`LocalNavGridSystem` manages nested moving frames. Each `FrameTransform` holds a `cyskalyr::DRigidTransform pose` relative to its parent, with linear and angular velocities. Build local-space domains, convert with `localToWorld`/`worldToLocal` and use `pointVelocityWorld` for platform-carried motion. Paths stay local while the frame moves; `waypointsToWorld` converts them.

`ZoneGraph` represents directed polylines with width (300 cm by default), tags and speed limits in cm/s. Its `findRoute` and lane cursors suit roads or corridors. Connect them to your application's movement logic.
