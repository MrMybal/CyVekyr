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

`GroundNavMesh` generates tiled 2.5D navigation for terrain-supported agents. It rasterizes triangles, filters slope and clearance, connects steps and erodes the walkable surface by agent radius. Match generation settings to the agents you want to route.

Uniform gravity supplies a planar frame. Radial gravity uses cube-sphere tiling around the planet center and tangent frames across cube faces. Paths follow relief and planetary curvature.

Use off-mesh links for jumps, ladders, lifts and doors, with direction and cost multipliers. Your movement controller performs the linked action.

## Surface {#surface}

`SurfaceNavGraph` supports floors, walls, ceilings, hulls and spheres. Welded face edges connect when their normal angle respects `SurfaceNavConfig::maxDihedralDeg`; clearance is measured along the normal.

Align characters from each `NavWaypoint` position, normal and tangent. Avoidance uses the local tangent plane. Surface has one resolution level in this version; crowd reprojection happens in `prepare()`.

## Volumetric3D {#volume}

`VolumetricSvo` supports flight, space and underwater movement. Empty tiles need one root leaf. Geometry subdivides occupied regions to the configured depth and is inflated by agent radius. Lazy Theta* uses line-of-sight checks to simplify routes.

Choose `tileSize`, `maxDepth` and radius according to obstacle size and memory. A large empty world does not require uniformly dense voxels.

## Frames and lanes {#frames}

`LocalNavGridSystem` manages nested moving frames. Build local-space domains, convert with `localToWorld`/`worldToLocal` and use `pointVelocityWorld` for platform-carried motion. Paths stay local while the frame moves.

`ZoneGraph` represents directed polylines with width, tags and speed limits. Its `findRoute` and lane cursors suit roads or corridors. Connect them to your application's movement logic.
