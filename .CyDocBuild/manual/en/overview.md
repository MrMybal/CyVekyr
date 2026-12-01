---
id: overview
title: CyVekyr
description: Start with a route, then choose streaming, memory or crowds.
section: Manual
order: 0
revision: 1
---

CyVekyr 0.2.0 is a C++20 navigation and crowd library for games and simulations. It was designed for Cyngine and stands on the Cyngine base: CySokl 0.2 for base types and CySkalyr 0.9 or later for maths (checked with 0.10.0). It needs no other library.

## Start here {#start}

1. [Build and run your first route](doc:quickstart).
2. [Choose a locomotion domain](doc:domains).
3. [Stream terrain and refine paths](doc:paths).
4. [Give agents their own knowledge](doc:memory).
5. [Guide a crowd with flow fields](doc:crowds).

## Navigation frame {#frame}

```diagram
{"type":"flow","title":"Navigation frame","description":"Geometry and observations feed streaming, pathfinding and crowd steering.","nodes":[{"id":"input","label":"Geometry and observations","x":0,"y":0},{"id":"tiles","label":"Streaming and obstacles","x":240,"y":0},{"id":"paths","label":"Paths and knowledge","x":480,"y":0},{"id":"crowd","label":"Crowd steering","x":720,"y":0}],"edges":[{"from":"input","to":"tiles"},{"from":"tiles","to":"paths"},{"from":"paths","to":"crowd"}]}
```

Your application supplies geometry, perception, rendering, physical movement and gameplay. CyVekyr supplies navigation structures, progressive routes and steering. Follow the [integration contract](doc:integration) for ownership and threading.

Every coordinate uses Cyngine's frame and unit: +X forward, +Y right, +Z up (left-handed, as in Unreal), and 1.0 = 1 cm for every length, speed and default. World positions are `cyskalyr::DVec3`. Read [frame and units](doc:integration#units) before importing a scene.

## Read the manual {#reader}

Use the page tree or search a symbol such as `PathStage`. Ctrl+K opens search. The language selector preserves page IDs between English and French. The complete exported folder opens locally in a browser; Node.js is needed only for generation. See the [licenses](doc:license) for the separate reader components.
