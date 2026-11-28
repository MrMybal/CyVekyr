#pragma once

// CyVekyr umbrella header (CyVekyr::Core). The optional Cyprisme bridge lives in
// cyvekyr/bridge/CyprismeBridge.h and is not included here.

#include "cyvekyr/core/Cpu.h"
#include "cyvekyr/core/FrameAllocator.h"
#include "cyvekyr/core/Hash.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/core/Status.h"
#include "cyvekyr/core/Types.h"
#include "cyvekyr/core/Version.h"

#include "cyvekyr/geometry/GeometryMath.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include "cyvekyr/debug/DebugDraw.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/LocalNavGrid.h"
#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/domains/ZoneGraph.h"

#include "cyvekyr/streaming/NavInvoker.h"
#include "cyvekyr/streaming/TileStreamer.h"

#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/memory/MemorySync.h"
#include "cyvekyr/memory/NavMemory.h"

#include "cyvekyr/pathfinding/AgentProfile.h"
#include "cyvekyr/pathfinding/AnytimePathfinder.h"
#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/pathfinding/FlowField.h"
#include "cyvekyr/pathfinding/HpaGraph.h"
#include "cyvekyr/pathfinding/PathQueue.h"

#include "cyvekyr/crowd/AgentLod.h"
#include "cyvekyr/crowd/AgentStorage.h"
#include "cyvekyr/crowd/CrowdSimulator.h"
#include "cyvekyr/crowd/OrcaAvoidance.h"
#include "cyvekyr/crowd/SpatialGrid.h"

#include "cyvekyr/world/NavWorld.h"
