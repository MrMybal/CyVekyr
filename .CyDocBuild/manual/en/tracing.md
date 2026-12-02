---
id: tracing
title: Debug with CyInsightLib
description: Capture CyVekyr scopes, workers, counters and navigation frames in your application's session.
section: Manual
parent: integration
order: 10
revision: 1
---

## Build a traced library {#build}

Set `CYVEKYR_TRACE=ON` to instrument CyVekyr. The default is OFF. Instrumentation is private to CyVekyr's implementation and its optional geometry bridge; it does not instrument CySkalyr, CySokl or Cyprisme.

```powershell
cmake --preset windows-x64-tests -B build/windows-x64-trace -DCYVEKYR_TRACE=ON
cmake --build build/windows-x64-trace --config Release
build/windows-x64-trace/examples/Release/CyInsightNavigation.exe capture.cytrace
```

The example owns one session, simulates a navigation world and a crowd, prints the crowd digest and writes the capture. A failed trace startup is reported; the navigation work still runs. Rebuild with `-DCYVEKYR_TRACE=OFF` to remove instrumentation. The OFF example performs the same simulation without creating a capture or linking the CyInsightLib runtime.

## Use one common runtime {#runtime}

CMake reuses an existing `CyInsightLib::Headers` target, then looks for an installed CyInsightLib 0.1.0 package. Otherwise it fetches the integration revision `fc67532b4e4d4a848820e537b594ccb003ef3895` from the private [CyInsightLib repository](https://github.com/MrMybal/CyInsightLib). Use your normal Git credential manager. No credentials belong in project files or URLs.

The fetched runtime is shared. Its settings are scoped to its configuration; they do not change the linkage flavour or tracing mode of other libraries. Every instrumented module in an application must resolve to the same runtime file. Windows executables built here receive the runtime DLL next to them. Linux and Android applications must deploy the corresponding shared runtime with their normal loader paths.

An initial configuration may require GitHub access even when tracing is OFF, because the SDK headers are still configured. For offline builds, use an installed package through `CMAKE_PREFIX_PATH`, or CMake's `FETCHCONTENT_SOURCE_DIR_CYINSIGHTLIB` override pointing to the pinned source checkout.

## Let your application own the session {#session}

CyVekyr never starts or stops a session, opens a trace file or reads the live snapshot. Your application does that once for all its libraries, using the [CyInsightLib integration guide](https://github.com/MrMybal/CyInsightLib/blob/main/docs/Integration.md).

When consuming an installed traced CyVekyr package, also provide a compatible shared CyInsightLib installation in `CMAKE_PREFIX_PATH`. The package resolves that dependency and provides the common `CyVekyr::Trace` policy target:

```cmake
find_package(CyVekyr 0.2 CONFIG REQUIRED)
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
if(CyVekyr_TRACE_ENABLED)
    target_link_libraries(app PRIVATE CyVekyr::Trace)
endif()
```

The application can then start `cyi::Session`, bracket its own frames, and call `Pump()` when using manual collection. `Read()` may allocate: keep it in control or UI code, outside the measured frame. Close all scopes, destroy navigation worlds and join producer workers before stopping the session or unloading modules. Do not manage a session in `DllMain` or a DLL static destructor.

An installed OFF package needs no CyInsightLib runtime or SDK package. Public CyVekyr headers contain no tracing macros. To change the instrumentation of a prebuilt library, rebuild that library; changing an application's compile definition alone cannot remove existing probes.

## Read a capture {#capture}

Scopes use the `CyVekyr.` prefix. They cover world updates, streaming scheduling and commits, tile building, fine and macro searches, flow fields, memory operations, crowd updates and worker batches. The application supplies frame boundaries. CyVekyr labels its own job and tile-building threads, without renaming threads owned by another job system.

Counters include `CyVekyr.Crowd.active`, `CyVekyr.Crowd.reached`, `CyVekyr.Streaming.pending`, `CyVekyr.Streaming.in_flight`, `CyVekyr.Streaming.committed` and `CyVekyr.World.tiles_cut`. Values include world streaming and pathfinding times in milliseconds. Rejected path requests and explicit invalidation emit diagnostic events.

Tracing has a runtime cost and uses per-thread buffers. Budget their capacity for the workload, and warm up producers before measuring steady-state allocation behavior. With tracing OFF, macros and their arguments are compiled out. Captures contain source locations and execution data; choose their destination in your application and keep diagnostic captures out of source control.
