cmake_minimum_required(VERSION 3.24)
project(CyVekyr VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_GENERATOR_PLATFORM STREQUAL "ARM64EC" OR CMAKE_CXX_COMPILER_ARCHITECTURE_ID STREQUAL "ARM64EC")
    message(FATAL_ERROR "ARM64EC requires a dedicated CyVekyr ABI/dispatch implementation")
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
include(cmake/SimdTargets.cmake)

option(CYVEKYR_DETERMINISTIC "Strict IEEE-754 floating point + canonical ordering (1 thread == N threads)" ON)
option(CYVEKYR_ENABLE_SIMD "Build architecture-specific SIMD kernels (runtime dispatched)" ON)
option(CYVEKYR_ENABLE_AVX512 "Build optional x64 AVX-512 kernels" ON)
option(CYVEKYR_ENABLE_CYPRISME "Build optional CyVekyr::CyprismeBridge (requires an installed Cyprisme package)" OFF)
option(CYVEKYR_CYPRISME_AUTO "Enable the Cyprisme bridge automatically when a local Cyprisme install is found" OFF)
set(CYVEKYR_CYPRISME_PREFIX "" CACHE PATH "Cyprisme install prefix (optional hint)")
option(CYVEKYR_BUILD_TESTS "Build CyVekyr contract and regression tests" OFF)
option(CYVEKYR_BUILD_MEASUREMENTS "Build CyVekyr benchmark measurements" OFF)
option(CYVEKYR_BUILD_EXAMPLES "Build CyVekyr example executables" OFF)
option(CYVEKYR_SANITIZE_ADDRESS "Enable AddressSanitizer (validation builds only)" OFF)
option(CYVEKYR_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

function(cyvekyr_apply_compiler_flags target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /wd4324 /permissive- /utf-8 /Zc:__cplusplus)
        if(CYVEKYR_DETERMINISTIC)
            target_compile_options(${target_name} PRIVATE /fp:strict)
        else()
            target_compile_options(${target_name} PRIVATE /fp:precise)
        endif()
        if(CYVEKYR_WARNINGS_AS_ERRORS)
            target_compile_options(${target_name} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
        if(CYVEKYR_DETERMINISTIC)
            target_compile_options(${target_name} PRIVATE -fno-fast-math -ffp-contract=off)
        endif()
        if(CYVEKYR_WARNINGS_AS_ERRORS)
            target_compile_options(${target_name} PRIVATE -Werror)
        endif()
    endif()
endfunction()

function(cyvekyr_apply_sanitizer target_name)
    if(CYVEKYR_SANITIZE_ADDRESS AND TARGET ${target_name})
        if(MSVC)
            target_compile_options(${target_name} PRIVATE /fsanitize=address /Zi)
            target_link_options(${target_name} PRIVATE /DEBUG /INCREMENTAL:NO)
        else()
            target_compile_options(${target_name} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
            target_link_options(${target_name} PRIVATE -fsanitize=address,undefined)
        endif()
    endif()
endfunction()

# ---------------------------------------------------------------------------
# CyVekyr::Core — standalone navigation engine (C++20 STL only)
# ---------------------------------------------------------------------------
set(CYVEKYR_CORE_SOURCES
    # Jalon 0 — core, geometry, SIMD runtime
    src/core/Cpu.cpp
    src/core/CoreRuntime.cpp
    src/geometry/Geometry.cpp
    # Jalon 1 — three locomotion domains, moving frames, lanes, streaming
    src/domains/DomainCommon.cpp
    src/domains/GroundNavMesh.cpp
    src/domains/SurfaceNavGraph.cpp
    src/domains/VolumetricSvo.cpp
    src/domains/LocalNavGridAndLanes.cpp
    src/streaming/Streaming.cpp
    src/pathfinding/FineSearch.cpp
    # Jalon 2 — HPA*, FastEstimate, Anytime LOD pathfinding, time-sliced queue
    src/pathfinding/HpaGraph.cpp
    src/pathfinding/AnytimePathfinder.cpp
    # Jalon 3 — navigation memory / knowledge
    src/memory/Memory.cpp
    # Jalon 4 — flow fields, mass crowd (SoA, ORCA SIMD, LOD), NavWorld facade
    src/pathfinding/FlowField.cpp
    src/crowd/OrcaAvoidance.cpp
    src/crowd/CrowdSimulator.cpp
    src/world/NavWorld.cpp
)

add_library(CyVekyrCore STATIC ${CYVEKYR_CORE_SOURCES})
add_library(CyVekyr::Core ALIAS CyVekyrCore)
set_target_properties(CyVekyrCore PROPERTIES
    EXPORT_NAME Core
    CXX_EXTENSIONS OFF
    POSITION_INDEPENDENT_CODE ON
    DEBUG_POSTFIX "d"
)
target_compile_features(CyVekyrCore PUBLIC cxx_std_20)
target_include_directories(CyVekyrCore
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
find_package(Threads REQUIRED)
target_link_libraries(CyVekyrCore PUBLIC Threads::Threads)
cyvekyr_configure_simd(CyVekyrCore)
cyvekyr_apply_compiler_flags(CyVekyrCore)
cyvekyr_apply_sanitizer(CyVekyrCore)
if(CYVEKYR_DETERMINISTIC)
    target_compile_definitions(CyVekyrCore PUBLIC CYVEKYR_DETERMINISTIC=1)
else()
    target_compile_definitions(CyVekyrCore PUBLIC CYVEKYR_DETERMINISTIC=0)
endif()

# ---------------------------------------------------------------------------
# CyVekyr::CyVekyr — umbrella interface target
# ---------------------------------------------------------------------------
add_library(CyVekyr INTERFACE)
add_library(CyVekyr::CyVekyr ALIAS CyVekyr)
target_link_libraries(CyVekyr INTERFACE CyVekyr::Core)

set(CYVEKYR_EXPORT_TARGETS CyVekyrCore CyVekyr)

# ---------------------------------------------------------------------------
# CyVekyr::CyprismeBridge — optional INavGeometryProvider over Cyprisme assets
# ---------------------------------------------------------------------------
set(CYVEKYR_CYPRISME_HINTS
    ${CYVEKYR_CYPRISME_PREFIX}
    $ENV{CYPRISME_PREFIX}
    "${PROJECT_SOURCE_DIR}/../Cyprisme/build/install"
    "${PROJECT_SOURCE_DIR}/../Cyprism/build/install"
)
if(NOT CYVEKYR_ENABLE_CYPRISME AND CYVEKYR_CYPRISME_AUTO)
    find_package(Cyprisme CONFIG QUIET HINTS ${CYVEKYR_CYPRISME_HINTS})
    if(Cyprisme_FOUND)
        set(CYVEKYR_ENABLE_CYPRISME ON)
        message(STATUS "CyVekyr: Cyprisme found at ${Cyprisme_DIR}, enabling CyVekyr::CyprismeBridge")
    endif()
endif()
if(CYVEKYR_ENABLE_CYPRISME)
    find_package(Cyprisme CONFIG REQUIRED HINTS ${CYVEKYR_CYPRISME_HINTS})
    add_library(CyVekyrCyprismeBridge STATIC src/bridge/CyprismeBridge.cpp)
    add_library(CyVekyr::CyprismeBridge ALIAS CyVekyrCyprismeBridge)
    set_target_properties(CyVekyrCyprismeBridge PROPERTIES
        EXPORT_NAME CyprismeBridge
        CXX_EXTENSIONS OFF
        POSITION_INDEPENDENT_CODE ON
        DEBUG_POSTFIX "d"
    )
    target_compile_features(CyVekyrCyprismeBridge PUBLIC cxx_std_20)
    target_link_libraries(CyVekyrCyprismeBridge PUBLIC CyVekyr::Core Cyprisme::Runtime)
    cyvekyr_apply_compiler_flags(CyVekyrCyprismeBridge)
    cyvekyr_apply_sanitizer(CyVekyrCyprismeBridge)
    list(APPEND CYVEKYR_EXPORT_TARGETS CyVekyrCyprismeBridge)
endif()

# ---------------------------------------------------------------------------
# Tests / measurements / examples
# ---------------------------------------------------------------------------
if(CYVEKYR_BUILD_TESTS OR CYVEKYR_BUILD_MEASUREMENTS)
    enable_testing()
    add_subdirectory(tests)
endif()
if(CYVEKYR_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# ---------------------------------------------------------------------------
# Install & package export
# ---------------------------------------------------------------------------
install(TARGETS ${CYVEKYR_EXPORT_TARGETS}
    EXPORT CyVekyrTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT CyVekyrTargets
    NAMESPACE CyVekyr::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyVekyr
)
configure_package_config_file(
    cmake/CyVekyrConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/CyVekyrConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyVekyr
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/CyVekyrConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMinorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/CyVekyrConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/CyVekyrConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/CyVekyr
)
install(FILES LICENSE README.md README.fr.md VERSION.md VERSION.fr.md DESTINATION ${CMAKE_INSTALL_DATADIR}/CyVekyr)
install(DIRECTORY Documentation DESTINATION ${CMAKE_INSTALL_DATADIR}/CyVekyr)

message(STATUS "CyVekyr ${PROJECT_VERSION}: SIMD sse2=${CYVEKYR_COMPILED_SSE2} avx2=${CYVEKYR_COMPILED_AVX2} "
               "avx512=${CYVEKYR_COMPILED_AVX512} neon=${CYVEKYR_COMPILED_NEON} deterministic=${CYVEKYR_DETERMINISTIC} "
               "cyprisme=${CYVEKYR_ENABLE_CYPRISME}")
