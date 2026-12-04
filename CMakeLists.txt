cmake_minimum_required(VERSION 3.24)
project(CyVekyr VERSION 0.2.2 LANGUAGES CXX)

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
option(CYVEKYR_TRACE "Instrument CyVekyr with the application's shared CyInsightLib runtime" OFF)
include(cmake/CyInsight.cmake)

# ---------------------------------------------------------------------------
# Cyngine base: CySkalyr (maths) and, through it, CySokl (base types). Static or shared, one
# flavour per process: the flavour is the one of the prefix found on CMAKE_PREFIX_PATH.
# ---------------------------------------------------------------------------
find_package(CySkalyr 0.11.1 CONFIG REQUIRED)
get_target_property(CYVEKYR_CYSKALYR_TYPE CySkalyr::CySkalyr TYPE)
if(CYVEKYR_CYSKALYR_TYPE STREQUAL "SHARED_LIBRARY")
    set(CYVEKYR_DEPENDENCIES_SHARED ON)
else()
    set(CYVEKYR_DEPENDENCIES_SHARED OFF)
endif()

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

# Windows has no run path: copy shared dependency runtimes next to an executable.
# One copy step per output directory: executables built in parallel never write the same file.
function(cyvekyr_copy_runtime_dlls target_name)
    if(WIN32 AND (CYVEKYR_DEPENDENCIES_SHARED OR CYVEKYR_TRACE))
        string(MD5 cyv_dir_key "${CMAKE_CURRENT_BINARY_DIR}")
        set(cyv_copy_target "cyvekyr_runtime_dlls_${cyv_dir_key}")
        if(NOT TARGET ${cyv_copy_target})
            add_custom_target(${cyv_copy_target}
                COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:${target_name}>
                COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_RUNTIME_DLLS:${target_name}> $<TARGET_FILE_DIR:${target_name}>
                COMMAND_EXPAND_LISTS
                COMMENT "Copying shared runtime DLLs next to the executables")
            if(CYVEKYR_TRACE)
                add_dependencies(${cyv_copy_target} CyInsightLib::CyInsightLib)
            endif()
        endif()
        add_dependencies(${target_name} ${cyv_copy_target})
    endif()
endfunction()

function(cyvekyr_apply_sanitizer target_name)
    if(CYVEKYR_SANITIZE_ADDRESS AND TARGET ${target_name})
        if(MSVC)
            target_compile_options(${target_name} PRIVATE /fsanitize=address /Zi)
            target_link_options(${target_name} PRIVATE /DEBUG /INCREMENTAL:NO)
            # MSVC's ASan runtime DLL lives next to cl.exe: tests find it through PATH.
            get_filename_component(cyv_cl_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
            set(CYVEKYR_ASAN_RUNTIME_DIR "${cyv_cl_dir}" CACHE INTERNAL "")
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
target_link_libraries(CyVekyrCore PUBLIC Threads::Threads CySkalyr::CySkalyr)
cyvekyr_configure_simd(CyVekyrCore)
cyvekyr_apply_compiler_flags(CyVekyrCore)
cyvekyr_apply_sanitizer(CyVekyrCore)
cyvekyr_instrument(CyVekyrCore)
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
    cyvekyr_instrument(CyVekyrCyprismeBridge)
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
install(FILES third_party/CyInsightLib.LICENSE.txt DESTINATION ${CMAKE_INSTALL_DATADIR}/CyVekyr/licenses)
install(DIRECTORY Documentation DESTINATION ${CMAKE_INSTALL_DATADIR}/CyVekyr)

message(STATUS "CyVekyr ${PROJECT_VERSION}: SIMD sse2=${CYVEKYR_COMPILED_SSE2} avx2=${CYVEKYR_COMPILED_AVX2} "
               "avx512=${CYVEKYR_COMPILED_AVX512} neon=${CYVEKYR_COMPILED_NEON} deterministic=${CYVEKYR_DETERMINISTIC} "
               "cyprisme=${CYVEKYR_ENABLE_CYPRISME} trace=${CYVEKYR_TRACE} CySkalyr=${CySkalyr_VERSION} (${CYVEKYR_CYSKALYR_TYPE})")
