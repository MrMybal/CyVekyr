# CyVekyr examples (CYVEKYR_BUILD_EXAMPLES=ON).

foreach(example
        ThreeDomainsGroundSurfaceFlight
        HighSpeedPredictiveStreaming
        NaiveVsSharedMemoryExploration
        MassiveCrowd50kAgentsDemo)
    add_executable(${example} ${example}.cpp)
    target_link_libraries(${example} PRIVATE CyVekyr::CyVekyr)
    cyvekyr_apply_compiler_flags(${example})
endforeach()
