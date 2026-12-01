# CyVekyr SIMD per-source-file configuration (never a global -march=native, never fast-math).

function(cyvekyr_configure_simd target_name)
    if(MSVC AND CMAKE_CXX_COMPILER_ARCHITECTURE_ID)
        string(TOLOWER "${CMAKE_CXX_COMPILER_ARCHITECTURE_ID}" cyv_processor)
    else()
        string(TOLOWER "${CMAKE_SYSTEM_PROCESSOR}" cyv_processor)
    endif()

    set(cyv_sse2 0)
    set(cyv_avx2 0)
    set(cyv_avx512 0)
    set(cyv_neon 0)

    target_sources(${target_name} PRIVATE
        src/simd/Scalar.cpp
        src/simd/SimdDispatch.cpp
    )

    if(CYVEKYR_ENABLE_SIMD)
        if(cyv_processor MATCHES "^(amd64|x86_64|x64|x86|i[3-6]86)$")
            set(cyv_sse2 1)
            set(cyv_avx2 1)
            target_sources(${target_name} PRIVATE src/simd/Sse2.cpp src/simd/Avx2.cpp)
            if(MSVC)
                set_source_files_properties(src/simd/Avx2.cpp PROPERTIES COMPILE_OPTIONS "/arch:AVX2")
                if(CMAKE_SIZEOF_VOID_P EQUAL 4)
                    set_source_files_properties(src/simd/Sse2.cpp PROPERTIES COMPILE_OPTIONS "/arch:SSE2")
                endif()
            else()
                set_source_files_properties(src/simd/Sse2.cpp PROPERTIES COMPILE_OPTIONS "-msse2")
                set_source_files_properties(src/simd/Avx2.cpp PROPERTIES COMPILE_OPTIONS "-mavx2;-mno-fma")
            endif()
            if(CYVEKYR_ENABLE_AVX512 AND CMAKE_SIZEOF_VOID_P EQUAL 8)
                set(cyv_avx512 1)
                target_sources(${target_name} PRIVATE src/simd/Avx512.cpp)
                if(MSVC)
                    set_source_files_properties(src/simd/Avx512.cpp PROPERTIES COMPILE_OPTIONS "/arch:AVX512")
                elseif(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
                    # Clang makes AVX-512F depend on FMA: -mno-fma would turn AVX-512 off again.
                    # No contraction instead: the kernels never call an fma intrinsic.
                    set_source_files_properties(src/simd/Avx512.cpp PROPERTIES
                        COMPILE_OPTIONS "-mavx512f;-mavx512dq;-mavx512cd;-mavx512bw;-mavx512vl;-ffp-contract=off")
                else()
                    set_source_files_properties(src/simd/Avx512.cpp PROPERTIES
                        COMPILE_OPTIONS "-mavx512f;-mavx512dq;-mavx512cd;-mavx512bw;-mavx512vl;-mno-fma")
                endif()
            endif()
        elseif(cyv_processor MATCHES "^(arm64|aarch64)$")
            set(cyv_neon 1)
            target_sources(${target_name} PRIVATE src/simd/Neon.cpp)
        endif()
    endif()

    target_compile_definitions(${target_name} PRIVATE
        CYVEKYR_HAS_SSE2=${cyv_sse2}
        CYVEKYR_HAS_AVX2=${cyv_avx2}
        CYVEKYR_HAS_AVX512=${cyv_avx512}
        CYVEKYR_HAS_NEON=${cyv_neon}
    )

    set(CYVEKYR_COMPILED_SSE2 ${cyv_sse2} PARENT_SCOPE)
    set(CYVEKYR_COMPILED_AVX2 ${cyv_avx2} PARENT_SCOPE)
    set(CYVEKYR_COMPILED_AVX512 ${cyv_avx512} PARENT_SCOPE)
    set(CYVEKYR_COMPILED_NEON ${cyv_neon} PARENT_SCOPE)
endfunction()
