cmake_minimum_required(VERSION 3.25)

project(mp68KEmu LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set_property(GLOBAL PROPERTY USE_FOLDERS ON)

set(MP68K_HEADERS
    include/m68k/bus.hpp
    include/m68k/cpu.hpp
    include/m68k/disassembler.hpp
    include/m68k/registers.hpp
    include/m68k/types.hpp
)

set(MP68K_SOURCES
    src/bus.cpp
    src/cpu.cpp
    src/disassembler.cpp
    src/ops_arith.cpp
    src/ops_branch.cpp
    src/ops_data.cpp
    src/ops_logic.cpp
)

add_library(mp68k_core STATIC
    ${MP68K_HEADERS}
    ${MP68K_SOURCES}
)

target_include_directories(mp68k_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

function(m68k_configure_target target_name)
    target_compile_features(${target_name} PUBLIC cxx_std_23)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE
            /std:c++23
            /W4
            /permissive-
            /Zc:__cplusplus
            /EHsc
            /utf-8
            /D_CRT_SECURE_NO_WARNINGS
            $<$<CONFIG:Release>:/GL>
        )
        get_target_property(_target_type ${target_name} TYPE)
        if(_target_type STREQUAL "STATIC_LIBRARY")
            set_property(TARGET ${target_name} APPEND_STRING PROPERTY STATIC_LIBRARY_OPTIONS_RELEASE " /LTCG")
        else()
            target_link_options(${target_name} PRIVATE $<$<CONFIG:Release>:/LTCG>)
        endif()
    else()
        target_compile_options(${target_name} PRIVATE
            -Wall
            -Wextra
            -Wpedantic
        )
    endif()
endfunction()

m68k_configure_target(mp68k_core)

source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/include PREFIX "Header Files" FILES ${MP68K_HEADERS})
source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/src PREFIX "Source Files" FILES ${MP68K_SOURCES})

add_executable(mp68k_emu
    src/main.cpp
)
target_link_libraries(mp68k_emu PRIVATE mp68k_core)
m68k_configure_target(mp68k_emu)

enable_testing()

set(MP68K_TEST_FILES
    tests/test_harness.hpp
    tests/test_main.cpp
    tests/test_core.cpp
    tests/test_ops.cpp
    tests/test_programs.cpp
)

add_executable(mp68k_emu_tests
    ${MP68K_TEST_FILES}
)
target_link_libraries(mp68k_emu_tests PRIVATE mp68k_core)
m68k_configure_target(mp68k_emu_tests)
source_group(TREE ${CMAKE_CURRENT_SOURCE_DIR}/tests PREFIX "Test Files" FILES ${MP68K_TEST_FILES})

add_test(NAME mp68k_emu_tests COMMAND mp68k_emu_tests)

set_property(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY VS_STARTUP_PROJECT mp68k_emu)
