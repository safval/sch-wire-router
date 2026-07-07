cmake_minimum_required(VERSION 3.16)
project(sch_wire_router LANGUAGES CXX VERSION 0.1.0)

# --- Options ---------------------------------------------------------------
option(SCHWIRE_BUILD_TESTS    "Build unit tests"       ON)
option(SCHWIRE_BUILD_EXAMPLES "Build example programs" ON)

# --- Library ---------------------------------------------------------------
# Pure, dependency-free C++17. No exceptions on platform APIs, no I/O in the core.
add_library(schwire
    src/Geometry.cpp
    src/Grid.cpp
    src/PathFinder.cpp
    src/Router.cpp
)
add_library(schwire::schwire ALIAS schwire)

target_include_directories(schwire
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_features(schwire PUBLIC cxx_std_17)

if(MSVC)
    target_compile_options(schwire PRIVATE /W4)
else()
    target_compile_options(schwire PRIVATE -Wall -Wextra -Wpedantic)
endif()

# --- Tests -----------------------------------------------------------------
if(SCHWIRE_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(SCHWIRE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()
