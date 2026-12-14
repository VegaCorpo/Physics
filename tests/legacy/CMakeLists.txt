cmake_minimum_required(VERSION 3.14)

project(orbital_physics_legacy_runner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23 CACHE STRING "C++ standard")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CPM_USE_LOCAL_PACKAGES ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

set(LEGACY_COMMON_DIR "" CACHE PATH "Checkout of Common matching the legacy module under test")
if(NOT EXISTS "${LEGACY_COMMON_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "LEGACY_COMMON_DIR=${LEGACY_COMMON_DIR} is not a Common checkout")
endif()

include(../cmake/CPM.cmake)
include("${CMAKE_CURRENT_SOURCE_DIR}/package-lock.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/../package-lock.cmake")

CPMGetPackage("EnTT")
CPMGetPackage("nlohmann_json")
add_subdirectory("${LEGACY_COMMON_DIR}" common EXCLUDE_FROM_ALL)

add_executable(physics_legacy_runner
    src/main.cpp
    src/Benchmark.cpp
    src/LegacyPlugin.cpp
    src/Options.cpp
    src/Report.cpp
    src/Scene.cpp
)

target_compile_options(physics_legacy_runner PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-O2 -Wall -Wextra>
)

target_link_libraries(physics_legacy_runner PRIVATE
    Common
    EnTT::EnTT
    nlohmann_json::nlohmann_json
    ${CMAKE_DL_LIBS}
)
