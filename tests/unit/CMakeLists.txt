cmake_minimum_required(VERSION 3.14)

# White-box unit tests for the collision module and the gravitational softening.
#
# Unlike ../CMakeLists.txt (the black-box runner), this project compiles the
# module's Octree, Collider and Gravity sources directly: common::IPhysicsEngine
# does not expose the collision pairs nor the softening length, so the only way
# to verify them is to call physics::Collider::checkCollisions() and
# physics::forces::Gravity::apply() and compare their output with reference
# computations.
#
# PHYSICS_SOURCE_DIR points at the checkout of the module under test. Its
# package-lock.cmake decides which Common and Boost versions are used, exactly
# like the runner project.

project(orbital_physics_unit LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23 CACHE STRING "C++ standard")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CPM_USE_LOCAL_PACKAGES ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

set(PHYSICS_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH
    "Checkout of the physics module whose sources are compiled into the tests")

include(../cmake/CPM.cmake)

if(NOT EXISTS "${PHYSICS_SOURCE_DIR}/package-lock.cmake")
    message(FATAL_ERROR "PHYSICS_SOURCE_DIR=${PHYSICS_SOURCE_DIR} has no package-lock.cmake")
endif()
include("${PHYSICS_SOURCE_DIR}/package-lock.cmake")
include("${CMAKE_CURRENT_SOURCE_DIR}/package-lock.cmake")

CPMGetPackage("Common")
CPMGetPackage("Boost")
# Gravity runs its loop with std::execution::par_unseq, backed by TBB as in the module.
# TBB_STRICT turns its own warnings into errors, which newer compilers trip over.
set(TBB_STRICT OFF CACHE BOOL "" FORCE)
set(TBB_TEST OFF CACHE BOOL "" FORCE)
CPMGetPackage("TBB")
CPMGetPackage("GTest")

enable_testing()

add_executable(physics_unit_tests
    collider_test.cpp
    octree_test.cpp
    epsilon_test.cpp
    ${PHYSICS_SOURCE_DIR}/src/spatial/Octree.cpp
    ${PHYSICS_SOURCE_DIR}/src/collisions/collider.cpp
    ${PHYSICS_SOURCE_DIR}/src/forces/Gravity.cpp
)

if(EXISTS "${PHYSICS_SOURCE_DIR}/src/integration/Bodies.hpp")
    set(PHYSICS_UNIT_LAYOUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/layouts/common")
    target_sources(physics_unit_tests PRIVATE timestep_test.cpp)
else()
    set(PHYSICS_UNIT_LAYOUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/layouts/legacy")
endif()

if(EXISTS "${PHYSICS_SOURCE_DIR}/src/integration/TimeStep.cpp")
    target_sources(physics_unit_tests PRIVATE
        timestep_test.cpp
        ${PHYSICS_SOURCE_DIR}/src/integration/TimeStep.cpp
    )
endif()

if(EXISTS "${PHYSICS_SOURCE_DIR}/src/integration/Pefrl.cpp")
    target_sources(physics_unit_tests PRIVATE
        integrator_test.cpp
        ${PHYSICS_SOURCE_DIR}/src/integration/Motion.cpp
        ${PHYSICS_SOURCE_DIR}/src/integration/Verlet.cpp
        ${PHYSICS_SOURCE_DIR}/src/integration/Pefrl.cpp
        ${PHYSICS_SOURCE_DIR}/src/integration/IntegratorCatalog.cpp
    )
endif()

target_compile_options(physics_unit_tests PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>
)

target_include_directories(physics_unit_tests PRIVATE
    ${PHYSICS_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PHYSICS_UNIT_LAYOUT_DIR}
)

target_link_libraries(physics_unit_tests PRIVATE
    Common
    Boost::align
    Boost::iterator
    TBB::tbb
    GTest::gtest_main
)

include(GoogleTest)
gtest_discover_tests(physics_unit_tests)
