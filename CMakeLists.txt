# CatPhysics: physics engines behind one interface (include/CatPhysics/PhysicsAPI.h), each a
# shared library CatEngine loads, so a project can pick (and a game switch) its 2D and 3D engine.
cmake_minimum_required(VERSION 3.24)
if(NOT DEFINED CATPHYSICS_OUTPUT_DIR)
  set(CATPHYSICS_OUTPUT_DIR "${CMAKE_BINARY_DIR}/Physics")
endif()
set(CMAKE_POSITION_INDEPENDENT_CODE ON) # (the engines are static libraries inside shared ones)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/CatPhysics.cmake)

# The interface: what backends implement and the engine (and scripts) use.
add_library(CatPhysicsAPI INTERFACE)
target_include_directories(CatPhysicsAPI INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(CatPhysicsAPI INTERFACE cxx_std_20)

add_custom_target(CatPhysics) # builds every backend

option(CATPHYSICS_BUILD_Box2D "Build the Box2D (2D) backend" ON)
if(CATPHYSICS_BUILD_Box2D)
  add_subdirectory(Box2D)
endif()
option(CATPHYSICS_BUILD_Jolt "Build the Jolt (3D) backend" ON)
if(CATPHYSICS_BUILD_Jolt)
  add_subdirectory(Jolt)
endif()
option(CATPHYSICS_BUILD_Bullet "Build the Bullet (3D) backend" ON)
if(CATPHYSICS_BUILD_Bullet)
  add_subdirectory(Bullet)
endif()
option(CATPHYSICS_BUILD_PhysX "Build the PhysX (3D) backend" ON)
if(CATPHYSICS_BUILD_PhysX)
  add_subdirectory(PhysX)
endif()
add_subdirectory(Havok) # (only with HAVOK_SDK_DIR: a licensed SDK)

# CatPhysicsTest <backend.so>: the same checks for every backend.
option(CATPHYSICS_BUILD_TESTS "Build CatPhysicsTest" ON)
if(CATPHYSICS_BUILD_TESTS)
  add_executable(CatPhysicsTest tests/BackendTest.cpp)
  target_link_libraries(CatPhysicsTest PRIVATE CatPhysicsAPI ${CMAKE_DL_LIBS})
  set_target_properties(CatPhysicsTest PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CATPHYSICS_OUTPUT_DIR}")
endif()
