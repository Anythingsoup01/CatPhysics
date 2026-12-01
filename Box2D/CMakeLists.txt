# Box2D v3 (erincatto/box2d, a release tag), statically inside the backend.
set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
set(BOX2D_VALIDATE OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS_SAVED ${BUILD_SHARED_LIBS})
set(BUILD_SHARED_LIBS OFF)
add_subdirectory(vendor/box2d EXCLUDE_FROM_ALL)
set(BUILD_SHARED_LIBS ${BUILD_SHARED_LIBS_SAVED})

catphysics_add_backend(Box2D
  DIMENSION 2
  DESCRIPTION "Box2D v3: fast, robust 2D rigid bodies."
  SOURCES src/Box2DBackend.cpp
  LINKS box2d)
