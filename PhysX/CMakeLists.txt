# NVIDIA PhysX 5 (NVIDIA-Omniverse/PhysX, a release tag): its SDK as static, CPU-only libraries
# (no CUDA, snippets or PVD runtime), statically inside the backend.
set(PX_GENERATE_GPU_PROJECTS OFF CACHE BOOL "" FORCE)
set(PX_GENERATE_STATIC_LIBRARIES ON CACHE BOOL "" FORCE)
set(PX_BUILDSNIPPETS OFF CACHE BOOL "" FORCE)
set(PX_BUILDPVDRUNTIME OFF CACHE BOOL "" FORCE)
set(PX_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(vendor/PhysX/physx EXCLUDE_FROM_ALL)

catphysics_add_backend(PhysX
  DIMENSION 3
  DESCRIPTION "NVIDIA PhysX 5: the 3D engine behind Unity and Unreal 4 (CPU)."
  SOURCES src/PhysXBackend.cpp
  LINKS PhysXExtensions PhysXCooking PhysX PhysXPvdSDK PhysXCommon PhysXFoundation)
