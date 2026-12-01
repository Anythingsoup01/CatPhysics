# Bullet Physics 3 (bulletphysics/bullet3, a release tag): its three physics libraries from the
# unity sources it ships (not its top-level build: demos, GLUT, pybullet), statically inside.
set(BULLET_SRC ${CMAKE_CURRENT_SOURCE_DIR}/vendor/bullet3/src)
add_library(CatPhysicsBulletLibs STATIC
  ${BULLET_SRC}/btLinearMathAll.cpp
  ${BULLET_SRC}/btBulletCollisionAll.cpp
  ${BULLET_SRC}/btBulletDynamicsAll.cpp)
target_include_directories(CatPhysicsBulletLibs SYSTEM PUBLIC ${BULLET_SRC})
target_compile_options(CatPhysicsBulletLibs PRIVATE -w) # (its warnings aren't ours)
set_target_properties(CatPhysicsBulletLibs PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

catphysics_add_backend(Bullet
  DIMENSION 3
  DESCRIPTION "Bullet Physics 3: the long-standing open source 3D engine (Blender, many games)."
  SOURCES src/BulletBackend.cpp
  LINKS CatPhysicsBulletLibs)
