# Havok Physics: built only against a licensed Havok SDK (it isn't publicly downloadable).
#   cmake -DHAVOK_SDK_DIR=/path/to/HavokSDK ...      (or the HAVOK_SDK_DIR environment variable)
# The SDK's include/ and lib/ (its static libraries) are used from there.
set(HAVOK_SDK_DIR "$ENV{HAVOK_SDK_DIR}" CACHE PATH "A licensed Havok SDK (include/ and lib/)")
if(NOT HAVOK_SDK_DIR OR NOT EXISTS "${HAVOK_SDK_DIR}/include")
  message(STATUS "CatPhysics: Havok skipped (set HAVOK_SDK_DIR to a licensed Havok SDK to build it)")
  return()
endif()
file(GLOB HAVOK_LIBRARIES "${HAVOK_SDK_DIR}/lib/*.a" "${HAVOK_SDK_DIR}/lib/linux/*.a")
add_library(CatPhysicsHavokSDK INTERFACE)
target_include_directories(CatPhysicsHavokSDK SYSTEM INTERFACE "${HAVOK_SDK_DIR}/include" "${HAVOK_SDK_DIR}/Source")
target_link_libraries(CatPhysicsHavokSDK INTERFACE ${HAVOK_LIBRARIES})

catphysics_add_backend(Havok
  DIMENSION 3
  DESCRIPTION "Havok Physics (your licensed SDK)."
  SOURCES src/HavokBackend.cpp
  LINKS CatPhysicsHavokSDK)
