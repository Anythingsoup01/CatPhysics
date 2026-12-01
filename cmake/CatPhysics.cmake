# ---------------------------------------------------------------------------------------------
# catphysics_add_backend(<Name>
#   DIMENSION   2 | 3
#   DESCRIPTION "..."
#   SOURCES     src/...cpp
#   [LINKS      the engine's library target...])
#
# Builds <Name> as a shared library (<Name>.so) in CATPHYSICS_OUTPUT_DIR, with a manifest beside it
# (<Name>.physics) that CatEngine reads to find it. A backend implements CatPhysics/PhysicsAPI.h
# and needs nothing from CatEngine. -DCATPHYSICS_BUILD_<Name>=OFF leaves one out of the build.
# ---------------------------------------------------------------------------------------------
function(catphysics_add_backend name)
  cmake_parse_arguments(ARG "" "DIMENSION;DESCRIPTION" "SOURCES;LINKS" ${ARGN})
  set(target CatPhysics${name})
  add_library(${target} SHARED ${ARG_SOURCES})
  set_target_properties(${target} PROPERTIES
    CXX_STANDARD 20
    CXX_VISIBILITY_PRESET hidden # (only the two CATPHYSICS_EXPORT functions)
    VISIBILITY_INLINES_HIDDEN ON
    PREFIX ""
    OUTPUT_NAME ${name}
    LIBRARY_OUTPUT_DIRECTORY "${CATPHYSICS_OUTPUT_DIR}"
    RUNTIME_OUTPUT_DIRECTORY "${CATPHYSICS_OUTPUT_DIR}")
  target_link_libraries(${target} PRIVATE CatPhysicsAPI ${ARG_LINKS})
  file(GENERATE OUTPUT "${CATPHYSICS_OUTPUT_DIR}/${name}.physics" CONTENT
"Name=${name}
Dimension=${ARG_DIMENSION}
Description=${ARG_DESCRIPTION}
Library=$<TARGET_FILE_NAME:${target}>
")
  add_dependencies(CatPhysics ${target})
endfunction()
