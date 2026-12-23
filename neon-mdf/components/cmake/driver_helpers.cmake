# Convention-based driver backend selector driven by NEON_MDF_TARGET_FAMILY.
# Resolves <driver_root>/<peripheral>/platform/<family_lower>/neon_<peripheral>.c
# automatically so adding a new MCU family requires no boilerplate CMake edits.
function(neon_mdf_driver_add_family_module)
  cmake_parse_arguments(ARG "REQUIRED" "TARGET;PERIPHERAL" "EXTRA_SOURCES" ${ARGN})

  if(NOT ARG_TARGET OR NOT ARG_PERIPHERAL)
    message(FATAL_ERROR "neon_mdf_driver_add_family_module: requires TARGET and PERIPHERAL")
  endif()

  if(DEFINED NEON_MDF_TARGET_FAMILY)
    set(_family "${NEON_MDF_TARGET_FAMILY}")
  else()
    set(_family "${NEON_MDF_TARGET_${NEON_MDF_TARGET}_FAMILY}")
  endif()
  string(TOLOWER "${_family}" _family_lower)

  set(_source "${CMAKE_CURRENT_LIST_DIR}/${ARG_PERIPHERAL}/platform/${_family_lower}/neon_${ARG_PERIPHERAL}.c")
  if(EXISTS "${_source}")
    target_sources(${ARG_TARGET} PRIVATE "${_source}" ${ARG_EXTRA_SOURCES})
    return()
  endif()

  if(ARG_REQUIRED)
    message(FATAL_ERROR
      "components/driver/${ARG_PERIPHERAL}: no implementation '${_source}' for family '${_family}'")
  endif()
endfunction()
