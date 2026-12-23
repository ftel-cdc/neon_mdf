# Target-agnostic console integration; compiled whenever UART driver is enabled.
target_include_directories(neon_mdf_driver PUBLIC ${CMAKE_CURRENT_LIST_DIR}/..)

if(CONFIG_NEON_MDF_DRIVER_UART)
  if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/neon_console.c")
    target_sources(neon_mdf_driver PRIVATE "${CMAKE_CURRENT_LIST_DIR}/neon_console.c")
  else()
    string(TOLOWER "${NEON_MDF_TARGET_FAMILY}" _family_lower)
    set(_console_src "${CMAKE_CURRENT_LIST_DIR}/platform/${_family_lower}/neon_console.c")
    if(EXISTS "${_console_src}")
      target_sources(neon_mdf_driver PRIVATE "${_console_src}")
    endif()
  endif()
endif()
