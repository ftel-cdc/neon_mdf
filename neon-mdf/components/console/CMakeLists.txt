# Target-agnostic UART console backend (independently gated by CONFIG_NEON_MDF_CONSOLE).
target_include_directories(neon_mdf_driver PUBLIC ${CMAKE_CURRENT_LIST_DIR}/..)

if(CONFIG_NEON_MDF_CONSOLE AND CONFIG_NEON_MDF_DRIVER_UART)
  target_sources(neon_mdf_driver PRIVATE "${CMAKE_CURRENT_LIST_DIR}/neon_console.c")
endif()
