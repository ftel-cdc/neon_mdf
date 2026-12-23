# GT32U2086 target adapter: device sources, word-only SRAM policy, image and flash hooks.
include_guard(GLOBAL)
include(${NEON_MDF_PATH}/cmake/gt32u2086_image.cmake)

function(neon_mdf_target_configure_device device_target generated_dir)
  set(_device_root "${NEON_MDF_PATH}/arch/CortexM/CMSIS/Device/GT32U2086")
  target_sources(${device_target} PRIVATE
    "${_device_root}/Source/system_GT32U2086.c"
    "${_device_root}/Source/gt32u2086_runtime.c"
  )
  target_include_directories(${device_target} PUBLIC
    "${_device_root}/Include"
  )
  target_compile_definitions(${device_target} PUBLIC
    GT32U2086
    NEON_WORD_ONLY_SRAM
  )
  # GT32U2086 SRAM requires 32-bit word accesses. Debug adds -O2 alongside -g to prevent
  # stack-spilled narrow loads/stores; Release preserves CMake's -O3 -DNDEBUG flags.
  target_compile_options(${device_target} PUBLIC
    "$<$<AND:$<COMPILE_LANGUAGE:C,CXX>,$<CONFIG:Debug>>:-O2>"
    "$<$<COMPILE_LANGUAGE:C,CXX>:-fno-short-enums;-fno-builtin;-fno-tree-switch-conversion>"
  )
endfunction()

function(neon_mdf_target_link_executable name)
  # Force the word-only runtime __clzsi2 before scanning libgcc for arithmetic helpers.
  target_link_options(${name} PRIVATE "LINKER:-u,__clzsi2")
endfunction()

function(neon_mdf_target_package_executable name)
  neon_mdf_add_gt32u2086_image(${name})
endfunction()
