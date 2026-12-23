# Data-driven target configuration driven by mcu-description/devices/<TARGET>.yaml.
# Preserves per-device YAML codegen (device header, startup vector, linker script, SVD).
function(neon_mdf_configure_target TARGET_NAME)
  set(_yaml "${NEON_MDF_PATH}/mcu-description/devices/${TARGET_NAME}.yaml")
  if(NOT EXISTS "${_yaml}")
    message(FATAL_ERROR "Unsupported target '${TARGET_NAME}': missing ${_yaml}")
  endif()

  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  if(NOT DEFINED NEON_MDF_PROFILE)
    set(NEON_MDF_PROFILE normal)
  endif()

  set(_generated "${CMAKE_BINARY_DIR}/generated/${TARGET_NAME}")
  file(GLOB_RECURSE _generator_inputs CONFIGURE_DEPENDS
    "${NEON_MDF_PATH}/mcu-description/tools/*.py")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${_yaml}" ${_generator_inputs})

  execute_process(
    COMMAND ${Python3_EXECUTABLE} ${NEON_MDF_PATH}/mcu-description/tools/generate.py
            --device ${TARGET_NAME} --profile ${NEON_MDF_PROFILE} --output-dir "${_generated}"
    WORKING_DIRECTORY ${NEON_MDF_PATH}
    RESULT_VARIABLE _gen_result
    OUTPUT_VARIABLE _gen_output
    ERROR_VARIABLE _gen_error
  )
  if(NOT _gen_result EQUAL 0)
    message(FATAL_ERROR "Device generation failed:\n${_gen_output}${_gen_error}")
  endif()
  message(STATUS "[mcu-description] ${_gen_output}")

  # Extract target metadata directly from <TARGET>.yaml so new devices need no edits here.
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c
      "import yaml, sys; d=yaml.safe_load(open(sys.argv[1], encoding='utf-8')); cpu=d.get('cpu', {}); print(';'.join([str(d.get('family', d.get('device', ''))), str(d.get('arch', 'cortex-m')), str(cpu.get('core', 'cortex-m0')), 'ON' if cpu.get('fpu_present', False) else 'OFF']))"
      "${_yaml}"
    RESULT_VARIABLE _meta_result
    OUTPUT_VARIABLE _meta_out
    OUTPUT_STRIP_TRAILING_WHITESPACE
  )
  if(NOT _meta_result EQUAL 0)
    message(FATAL_ERROR "Failed to read device metadata from ${_yaml}")
  endif()
  list(GET _meta_out 0 _target_family)
  list(GET _meta_out 1 _target_arch)
  list(GET _meta_out 2 _target_core)
  list(GET _meta_out 3 _target_fpu)

  set(_device_target "neon_mdf_device_${TARGET_NAME}")
  add_library(${_device_target} STATIC
    "${_generated}/startup_${TARGET_NAME}.s"
  )
  target_include_directories(${_device_target} PUBLIC
    "${_generated}/include"
    "${NEON_MDF_PATH}/arch/include"
  )
  set_property(TARGET ${_device_target} PROPERTY NEON_MDF_GENERATED_DIR "${_generated}")

  if(_target_arch MATCHES "^cortex-m")
    set(_target_arch_family "cortex-m")
    include(${NEON_MDF_PATH}/cmake/arch/cortex-m.cmake)
    target_include_directories(${_device_target} PUBLIC
      "${NEON_MDF_PATH}/arch/CortexM/CMSIS/CMSIS_5/CMSIS/Core/Include"
    )
    neon_mdf_apply_cortex_m_arch(${_device_target} ${_target_core} ${_target_fpu})
  elseif(_target_arch MATCHES "^rv(32|64)" OR _target_arch STREQUAL "riscv")
    set(_target_arch_family "riscv")
    include(${NEON_MDF_PATH}/cmake/arch/riscv.cmake)
    neon_mdf_apply_riscv_arch(${_device_target} ${_target_core} ilp32)
  else()
    message(FATAL_ERROR "Unsupported architecture '${_target_arch}' in ${_yaml}")
  endif()

  string(TOLOWER "${_target_family}" _family_lower)
  set(_target_module "${NEON_MDF_PATH}/cmake/targets/${_family_lower}.cmake")
  if(EXISTS "${_target_module}")
    include("${_target_module}")
    if(COMMAND neon_mdf_target_configure_device)
      neon_mdf_target_configure_device(${_device_target} "${_generated}")
    endif()
  endif()

  set(NEON_MDF_DEVICE_TARGET ${_device_target} PARENT_SCOPE)
  set(NEON_MDF_LINKER_SCRIPT "${_generated}/${TARGET_NAME}_FLASH.ld" PARENT_SCOPE)
  set(NEON_MDF_TARGET_FAMILY "${_target_family}" PARENT_SCOPE)
  set(NEON_MDF_TARGET_${TARGET_NAME}_FAMILY "${_target_family}" PARENT_SCOPE)
  set(NEON_MDF_TARGET_ARCH "${_target_core}" PARENT_SCOPE)
  set(NEON_MDF_TARGET_ARCH_FAMILY "${_target_arch_family}" PARENT_SCOPE)
  set(NEON_MDF_TARGET_CORE "${_target_core}" PARENT_SCOPE)
  set(NEON_MDF_TARGET_FPU_PRESENT "${_target_fpu}" PARENT_SCOPE)
  set(NEON_MDF_TARGET_MODULE "${_target_module}" PARENT_SCOPE)
endfunction()
