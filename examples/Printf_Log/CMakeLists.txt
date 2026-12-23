cmake_minimum_required(VERSION 3.25)
project(printf_log C ASM)

if(NOT NEON_MDF_PATH)
  if(DEFINED ENV{NEON_MDF_PATH})
    set(NEON_MDF_PATH "$ENV{NEON_MDF_PATH}")
  else()
    get_filename_component(NEON_MDF_PATH "${CMAKE_CURRENT_LIST_DIR}/../../neon-mdf" ABSOLUTE)
  endif()
endif()
include(${NEON_MDF_PATH}/tools/cmake/project.cmake)

# Default to a 10 MHz external FPGA clock. Set 0 to use normal SDK SystemInit clock policy.
set(NEON_PRINTF_FIXED_CLOCK_HZ "10000000" CACHE STRING "Fixed FPGA clock Hz; 0 for normal clock setup")
if(NOT NEON_PRINTF_FIXED_CLOCK_HZ STREQUAL "0")
  target_compile_definitions(${NEON_MDF_DEVICE_TARGET} PUBLIC
    GT32U2086_FPGA_FIXED_CLOCK_HZ=${NEON_PRINTF_FIXED_CLOCK_HZ}UL)
endif()

neon_mdf_add_executable(printf_log Src/main.c)
