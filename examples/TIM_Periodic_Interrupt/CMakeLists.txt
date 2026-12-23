cmake_minimum_required(VERSION 3.25)
project(gt32u2086_tim_periodic_interrupt C ASM)

if(NOT NEON_MDF_PATH)
  if(DEFINED ENV{NEON_MDF_PATH})
    set(NEON_MDF_PATH "$ENV{NEON_MDF_PATH}")
  else()
    get_filename_component(NEON_MDF_PATH "${CMAKE_CURRENT_LIST_DIR}/../../neon-mdf" ABSOLUTE)
  endif()
endif()

include(${NEON_MDF_PATH}/tools/cmake/project.cmake)

include(${CMAKE_BINARY_DIR}/config/sdkconfig.cmake)
if(NOT CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ EQUAL 0)
  target_compile_definitions(${NEON_MDF_DEVICE_TARGET} PUBLIC
    GT32U2086_FPGA_FIXED_CLOCK_HZ=${CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ}UL)
endif()

neon_mdf_add_executable(${PROJECT_NAME}
  Src/main.c
  Src/tim_periodic_interrupt.c
)
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/Inc)
