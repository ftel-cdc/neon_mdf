cmake_minimum_required(VERSION 3.25)
project(gt32u2086_flash_read_write C ASM)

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
if(NOT NEON_MDF_TARGET STREQUAL "GT32U2086")
  message(FATAL_ERROR "This example supports GT32U2086 only")
endif()

neon_mdf_add_executable(${PROJECT_NAME}
  Src/main.c
  Src/flash_read_write.c
)
target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/Inc)

# Reserve the scratch sector before the SDK linker script is processed.
target_link_options(${PROJECT_NAME} BEFORE PRIVATE
  -T${CMAKE_CURRENT_SOURCE_DIR}/flash_read_write.ld)
set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/flash_read_write.ld)
