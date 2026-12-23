# Driver layer: target-agnostic headers paired with per-family backend implementations.
# Each peripheral implementation lives at <peripheral>/platform/<family>/neon_<peripheral>.c.

add_library(neon_mdf_driver STATIC)

target_include_directories(neon_mdf_driver PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
)

# Inherit device headers, arch flags, and Kconfig definitions.
target_link_libraries(neon_mdf_driver PUBLIC ${NEON_MDF_DEVICE_TARGET} neon_mdf_kconfig)

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/driver_helpers.cmake)

# Always-compiled core/platform drivers (silently skipped if a family does not implement them).
foreach(_p crm syscsr gpio)
  neon_mdf_driver_add_family_module(TARGET neon_mdf_driver PERIPHERAL ${_p})
endforeach()

# Kconfig-gated peripheral drivers (REQUIRED when explicitly enabled in sdkconfig).
foreach(_p flash uart i2c crc adc dma spi pwm tim rtc trng aes qspi wdt)
  string(TOUPPER "${_p}" _p_upper)
  if(CONFIG_NEON_MDF_DRIVER_${_p_upper})
    neon_mdf_driver_add_family_module(TARGET neon_mdf_driver PERIPHERAL ${_p} REQUIRED)
  endif()
endforeach()

# Shared TIM0 channel core used by both TIM and PWM backends on GT32U2086.
if((CONFIG_NEON_MDF_DRIVER_TIM OR CONFIG_NEON_MDF_DRIVER_PWM) AND NEON_MDF_TARGET_FAMILY STREQUAL "GT32U2086")
  target_sources(neon_mdf_driver PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/tim/platform/gt32u2086/gt32u2086_tim_core.c"
  )
endif()
