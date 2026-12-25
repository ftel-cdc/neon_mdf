/**
 * @file neon.h
 * @brief Optional umbrella header including enabled NEON MDF driver modules.
 * @details
 * Reads Kconfig macros directly from sdkconfig.h so no target-specific
 * intermediate configuration header is required.
 */

#ifndef NEON_H
#define NEON_H

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#ifdef __has_include
#if __has_include("sdkconfig.h")
#include "sdkconfig.h"
#endif
#else
#include "sdkconfig.h"
#endif

#include "neon_types.h"
#include "gpio/neon_gpio.h"

#if defined(GT32U2086)
#include "crm/neon_crm.h"
#include "syscsr/neon_syscsr.h"
#endif

#if defined(CONFIG_NEON_MDF_DRIVER_FLASH)
#include "flash/neon_flash.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_UART)
#include "uart/neon_uart.h"
#if defined(CONFIG_NEON_MDF_CONSOLE)
#include "console/neon_console.h"
#endif
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_I2C)
#include "i2c/neon_i2c.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_CRC)
#include "crc/neon_crc.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_ADC)
#include "adc/neon_adc.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_DMA)
#include "dma/neon_dma.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_SPI)
#include "spi/neon_spi.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_PWM)
#include "pwm/neon_pwm.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_TIM)
#include "tim/neon_tim.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_RTC)
#include "rtc/neon_rtc.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_TRNG)
#include "trng/neon_trng.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_AES)
#include "aes/neon_aes.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_QSPI)
#include "qspi/neon_qspi.h"
#endif
#if defined(CONFIG_NEON_MDF_DRIVER_WDT)
#include "wdt/neon_wdt.h"
#endif

#endif /* NEON_H */
