/**
 * @file gt32u2086_tim_core.h
 * @brief Shared GT32U2086 TIM/PWM channel register accessors and shared-timer ownership guard.
 * @details
 * Centralizes CH0/CH1 register lookup and exclusive channel ownership between
 * the TIM and PWM drivers so both modules cannot silently overwrite each other.
 * @internal
 */

#ifndef GT32U2086_TIM_CORE_H
#define GT32U2086_TIM_CORE_H

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include <stdint.h>

#include "mcu_device.h"
#include "neon_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
/** @brief Exclusive owner tag for each hardware channel of a shared timer instance. */
typedef enum {
    GT32U2086_TIM_OWNER_NONE = 0U,
    GT32U2086_TIM_OWNER_TIM = 1U,
    GT32U2086_TIM_OWNER_PWM = 2U,
} gt32u2086_tim_owner_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Claim exclusive ownership of a shared timer channel (TIM0/TIM1/TIM4..TIM7) for TIM or PWM.
 * @param[in] instance Timer register block (non-shared blocks return NEON_OK).
 * @param[in] channel Channel index (0 or 1).
 * @param[in] owner Requesting driver tag.
 * @return NEON_OK if claimed (or already owned by the same driver), NEON_BUSY if owned by the other driver,
 *         or NEON_INVALID_PARAM.
 */
neon_status_t gt32u2086_tim_claim(const TIM_TypeDef *instance, uint8_t channel, gt32u2086_tim_owner_t owner);

/**
 * @brief Release ownership of a shared timer channel held by the given driver.
 * @param[in] instance Timer register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] owner Releasing driver tag.
 */
void gt32u2086_tim_release(const TIM_TypeDef *instance, uint8_t channel, gt32u2086_tim_owner_t owner);

/*==================================================================================================
*                                         INLINE FUNCTIONS
==================================================================================================*/
/** @brief Return pointer to the channel prescaler register (`PRSC_CHx`). */
static inline volatile uint32_t *gt32u2086_tim_prsc_reg(TIM_TypeDef *instance, uint8_t channel) {
    return (channel == 1U) ? &instance->PRSC_CH1 : &instance->PRSC_CH0;
}

/** @brief Return pointer to the channel reload/period register (`CHL_CHx`). */
static inline volatile uint32_t *gt32u2086_tim_chl_reg(TIM_TypeDef *instance, uint8_t channel) {
    return (channel == 1U) ? &instance->CHL_CH1 : &instance->CHL_CH0;
}

/** @brief Return pointer to the channel live counter register (`CNT_CHx`). */
static inline const volatile uint32_t *gt32u2086_tim_cnt_reg(const TIM_TypeDef *instance, uint8_t channel) {
    return (channel == 1U) ? &instance->CNT_CH1 : &instance->CNT_CH0;
}

/** @brief Return pointer to the channel control register (`CTRL_CHx`). */
static inline volatile uint32_t *gt32u2086_tim_ctrl_reg(TIM_TypeDef *instance, uint8_t channel) {
    return (channel == 1U) ? &instance->CTRL_CH1 : &instance->CTRL_CH0;
}

/** @brief Return pointer to the channel interrupt-enable register (`INTR_EN_CHx`). */
static inline volatile uint32_t *gt32u2086_tim_intr_reg(TIM_TypeDef *instance, uint8_t channel) {
    return (channel == 1U) ? &instance->INTR_EN_CH1 : &instance->INTR_EN_CH0;
}

/** @brief Return pointer to the channel status register (`STT_CHx`). */
static inline const volatile uint32_t *gt32u2086_tim_stt_reg(const TIM_TypeDef *instance, uint8_t channel) {
    return (channel == 1U) ? &instance->STT_CH1 : &instance->STT_CH0;
}

/**
 * @brief Return pointer to compare register 1..4 (`CCR1_CHx`..`CCR4_CHx`) for a TIM0 channel.
 * @param[in] instance Timer register block.
 * @param[in] channel Channel index (0 or 1).
 * @param[in] compare_index Compare slot (1..4).
 * @return Pointer to the matching compare register.
 */
static inline volatile uint32_t *gt32u2086_tim_ccr_reg(TIM_TypeDef *instance, uint8_t channel, uint8_t compare_index) {
    if (channel == 1U) {
        switch (compare_index) {
            case 2U:
                return &instance->CCR2_CH1;
            case 3U:
                return &instance->CCR3_CH1;
            case 4U:
                return &instance->CCR4_CH1;
            default:
                return &instance->CCR1_CH1;
        }
    }
    switch (compare_index) {
        case 2U:
            return &instance->CCR2_CH0;
        case 3U:
            return &instance->CCR3_CH0;
        case 4U:
            return &instance->CCR4_CH0;
        default:
            return &instance->CCR1_CH0;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* GT32U2086_TIM_CORE_H */
