/**
 * @file neon_wdt.c
 * @brief GT32U2086 hardware watchdog driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "wdt/neon_wdt.h"
#include "crm/neon_crm.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define WDT_CR_EN_Msk (1UL << 0)
#define WDT_CR_RM_Pos 1U
#define WDT_CR_RM_Msk (1UL << WDT_CR_RM_Pos)
#define WDT_CR_RPL_Pos 2U
#define WDT_CR_RPL_Msk (0xFFUL << WDT_CR_RPL_Pos)
#define WDT_STAT_ISR_Msk (1UL << 0)
#define WDT_RESTART_KEY 0x76U
#define WDT_RPL_MAX (WDT_CR_RPL_Msk >> WDT_CR_RPL_Pos)

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_wdt_get_default_config */
void neon_wdt_get_default_config(neon_wdt_config_t *config) {
    if (config == NULL) {
        return;
    }
    config->timeout_range = 0xFFFFFFFFU;
    config->reset_pulse_length = 0U;
    config->response = NEON_WDT_RESPONSE_RESET;
}

/** @copydoc neon_wdt_init */
neon_status_t neon_wdt_init(WDT_TypeDef *instance, const neon_wdt_config_t *config) {
    if (instance != WDT || config == NULL || config->timeout_range == 0U ||
        config->reset_pulse_length > WDT_RPL_MAX ||
        (uint32_t)config->response > NEON_WDT_RESPONSE_INTERRUPT) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_WDT);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_WDT);
    }
    if (status != NEON_OK) {
        return status;
    }

    instance->TORR = config->timeout_range;
    instance->CR = WDT_CR_EN_Msk | (((uint32_t)config->response << WDT_CR_RM_Pos) & WDT_CR_RM_Msk) |
                   ((config->reset_pulse_length << WDT_CR_RPL_Pos) & WDT_CR_RPL_Msk);
    /* Restart after enabling so the newly loaded timeout_range latches cleanly. */
    instance->CRR = WDT_RESTART_KEY;
    return NEON_OK;
}

/** @copydoc neon_wdt_deinit */
neon_status_t neon_wdt_deinit(WDT_TypeDef *instance) {
    if (instance != WDT) {
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_WDT);
    if (status != NEON_OK) {
        return status;
    }
    return neon_crm_peripheral_clock_disable(NEON_CRM_PERIPHERAL_WDT);
}

/** @copydoc neon_wdt_refresh */
neon_status_t neon_wdt_refresh(WDT_TypeDef *instance) {
    if (instance != WDT) {
        return NEON_INVALID_PARAM;
    }
    instance->CRR = WDT_RESTART_KEY;
    return NEON_OK;
}

/** @copydoc neon_wdt_get_counter */
neon_status_t neon_wdt_get_counter(WDT_TypeDef *instance, uint32_t *counter) {
    if (instance != WDT || counter == NULL) {
        return NEON_INVALID_PARAM;
    }
    *counter = instance->CCVR;
    return NEON_OK;
}

/** @copydoc neon_wdt_is_interrupt_pending */
neon_status_t neon_wdt_is_interrupt_pending(WDT_TypeDef *instance, uint32_t *pending) {
    if (instance != WDT || pending == NULL) {
        return NEON_INVALID_PARAM;
    }
    *pending = ((instance->STAT & WDT_STAT_ISR_Msk) != 0U) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_wdt_clear_interrupt */
neon_status_t neon_wdt_clear_interrupt(WDT_TypeDef *instance) {
    if (instance != WDT) {
        return NEON_INVALID_PARAM;
    }
    (void)instance->EOI;
    return NEON_OK;
}
