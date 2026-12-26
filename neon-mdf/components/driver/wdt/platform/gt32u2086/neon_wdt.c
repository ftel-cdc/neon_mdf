/**
 * @file neon_wdt.c
 * @brief GT32U2086 hardware watchdog driver implementation.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "wdt/neon_wdt.h"
#include "crm/neon_crm.h"
#include "neon_arch.h"
#include <stddef.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define WDT_RESTART_KEY 0x76UL
#define WDT_RPL_MAX (WDT_CR_RPL_Msk >> WDT_CR_RPL_Pos)
#define WDT_CR_FIELDS_MASK (WDT_CR_EN_Msk | WDT_CR_RM_Msk | WDT_CR_RPL_Msk | WDT_CR_DEBUG_Msk)

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_wdt_get_default_config */
void neon_wdt_get_default_config(neon_wdt_config_t *config) {
    if (config == NULL) {
        return;
    }

    config->timeout_range = 0xFFFFFFFFUL;
    config->reset_pulse_length = 0UL;
    config->response = NEON_WDT_RESPONSE_RESET;
    config->pause_on_debug = 0U;
}

/** @copydoc neon_wdt_init */
neon_status_t neon_wdt_init(WDT_TypeDef *instance, const neon_wdt_config_t *config) {
    if ((instance != WDT) || (config == NULL) || (config->timeout_range == 0UL) ||
        (config->reset_pulse_length > WDT_RPL_MAX) ||
        ((uint32_t)config->response > (uint32_t)NEON_WDT_RESPONSE_INTERRUPT) || (config->pause_on_debug > 1U)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = neon_crm_peripheral_clock_enable(NEON_CRM_PERIPHERAL_WDT);
    if (status == NEON_OK) {
        status = neon_crm_peripheral_reset(NEON_CRM_PERIPHERAL_WDT);
    }
    if (status != NEON_OK) {
        return status;
    }

    uint32_t cr = (((uint32_t)config->response << WDT_CR_RM_Pos) & WDT_CR_RM_Msk) |
                  ((config->reset_pulse_length << WDT_CR_RPL_Pos) & WDT_CR_RPL_Msk) |
                  ((config->pause_on_debug != 0U) ? WDT_CR_DEBUG_Msk : 0UL);

    /* Per TRM Table 11-6 Steps 2-5: load TORR, write CR with EN=0 (preserving reserved bits),
     * kick CRR=0x76 to latch the preset before enabling, then set CR.EN=1 atomically under IRQ mask. */
    uint32_t primask = neon_irq_save();
    uint32_t cr_base = instance->CR & ~WDT_CR_FIELDS_MASK;
    instance->TORR = config->timeout_range;
    instance->CR = cr_base | cr;
    instance->CRR = WDT_RESTART_KEY;
    instance->CR = cr_base | cr | WDT_CR_EN_Msk;
    neon_irq_restore(primask);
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
    if ((instance != WDT) || (counter == NULL)) {
        return NEON_INVALID_PARAM;
    }

    *counter = instance->CCVR;
    return NEON_OK;
}

/** @copydoc neon_wdt_is_interrupt_pending */
neon_status_t neon_wdt_is_interrupt_pending(WDT_TypeDef *instance, uint32_t *pending) {
    if ((instance != WDT) || (pending == NULL)) {
        return NEON_INVALID_PARAM;
    }

    *pending = ((instance->STAT & WDT_STAT_ISR_Msk) != 0UL) ? 1U : 0U;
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

/** @copydoc neon_wdt_get_clock_status */
neon_status_t neon_wdt_get_clock_status(WDT_TypeDef *instance, neon_wdt_clock_status_t *status) {
    if ((instance != WDT) || (status == NULL)) {
        return NEON_INVALID_PARAM;
    }

    uint32_t raw = instance->CLKS;
    status->clock_failure = ((raw & WDT_CLKS_CLK_FAILURE_Msk) != 0UL) ? 1U : 0U;
    status->failed_address = (raw & WDT_CLKS_ADDR_FAILURE_Msk) >> WDT_CLKS_ADDR_FAILURE_Pos;
    status->failed_command = ((raw & WDT_CLKS_CMD_FAILURE_Msk) != 0UL) ? 1U : 0U;
    status->raw_value = raw;
    return NEON_OK;
}
