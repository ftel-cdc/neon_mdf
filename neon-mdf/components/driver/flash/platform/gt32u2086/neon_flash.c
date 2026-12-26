/**
 * @file neon_flash.c
 * @brief GT32U2086 internal Flash controller driver implementation.
 * @details
 * The main Flash array and NVR slots are memory-mapped: aligned 32-bit stores
 * program bits from 1 to 0, while INIT, sector erase, chip erase, and NVR slot
 * protection use the command registers at FLASH_CTRL + 0x60..0x6C (TRM Chapter 4).
 * All functions reachable during programming, erasing, or timing updates reside
 * in SRAM (NEON_RAMFUNC) so no Flash instruction fetches occur while busy.
 */

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "flash/neon_flash.h"
#include "neon_arch.h"
#include <stddef.h>
#include <stdint.h>

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#define FLASH_REG32(address) (*(volatile uint32_t *)(uintptr_t)(address))

#define FLASH_CMD_OPCODE_FIELD(op) (((uint32_t)(op) << FLASH_COMMAND_CMD_OPCODE_Pos) & FLASH_COMMAND_CMD_OPCODE_Msk)
#define FLASH_OP_INIT 1U
#define FLASH_OP_SECTOR_ERASE 2U
#define FLASH_OP_CHIP_ERASE 3U
#define FLASH_CLOCK_LOW_MAX_HZ 20000000UL
#define FLASH_CLOCK_MAX_HZ 60000000UL

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/
static neon_flash_state_t g_flash_state = NEON_FLASH_STATE_RESET;
static uint32_t g_flash_error = NEON_FLASH_ERROR_NONE;
static neon_flash_config_t g_flash_config = {NEON_FLASH_DEFAULT_TIMEOUT, 1U};

/*==================================================================================================
*                                   PRIVATE FUNCTION PROTOTYPES
==================================================================================================*/
static NEON_RAMFUNC int flash_range_valid(uint32_t address, uint32_t base, uint32_t total_size, uint32_t size);
static NEON_RAMFUNC neon_status_t flash_timeout(void);
static NEON_RAMFUNC neon_status_t flash_wait_command_complete(uint32_t done_mask);
static NEON_RAMFUNC neon_status_t flash_ensure_initialized(void);
static NEON_RAMFUNC neon_status_t flash_run_command_locked(uint32_t opcode, uint32_t done_mask,
                                                           neon_flash_state_t busy_state);
static NEON_RAMFUNC neon_status_t flash_program_word_locked(uint32_t address, uint32_t data);

/*==================================================================================================
*                                         GLOBAL FUNCTIONS
==================================================================================================*/

/** @copydoc neon_flash_get_default_config */
void neon_flash_get_default_config(neon_flash_config_t *config) {
    if (config != NULL) {
        config->operation_timeout_polls = NEON_FLASH_DEFAULT_TIMEOUT;
        config->verify_after_write = 1U;
    }
}

/** @copydoc neon_flash_init */
NEON_RAMFUNC neon_status_t neon_flash_init(const neon_flash_config_t *config) {
    if ((config == NULL) || (config->operation_timeout_polls == 0U) || (config->verify_after_write > 1U)) {
        return NEON_INVALID_PARAM;
    }
    if ((g_flash_state == NEON_FLASH_STATE_BUSY_PROGRAM) || (g_flash_state == NEON_FLASH_STATE_BUSY_ERASE) ||
        (g_flash_state == NEON_FLASH_STATE_BUSY_COMMAND)) {
        return NEON_BUSY;
    }
    if (g_flash_state == NEON_FLASH_STATE_ERROR) {
        return NEON_ERROR;
    }

    /* Enable Flash clock and release reset directly from SRAM (never call Flash-resident CRM code). */
    uint32_t primask = neon_irq_save();
    CRM->CLK_GATE_0 |= CRM_CLK_GATE_0_FLASH_CLK_EN_Msk;
    (void)CRM->CLK_GATE_0;
    CRM->SW_RST_N_0 |= CRM_SW_RST_N_0_FLASH_CLK_SWRST_Msk;
    (void)CRM->SW_RST_N_0;
    neon_dsb();

    g_flash_config = *config;
    g_flash_error = NEON_FLASH_ERROR_NONE;

    /* Per TRM §4.4.5: wait for BUSY, COMMAND.START, and SLOT_COMMAND.START to clear first. */
    neon_status_t status = flash_wait_command_complete(0U);
    if ((status == NEON_OK) && ((FLASH_CTRL->STATUS & FLASH_STATUS_INIT_DONE_Msk) == 0U)) {
        status = flash_run_command_locked(FLASH_OP_INIT, FLASH_STATUS_INIT_DONE_Msk, NEON_FLASH_STATE_BUSY_COMMAND);
    }

    if (status == NEON_OK) {
        g_flash_state = NEON_FLASH_STATE_READY;
    }
    neon_irq_restore(primask);
    return status;
}

/** @copydoc neon_flash_deinit */
neon_status_t neon_flash_deinit(void) {
    if ((g_flash_state == NEON_FLASH_STATE_BUSY_PROGRAM) || (g_flash_state == NEON_FLASH_STATE_BUSY_ERASE) ||
        (g_flash_state == NEON_FLASH_STATE_BUSY_COMMAND)) {
        return NEON_BUSY;
    }
    g_flash_state = NEON_FLASH_STATE_RESET;
    g_flash_error = NEON_FLASH_ERROR_NONE;
    neon_flash_get_default_config(&g_flash_config);
    return NEON_OK;
}

/** @copydoc neon_flash_get_config */
neon_status_t neon_flash_get_config(neon_flash_config_t *config) {
    if (config == NULL) {
        return NEON_INVALID_PARAM;
    }
    *config = g_flash_config;
    return NEON_OK;
}

/** @copydoc neon_flash_configure_timing_for_clock */
NEON_RAMFUNC neon_status_t neon_flash_configure_timing_for_clock(uint32_t sysclk_hz) {
    if ((sysclk_hz == 0UL) || (sysclk_hz > FLASH_CLOCK_MAX_HZ)) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t primask = neon_irq_save();
    status = flash_wait_command_complete(0U);
    if (status != NEON_OK) {
        neon_irq_restore(primask);
        return status;
    }

    /* Apply TRM Table 4-11 defaults from SRAM literal pool (zero Flash .rodata fetches):
     * SET0 profile for <= 20 MHz, SET1 profile for > 20..60 MHz. */
    if (sysclk_hz <= FLASH_CLOCK_LOW_MAX_HZ) {
        FLASH_CTRL->SET0_RD_TIMING = 0x00002224UL;
        FLASH_CTRL->SET0_CFG_TIMING = 0x00000222UL;
        FLASH_CTRL->SET0_PROG_TIMING0 = 0x0078008AUL;
        FLASH_CTRL->SET0_PROG_TIMING1 = 0x0222008FUL;
        FLASH_CTRL->SET0_PROG_TIMING2 = 0x0000F803UL;
        FLASH_CTRL->SET0_ERASE_TIMING0 = 0x00000003UL;
        FLASH_CTRL->SET0_SECTOR_ERASE_TIMING = 0x26B182B8UL;
        FLASH_CTRL->SET0_CHIP_RCV = 0x00001356UL;
        FLASH_CTRL->SET0_CHIP_ERASE = 0x000BBFD0UL;
        FLASH_CTRL->SET0_DPSTB_TIMING = 0x00000050UL;

        FLASH_CTRL->SET1_RD_TIMING = 0x00002224UL;
        FLASH_CTRL->SET1_CFG_TIMING = 0x00000222UL;
        FLASH_CTRL->SET1_PROG_TIMING0 = 0x0078008AUL;
        FLASH_CTRL->SET1_PROG_TIMING1 = 0x0222008FUL;
        FLASH_CTRL->SET1_PROG_TIMING2 = 0x0000F803UL;
        FLASH_CTRL->SET1_ERASE_TIMING0 = 0x00000003UL;
        FLASH_CTRL->SET1_SECTOR_ERASE_TIMING = 0x26B182B8UL;
        FLASH_CTRL->SET1_CHIP_RCV = 0x00001356UL;
        FLASH_CTRL->SET1_CHIP_ERASE = 0x000BBFD0UL;
        FLASH_CTRL->SET1_DPSTB_TIMING = 0x00000050UL;
    } else {
        FLASH_CTRL->SET0_RD_TIMING = 0x00003334UL;
        FLASH_CTRL->SET0_CFG_TIMING = 0x00000444UL;
        FLASH_CTRL->SET0_PROG_TIMING0 = 0x01E001F4UL;
        FLASH_CTRL->SET0_PROG_TIMING1 = 0x02220208UL;
        FLASH_CTRL->SET0_PROG_TIMING2 = 0x00038409UL;
        FLASH_CTRL->SET0_ERASE_TIMING0 = 0x00000009UL;
        FLASH_CTRL->SET0_SECTOR_ERASE_TIMING = 0x8CA57E40UL;
        FLASH_CTRL->SET0_CHIP_RCV = 0x00004650UL;
        FLASH_CTRL->SET0_CHIP_ERASE = 0x002AB980UL;
        FLASH_CTRL->SET0_DPSTB_TIMING = 0x00000122UL;

        FLASH_CTRL->SET1_RD_TIMING = 0x00003334UL;
        FLASH_CTRL->SET1_CFG_TIMING = 0x00000444UL;
        FLASH_CTRL->SET1_PROG_TIMING0 = 0x01E001F4UL;
        FLASH_CTRL->SET1_PROG_TIMING1 = 0x02220208UL;
        FLASH_CTRL->SET1_PROG_TIMING2 = 0x00038409UL;
        FLASH_CTRL->SET1_ERASE_TIMING0 = 0x00000009UL;
        FLASH_CTRL->SET1_SECTOR_ERASE_TIMING = 0x8CA57E40UL;
        FLASH_CTRL->SET1_CHIP_RCV = 0x00004650UL;
        FLASH_CTRL->SET1_CHIP_ERASE = 0x002AB980UL;
        FLASH_CTRL->SET1_DPSTB_TIMING = 0x00000122UL;
    }

    neon_dsb();
    neon_isb();
    neon_irq_restore(primask);
    return NEON_OK;
}

/** @copydoc neon_flash_clear_error */
neon_status_t neon_flash_clear_error(void) {
    if ((FLASH_CTRL->STATUS & FLASH_STATUS_BUSY_Msk) != 0U) {
        return NEON_BUSY;
    }
    /* Disarm any stale START bits after a rejected or timed-out command. */
    FLASH_CTRL->COMMAND = 0U;
    FLASH_CTRL->SLOT_COMMAND = 0U;
    g_flash_error = NEON_FLASH_ERROR_NONE;
    g_flash_state =
        ((FLASH_CTRL->STATUS & FLASH_STATUS_INIT_DONE_Msk) != 0U) ? NEON_FLASH_STATE_READY : NEON_FLASH_STATE_RESET;
    return NEON_OK;
}

/** @copydoc neon_flash_get_state */
neon_flash_state_t neon_flash_get_state(void) {
    return g_flash_state;
}

/** @copydoc neon_flash_get_error */
uint32_t neon_flash_get_error(void) {
    return g_flash_error;
}

/** @copydoc neon_flash_get_version */
uint32_t neon_flash_get_version(void) {
    return FLASH_CTRL->VERSION;
}

/** @copydoc neon_flash_get_flags */
uint32_t neon_flash_get_flags(void) {
    return FLASH_CTRL->STATUS & NEON_FLASH_FLAG_ALL;
}

/** @copydoc neon_flash_is_active_flag */
neon_status_t neon_flash_is_active_flag(uint32_t flags, uint32_t *active) {
    if ((active == NULL) || (flags == 0U) || ((flags & ~NEON_FLASH_FLAG_ALL) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    *active = ((FLASH_CTRL->STATUS & flags) == flags) ? 1U : 0U;
    return NEON_OK;
}

/** @copydoc neon_flash_read_word */
neon_status_t neon_flash_read_word(uint32_t address, uint32_t *data) {
    if ((data == NULL) || ((address & 0x3U) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (!flash_range_valid(address, FLASH_BASE, NEON_FLASH_TOTAL_SIZE, sizeof(uint32_t))) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }
    *data = FLASH_REG32(address);
    return NEON_OK;
}

/** @copydoc neon_flash_program_word */
NEON_RAMFUNC neon_status_t neon_flash_program_word(uint32_t address, uint32_t data) {
    if ((address & 0x3U) != 0U) {
        g_flash_error |= NEON_FLASH_ERROR_ALIGNMENT;
        return NEON_INVALID_PARAM;
    }
    if (!flash_range_valid(address, FLASH_BASE, NEON_FLASH_TOTAL_SIZE, sizeof(uint32_t))) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t primask = neon_irq_save();
    status = flash_program_word_locked(address, data);
    neon_irq_restore(primask);
    return status;
}

/** @copydoc neon_flash_erase_sector */
NEON_RAMFUNC neon_status_t neon_flash_erase_sector(uint32_t address) {
    if (!flash_range_valid(address, FLASH_BASE, NEON_FLASH_TOTAL_SIZE, 1U)) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t sector_base = address & ~(NEON_FLASH_SECTOR_SIZE - 1U);
    uint32_t primask = neon_irq_save();
    /* Per TRM §4.4.7: controller must be idle before writing CMD_ADDR. */
    status = flash_wait_command_complete(0U);
    if (status == NEON_OK) {
        FLASH_CTRL->CMD_ADDR = sector_base;
        status = flash_run_command_locked(FLASH_OP_SECTOR_ERASE, FLASH_STATUS_SECTOR_ERASE_DONE_Msk,
                                          NEON_FLASH_STATE_BUSY_ERASE);
    }
    neon_irq_restore(primask);
    if (status != NEON_OK) {
        return status;
    }

    if (g_flash_config.verify_after_write != 0U) {
        for (uint32_t offset = 0U; offset < NEON_FLASH_SECTOR_SIZE; offset += sizeof(uint32_t)) {
            if (FLASH_REG32(sector_base + offset) != 0xFFFFFFFFU) {
                g_flash_error |= NEON_FLASH_ERROR_VERIFY;
                return NEON_ERROR;
            }
        }
    }

    return NEON_OK;
}

/** @copydoc neon_flash_erase_region */
neon_status_t neon_flash_erase_region(uint32_t address, uint32_t size) {
    if ((size == 0U) || !flash_range_valid(address, FLASH_BASE, NEON_FLASH_TOTAL_SIZE, size)) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }

    uint32_t first_sector = address & ~(NEON_FLASH_SECTOR_SIZE - 1U);
    uint32_t last_sector = (address + size - 1U) & ~(NEON_FLASH_SECTOR_SIZE - 1U);
    for (uint32_t sector = first_sector;; sector += NEON_FLASH_SECTOR_SIZE) {
        neon_status_t status = neon_flash_erase_sector(sector);
        if (status != NEON_OK) {
            return status;
        }
        if (sector == last_sector) {
            break;
        }
    }
    return NEON_OK;
}

/** @copydoc neon_flash_erase_chip */
NEON_RAMFUNC neon_status_t neon_flash_erase_chip(void) {
    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }
    /* Keep IRQs masked across chip erase and verify: after Flash is erased,
     * any vector fetch into main Flash would HardFault. */
    uint32_t primask = neon_irq_save();
    status = flash_run_command_locked(FLASH_OP_CHIP_ERASE, FLASH_STATUS_CHIP_ERASE_DONE_Msk,
                                      NEON_FLASH_STATE_BUSY_ERASE);
    if (status != NEON_OK) {
        neon_irq_restore(primask);
        return status;
    }
    if (g_flash_config.verify_after_write != 0U) {
        for (uint32_t offset = 0U; offset < NEON_FLASH_TOTAL_SIZE; offset += sizeof(uint32_t)) {
            if (FLASH_REG32(FLASH_BASE + offset) != 0xFFFFFFFFU) {
                g_flash_error |= NEON_FLASH_ERROR_VERIFY;
                return NEON_ERROR;
            }
        }
    }
    /* Leave IRQs masked after a successful full-chip erase; caller runs from RAM/XIP. */
    (void)primask;
    return NEON_OK;
}

/** @copydoc neon_flash_read_nvr_word */
neon_status_t neon_flash_read_nvr_word(uint32_t address, uint32_t *data) {
    if ((data == NULL) || ((address & 0x3U) != 0U)) {
        return NEON_INVALID_PARAM;
    }
    if (!flash_range_valid(address, NEON_FLASH_NVR_BASE, NEON_FLASH_NVR_SIZE, sizeof(uint32_t))) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }
    *data = FLASH_REG32(address);
    return NEON_OK;
}

/** @copydoc neon_flash_program_nvr_word */
NEON_RAMFUNC neon_status_t neon_flash_program_nvr_word(uint32_t address, uint32_t data) {
    if ((address & 0x3U) != 0U) {
        g_flash_error |= NEON_FLASH_ERROR_ALIGNMENT;
        return NEON_INVALID_PARAM;
    }
    if (!flash_range_valid(address, NEON_FLASH_NVR_BASE, NEON_FLASH_NVR_SIZE, sizeof(uint32_t))) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }

    uint32_t slot_base = address & ~(NEON_FLASH_NVR_SLOT_SIZE - 1U);
    if (address == slot_base) {
        g_flash_error |= NEON_FLASH_ERROR_PROTECTED;
        return NEON_LOCKED;
    }

    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t primask = neon_irq_save();
    status = flash_wait_command_complete(0U);
    if (status != NEON_OK) {
        neon_irq_restore(primask);
        return status;
    }
    if ((FLASH_REG32(slot_base) & 0x3U) != 0x3U) {
        g_flash_error |= NEON_FLASH_ERROR_PROTECTED;
        neon_irq_restore(primask);
        return NEON_LOCKED;
    }

    status = flash_program_word_locked(address, data);
    neon_irq_restore(primask);
    return status;
}

/** @copydoc neon_flash_erase_nvr_sector */
NEON_RAMFUNC neon_status_t neon_flash_erase_nvr_sector(uint32_t address) {
    if (!flash_range_valid(address, NEON_FLASH_NVR_BASE, NEON_FLASH_NVR_SIZE, 1U)) {
        g_flash_error |= NEON_FLASH_ERROR_RANGE;
        return NEON_INVALID_PARAM;
    }
    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t sector_base = address & ~(NEON_FLASH_NVR_SLOT_SIZE - 1U);
    uint32_t primask = neon_irq_save();
    status = flash_wait_command_complete(0U);
    if (status != NEON_OK) {
        neon_irq_restore(primask);
        return status;
    }
    if ((FLASH_REG32(sector_base) & 0x3U) != 0x3U) {
        g_flash_error |= NEON_FLASH_ERROR_PROTECTED;
        neon_irq_restore(primask);
        return NEON_LOCKED;
    }

    FLASH_CTRL->CMD_ADDR = sector_base;
    status = flash_run_command_locked(FLASH_OP_SECTOR_ERASE, FLASH_STATUS_SECTOR_ERASE_DONE_Msk,
                                      NEON_FLASH_STATE_BUSY_ERASE);
    neon_irq_restore(primask);

    if ((status == NEON_OK) && (g_flash_config.verify_after_write != 0U)) {
        for (uint32_t offset = 0U; offset < NEON_FLASH_NVR_SLOT_SIZE; offset += sizeof(uint32_t)) {
            if (FLASH_REG32(sector_base + offset) != 0xFFFFFFFFU) {
                g_flash_error |= NEON_FLASH_ERROR_VERIFY;
                return NEON_ERROR;
            }
        }
    }
    return status;
}

/** @copydoc neon_flash_issue_nvr_slot */
NEON_RAMFUNC neon_status_t neon_flash_issue_nvr_slot(uint8_t slot, uint8_t mark_programmed, uint8_t lock) {
    if ((slot >= NEON_FLASH_NVR_SLOT_COUNT) || (mark_programmed > 1U) || (lock > 1U) ||
        ((mark_programmed == 0U) && (lock == 0U))) {
        return NEON_INVALID_PARAM;
    }

    neon_status_t status = flash_ensure_initialized();
    if (status != NEON_OK) {
        return status;
    }

    uint32_t command = FLASH_SLOT_COMMAND_START_Msk |
                       (((uint32_t)slot << FLASH_SLOT_COMMAND_SLOT_INDEX_Pos) & FLASH_SLOT_COMMAND_SLOT_INDEX_Msk);
    if (mark_programmed != 0U) {
        command |= FLASH_SLOT_COMMAND_PROGRAMMED_Msk;
    }
    if (lock != 0U) {
        command |= FLASH_SLOT_COMMAND_LOCK_Msk;
    }

    uint32_t primask = neon_irq_save();
    if (((FLASH_CTRL->STATUS & FLASH_STATUS_BUSY_Msk) != 0U) ||
        ((FLASH_CTRL->COMMAND & FLASH_COMMAND_START_Msk) != 0U) ||
        ((FLASH_CTRL->SLOT_COMMAND & FLASH_SLOT_COMMAND_START_Msk) != 0U)) {
        neon_irq_restore(primask);
        return NEON_BUSY;
    }

    g_flash_state = NEON_FLASH_STATE_BUSY_COMMAND;
    FLASH_CTRL->SLOT_COMMAND = command;
    neon_dsb();

    status = flash_wait_command_complete(FLASH_STATUS_SLOT_ISSUE_DONE_Msk);
    if (status == NEON_OK) {
        g_flash_state = NEON_FLASH_STATE_READY;
    }
    neon_irq_restore(primask);
    return status;
}

/*==================================================================================================
*                                        PRIVATE FUNCTIONS
==================================================================================================*/

static NEON_RAMFUNC int flash_range_valid(uint32_t address, uint32_t base, uint32_t total_size, uint32_t size) {
    if (address < base) {
        return 0;
    }
    uint32_t offset = address - base;
    return (offset <= total_size) && (size <= (total_size - offset));
}

static NEON_RAMFUNC neon_status_t flash_timeout(void) {
    g_flash_error |= NEON_FLASH_ERROR_TIMEOUT;
    g_flash_state = NEON_FLASH_STATE_ERROR;
    return NEON_TIMEOUT;
}

static NEON_RAMFUNC neon_status_t flash_wait_command_complete(uint32_t done_mask) {
    for (uint32_t i = 0U; i < g_flash_config.operation_timeout_polls; ++i) {
        uint32_t command = FLASH_CTRL->COMMAND;
        uint32_t slot_command = FLASH_CTRL->SLOT_COMMAND;
        uint32_t status = FLASH_CTRL->STATUS;

        if (((command & FLASH_COMMAND_START_Msk) == 0U) && ((slot_command & FLASH_SLOT_COMMAND_START_Msk) == 0U) &&
            ((status & FLASH_STATUS_BUSY_Msk) == 0U) && ((done_mask == 0U) || ((status & done_mask) != 0U))) {
            return NEON_OK;
        }
    }
    return flash_timeout();
}

static NEON_RAMFUNC neon_status_t flash_ensure_initialized(void) {
    if ((g_flash_state == NEON_FLASH_STATE_READY) && ((FLASH_CTRL->STATUS & FLASH_STATUS_INIT_DONE_Msk) != 0U)) {
        return NEON_OK;
    }
    if ((g_flash_state == NEON_FLASH_STATE_BUSY_PROGRAM) || (g_flash_state == NEON_FLASH_STATE_BUSY_ERASE) ||
        (g_flash_state == NEON_FLASH_STATE_BUSY_COMMAND)) {
        return NEON_BUSY;
    }
    if (g_flash_state == NEON_FLASH_STATE_ERROR) {
        return NEON_ERROR;
    }

    return neon_flash_init(&g_flash_config);
}

/* Caller must hold IRQs masked via neon_irq_save(). */
static NEON_RAMFUNC neon_status_t flash_run_command_locked(uint32_t opcode, uint32_t done_mask,
                                                           neon_flash_state_t busy_state) {
    neon_status_t status = flash_wait_command_complete(0U);
    if (status != NEON_OK) {
        return status;
    }

    g_flash_state = busy_state;
    uint32_t opcode_word = FLASH_CMD_OPCODE_FIELD(opcode);
    /* Two-write command sequence per TRM §4.4.5: opcode with START=0, DSB, then START=1. */
    FLASH_CTRL->COMMAND = opcode_word;
    neon_dsb();
    FLASH_CTRL->COMMAND = opcode_word | FLASH_COMMAND_START_Msk;

    status = flash_wait_command_complete(done_mask);
    if (status == NEON_OK) {
        g_flash_state = NEON_FLASH_STATE_READY;
    }
    return status;
}

/* Caller must hold IRQs masked via neon_irq_save(). */
static NEON_RAMFUNC neon_status_t flash_program_word_locked(uint32_t address, uint32_t data) {
    /* Per TRM §4.4.6: wait until controller is idle before issuing a 32-bit Flash store. */
    neon_status_t status = flash_wait_command_complete(0U);
    if (status != NEON_OK) {
        return status;
    }

    g_flash_state = NEON_FLASH_STATE_BUSY_PROGRAM;
    uint32_t current = FLASH_REG32(address);
    if ((current & data) != data) {
        g_flash_error |= NEON_FLASH_ERROR_NOT_ERASED;
        g_flash_state = NEON_FLASH_STATE_READY;
        return NEON_ERROR;
    }

    FLASH_REG32(address) = data;
    neon_dsb();

    status = flash_wait_command_complete(0U);
    if (status != NEON_OK) {
        return status;
    }

    if ((g_flash_config.verify_after_write != 0U) && (FLASH_REG32(address) != data)) {
        g_flash_error |= NEON_FLASH_ERROR_VERIFY;
        g_flash_state = NEON_FLASH_STATE_READY;
        return NEON_ERROR;
    }

    g_flash_state = NEON_FLASH_STATE_READY;
    return NEON_OK;
}
