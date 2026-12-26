/**
 * @file neon_flash.h
 * @brief Public declarations for the internal Flash driver.
 * @note Blocking polling/configuration operations are intended for task context.
 * Serialize configuration/teardown with other users of the same peripheral;
 * timeout_polls values are polling budgets, not milliseconds.
 */

#ifndef __NEON_FLASH_H__
#define __NEON_FLASH_H__

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include "neon_types.h"
#include "mcu_device.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
/* Main Flash array geometry (two 256-KB banks, 512-byte erase sectors). */
#define NEON_FLASH_BANK_COUNT 2U
#define NEON_FLASH_BANK_SIZE 0x40000U
#define NEON_FLASH_TOTAL_SIZE 0x80000U
#define NEON_FLASH_SECTOR_SIZE 0x200U
#define NEON_FLASH_SECTORS_PER_BANK 512U
#define NEON_FLASH_WORDS_PER_BANK 65536U
#define NEON_FLASH_CPU_WORD_SIZE 0x4U
#define NEON_FLASH_NVR_BASE 0x00010000U
#define NEON_FLASH_NVR_SLOT_COUNT 14U
#define NEON_FLASH_NVR_SLOT_SIZE 0x200U
#define NEON_FLASH_NVR_SIZE 0x1C00U
/* Covers 46.7 ms full-chip erase (SET1_CHIP_ERASE) at 60 MHz with ample margin. */
#define NEON_FLASH_DEFAULT_TIMEOUT 1000000U

#if (NEON_FLASH_BANK_COUNT * NEON_FLASH_BANK_SIZE) != NEON_FLASH_TOTAL_SIZE
#error "Flash bank geometry does not match total size"
#endif
#if (NEON_FLASH_SECTORS_PER_BANK * NEON_FLASH_SECTOR_SIZE) != NEON_FLASH_BANK_SIZE
#error "Flash sector geometry does not match bank size"
#endif

#define NEON_FLASH_ERROR_NONE 0x00000000U
#define NEON_FLASH_ERROR_ALIGNMENT 0x00000001U
#define NEON_FLASH_ERROR_RANGE 0x00000002U
#define NEON_FLASH_ERROR_NOT_ERASED 0x00000004U
#define NEON_FLASH_ERROR_VERIFY 0x00000008U
#define NEON_FLASH_ERROR_TIMEOUT 0x00000010U
#define NEON_FLASH_ERROR_PROTECTED 0x00000020U

/*==================================================================================================
*                                  STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/
typedef enum {
    NEON_FLASH_STATE_RESET = 0,
    NEON_FLASH_STATE_READY = 1,
    NEON_FLASH_STATE_BUSY_PROGRAM = 2,
    NEON_FLASH_STATE_BUSY_ERASE = 3,
    NEON_FLASH_STATE_BUSY_COMMAND = 4,
    NEON_FLASH_STATE_ERROR = 5,
} neon_flash_state_t;

typedef uint32_t neon_flash_flag_t;
#define NEON_FLASH_FLAG_BUSY (1U << 0U)
#define NEON_FLASH_FLAG_SLOT_ISSUE_DONE (1U << 1U)
#define NEON_FLASH_FLAG_INIT_DONE (1U << 2U)
#define NEON_FLASH_FLAG_SECTOR_ERASE_DONE (1U << 3U)
#define NEON_FLASH_FLAG_CHIP_ERASE_DONE (1U << 4U)
#define NEON_FLASH_FLAG_DPSTB_DONE (1U << 5U)
#define NEON_FLASH_FLAG_ALL 0x0000003FU

typedef struct {
    uint32_t operation_timeout_polls; /* Poll iterations, not milliseconds. */
    neon_field8_t verify_after_write;
} neon_flash_config_t;

/*==================================================================================================
*                                       FUNCTION PROTOTYPES
==================================================================================================*/
/**
 * @brief Fill the default configuration for Flash.
 * @param[out] config Module configuration.
 */
void neon_flash_get_default_config(neon_flash_config_t *config);

/**
 * @brief Initialize Flash controller from SRAM.
 * @param[in] config Module configuration.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_init(const neon_flash_config_t *config);

/**
 * @brief Deinitialize Flash driver state.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_deinit(void);

/**
 * @brief Read active Flash driver configuration.
 * @param[out] config Module configuration.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_get_config(neon_flash_config_t *config);

/**
 * @brief Configure Flash read/program/erase timing registers from SRAM for @p sysclk_hz.
 * @param[in] sysclk_hz Target system clock frequency in Hz (1..60000000).
 * @return NEON_OK on success, NEON_INVALID_PARAM if out of range, or NEON_TIMEOUT.
 * @details
 * Applies TRM Table 4-11 defaults (SET0 profile for <= 20 MHz, SET1 profile for > 20..60 MHz)
 * from SRAM with interrupts masked while the controller is idle (TRM §4.4.3).
 * Call before increasing system clock frequency, after decreasing it, or after
 * waking from Standby (re-verify STATUS.INIT_DONE and timing per TRM §4.4.11).
 */
neon_status_t neon_flash_configure_timing_for_clock(uint32_t sysclk_hz);

/**
 * @brief Clear sticky Flash driver errors and disarm timed-out commands.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_clear_error(void);

/**
 * @brief Read Flash driver state.
 * @return Current Flash driver state.
 */
neon_flash_state_t neon_flash_get_state(void);

/**
 * @brief Read Flash driver error bitmask.
 * @return Module error bitmask.
 */
uint32_t neon_flash_get_error(void);

/**
 * @brief Read Flash controller hardware version register.
 * @return Hardware version word.
 */
uint32_t neon_flash_get_version(void);

/**
 * @brief Read hardware Flash status flags.
 * @return Current hardware status-flag bitmask.
 */
uint32_t neon_flash_get_flags(void);

/**
 * @brief Check whether the selected Flash status flags are all active.
 * @param[in] flags Status-flag bitmask.
 * @param[out] active Receives 1 if all selected flags are active, otherwise 0.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_is_active_flag(uint32_t flags, uint32_t *active);

/**
 * @brief Read a 32-bit word from the main Flash array.
 * @param[in] address Word-aligned Flash address.
 * @param[out] data Receives the 32-bit word.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_read_word(uint32_t address, uint32_t *data);

/**
 * @brief Program a 32-bit word into the main Flash array.
 * @param[in] address Word-aligned Flash address.
 * @param[in] data 32-bit word to program.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_program_word(uint32_t address, uint32_t data);

/**
 * @brief Erase one Flash sector containing @p address.
 * @param[in] address Any address within the target sector.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_erase_sector(uint32_t address);

/**
 * @brief Erase all Flash sectors overlapping [@p address, @p address + @p size).
 * @param[in] address Start address.
 * @param[in] size Region size in bytes.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_erase_region(uint32_t address, uint32_t size);

/**
 * @brief Erase the entire 512-KB main Flash array (caller must execute outside Flash).
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_erase_chip(void);

/**
 * @brief Read a 32-bit word from the NVR area.
 * @param[in] address Word-aligned NVR address.
 * @param[out] data Receives the 32-bit word.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_read_nvr_word(uint32_t address, uint32_t *data);

/**
 * @brief Program a 32-bit word into an unlocked NVR slot (word 0 is hardware-protected).
 * @param[in] address Word-aligned NVR address.
 * @param[in] data 32-bit word to program.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_program_nvr_word(uint32_t address, uint32_t data);

/**
 * @brief Erase an unlocked NVR slot sector.
 * @param[in] address Address within the target NVR slot.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_erase_nvr_sector(uint32_t address);

/**
 * @brief Issue lifecycle flags (programmed/lock) on an NVR slot.
 * @param[in] slot NVR slot index (0..NEON_FLASH_NVR_SLOT_COUNT - 1).
 * @param[in] mark_programmed Nonzero to mark the slot as programmed.
 * @param[in] lock Nonzero to lock the slot.
 * @return NEON_OK on success, or a module error/status code.
 */
neon_status_t neon_flash_issue_nvr_slot(uint8_t slot, uint8_t mark_programmed, uint8_t lock);

#ifdef __cplusplus
}
#endif

#endif /* __NEON_FLASH_H__ */
