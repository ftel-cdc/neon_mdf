/**
 * @file neon_arch.h
 * @brief Portable CPU architecture primitives (critical sections, barriers, attributes).
 * @details
 * Provides always-inline interrupt-masking, memory-barrier, and low-power wait
 * primitives across Cortex-M and RISC-V targets so driver and console code never
 * calls architecture-specific CMSIS/CSR intrinsics directly.
 */

#ifndef NEON_ARCH_H
#define NEON_ARCH_H

/*==================================================================================================
*                                          INCLUDE FILES
==================================================================================================*/
#include <stdint.h>

#if defined(__arm__)
#include "mcu_device.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*==================================================================================================
*                                        DEFINES AND MACROS
==================================================================================================*/
#if defined(__GNUC__) || defined(__clang__)
#define NEON_FORCE_INLINE __attribute__((always_inline)) static inline
#define NEON_RAMFUNC __attribute__((section(".ramfunc"), noinline))
#define NEON_RAMFUNC_SECTION(name) __attribute__((section(".ramfunc." name), noinline))
#define NEON_NORETURN __attribute__((noreturn))
#else
#define NEON_FORCE_INLINE static inline
#define NEON_RAMFUNC
#define NEON_RAMFUNC_SECTION(name)
#define NEON_NORETURN
#endif

/*==================================================================================================
*                                         INLINE FUNCTIONS
==================================================================================================*/

/**
 * @brief Disable maskable CPU interrupts and return the previous interrupt state.
 * @return Architecture-specific interrupt state token to pass to neon_irq_restore().
 */
NEON_FORCE_INLINE uint32_t neon_irq_save(void) {
#if defined(__riscv)
    uint32_t mstatus = 0U;
    __asm__ volatile("csrrci %0, mstatus, 8" : "=r"(mstatus)::"memory");
    return mstatus;
#elif defined(__arm__)
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
#else
    return 0U;
#endif
}

/**
 * @brief Restore CPU interrupt state saved by neon_irq_save().
 * @param[in] key State token returned by a matching neon_irq_save() call.
 */
NEON_FORCE_INLINE void neon_irq_restore(uint32_t key) {
#if defined(__riscv)
    if ((key & 8U) != 0U) {
        __asm__ volatile("csrsi mstatus, 8" ::: "memory");
    }
#elif defined(__arm__)
    __set_PRIMASK(key);
#else
    (void)key;
#endif
}

/** @brief Data memory barrier ensuring ordering of explicit memory accesses. */
NEON_FORCE_INLINE void neon_dmb(void) {
#if defined(__riscv)
    __asm__ volatile("fence rw, rw" ::: "memory");
#elif defined(__arm__)
    __DMB();
#endif
}

/** @brief Data synchronization barrier waiting for all memory transfers to complete. */
NEON_FORCE_INLINE void neon_dsb(void) {
#if defined(__riscv)
    __asm__ volatile("fence iorw, iorw" ::: "memory");
#elif defined(__arm__)
    __DSB();
#endif
}

/** @brief Instruction synchronization barrier flushing the CPU instruction pipeline. */
NEON_FORCE_INLINE void neon_isb(void) {
#if defined(__riscv)
    __asm__ volatile("fence.i" ::: "memory");
#elif defined(__arm__)
    __ISB();
#endif
}

/** @brief Execute a single CPU no-operation instruction. */
NEON_FORCE_INLINE void neon_nop(void) {
#if defined(__riscv)
    __asm__ volatile("nop");
#elif defined(__arm__)
    __NOP();
#endif
}

/** @brief Enter low-power wait-for-interrupt state until the next interrupt arrives. */
NEON_FORCE_INLINE void neon_wfi(void) {
#if defined(__riscv)
    __asm__ volatile("wfi");
#elif defined(__arm__)
    __WFI();
#endif
}

#ifdef __cplusplus
}
#endif

#endif /* NEON_ARCH_H */
