# FreeRTOS Integration

NEON-MDF integrates FreeRTOS-Kernel via `neon-mdf/cmake/freertos.cmake`, mapping the FreeRTOS port dynamically from `NEON_MDF_TARGET_CORE` and `NEON_MDF_TARGET_ARCH_FAMILY` (`GCC_ARM_CM0` on GT32U2086, with mappings for Cortex-M3/M4/M4F/M7/M33 and `GCC_RISC_V`) alongside `heap_4`. Each application owns its `Inc/FreeRTOSConfig.h`.

## 1. CMake Integration

After including `tools/cmake/project.cmake`:

```cmake
include(${NEON_MDF_PATH}/cmake/freertos.cmake)
neon_mdf_add_freertos(${NEON_MDF_TARGET} ${CMAKE_CURRENT_SOURCE_DIR}/Inc)
neon_mdf_add_executable(my_app Src/main.c)
target_link_libraries(my_app PRIVATE freertos_kernel)
```

`neon_mdf_add_freertos()` creates `freertos_config`, exposes `Inc/FreeRTOSConfig.h`, links `${NEON_MDF_DEVICE_TARGET}` so the kernel and port inherit the target's compiler policy (including `NEON_WORD_ONLY_SRAM` on GT32U2086), and applies `cmake/arch/cortex-m.cmake` (or `cmake/arch/riscv.cmake`) flags to both `freertos_kernel` and `freertos_kernel_port`.

The vendored `neon-mdf/rtos/FreeRTOS-Kernel/` subset carries GT32U2086 word-only SRAM patches (for byte fields, task names, SVC decoding, and static-object ABI layout). Preserve those patches when upgrading FreeRTOS-Kernel and always rebuild kernel and application objects together.

## 2. Clock, Heap, and Stack

- `configCPU_CLOCK_HZ` reads `SystemCoreClock`. For a fixed-clock FPGA bitstream (such as 10 MHz):
  - Interactive peripheral examples default to `CONFIG_GT32U2086_EXAMPLE_FIXED_CLOCK_HZ=0` (real-chip CRM clock detection; set non-zero Hz only for a fixed-clock FPGA bitstream).
  - New templates from `templates_freertos/` accept `-DNEON_APP_FIXED_CLOCK_HZ=<Hz>` (default `0` uses CRM clock detection).
  - See [GT32U2086 Overview](targets/gt32u2086/Overview.md#3-board-clock-configuration).
- `configMINIMAL_STACK_SIZE` and task stack sizes passed to `xTaskCreate()` are measured in **32-bit words**, whereas `configTOTAL_HEAP_SIZE` is measured in **bytes**. Inspect `<app>.map` and runtime stack watermarks before increasing task or queue sizes.

## 3. Exception Handlers and BootROM v5 (GT32U2086)

- Cortex-M0 has no `VTOR`; BootROM v5 forwards exceptions to application vectors through the 4 KB SRAM IRQ relay. Never replace the generated linker script or startup file with one that overwrites `0x01000000`–`0x01000FFF`.
- Keep these settings in `FreeRTOSConfig.h` for GT32U2086:
  - `configCHECK_HANDLER_INSTALLATION = 0` (the port's VTOR check is incompatible with the SRAM IRQ relay)
  - `configUSE_PORT_OPTIMISED_TASK_SELECTION = 0` (Cortex-M0 has no hardware `CLZ` instruction)
  - `configENABLE_MPU = 0`
- The port provides `SVC_Handler`, `PendSV_Handler`, and `SysTick_Handler` matching the generated startup symbols.
- BootROM v5 hands off with `PRIMASK = 1`; `vTaskStartScheduler()` unmasks interrupts automatically when starting the first task.

## 4. Word-Only SRAM Data and Console Rules

- On GT32U2086 (`NEON_WORD_ONLY_SRAM`), queue item sizes should be multiples of 4 bytes and every buffer passed to queues or tasks must own its complete aligned 32-bit words.
- `neon_console.c` rejects concurrent `printf()` calls with `NEON_BUSY` (no built-in mutex). Serialize multi-task logging with a FreeRTOS mutex or a dedicated logging task.
- Never call blocking HAL polling APIs or `printf()` from an ISR.

## 5. Examples and Templates

- [FreeRTOS_Blinky](../examples/FreeRTOS_Blinky/README.md) — two GPIO tasks blinking at independent periods.
- [FreeRTOS_Peripheral_Queue](../examples/FreeRTOS_Peripheral_Queue/README.md) — transfers peripheral events over a FreeRTOS queue with the interactive UART prompt.
- `neon-mdf/tools/templates_freertos/` — single-task starter template for new FreeRTOS applications.
