# FreeRTOS_Blinky

Minimal two-task FreeRTOS GPIO toggle example for NEON-MDF.

## What It Demonstrates

- Linking `freertos_kernel` via `neon_mdf_add_freertos()`.
- Initializing `GPIOB` pins 0 and 1 (`PB0` and `PB1`, Group A active-high LEDs on jumper `J15` of `GT32U2086-TEST_0.1`, JTAG-safe) as outputs with `neon_gpio_init()`.
- Running two independent FreeRTOS tasks blinking at 200 ms and 500 ms periods via `vTaskDelay()`.

## Build & Flash

```sh
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash
```

`FreeRTOS_Blinky` uses the SDK's default CRM clock policy unless `GT32U2086_FPGA_FIXED_CLOCK_HZ` is defined on `${NEON_MDF_DEVICE_TARGET}`. See [GT32U2086 Overview](../../guide/targets/gt32u2086/Overview.md#3-board-clock-configuration) and [FreeRTOS Port](../../guide/FreeRTOSPort.md).
