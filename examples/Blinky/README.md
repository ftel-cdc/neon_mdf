# Blinky

Minimal bare-metal GPIO toggle example for NEON-MDF.

## What It Demonstrates

- Initializing a GPIO output pin via `neon_gpio_init()` (which enables the CRM peripheral clock automatically).
- Toggling `GPIOB` pin 0 (`PB0`, Group A active-high LED on jumper `J15` of `GT32U2086-TEST_0.1`, JTAG-safe) in a busy-wait loop configured by `CONFIG_BLINKY_DELAY_LOOPS`.

## Build & Flash

```sh
cmake --preset GT32U2086
cmake --build --preset GT32U2086
cmake -E env NEON_MDF_SERIAL_PORT=/dev/ttyUSB0 NEON_MDF_SERIAL_BAUD=115200 \
  cmake --build --preset GT32U2086 --target flash
```

Adjust `CONFIG_BLINKY_DELAY_LOOPS` or driver selections with:

```sh
cmake --build --preset GT32U2086 --target menuconfig
```

See [GT32U2086 Boot & Flashing](../../guide/targets/gt32u2086/BootAndFlashing.md) for boot straps and flashing steps.
