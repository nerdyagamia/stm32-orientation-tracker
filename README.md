# STM32 Orientation Tracker (Bare Metal)

Bare-metal C firmware for an STM32F4 that works out its orientation from motion sensors and shows roll, pitch and yaw on a colour TFT.

It reads a 9-axis sensor set over I2C and combines the readings with a **Madgwick filter**. The peripheral drivers work at register level, without the STM32 HAL library.

## How it works

```
MPU6050  (accelerometer + gyroscope) ─┐
                                      ├─ I2C ─► Madgwick filter ─► roll / pitch / yaw ─► SPI ─► TFT
QMC5883L (magnetometer) ──────────────┘
```

1. Read both sensors.
2. Convert the accelerometer to g and the gyroscope to degrees per second.
3. Update the filter, which is designed for 100 updates per second.
4. Refresh the display every tenth update.

If the magnetometer returns all zeros, the filter falls back to the accelerometer and gyroscope only.

## Hardware

- An STM32F4 board with an external crystal (the SysTick delays assume 25 MHz)
- MPU6050 accelerometer and gyroscope, at I2C address `0x68`
- QMC5883L magnetometer, at I2C address `0x0D`
- 128×160 SPI TFT with an ST7735-style command set

| Pin | Function |
|---|---|
| PB6 | I2C1 SCL |
| PB7 | I2C1 SDA |
| PA5 | SPI1 SCK |
| PA7 | SPI1 MOSI |
| PA0 | TFT reset |
| PA1 | TFT A0 / DC |

The firmware does not drive a chip-select pin, so the display's CS must be held low.

## Project structure

| Folder | Contents |
|---|---|
| `APP/` | Main program and Madgwick filter |
| `HAL/` | Drivers for external hardware: sensors, TFT, DAC, LED matrix, shift registers |
| `MCAL/` | Drivers for on-chip peripherals |
| `LIB/` | Fixed-width types and bit macros |

## Building

This repository contains source code only, without startup code, a linker script or an IDE project. Add the four folders to a bare-metal STM32F4 project, for example in STM32CubeIDE. Link the math library (`-lm`), and use `APP/main.c` as the program's main file.

## Known limitations

- The magnetometer is not calibrated, so yaw can be offset by nearby metal or magnets.
- Timing uses delays rather than a timer interrupt, so the update rate is approximate.

## Credits

The filter is based on Sebastian Madgwick's AHRS algorithm. According to the source file headers, several drivers were written by or based on work by **Hager Adel**, and the TIM driver is by **Khaled Ahmed Elwan**.

## Related project

[GAME-HUB-BARE-METAL](https://github.com/nerdyagamia/GAME-HUB-BARE-METAL) uses the same drivers to run three games.
