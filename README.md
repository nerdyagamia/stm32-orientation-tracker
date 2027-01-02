# STM32 Orientation Tracker: MPU-6050 + HMC5883L

An STM32F401 "Black Pill" reads an MPU-6050 (gyroscope and accelerometer) and an HMC5883L (compass), works out **yaw, pitch and roll**, shows them on a colour TFT and sends them to an ESP32. The ESP32 runs **micro-ROS** and publishes them as ROS 2 topics.

![The program running in simulation beside ros2 topic echo](docs/running.gif)

[The whole film, with the circuit board](docs/film.mp4)

The same project exists with the other sensor: [stm32-icm20948-orientation](https://github.com/nerdyagamia/stm32-icm20948-orientation) (ICM-20948). Only the driver of the sensor differs, so what you compare is the sensors.

```
MPU-6050 ─┐
HMC5883L ─┴─ I2C ─► STM32F401 ─► UART ─► ESP32 ─► USB ─► micro-ROS agent ─► /mpu6050/yaw, pitch, roll
                 200 Hz filter
                    └─► SPI + DMA ─► TFT
```

> **Tried in simulation only.** Both programs ran together in KiwamiForge, a simulator, with a real micro-ROS agent and real ROS 2. On a real Black Pill the program starts and keeps its 200 Hz, but without sensors, screen or ESP32 so far. The simulated sensors have no noise, so they cannot say which sensor is better. See [Comparing the two sensors](#comparing-the-two-sensors).

## Topics

| Topic | Type | How often |
|---|---|---|
| `/mpu6050/yaw`, `/mpu6050/pitch`, `/mpu6050/roll` | `std_msgs/Float32`, degrees | 10 a second |
| `/mpu6050/rpy` | `geometry_msgs/Vector3Stamped`: x roll, y pitch, z yaw | 50 a second |
| `/mpu6050/status` | `std_msgs/UInt8`, flags in `APP/LINK.h` | once a second |

`rpy` is sent as sensor data (best effort), so your own subscriber needs `qos_profile_sensor_data` for it. The other topics work with the usual settings.

Yaw is 0° at magnetic north and grows anticlockwise, from -180° to 180°, as ROS has it. The compass is a module of its own, so the calibration also finds out which way round it is mounted (24 possible ways). The MPU-6050 decides what is ahead: **X on its board is ahead, Y is left, Z is up**.

## Wiring

- WeAct Black Pill, STM32F401CC
- ESP32 board with 38 pins (NodeMCU ESP-32S)
- ST7735 TFT, 128 × 160
- GY-521 (MPU-6050), address 0x68 or 0x69
- GY-271 (HMC5883L at 0x1E). Most boards sold as HMC5883L carry a QMC5883L at 0x0D instead. The program finds out which one it is and works with both; the screen shows it.

| STM32 | Goes to |
|---|---|
| PB6 | SCL of both sensors |
| PB7 | SDA of both sensors |
| PA5, PA7 | TFT SCK, SDA |
| PA0, PA1 | TFT RESET, A0 (DC) |
| PA9 (TX) | ESP32 IO16 |
| PA10 (RX) | ESP32 IO17 |
| PB0 | calibration button, to GND |

TFT CS goes to GND, and TFT VCC and LED to 3.3 V. The sensor and the TFT take 3.3 V from the Black Pill. All grounds are joined.

![Schematic](hardware/schematic.png)

## Circuit board

![The board with the STM32 and the ESP32 in their sockets](docs/board-3d.png)

96 × 86 mm, two layers. In `hardware/`: the KiwamiForge design (`mpu6050.rcad`), the KiCad board (`mpu6050.kicad_pcb`) and the files for a board maker (`mpu6050-gerber.zip`). It has not been made yet.

- The ESP32's USB cable feeds everything, through D1. D1 also keeps the Black Pill's own USB from feeding back.
- The Black Pill takes 5 V at its USB end. The 5 V and 3.3 V pins at its other end are left open, because some versions have GND there.
- ESP32 boards come with rows 22.86 or 25.4 mm apart. There are holes for both.

## Flash it

**STM32.** You need `make` and `arm-none-eabi-gcc`.

| Command | What it does |
|---|---|
| `make` | builds `build/orientation-tracker.elf`, `.hex` and `.bin` |
| `make flash` | builds and flashes with an ST-Link |
| `make flash-dfu` | builds and flashes over USB, in bootloader mode |

**ESP32.** In the Arduino IDE, install the ESP32 boards and the library [micro_ros_arduino v2.0.8-jazzy](https://github.com/micro-ROS/micro_ros_arduino/releases). Open `esp32/orientation_bridge`, choose "ESP32 Dev Module" and upload.

**Computer**, with ROS 2 Jazzy and the micro-ROS agent:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
ros2 topic echo /mpu6050/yaw
```

The blue lamp of the ESP32: on means angles go to ROS, slow blinking means there is no agent, quick blinking means nothing comes from the STM32.

## Calibrate the compass first

Without this, yaw is wrong by whatever iron is near the sensor.

1. Go away from iron, speakers and the computer.
2. Hold the button for a second.
3. Turn the whole board slowly in every direction until the bar is full, which takes about half a minute: each of its six sides down once, and round itself.
4. Put it down for a few seconds. The result is saved in the flash.

The bottom line of the screen says `COMPASS OK`, `CALIBRATE` (never calibrated) or `MAGNET NEAR`. While a magnet is near, yaw goes on with the gyroscope alone.

## Comparing the two sensors

`tools/compare.py` measures both projects at once. Fix both sensors to one piece of wood, pointing the same way, at least 10 cm apart. Run an agent for each ESP32 and calibrate both there.

```bash
python3 tools/compare.py still --seconds 300    # noise and drift while they lie still
python3 tools/compare.py turn                   # the error after turning them by 90, 180, 270 and 360 degrees
```

## Why the screen used to lag

| | Before | Now |
|---|---|---|
| Processor | 25 MHz, PLL not used | 84 MHz |
| Drawing | inside the filter's loop, waiting for each byte | in memory; the DMA sends only the rows that changed |
| Screen | 10 pictures a second | 32 to 120 a second in simulation, depending on how much changes |
| Filter | "100 a second", less whenever something was drawn, so yaw was wrong | exactly 200 a second, from a timer interrupt |

Also repaired: the I2C burst read acknowledged one byte too many, and the Madgwick code had a wrong factor. A filter after VQF takes its place.

## How it works

- **Filter** (`APP/FUSION.c`), after VQF: the gyroscope is followed 200 times a second, the accelerometer keeps it level, and the compass slowly corrects yaw and nothing else. A field of the wrong strength or dip is ignored. While the board lies still, the gyroscope's drift is learnt.
- **Link** (`APP/LINK.h`): 16 bytes at 115200 baud, 50 times a second, with a CRC.

| Folder | Contents |
|---|---|
| `APP/` | main program, filter, calibration, screen, link |
| `HAL/` | `MPU6050`, `HMC5883L`, and older drivers of other parts (DAC, LED matrix, shift register) that are not used here; `TFT`; `SENSORS` is all that the program sees of them |
| `MCAL/` | the STM32's own peripherals, at register level |
| `esp32/` | the micro-ROS sketch |
| `tests/` | `python3 tests/test_fusion.py` tries filter and calibration on a computer (needs gcc and numpy) |

To open `hardware/mpu6050.rcad` in KiwamiForge, choose this folder as the program of the Black Pill once.

## Credits

The first version's drivers, several of which live on here, were written by or based on work by **Hager Adel** according to their headers; the TIM driver is by **Khaled Ahmed Elwan**. The filter follows D. Laidig and T. Seel, "VQF: Highly Accurate IMU Orientation Estimation with Bias Estimation and Magnetic Disturbance Rejection" (2023), written anew and made smaller.
