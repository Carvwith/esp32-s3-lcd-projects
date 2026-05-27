# ESP32-S3 LCD Projects

Final Arduino sketches for two Waveshare ESP32-S3 1.47-inch boards.

## Projects

### ESP32-S3-LCD-1.47B-M Angle Meter

Path:

```text
ESP32_S3_LCD_1_47B_M_AngleMeter/
```

Uses the onboard QMI8658 and an external MPU6050 to calculate the angle between two accelerometer gravity vectors. The screen displays two live vector lines and the current angle.

External MPU6050 wiring:

```text
MPU6050 VCC -> 3V3
MPU6050 GND -> GND
MPU6050 SDA -> GPIO2
MPU6050 SCL -> GPIO3
MPU6050 INT -> not connected
```

The code auto-detects MPU6050 address `0x68` or `0x69`.

### ESP32-S3-Touch-LCD-1.47-M 2048

Path:

```text
ESP32_S3_Touch_LCD_1_47_M_2048/
```

Runs a touchscreen 2048 game using the onboard LCD and AXS5106L touch controller.

## Arduino IDE Settings

Use:

```text
Board: ESP32S3 Dev Module
USB CDC On Boot: Enabled
Flash Size: 16MB
PSRAM: OPI PSRAM
Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
```

Install:

```text
GFX Library for Arduino
```

## Notes

Do not use `TFT_eSPI` for these sketches on the current ESP32-S3 core. These sketches use `GFX Library for Arduino`.

Both final sketches compile with ESP32 Arduino core `3.3.8`.
