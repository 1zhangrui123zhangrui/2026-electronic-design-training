# ICM-42688 Hardware Test

## Wiring

| ICM-42688 | STM32F407 | Function |
|---|---|---|
| VCC | 3.3V | 3.3 V only |
| GND | GND | Common ground |
| SCLK | PA5 / SPI1_SCK | SPI clock |
| SDO / MISO | PA6 / SPI1_MISO | IMU to STM32 |
| SDI / MOSI | PA7 / SPI1_MOSI | STM32 to IMU |
| CS | PA4 | Active-low chip select |
| INT1 | PB0 / EXTI0 | 200 Hz data-ready interrupt |

SPI1 uses mode 0, MSB first, and a 4 MHz clock. TIM2 runs at 1 MHz for sample timestamps. Keep the sensor completely still during the non-blocking 400-sample gyro calibration after reset.

## OLED fields

- ATTITUDE page shows Roll, Pitch, Yaw, confidence, stationary and tilt state.
- FILTER MOTION page shows filtered accel/gyro, vibration RMS/level, real dt and dropped samples.
- HEALTH page shows confidence, calibration, temperature/bias flags, SPI errors, dt anomalies and saturation counts.
- The three pages change automatically every two seconds.

ID:00 or ID:FF usually indicates a power, wiring, CS, or MISO problem. INIT:3 means the device ID did not match. INIT:4 means a HAL SPI transfer failed.

## Procedure

1. Connect the sensor, keep it still, and reset the STM32.
2. Verify ID:47, a rising DRDY count during calibration, and then a continuously increasing N.
3. Leave it still for 30 seconds; stationary should become true and error/drop counts should stay near zero.
4. Rotate around all three axes and verify Roll, Pitch and Yaw directions.
5. Hold Roll or Pitch above 35 degrees for 200 ms and verify tilt state becomes true.
6. Apply controlled vibration and verify vibration RMS and level increase.

The ICM-42688 has no magnetometer. Long-term yaw drift is expected.

The host-side math test is tests/imu_math_test.c.

## Gyro calibration note

After reset, the firmware performs a non-blocking 400-sample gyro bias
calibration. Keep the sensor still for about 2-3 seconds. The calibration
page should show `ID:47`, `CAL:5` while running, and `A` should increase until
`A:400/400`.

The initial calibration uses its own limits (`3 dps` gyro magnitude and
`0.15 g` acceleration-norm tolerance). It does not require the stricter
runtime stationary detector, because that detector depends on the gyro bias
already being known. After calibration, the normal stationary detector is
enabled again.

If `CAL:8` and `R:211` appear, the calibration rejected too many samples.
Check that the sensor is still, powered from 3.3 V, and that the acceleration
readings are valid before resetting and trying again.
