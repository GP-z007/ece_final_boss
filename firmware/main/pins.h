/**
 * pins.h — GPIO pin definitions for the hazard detection hardware.
 *
 * Defines all pin assignments for:
 *   - OV3660 camera (DVP parallel interface + I²C config)
 *   - MPU6050 IMU (shared I²C bus)
 *   - Buzzer (LEDC PWM)
 *   - Vibration motor (N-MOSFET gate)
 */

#ifndef PINS_H
#define PINS_H

/* ── OV3660 Camera DVP pins ─────────────────────────────── */
#define CAM_XCLK    15
#define CAM_PCLK    13
#define CAM_VSYNC    6
#define CAM_HREF     7

#define CAM_D0      11
#define CAM_D1       9
#define CAM_D2       8
#define CAM_D3      10
#define CAM_D4      12
#define CAM_D5      18
#define CAM_D6      17
#define CAM_D7      16

/* Camera I²C (shared with MPU6050) */
#define CAM_SDA      4
#define CAM_SCL      5
#define CAM_PWDN    (-1)
#define CAM_RESET   (-1)

/* ── MPU6050 IMU ────────────────────────────────────────── */
#define MPU_SDA      4
#define MPU_SCL      5
#define MPU_I2C_ADDR 0x68

/* ── Actuators ──────────────────────────────────────────── */
#define BUZZER_GPIO   21
#define VIBRATOR_GPIO 47

#endif /* PINS_H */
