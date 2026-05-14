/**
 * imu.h — MPU6050 IMU driver over I²C.
 *
 * Exposes:
 *   imu_init() — wake MPU6050, configure accel ±4g and gyro ±500°/s
 *   imu_read() — read 6-axis data into a 12-byte little-endian buffer
 */

#ifndef IMU_H
#define IMU_H

#include "esp_err.h"
#include <stdint.h>

/**
 * Initialize the MPU6050 over I²C.
 * Wakes from sleep, sets accel to ±4g, gyro to ±500°/s.
 */
esp_err_t imu_init(void);

/**
 * Read accelerometer and gyroscope data.
 * Fills `out` with 12 bytes: accel_x/y/z + gyro_x/y/z as int16 LE.
 */
esp_err_t imu_read(uint8_t *out);

#endif /* IMU_H */
