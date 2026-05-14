/**
 * imu.c — MPU6050 IMU driver implementation.
 *
 * Uses the ESP-IDF I²C driver to communicate with MPU6050 at address 0x68.
 * Shares the I²C bus (GPIO4/5) with the camera's SCCB interface — the
 * esp_camera driver handles bus arbitration via its own I²C instance,
 * so we install a separate I²C port (I2C_NUM_1) for the MPU6050.
 *
 * Data layout from MPU6050 registers 0x3B–0x48 (14 bytes):
 *   Bytes 0–5:  accel X, Y, Z (big-endian int16)
 *   Bytes 6–7:  temperature (skipped)
 *   Bytes 8–13: gyro X, Y, Z (big-endian int16)
 *
 * Output: 12 bytes as int16 little-endian (accel XYZ + gyro XYZ).
 */

#include "imu.h"
#include "pins.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "imu";

#define I2C_PORT        I2C_NUM_1
#define I2C_FREQ_HZ     400000
#define I2C_TIMEOUT_MS   100

/* MPU6050 registers */
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_ACCEL_CONFIG  0x1C
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_ACCEL_XOUT_H  0x3B

/* ── I²C helpers ────────────────────────────────────────── */

static esp_err_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_write_to_device(I2C_PORT, MPU_I2C_ADDR,
                                      buf, sizeof(buf),
                                      pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t mpu_read_regs(uint8_t start_reg, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(I2C_PORT, MPU_I2C_ADDR,
                                        &start_reg, 1,
                                        data, len,
                                        pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

/* ── Public API ─────────────────────────────────────────── */

esp_err_t imu_init(void)
{
    /* Install I²C driver on port 1 */
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = MPU_SDA,
        .scl_io_num       = MPU_SCL,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };

    esp_err_t err = i2c_param_config(I2C_PORT, &conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C param config failed: 0x%x", err);
        return err;
    }

    err = i2c_driver_install(I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C driver install failed: 0x%x", err);
        return err;
    }

    /* Wake MPU6050 from sleep */
    err = mpu_write_reg(MPU_REG_PWR_MGMT_1, 0x00);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake MPU6050: 0x%x", err);
        return err;
    }

    /* Accel ±4g (AFS_SEL = 1 → reg value 0x08) */
    err = mpu_write_reg(MPU_REG_ACCEL_CONFIG, 0x08);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Accel config failed: 0x%x", err);
        return err;
    }

    /* Gyro ±500°/s (FS_SEL = 1 → reg value 0x08) */
    err = mpu_write_reg(MPU_REG_GYRO_CONFIG, 0x08);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Gyro config failed: 0x%x", err);
        return err;
    }

    ESP_LOGI(TAG, "MPU6050 initialized: accel ±4g, gyro ±500°/s");
    return ESP_OK;
}

esp_err_t imu_read(uint8_t *out)
{
    uint8_t raw[14];
    esp_err_t err = mpu_read_regs(MPU_REG_ACCEL_XOUT_H, raw, 14);
    if (err != ESP_OK) {
        return err;
    }

    /*
     * MPU6050 sends big-endian int16 values.
     * We convert to little-endian for the packet payload.
     *
     * raw[0..5]   = accel X_H, X_L, Y_H, Y_L, Z_H, Z_L
     * raw[6..7]   = temp (skip)
     * raw[8..13]  = gyro  X_H, X_L, Y_H, Y_L, Z_H, Z_L
     *
     * Output (12 bytes LE):
     *   out[0..1] = accel_x LE
     *   out[2..3] = accel_y LE
     *   out[4..5] = accel_z LE
     *   out[6..7] = gyro_x LE
     *   out[8..9] = gyro_y LE
     *   out[10..11] = gyro_z LE
     */

    /* Accel X, Y, Z */
    out[0] = raw[1];  out[1] = raw[0];   /* accel_x: swap bytes */
    out[2] = raw[3];  out[3] = raw[2];   /* accel_y */
    out[4] = raw[5];  out[5] = raw[4];   /* accel_z */

    /* Gyro X, Y, Z (skip raw[6..7] = temperature) */
    out[6]  = raw[9];   out[7]  = raw[8];    /* gyro_x */
    out[8]  = raw[11];  out[9]  = raw[10];   /* gyro_y */
    out[10] = raw[13];  out[11] = raw[12];   /* gyro_z */

    return ESP_OK;
}
