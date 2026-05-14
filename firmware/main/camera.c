/**
 * camera.c — OV3660 camera initialization using esp_camera driver.
 *
 * Configures the DVP parallel interface with pin assignments from pins.h.
 * Target: QVGA (320×240), JPEG, quality 12, double-buffered.
 */

#include "camera.h"
#include "pins.h"
#include "esp_camera.h"
#include "esp_log.h"

static const char *TAG = "camera";

esp_err_t camera_init(void)
{
    camera_config_t config = {
        .pin_pwdn     = CAM_PWDN,
        .pin_reset    = CAM_RESET,
        .pin_xclk     = CAM_XCLK,
        .pin_sccb_sda = CAM_SDA,
        .pin_sccb_scl = CAM_SCL,
        .sccb_i2c_port= -1,

        .pin_d7       = CAM_D7,
        .pin_d6       = CAM_D6,
        .pin_d5       = CAM_D5,
        .pin_d4       = CAM_D4,
        .pin_d3       = CAM_D3,
        .pin_d2       = CAM_D2,
        .pin_d1       = CAM_D1,
        .pin_d0       = CAM_D0,

        .pin_vsync    = CAM_VSYNC,
        .pin_href     = CAM_HREF,
        .pin_pclk     = CAM_PCLK,

        .xclk_freq_hz = 20000000,       /* 20 MHz XCLK */
        .ledc_timer   = LEDC_TIMER_1,   /* Timer 1 — Timer 0 used by buzzer */
        .ledc_channel = LEDC_CHANNEL_1, /* Channel 1 — Channel 0 used by buzzer */

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size   = FRAMESIZE_QVGA, /* 320×240 */
        .jpeg_quality = 12,
        .fb_count     = 2,
        .grab_mode    = CAMERA_GRAB_LATEST,
        .fb_location  = CAMERA_FB_IN_PSRAM,
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x", err);
        return err;
    }

    ESP_LOGI(TAG, "Camera initialized: QVGA JPEG, quality=%d, fb_count=%d",
             config.jpeg_quality, config.fb_count);
    return ESP_OK;
}
