/**
 * camera.h — OV3660 camera initialization and frame capture.
 *
 * Exposes:
 *   camera_init() — configure DVP interface, QVGA JPEG, 2 framebuffers
 */

#ifndef CAMERA_H
#define CAMERA_H

#include "esp_err.h"

/**
 * Initialize the OV3660 camera over DVP parallel interface.
 * Configures QVGA (320×240), JPEG format, quality 12, 2 framebuffers.
 * Returns ESP_OK on success.
 */
esp_err_t camera_init(void);

#endif /* CAMERA_H */
