/**
 * main.c — Entry point for the USB-OTG hazard detection firmware.
 *
 * Orchestrates initialization and spawns four FreeRTOS tasks:
 *   cam_task    — captures JPEG frames at ~15fps (Core 1, priority 5)
 *   imu_task    — reads MPU6050 at 50Hz (Core 0, priority 3)
 *   usb_tx_task — drains usb_tx_queue to CDC (Core 0, priority 6)
 *   alert_task  — receives alerts from Mac, triggers actuators (Core 0, priority 7)
 *
 * Camera/IMU transport uses FreeRTOS queues; actuator arbitration keeps a
 * small internal mutex so local tilt warnings and remote alerts can coexist.
 */

#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"

#include "pins.h"
#include "camera.h"
#include "imu.h"
#include "usb_cdc.h"
#include "packet.h"
#include "actuators.h"
#include "alert.h"
#include "esp_camera.h"

static const char *TAG = "main";

/* MPU6050 accel scale for the configured ±4g range. */
#define MPU_ACCEL_LSB_PER_G       8192.0f
#define RAD_TO_DEG                57.2957795f
#define TILT_ALERT_ON_DEG         45.0f
#define TILT_ALERT_OFF_DEG        30.0f
#define FREE_FALL_THRESHOLD_G     0.55f

/* ── TX packet wrapper for the queue ────────────────────── */
/* JPEG frames can be up to ~15 KB at QVGA quality 12.
 * We use a pointer-based approach to avoid copying large frames. */
typedef struct {
    uint8_t *data;      /* heap-allocated packet (caller frees after send) */
    size_t   len;
} tx_packet_t;

/* ── Queues ─────────────────────────────────────────────── */
static QueueHandle_t s_usb_tx_queue = NULL;  /* tx_packet_t, depth 4 */

static int16_t read_le_i16(const uint8_t *bytes)
{
    return (int16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static float imu_horizon_tilt_deg(const uint8_t *imu_payload, float *total_g_out)
{
    float ax = (float)read_le_i16(&imu_payload[0]) / MPU_ACCEL_LSB_PER_G;
    float ay = (float)read_le_i16(&imu_payload[2]) / MPU_ACCEL_LSB_PER_G;
    float az = (float)read_le_i16(&imu_payload[4]) / MPU_ACCEL_LSB_PER_G;

    float total_g = sqrtf((ax * ax) + (ay * ay) + (az * az));
    float pitch_deg = atan2f(ax, sqrtf((ay * ay) + (az * az))) * RAD_TO_DEG;
    float roll_deg = atan2f(ay, sqrtf((ax * ax) + (az * az))) * RAD_TO_DEG;
    float tilt_deg = fmaxf(fabsf(pitch_deg), fabsf(roll_deg));

    if (total_g_out != NULL) {
        *total_g_out = total_g;
    }

    return tilt_deg;
}

/* ── Camera task (Core 1, priority 5, stack 8192) ──────── */
static void cam_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "cam_task started on core %d", xPortGetCoreID());

    while (1) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            ESP_LOGW(TAG, "Camera frame grab failed");
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* Allocate packet buffer: payload + overhead */
        size_t pkt_len = fb->len + PACKET_OVERHEAD;
        uint8_t *pkt_buf = (uint8_t *)malloc(pkt_len);
        if (pkt_buf) {
            size_t encoded = packet_encode(MSG_JPEG_FRAME, fb->buf, fb->len, pkt_buf);

            tx_packet_t pkt = {
                .data = pkt_buf,
                .len  = encoded,
            };

            /* Non-blocking send — drop if queue full */
            if (xQueueSend(s_usb_tx_queue, &pkt, 0) != pdTRUE) {
                free(pkt_buf);  /* Queue full, discard this frame */
            }
        }

        esp_camera_fb_return(fb);

        /* Target ~15 fps → ~67ms per frame */
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* ── IMU task (Core 0, priority 3, stack 4096) ─────────── */
static void imu_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "imu_task started on core %d", xPortGetCoreID());

    uint8_t imu_payload[12];
    bool posture_alert_active = false;
    /* Static buffer for the encoded packet (12 + 7 = 19 bytes) */
    uint8_t pkt_buf_static[12 + PACKET_OVERHEAD];

    while (1) {
        if (imu_read(imu_payload) == ESP_OK) {
            float total_g = 0.0f;
            float tilt_deg = imu_horizon_tilt_deg(imu_payload, &total_g);
            bool free_fall = total_g < FREE_FALL_THRESHOLD_G;
            bool next_posture_alert = posture_alert_active;

            if (posture_alert_active) {
                if (!free_fall && tilt_deg <= TILT_ALERT_OFF_DEG) {
                    next_posture_alert = false;
                }
            } else if (free_fall || tilt_deg >= TILT_ALERT_ON_DEG) {
                next_posture_alert = true;
            }

            if (next_posture_alert != posture_alert_active) {
                posture_alert_active = next_posture_alert;
                actuators_set_posture_alert(posture_alert_active);
                ESP_LOGW(
                    TAG,
                    "Posture alert %s (tilt=%.1f deg, accel=%.2fg)",
                    posture_alert_active ? "ON" : "OFF",
                    tilt_deg,
                    total_g
                );
            }

            size_t encoded = packet_encode(MSG_IMU_DATA, imu_payload, 12, pkt_buf_static);

            /* Allocate a copy for the queue */
            uint8_t *pkt_copy = (uint8_t *)malloc(encoded);
            if (pkt_copy) {
                memcpy(pkt_copy, pkt_buf_static, encoded);
                tx_packet_t pkt = {
                    .data = pkt_copy,
                    .len  = encoded,
                };

                if (xQueueSend(s_usb_tx_queue, &pkt, 0) != pdTRUE) {
                    free(pkt_copy);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));  /* 50 Hz */
    }
}

/* ── USB TX task (Core 0, priority 6, stack 4096) ──────── */
void usb_tx_task(void *arg)
{
    (void)arg;
    tx_packet_t pkt;

    while (1) {
        if (xQueueReceive(s_usb_tx_queue, &pkt, portMAX_DELAY) == pdTRUE) {
            size_t sent = 0;
            while (sent < pkt.len) {
                size_t to_send = pkt.len - sent;
                if (to_send > 128) to_send = 128;
                int res = usb_serial_jtag_write_bytes(pkt.data + sent, to_send, portMAX_DELAY);
                if (res <= 0) break;
                sent += res;
            }
            free(pkt.data);
        }
    }
}

/* ── app_main ───────────────────────────────────────────── */
void app_main(void)
{
    ESP_LOGI(TAG, "=== Hazard Detection Firmware ===");

    /* Initialize subsystems */
    ESP_ERROR_CHECK(actuators_init());

    esp_err_t usb_err = usb_cdc_init();
    bool usb_ok = (usb_err == ESP_OK);
    if (!usb_ok) {
        ESP_LOGE(TAG, "USB Serial/JTAG init failed: 0x%x (%s)",
                 usb_err, esp_err_to_name(usb_err));
    }

    esp_err_t cam_err = camera_init();
    bool camera_ok = (cam_err == ESP_OK);
    if (!camera_ok) {
        ESP_LOGE(TAG, "Camera init failed: 0x%x (%s)", cam_err, esp_err_to_name(cam_err));
        // Blink IO2 (GPIO2) to indicate error
        gpio_reset_pin(2);
        gpio_set_direction(2, GPIO_MODE_OUTPUT);
        for(int i=0; i<20; i++) {
            gpio_set_level(2, i%2);
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }

    esp_err_t imu_err = imu_init();
    bool imu_ok = (imu_err == ESP_OK);
    if (!imu_ok) {
        ESP_LOGE(TAG, "IMU init failed: 0x%x (%s)", imu_err, esp_err_to_name(imu_err));
    }

    /* Initialize alert subsystem */
    ESP_ERROR_CHECK(alert_init());

    /* Create TX queue (depth 4, holds tx_packet_t pointers) */
    s_usb_tx_queue = xQueueCreate(4, sizeof(tx_packet_t));
    if (s_usb_tx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create USB TX queue");
        return;
    }

    /* Spawn tasks */
    if (camera_ok) {
        xTaskCreatePinnedToCore(cam_task, "cam_task", 16384, NULL, 5, NULL, 1);
    }
    if (imu_ok) {
        xTaskCreatePinnedToCore(imu_task, "imu_task", 4096, NULL, 3, NULL, 0);
    }
    if (usb_ok) {
        xTaskCreatePinnedToCore(usb_tx_task, "usb_tx_task", 4096, NULL, 6, NULL, 0);
        xTaskCreatePinnedToCore(alert_task,  "alert_task",  4096, NULL, 7, NULL, 0);
    }

    ESP_LOGI(TAG, "All tasks launched — system running");
}
