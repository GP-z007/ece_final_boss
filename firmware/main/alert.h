/**
 * alert.h — Alert reception task and processing.
 *
 * Exposes:
 *   alert_init()     — create alert_queue and register CDC RX callback
 *   alert_rx_cb()    — TinyUSB CDC RX callback (feeds packet parser)
 *   alert_task()     — FreeRTOS task that polls alert_queue and triggers actuators
 */

#ifndef ALERT_H
#define ALERT_H

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "tinyusb.h"
#include "tinyusb_cdc_acm.h"

/* Alert data structure */
typedef struct {
    uint8_t severity;
    uint8_t confidence;
    uint8_t label_id;
} alert_data_t;

/**
 * Initialize the alert subsystem.
 * Creates alert_queue (depth 1 with overwrite) and registers the CDC RX callback.
 */
esp_err_t alert_init(void);

/**
 * TinyUSB CDC RX callback — parses incoming bytes through the packet state machine.
 * Registered during alert_init().
 */
void alert_rx_cb(int itf, cdcacm_event_t *event);

/**
 * FreeRTOS task that reads from alert_queue and triggers actuator patterns.
 * Runs on Core 0, priority 7, stack 2048.
 */
void alert_task(void *arg);

#endif /* ALERT_H */
