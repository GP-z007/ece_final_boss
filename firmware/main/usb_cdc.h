/**
 * usb_cdc.h — TinyUSB CDC ACM initialization.
 *
 * Exposes:
 *   usb_cdc_init()          — install TinyUSB CDC driver
 *   usb_cdc_register_rx_cb()— register callback for incoming data
 */

#ifndef USB_CDC_H
#define USB_CDC_H

#include "esp_err.h"

/**
 * Initialize the TinyUSB CDC ACM device.
 * Must be called before any USB I/O.
 */
esp_err_t usb_cdc_init(void);

/**
 * Register a callback for CDC RX events.
 */
void usb_cdc_register_rx_cb(void (*cb)(void));

#endif /* USB_CDC_H */
