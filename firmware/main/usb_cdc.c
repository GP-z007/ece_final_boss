/**
 * usb_cdc.c — USB-Serial/JTAG initialization.
 */

#include "usb_cdc.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"

static const char *TAG = "usb_cdc";

esp_err_t usb_cdc_init(void)
{
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);

    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGI(TAG, "USB-Serial/JTAG driver already installed");
        return ESP_OK;
    }

    return err;
}

void usb_cdc_register_rx_cb(void (*cb)(void))
{
    (void)cb;
    /* Polling used instead of callback for JTAG driver */
}
