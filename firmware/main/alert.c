/**
 * alert.c — Alert reception via USB-Serial/JTAG.
 */

#include "alert.h"
#include "packet.h"
#include "actuators.h"
#include "esp_log.h"
#include "driver/usb_serial_jtag.h"

static const char *TAG = "alert";

esp_err_t alert_init(void)
{
    ESP_LOGI(TAG, "Alert subsystem initialized (USB-Serial/JTAG)");
    return ESP_OK;
}

void alert_rx_cb(int itf, cdcacm_event_t *event)
{
    /* No longer used with JTAG driver polling */
}

void alert_task(void *arg)
{
    (void)arg;
    uint8_t rx_buf[64];
    PacketParser parser;
    packet_parser_init(&parser);

    ESP_LOGI(TAG, "Alert task started (JTAG polling)");

    while (1) {
        int len = usb_serial_jtag_read_bytes(rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(10));
        if (len > 0) {
            for (int i = 0; i < len; i++) {
                if (packet_parser_feed(&parser, rx_buf[i])) {
                    if (parser.type == MSG_ALERT && parser.payload_len == 3) {
                        /* Dispatch the alert severity byte to the actuator logic */
                        actuators_trigger(parser.payload[0]);
                    }
                    packet_parser_init(&parser);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
