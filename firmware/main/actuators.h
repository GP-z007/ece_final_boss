/**
 * actuators.h — Buzzer and vibration motor driver.
 *
 * Exposes:
 *   actuators_init()          — configure LEDC for buzzer + GPIO for vibrator
 *   actuators_trigger(sev)    — update remote host alert severity
 *   actuators_set_posture_alert(active) — enable/disable local tilt warning
 */

#ifndef ACTUATORS_H
#define ACTUATORS_H

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

/* Severity levels matching the packet protocol */
#define SEV_CLEAR    0x00
#define SEV_LOW      0x01
#define SEV_MED      0x02
#define SEV_HIGH     0x03
#define SEV_CRITICAL 0x04

/**
 * Initialize LEDC PWM for the buzzer and GPIO output for the vibrator.
 */
esp_err_t actuators_init(void);

/**
 * Update the remote hazard alert severity received from the Mac host.
 * All patterns are non-blocking — uses esp_timer callbacks for timing.
 */
void actuators_trigger(uint8_t severity);

/**
 * Enable or disable the local posture/fall warning beep.
 * When active, this warning takes priority over LOW/MED remote alerts,
 * but HIGH/CRITICAL remote alerts still override it.
 */
void actuators_set_posture_alert(bool active);

#endif /* ACTUATORS_H */
