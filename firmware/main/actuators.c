/**
 * actuators.c — Non-blocking buzzer and vibration motor patterns.
 *
 * Uses LEDC PWM for the buzzer (5 kHz timer, 10-bit resolution) and a
 * plain GPIO output for the vibration motor (driven by N-MOSFET).
 *
 * All timing is handled via esp_timer one-shot callbacks — no vTaskDelay.
 *
 * Severity patterns:
 *   CLEAR:    silence + vibrator off
 *   LOW:      1 beep 100ms @1000Hz, no vibration
 *   MED:      2 beeps 150ms @1500Hz, 200ms gap, 300ms vibration
 *   HIGH:     3 fast beeps 100ms @2000Hz, 100ms gap, 500ms vibration
 *   CRITICAL: continuous 500Hz buzz + continuous vibration (until CLEAR)
 */

#include "actuators.h"
#include "pins.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <string.h>

static const char *TAG = "actuators";

/* ── LEDC configuration ────────────────────────────────── */
#define BUZZER_TIMER    LEDC_TIMER_0
#define BUZZER_CHANNEL  LEDC_CHANNEL_0
#define BUZZER_SPEED    LEDC_LOW_SPEED_MODE
#define BUZZER_DUTY_ON  512    /* 50% of 10-bit (1024) */
#define BUZZER_DUTY_OFF 0

/* ── Timer pool for scheduling beep sequences ──────────── */
#define MAX_TIMERS 8

/* Local posture warning pattern */
#define ACTUATOR_MODE_POSTURE   0x80
#define POSTURE_BEEP_FREQ_HZ    1800
#define POSTURE_BEEP_ON_US      120000
#define POSTURE_BEEP_PERIOD_US  600000

typedef struct {
    esp_timer_handle_t handle;
    esp_timer_cb_t cb;
    void *arg;
    bool in_use;
} scheduled_timer_t;

static scheduled_timer_t s_timers[MAX_TIMERS];
static SemaphoreHandle_t s_state_mutex = NULL;
static uint8_t s_remote_severity = SEV_CLEAR;
static bool s_posture_alert_active = false;
static uint8_t s_active_mode = SEV_CLEAR;

/* ── Forward declarations ──────────────────────────────── */
static void buzzer_on(uint32_t freq_hz);
static void buzzer_off(void);
static void vibrator_on(void);
static void vibrator_off(void);
static void cancel_all_timers_locked(void);
static esp_timer_handle_t schedule_once(uint64_t delay_us, esp_timer_cb_t cb, void *arg);
static void apply_mode_locked(uint8_t mode);
static uint8_t compute_mode_locked(void);
static void scheduled_timer_dispatch(void *arg);

/* ── Timer callbacks ───────────────────────────────────── */

static void cb_buzzer_off(void *arg)   { (void)arg; buzzer_off(); }
static void cb_vibrator_off(void *arg) { (void)arg; vibrator_off(); }

/* MED pattern: beep 2 on after gap */
static void cb_med_beep2_on(void *arg)
{
    (void)arg;
    buzzer_on(1500);
    schedule_once(150000, cb_buzzer_off, NULL); /* 150ms */
}

/* HIGH pattern callbacks */
static void cb_high_beep2_on(void *arg)
{
    (void)arg;
    buzzer_on(2000);
    schedule_once(100000, cb_buzzer_off, NULL);
}

static void cb_high_beep3_on(void *arg)
{
    (void)arg;
    buzzer_on(2000);
    schedule_once(100000, cb_buzzer_off, NULL);
}

/* CRITICAL: keep the continuous pattern alive if it still owns the outputs */
static void cb_critical_loop(void *arg)
{
    (void)arg;
    if (s_state_mutex != NULL && xSemaphoreTake(s_state_mutex, 0) == pdTRUE) {
        if (s_active_mode == SEV_CRITICAL) {
            buzzer_on(500);
            vibrator_on();
            schedule_once(500000, cb_critical_loop, NULL); /* re-check every 500ms */
        }
        xSemaphoreGive(s_state_mutex);
    }
}

/* POSTURE: repeat a short warning beep while tilt/fall alert is active */
static void cb_posture_repeat(void *arg)
{
    (void)arg;
    if (s_state_mutex != NULL && xSemaphoreTake(s_state_mutex, 0) == pdTRUE) {
        if (s_active_mode == ACTUATOR_MODE_POSTURE) {
            buzzer_on(POSTURE_BEEP_FREQ_HZ);
            schedule_once(POSTURE_BEEP_ON_US, cb_buzzer_off, NULL);
            schedule_once(POSTURE_BEEP_PERIOD_US, cb_posture_repeat, NULL);
        }
        xSemaphoreGive(s_state_mutex);
    }
}

/* ── Internal helpers ──────────────────────────────────── */

static void scheduled_timer_dispatch(void *arg)
{
    scheduled_timer_t *slot = (scheduled_timer_t *)arg;
    esp_timer_cb_t cb = slot->cb;
    void *cb_arg = slot->arg;
    esp_timer_handle_t handle = slot->handle;

    slot->in_use = false;
    slot->handle = NULL;
    slot->cb = NULL;
    slot->arg = NULL;

    if (cb != NULL) {
        cb(cb_arg);
    }

    if (handle != NULL) {
        esp_timer_stop(handle);
        esp_timer_delete(handle);
    }
}

static uint8_t compute_mode_locked(void)
{
    if (s_remote_severity >= SEV_HIGH || !s_posture_alert_active) {
        return s_remote_severity;
    }
    return ACTUATOR_MODE_POSTURE;
}

static void apply_mode_locked(uint8_t mode)
{
    cancel_all_timers_locked();
    buzzer_off();
    vibrator_off();
    s_active_mode = mode;

    switch (mode) {
    case SEV_CLEAR:
        break;

    case SEV_LOW:
        buzzer_on(1000);
        schedule_once(100000, cb_buzzer_off, NULL); /* 100ms */
        break;

    case SEV_MED:
        buzzer_on(1500);
        schedule_once(150000, cb_buzzer_off, NULL);   /* beep1 off at 150ms */
        schedule_once(350000, cb_med_beep2_on, NULL); /* beep2 on at 350ms */
        vibrator_on();
        schedule_once(300000, cb_vibrator_off, NULL); /* vibrate 300ms */
        break;

    case SEV_HIGH:
        buzzer_on(2000);
        schedule_once(100000, cb_buzzer_off, NULL);    /* beep1 off at 100ms */
        schedule_once(200000, cb_high_beep2_on, NULL); /* beep2 on at 200ms */
        schedule_once(400000, cb_high_beep3_on, NULL); /* beep3 on at 400ms */
        vibrator_on();
        schedule_once(500000, cb_vibrator_off, NULL);  /* vibrate 500ms */
        break;

    case SEV_CRITICAL:
        buzzer_on(500);
        vibrator_on();
        schedule_once(500000, cb_critical_loop, NULL); /* re-check every 500ms */
        break;

    case ACTUATOR_MODE_POSTURE:
        buzzer_on(POSTURE_BEEP_FREQ_HZ);
        schedule_once(POSTURE_BEEP_ON_US, cb_buzzer_off, NULL);
        schedule_once(POSTURE_BEEP_PERIOD_US, cb_posture_repeat, NULL);
        break;

    default:
        ESP_LOGW(TAG, "Unknown actuator mode: 0x%02x", mode);
        s_active_mode = SEV_CLEAR;
        break;
    }
}

static void buzzer_on(uint32_t freq_hz)
{
    ledc_set_freq(BUZZER_SPEED, BUZZER_TIMER, freq_hz);
    ledc_set_duty(BUZZER_SPEED, BUZZER_CHANNEL, BUZZER_DUTY_ON);
    ledc_update_duty(BUZZER_SPEED, BUZZER_CHANNEL);
}

static void buzzer_off(void)
{
    ledc_set_duty(BUZZER_SPEED, BUZZER_CHANNEL, BUZZER_DUTY_OFF);
    ledc_update_duty(BUZZER_SPEED, BUZZER_CHANNEL);
}

static void vibrator_on(void)
{
    gpio_set_level(VIBRATOR_GPIO, 1);
}

static void vibrator_off(void)
{
    gpio_set_level(VIBRATOR_GPIO, 0);
}

static void cancel_all_timers_locked(void)
{
    for (int i = 0; i < MAX_TIMERS; i++) {
        if (s_timers[i].in_use && s_timers[i].handle != NULL) {
            esp_timer_stop(s_timers[i].handle);
            esp_timer_delete(s_timers[i].handle);
        }
        s_timers[i].handle = NULL;
        s_timers[i].cb = NULL;
        s_timers[i].arg = NULL;
        s_timers[i].in_use = false;
    }
}

static esp_timer_handle_t schedule_once(uint64_t delay_us, esp_timer_cb_t cb, void *arg)
{
    scheduled_timer_t *slot = NULL;
    for (int i = 0; i < MAX_TIMERS; i++) {
        if (!s_timers[i].in_use) {
            slot = &s_timers[i];
            break;
        }
    }

    if (slot == NULL) {
        ESP_LOGW(TAG, "Timer pool exhausted");
        return NULL;
    }

    slot->in_use = true;
    slot->cb = cb;
    slot->arg = arg;

    esp_timer_create_args_t timer_args = {
        .callback = scheduled_timer_dispatch,
        .arg      = slot,
        .name     = "act_timer",
    };

    esp_timer_handle_t handle = NULL;
    esp_err_t err = esp_timer_create(&timer_args, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_timer_create failed: 0x%x", err);
        slot->in_use = false;
        slot->cb = NULL;
        slot->arg = NULL;
        return NULL;
    }
    slot->handle = handle;

    err = esp_timer_start_once(handle, delay_us);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_timer_start_once failed: 0x%x", err);
        esp_timer_delete(handle);
        slot->handle = NULL;
        slot->cb = NULL;
        slot->arg = NULL;
        slot->in_use = false;
        return NULL;
    }

    return handle;
}

/* ── Public API ─────────────────────────────────────────── */

esp_err_t actuators_init(void)
{
    /* LEDC timer: 5 kHz, 10-bit resolution */
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = BUZZER_SPEED,
        .timer_num       = BUZZER_TIMER,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .freq_hz         = 5000,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC timer config failed: 0x%x", err);
        return err;
    }

    /* LEDC channel: buzzer GPIO */
    ledc_channel_config_t chan_cfg = {
        .speed_mode = BUZZER_SPEED,
        .channel    = BUZZER_CHANNEL,
        .timer_sel  = BUZZER_TIMER,
        .intr_type  = LEDC_INTR_DISABLE,
        .gpio_num   = BUZZER_GPIO,
        .duty       = 0,
        .hpoint     = 0,
    };
    err = ledc_channel_config(&chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC channel config failed: 0x%x", err);
        return err;
    }

    /* Vibrator GPIO: output, initially low */
    gpio_config_t io_cfg = {
        .pin_bit_mask = (1ULL << VIBRATOR_GPIO),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    err = gpio_config(&io_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Vibrator GPIO config failed: 0x%x", err);
        return err;
    }
    gpio_set_level(VIBRATOR_GPIO, 0);

    memset(s_timers, 0, sizeof(s_timers));
    s_remote_severity = SEV_CLEAR;
    s_posture_alert_active = false;
    s_active_mode = SEV_CLEAR;
    s_state_mutex = xSemaphoreCreateMutex();
    if (s_state_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create actuator state mutex");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Actuators initialized (buzzer=GPIO%d, vibrator=GPIO%d)",
             BUZZER_GPIO, VIBRATOR_GPIO);
    return ESP_OK;
}

void actuators_trigger(uint8_t severity)
{
    if (s_state_mutex == NULL) {
        return;
    }

    if (severity > SEV_CRITICAL) {
        ESP_LOGW(TAG, "Unknown severity: 0x%02x", severity);
        return;
    }

    if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
        s_remote_severity = severity;
        apply_mode_locked(compute_mode_locked());
        xSemaphoreGive(s_state_mutex);
    }
}

void actuators_set_posture_alert(bool active)
{
    if (s_state_mutex == NULL) {
        return;
    }

    if (xSemaphoreTake(s_state_mutex, portMAX_DELAY) == pdTRUE) {
        s_posture_alert_active = active;
        apply_mode_locked(compute_mode_locked());
        xSemaphoreGive(s_state_mutex);
    }
}
