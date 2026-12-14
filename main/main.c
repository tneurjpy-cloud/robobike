/*////////////////////////////////////////////////////////////////////////////////
    main.c  ROBOBIKE with WiFi captive portal
////////////////////////////////////////////////////////////////////////////////*/
#include <stdio.h>
#include <esp_log.h>
#include <esp_sleep.h>
#include <driver/gpio.h>

#include "app_config.h"
#include "device_ctl.h"
#include "imu.h"
#include "servo.h"
#include "task_watch.h"
#include "web_server.h"

static const char *TAG = "main";

static void check_sleep_indicator(void)
{
    esp_sleep_source_t cause = esp_sleep_get_wakeup_causes();

    if (cause != ESP_SLEEP_WAKEUP_ALL)
    { // 450ms to do reset to shutdown
        gpio_reset_pin(PIN_LED);
        gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);

        // Flash the LED briefly (30 ms).
        gpio_set_level(PIN_LED, 1);
        app_delay_ms(30);
        gpio_set_level(PIN_LED, 0);

        // Set the timer again and return to deep sleep.
        esp_sleep_enable_timer_wakeup(SLEEP_INTERVAL_MS * 1000ULL);
        esp_deep_sleep_start();
    }
}

// Servo inspection Incoming Quality Control
static void check_servo_incoming(void)
{
    if (gpio_get_level(PIN_ISPCT) != 1)
    {
        return;
    }

    ESP_LOGI(TAG, "Servo Incoming Quality Control");
    servo_set_mot_duty(0.0f, 0.0f);
    servo_set_str_cmd(0.0f, 0.0f);
    servo_set_ex1_angle(STAND_RUN_DEG, 0.0f);
    device_wait_ms(1000);

    for (;;)
    {
        if (gpio_get_level(PIN_ISPCT) == 1)
        { // Break-in mode
            if (app_millis() > 60000u)
            {
                return;
            }
            servo_set_mot_duty((float)STEER_MAX_DEG, 0.0f);
            servo_set_str_cmd((float)STEER_MAX_DEG, 0.0f);
            servo_set_ex1_angle((float)STEER_MAX_DEG, 0.0f);
            device_wait_ms(300);

            servo_set_mot_duty((float)(-STEER_MAX_DEG), 0.0f);
            servo_set_str_cmd((float)(-STEER_MAX_DEG), 0.0f);
            servo_set_ex1_angle((float)(-STEER_MAX_DEG), 0.0f);
            device_wait_ms(300);
        }
        else
        { // neutral, max, min mode
            servo_set_mot_duty((float)(-STEER_MAX_DEG), 0.0f);
            servo_set_str_cmd((float)STEER_MAX_DEG, 0.0f);
            servo_set_ex1_angle(0.0f, 0.0f);
            device_wait_ms(300);
        }
    }
}

static void check_devices(void)
{
    // Steering
    servo_set_str_cmd(15.0f, 0.0f);
    device_wait_ms(250);
    servo_set_str_cmd(0.0f, 0.0f);
    device_wait_ms(250);

    // Motor
    servo_set_mot_duty(10.0f, 0.0f);
    device_wait_ms(150);
    servo_set_mot_duty(0.0f, 0.0f);
    device_wait_ms(250);

    // Stand (ex1)
    servo_set_ex1_angle(saved_cfg.ang_std_nut_deg + STAND_NEUTRAL_OFFSET_DEG + 10.0f, 0.0f);
    device_wait_ms(250);
    servo_set_ex1_angle(saved_cfg.ang_std_nut_deg + STAND_NEUTRAL_OFFSET_DEG, 0.05f);
}

void app_main(void)
{
    int max_steer_count = 0;
    uint32_t last_check_ms;

    check_sleep_indicator();

    esp_log_level_set("*", ESP_LOG_INFO);
    ESP_LOGI(TAG, "Start ROBOBIKE system");
    device_detect_pcb_version();
    device_init();
    printf("PCB version: %d\n", pcb_version);
    printf("PROG_VER=%d DATA_VER=%u SYSID=%s\n", PROG_VER, DATA_VER, device_get_sys_id());
    printf("IMU gx=%f gy=%f gz=%f\n", acc.gx, acc.gy, acc.gz);
    ESP_LOGI(TAG, "OpTime=%lus", (unsigned long)saved_cfg.op_time_s);

    if (imu_init() != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize IMU");
        while (true)
        {
            device_set_led_brightness(LED_BRIGHTNESS_HIGH);
            device_wait_ms(125);
            device_set_led_brightness(LED_BRIGHTNESS_OFF);
            device_wait_ms(125);
        }
    }

    servo_init();
    check_servo_incoming();
    check_devices();

    web_server_start();
    task_watch_print_stats();

    last_check_ms = app_millis();
    for (;;)
    {
        device_wait_ms(100);

        if (auto_en && (str_out_deg >= (STEER_MAX_DEG - 2) || str_out_deg <= -(STEER_MAX_DEG - 2)))
        { // Collision check
            if (max_steer_count >= 5)
            {
                servo_auto_disable();
                servo_set_mot_duty(0.0f, 0.0f);
                device_wait_ms(100);
                servo_set_ex1_angle(saved_cfg.ang_std_nut_deg + STAND_NEUTRAL_OFFSET_DEG, 0.1f);
                servo_set_str_cmd(0.0f, 0.5f);
                max_steer_count = 0;
                device_set_led_brightness(LED_BRIGHTNESS_LOW);
            }
            else
            {
                max_steer_count++;
            }
        }
        else
        {
            max_steer_count = 0;
        }

        if (is_elapsed_ms(&last_check_ms, 100))
        {
            if ((mot_out_pct == 0.0f) && ((app_millis() - last_user_control_ms) >= SLEEP_DURATION_MS))
            {
                device_enter_deep_sleep(SLEEP_INTERVAL_MS);
            }
        }
    }
}
