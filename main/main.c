/*
    ROBOBIKE with WiFi captive portal
*/

#include "project.h"

static const char *TAG = "main";

////////////////////////////////////////////////////////////////////////
void check_sleep_indicator(void)
{
    esp_sleep_source_t cause = esp_sleep_get_wakeup_causes();

    if (cause != ESP_SLEEP_WAKEUP_ALL)
    { // 450ms to do reset to shutdown
        gpio_reset_pin(GPIO_LED);
        gpio_set_direction(GPIO_LED, GPIO_MODE_OUTPUT);

        // Flash the LED briefly (30 ms).
        gpio_set_level(GPIO_LED, 1);
        vTaskDelay(pdMS_TO_TICKS(30));
        gpio_set_level(GPIO_LED, 0);

        // Set the timer again and return to deep sleep.
        esp_sleep_enable_timer_wakeup(SLEEPINTERVAL * 1000ULL); // usec
        esp_deep_sleep_start();
    }
}

// servo inspection Incoming Quality Control
static void servoIncomingCheck()
{
    if (gpio_get_level(GPIO_ISPCT) == 1)
    {
        ESP_LOGI(TAG, "Servo Incoming Quality Control");
        set_mot_duty(0.0f, 0.0f);
        set_str_cmd(0.0f, 0.0f);
        set_ex1_angle(STD_RUN, 0.0f);
        waitms(1000);

        for (;;)
        {
            if (gpio_get_level(GPIO_ISPCT) == 1)
            {                          // Break-in mode
                if (millis() > 60000u) // 1 minute
                {
                    return;
                }
                set_mot_duty((float)STRMAX, 0.0f);
                set_str_cmd((float)STRMAX, 0.0f);
                set_ex1_angle((float)STRMAX, 0.0f);
                waitms(300);

                set_mot_duty((float)(-STRMAX), 0.0f);
                set_str_cmd((float)(-STRMAX), 0.0f);
                set_ex1_angle((float)(-STRMAX), 0.0f);
                waitms(300);
            }
            else
            {                                         // nutral,max,min mode
                set_mot_duty((float)(-STRMAX), 0.0f); // min
                set_str_cmd((float)(STRMAX), 0.0f);   // max
                set_ex1_angle(0.0f, 0.0f);            // nut
                waitms(300);
            }
        }
    }
}

// servo test
static void deviceCheck()
{
    // str
    set_str_cmd(15.0f, 0.0f);
    waitms(250);
    set_str_cmd(0.0f, 0.0f);
    waitms(250);

    // mot
    set_mot_duty(10.0f, 0.0f);
    waitms(150);
    set_mot_duty(0.0f, 0.0f);
    waitms(250);

    // ex1
    set_ex1_angle(saved.ang_std_nut + STD_STD_NUT + 10.0f, 0.0f);
    waitms(250);
    set_ex1_angle(saved.ang_std_nut + STD_STD_NUT, 0.05f);
}

void app_main(void)
{
    int maxcount = 0;
    uint32_t lastdone;

    check_sleep_indicator();

    esp_log_level_set("*", ESP_LOG_INFO);
    ESP_LOGI(TAG, "Start ROBOBIKE system");
    chk_PCBver();
    userdeviceinit();
    printf("PCB version: %d\n", PCBver);
    printf("PROGVER=%d DATAVER=%u SYSID=%s\n", PROGVER, DATAVER, SysID());
    printf("IMU gx=%f gy=%f gz=%f\n", acc.gx, acc.gy, acc.gz);
    ESP_LOGI(TAG, "OpTime=%lus\n", saved.op_time_s);

    if (IMU_init() != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to initialize IMU");
        while (true)
        {
            set_led_brightness(LEDHIGH);
            waitms(125);
            set_led_brightness(LEDOFF);
            waitms(125);
        }
    }

    servo_init();
    servoIncomingCheck();
    deviceCheck();

    webserver_start();

    showTasks();

    lastdone = millis();
    for (;;)
    {
        waitms(100);

        if (auto_en && (str_out >= (STRMAX - 2) || str_out <= -(STRMAX - 2)))
        { // Collision check
            if (maxcount >= 5)
            {
                auto_disable();
                set_mot_duty(0.f, 0.f);
                waitms(100);
                set_ex1_angle(saved.ang_std_nut + STD_STD_NUT, 0.1f);
                set_str_cmd(0.f, 0.5f);
                maxcount = 0;
                set_led_brightness(LEDLOW);
            }
            else
            {
                maxcount++;
            }
        }
        else
        {
            maxcount = 0;
        }

        if (isNms(&lastdone, 100))
        {
            if ((mot_out == 0.0f) && ((millis() - userLastControlTime) >= SLEEP_DURATION_MS))
            {
                deepSleep(SLEEPINTERVAL);
            }
        }
    }
}
