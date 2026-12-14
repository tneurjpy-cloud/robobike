/*////////////////////////////////////////////////////////////////////////////////
    device_ctl.c (formerly devicectl.c)   ESP32 bicycle system
    2026.04.12      Copyright M.Tanaami

    esp32c3 default nvs size=0x5000
////////////////////////////////////////////////////////////////////////////////*/
#include <stddef.h>
#include <stdio.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_brownout.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_sleep.h>
#include <esp_wifi.h>
#include <nvs.h>
#include <nvs_flash.h>

#include "app_config.h"
#include "device_ctl.h"
#include "imu.h"
#include "servo.h"
#include "servo_pwm.h"

static const char TAG[] = "device_ctl";
static const char *NVS_NAMESPACE = "nvs_data";

int pcb_version = 0;
volatile uint32_t last_user_control_ms = 0;
static volatile uint32_t start_time_s = 0;
static volatile bool can_nvs_write = true;

adc_oneshot_unit_handle_t adc1_handle = NULL;

static void IRAM_ATTR brownout_callback(void)
{
    can_nvs_write = false;
}

// Standard CRC-32 (LSB First)
static uint32_t calc_crc32(const uint8_t *data, uint32_t size)
{
    uint32_t crc = 0xFFFFFFFF;

    for (uint32_t i = 0; i < size; i++)
    {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
        {
            if (crc & 1)
            {
                crc = (crc >> 1) ^ 0xEDB88320;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc ^ 0xFFFFFFFF;
}

static uint32_t calc_config_crc(const app_config_t *cfg)
{
    return calc_crc32((const uint8_t *)cfg, offsetof(app_config_t, crc));
}

const char *device_get_sys_id(void)
{
    static char sys_id[9];
    uint8_t mac[6] = {0};

    esp_wifi_get_mac(WIFI_IF_AP, mac);
    snprintf(sys_id, sizeof(sys_id), "%08lX", (unsigned long)calc_crc32(mac, sizeof(mac)));
    return sys_id;
}

void nvs_save_config(void)
{
    nvs_handle_t nvs_handle;

    if (!can_nvs_write)
    {
        return;
    }

    saved_cfg.ver = DATA_VER;
    saved_cfg.op_time_s = start_time_s + app_millis() / 1000;
    saved_cfg.crc = calc_config_crc(&saved_cfg);

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle) != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to open NVS for write");
        return;
    }

    esp_err_t err = nvs_set_blob(nvs_handle, NVS_NAMESPACE, &saved_cfg, sizeof(saved_cfg));
    if (err == ESP_OK)
    {
        nvs_commit(nvs_handle);
        ESP_LOGI(TAG, "Config saved successfully!");
    }
    else
    {
        ESP_LOGI(TAG, "Failed to save config: %s", esp_err_to_name(err));
    }
    nvs_close(nvs_handle);
}

static bool load_nvs_config(void)
{
    nvs_handle_t nvs_handle;
    bool res = false;

    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle) == ESP_OK)
    {
        size_t sz = sizeof(saved_cfg);
        esp_err_t err = nvs_get_blob(nvs_handle, NVS_NAMESPACE, &saved_cfg, &sz);
        nvs_close(nvs_handle);

        if (err == ESP_OK)
        {
            uint32_t crc = calc_config_crc(&saved_cfg);
            if (crc == saved_cfg.crc)
            {
                if (saved_cfg.ver != DATA_VER)
                {
                    ESP_LOGW(TAG, "Saved DATA_VER mismatch, load default");
                }
                else
                {
                    ESP_LOGI(TAG, "Saved config loaded OK!");
                    res = true;
                }
            }
            else
            {
                ESP_LOGE(TAG, "Saved CRC ERROR, load default");
            }
        }
        else
        {
            ESP_LOGW(TAG, "No saved data found, load default");
        }
    }

    if (res)
    {
        start_time_s = saved_cfg.op_time_s;
    }
    else
    {
        saved_cfg = default_cfg;
        start_time_s = 0;
    }
    return res;
}

void nvs_init_config(void)
{
    nvs_handle_t nvs_handle;
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS init failed!");
        return;
    }

    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &nvs_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed!");
        return;
    }
    nvs_close(nvs_handle);

    if (!load_nvs_config())
    {
        nvs_save_config();
    }
}

bool is_elapsed_ms(uint32_t *last_ms, uint32_t interval_ms)
{
    uint32_t now_ms = app_millis();
    if (now_ms - *last_ms >= interval_ms)
    {
        *last_ms = now_ms;
        return true;
    }
    return false;
}

static void init_led_pwm(void)
{
    ledc_timer_config(&ledc_timer);
    ledc_channel_config(&ledc_channel);
}

void device_set_led_brightness(uint32_t brightness)
{
    ledc_set_duty(LED_MODE, LED_CHANNEL, brightness);
    ledc_update_duty(LED_MODE, LED_CHANNEL);
}

uint32_t device_get_led_brightness(void)
{
    return ledc_get_duty(LED_MODE, LED_CHANNEL);
}

// PCB version check. Detect continuity between PIN_STR and PIN_STR_IN (connected = v5).
// Must be called before PWM timer start.
void device_detect_pcb_version(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_STR_IN),
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_conf);

    io_conf.pin_bit_mask = (1ULL << PIN_STR);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    gpio_config(&io_conf);

    gpio_set_level(PIN_STR, 0);
    esp_rom_delay_us(100);
    bool str_in_initial = gpio_get_level(PIN_STR_IN);

    gpio_set_level(PIN_STR, 1);
    esp_rom_delay_us(100);
    if (gpio_get_level(PIN_STR_IN) != str_in_initial)
    {
        pcb_version = 5;
    }
    else
    {
        pcb_version = 6;
    }
    gpio_set_level(PIN_STR, 0);
}

// Wait milliseconds
// !! Only use in main task !!
void device_wait_ms(uint32_t ms)
{
    uint32_t start_ms = app_millis();

    do
    {
        app_delay_ms(10);
        if (gy_auto_cal_done)
        {
            uint32_t current_brightness = device_get_led_brightness();
            device_set_led_brightness(LED_BRIGHTNESS_OFF);
            app_delay_ms(100);
            device_set_led_brightness(current_brightness);
            gy_auto_cal_done = false;
        }
    } while ((app_millis() - start_ms) < ms);
}

void device_init(void)
{
    esp_brownout_register_callback(brownout_callback);
    nvs_init_config();

    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&init_config, &adc1_handle);

    adc_oneshot_chan_cfg_t adc_cfg = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12,
    };
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_2, &adc_cfg);

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };

    // TP0
    io_conf.pin_bit_mask = (1ULL << PIN_TP0);
    io_conf.mode = GPIO_MODE_OUTPUT;
    gpio_config(&io_conf);
    gpio_set_level(PIN_TP0, 0);

    // Auto-circling IR LED
    io_conf.pin_bit_mask = (1ULL << PIN_IR_LED);
    io_conf.mode = GPIO_MODE_OUTPUT;
    gpio_config(&io_conf);
    gpio_set_level(PIN_IR_LED, 0);

    // Auto-circling photo diode
    io_conf.pin_bit_mask = (1ULL << PIN_IR_PTR);
    io_conf.mode = GPIO_MODE_INPUT;
    gpio_config(&io_conf);

    // IO20
    io_conf.pin_bit_mask = (1ULL << PIN_UART_TX);
    io_conf.mode = GPIO_MODE_OUTPUT;
    gpio_config(&io_conf);
    gpio_set_level(PIN_UART_TX, 0);

    // Inspection mode switch
    io_conf.pin_bit_mask = (1ULL << PIN_ISPCT);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    gpio_config(&io_conf);

    init_led_pwm();
    device_set_led_brightness(LED_BRIGHTNESS_LOW);
    ESP_LOGI(TAG, "device init done");
}

// Deep sleep: if wakeup_ms == 0, sleep without timer wakeup
void device_enter_deep_sleep(uint32_t wakeup_ms)
{
    ESP_LOGI(TAG, "Sleeping: %lums", (unsigned long)wakeup_ms);

    nvs_save_config();
    stop_servo = true;
    app_delay_ms(100);
    esp_wifi_stop();
    esp_wifi_deinit();
    imu_sleep();
    ledc_stop(LED_MODE, LED_CHANNEL, 0);
    gpio_reset_pin(PIN_LED);
    gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_LED, 0);
    gpio_set_level(PIN_TP0, 0);
    gpio_set_level(PIN_IR_LED, 0);
    gpio_set_level(PIN_UART_TX, 0);
    gpio_set_level(PIN_ISPCT, 0);

    if (wakeup_ms != 0)
    {
        esp_sleep_enable_timer_wakeup((uint64_t)wakeup_ms * 1000ULL);
    }
    esp_deep_sleep_start();
}
