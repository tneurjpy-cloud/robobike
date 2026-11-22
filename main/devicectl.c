/*///////////////////////////////////////////////////////////////////////////////////
    userdevice.c    ESP32 bicycle system
    2026.04.12      Copyright M.Tanaami

    esp32c3 default nvs size=0x5000
///////////////////////////////////////////////////////////////////////////////////*/
#include "project.h"
#include "esp_brownout.h"

static const char TAG[] = "userdevice";
// Deviation

int PCBver = 0;

volatile uint32_t userLastControlTime = 0; // for sleep check counter
volatile uint32_t startTime;
// ADC1 unit handle
adc_oneshot_unit_handle_t adc1_handle;

static const char *NVSname = "nvs_data";
static volatile bool can_NVS_write = true;

/////////////////////////////////////////////////////////////////////////////////////
void IRAM_ATTR brownout_callback(void)
{
    can_NVS_write = false;
}

/////////////////////////////////////////////////////////////////////////////////////
/* Standard CRC-32 (Ethernet, PNG, ZIP, etc.) - LSB First */
static uint32_t getCRC32(const uint8_t *p, uint32_t size)
{
    uint32_t crc = 0xFFFFFFFF;

    for (uint32_t i = 0; i < size; i++)
    {
        crc ^= p[i]; /* XOR with the least significant byte */

        for (int j = 0; j < 8; j++)
        {
            if (crc & 1)
                /* Bit-reflected value of standard polynomial 0x04C11DB7 */
                crc = (crc >> 1) ^ 0xEDB88320;
            else
                crc >>= 1;
        }
    }
    return crc ^ 0xFFFFFFFF; /* Final XOR */
}

static uint32_t getCRC_Tsave(TSave *data)
{
    uint8_t *p = (uint8_t *)data;
    return getCRC32(p, offsetof(TSave, CRC));
}

// get system ID = Serial-Code
char *SysID()
{
    static char sisid[9];
    uint8_t mac[6];

    esp_wifi_get_mac(WIFI_IF_AP, mac); // STA or AP
    sprintf(sisid, "%08lX", getCRC32((uint8_t *)mac, sizeof(mac)));
    return sisid;
}

void savenvs()
{
    nvs_handle_t hNVS;

    if (!can_NVS_write)
    {
        return;
    }

    saved.ver = DATAVER;
    saved.op_time_s = startTime + millis() / 1000; // update operation time in seconds
    saved.CRC = getCRC_Tsave(&saved);

    nvs_open(NVSname, NVS_READWRITE, &hNVS);
    esp_err_t err = nvs_set_blob(hNVS, NVSname, &saved, sizeof(saved));
    if (err == ESP_OK)
    {
        nvs_commit(hNVS);
        ESP_LOGI(TAG, "Struct saved successfully!");
    }
    else
    {
        ESP_LOGI(TAG, "Failed to save struct: %s", esp_err_to_name(err));
    }
    nvs_close(hNVS);
}

static bool loadnvs()
{
    nvs_handle_t hNVS;
    uint32_t CRC;
    bool res = false;

    nvs_open(NVSname, NVS_READWRITE, &hNVS);
    size_t sz = sizeof(saved);
    esp_err_t err = nvs_get_blob(hNVS, NVSname, &saved, &sz);
    nvs_close(hNVS);

    if (err == ESP_OK)
    {
        CRC = getCRC_Tsave(&saved);
        if (CRC == saved.CRC)
        {
            if (saved.ver != DATAVER)
            {
                ESP_LOGW(TAG, "Saved DATAVER is not same, load default");
            }
            else
            {
                ESP_LOGI(TAG, "Saved loaded OK!");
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

    if (res)
    {
        startTime = saved.op_time_s;
    }
    else
    {
        saved = savedefault;
        startTime = 0;
    }
    return res;
}

void nvs_init()
{
    nvs_handle_t hNVS;

    // 1. Initialize NVS.
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init(); // need initialize again
    }

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS init failed!");
        return;
    }

    err = nvs_open(NVSname, NVS_READWRITE, &hNVS);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed!");
        return;
    }
    nvs_close(hNVS);

    if (!loadnvs())
    {
        savenvs();
    }
}

////////// Check N ms term ///////////
bool isNms(uint32_t *lastNms, uint32_t Nms)
{
    uint32_t a;

    a = millis();
    if (a - *lastNms >= Nms)
    {
        *lastNms = a;
        return true;
    }
    else
    {
        return false;
    }
}

static void init_led_pwm(void)
{
    ledc_timer_config(&ledc_timer);

    ledc_channel_config(&ledc_channel);
}

// brightness: 0〜255
void set_led_brightness(uint32_t brightness)
{
    ledc_set_duty(LED_MODE, LED_CHANNEL, brightness);
    ledc_update_duty(LED_MODE, LED_CHANNEL);
}

uint32_t get_led_brightness()
{
    return ledc_get_duty(LED_MODE, LED_CHANNEL);
}

// PCB version check. Detect for continuity in the PCB: connected=ver 5
// do before PWM timer start
void chk_PCBver()
{
    gpio_config_t io_conf;
    bool IO_8_is_high = false;

    io_conf.pin_bit_mask = (1ULL << IO_8);    // Configure IO_8 to detect the servo signal on PCB v5 and earlier.
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE; // PULLDOWN
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    io_conf.pin_bit_mask = (1ULL << GPIO_STR); // FOR STR servo PWM GPIO_STR(IO_5)
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    gpio_set_level(GPIO_STR, 0);
    esp_rom_delay_us(100);
    IO_8_is_high = gpio_get_level(IO_8);

    gpio_set_level(GPIO_STR, 1);
    esp_rom_delay_us(100);
    if (gpio_get_level(IO_8) != IO_8_is_high)
    {
        PCBver = 5; // PCB v05
    }
    else
    {
        PCBver = 6; // PCB v06
    }
    gpio_set_level(GPIO_STR, 0);
}

////////////////////////////////////////////////////////////////////////////////
// wait milisec
// !! Only use in main task !!
void waitms(uint32_t t)
{
    uint32_t start = millis();

    do
    {
        vTaskDelayms(10);
        if (gy_auto_cal_done)
        { // dim
            uint32_t current_brightness = get_led_brightness();
            set_led_brightness(0);
            vTaskDelayms(100);
            set_led_brightness(current_brightness);
            gy_auto_cal_done = false;
        }
    } while ((millis() - start) < t);
}

void userdeviceinit()
{
    gpio_config_t io_conf;

    esp_brownout_register_callback(brownout_callback);
    nvs_init(); // nvs memory read

    // Configure the ADC1 unit.
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&init_config, &adc1_handle);

    // Configure ADC1_CHANNEL_2 (GPIO 2).
    adc_oneshot_chan_cfg_t config = {
        .bitwidth = ADC_BITWIDTH_12, // 12-bit resolution (0-4095)
        .atten = ADC_ATTEN_DB_12,    // Approximate measurement range: 0.1 V to 2.8 V
    };
    adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_2, &config);

    // IO0 TP0
    io_conf.pin_bit_mask = (1ULL << IO_0);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level(IO_0, 0);

    // IO1 FOR autoCircling, IR LED
    io_conf.pin_bit_mask = (1ULL << GPIO_IR_LED);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level(GPIO_IR_LED, 0);

    // IO2 FOR autoCircling, photo diode
    io_conf.pin_bit_mask = (1ULL << GPIO_IR_PTR);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    // IO20
    io_conf.pin_bit_mask = (1ULL << IO_20);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level(IO_20, 0);

    // IO21 for INSPECTION MODE CHANGE
    io_conf.pin_bit_mask = (1ULL << GPIO_ISPCT);
    io_conf.mode = GPIO_MODE_INPUT;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_ENABLE;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    // LED1  setup
    init_led_pwm();
    set_led_brightness(LEDLOW);
    ESP_LOGI(TAG, "user device init done");
}

//// deep sleep [sec]seconds /////////////////////////////////////////
//// msec: if 0, sleep without wakeup
void deepSleep(uint32_t wup)
{
    ESP_LOGI(TAG, "Sleeping: %ums", wup);

    savenvs();
    stopServo = true;
    vTaskDelayms(100);
    esp_wifi_stop();
    esp_wifi_deinit();
    IMU_sleep();
    ledc_stop(LED_MODE, LED_CHANNEL, 0); 
    gpio_reset_pin(GPIO_LED);
    gpio_set_direction(GPIO_LED, GPIO_MODE_OUTPUT);
    gpio_set_level(GPIO_LED, 0);
    gpio_set_level(IO_0, 0);
    gpio_set_level(IO_1, 0);
    gpio_set_level(IO_20, 0);
    gpio_set_level(IO_21, 0);

    if (wup != 0)
    {
        esp_sleep_enable_timer_wakeup((uint64_t)wup * 1000ULL); // usec
    }
    esp_deep_sleep_start();
}
