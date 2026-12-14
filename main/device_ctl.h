/*////////////////////////////////////////////////////////////////////////////////
    device_ctl.h    Hardware init, NVS config, LED & deep sleep
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_adc/adc_oneshot.h"

extern int pcb_version;
extern volatile uint32_t last_user_control_ms;
extern adc_oneshot_unit_handle_t adc1_handle;

void device_init(void);
void device_detect_pcb_version(void);
const char *device_get_sys_id(void);

void nvs_save_config(void);
void nvs_init_config(void);

void device_set_led_brightness(uint32_t brightness);
uint32_t device_get_led_brightness(void);

void device_wait_ms(uint32_t ms);
bool is_elapsed_ms(uint32_t *last_ms, uint32_t interval_ms);
void device_enter_deep_sleep(uint32_t wakeup_ms);
