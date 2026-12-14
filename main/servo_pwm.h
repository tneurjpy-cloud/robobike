/*////////////////////////////////////////////////////////////////////////////////
    servo_pwm.h     Interleaved servo PWM & sync timer
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <stdint.h>
#include <driver/ledc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

extern uint32_t servo_freq_hz;
extern float servo_term_s;
extern float servo_pulse_us[3];
extern TaskHandle_t control_task_handle;

extern const ledc_timer_config_t ledc_timer;
extern const ledc_channel_config_t ledc_channel;

void servo_pwm_init(void);
void servo_pwm_setup_pulse(int ch, int seq);
