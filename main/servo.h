/*////////////////////////////////////////////////////////////////////////////////
    servo.h     Servo commands, sweep test & self-balancing control
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <stdbool.h>
#include "app_config.h"

extern float str_cmd0_deg;
extern float str_cmd1_deg;
extern float str_target_deg;
extern float str_out_deg;

extern float mot_cmd_pct;
extern float mot_out_pct;

extern float ex1_cmd_deg;
extern float ex1_out_deg;

extern app_config_t saved_cfg;
extern const app_config_t default_cfg;

extern bool auto_en;
extern bool do_sweep;
extern float swp_sg;
extern volatile bool stop_servo;

void servo_init(void);
void servo_set_mot_duty(float duty_pct, float step);
void servo_wait_mot_duty(void);
void servo_set_str_cmd(float angle_deg, float step);
void servo_wait_str_angle(void);
void servo_set_ex1_angle(float angle_deg, float step);
void servo_wait_ex1_angle(void);
void servo_str_pwm_out(float angle_deg);

void servo_auto_enable(void);
void servo_auto_disable(void);
void servo_setup_roll_gain(void);
void servo_init_sweep(void);
