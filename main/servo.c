/*////////////////////////////////////////////////////////////////////////////////
    servo.c

    Servo control timer chart (4 stages, 4000-us frame, shared by all servos)
    2026.11.04 chg. for PCB v6
////////////////////////////////////////////////////////////////////////////////*/
#include <math.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app_config.h"
#include "control.h"
#include "device_ctl.h"
#include "imu.h"
#include "servo.h"
#include "servo_pwm.h"
#include "web_api.h"

static const char TAG[] = "servo";

float str_cmd0_deg = 0.0f;   // +-90.0 deg (+: Left turn)
float str_cmd1_deg = 0.0f;
float str_target_deg = 0.0f;
float str_out_deg = 0.0f;
static float str_step = 0.0f;

float mot_cmd_pct = 0.0f;    // +-100.0 %
float mot_out_pct = 0.0f;
static float mot_step = 0.0f;

float ex1_cmd_deg = 0.0f;    // +-90.0 deg
float ex1_out_deg = 0.0f;
static float ex1_step = 0.0f;

app_config_t saved_cfg;
static float gain_roll_using = 0.0f;
float *yaw_coeff = NULL;
volatile bool stop_servo = false;
bool auto_en = false;

const app_config_t default_cfg = {
    .ver = DATA_VER,
    .op_time_s = 0,
    .is_checked = false,
    .gain_str = 0.028f,
    .gain_str_diff = 0.030f,
    .gain_w_roll = 13.0f,
    .acc_offset = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},
    .acc_dir = {0.0f, 0.0f, 0.0f, 0.0175f, 0.9996f, 0.0f},
    .str_diff_alpha = 0.040f,
    .str0_deg = 0,
    .mot_spd_pct = 50,
    .ang_std_nut_deg = 20,
    .run_coeff = 0.0f,
    .yaw_coeff = 0.010f,
    .str_turn_deg = 40,
    .str_cmd_speed_dps = 20,
    .auto_circling = false,
    .auto_circ_gain = 0.75f,
    .spd_adj_gain0 = 1.65f,
    .wifi_ch = 0,
};

// Sine-wave sweep parameters
#define SWEEP_START_FREQ_HZ     0.3f
#define SWEEP_END_FREQ_HZ       40.0f
#define SWEEP_DURATION_S        30.0f
#define TWO_PI                  6.2831853f
#define SWEEP_WIDTH_DEG         5.0f

bool do_sweep = false;
float swp_sg = 0.0f;
static float sweep_time_s = 0.0f;
static float sweep_phase_rad = 0.0f;
static float sweep_freq_hz = SWEEP_START_FREQ_HZ;
static float sweep_freq_mult = 1.0f;
static float sweep_amplitude_deg = SWEEP_WIDTH_DEG;

static float interp_linear(float x, const float xt[], const float yt[], int n)
{
    if (x <= xt[0])
    {
        return yt[0];
    }

    int i = 1;
    while (x > xt[i] && i < (n - 1))
    {
        i++;
    }

    float dx = xt[i] - xt[i - 1];
    if (dx <= 0.0f)
    {
        return yt[i - 1];
    }
    return ((yt[i] - yt[i - 1]) * (x - xt[i - 1])) / dx + yt[i - 1];
}

static float step_toward(float current, float target, float step)
{
    if (step == 0.0f)
    {
        return target;
    }
    float diff = target - current;
    if (diff > step)
    {
        return current + step;
    }
    if (diff < -step)
    {
        return current - step;
    }
    return target;
}

static float clamp_pulse_us(float pulse_us)
{
    if (pulse_us < (float)PWM_MIN_US)
    {
        return (float)PWM_MIN_US;
    }
    if (pulse_us > (float)PWM_MAX_US)
    {
        return (float)PWM_MAX_US;
    }
    return pulse_us;
}

void servo_init_sweep(void)
{
    sweep_phase_rad = 0.0f;
    sweep_time_s = 0.0f;
    do_sweep = true;
    sweep_freq_hz = SWEEP_START_FREQ_HZ;
    float total_steps = SWEEP_DURATION_S * (float)servo_freq_hz;
    sweep_freq_mult = powf(SWEEP_END_FREQ_HZ / SWEEP_START_FREQ_HZ, 1.0f / total_steps);
    sweep_amplitude_deg = SWEEP_WIDTH_DEG;
    if (mot_out_pct != 0.0f)
    {
        sweep_amplitude_deg *= 0.01f;
    }
}

static float get_sweep_sine_value(void)
{
    if (!do_sweep)
    {
        return 0.0f;
    }

    sweep_phase_rad += TWO_PI * sweep_freq_hz * servo_term_s;
    if (sweep_phase_rad >= TWO_PI)
    {
        sweep_phase_rad -= TWO_PI;
    }

    float sine_value = sinf(sweep_phase_rad);

    if (sweep_freq_hz < SWEEP_END_FREQ_HZ)
    {
        sweep_freq_hz *= sweep_freq_mult;
    }
    else
    {
        sweep_freq_hz = SWEEP_END_FREQ_HZ;
    }

    sweep_time_s += servo_term_s;
    if (sweep_time_s >= SWEEP_DURATION_S)
    {
        sweep_time_s = 0.0f;
        sweep_phase_rad = 0.0f;
        sweep_freq_hz = SWEEP_START_FREQ_HZ;
        do_sweep = false;
        sine_value = 0.0f;
    }

    return sine_value * sweep_amplitude_deg;
}

void servo_auto_enable(void)
{
    auto_en = true;
}

void servo_auto_disable(void)
{
    auto_en = false;
}

void servo_set_ex1_angle(float angle_deg, float step)
{
    ex1_step = step;
    if (pcb_version >= 6)
    {
        angle_deg -= 20.0f; // side stand
    }
    ex1_cmd_deg = angle_deg;
}

void servo_wait_ex1_angle(void)
{
    ESP_LOGI(TAG, "wait ex1");
    while (ex1_cmd_deg != ex1_out_deg)
    {
        app_delay_ms(10);
    }
}

static void update_ex1_out(void)
{
    ex1_out_deg = step_toward(ex1_out_deg, ex1_cmd_deg, ex1_step);
    servo_pulse_us[SERVO_CH_EX1] = clamp_pulse_us((ex1_out_deg * ANGLE_TO_PULSE_US) + (float)PWM_NEUTRAL_US);
}

void servo_wait_mot_duty(void)
{
    while (mot_cmd_pct != mot_out_pct)
    {
        app_delay_ms(10);
    }
}

void servo_set_mot_duty(float duty_pct, float step)
{
    mot_cmd_pct = duty_pct;
    mot_step = step;
}

static void update_mot_out(void)
{
    mot_out_pct = step_toward(mot_out_pct, mot_cmd_pct, mot_step);
    servo_pulse_us[SERVO_CH_MOT] = clamp_pulse_us((mot_out_pct * ANGLE_TO_PULSE_US) + (float)PWM_NEUTRAL_US);
}

void servo_set_str_cmd(float angle_deg, float step)
{
    str_step = step;
    str_cmd0_deg = angle_deg;
}

#define MIN_SPEED_PCT   (-MOTOR_BACK_SPEED_PCT)
#define SPEED_RANGE_INV (1.0f / (float)(MOTOR_MAX_PCT - MIN_SPEED_PCT))

static void update_str_easing(void)
{
    switch (run_state)
    {
    case RUN_STATE_INNER_CORRECT:
        str_cmd1_deg = str_cmd0_deg * saved_cfg.auto_circ_gain;
        str_target_deg = str_cmd1_deg;
        break;
    default:
    {
        float stp = 1.0f;
        if (mot_out_pct >= MIN_SPEED_PCT)
        {
            stp += (mot_out_pct - (float)MIN_SPEED_PCT) * SPEED_RANGE_INV;
        }
        stp *= str_step;
        str_cmd1_deg = str_cmd0_deg;
        str_target_deg = step_toward(str_target_deg, str_cmd1_deg, stp);
        break;
    }
    }
}

void servo_str_pwm_out(float angle_deg)
{
    float pulse_us = (angle_deg + (float)saved_cfg.str0_deg) * ANGLE_TO_PULSE_US + (float)PWM_NEUTRAL_US;
    servo_pulse_us[SERVO_CH_STR] = clamp_pulse_us(pulse_us);
}

void servo_wait_str_angle(void)
{
    ESP_LOGI(TAG, "wait str");
    while (str_target_deg != str_cmd1_deg)
    {
        app_delay_ms(10);
    }
}

/*
  multiple for gain_roll_using
    |       *           1.65
    |               *   1.0
    |
    0-------20------50--speed
*/
static const float spd_gain_tbl_x[] = {20.0f, 50.0f};
static const float spd_adj_gain0_nominal = 1.65f;
static float spd_gain_tbl_y[] = {1.65f, 1.0f};

void servo_setup_roll_gain(void)
{
    if (saved_cfg.spd_adj_gain0 == 0.0f)
    {
        saved_cfg.spd_adj_gain0 = spd_adj_gain0_nominal;
    }
    spd_gain_tbl_y[0] = saved_cfg.spd_adj_gain0;
    gain_roll_using = saved_cfg.gain_w_roll *
                      interp_linear((float)saved_cfg.mot_spd_pct, spd_gain_tbl_x, spd_gain_tbl_y,
                                    (int)(sizeof(spd_gain_tbl_y) / sizeof(spd_gain_tbl_y[0])));
}

// 100-170us to do this
static void run_gyro_service_loop(void)
{
    static float last_str_dev = 0.0f;
    static float str_diff_lpf = 0.0f;

    gpio_set_level(PIN_TP0, 1); // 20~60us to do
    servo_str_pwm_out(str_out_deg); // Fallback to previous value if late
    servo_pwm_setup_pulse(SERVO_CH_STR, 1);
    imu_get_data();

    if (auto_en)
    { // Self-balancing control calculation
        float str_dev = str_target_deg - str_out_deg;
        float str_dev_diff = (str_dev - last_str_dev) * (float)servo_freq_hz;
        str_diff_lpf = (1.0f - saved_cfg.str_diff_alpha) * str_diff_lpf + saved_cfg.str_diff_alpha * str_dev_diff;
        float w_roll_cmd = str_dev * saved_cfg.gain_str + str_diff_lpf * saved_cfg.gain_str_diff;
        float w_roll_dev = w_roll_cmd - imu_get_roll_dps();
        str_out_deg -= w_roll_dev * gain_roll_using * servo_term_s;
        last_str_dev = str_dev;
    }
    else
    { // Servo response sweep test
        swp_sg = get_sweep_sine_value();
        last_str_dev = 0.0f;
        str_diff_lpf = 0.0f;
        str_out_deg = str_target_deg + swp_sg;
        if (imu_calibrate_zero())
        {
            saved_cfg.acc_offset = acc_offset;
        }
    }

    servo_str_pwm_out(str_out_deg);
    servo_pwm_setup_pulse(SERVO_CH_STR, 1);
    gpio_set_level(PIN_TP0, 0);
}

static void control_task(void *pv_parameters)
{
    (void)pv_parameters;
    for (;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        gpio_set_level(PIN_IR_LED, 1);
        run_gyro_service_loop();
        control_update_steer();
        gpio_set_level(PIN_IR_LED, 0);

        update_mot_out();
        update_ex1_out();
        update_str_easing();
        web_api_log_control_data();
    }
}

void servo_init(void)
{
    yaw_coeff = &saved_cfg.yaw_coeff;
    xTaskCreate(control_task, "ControlTask", 2048, NULL, configMAX_PRIORITIES - 1, &control_task_handle);
    servo_pwm_init();
}
