/******************************************************************************
    servo_pwm.c (formerly PWMuse.c)    2026.12.15  ROBOBIKEJP.COM  JAPAN

    == : H level, task exec
    __ : L level or stop, task sleep
    -- : TIMER count up, PWM pause
    +  : start, resume
    |  : fire interrupt

LEDC_CHANNEL_1, 0, 2 --> GPIO_STR, DRV, EX1 (variable duty from 0% to 100%)
PWMstr(FSYNC) s0           s1            s2           s3          s4  pause
    ____+============+=============+=======_____+____________+_________---__+====
             800us        800us         800us        800us       800 + 375us
sync_timer
 sync_step     cb0           cb1           cb2          cb3          cb4
    ____+-------|-------------|-------------|------------|------------|_____+----
        0      450us        1300us        2100us       2900us       3700us 4375us
CtrlTask
    _____________+===____________________________________________________________

For PCB V5, cb0 delay=100us, pause=0
For PCB V6, cb0 delay=450us, pause=375us or variable

* GPIO_STR=FSYNC external edge input to IMU
******************************************************************************/
#include <stddef.h>
#include <driver/gpio.h>
#include <driver/gptimer.h>
#include <driver/ledc.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_rom_sys.h>

#include "app_config.h"
#include "device_ctl.h"
#include "imu.h"
#include "servo.h"
#include "servo_pwm.h"

static const char TAG[] = "servo_pwm";

typedef enum
{
    SYNC_STEP_CB0 = 0,
    SYNC_STEP_CB1,
    SYNC_STEP_CB2,
    SYNC_STEP_CB3,
    SYNC_STEP_CB4
} sync_cb_step_t;

#define STAGE_INTERVAL_US   800
#define FIRST_DELAY_V5_US   100
#define FIRST_DELAY_V6_US   450
#define PWM_PAUSE_US        (IMU_ODR_TERM_US * 7 - (STAGE_INTERVAL_US * 5)) // 4375 - 4000 = 375 us
#define SEQ_LOW             (-1)

uint32_t servo_freq_hz = 0;
float servo_term_s = 0.0f;
TaskHandle_t control_task_handle = NULL;
float servo_pulse_us[3] = {0}; // 800-2200 us [mot, str, ex1]

static volatile sync_cb_step_t sync_step = SYNC_STEP_CB0;
static gptimer_handle_t sync_timer = NULL;
static gptimer_alarm_config_t first_alarm = {0};
static uint32_t pwm_pause_us = PWM_PAUSE_US;

static volatile uint32_t servo_duty[3][3] = {
    {PWM_DUTY_100, 0, 0},
    {PWM_DUTY_100, 0, 0},
    {PWM_DUTY_100, 0, 0},
};

static const ledc_timer_config_t servo_pwm_timer = {
    .speed_mode = LED_MODE,
    .duty_resolution = LEDC_TIMER_12_BIT,
    .timer_num = LEDC_TIMER_1,
    .freq_hz = (1000000ul / STAGE_INTERVAL_US), // 1250 Hz (800 us per stage)
    .clk_cfg = LEDC_AUTO_CLK,
};

static const ledc_channel_config_t svch_mot = {
    .speed_mode = LED_MODE,
    .timer_sel = LEDC_TIMER_1,
    .channel = LEDC_CHANNEL_0,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = PIN_DRV,
    .duty = PWM_DUTY_0,
    .hpoint = 0,
};

static const ledc_channel_config_t svch_str = {
    .speed_mode = LED_MODE,
    .timer_sel = LEDC_TIMER_1,
    .channel = LEDC_CHANNEL_1,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = PIN_STR,
    .duty = PWM_DUTY_100,
    .hpoint = 0,
};

static ledc_channel_config_t svch_ex1 = {
    .speed_mode = LED_MODE,
    .timer_sel = LEDC_TIMER_1,
    .channel = LEDC_CHANNEL_2,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = 255, // Set dynamically by PCB version
    .duty = PWM_DUTY_0,
    .hpoint = 0,
};

static const ledc_channel_t servo_channels[3] = {
    LEDC_CHANNEL_0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
};

// Status LED PWM configuration (referenced by device_ctl.c)
const ledc_timer_config_t ledc_timer = {
    .speed_mode = LED_MODE,
    .timer_num = LED_TIMER,
    .duty_resolution = LED_RESOLUTION,
    .freq_hz = LED_FREQ_HZ,
    .clk_cfg = LEDC_AUTO_CLK,
};

const ledc_channel_config_t ledc_channel = {
    .gpio_num = PIN_LED,
    .speed_mode = LED_MODE,
    .channel = LED_CHANNEL,
    .timer_sel = LED_TIMER,
    .duty = 0,
    .hpoint = 0,
};

static void setup_servo_duty(int ch)
{
    uint32_t duty1 = (uint32_t)((servo_pulse_us[ch] - (float)STAGE_INTERVAL_US) *
                                ((float)PWM_DUTY_100 / (float)STAGE_INTERVAL_US));
    if (duty1 <= PWM_DUTY_100)
    {
        servo_duty[ch][1] = duty1;
        servo_duty[ch][2] = PWM_DUTY_0;
    }
    else
    {
        servo_duty[ch][1] = PWM_DUTY_100;
        servo_duty[ch][2] = duty1 - PWM_DUTY_100;
    }
}

static void register_next_pwm_duty(int ch, int seq)
{
    ledc_channel_t lch = servo_channels[ch];

    if (seq <= SEQ_LOW)
    {
        ledc_set_duty(LED_MODE, lch, PWM_DUTY_0);
    }
    else
    {
        ledc_set_duty(LED_MODE, lch, servo_duty[ch][seq]);
    }
    ledc_update_duty(LED_MODE, lch);
}

void servo_pwm_setup_pulse(int ch, int seq)
{
    setup_servo_duty(ch);
    register_next_pwm_duty(ch, seq);
}

static bool IRAM_ATTR sync_timer_isr_cb(
    gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    (void)edata;
    (void)user_ctx;

    gptimer_alarm_config_t next_alarm = {0};
    next_alarm.flags.auto_reload_on_alarm = false;
    BaseType_t higher_prio_woken = pdFALSE;
    bool yield_required = false;

    switch (sync_step)
    {
    case SYNC_STEP_CB0:
        vTaskNotifyGiveFromISR(control_task_handle, &higher_prio_woken);
        register_next_pwm_duty(SERVO_CH_MOT, 0);
        register_next_pwm_duty(SERVO_CH_EX1, 0);

        next_alarm.alarm_count = first_alarm.alarm_count + STAGE_INTERVAL_US;
        gptimer_set_alarm_action(timer, &next_alarm);
        yield_required = (higher_prio_woken == pdTRUE);
        sync_step++;
        break;

    case SYNC_STEP_CB1:
        register_next_pwm_duty(SERVO_CH_STR, 2);
        servo_pwm_setup_pulse(SERVO_CH_MOT, 1);
        servo_pwm_setup_pulse(SERVO_CH_EX1, 1);

        next_alarm.alarm_count = first_alarm.alarm_count + STAGE_INTERVAL_US * 2;
        gptimer_set_alarm_action(timer, &next_alarm);
        sync_step++;
        break;

    case SYNC_STEP_CB2:
        register_next_pwm_duty(SERVO_CH_STR, SEQ_LOW);
        register_next_pwm_duty(SERVO_CH_MOT, 2);
        register_next_pwm_duty(SERVO_CH_EX1, 2);

        next_alarm.alarm_count = first_alarm.alarm_count + STAGE_INTERVAL_US * 3;
        gptimer_set_alarm_action(timer, &next_alarm);
        sync_step++;
        break;

    case SYNC_STEP_CB3:
        register_next_pwm_duty(SERVO_CH_MOT, SEQ_LOW);
        register_next_pwm_duty(SERVO_CH_EX1, SEQ_LOW);

        next_alarm.alarm_count = first_alarm.alarm_count + STAGE_INTERVAL_US * 4;
        gptimer_set_alarm_action(timer, &next_alarm);
        sync_step++;
        break;

    case SYNC_STEP_CB4:
        register_next_pwm_duty(SERVO_CH_STR, 0);
        sync_step = SYNC_STEP_CB0;
        gptimer_stop(timer);

        // PLL synchronize to IMU ODR
        if (pcb_version <= 5)
        {
            pwm_pause_us = PWM_PAUSE_US;
        }
        else if (fsync_time_delta < first_alarm.alarm_count - 5)
        {
            pwm_pause_us = PWM_PAUSE_US - 2;
        }
        else if (fsync_time_delta < first_alarm.alarm_count)
        {
            pwm_pause_us = PWM_PAUSE_US - 1;
        }
        else if (fsync_time_delta < first_alarm.alarm_count + 1)
        {
            pwm_pause_us = PWM_PAUSE_US;
        }
        else if (fsync_time_delta < first_alarm.alarm_count + 6)
        {
            pwm_pause_us = PWM_PAUSE_US + 1;
        }
        else
        {
            pwm_pause_us = PWM_PAUSE_US + 2;
        }

        ledc_timer_pause(LED_MODE, servo_pwm_timer.timer_num);
        esp_rom_delay_us(pwm_pause_us);
        ledc_timer_resume(LED_MODE, servo_pwm_timer.timer_num);
        break;
    }
    return yield_required;
}

static void IRAM_ATTR gpio_pulse_in_isr_handler(void *arg)
{
    (void)arg;
    if (sync_step != SYNC_STEP_CB0)
    {
        return;
    }
    gptimer_set_raw_count(sync_timer, 0);
    gptimer_set_alarm_action(sync_timer, &first_alarm);
    gptimer_start(sync_timer);
}

void servo_pwm_init(void)
{
    gptimer_event_callbacks_t cbs = {
        .on_alarm = sync_timer_isr_cb,
    };

    if (pcb_version <= 5)
    {
        svch_ex1.gpio_num = GPIO_NUM_9;
        first_alarm.alarm_count = FIRST_DELAY_V5_US;
    }
    else
    {
        svch_ex1.gpio_num = GPIO_NUM_6;
        first_alarm.alarm_count = FIRST_DELAY_V6_US;
    }

    servo_term_s = (float)IMU_ODR_TERM_US * 7.0f / 1000000.0f;
    servo_freq_hz = (uint32_t)(1.0f / servo_term_s);
    first_alarm.flags.auto_reload_on_alarm = false;

    const gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RES_HZ,
    };
    gptimer_new_timer(&timer_config, &sync_timer);
    gptimer_register_event_callbacks(sync_timer, &cbs, NULL);
    gptimer_enable(sync_timer);

    // Attach GPIO input interrupt directly to the steering PWM output pin
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << svch_str.gpio_num),
        .intr_type = GPIO_INTR_POSEDGE,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(svch_str.gpio_num, gpio_pulse_in_isr_handler, NULL);

    ledc_timer_config(&servo_pwm_timer);
    ledc_channel_config(&svch_mot);
    ledc_channel_config(&svch_str);
    ledc_channel_config(&svch_ex1);

    servo_set_mot_duty(0.0f, 0.0f);
    servo_set_str_cmd(0.0f, 0.0f);
    servo_set_ex1_angle((float)(saved_cfg.ang_std_nut_deg + STAND_NEUTRAL_OFFSET_DEG), 0.0f);

    servo_auto_disable();
    ESP_LOGI(TAG, "3 servos integrated into INTERLEAVED SYNC mode.");
}
