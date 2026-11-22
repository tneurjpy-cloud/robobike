/******************************************************************************
    PWMuse.c    2026.11.22  ROBOBIKEJP.COM  JAPAN

**** for V6 PCBA ****
    == : H level, task exec
    __ : L level or stop, task sleep
    -- : TIMER count up, PWM pause
    +  : start, resume
    |  : fire interrupt

LEDC_CHANNEL_1, 0, 2 --> GPIO_STR, DRV, EX1 (variable duty from 0% to 100%)
PWMstr(FSYNC) s0           s1            s2           s3          s4  pause
    ____+============+=============+=======_____+____________+_________--+__+====
             800us        800us         800us        800us      800+375us
sync_timer
 sync_step     cb0           cb1           cb2          cb3          cb4
    ____+-------|-------------|-------------|------------|------------|_____+----
        0      450us        1300us        2100us       2900us       3700us
   FIRSTDELAY STGINTRVL     STGINTRVL     STGINTRVL     STGINTRVL
CtrlTask ________+===____________________________________________________________

* GPIO_STR=FSYNC external edge input to IMU

******************************************************************************/
#include "project.h"

static const char TAG[] = "PWMuse";

typedef enum // servo sync timer callback step
{
    cb0 = 0,
    cb1,
    cb2,
    cb3,
    cb4
} TSyncCBStep;

uint32_t sv_freq; // [Hz] Servo control calculation period
float sv_term;    // sec
static volatile TSyncCBStep sync_step = cb0;
static gptimer_handle_t sync_timer; // gpTimer for synchronization
static TaskHandle_t xControlTaskHandle;

float servo_pulse_us[3]; // 800-2200us [mot, str, ex1];
static volatile uint32_t servo_duty[3][3] = {
    {PWM_DUTY_100, 0, 0},
    {PWM_DUTY_100, 0, 0},
    {PWM_DUTY_100, 0, 0},
}; // [mot, str, ex1][] = 4096, 0-4096, 0-3072

/////////////////////////////////////////////////////////////////////////////
// gptimer interrupt handler 1000us interval state machine.
// If stopServo is true, the servo output will be lowered and the timer will continue to run.
/////////////////////////////////////////////////////////////////////////////
static gptimer_alarm_config_t first_alarm;
uint32_t PWM_pause, FSync_d_nominal;
#define STG_INTRVL 800
#define FIRSTDELAY_V5 100
#define FIRSTDELAY_V6 450
#define PWM_PAUSE_US (IMU_ODR_TERM * 7 - (STG_INTRVL * 5)) // 4375-4000=375us
#define SEQ_Lo (-1)

// servo signals 1cycle for 4 stages (s0-s3) 1000us each
const ledc_timer_config_t servo_PWM_timer = {
    .speed_mode = LED_MODE,
    .duty_resolution = LEDC_TIMER_12_BIT, // 4096 steps for 100% duty
    .timer_num = LEDC_TIMER_1,
    .freq_hz = (1000000ul / STG_INTRVL), // 1250 Hz (800 us per stage)
    .clk_cfg = LEDC_AUTO_CLK};

const ledc_channel_config_t svch_mot = {
    .speed_mode = LED_MODE,
    .timer_sel = LEDC_TIMER_1,
    .channel = LEDC_CHANNEL_0,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = GPIO_DRV,
    .duty = PWM_DUTY_0, // Initial s0 duty is 0%
    .hpoint = 0};

const ledc_channel_config_t svch_str = {
    .speed_mode = LED_MODE,
    .timer_sel = LEDC_TIMER_1,
    .channel = LEDC_CHANNEL_1,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = GPIO_STR,
    .duty = PWM_DUTY_100, // Initial s0 duty is 100% (starts high).
    .hpoint = 0};

ledc_channel_config_t svch_ex1 = {
    .speed_mode = LED_MODE,
    .timer_sel = LEDC_TIMER_1,
    .channel = LEDC_CHANNEL_2,
    .intr_type = LEDC_INTR_DISABLE,
    .gpio_num = 255,    // dummy
    .duty = PWM_DUTY_0, // Initial s0 duty is 0% (starts low) to delay the side stand by one stage.
    .hpoint = 0};

static const ledc_channel_t servoList[3] =
    {LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2}; // [mot, str, ex1]

// LED
const ledc_timer_config_t ledc_timer = {
    .speed_mode = LED_MODE,
    .timer_num = LED_TIMER,
    .duty_resolution = LED_RESOLUTION,
    .freq_hz = LED_FREQUENCY,
    .clk_cfg = LEDC_AUTO_CLK};

const ledc_channel_config_t ledc_channel = {
    .gpio_num = GPIO_LED,
    .speed_mode = LED_MODE,
    .channel = LED_CHANNEL,
    .timer_sel = LED_TIMER,
    .duty = 0, // Initial brightness
    .hpoint = 0};

// copy the servo command value to the buffer
static void setup_sv_duty(int ch)
{
    uint32_t duty1 = (uint32_t)((servo_pulse_us[ch] - (float)STG_INTRVL) //
                                * ((float)PWM_DUTY_100 / (float)STG_INTRVL));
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

// write the register of PWM driver
static void registerNextPWMduty(int ch, int seq)
{
    ledc_channel_t lch = servoList[ch];

    if (seq <= SEQ_Lo)
    {
        ledc_set_duty(LED_MODE, lch, PWM_DUTY_0);
    }
    else
    {
        ledc_set_duty(LED_MODE, lch, servo_duty[ch][seq]);
    }
    ledc_update_duty(LED_MODE, lch);
}

// copy the buffer and set the PWM register simultaneously
void servo_pulse_setup(int ch, int seq)
{
    setup_sv_duty(ch);
    registerNextPWMduty(ch, seq);
}

static bool IRAM_ATTR sync_timer_isr_cb(
    gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *user_ctx)
{
    gptimer_alarm_config_t next_alarm = {0};
    next_alarm.flags.auto_reload_on_alarm = false;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    bool res = false;

    switch (sync_step)
    {
    case cb0:
        // str. servo update will be done in the ControlTask. Only notify the task here.
        vTaskNotifyGiveFromISR(xControlTaskHandle, &xHigherPriorityTaskWoken);
        registerNextPWMduty(SV_CH_MOT, 0);
        registerNextPWMduty(SV_CH_EX1, 0);

        next_alarm.alarm_count = first_alarm.alarm_count + STG_INTRVL;
        gptimer_set_alarm_action(timer, &next_alarm);
        res = true;
        sync_step++;
        break;

    case cb1:
        registerNextPWMduty(SV_CH_STR, 2);
        servo_pulse_setup(SV_CH_MOT, 1);
        servo_pulse_setup(SV_CH_EX1, 1);

        next_alarm.alarm_count = first_alarm.alarm_count + STG_INTRVL * 2;
        gptimer_set_alarm_action(timer, &next_alarm);
        sync_step++;
        break;

    case cb2:
        registerNextPWMduty(SV_CH_STR, SEQ_Lo);
        registerNextPWMduty(SV_CH_MOT, 2);
        registerNextPWMduty(SV_CH_EX1, 2);

        next_alarm.alarm_count = first_alarm.alarm_count + STG_INTRVL * 3;
        gptimer_set_alarm_action(timer, &next_alarm);
        sync_step++;
        break;

    case cb3: // Outputs are all L in this stage
        registerNextPWMduty(SV_CH_MOT, SEQ_Lo);
        registerNextPWMduty(SV_CH_EX1, SEQ_Lo);

        next_alarm.alarm_count = first_alarm.alarm_count + STG_INTRVL * 4;
        gptimer_set_alarm_action(timer, &next_alarm);
        sync_step++;
        break;

    case cb4: // Only for PCB ver >= 6 dummy
        registerNextPWMduty(SV_CH_STR, 0);
        sync_step = cb0;
        gptimer_stop(timer); // Stop the timer and wait for an external interrupt.

        // PLL synchronise to IMU ODR
        extern volatile uint16_t fsync_time_delta;
        if (PCBver <= 5)
        {
            PWM_pause = PWM_PAUSE_US;
        }
        else if (fsync_time_delta < first_alarm.alarm_count - 5)
        {
            PWM_pause = PWM_PAUSE_US - 2; // - 2
        }
        else if (fsync_time_delta < first_alarm.alarm_count)
        {
            PWM_pause = PWM_PAUSE_US - 1; // - 1
        }
        else if (fsync_time_delta < first_alarm.alarm_count + 1)
        {
            PWM_pause = PWM_PAUSE_US; // 0
        }
        else if (fsync_time_delta < first_alarm.alarm_count + 6)
        {
            PWM_pause = PWM_PAUSE_US + 1; // + 1
        }
        else
        {
            PWM_pause = PWM_PAUSE_US + 2; // + 2
        }
        // LEDC pause time
        ledc_timer_pause(LED_MODE, servo_PWM_timer.timer_num);
        esp_rom_delay_us(PWM_pause);
        ledc_timer_resume(LED_MODE, servo_PWM_timer.timer_num);
        break;
    }
    return res;
}

// PulseIn: Detect the GPIO_STR rising edge at the start of s0.
static void IRAM_ATTR gpio_PulseIn_isr_handler(void *arg)
{
    // Respond only while waiting for an external interrupt.
    if (sync_step != cb0)
    {
        return;
    }
    gptimer_set_raw_count(sync_timer, 0);
    gptimer_set_alarm_action(sync_timer, &first_alarm);
    gptimer_start(sync_timer);
}

////////////////////////////////////////////////////////////////////////////
void servo_PWM_init()
{
    gptimer_event_callbacks_t cbs;
    extern void ControlTask(void *pvParameters); // wakeup in every cb0 4375us interval

    // Create control calculation task
    xTaskCreate(ControlTask, "ControlTask", 2048, NULL, configMAX_PRIORITIES - 1, &xControlTaskHandle);

    // PCB version check
    if (PCBver <= 5)
    {                                   // IMU = I2C
        svch_ex1.gpio_num = GPIO_NUM_9; // PCB v05 for stand servo;
        first_alarm.alarm_count = FIRSTDELAY_V5;
    }
    else
    {                                   // PCB ver. >= 6 IMU = SPI, GPIO_FSYNC
        svch_ex1.gpio_num = GPIO_NUM_6; // PCB v06 or later;
        first_alarm.alarm_count = FIRSTDELAY_V6;
    }
    sv_term = (float)IMU_ODR_TERM * 7.0f / 1000000.0f; // sec
    sv_freq = 1.0f / sv_term;                          // Hz Synchronize with the IMU ODR.
    cbs.on_alarm = sync_timer_isr_cb;
    first_alarm.flags.auto_reload_on_alarm = false;

    // gptimer setup
    const gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = TIMER_RES_HZ, // 1MHz= 1us resolution
    };
    gptimer_new_timer(&timer_config, &sync_timer);

    gptimer_register_event_callbacks(sync_timer, &cbs, NULL);
    gptimer_enable(sync_timer);

    // Attach a GPIO INPUT interrupt directly to the PWM OUTPUT pin
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_POSEDGE,
        .mode = GPIO_MODE_INPUT,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    io_conf.pin_bit_mask = (1ULL << svch_str.gpio_num);

    gpio_config(&io_conf);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(svch_str.gpio_num, gpio_PulseIn_isr_handler, NULL);

    // PWM timer setup
    ledc_timer_config(&servo_PWM_timer);
    ledc_channel_config(&svch_mot);
    ledc_channel_config(&svch_str);
    ledc_channel_config(&svch_ex1);

    // servo initial value
    set_mot_duty(0.0f, 0.0f);
    set_str_cmd(0.0f, 0.0f);
    set_ex1_angle(saved.ang_std_nut + STD_STD_NUT, 0.0f);

    auto_disable();
    ESP_LOGI(TAG, "3 servos integrated into INTERLEAVED SYNC mode.");
}
