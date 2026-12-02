/*//////////////////////////////////////////////////////////////////////////
    servo.c

Servo control timer chart (4 stages, 4000-us frame, shared by all servos)
2026.11.04 chg. for PCB v6

//////////////////////////////////////////////////////////////////////////*/

#include "project.h"

static const char TAG[] = "servo";

float str_cmd0;   // deg +-90.0f  +: Left turn
float str_cmd1;   // deg
float str_target; // deg
float str_step;   // deg/cycle
float str_out;    // deg

float mot_cmd;  // % +-100.0f
float mot_step; // %/cycle
float mot_out;  // %

float ex1_cmd;  // deg +-90.0f
float ex1_out;  // deg
float ex1_step; // deg/cycle

TSave saved;
float gain_roll_using;
float *pyaw_coeff;
volatile bool stopServo = false;

const TSave savedefault = {
    .ver = DATAVER,                                        // (int) data format version
    .op_time_s = 0,                                        // (uint32_t) operation time in sec
    .isChecked = false,                                    // isChecked
    .gain_str = 0.030f,                                    // gain_str;
    .gain_str_diff = 0.030f,                               // gain_str_diff
    .gain_w_roll = 12.0f,                                  // gain_w_roll;
    .acc_offset = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f},    // acc_offset
    .acc_dir = {0.0f, 0.0f, 0.0f, 0.0175f, 0.9996f, 0.0f}, // acc_dir
    .str_diff_alph = 0.040f,                               // str_diff_alph
    .str0 = 0,                                             // (int) steering angle neutral R= +deg
    .mot_spd = 50,                                         // (int) motor speed 0-99 (88.5RPM/4.0V, 57.9RPM/SPD=10)
    .ang_std_nut = 20,                                     // (int) stand for start
    .run_coeff = 0.0f,                                     // run-speed feedback coefficient
    .yaw_coeff = 0.010f,                                   // yaw‑rate feedback coefficient
    .str_turn = 40,                                        // (int) str_turn deg
    .str_cmd_speed = 25,                                   // (int) str_cmd_speed deg/sec
    .autoCircling = false,                                 // (bool) autoCircling
    .auto_circ_gain = 0.75f,                               // (float) autoCirclingGain
    .spd_adj_gain0 = 1.65f,                                // (float) auto adjust gain @ slow point
};

// Buffer the duty for std (ex1), calculated by the task.
extern float servo_pulse_us[3]; // usec [mot, str, ex1];

// Preserve the previous values to prevent a 2000-us pulse if the task is late.
extern void icm426xx_discard_data_SPI();

// for sin wave sweep ////////////////////////////////////////////////////
#define DT() (float)(1.0f / sv_freq) // Sampling period (ms)
#define START_FREQ 0.3f              // Start frequency (Hz)
#define END_FREQ 40.0f               // End frequency (Hz)
#define SWEEP_TIME 30.0f             // Sweep duration
#define TWO_PI 6.2831853f            // 2pai rad
#define SWEEP_W 5.0f                 // sweep width(deg)

bool doSweep = false;
float current_time = 0.0f; // sec
float sweep_phase = 0.0f;
float current_freq = START_FREQ;
float freq_multiplier = 1.0f;
float swp_sg = 0.0f;
float swp_ampletude;

///////////////////////////////////////////////////////////////////////////////////
// Float interpolation
float finterp(const float x, const float xt[], const float yt[], const int n)
{
    int i;
    float d0;

    if (x <= xt[0])
    {
        return yt[0];
    }
    else
    {
        i = 1;
        while (x > xt[i] && i < (n - 1))
            i++;
        d0 = xt[i] - xt[i - 1];
        if (d0 <= 0)
        {
            return yt[i - 1];
        }
        else
        {
            return ((yt[i] - yt[i - 1]) * (x - xt[i - 1])) / d0 + yt[i - 1];
        }
    }
}

//////////////////////////////////////////////////////////////////////////
void init_sweep()
{
    sweep_phase = 0.0f;
    current_time = 0.0f;
    doSweep = true;
    current_freq = START_FREQ;
    float total_steps = SWEEP_TIME * sv_freq;
    // K = (END_FREQ / START_FREQ) ^ (1 / total_steps)
    freq_multiplier = powf(END_FREQ / START_FREQ, 1.0f / total_steps);
    swp_ampletude = SWEEP_W;
    if (mot_out != 0.0f)
        swp_ampletude *= 0.01f;
}

/**
 * @brief Called once per servo control period to advance the sweep sine wave.
 * @return Sine-wave value scaled by the configured sweep amplitude.
 * @note The 4-ms (DT) update uses only one multiplication for geometric frequency progression.
 */
static float get_sweep_sine_value(void)
{
    if (!doSweep)
    {
        return 0.0f;
    }

    float delta_phase = TWO_PI * current_freq * sv_term;
    sweep_phase += delta_phase;

    if (sweep_phase >= TWO_PI)
    {
        sweep_phase -= TWO_PI;
    }

    float sine_value = sinf(sweep_phase);

    if (current_freq < END_FREQ)
    {
        current_freq *= freq_multiplier;
    }
    else
    {
        current_freq = END_FREQ; // Hold at the upper limit.
    }

    current_time += sv_term;
    if (current_time >= SWEEP_TIME)
    {
        current_time = 0.0f;
        sweep_phase = 0.0f;
        current_freq = START_FREQ;
        doSweep = false;
        sine_value = 0.0f;
    }

    return sine_value * swp_ampletude;
}

///////////////////////////////////////////////////////////////////
bool auto_en = false;
void auto_enable()
{
    auto_en = true;
}

void auto_disable()
{
    auto_en = false;
}

void chklimit(float *x, float max)
{
    if (*x < -max)
    {
        *x = -max;
    }
    else if (*x > max)
    {
        *x = max;
    }
}

///////////////////////////////////////////////////////////////////
void set_ex1_angle(float angle, float step)
{
    ex1_step = step;
    if (PCBver >= 6)
    {
        angle -= 20.0f; // side stand
    }
    ex1_cmd = angle;
}

void wait_ex1_angle()
{
    ESP_LOGI(TAG, "wait ex1");
    while (ex1_cmd != ex1_out)
    {
        vTaskDelayms(10);
    }
}

/// in ControlTask ///
// Expanded resolution/steps from 1000 to 4000.
static void do_ex1_out()
{
    if (ex1_step == 0.f)
    {
        ex1_out = ex1_cmd;
    }
    else if (ex1_cmd - ex1_out > ex1_step)
    {
        ex1_out += ex1_step;
    }
    else if (ex1_cmd - ex1_out < -ex1_step)
    {
        ex1_out -= ex1_step;
    }
    else
    {
        ex1_out = ex1_cmd;
    }

    float pulsew = (ex1_out * ANG2PULSE) + (float)PWM_NUTLEN;
    if (pulsew < (float)PWM_MINLEN)
        pulsew = (float)PWM_MINLEN;
    else if (pulsew > (float)PWM_MAXLEN)
        pulsew = (float)PWM_MAXLEN;
    servo_pulse_us[SV_CH_EX1] = pulsew;
}

///////////////////////////////////////////////////////////////////
void wait_mot_duty()
{
    while (mot_cmd != mot_out)
    {
        vTaskDelayms(10);
    }
}

void set_mot_duty(float duty, float step)
{
    mot_cmd = duty;
    mot_step = step;
}

/// in ControlTask ///
static void do_mot_out()
{
    if (mot_step == 0.f)
    {
        mot_out = mot_cmd;
    }
    else if (mot_cmd - mot_out > mot_step)
    {
        mot_out += mot_step;
    }
    else if (mot_cmd - mot_out < -mot_step)
    {
        mot_out -= mot_step;
    }
    else
    {
        mot_out = mot_cmd;
    }

    float pulsew = (mot_out * ANG2PULSE) + (float)PWM_NUTLEN;
    if (pulsew < (float)PWM_MINLEN)
        pulsew = (float)PWM_MINLEN;
    else if (pulsew > (float)PWM_MAXLEN)
        pulsew = (float)PWM_MAXLEN;
    servo_pulse_us[SV_CH_MOT] = pulsew;
}

///////////////////////////////////////////////////////////////////
void set_str_cmd(float angle, float step)
{
    str_step = step;
    str_cmd0 = angle;
}

#define MINSPD (-MOT_SPEED_BACK)
#define SPDRANGE (1.0f/(float)(MOTMAX - MINSPD));
static void str_easing()
{
    extern volatile TRunState runState;
    switch (runState)
    {
    case rsInner_Correct:
        str_cmd1 = str_cmd0 * saved.auto_circ_gain;
        str_target = str_cmd1;
        break;
    default:
        float stp = 1.0f;
        if (mot_out >= MINSPD)
        {
            stp += (mot_out - (float)MINSPD) * SPDRANGE;
        }
        stp *= str_step;
        str_cmd1 = str_cmd0;
        if (str_step == 0.f)
        {
            str_target = str_cmd1;
        }
        else if (str_cmd1 - str_target > stp)
        {
            str_target += stp;
        }
        else if (str_cmd1 - str_target < -stp)
        {
            str_target -= stp;
        }
        else
        {
            str_target = str_cmd1;
        }
    }
}

// servo control task
void str_pwm_out(float angle)
{
    float pulsew = (angle + (float)saved.str0) * ANG2PULSE + (float)PWM_NUTLEN;
    if (pulsew < (float)PWM_MINLEN)
        pulsew = (float)PWM_MINLEN;
    else if (pulsew > (float)PWM_MAXLEN)
        pulsew = (float)PWM_MAXLEN;
    servo_pulse_us[SV_CH_STR] = pulsew;
}

void wait_str_angle()
{
    ESP_LOGI(TAG, "wait str");
    while (str_target != str_cmd1)
    {
        vTaskDelayms(10);
    }
}

////////////////////////////////////////////////////////////////////////////////////
/*
  multiple for gain_roll_using
    |       *           1.65
    |               *   1.0
    |
    0-------20------50--speed
*/
static const float spd_g_tbl_x[] =
    {20.0f, 50.0f};
static const float spd_adj_gain0_nominal = 1.65f;
static float spd_g_tbl_y[] =
    {1.65f, 1.0f};

//// call in WEB service context
void rollgain_setup()
{
    if (saved.spd_adj_gain0 == 0.0f)
    {
        saved.spd_adj_gain0 = spd_adj_gain0_nominal;
    }
    spd_g_tbl_y[0] = saved.spd_adj_gain0;
    gain_roll_using = saved.gain_w_roll *
                      finterp(saved.mot_spd, spd_g_tbl_x, spd_g_tbl_y,
                              sizeof(spd_g_tbl_y) / sizeof(spd_g_tbl_y[0]));
}

// 100-200us to do this
static void gyroServiceLoop()
{
    static float last_str_dev = 0.0f;
    static float str_diff_lps = 0.0f;
    float w_roll_dev, str_dev, str_dev_diff;
    float w_roll_cmd;
    extern void servo_pulse_setup(int ch, int seq);

    gpio_set_level(IO_0, 1); // 20~60us to do
    str_pwm_out(str_out);    // Fallback to previous value if late
    servo_pulse_setup(SV_CH_STR, 1);
    IMU_getData();
    if (auto_en)
    { // self-balancing control calculation
        str_dev = str_target - str_out;
        str_dev_diff = (str_dev - last_str_dev) * sv_freq;
        str_diff_lps = (1.0f - saved.str_diff_alph) * str_diff_lps + saved.str_diff_alph * str_dev_diff;
        w_roll_cmd = str_dev * saved.gain_str + str_diff_lps * saved.gain_str_diff;
        w_roll_dev = w_roll_cmd - IMU_roll();
        str_out -= w_roll_dev * gain_roll_using * sv_term; // Speed-adaptive gain
        last_str_dev = str_dev;
    }
    else
    { // servo responce sweep test
        swp_sg = get_sweep_sine_value();
        last_str_dev = 0.0f;
        str_diff_lps = 0.0f;
        str_out = str_target + swp_sg;
        if (IMU_getZero())
            saved.acc_offset = acc_offset;
    }
    str_pwm_out(str_out);
    servo_pulse_setup(SV_CH_STR, 1);
    gpio_set_level(IO_0, 0);
}

// Wakeup on sync_timer_isr/cb0, do str. mot. servo output
void ControlTask(void *pvParameters)
{
    for (;;)
    {                                            // 90-250us to do
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY); // wait for servo pulse timing

        gpio_set_level(GPIO_IR_LED, 1); // IR LED ON
        gyroServiceLoop();              // Read the IMU as early as possible; latch newer data if available in time.
        do_str_cmd_calc();              // auto circling calc
        gpio_set_level(GPIO_IR_LED, 0); // IR LED OFF

        do_mot_out();       // Rear wheel drive
        do_ex1_out();       // Side stand
        str_easing();       // Gradually change the steering target.
        put_control_data(); // Data logging
    }
}

void servo_init()
{
    extern void servo_PWM_init();
    extern TaskHandle_t xControlTaskHandle;

    pyaw_coeff = &saved.yaw_coeff;
    // Create control calculation task
    xTaskCreate(ControlTask, "ControlTask", 2048, NULL, configMAX_PRIORITIES - 1,
                &xControlTaskHandle);
    servo_PWM_init();
}