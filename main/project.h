/*////////////////////////////////////////////////////////////////////////////////
project.h        ROBOBIKE project

Copyright 2026.11.30  ROBOBIKEJP M.Tanaami
////////////////////////////////////////////////////////////////////////////////*/

#pragma once

#define PROGVER 1048 // version for program
#define DATAVER 6    // version for saved data in NVS

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdatomic.h>

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <driver/gptimer.h>
#include <driver/i2c_master.h>
#include <driver/spi_master.h>
#include <driver/rmt_tx.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/timers.h>
#include <lwip/inet.h>
#include <lwip/sockets.h>

#include <esp_attr.h>
#include <esp_check.h>
#include <esp_err.h>
#include <esp_event.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <dns_server.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_rom_sys.h"

#include "IMU.h"

#define ESP_WIFI_PASS ""
#define WiFi_CH_MAX 11

///////////////// GPIO use ////////////////
#define IO_0 0
#define IO_1 1
#define IO_2 2 // OUT Hi on PWON RESET
#define IO_3 3 // LED Hi:ON Lo:OFF
#define IO_4 4
#define IO_5 5
#define IO_6 6
#define IO_7 7
#define IO_8 8 // OUT Hi on PWON RESET
#define IO_9 9 // OUT Hi on PWON RESET
#define IO_10 10
#define IO_20 20
#define IO_21 21

#define GPIO_IR_LED IO_1 // IR LED
#define GPIO_IR_PTR IO_2 // IR photo Transistor
#define GPIO_LED IO_3
#define GPIO_DRV IO_4
#define GPIO_STR IO_5
#define I2C_MASTER_SDA_IO IO_6
#define I2C_MASTER_SCL_IO IO_7
#define GPIO_STR_IN IO_8
#define GPIO_FSYNC IO_10
#define GPIO_ISPCT IO_21

///////////////// R/C servo using /////////////////
#define SV_CH_MOT 0
#define SV_CH_STR 1
#define SV_CH_EX1 2
#define SERVO_NEUTRAL_DUTY (1500.0f) // 0deg 1500us
#define STR_ADJ_MIN (-90)            //
#define STR_ADJ_MAX (90)             //
#define STR_SLIDER_MAX 100.0f        // +-100
#define STR_GA_MAX 0.200f            //
#define STR_GA_MIN 0.001f            //
#define DIFF_GA_MAX 0.200f           //
#define DIFF_GA_MIN 0.000f           //
#define ROLL_GA_MAX 60               //
#define ROLL_GA_MIN 1                //
#define ANG2PULSE (1000.0f / 90.0f)  //

#define AUTOCORRECTTIME 150 // msec

typedef struct
{
    union
    {
        struct
        {
            int ver;              // data ver
            uint32_t op_time_s;   // operation time in seconds
            bool isChecked;       //
            float gain_str;       // delta = 0.01
            float gain_str_diff;  //
            float gain_w_roll;    // delta = 1.0
            Tvector6d acc_offset; //
            Tvector6d acc_dir;    //
            float str_diff_alph;  // alpha for low-pass filter of str_dev_diff
            int str0;             //
            int mot_spd;          //
            int ang_std_nut;      //
            float run_coeff;      // run-speed feedback coefficient
            float yaw_coeff;      // yaw‑rate feedback coefficient
            int str_turn;         //
            int str_cmd_speed;    // steering command changeing speed deg/sec
            bool autoCircling;    // auto circling mode
            float auto_circ_gain; // auto circling Gain(0.0-1.0)
            float spd_adj_gain0;  // auto adjust gain @ slow point
            int WiFi_Ch;          // WiFi Ch. selection 0:auto 1-11:Ch. selection
        };
        uint8_t payloadArea[256 - sizeof(uint32_t)]; //
    };
    uint32_t CRC; //
} TSave;

typedef enum         // State definitions for automatic turn correction
{                    //
    rsOuter,         // Riding outside the circle; steady turn
    rsInner_Correct, // Riding inside the circle; applying correction
    rsInner_Stable   // Riding inside the circle; steady turn
} TRunState;

#define STRMAX 90
#define STR_STOP 35
#define MOTMAX 50 // MG90D max duty = 90%,21.1kHz @50deg()
#define MOT_SPEED_BACK (-20)
#define EX1MAX 60
#define EX1MIN (-10)
#define STD_RUN 110
#define STD_STD_NUT 14 // diff STD. - NUT.

//// R/C servo pulse width making
#define TIMER_RES_HZ 1000000 // 1us resolution
#define PWM_DUTY_0 0         //
#define PWM_DUTY_100 4096    // Fixed value for 100% duty at 12-bit resolution
#define PWM_STAGE_LEN 1000   // us
#define PWM_MAXLEN 2200      // us
#define PWM_MINLEN 800       // us
#define PWM_NUTLEN 1500      //
#define CB0DELAY 10          // us

//// LED PWM using ////////////////////////////////////////////////////////////////
#define LED_CHANNEL LEDC_CHANNEL_3
#define LED_TIMER LEDC_TIMER_2
#define LED_MODE LEDC_LOW_SPEED_MODE
#define LED_FREQUENCY 450               // PWM frequency (Hz)
#define LED_RESOLUTION LEDC_TIMER_8_BIT // Brightness control from 0 to 255

#define RING_BUF_SIZE (250 * 5)  // for data monitor
#define CTL_DATA_BUFSIZE (65536) //

#define LEDHIGH 255
#define LEDLOW 32
#define LEDOFF 0
#define SLEEPINTERVAL (30 * 1000UL)          // 30 seconds in milliseconds
#define SLEEP_DURATION_MS (15 * 60 * 1000UL) // 15min to sleep
#define millis() ((uint32_t)(esp_timer_get_time() / 1000))
#define vTaskDelayms(xms) vTaskDelay(pdMS_TO_TICKS(xms))

extern int PCBver;       // checked PCB version 05, 06
extern float mot_cmd;    // -100 <> +100%
extern float mot_step;   // %/step
extern float mot_out;    // extern float str_cmd0; // -180 / +180 deg
extern float str_cmd0;   // -180.0f / +180.0f deg  > 0.0: turn right
extern float str_cmd1;   // -180 / +180 deg
extern float str_target; // -180 / +180 deg
extern float str_out;    // -180 / +180 deg
extern float ex1_cmd;    // -180 / +180 deg
extern float ex1_out;    // -180 / +180 deg
extern uint32_t sv_freq;
extern float sv_term;
extern TSave saved;
extern const TSave savedefault;

extern bool auto_en;
extern bool doSweep;

extern volatile uint32_t userLastControlTime;

extern volatile bool stopServo;

// webserver handlers
extern const httpd_uri_t root;
extern const httpd_uri_t command;
extern const httpd_uri_t get_acc;
extern const httpd_uri_t generate_204;
extern const httpd_uri_t ncsi;
extern const httpd_uri_t ota_update;

extern const ledc_timer_config_t servo_PWM_timer;
extern const ledc_channel_config_t svch_mot;
extern const ledc_channel_config_t svch_str;
extern ledc_channel_config_t svch_ex1;

extern const ledc_timer_config_t ledc_timer;
extern const ledc_channel_config_t ledc_channel;

// control command
#define COMMAND_LIST(V) \
    V(stp_all)          \
    V(only_data)        \
    V(bt_F)             \
    V(bt_S)             \
    V(bt_L)             \
    V(bt_R)             \
    V(bt_Str_S)         \
    V(bt_BK)            \
    V(bt_A_Up_0)        \
    V(bt_A_Dn_0)        \
    V(bt_A_Up)          \
    V(bt_A_Dn)          \
    V(bt_A_L)           \
    V(bt_A_R)           \
    V(bt_S_Up)          \
    V(bt_S_Dn)          \
    V(bt_R_Up)          \
    V(bt_R_Dn)          \
    V(bt_D_St)          \
    V(bt_D_Up)          \
    V(bt_D_Dn)          \
    V(bt_Std_nutAuto)   \
    V(bt_Std_nutUp)     \
    V(bt_Std_nutDn)     \
    V(bt_str_turnUp)    \
    V(bt_str_turnDn)    \
    V(bt_strcmd_Up)     \
    V(bt_strcmd_Dn)     \
    V(IR_ON)            \
    V(IR_OFF)           \
    V(bt_yaw_coeffUp)   \
    V(bt_yaw_coeffDn)   \
    V(bt_sweepON)       \
    V(bt_sweepOFF)      \
    V(bt_autoCirc_Up)   \
    V(bt_autoCirc_Dn)   \
    V(bt_Spd_Adj_Gain0_UP) \
    V(bt_Spd_Adj_Gain0_DN) \
    V(bt_WiFi_Ch_Up) \
    V(bt_WiFi_Ch_Dn) \
    V(bt_Ld_Default)

typedef enum
{
    unknown = 0,
#define AS_ENUM(name) name,
    COMMAND_LIST(AS_ENUM)
#undef AS_ENUM
} TcmdID;

typedef struct
{
    TcmdID id;
    httpd_req_t *req;
} control_msg_t;

///////////////// common function declarations ////////////////
void set_mot_duty(float duty, float step); // duty in +-100%, step: /cycle
void wait_mot_duty();
void set_str_cmd(float angle, float step); // angle in deg, step: /cycle
void wait_str_angle();
void set_ex1_angle(float angle, float step); // angle in deg, step: /cycle
void wait_ex1_angle();
void savenvs();
void chk_PCBver();
void showTasks(void);
const char *cmdID_to_str(TcmdID id);
void webserver_start(void);
char *SysID(void);
void set_led_brightness(uint32_t brightness);
uint32_t get_led_brightness();
void deepSleep(uint32_t ms);
void auto_disable(void);
void auto_enable(void);
void rollgain_setup();
void waitms(uint32_t t);
bool isNms(uint32_t *lastNms, uint32_t Nms);
void userdeviceinit(void);
void servo_init(void);
void do_str_cmd_calc(void);
void put_control_data(void);
esp_err_t put_command(control_msg_t *msg);
char *get_edit_data(void);
char *get_control_data(void);
char *clear_buffer_data(void);
void str_pwm_out(float angle);
esp_err_t http_404_error_handler(httpd_req_t *req, httpd_err_code_t err);
