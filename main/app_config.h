/*////////////////////////////////////////////////////////////////////////////////
    app_config.h    ROBOBIKE project (formerly project.h)

    Copyright 2026.12.13  ROBOBIKEJP M.Tanaami
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_timer.h>

#include "imu.h"

#define PROG_VER 1049 // version for program
#define DATA_VER 7    // version for saved data in NVS

#define ESP_WIFI_PASS ""
#define WIFI_CH_MAX 11

///////////////// GPIO pins ////////////////
#define PIN_TP0         0
#define PIN_IR_LED      1   // IR LED
#define PIN_IR_PTR      2   // IR photo transistor (ADC1_CH2, OUT Hi on PWON RESET)
#define PIN_LED         3   // Status LED (Hi:ON Lo:OFF)
#define PIN_DRV         4   // Drive motor servo PWM
#define PIN_STR         5   // Steering servo PWM
#define PIN_I2C_SDA     6   // I2C SDA (PCB v5) / EX1 stand servo (PCB v6+)
#define PIN_I2C_SCL     7   // I2C SCL
#define PIN_STR_IN      8   // Steering PWM input detect (PCB v5, OUT Hi on PWON RESET)
#define PIN_EX1_V5      9   // EX1 stand servo (PCB v5, OUT Hi on PWON RESET)
#define PIN_FSYNC       10  // FSYNC / IMU INT0
#define PIN_SPI_CS      9   // SPI CS (PCB v6+, OUT Hi on PWON RESET)
#define PIN_SPI_SCLK    8   // SPI SCLK (PCB v6+, OUT Hi on PWON RESET)
#define PIN_SPI_SDA     7   // SPI 3-wire MOSI/MISO (PCB v6+)
#define PIN_UART_TX     20  // IO20
#define PIN_ISPCT       21  // Inspection mode switch

///////////////// R/C servo & control parameters ////////////////
#define SERVO_CH_MOT 0
#define SERVO_CH_STR 1
#define SERVO_CH_EX1 2

#define SERVO_NEUTRAL_US    1500.0f // 0 deg = 1500 us
#define STEER_ADJ_MIN_DEG   (-90)
#define STEER_ADJ_MAX_DEG   90
#define STEER_SLIDER_MAX    100.0f  // +-100
#define STEER_GAIN_MAX      0.200f
#define STEER_GAIN_MIN      0.001f
#define DIFF_GAIN_MAX       0.200f
#define DIFF_GAIN_MIN       0.000f
#define ROLL_GAIN_MAX       60
#define ROLL_GAIN_MIN       1
#define ANGLE_TO_PULSE_US   (1000.0f / 90.0f)

#define AUTO_CORRECT_TIME_MS 150

#define STEER_MAX_DEG       90
#define STEER_STOP_DEG      35
#define MOTOR_MAX_PCT       50      // MG90D max duty = 90%, 21.1kHz @ 50deg()
#define MOTOR_BACK_SPEED_PCT (-20)
#define EX1_MAX_DEG         60
#define EX1_MIN_DEG         (-10)
#define STAND_RUN_DEG       110
#define STAND_NEUTRAL_OFFSET_DEG 14 // diff STD. - NUT.

///////////////// R/C servo PWM timing ////////////////
#define TIMER_RES_HZ        1000000 // 1 us resolution
#define PWM_DUTY_0          0
#define PWM_DUTY_100        4096    // 100% duty at 12-bit resolution
#define PWM_MAX_US          2200
#define PWM_MIN_US          800
#define PWM_NEUTRAL_US      1500

///////////////// LED PWM ////////////////
#define LED_CHANNEL         LEDC_CHANNEL_3
#define LED_TIMER           LEDC_TIMER_2
#define LED_MODE            LEDC_LOW_SPEED_MODE
#define LED_FREQ_HZ         450
#define LED_RESOLUTION      LEDC_TIMER_8_BIT

#define LED_BRIGHTNESS_HIGH 255
#define LED_BRIGHTNESS_LOW  32
#define LED_BRIGHTNESS_OFF  0

///////////////// Buffers & sleep ////////////////
#define RING_BUF_SIZE       (250 * 5)
#define CTL_DATA_BUF_SIZE   65536

#define SLEEP_INTERVAL_MS   (30 * 1000UL)
#define SLEEP_DURATION_MS   (15 * 60 * 1000UL)

static inline uint32_t app_millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static inline void app_delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

typedef struct
{
    union
    {
        struct
        {
            int ver;                  // data version
            uint32_t op_time_s;       // operation time in seconds
            bool is_checked;          // initial setup checked flag
            float gain_str;           // steering proportional gain (delta = 0.01)
            float gain_str_diff;      // steering derivative gain
            float gain_w_roll;        // roll rate gain (delta = 1.0)
            imu_vector6d_t acc_offset;// IMU offset
            imu_vector6d_t acc_dir;   // IMU direction vector
            float str_diff_alpha;     // low-pass filter alpha for str_dev_diff
            int str0_deg;             // steering neutral offset (R = +deg)
            int mot_spd_pct;          // motor speed 0-99% (88.5RPM/4.0V, 57.9RPM/SPD=10)
            int ang_std_nut_deg;      // stand neutral angle
            float run_coeff;          // run-speed feedback coefficient
            float yaw_coeff;          // yaw-rate feedback coefficient
            int str_turn_deg;         // steering turn angle
            int str_cmd_speed_dps;    // steering command changing speed (deg/s)
            bool auto_circling;       // auto circling mode
            float auto_circ_gain;     // auto circling gain (0.0-1.0)
            float spd_adj_gain0;      // auto adjust gain @ slow point
            int wifi_ch;              // WiFi channel (0:auto, 1-11:fixed)
        };
        uint8_t payload_area[256 - sizeof(uint32_t)];
    };
    uint32_t crc;
} app_config_t;

// Control command list (string names are preserved for Web API / logging)
#define COMMAND_LIST(V) \
    V(CMD_STP_ALL, "stp_all") \
    V(CMD_ONLY_DATA, "only_data") \
    V(CMD_BT_F, "bt_F") \
    V(CMD_BT_S, "bt_S") \
    V(CMD_BT_L, "bt_L") \
    V(CMD_BT_R, "bt_R") \
    V(CMD_BT_STR_S, "bt_Str_S") \
    V(CMD_BT_BK, "bt_BK") \
    V(CMD_BT_A_UP_0, "bt_A_Up_0") \
    V(CMD_BT_A_DN_0, "bt_A_Dn_0") \
    V(CMD_BT_A_UP, "bt_A_Up") \
    V(CMD_BT_A_DN, "bt_A_Dn") \
    V(CMD_BT_A_L, "bt_A_L") \
    V(CMD_BT_A_R, "bt_A_R") \
    V(CMD_BT_S_UP, "bt_S_Up") \
    V(CMD_BT_S_DN, "bt_S_Dn") \
    V(CMD_BT_R_UP, "bt_R_Up") \
    V(CMD_BT_R_DN, "bt_R_Dn") \
    V(CMD_BT_D_ST, "bt_D_St") \
    V(CMD_BT_D_UP, "bt_D_Up") \
    V(CMD_BT_D_DN, "bt_D_Dn") \
    V(CMD_BT_STD_NUT_AUTO, "bt_Std_nutAuto") \
    V(CMD_BT_STD_NUT_UP, "bt_Std_nutUp") \
    V(CMD_BT_STD_NUT_DN, "bt_Std_nutDn") \
    V(CMD_BT_STR_TURN_UP, "bt_str_turnUp") \
    V(CMD_BT_STR_TURN_DN, "bt_str_turnDn") \
    V(CMD_BT_STRCMD_UP, "bt_strcmd_Up") \
    V(CMD_BT_STRCMD_DN, "bt_strcmd_Dn") \
    V(CMD_IR_ON, "IR_ON") \
    V(CMD_IR_OFF, "IR_OFF") \
    V(CMD_BT_YAW_COEFF_UP, "bt_yaw_coeffUp") \
    V(CMD_BT_YAW_COEFF_DN, "bt_yaw_coeffDn") \
    V(CMD_BT_SWEEP_ON, "bt_sweepON") \
    V(CMD_BT_SWEEP_OFF, "bt_sweepOFF") \
    V(CMD_BT_AUTO_CIRC_UP, "bt_autoCirc_Up") \
    V(CMD_BT_AUTO_CIRC_DN, "bt_autoCirc_Dn") \
    V(CMD_BT_SPD_ADJ_GAIN0_UP, "bt_Spd_Adj_Gain0_UP") \
    V(CMD_BT_SPD_ADJ_GAIN0_DN, "bt_Spd_Adj_Gain0_DN") \
    V(CMD_BT_WIFI_CH_UP, "bt_WiFi_Ch_Up") \
    V(CMD_BT_WIFI_CH_DN, "bt_WiFi_Ch_Dn") \
    V(CMD_BT_LD_DEFAULT, "bt_Ld_Default")

typedef enum
{
    CMD_UNKNOWN = 0,
#define AS_ENUM(enum_name, str_name) enum_name,
    COMMAND_LIST(AS_ENUM)
#undef AS_ENUM
} cmd_id_t;
