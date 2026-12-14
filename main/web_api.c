/*////////////////////////////////////////////////////////////////////////////////
    web_api.c   Web command dispatcher & telemetry ring buffer
////////////////////////////////////////////////////////////////////////////////*/
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "app_config.h"
#include "device_ctl.h"
#include "imu.h"
#include "servo.h"
#include "servo_pwm.h"
#include "web_api.h"

static const char *TAG = "web_api";

const char *cmd_id_to_str(cmd_id_t id)
{
    switch (id)
    {
#define AS_STRING(enum_name, str_name) \
    case enum_name:                    \
        return str_name;
        COMMAND_LIST(AS_STRING)
#undef AS_STRING
    default:
        return "unknown";
    }
}

char *web_api_get_edit_csv(void)
{
    static char res_csv[128];
    float str_cmd_rate = str_cmd0_deg / (float)saved_cfg.str_turn_deg * STEER_SLIDER_MAX;

    int len = snprintf(
        res_csv, sizeof(res_csv),
        "b,%d,%d,%s,%d,%d,%.3f,%.3f,%.3f,%d,%d,%.3f,%d,%.3f,%d,%.3f,%d,%.3f,%d\n",
        PROG_VER,
        DATA_VER,
        "OK",
        saved_cfg.str0_deg,
        saved_cfg.mot_spd_pct,
        saved_cfg.gain_str,
        saved_cfg.gain_w_roll,
        saved_cfg.gain_str_diff,
        saved_cfg.ang_std_nut_deg,
        saved_cfg.str_turn_deg,
        saved_cfg.yaw_coeff,
        saved_cfg.auto_circling,
        str_cmd_rate,
        saved_cfg.str_cmd_speed_dps,
        saved_cfg.auto_circ_gain,
        do_sweep,
        saved_cfg.spd_adj_gain0,
        saved_cfg.wifi_ch);

    if (len < 0 || (size_t)len >= sizeof(res_csv))
    {
        ESP_LOGE(TAG, "web_api_get_edit_csv: buffer overflow");
        res_csv[sizeof(res_csv) - 1] = '\0';
    }
    return res_csv;
}

typedef struct
{
    uint32_t time_ms;
    imu_vector6d_t acc;
    float drv;
    float str;
    float std;
    float swp_sg;
    float sv_pos;
} log_vector_t;

static log_vector_t ring_buffer[RING_BUF_SIZE];
static volatile uint16_t index_w = 0;
static volatile uint16_t index_r = 0;

// Called in ControlTask for data logging
void web_api_log_control_data(void)
{
    int adc_raw = 0;
    adc_oneshot_read(adc1_handle, ADC_CHANNEL_2, &adc_raw);

    log_vector_t *entry = &ring_buffer[index_w];
    entry->time_ms = app_millis();
    entry->acc = acc;
    entry->drv = mot_out_pct;
    entry->str = str_out_deg;
    entry->std = ex1_out_deg;
    entry->swp_sg = swp_sg;
    entry->sv_pos = adc_raw * (180.0f / 4096.0f) - 90.0f;

    atomic_thread_fence(memory_order_release);
    index_w = (index_w + 1) % RING_BUF_SIZE;

    if (index_w == index_r)
    {
        index_r = (index_r + 1) % RING_BUF_SIZE; // Discard oldest entry on overflow
    }
}

// Called in web server task to fetch monitor CSV
char *web_api_get_control_csv(void)
{
    static char buf[CTL_DATA_BUF_SIZE];
    size_t offset = 0;

    buf[0] = '\0';
    while (index_r != index_w)
    {
        char item_buf[128];
        log_vector_t *entry = &ring_buffer[index_r];
        imu_vector6d_t *imu_ptr = &entry->acc;

        int len = snprintf(
            item_buf, sizeof(item_buf),
            "a,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
            (unsigned long)entry->time_ms,
            entry->drv,
            entry->str,
            entry->std,
            entry->swp_sg,
            entry->sv_pos,
            GY_ROLL_PTR(imu_ptr),
            GY_YAW_PTR(imu_ptr),
            GY_PITCH_PTR(imu_ptr),
            ACC_X_PTR(imu_ptr),
            ACC_Y_PTR(imu_ptr),
            ACC_Z_PTR(imu_ptr));

        if (len < 0 || offset + (size_t)len + 1 > sizeof(buf))
        {
            break;
        }
        memcpy(buf + offset, item_buf, (size_t)len);
        offset += (size_t)len;
        buf[offset] = '\0';
        index_r = (index_r + 1) % RING_BUF_SIZE;
    }
    return buf;
}

char *web_api_clear_log_buffer(void)
{
    static char res[] = "OK";
    ESP_LOGI(TAG, "/clear_buffer");
    index_r = index_w;
    return res;
}

// Task for long-running control command sequences
static TaskHandle_t cmd_proc_caller_handle = NULL;
static TaskHandle_t cmd_proc_task_handle = NULL;
static volatile bool cmd_proc_busy = false;

static void cmd_proc_task(void *pv_parameters)
{
    (void)pv_parameters;
    uint32_t raw_cmd_id = 0;

    for (;;)
    {
        cmd_proc_busy = false;
        xTaskNotifyWait(0, 0, &raw_cmd_id, portMAX_DELAY);
        cmd_proc_busy = true;

        cmd_id_t cmd_id = (cmd_id_t)raw_cmd_id;
        ESP_LOGI(TAG, "Task command=%s", cmd_id_to_str(cmd_id));

        switch (cmd_id)
        {
        case CMD_STP_ALL:
            servo_auto_disable();
            servo_set_mot_duty(0.0f, SERVO_NEUTRAL_US);
            servo_set_ex1_angle((float)(saved_cfg.ang_std_nut_deg + STAND_NEUTRAL_OFFSET_DEG), SERVO_NEUTRAL_US);
            servo_set_str_cmd(0.0f, SERVO_NEUTRAL_US);
            nvs_save_config();
            break;

        case CMD_BT_F:
            servo_setup_roll_gain();
            if (mot_out_pct != 0.0f)
            {
                servo_set_str_cmd(0.0f, (float)saved_cfg.str_cmd_speed_dps * 0.5f / (float)servo_freq_hz);
            }
            else
            {
                servo_auto_disable();
                device_set_led_brightness(LED_BRIGHTNESS_HIGH);
                servo_set_ex1_angle(
                    (float)((STAND_NEUTRAL_OFFSET_DEG + saved_cfg.ang_std_nut_deg) + saved_cfg.ang_std_nut_deg * 3) / 4.0f,
                    0.1f);
                servo_wait_ex1_angle();
                servo_set_str_cmd(-10.0f, 0.1f); // Cancel leaning to the left
                servo_set_ex1_angle((float)saved_cfg.ang_std_nut_deg, 0.02f);
                servo_wait_ex1_angle();
                servo_wait_str_angle();
                servo_set_mot_duty((float)saved_cfg.mot_spd_pct, 0.0f);
                servo_set_str_cmd(0.0f, 0.0f);
                servo_auto_enable();
                servo_set_ex1_angle(STAND_RUN_DEG, 1.0f);
            }
            break;

        case CMD_BT_S:
        {
            bool was_moving = (mot_out_pct != 0.0f);
            if (mot_out_pct > 0.0f)
            {
                if (str_target_deg != 0.0f)
                {
                    servo_set_str_cmd(0.0f, 60.0f / (float)servo_freq_hz);
                    servo_wait_str_angle();
                    app_delay_ms(100);
                }
                servo_set_str_cmd(-STEER_STOP_DEG, 1.0f);
                servo_set_ex1_angle((float)(saved_cfg.ang_std_nut_deg + STAND_NEUTRAL_OFFSET_DEG), 0.0f);
                app_delay_ms(300);
                servo_auto_disable();
                servo_set_str_cmd(STEER_STOP_DEG, 1.5f);
                servo_set_mot_duty(0.0f, 1.0f);
                app_delay_ms(400);
                device_set_led_brightness(LED_BRIGHTNESS_LOW);
            }
            else
            {
                servo_set_mot_duty(0.0f, 0.0f);
                device_set_led_brightness(LED_BRIGHTNESS_LOW);
            }
            servo_set_str_cmd(0.0f, 0.0f);

            if (was_moving)
            {
                app_delay_ms(50);
                nvs_save_config();
            }
            break;
        }

        case CMD_BT_SWEEP_ON:
            servo_init_sweep();
            break;

        case CMD_BT_SWEEP_OFF:
            do_sweep = false;
            break;

        case CMD_BT_STD_NUT_AUTO:
            servo_set_mot_duty(0.0f, 0.0f);
            servo_set_ex1_angle(-10.0f, 0.1f);
            while (ex1_out_deg > ex1_cmd_deg)
            {
                ESP_LOGI(TAG, "az=%f", LATERAL_G);
                app_delay_ms(20);
                if (ex1_out_deg <= ex1_cmd_deg)
                {
                    break;
                }
                if (LATERAL_G <= 0.5f)
                {
                    app_delay_ms(40);
                    if (LATERAL_G <= 0.5f)
                    {
                        break;
                    }
                }
            }

            if (saved_cfg.ang_std_nut_deg < EX1_MAX_DEG)
            {
                saved_cfg.ang_std_nut_deg += 1;
            }
            servo_set_ex1_angle((float)saved_cfg.ang_std_nut_deg, 1.0f);
            break;

        default:
            break;
        }

        xTaskNotifyGive(cmd_proc_caller_handle);
    }
}

esp_err_t web_api_put_command(control_msg_t *msg)
{
    esp_err_t res = ESP_OK;

    if (cmd_proc_task_handle == NULL)
    {
        UBaseType_t current_prio = uxTaskPriorityGet(NULL);
        UBaseType_t new_prio = (current_prio > 0) ? (current_prio - 1) : 0;
        xTaskCreate(cmd_proc_task, "cmdProcTask", 3072, NULL, new_prio, &cmd_proc_task_handle);
        ESP_LOGI(TAG, "cmdProcTask created.");
    }

    cmd_proc_caller_handle = xTaskGetCurrentTaskHandle();
    xTaskNotifyStateClear(NULL);

    if (cmd_proc_busy)
    {
        if (msg->id == CMD_BT_L || msg->id == CMD_BT_R)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
        else
        {
            return res;
        }
    }

    if (msg->id != CMD_ONLY_DATA)
    {
        ESP_LOGI(TAG, "put cmd=%s", cmd_id_to_str(msg->id));
    }

    switch (msg->id)
    {
    case CMD_UNKNOWN:
    case CMD_ONLY_DATA:
        break;

    case CMD_BT_L:
        servo_set_str_cmd((float)(-saved_cfg.str_turn_deg), (float)saved_cfg.str_cmd_speed_dps / (float)servo_freq_hz);
        break;

    case CMD_BT_R:
        servo_set_str_cmd((float)saved_cfg.str_turn_deg, (float)saved_cfg.str_cmd_speed_dps / (float)servo_freq_hz);
        break;

    case CMD_BT_STR_S:
    {
        char query_str[64];
        char value_str[64];

        res = httpd_req_get_url_query_str(msg->req, query_str, sizeof(query_str));
        if (res == ESP_OK)
        {
            res = httpd_query_key_value(query_str, "value", value_str, sizeof(value_str));
        }
        if (res == ESP_OK)
        {
            float value = strtof(value_str, NULL);
            servo_set_str_cmd(value * (float)saved_cfg.str_turn_deg / STEER_SLIDER_MAX,
                              (float)saved_cfg.str_cmd_speed_dps / (float)servo_freq_hz);
        }
        break;
    }

    case CMD_BT_BK:
        if (mot_out_pct == 0.0f)
        {
            servo_set_mot_duty(MOTOR_BACK_SPEED_PCT, 40.0f / (float)servo_freq_hz);
            device_set_led_brightness(LED_BRIGHTNESS_HIGH);
        }
        else if (mot_out_pct < 0.0f)
        {
            servo_set_mot_duty(0.0f, 40.0f / (float)servo_freq_hz);
            device_set_led_brightness(LED_BRIGHTNESS_LOW);
        }
        break;

    case CMD_BT_A_UP_0:
        if (saved_cfg.mot_spd_pct < MOTOR_MAX_PCT)
        {
            saved_cfg.mot_spd_pct++;
        }
        servo_setup_roll_gain();
        if (mot_out_pct > 0.0f)
        {
            servo_set_mot_duty((float)saved_cfg.mot_spd_pct, 0.0f);
        }
        break;

    case CMD_BT_A_DN_0:
        if (saved_cfg.mot_spd_pct > 0)
        {
            saved_cfg.mot_spd_pct--;
        }
        servo_setup_roll_gain();
        if (mot_out_pct > 0.0f)
        {
            servo_set_mot_duty((float)saved_cfg.mot_spd_pct, 0.0f);
        }
        break;

    case CMD_BT_A_UP:
        if (saved_cfg.mot_spd_pct < MOTOR_MAX_PCT)
        {
            saved_cfg.mot_spd_pct++;
        }
        servo_set_mot_duty((float)saved_cfg.mot_spd_pct, 0.0f);
        break;

    case CMD_BT_A_DN:
        if (saved_cfg.mot_spd_pct > 0)
        {
            saved_cfg.mot_spd_pct--;
        }
        servo_set_mot_duty((float)saved_cfg.mot_spd_pct, 0.0f);
        break;

    case CMD_BT_A_R:
        if (saved_cfg.str0_deg < STEER_ADJ_MAX_DEG)
        {
            saved_cfg.str0_deg++;
        }
        servo_set_str_cmd(0.0f, 0.0f);
        servo_set_mot_duty(0.0f, 0.0f);
        break;

    case CMD_BT_A_L:
        if (saved_cfg.str0_deg > STEER_ADJ_MIN_DEG)
        {
            saved_cfg.str0_deg--;
        }
        servo_set_str_cmd(0.0f, 0.0f);
        servo_set_mot_duty(0.0f, 0.0f);
        break;

    case CMD_BT_S_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.gain_str < STEER_GAIN_MAX)
        {
            saved_cfg.gain_str = (float)((int)(saved_cfg.gain_str * 1000.0f) + 1) / 1000.0f;
        }
        break;

    case CMD_BT_S_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.gain_str > STEER_GAIN_MIN)
        {
            saved_cfg.gain_str = (float)((int)(saved_cfg.gain_str * 1000.0f) - 1) / 1000.0f;
        }
        break;

    case CMD_BT_R_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.gain_w_roll < ROLL_GAIN_MAX)
        {
            saved_cfg.gain_w_roll = (float)((int)saved_cfg.gain_w_roll + 1);
        }
        break;

    case CMD_BT_R_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.gain_w_roll > ROLL_GAIN_MIN)
        {
            saved_cfg.gain_w_roll = (float)((int)saved_cfg.gain_w_roll - 1);
        }
        break;

    case CMD_BT_D_ST:
        servo_set_mot_duty(0.0f, 0.0f);
        break;

    case CMD_BT_D_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.gain_str_diff < DIFF_GAIN_MAX)
        {
            saved_cfg.gain_str_diff = (float)((int)(saved_cfg.gain_str_diff * 1000.0f) + 1) / 1000.0f;
        }
        break;

    case CMD_BT_D_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.gain_str_diff > DIFF_GAIN_MIN)
        {
            saved_cfg.gain_str_diff = (float)((int)(saved_cfg.gain_str_diff * 1000.0f) - 1) / 1000.0f;
        }
        break;

    case CMD_BT_STD_NUT_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.ang_std_nut_deg < EX1_MAX_DEG)
        {
            saved_cfg.ang_std_nut_deg += 1;
        }
        servo_set_ex1_angle((float)saved_cfg.ang_std_nut_deg, 0.1f);
        break;

    case CMD_BT_STD_NUT_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.ang_std_nut_deg > EX1_MIN_DEG)
        {
            saved_cfg.ang_std_nut_deg -= 1;
        }
        servo_set_ex1_angle((float)saved_cfg.ang_std_nut_deg, 0.1f);
        break;

    case CMD_BT_STR_TURN_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.str_turn_deg < STEER_MAX_DEG)
        {
            saved_cfg.str_turn_deg += 1;
        }
        break;

    case CMD_BT_STR_TURN_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.str_turn_deg > (STEER_MAX_DEG / 10))
        {
            saved_cfg.str_turn_deg -= 1;
        }
        break;

    case CMD_BT_STRCMD_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.str_cmd_speed_dps < 100)
        {
            saved_cfg.str_cmd_speed_dps++;
        }
        break;

    case CMD_BT_STRCMD_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.str_cmd_speed_dps > 0)
        {
            saved_cfg.str_cmd_speed_dps--;
        }
        break;

    case CMD_IR_ON:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.auto_circling = true;
        break;

    case CMD_IR_OFF:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.auto_circling = false;
        break;

    case CMD_BT_YAW_COEFF_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.yaw_coeff += 0.001f;
        if (saved_cfg.yaw_coeff > GYDIR_YAW_MAX)
        {
            saved_cfg.yaw_coeff = GYDIR_YAW_MAX;
        }
        break;

    case CMD_BT_YAW_COEFF_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.yaw_coeff -= 0.001f;
        if (saved_cfg.yaw_coeff < GYDIR_YAW_MIN)
        {
            saved_cfg.yaw_coeff = GYDIR_YAW_MIN;
        }
        break;

    case CMD_BT_AUTO_CIRC_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.auto_circ_gain += 0.01f;
        if (saved_cfg.auto_circ_gain > 1.0f)
        {
            saved_cfg.auto_circ_gain = 1.0f;
        }
        break;

    case CMD_BT_AUTO_CIRC_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.auto_circ_gain -= 0.01f;
        if (saved_cfg.auto_circ_gain < 0.0f)
        {
            saved_cfg.auto_circ_gain = 0.0f;
        }
        break;

    case CMD_BT_SPD_ADJ_GAIN0_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.spd_adj_gain0 += 0.01f;
        if (saved_cfg.spd_adj_gain0 > 3.0f)
        {
            saved_cfg.spd_adj_gain0 = 3.0f;
        }
        else if (saved_cfg.spd_adj_gain0 < 1.0f)
        {
            saved_cfg.spd_adj_gain0 = 1.0f;
        }
        break;

    case CMD_BT_SPD_ADJ_GAIN0_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        saved_cfg.spd_adj_gain0 -= 0.01f;
        if (saved_cfg.spd_adj_gain0 < 1.0f)
        {
            saved_cfg.spd_adj_gain0 = 1.0f;
        }
        break;

    case CMD_BT_WIFI_CH_UP:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.wifi_ch < WIFI_CH_MAX)
        {
            saved_cfg.wifi_ch++;
        }
        break;

    case CMD_BT_WIFI_CH_DN:
        servo_set_mot_duty(0.0f, 0.0f);
        if (saved_cfg.wifi_ch > 0)
        {
            saved_cfg.wifi_ch--;
        }
        break;

    case CMD_BT_LD_DEFAULT:
    {
        servo_set_mot_duty(0.0f, 0.0f);
        uint32_t op_time_s = saved_cfg.op_time_s;
        saved_cfg = default_cfg;
        saved_cfg.op_time_s = op_time_s;
        break;
    }

    default:
        xTaskNotify(cmd_proc_task_handle, (uint32_t)msg->id, eSetValueWithOverwrite);
        break;
    }

    return res;
}
