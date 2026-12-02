#include "project.h"

static const char *TAG = "web_api";

// Convert command IDs to names.
const char *cmdID_to_str(TcmdID id)
{
    switch (id)
    {
#define AS_STRING(name) \
    case name:          \
        return #name;
        COMMAND_LIST(AS_STRING)
#undef AS_STRING
    default:
        return "unknown";
    }
}

char *get_edit_data()
{
    static char rescsv[128];

    float str_cmd_rate = (float)str_cmd0 / (float)saved.str_turn * STR_SLIDER_MAX;

    /*  for java script
    const CSV_KEYS = [
        "HEADER",        // 0: 'b'
        "PROG_VER",      // 1
        "DATA_VER",      // 2
        "STATUS",        // 3
        "STR0",          // 4
        "MOT_SPD",       // 5
        "GAIN_STR",      // 6
        "GAIN_W_ROLL",   // 7
        "GAIN_DIFF",     // 8
        "ANG_STD_NUT",   // 9
        "STR_TURN",      // 10
        "YAW_COEFF",     // 11
        "AUTO_CIRCLING", // 12
        "STR_CMD_RATE",  // 13
        "STR_CMD_SPD",   // 14
        "AUTO_CIRC_GAIN",// 15
        "DOSWEEP",       // 16
        "SPD_ADJ_GAIN0"  // 17
        "WIFI_CH"        // 18
    ];
    */

    int len =
        snprintf(rescsv, sizeof(rescsv),
                 "b,%d,%d,%s,%d,%d,%.3f,%.3f,%.3f,%d,%d,%.3f,%d,%.3f,%d,%.3f,%d,%.3f,%d\n",
                 PROGVER,
                 DATAVER,
                 "OK",
                 saved.str0,
                 saved.mot_spd,
                 saved.gain_str,
                 saved.gain_w_roll,
                 saved.gain_str_diff,
                 saved.ang_std_nut,
                 saved.str_turn,
                 saved.yaw_coeff,
                 saved.autoCircling,
                 str_cmd_rate,
                 saved.str_cmd_speed,
                 saved.auto_circ_gain,
                 doSweep,
                 saved.spd_adj_gain0,
                 saved.WiFi_Ch);

    if (len >= sizeof(rescsv))
    {
        ESP_LOGE(TAG, "get_edit_data: buffer overflow");
        rescsv[sizeof(rescsv) - 1] = '\0'; // Ensure null-termination
    }
    return rescsv;
}

////////////////////////////////////////////////////////
typedef struct
{
    uint32_t time;
    Tvector6d acc;
    float drv;
    float str;
    float std;
    float swp_sg;
    float sv_pos;
} Tlogvector;

Tlogvector ring_buffer[RING_BUF_SIZE];
static volatile uint16_t index_w = 0; // Next write position
static volatile uint16_t index_r = 0; // Last read position

////////////////////////////////////////////////////////
/// called in Control task for data logging
void put_control_data()
{
    extern adc_oneshot_unit_handle_t adc1_handle;
    Tlogvector *p;
    int adc_raw;
    extern float swp_sg;

    adc_oneshot_read(adc1_handle, ADC_CHANNEL_2, &adc_raw);

    p = &ring_buffer[index_w];
    p->time = millis();
    p->acc = acc;
    p->drv = mot_out;
    p->str = str_out;
    p->std = ex1_out;
    p->swp_sg = swp_sg;
    p->sv_pos = adc_raw * (180.0f / 4096.0f) - 90.0f;
    atomic_thread_fence(memory_order_release); // Ensure all writes above are visible before proceeding.
    index_w = (index_w + 1) % RING_BUF_SIZE;

    if (index_w == index_r) // Over flow,
    {
        index_r = (index_r + 1) % RING_BUF_SIZE; // discard old data
    }
}

/*
a,3715500,-100.000,-90.000,-90.000,-111.267,-129.328,-134.046
Each CSV record is formatted into a 128-byte temporary buffer.
*/
// call this in web server task to get data for monitor
char *get_control_data()
{
    static char buf[CTL_DATA_BUFSIZE];

    /*  for java script
    const MON_CSV_KEYS = [
        "HEADER",   // 0: 'a'
        "TIME_MS",  // 1
        "SV_DRV",   // 2
        "SV_STR",   // 3
        "SV_STD",   // 4
        "SWP_SG",   // 5
        "SV_POS"    // 6
        "GY_ROLL",  // 7
        "GY_YAW",   // 8
        "GY_PITCH", // 9
        "ACC_X",    // 10
        "ACC_Y",    // 11
        "ACC_Z",    // 12
    ];
    */
    buf[0] = '\0';
    while (index_r != index_w)
    {
        char item_buf[128];
        Tlogvector *p = &ring_buffer[index_r];
        Tvector6d *pa = &p->acc;
        int len = snprintf(item_buf, sizeof(item_buf),
                           "a,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                           p->time,
                           p->drv,
                           p->str,
                           p->std,
                           p->swp_sg,
                           p->sv_pos,
                           GY_ROLL_P(pa),
                           GY_YAW_P(pa),
                           GY_PITCH_P(pa),
                           ACC_X(pa),
                           ACC_Y(pa),
                           ACC_Z(pa));
        if (strlen(buf) + len + 1 > sizeof(buf)) // check buf length
        {
            break;
        }
        strcat(buf, item_buf);
        index_r = (index_r + 1) % RING_BUF_SIZE;
    }
    return buf;
}

char *clear_buffer_data()
{
    static char res[] = "OK";

    ESP_LOGI(TAG, "/clear_buffer");
    index_r = index_w;
    return res;
}

///////////////////////////////////////////////////////////////////
// TASK of Control commands of long sequences
///////////////////////////////////////////////////////////////////
static TaskHandle_t xcmdProc_CallerHandle = NULL;
static TaskHandle_t xcmdProc_TaskHandle = NULL;
static volatile bool cmdProc_busy;

// cmdProcTask ////////////////////////////////////////////////////
static void cmdProcTask(void *pvParameters)
{
    TcmdID cmdid;
    extern bool doSweep;

    for (;;)
    {
        cmdProc_busy = false;
        xTaskNotifyWait(0, 0, (uint32_t *)&cmdid, portMAX_DELAY);
        cmdProc_busy = true;

        ESP_LOGI(TAG, "Task command= %s", cmdID_to_str(cmdid));

        switch (cmdid)
        {
        case stp_all:
            auto_disable();
            set_mot_duty(0.0f, SERVO_NEUTRAL_DUTY);
            set_ex1_angle(saved.ang_std_nut + STD_STD_NUT, SERVO_NEUTRAL_DUTY);
            set_str_cmd(0, SERVO_NEUTRAL_DUTY);
            savenvs(); // save NVS flash memory
            break;

        case bt_F:
            rollgain_setup();
            if (mot_out != 0.0f) // running
            {
                set_str_cmd(0.0f, saved.str_cmd_speed * 0.5f / sv_freq); // Return slowly.
            }
            else // start on stop
            {    // down the stand slowly, motor on, up the stand
                auto_disable();
                set_led_brightness(LEDHIGH);
                set_ex1_angle((float)((STD_STD_NUT + saved.ang_std_nut) + saved.ang_std_nut * 3) / 4.0f, 0.1f);
                wait_ex1_angle();
                set_str_cmd(-10.0f, 0.1f); // cancel leaning to the left
                set_ex1_angle(saved.ang_std_nut, 0.02f);
                wait_ex1_angle();
                wait_str_angle();
                set_mot_duty(saved.mot_spd, 0.0f);
                set_str_cmd(0.0f, 0.0f);
                auto_enable();
                set_ex1_angle(STD_RUN, 1.f);
            }
            break;

        case bt_S:
            bool s = false;
            if (mot_out != 0.0f)
            {
                s = true;
            }
            if (mot_out > 0)
            {
                if (str_target != 0.f)
                {
                    set_str_cmd(0.0f, 60.0f / (float)sv_freq);
                    wait_str_angle();
                    vTaskDelayms(100);
                }
                set_str_cmd(-STR_STOP, 1.0f);                         // Turn left.
                set_ex1_angle(saved.ang_std_nut + STD_STD_NUT, 0.0f); // Deploy the stand first.
                vTaskDelayms(300);
                auto_disable();
                set_str_cmd(STR_STOP, 1.5f);
                set_mot_duty(0.0f, 1.0f);
                vTaskDelayms(400);
                set_led_brightness(LEDLOW);
            }
            else
            {
                set_mot_duty(0.0f, 0.0f);
                set_led_brightness(LEDLOW);
            }
            set_str_cmd(0.0f, 0.0f);

            if (s)
            {
                vTaskDelayms(50);
                savenvs();
            }
            break;

        case bt_sweepON:
            extern void init_sweep();
            init_sweep();
            break;

        case bt_sweepOFF:
            doSweep = false;
            break;

        case bt_Std_nutAuto:
            set_mot_duty(0.0f, 0.0f);
            set_ex1_angle(-10.0f, 0.1f);
            while (ex1_out > ex1_cmd)
            {
                ESP_LOGI(TAG, "az=%f", LATERAL_G);
                vTaskDelayms(20);
                if (ex1_out <= ex1_cmd)
                {
                    break;
                }
                else if (LATERAL_G <= 0.5f)
                {
                    vTaskDelayms(40);
                    if (LATERAL_G <= 0.5f)
                    {
                        break;
                    }
                }
            }

            if (saved.ang_std_nut < EX1MAX)
                saved.ang_std_nut += 1;

            set_ex1_angle(saved.ang_std_nut, 1);
            break;

        default:
            break;
        }

        xTaskNotifyGive(xcmdProc_CallerHandle);
    }
}

//// httpd task /////////////////////////////////////////////////////////////////////////
esp_err_t put_command(control_msg_t *msg)
{
    esp_err_t res = pdPASS;

    if (xcmdProc_TaskHandle == NULL) // Create the object used for mutual exclusion.
    {
        UBaseType_t currentPriority = uxTaskPriorityGet(NULL);
        UBaseType_t newPriority = (currentPriority > 0) ? (currentPriority - 1) : 0;
        xTaskCreate(cmdProcTask, "cmdProcTask", 3072, NULL, newPriority, &xcmdProc_TaskHandle);
        ESP_LOGI(TAG, "cmdProcTask created.");
    }

    xcmdProc_CallerHandle = xTaskGetCurrentTaskHandle();
    xTaskNotifyStateClear(NULL); // Clear the completion-wait flag.
    if (cmdProc_busy)            // A long-running command is in progress.
    {
        if (msg->id == bt_L || msg->id == bt_R)
        {
            // Wait for steering commands during startup; subsequent commands queue in the web server.
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        }
        else
        { // Ignore other commands while busy.
            return res;
        }
    }

    if (msg->id != only_data)
        ESP_LOGI(TAG, "put cmd= %s", cmdID_to_str(msg->id));

    switch (msg->id)
    { // Handle commands that should return immediately in this function.
    case unknown:
        break;

    case only_data:
        break;

    case bt_L:
        set_str_cmd(-saved.str_turn, saved.str_cmd_speed / (float)sv_freq);
        break;

    case bt_R:
        set_str_cmd(saved.str_turn, saved.str_cmd_speed / (float)sv_freq);
        break;

    case bt_Str_S: // Control by sliding bar
        char query_str[64];
        char value_str[64];

        res = httpd_req_get_url_query_str(msg->req, query_str, sizeof(query_str));
        res = httpd_query_key_value(query_str, "value", value_str, sizeof(value_str));
        float value = atof(value_str);
        set_str_cmd(value * saved.str_turn / STR_SLIDER_MAX, saved.str_cmd_speed / (float)sv_freq);
        break;

    case bt_BK:
        if (mot_out == 0) // Stopped
        {
            set_mot_duty(MOT_SPEED_BACK, (40.0f / (float)sv_freq));
            set_led_brightness(LEDHIGH);
        }
        else if (mot_out < 0)
        {
            set_mot_duty(0.0f, (40.0f / (float)sv_freq));
            set_led_brightness(LEDLOW);
        }
        break;

    case bt_A_Up_0:
        if (saved.mot_spd < MOTMAX)
            saved.mot_spd++;
        rollgain_setup();

        if (mot_out > 0) // Moving
        {
            set_mot_duty(saved.mot_spd, 0.0f);
        }
        break;

    case bt_A_Dn_0:
        if (saved.mot_spd > 0)
            saved.mot_spd--;
        rollgain_setup();

        if (mot_out > 0) // Moving
        {
            set_mot_duty(saved.mot_spd, 0.0f);
        }
        break;

    case bt_A_Up:
        if (saved.mot_spd < MOTMAX)
            saved.mot_spd++;
        set_mot_duty(saved.mot_spd, 0.0f);
        break;

    case bt_A_Dn:
        if (saved.mot_spd > 0)
            saved.mot_spd--;
        set_mot_duty(saved.mot_spd, 0.0f);
        break;

    case bt_A_R:
        if (saved.str0 < STR_ADJ_MAX)
            saved.str0++;
        set_str_cmd(0.0f, 0.0f); // + = Right turn
        set_mot_duty(0.0f, 0.0f);
        break;

    case bt_A_L:
        if (saved.str0 > STR_ADJ_MIN)
            saved.str0--;
        set_str_cmd(0.0f, 0.0f); // - = Left turn
        set_mot_duty(0.0f, 0.0f);
        break;

    case bt_S_Up:
        set_mot_duty(0.0f, 0.0f);
        if (saved.gain_str < STR_GA_MAX)
            saved.gain_str = ((int)(saved.gain_str * 1000) + 1) / 1000.f;
        break;

    case bt_S_Dn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.gain_str > STR_GA_MIN)
            saved.gain_str = ((int)(saved.gain_str * 1000) - 1) / 1000.f;
        break;

    case bt_R_Up:
        set_mot_duty(0.0f, 0.0f);
        if (saved.gain_w_roll < ROLL_GA_MAX)
            saved.gain_w_roll = ((int)(saved.gain_w_roll * 1) + 1);
        break;

    case bt_R_Dn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.gain_w_roll > ROLL_GA_MIN)
            saved.gain_w_roll = ((int)(saved.gain_w_roll * 1) - 1);
        break;

    case bt_D_St:
        set_mot_duty(0.0f, 0.0f);
        break;

    case bt_D_Up:
        set_mot_duty(0.0f, 0.0f);
        if (saved.gain_str_diff < DIFF_GA_MAX)
            saved.gain_str_diff = ((int)(saved.gain_str_diff * 1000) + 1) / 1000.f;
        break;

    case bt_D_Dn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.gain_str_diff > DIFF_GA_MIN)
            saved.gain_str_diff = ((int)(saved.gain_str_diff * 1000) - 1) / 1000.f;
        break;

    case bt_Std_nutUp:
        set_mot_duty(0.0f, 0.0f);
        if (saved.ang_std_nut < EX1MAX)
            saved.ang_std_nut += 1;
        set_ex1_angle(saved.ang_std_nut, 0.1f);
        break;

    case bt_Std_nutDn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.ang_std_nut > EX1MIN)
            saved.ang_std_nut -= 1;
        set_ex1_angle(saved.ang_std_nut, 0.1f);
        break;

    case bt_str_turnUp:
        set_mot_duty(0.0f, 0.0f);
        if (saved.str_turn < STRMAX)
            saved.str_turn += 1;
        break;

    case bt_str_turnDn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.str_turn > (STRMAX / 10))
            saved.str_turn -= 1;
        break;

    case bt_strcmd_Up:
        set_mot_duty(0.0f, 0.0f);
        if (saved.str_cmd_speed < 100)
            saved.str_cmd_speed++;
        break;

    case bt_strcmd_Dn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.str_cmd_speed > 0)
            saved.str_cmd_speed--;
        break;

    case IR_ON:
        set_mot_duty(0.0f, 0.0f);
        saved.autoCircling = true;
        break;

    case IR_OFF:
        set_mot_duty(0.0f, 0.0f);
        saved.autoCircling = false;
        break;

    case bt_yaw_coeffUp:
        set_mot_duty(0.0f, 0.0f);
        if (saved.yaw_coeff < GYDIR_YAW_MAX)
            saved.yaw_coeff += 0.001f;
        if (saved.yaw_coeff > GYDIR_YAW_MAX)
            saved.yaw_coeff = GYDIR_YAW_MAX;
        break;

    case bt_yaw_coeffDn:
        set_mot_duty(0.0f, 0.0f);
        if (saved.yaw_coeff > GYDIR_YAW_MIN)
            saved.yaw_coeff -= 0.001f;
        if (saved.yaw_coeff < GYDIR_YAW_MIN)
            saved.yaw_coeff = GYDIR_YAW_MIN;
        break;

    case bt_autoCirc_Up:
        set_mot_duty(0.0f, 0.0f);
        saved.auto_circ_gain += 0.01f;
        if (saved.auto_circ_gain > 1.0f)
            saved.auto_circ_gain = 1.0f;
        break;

    case bt_autoCirc_Dn:
        set_mot_duty(0.0f, 0.0f);
        saved.auto_circ_gain -= 0.01f;
        if (saved.auto_circ_gain < 0.0f)
            saved.auto_circ_gain = 0.0f;
        break;

    case bt_Spd_Adj_Gain0_UP:
        set_mot_duty(0.0f, 0.0f);
        saved.spd_adj_gain0 += 0.01f;
        if (saved.spd_adj_gain0 > 3.0f)
            saved.spd_adj_gain0 = 3.0f;
        else if (saved.spd_adj_gain0 < 1.0f)
            saved.spd_adj_gain0 = 1.0f;
        break;

    case bt_Spd_Adj_Gain0_DN:
        set_mot_duty(0.0f, 0.0f);
        saved.spd_adj_gain0 -= 0.01f;
        if (saved.spd_adj_gain0 < 1.0f)
            saved.spd_adj_gain0 = 1.0f;
        break;

    case bt_WiFi_Ch_Up:
        set_mot_duty(0.0f, 0.0f);
        saved.WiFi_Ch++;
        if (saved.WiFi_Ch > WiFi_CH_MAX)
            saved.WiFi_Ch = WiFi_CH_MAX;
        break;

    case bt_WiFi_Ch_Dn:
        set_mot_duty(0.0f, 0.0f);
        saved.WiFi_Ch--;
        if (saved.WiFi_Ch < 0)
            saved.WiFi_Ch = 0;
        break;

    case bt_Ld_Default:
        set_mot_duty(0.0f, 0.0f);
        uint32_t opt = saved.op_time_s;
        saved = savedefault;
        saved.op_time_s = opt;
        break;

    default: // Only the last command is executed, so do nothing here.
        xTaskNotify(xcmdProc_TaskHandle, msg->id, eSetValueWithOverwrite);
        break;
    }
    return res;
}
