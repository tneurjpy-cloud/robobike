/*////////////////////////////////////////////////////////////////////////////////
    imu.c   6-axis acc./gyro. sensor abstraction
////////////////////////////////////////////////////////////////////////////////*/
#include <stddef.h>
#include <math.h>
#include <esp_timer.h>

#include "app_config.h"
#include "device_ctl.h"
#include "imu.h"

void (*imu_sleep)(void) = NULL;
void (*imu_get_data)(void) = NULL;

imu_vector6d_t acc = {0};
imu_vector6d_t acc_offset = {0};

volatile bool gy_auto_cal_done = false;

// Called every 4 ms to calibrate the zero point when automatic control is off.
bool imu_calibrate_zero(void)
{
    static int gy_avg_count = 0;
    static imu_vector6d_t gy_sum = {0};
    static uint32_t last_ms = 0;

    float roll_dps = imu_get_roll_dps();
    bool res = false;
    uint32_t now_ms = app_millis();

    if ((now_ms - last_ms < 100) && (fabsf(roll_dps) < 2.0f))
    {
        gy_sum.gx += acc.gx;
        gy_sum.gy += acc.gy;
        gy_sum.gz += acc.gz;
        gy_avg_count++;
        last_ms = now_ms;

        float sample_count = 3.0f * (float)servo_freq_hz; // 3-sec average
        if (gy_avg_count >= sample_count)
        {
            res = true;
            acc_offset.gx = gy_sum.gx / sample_count;
            acc_offset.gy = gy_sum.gy / sample_count;
            acc_offset.gz = gy_sum.gz / sample_count;
            gy_avg_count = 0;
            gy_auto_cal_done = true;
            gy_sum = (imu_vector6d_t){0};
        }
    }
    else
    { // Detect noise or large movement and reset the average
        last_ms = now_ms;
        gy_avg_count = 0;
        gy_sum = (imu_vector6d_t){0};
    }
    return res;
}

// deg/sec 3-axis calibrated
float imu_get_roll_dps(void)
{
    return (GY_YAW * GYDIR_YAW) + (GY_ROLL * GYDIR_ROLL);
}

esp_err_t imu_init(void)
{
    if (pcb_version >= 6)
    {
        return icm426xx_spi_init();
    }
    return icm426xx_i2c_init();
}
