////////////////////////////////////////////////////////////////////////
/*
    IMU.c   for MPU6050 / ICM-42607 6-axis acc./gyro. sensor
*/
////////////////////////////////////////////////////////////////////////
#include <math.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <esp_timer.h>
#include <stdio.h>
#include <string.h>
#include "IMU.h"

//////////////////////////////////////////////////////////////
// device specific functions
//////////////// icm426xx using ////////////////
esp_err_t icm426xx_init_I2C();
void icm426xx_sleep_I2C();
void icm426xx_start_read_I2C();
void icm426xx_get_data_I2C();

esp_err_t icm426xx_init_SPI();
void icm426xx_sleep_SPI();
void icm426xx_start_read_SPI();
void icm426xx_get_data_SPI();

void (*IMU_sleep)();
// void (*IMU_startRead)();
void (*IMU_getData)();

//////////////////////////////////////////////////////////////

Tvector6d acc = {0, 0, 0, 0, 0, 0};        // accel raw data
Tvector6d acc_offset = {0, 0, 0, 0, 0, 0}; //

// for automatic calibration
volatile bool gy_auto_cal_done = false;

// Determin the roll axis vector
// Repeatedly roll the bike to measure its roll axis.
#ifdef COMPUTE_ROLL_AXIS
static Tvector6d gyro_data[SAMPLE_COUNT]; // array of gyro data
void compute_roll_axis_direction(Tvector6d *data, int count)
{
    Tvector6d sum = {0., 0., 0.};

    pacc->x = 0.;
    pacc->y = 0.;
    pacc->z = 0.;
    for (int i = 0; i < count; i++) // average == offset
    {
        pacc->x += data[i].x;
        pacc->y += data[i].y;
        pacc->z += data[i].z;
    }
    pacc->x /= count;
    pacc->y /= count;
    pacc->z /= count;

    for (int i = 0; i < count; i++) // Extract the direction vector.
    {
        float dx = data[i].x - pacc->x;
        float dy = data[i].y - pacc->y;
        float dz = data[i].z - pacc->z;
        if (DELTA_ROLL >= 0.0f) // Align directions using the sign of the Y-axis (roll axis).
        {
            sum.x += dx;
            sum.y += dy;
            sum.z += dz;
        }
        else
        {
            sum.x -= dx;
            sum.y -= dy;
            sum.z -= dz;
        }
    }
}

// Calibrate independently 3sec to do this
void calibrate_roll()
{
    getZeroDoing = true;
    for (int i = 0; i < SAMPLE_COUNT; i++) // sample data
    {
        IMU_roll();
        gyro_data[i] = gy;
        vTaskDelayms(1000);
    }
    getZeroDoing = false;
}
#endif

// Called every 4 ms to calibrate the zero point when automatic control is off.
bool IMU_getZero()
{
    static int gyavecount = 0;
    static Tvector6d gysum;
    static uint32_t lastTime = 0;
    uint32_t nowTime;
    bool res;
    float samp_count;

    float temp = IMU_roll();
    res = false;
    nowTime = (uint32_t)(esp_timer_get_time() / 1000);
    if ( (nowTime - lastTime < 100) && (fabsf(temp) < 2.0f) )
    {
        gysum.gx += acc.gx; // acc is raw data
        gysum.gy += acc.gy;
        gysum.gz += acc.gz;
        gyavecount++;
        lastTime = nowTime;
        samp_count = 3 * sv_freq; // 3sec average
        if (gyavecount >= samp_count) // get nsec average
        {                               // calc average
            res = true;
            acc_offset.gx = gysum.gx / samp_count;
            acc_offset.gy = gysum.gy / samp_count;
            acc_offset.gz = gysum.gz / samp_count;
            gyavecount = 0;
            gy_auto_cal_done = true;
            gysum = (Tvector6d){0, 0, 0, 0, 0, 0};
        }
    }
    else
    { // detect noise, big movement, and reset the average
        lastTime = nowTime;
        gyavecount = 0;
        gysum = (Tvector6d){0, 0, 0, 0, 0, 0};
    }
    return res;
}

/////////////////////////////////////////////////////////////////////
// Use device specific functions
/////////////////////////////////////////////////////////////////////

// deg/sec 3-axis calibrated
float IMU_roll()
{
    return GY_YAW * GYDIR_YAW // for stabilizing effect
           + GY_ROLL * GYDIR_ROLL;
}

esp_err_t IMU_init()
{
    extern int PCBver;

    if (PCBver >= 6)
    {
        return icm426xx_init_SPI();
    }
    else
    {
        return icm426xx_init_I2C();
    }
}