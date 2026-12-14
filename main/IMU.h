/*////////////////////////////////////////////////////////////////////////////////
    imu.h   6-axis IMU abstraction & orientation macros
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <esp_err.h>

typedef struct
{
    float x;
    float y;
    float z;
    float gx;
    float gy;
    float gz;
} imu_vector6d_t;

extern imu_vector6d_t acc;        // Last IMU data (Vert Dn:x+, Left Dn:z+, Nose Dn:y+)
extern imu_vector6d_t acc_offset; // Offsets of IMU data

extern volatile bool gy_auto_cal_done;
extern float *yaw_coeff;
extern uint32_t servo_freq_hz;    // [Hz] Servo control calculation period

extern void (*imu_sleep)(void);
extern void (*imu_get_data)(void);

esp_err_t imu_init(void);
float imu_get_roll_dps(void);
bool imu_calibrate_zero(void);

// Driver init functions (internal backends)
esp_err_t icm426xx_i2c_init(void);
esp_err_t icm426xx_spi_init(void);
extern volatile uint16_t fsync_time_delta;

////////////////////////////////////////////////
#define IMU_ODR_TERM_US 625 // 1 / 1600 Hz = 625 us

////////////////////////////////////////////////////////////////
// Define macros corresponding to physical orientation based on IMU output axis definition.
// If the mounting direction of the IMU is changed, modify only this section.
// Direction vector indicating the IMU ROLL axis
// IMU output axis definition: Unified to Right-Hand Rule
////////////////////////////////////////////////////////////////
// Angular velocity (deg/s)
#define GY_ROLL         (-(acc.gy - acc_offset.gy))
#define GY_ROLL_PTR(p)  (-((p)->gy - acc_offset.gy))
#define GY_PITCH        (acc.gz - acc_offset.gz)
#define GY_PITCH_PTR(p) ((p)->gz - acc_offset.gz)
#define GY_YAW          (-(acc.gx - acc_offset.gx))
#define GY_YAW_PTR(p)   (-((p)->gx - acc_offset.gx))

// Acceleration (m/s^2)
#define ACC_X_PTR(p)    (-(p)->y) // head
#define ACC_Y_PTR(p)    ((p)->z)  // right
#define ACC_Z_PTR(p)    (-(p)->x) // down
#define LATERAL_G       (acc.z)

#define GYDIR_YAW       (*yaw_coeff)
#define GYDIR_ROLL      0.9996f

#define GYDIR_YAW_MIN   (-0.02f)
#define GYDIR_YAW_MAX   (0.02f)
