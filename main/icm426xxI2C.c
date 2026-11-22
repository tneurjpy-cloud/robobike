/*
    IMU datasheet
   *ICM-42607   https://www.lcsc.com/datasheet/C2879807.pdf
    ICM-40608   https://www.lcsc.com/datasheet/C2833762.pdf
    ICM-42670   https://www.lcsc.com/datasheet/C3288646.pdf
*/
#include "project.h"

static const char TAG[] = "icm426xxI2C";

#define IMU_ADDR 0x68        // AD0 = GND
#define ICM42607_WHOAMI 0x60 //
#define PWR_MGMT0 0x1F       // Power management settings
#define ACCEL_DATA_X1 0x0B   // Accelerometer X-axis high byte
#define GYRO_CONFIG0 0x20    // [6,5] GYRO_UI_FS_SEL [3,0] GYRO_ODR
#define ACCEL_CONFIG0 0x21   //
#define ACCEL_CONFIG1 0x22   //
#define GYRO_CONFIG1 0x23    // [2,0] GYRO_UI_FILT_BW
#define INTF_CONFIG0 0x35    // for endian change

#define WHO_AM_I 0x75          // Device ID register
#define ACC_LOPASS_NON 0x00    // ODR=1.6kHz=800Hz
#define ACC_LOPASS_40HZ 0x07   //
#define I2C_MASTER_TIMEOUT 100 // msec

#define GY_SENSITIVITY (1.0f / 65.5f)       // deg/sec/LSB  ±500/dps
#define GRAVITY 9.80665f                    //
#define AC_SENSITIVITY (GRAVITY / 16384.0f) // When configured for ±2 g.
#define I2C_CLOCK_SPD 1200000               // Hz (1.2 MHz)

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_handle;

static esp_err_t i2c_write(uint8_t reg_addr, uint8_t *data, size_t len)
{
    uint8_t buf[len + 1];
    buf[0] = reg_addr;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(dev_handle, buf, len + 1, I2C_MASTER_TIMEOUT);
}

static esp_err_t i2c_read(uint8_t reg, uint8_t *data, size_t len)
{
    esp_err_t ret = i2c_master_transmit_receive(dev_handle, &reg, 1, data, len, I2C_MASTER_TIMEOUT);
    i2c_master_bus_reset(bus_handle);

    return ret;
}

// Accel+-  0:16g 1:8g 2:4g 3:2g
// Gyro+-   0:250dps 1:500dps 2:1000dps 3:2000dps
static esp_err_t get_fs(void)
{
    uint8_t data;
    ESP_RETURN_ON_ERROR(i2c_read(ACCEL_CONFIG0, &data, 1), TAG, "Read ACCEL_CONFIG0 failed");
    ESP_LOGI(TAG, "Accel FS=%d", (data >> 5) & 0x07);

    ESP_RETURN_ON_ERROR(i2c_read(GYRO_CONFIG0, &data, 1), TAG, "Read GYRO_CONFIG0 failed");
    ESP_LOGI(TAG, "Gyro FS=%d", (data >> 5) & 0x07);

    return ESP_OK;
}

static esp_err_t read_who_am_i(void)
{
    uint8_t who_am_i = 0;
    ESP_RETURN_ON_ERROR(i2c_read(WHO_AM_I, &who_am_i, 1), TAG, "Failed to read WHO_AM_I reg");

    if (who_am_i != ICM42607_WHOAMI)
    {
        ESP_LOGE(TAG, "WHO_AM_I check failed: expected 0x%02x, got 0x%02x", ICM42607_WHOAMI, who_am_i);
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_LOGI(TAG, "WHO_AM_I: 0x%02x", who_am_i);
    return ESP_OK;
}

static void sleep_I2C(void)
{
    uint8_t sleep_mode = 0x00; // GYRO_MODE=00 (off), ACCEL_MODE=00 (off), IDLE=0, ACCEL_LP_CLK_SEL=0
    ESP_LOGI(TAG, "entering sleep (PWR_MGMT0=0x%02X)", sleep_mode);
    i2c_write(PWR_MGMT0, &sleep_mode, 1);
}

///////////////////////////////////////////////////////////////////////////////////////////
static uint8_t raw[12] = {0};
static volatile bool i2c_done = true;

//// I2C end of read data
static bool IRAM_ATTR i2c_trans_done_callback(i2c_master_dev_handle_t dev_handle,
                                              const i2c_master_event_data_t *event_data,
                                              void *user_ctx)
{
    i2c_done = true;
    return false;
}

//// I2C reading
static void get_data_I2C()
{
    uint32_t timeout = 0;
    static uint8_t addr[1] = {ACCEL_DATA_X1};

    i2c_done = false;
    i2c_master_transmit_receive(dev_handle, addr, 1, raw, 12, 0);

    while (!i2c_done && timeout < 100)
    { // timeout = 2ms
        esp_rom_delay_us(10);
        timeout++;
    }
    int16_t *raw_16 = (int16_t *)raw;
    acc.x = raw_16[0] * AC_SENSITIVITY;
    acc.y = raw_16[1] * AC_SENSITIVITY;
    acc.z = raw_16[2] * AC_SENSITIVITY;
    acc.gx = raw_16[3] * GY_SENSITIVITY;
    acc.gy = raw_16[4] * GY_SENSITIVITY;
    acc.gz = raw_16[5] * GY_SENSITIVITY;
}

static esp_err_t write_reg_I2C(uint8_t reg, uint8_t val)
{
    return i2c_write(reg, &val, 1);
}

///////////////////////////////////////////////////////////////////////////////////
esp_err_t icm426xx_init_I2C(void)
{
    IMU_sleep = sleep_I2C;
    IMU_getData = get_data_I2C;

    // --- Phase 1: Create the I2C bus for initial synchronous writes. ---
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = (gpio_num_t)I2C_MASTER_SDA_IO,
        .scl_io_num = (gpio_num_t)I2C_MASTER_SCL_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &bus_handle), TAG, "Phase1 bus init failed");

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = IMU_ADDR,
        .scl_speed_hz = I2C_CLOCK_SPD,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle), TAG, "Phase1 add dev failed");

    // --- Configure IMU registers. ---
    write_reg_I2C(GYRO_CONFIG0, 0x45);             // GYRO_UI_FS_SEL=500dps(0100), GYRO_ODR=1.6KHz(0101)
    write_reg_I2C(ACCEL_CONFIG0, 0x65);            // 0b01100101
    write_reg_I2C(GYRO_CONFIG1, ACC_LOPASS_NON);   // bypass Lo-pass
    write_reg_I2C(ACCEL_CONFIG1, ACC_LOPASS_40HZ); // 40Hz Lo-pass
    write_reg_I2C(PWR_MGMT0, 0x0F);                // Power ON (Accel + Gyro ON)
    write_reg_I2C(INTF_CONFIG0, 0x20);             // Change to Little Endian format

    // Verify registers and check WHO_AM_I.
    read_who_am_i();
    get_fs();

    // --- Release the Phase 1 bus. ---
    i2c_master_bus_rm_device(dev_handle);
    i2c_del_master_bus(bus_handle);

    vTaskDelayms(100);

    // --- Configure GPIO (IMU_INT0). ---
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << IO_10),
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_POSEDGE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .pull_up_en = GPIO_PULLUP_DISABLE,
    };
    gpio_config(&io_conf);

    // --- Phase 2: Recreate the I2C bus for asynchronous transfers with trans_queue_depth configured. ---
    i2c_master_bus_config_t async_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = (gpio_num_t)I2C_MASTER_SDA_IO,
        .scl_io_num = (gpio_num_t)I2C_MASTER_SCL_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
        .trans_queue_depth = 10,
    };
    i2c_new_master_bus(&async_bus_config, &bus_handle);
    i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle);

    // Register the callback.
    i2c_master_event_callbacks_t cbs = {
        .on_trans_done = i2c_trans_done_callback,
    };
    i2c_master_register_event_callbacks(dev_handle, &cbs, NULL);
    ESP_LOGI(TAG, "ICM-426xx I2C initialized.");

    return ESP_OK;
}