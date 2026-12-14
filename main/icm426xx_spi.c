/*////////////////////////////////////////////////////////////////////////////////
    icm426xx_spi.c  ICM-426xx 3-wire SPI driver with FSYNC timestamp
////////////////////////////////////////////////////////////////////////////////*/
#include <driver/spi_master.h>
#include <esp_check.h>
#include <esp_log.h>
#include <esp_rom_sys.h>

#include "app_config.h"
#include "imu.h"

static const char TAG[] = "icm426xx_spi";

volatile uint16_t fsync_time_delta = 0; // Time delta from FSYNC to ODR

// Bank 0 register definitions
#define REG_DEVICE_CONFIG   0x01
#define REG_ACCEL_DATA_X1   0x0B
#define REG_TMST_FSYNCH     0x17
#define REG_TMST_FSYNCL     0x18
#define REG_PWR_MGMT0       0x1F
#define REG_GYRO_CONFIG0    0x20
#define REG_ACCEL_CONFIG0   0x21
#define REG_ACCEL_CONFIG1   0x22
#define REG_GYRO_CONFIG1    0x23
#define REG_INTF_CONFIG0    0x35
#define REG_WHO_AM_I        0x75

// Bank 0 registers for accessing Bank MREG1
#define REG_BLK_SEL_W       0x79
#define REG_MADDR_W         0x7A
#define REG_M_W             0x7B
#define REG_BLK_SEL_R       0x7C
#define REG_MADDR_R         0x7D
#define REG_M_R             0x7E

#define IMU_READ_BIT        0x80

#define GY_SENSITIVITY      (1.0f / 65.5f)        // deg/s/LSB (+/-500 dps)
#define GRAVITY_MPS2        9.80665f
#define AC_SENSITIVITY      (GRAVITY_MPS2 / 16384.0f) // +/-2 g

static spi_device_handle_t spi_handle = NULL;

static esp_err_t write_reg_spi(uint8_t reg, uint8_t val)
{
    if (spi_handle == NULL)
    {
        return ESP_FAIL;
    }

    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_TXDATA,
        .cmd = reg & 0x7F,
        .length = 8,
        .tx_data = {val},
    };
    return spi_device_polling_transmit(spi_handle, &t);
}

static esp_err_t write_mreg1(uint8_t reg, uint8_t val)
{
    esp_err_t ret = write_reg_spi(REG_BLK_SEL_W, 0x00);
    if (ret != ESP_OK)
    {
        return ret;
    }
    ret = write_reg_spi(REG_MADDR_W, reg);
    if (ret != ESP_OK)
    {
        return ret;
    }

    esp_rom_delay_us(10); // Required 10-us delay before MREG write.

    ret = write_reg_spi(REG_M_W, val);
    if (ret != ESP_OK)
    {
        return ret;
    }

    esp_rom_delay_us(10); // Required 10-us delay after MREG access.
    return write_reg_spi(REG_BLK_SEL_W, 0x00);
}

static uint8_t read_mreg1_spi(uint8_t reg)
{
    uint8_t val = 0xFF;
    write_reg_spi(REG_BLK_SEL_R, 0x00);
    write_reg_spi(REG_MADDR_R, reg);
    esp_rom_delay_us(10);

    spi_transaction_t t = {
        .flags = SPI_TRANS_USE_RXDATA,
        .cmd = REG_M_R | IMU_READ_BIT,
        .length = 0,
        .rxlength = 8,
    };
    if (spi_device_polling_transmit(spi_handle, &t) == ESP_OK)
    {
        val = t.rx_data[0];
    }
    esp_rom_delay_us(10);
    write_reg_spi(REG_BLK_SEL_R, 0x00);
    return val;
}

static void log_device_attributes(void)
{
    if (spi_handle == NULL)
    {
        return;
    }

    spi_transaction_t t_whoami = {
        .flags = SPI_TRANS_USE_RXDATA,
        .cmd = REG_WHO_AM_I | IMU_READ_BIT,
        .length = 0,
        .rxlength = 8,
    };
    if (spi_device_polling_transmit(spi_handle, &t_whoami) == ESP_OK)
    {
        ESP_LOGI(TAG, "WHO_AM_I: 0x%02x", t_whoami.rx_data[0]);
    }

    spi_transaction_t t_gyro_cfg = {
        .flags = SPI_TRANS_USE_RXDATA,
        .cmd = REG_GYRO_CONFIG0 | IMU_READ_BIT,
        .length = 0,
        .rxlength = 8,
    };
    if (spi_device_polling_transmit(spi_handle, &t_gyro_cfg) == ESP_OK)
    {
        uint8_t val = t_gyro_cfg.rx_data[0];
        ESP_LOGI(TAG, "GYRO_CONFIG0: 0x%02x (FS_SEL=%d, ODR=%d)", val, (val >> 5) & 0x03, val & 0x0F);
    }

    spi_transaction_t t_accel_cfg = {
        .flags = SPI_TRANS_USE_RXDATA,
        .cmd = REG_ACCEL_CONFIG0 | IMU_READ_BIT,
        .length = 0,
        .rxlength = 8,
    };
    if (spi_device_polling_transmit(spi_handle, &t_accel_cfg) == ESP_OK)
    {
        uint8_t val = t_accel_cfg.rx_data[0];
        ESP_LOGI(TAG, "ACCEL_CONFIG0: 0x%02x (FS_SEL=%d, ODR=%d)", val, (val >> 5) & 0x03, val & 0x0F);
    }

    uint8_t tmst_cfg1 = read_mreg1_spi(0x00);
    ESP_LOGI(TAG, "MREG1 TMST_CONFIG1: 0x%02x", tmst_cfg1);
}

static void sleep_spi(void)
{
    if (spi_handle == NULL)
    {
        return;
    }

    ESP_LOGI(TAG, "entering sleep (PWR_MGMT0=0x00)");
    write_reg_spi(REG_PWR_MGMT0, 0x00);
    esp_rom_delay_us(250);
}

// Burst read 14 bytes: Accel & Gyro (12 bytes) + FSYNC time delta (2 bytes)
static void get_data_spi(void)
{
    static int16_t raw_16[7] __attribute__((aligned(4)));
    static spi_transaction_t t_burst = {
        .flags = 0,
        .cmd = REG_ACCEL_DATA_X1 | IMU_READ_BIT,
        .length = 0,
        .rxlength = 14 * 8,
        .rx_buffer = raw_16,
        .tx_buffer = NULL,
    };

    if (spi_device_polling_transmit(spi_handle, &t_burst) == ESP_OK)
    {
        acc.x = raw_16[0] * AC_SENSITIVITY;
        acc.y = raw_16[1] * AC_SENSITIVITY;
        acc.z = raw_16[2] * AC_SENSITIVITY;
        acc.gx = raw_16[3] * GY_SENSITIVITY;
        acc.gy = raw_16[4] * GY_SENSITIVITY;
        acc.gz = raw_16[5] * GY_SENSITIVITY;
        fsync_time_delta = (uint16_t)raw_16[6];
    }
}

static void init_fsync(void)
{
    // MREG1 TMST_CONFIG1 = 0x07 (TMST_EN | TMST_FSYNC_EN | TMST_DELTA_EN)
    write_mreg1(0x00, 0x07);
    write_reg_spi(REG_INTF_CONFIG0, 0x20); // Little Endian format
    write_reg_spi(REG_PWR_MGMT0, 0x0F);    // Power ON (Accel + Gyro ON)
    esp_rom_delay_us(250);                 // Required >= 200 us delay
}

esp_err_t icm426xx_spi_init(void)
{
    imu_sleep = sleep_spi;
    imu_get_data = get_data_spi;

    const spi_bus_config_t bus_cfg = {
        .sclk_io_num = PIN_SPI_SCLK,
        .mosi_io_num = PIN_SPI_SDA,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 32,
    };

    const spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 10 * 1000000, // 10 MHz
        .mode = 0,
        .spics_io_num = PIN_SPI_CS,
        .queue_size = 1,
        .command_bits = 8,
        .address_bits = 0,
        .flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_3WIRE,
    };

    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_DISABLED), TAG, "Failed to initialize SPI bus");
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SPI2_HOST, &dev_cfg, &spi_handle), TAG, "Failed to add SPI device");

    app_delay_ms(10);
    write_reg_spi(REG_DEVICE_CONFIG, 0x00);
    app_delay_ms(10);

    write_reg_spi(REG_GYRO_CONFIG0, 0x45);  // 500 dps, 1.6 kHz
    write_reg_spi(REG_ACCEL_CONFIG0, 0x65); // +/-2 g, 1.6 kHz
    write_reg_spi(REG_GYRO_CONFIG1, 0x00);  // bypass Lo-pass
    write_reg_spi(REG_ACCEL_CONFIG1, 0x07); // 40 Hz Lo-pass

    init_fsync();
    ESP_LOGI(TAG, "ICM-426xx 3-Wire SPI Initialized with FSYNC Timestamp.");
    log_device_attributes();

    // Acquire SPI2 bus permanently to eliminate per-transaction mutex overhead
    ESP_RETURN_ON_ERROR(spi_device_acquire_bus(spi_handle, portMAX_DELAY), TAG, "Failed to acquire SPI bus");

    return ESP_OK;
}
