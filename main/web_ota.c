/*////////////////////////////////////////////////////////////////////////////////
    web_ota.c   OTA firmware update HTTP handlers
////////////////////////////////////////////////////////////////////////////////*/
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>

#include "app_config.h"
#include "device_ctl.h"
#include "servo.h"
#include "web_ota.h"

#define ESP32_BIN_MAGIC     0xE9
#define OTA_BUF_SIZE        1024

static const char *TAG = "web_ota";

extern const char ota_start[] asm("_binary_ota_html_start");
extern const char ota_end[] asm("_binary_ota_html_end");
extern const int32_t ota_len asm("ota_html_length");

static char ota_rx_buffer[OTA_BUF_SIZE];

static esp_err_t ota_get_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "Serve ota page");
    httpd_resp_set_type(req, "text/html; charset=UTF-8");
    httpd_resp_send(req, ota_start, ota_len);
    return ESP_OK;
}

const httpd_uri_t ota_get = {
    .uri = "/ota",
    .method = HTTP_GET,
    .handler = ota_get_handler};

static esp_err_t ota_post_handler(httpd_req_t *req)
{
    esp_ota_handle_t update_handle = 0;

    ESP_LOGI(TAG, "Starting OTA update...");

    // Stop servo PWM output during OTA update
    servo_auto_disable();
    device_set_led_brightness(LED_BRIGHTNESS_HIGH);
    stop_servo = true;

    const esp_partition_t *update_partition = esp_ota_get_next_update_partition(NULL);
    if (update_partition == NULL)
    {
        ESP_LOGE(TAG, "OTA partition not found.");
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Writing to partition: %s", update_partition->label);

    esp_err_t err = esp_ota_begin(update_partition, OTA_SIZE_UNKNOWN, &update_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    int remaining = req->content_len;
    bool is_first_packet = true;
    ESP_LOGI(TAG, "Receiving data... Total length: %d bytes", remaining);

    while (remaining > 0)
    {
        int to_read = (remaining < OTA_BUF_SIZE) ? remaining : OTA_BUF_SIZE;
        int received = httpd_req_recv(req, ota_rx_buffer, to_read);

        if (received <= 0)
        {
            if (received == HTTPD_SOCK_ERR_TIMEOUT)
            {
                ESP_LOGW(TAG, "Socket timeout... Retrying");
                continue;
            }
            ESP_LOGE(TAG, "Error occurred during data reception.");
            esp_ota_abort(update_handle);
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }

        if (is_first_packet)
        {
            is_first_packet = false;
            if ((uint8_t)ota_rx_buffer[0] != ESP32_BIN_MAGIC)
            {
                ESP_LOGE(TAG, "Invalid file: Magic byte is not 0xE9 (0x%02X)", (uint8_t)ota_rx_buffer[0]);
                esp_ota_abort(update_handle);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid firmware image (Missing 0xE9)");
                return ESP_FAIL;
            }
            ESP_LOGI(TAG, "Firmware header validation (0xE9) successful.");
        }

        err = esp_ota_write(update_handle, (const void *)ota_rx_buffer, received);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
            esp_ota_abort(update_handle);
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }

        remaining -= received;
    }

    ESP_LOGI(TAG, "All data received and written successfully.");

    err = esp_ota_end(update_handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_end failed (Image validation failed): %s", esp_err_to_name(err));
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    err = esp_ota_set_boot_partition(update_partition);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "OTA update successful. Rebooting...");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_send(req, "Success", HTTPD_RESP_USE_STRLEN);

    app_delay_ms(1000);
    esp_restart();

    return ESP_OK;
}

const httpd_uri_t ota_update = {
    .uri = "/update",
    .method = HTTP_POST,
    .handler = ota_post_handler};
