/*////////////////////////////////////////////////////////////////////////////////
    web_handler.c   HTTP URI handlers & captive portal routing
////////////////////////////////////////////////////////////////////////////////*/
#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <lwip/inet.h>
#include <lwip/sockets.h>

#include "app_config.h"
#include "device_ctl.h"
#include "servo.h"
#include "web_api.h"
#include "web_handler.h"
#include "web_ota.h"

#define DO_LOG_URI 0
static const char *TAG = "web_handler";

typedef struct
{
    const char *start;
    const char *end;
    const char *type;
    bool disable_auto;
} file_server_data_t;

static void log_uri(httpd_req_t *req)
{
#if DO_LOG_URI
    ESP_LOGI(TAG, "URI: %s", req->uri);
#else
    (void)req;
#endif
}

static esp_err_t common_file_get_handler(httpd_req_t *req)
{
    log_uri(req);

    file_server_data_t *data = (file_server_data_t *)req->user_ctx;
    if (strcmp(req->uri, "/setup") == 0)
    {
        saved_cfg.is_checked = true;
    }
    if (data->disable_auto)
    {
        servo_auto_disable();
    }

    httpd_resp_set_type(req, data->type);
    return httpd_resp_send(req, data->start, data->end - data->start);
}

// setup
extern const char setup_start[] asm("_binary_setup_html_start");
extern const char setup_end[] asm("_binary_setup_html_end");
static const file_server_data_t setup_data = {
    setup_start, setup_end, "text/html; charset=UTF-8", true};
static const httpd_uri_t setup_uri = {
    .uri = "/setup",
    .method = HTTP_GET,
    .handler = common_file_get_handler,
    .user_ctx = (void *)&setup_data};

// setup2
extern const char setup2_start[] asm("_binary_setup2_html_start");
extern const char setup2_end[] asm("_binary_setup2_html_end");
static const file_server_data_t setup2_data = {
    setup2_start, setup2_end, "text/html; charset=UTF-8", true};
static const httpd_uri_t setup2_uri = {
    .uri = "/setup2",
    .method = HTTP_GET,
    .handler = common_file_get_handler,
    .user_ctx = (void *)&setup2_data};

// monitor
extern const char monitor_start[] asm("_binary_monitor_html_start");
extern const char monitor_end[] asm("_binary_monitor_html_end");
static const file_server_data_t monitor_data = {
    monitor_start, monitor_end, "text/html; charset=UTF-8", false};
static const httpd_uri_t monitor_uri = {
    .uri = "/monitor",
    .method = HTTP_GET,
    .handler = common_file_get_handler,
    .user_ctx = (void *)&monitor_data};

// connecttest.txt & captive portal checks
static esp_err_t root_get_handler(httpd_req_t *req);
extern const char connecttest_start[] asm("_binary_connecttest_txt_start");
extern const char connecttest_end[] asm("_binary_connecttest_txt_end");
static const file_server_data_t connecttest_data = {
    connecttest_start, connecttest_end, "text/html; charset=UTF-8", false};

static const httpd_uri_t connecttest_uri = {
    .uri = "/connecttest.txt",
    .method = HTTP_GET,
    .handler = common_file_get_handler,
    .user_ctx = (void *)&connecttest_data};

static const httpd_uri_t hotspot_detect_uri = {
    .uri = "/hotspot-detect.html",
    .method = HTTP_GET,
    .handler = root_get_handler,
    .user_ctx = (void *)&connecttest_data};

static const httpd_uri_t success_uri = {
    .uri = "/library/test/success.html",
    .method = HTTP_GET,
    .handler = common_file_get_handler,
    .user_ctx = (void *)&connecttest_data};

// favicon
extern const char favicon_start[] asm("_binary_favicon_ico_start");
extern const char favicon_end[] asm("_binary_favicon_ico_end");
static const file_server_data_t favicon_data = {
    favicon_start, favicon_end, "image/x-icon", false};
static const httpd_uri_t favicon_uri = {
    .uri = "/favicon.ico",
    .method = HTTP_ANY,
    .handler = common_file_get_handler,
    .user_ctx = (void *)&favicon_data};

static esp_err_t command_handler(httpd_req_t *req)
{
    log_uri(req);

    char query_buf[64];
    char val_str[32];

    last_user_control_ms = app_millis();
    if (httpd_req_get_url_query_str(req, query_buf, sizeof(query_buf)) != ESP_OK)
    {
        return ESP_FAIL;
    }
    if (httpd_query_key_value(query_buf, "button", val_str, sizeof(val_str)) != ESP_OK)
    {
        return ESP_FAIL;
    }

    control_msg_t msg = {
        .id = (cmd_id_t)atoi(val_str),
        .req = req,
    };
    web_api_put_command(&msg);

    httpd_resp_set_type(req, "text/csv");
    httpd_resp_send(req, web_api_get_edit_csv(), HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static const httpd_uri_t command_uri = {
    .uri = "/command",
    .method = HTTP_GET,
    .handler = command_handler};

static esp_err_t get_acc_handler(httpd_req_t *req)
{
    log_uri(req);

    char *csv = web_api_get_control_csv();
    httpd_resp_set_type(req, "text/csv; charset=UTF-8");
    httpd_resp_send(req, csv, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static const httpd_uri_t get_acc_uri = {
    .uri = "/get_acc",
    .method = HTTP_GET,
    .handler = get_acc_handler,
    .user_ctx = NULL};

static esp_err_t clear_buffer_handler(httpd_req_t *req)
{
    log_uri(req);

    char *res = web_api_clear_log_buffer();
    httpd_resp_set_type(req, "text/plain; charset=UTF-8");
    httpd_resp_send(req, res, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static const httpd_uri_t clear_buffer_uri = {
    .uri = "/clear_buffer",
    .method = HTTP_GET,
    .handler = clear_buffer_handler,
    .user_ctx = NULL};

static esp_err_t captive_redirect_handler(httpd_req_t *req)
{
    log_uri(req);

    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "/");
    return httpd_resp_send(req, NULL, 0);
}

static const httpd_uri_t generate_204_uri = {
    .uri = "/generate_204",
    .method = HTTP_ANY,
    .handler = captive_redirect_handler};

static const httpd_uri_t ncsi_uri = {
    .uri = "/ncsi.txt",
    .method = HTTP_ANY,
    .handler = captive_redirect_handler};

// [MASTER]: 1st client, [GUEST]: 2nd+
static struct in_addr master_ip = {.s_addr = 0};
extern const char root_start[] asm("_binary_root_html_start");
extern const char root_end[] asm("_binary_root_html_end");
extern const int32_t root_len asm("root_html_length");

static esp_err_t root_get_handler(httpd_req_t *req)
{
    log_uri(req);

    int fd = httpd_req_to_sockfd(req);
    if (fd < 0)
    {
        ESP_LOGE(TAG, "Invalid socket fd");
        return ESP_FAIL;
    }

    struct sockaddr_storage addr;
    socklen_t addr_len = sizeof(addr);
    memset(&addr, 0, sizeof(addr));

    char ip_str[INET6_ADDRSTRLEN] = "0.0.0.0";
    uint16_t port = 0;
    struct in_addr client_ip = {.s_addr = 0};

    if (getpeername(fd, (struct sockaddr *)&addr, &addr_len) != 0)
    {
        ESP_LOGE(TAG, "getpeername failed errno=%d", errno);
    }
    else if (addr.ss_family == AF_INET)
    {
        struct sockaddr_in *a = (struct sockaddr_in *)&addr;
        client_ip = a->sin_addr;
        inet_ntop(AF_INET, &a->sin_addr, ip_str, sizeof(ip_str));
        port = ntohs(a->sin_port);
    }
    else if (addr.ss_family == AF_INET6)
    {
        struct sockaddr_in6 *a6 = (struct sockaddr_in6 *)&addr;
        inet_ntop(AF_INET6, &a6->sin6_addr, ip_str, sizeof(ip_str));
        port = ntohs(a6->sin6_port);

        if (IN6_IS_ADDR_V4MAPPED(&a6->sin6_addr))
        {
            memcpy(&client_ip.s_addr, &a6->sin6_addr.s6_addr[12], sizeof(client_ip.s_addr));
            char ipv4_str[INET_ADDRSTRLEN];
            inet_ntop(AF_INET, &client_ip, ipv4_str, sizeof(ipv4_str));
            ESP_LOGI(TAG, "IPv4 extracted from IPv6: %s", ipv4_str);
        }
        else
        {
            client_ip.s_addr = 0;
        }
    }

    ESP_LOGI(TAG, "Request [FD:%d] [IP:%s] [Port:%d]", fd, ip_str, port);

    if (!saved_cfg.is_checked)
    {
        httpd_resp_set_status(req, "302 Found");
        httpd_resp_set_hdr(req, "Location", "/setup");
        return httpd_resp_send(req, NULL, 0);
    }

    if (client_ip.s_addr != 0 && master_ip.s_addr == 0)
    {
        master_ip = client_ip;
        char master_str[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &master_ip, master_str, sizeof(master_str));
        ESP_LOGI(TAG, "MASTER REGISTERED: %s", master_str);
    }

    httpd_resp_set_type(req, "text/html; charset=UTF-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate");

    if (client_ip.s_addr != 0 && client_ip.s_addr == master_ip.s_addr)
    {
        ESP_LOGI(TAG, "Serving MASTER page");
        return httpd_resp_send(req, root_start, root_len);
    }

    ESP_LOGI(TAG, "Serving GUEST page");
    return httpd_resp_send(req, monitor_start, monitor_end - monitor_start);
}

static const httpd_uri_t root_uri = {
    .uri = "/",
    .method = HTTP_GET,
    .handler = root_get_handler};

const httpd_uri_t *uri_handlers[] = {
    &root_uri,
    &ncsi_uri,
    &generate_204_uri,
    &get_acc_uri,
    &clear_buffer_uri,
    &command_uri,
    &ota_update,
    &ota_get,
    &setup_uri,
    &setup2_uri,
    &monitor_uri,
    &connecttest_uri,
    &hotspot_detect_uri,
    &success_uri,
    &favicon_uri,
};
const size_t uri_handlers_count = sizeof(uri_handlers) / sizeof(uri_handlers[0]);

esp_err_t web_handler_404(httpd_req_t *req, httpd_err_code_t err)
{
    (void)err;
    ESP_LOGI(TAG, "404 error");
    return root_get_handler(req);
}
