/*////////////////////////////////////////////////////////////////////////////////
    web_server.c    SoftAP Wi-Fi, captive portal DNS & HTTP server
////////////////////////////////////////////////////////////////////////////////*/
#include <stdio.h>
#include <string.h>
#include <esp_event.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_wifi.h>
#include <lwip/inet.h>
#include <nvs_flash.h>
#include <dns_server.h>

#include "app_config.h"
#include "servo.h"
#include "web_handler.h"
#include "web_server.h"

static const char *TAG = "web_srv";
static httpd_handle_t http_server = NULL;

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_base;

    if (event_id == WIFI_EVENT_AP_STACONNECTED)
    {
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "station " MACSTR " join, AID=%d",
                 MAC2STR(event->mac), event->aid);
    }
    else if (event_id == WIFI_EVENT_AP_STADISCONNECTED)
    {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "station " MACSTR " leave, AID=%d, reason=%d",
                 MAC2STR(event->mac), event->aid, event->reason);
    }
}

static void wifi_init_softap(void)
{
    uint8_t mac[6];
    char ssid[32];
    uint8_t channel;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL));

    esp_wifi_get_mac(WIFI_IF_AP, mac);
    snprintf(ssid, sizeof(ssid), "ROBOBIKE-%02X%02X%02X", mac[3], mac[4], mac[5]);

    size_t ssid_len = strlen(ssid);
    if (saved_cfg.wifi_ch > 0 && saved_cfg.wifi_ch <= WIFI_CH_MAX)
    {
        channel = (uint8_t)saved_cfg.wifi_ch;
    }
    else
    {
        channel = (uint8_t)(((((uint16_t)mac[4] << 8) | (uint16_t)mac[5]) % WIFI_CH_MAX) + 1);
    }

    wifi_config_t wifi_config = {
        .ap = {
            .password = "",
            .ssid_len = (uint8_t)ssid_len,
            .channel = channel,
            .max_connection = 2,
            .authmode = WIFI_AUTH_OPEN,
        },
    };
    memcpy(wifi_config.ap.ssid, ssid, ssid_len + 1);

    if (strlen(ESP_WIFI_PASS) == 0)
    {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Channel=%d", channel);
}

static void dhcp_set_captiveportal_url(void)
{
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    esp_netif_ip_info_t ip_info;
    esp_netif_get_ip_info(netif, &ip_info);

    char ip_addr[16];
    inet_ntoa_r(ip_info.ip.addr, ip_addr, sizeof(ip_addr));
    ESP_LOGI(TAG, "Set up softAP with IP: %s", ip_addr);

    // DHCP server retains this pointer for the lifetime of the interface.
    static char captiveportal_uri[32];
    snprintf(captiveportal_uri, sizeof(captiveportal_uri), "http://%s", ip_addr);

    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_stop(netif));
    ESP_ERROR_CHECK(esp_netif_dhcps_option(
        netif, ESP_NETIF_OP_SET, ESP_NETIF_CAPTIVEPORTAL_URI,
        captiveportal_uri, strlen(captiveportal_uri)));
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_netif_dhcps_start(netif));
}

void web_server_start(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(nvs_flash_init());

    esp_netif_create_default_wifi_ap();
    wifi_init_softap();
    dhcp_set_captiveportal_url();

    httpd_config_t http_conf = HTTPD_DEFAULT_CONFIG();
    http_conf.server_port = 80;
    http_conf.ctrl_port = 32769;
    http_conf.max_open_sockets = 4;
    http_conf.lru_purge_enable = true;
    http_conf.stack_size = 6144;
    http_conf.max_uri_handlers = 20;

    ESP_LOGI(TAG, "Starting HTTP server for general pages on port: 80");
    if (httpd_start(&http_server, &http_conf) == ESP_OK)
    {
        for (size_t i = 0; i < uri_handlers_count; i++)
        {
            httpd_register_uri_handler(http_server, uri_handlers[i]);
        }
        httpd_register_err_handler(http_server, HTTPD_404_NOT_FOUND, web_handler_404);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to start HTTP server");
    }

    dns_server_config_t dns_config = DNS_SERVER_CONFIG_SINGLE("*", "WIFI_AP_DEF");
    start_dns_server(&dns_config);

    wifi_config_t conf;
    ESP_ERROR_CHECK(esp_wifi_get_config(WIFI_IF_AP, &conf));

    printf("Password=%s\n", conf.ap.password);
    printf("Channel=%d\n", conf.ap.channel);
    printf("Max_Connections=%d\n", conf.ap.max_connection);
    printf("Auth_Mode=%d\n", conf.ap.authmode);
    printf("AP_SSID=%s\n", conf.ap.ssid);
}
