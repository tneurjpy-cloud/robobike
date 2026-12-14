/*////////////////////////////////////////////////////////////////////////////////
    web_handler.h   HTTP URI handlers & captive portal routing
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <stddef.h>
#include <esp_http_server.h>

extern const httpd_uri_t *uri_handlers[];
extern const size_t uri_handlers_count;

esp_err_t web_handler_404(httpd_req_t *req, httpd_err_code_t err);
