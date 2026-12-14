/*////////////////////////////////////////////////////////////////////////////////
    web_api.h   Command processing & telemetry ring buffer
////////////////////////////////////////////////////////////////////////////////*/
#pragma once

#include <esp_err.h>
#include <esp_http_server.h>
#include "app_config.h"

typedef struct
{
    cmd_id_t id;
    httpd_req_t *req;
} control_msg_t;

const char *cmd_id_to_str(cmd_id_t id);
char *web_api_get_edit_csv(void);
void web_api_log_control_data(void);
char *web_api_get_control_csv(void);
char *web_api_clear_log_buffer(void);
esp_err_t web_api_put_command(control_msg_t *msg);
