#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"
#include "esp_tls_errors.h"
#include "mqtt_client.h"

#include "master_control.h"
#include "mb_config.h"

static const char *TAG = "TB_MQTT";

#define TB_RPC_REQUEST_TOPIC_PREFIX  "v1/devices/me/rpc/request/"
#define TB_RPC_RESPONSE_TOPIC_PREFIX "v1/devices/me/rpc/response/"
#define TB_RPC_REQUEST_TOPIC         TB_RPC_REQUEST_TOPIC_PREFIX "+"
#define TB_RPC_TOPIC_PREFIX_LEN      (sizeof(TB_RPC_REQUEST_TOPIC_PREFIX) - 1)

static esp_mqtt_client_handle_t s_mqtt_client;
static bool s_mqtt_connected;

static bool tb_json_get_value(const cJSON *item, double *value)
{
    if (!item || !value) {
        return false;
    }

    if (cJSON_IsNumber(item)) {
        *value = item->valuedouble;
        return true;
    }
    if (cJSON_IsBool(item)) {
        *value = cJSON_IsTrue(item) ? 1.0 : 0.0;
        return true;
    }
    if (cJSON_IsString(item) && item->valuestring) {
        if (strcmp(item->valuestring, "true") == 0 ||
            strcmp(item->valuestring, "on") == 0 ||
            strcmp(item->valuestring, "ON") == 0) {
            *value = 1.0;
            return true;
        }
        if (strcmp(item->valuestring, "false") == 0 ||
            strcmp(item->valuestring, "off") == 0 ||
            strcmp(item->valuestring, "OFF") == 0) {
            *value = 0.0;
            return true;
        }

        char *end = NULL;
        double parsed = strtod(item->valuestring, &end);
        if (end && *end == '\0') {
            *value = parsed;
            return true;
        }
    }

    return false;
}

static const cJSON *tb_json_get_param_value(const cJSON *params)
{
    if (cJSON_IsObject(params)) {
        const cJSON *value = cJSON_GetObjectItemCaseSensitive(params, "value");
        if (value) {
            return value;
        }
        return cJSON_GetObjectItemCaseSensitive(params, "state");
    }
    return params;
}

static bool tb_json_get_int_field(const cJSON *object, const char *name, int *value)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(object, name);
    if (!cJSON_IsNumber(item) || !value) {
        return false;
    }

    *value = item->valueint;
    return true;
}

static uint16_t tb_rpc_adam_do_cid(int channel)
{
    switch (channel) {
        case 0: return CID_S4_ADAM_DO_CH0;
        case 1: return CID_S4_ADAM_DO_CH1;
        case 2: return CID_S4_ADAM_DO_CH2;
        default: return CID_COUNT;
    }
}

static uint16_t tb_rpc_moxa_do_cid(int channel)
{
    switch (channel) {
        case 0: return CID_S5_MOXA_DO_CH0;
        case 1: return CID_S5_MOXA_DO_CH1;
        default: return CID_COUNT;
    }
}

static esp_err_t tb_rpc_dispatch(const char *method,
                                 const cJSON *params,
                                 char *err_msg,
                                 size_t err_msg_size)
{
    double value = 0.0;
    const cJSON *value_item = tb_json_get_param_value(params);

    if (strcmp(method, "setValue") == 0) {
        if (!cJSON_IsObject(params)) {
            snprintf(err_msg, err_msg_size, "setValue params must be an object");
            return ESP_ERR_INVALID_ARG;
        }

        if (!tb_json_get_value(value_item, &value)) {
            snprintf(err_msg, err_msg_size, "setValue missing numeric/bool value");
            return ESP_ERR_INVALID_ARG;
        }

        const cJSON *key = cJSON_GetObjectItemCaseSensitive(params, "key");
        if (!key) {
            key = cJSON_GetObjectItemCaseSensitive(params, "param");
        }
        if (cJSON_IsString(key) && key->valuestring) {
            return master_control_write_key(key->valuestring,
                                            value,
                                            err_msg,
                                            err_msg_size);
        }

        int cid = -1;
        if (tb_json_get_int_field(params, "cid", &cid)) {
            return master_control_write_cid((uint16_t)cid,
                                            value,
                                            err_msg,
                                            err_msg_size);
        }

        snprintf(err_msg, err_msg_size, "setValue missing key or cid");
        return ESP_ERR_INVALID_ARG;
    }

    if (strcmp(method, "setVfdRun") == 0) {
        if (!tb_json_get_value(value_item, &value)) {
            snprintf(err_msg, err_msg_size, "setVfdRun missing bool value");
            return ESP_ERR_INVALID_ARG;
        }
        return master_control_write_cid(CID_S3_VFD_RUN_STOP, value, err_msg, err_msg_size);
    }

    if (strcmp(method, "setVfdFreq") == 0) {
        if (!tb_json_get_value(value_item, &value)) {
            snprintf(err_msg, err_msg_size, "setVfdFreq missing Hz value");
            return ESP_ERR_INVALID_ARG;
        }
        return master_control_write_cid(CID_S3_VFD_FREQ_SETPOINT, value, err_msg, err_msg_size);
    }

    if (strcmp(method, "setVfdDirection") == 0) {
        if (!tb_json_get_value(value_item, &value)) {
            snprintf(err_msg, err_msg_size, "setVfdDirection missing bool value");
            return ESP_ERR_INVALID_ARG;
        }
        return master_control_write_cid(CID_S3_VFD_FWD_REV, value, err_msg, err_msg_size);
    }

    if (strcmp(method, "resetVfdFault") == 0) {
        return master_control_write_cid(CID_S3_VFD_FAULT_RESET, 1.0, err_msg, err_msg_size);
    }

    if (strcmp(method, "setAdamDO") == 0 || strcmp(method, "setMoxaDO") == 0) {
        if (!cJSON_IsObject(params)) {
            snprintf(err_msg, err_msg_size, "%s params must be an object", method);
            return ESP_ERR_INVALID_ARG;
        }

        int channel = -1;
        if (!tb_json_get_int_field(params, "channel", &channel) ||
            !tb_json_get_value(value_item, &value)) {
            snprintf(err_msg, err_msg_size, "%s requires channel and value", method);
            return ESP_ERR_INVALID_ARG;
        }

        uint16_t cid = (strcmp(method, "setAdamDO") == 0)
            ? tb_rpc_adam_do_cid(channel)
            : tb_rpc_moxa_do_cid(channel);
        if (cid >= CID_COUNT) {
            snprintf(err_msg, err_msg_size, "%s invalid channel %d", method, channel);
            return ESP_ERR_INVALID_ARG;
        }
        return master_control_write_cid(cid, value, err_msg, err_msg_size);
    }

    snprintf(err_msg, err_msg_size, "unsupported method %s", method);
    return ESP_ERR_NOT_SUPPORTED;
}

static void tb_rpc_send_response(const char *request_id,
                                 const char *method,
                                 esp_err_t result,
                                 const char *err_msg)
{
    char topic[96];
    char payload[256];

    snprintf(topic, sizeof(topic), "%s%s", TB_RPC_RESPONSE_TOPIC_PREFIX, request_id);
    if (result == ESP_OK) {
        snprintf(payload, sizeof(payload),
                 "{\"success\":true,\"method\":\"%s\"}", method);
    } else {
        snprintf(payload, sizeof(payload),
                 "{\"success\":false,\"method\":\"%s\",\"error\":\"%s\",\"code\":%d}",
                 method, err_msg ? err_msg : esp_err_to_name(result), (int)result);
    }

    esp_mqtt_client_publish(s_mqtt_client, topic, payload, 0, 1, 0);
    ESP_LOGI(TAG, "RPC response %s: %s", topic, payload);
}

static void tb_rpc_handle_message(const esp_mqtt_event_handle_t event)
{
    char topic[96];
    char payload[384];
    char request_id[24];
    char err_msg[128] = { 0 };

    if (event->topic_len <= 0 || event->topic_len >= (int)sizeof(topic) ||
        event->data_len <= 0 || event->data_len >= (int)sizeof(payload)) {
        ESP_LOGW(TAG, "RPC message too large");
        return;
    }

    memcpy(topic, event->topic, event->topic_len);
    topic[event->topic_len] = '\0';

    if (strncmp(topic, TB_RPC_REQUEST_TOPIC_PREFIX, TB_RPC_TOPIC_PREFIX_LEN) != 0) {
        return;
    }

    const char *request_id_start = topic + TB_RPC_TOPIC_PREFIX_LEN;
    size_t request_id_len = strlen(request_id_start);
    if (request_id_len == 0 || request_id_len >= sizeof(request_id)) {
        ESP_LOGW(TAG, "Invalid RPC request id");
        return;
    }
    memcpy(request_id, request_id_start, request_id_len + 1);

    memcpy(payload, event->data, event->data_len);
    payload[event->data_len] = '\0';

    ESP_LOGI(TAG, "RPC request %s: %s", request_id, payload);

    cJSON *root = cJSON_Parse(payload);
    if (!root) {
        tb_rpc_send_response(request_id, "unknown", ESP_ERR_INVALID_ARG, "invalid JSON");
        return;
    }

    const cJSON *method = cJSON_GetObjectItemCaseSensitive(root, "method");
    const cJSON *params = cJSON_GetObjectItemCaseSensitive(root, "params");
    if (!cJSON_IsString(method) || !method->valuestring) {
        cJSON_Delete(root);
        tb_rpc_send_response(request_id, "unknown", ESP_ERR_INVALID_ARG, "missing method");
        return;
    }

    esp_err_t result = tb_rpc_dispatch(method->valuestring,
                                       params,
                                       err_msg,
                                       sizeof(err_msg));
    tb_rpc_send_response(request_id, method->valuestring, result, err_msg);
    cJSON_Delete(root);
}

static void thingsboard_mqtt_event_handler(void *handler_args,
                                           esp_event_base_t base,
                                           int32_t event_id,
                                           void *event_data)
{
    (void)handler_args;
    (void)base;

    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_mqtt_connected = true;
            ESP_LOGI(TAG, "Connected to ThingsBoard MQTT");
            esp_mqtt_client_subscribe(s_mqtt_client, TB_RPC_REQUEST_TOPIC, 1);
            ESP_LOGI(TAG, "Subscribed to RPC topic %s", TB_RPC_REQUEST_TOPIC);
            break;

        case MQTT_EVENT_DISCONNECTED:
            s_mqtt_connected = false;
            ESP_LOGW(TAG, "Disconnected from ThingsBoard MQTT");
            break;

        case MQTT_EVENT_ERROR:
            ESP_LOGE(TAG, "MQTT error");
            if (event && event->error_handle) {
                ESP_LOGE(TAG, "esp_tls_last_esp_err=0x%x, sock_errno=%d",
                         event->error_handle->esp_tls_last_esp_err,
                         event->error_handle->esp_transport_sock_errno);
                if (event->error_handle->esp_tls_last_esp_err ==
                    ESP_ERR_ESP_TLS_CANNOT_RESOLVE_HOSTNAME) {
                    ESP_LOGE(TAG, "DNS resolve failed for %s. Check Ethernet DNS/gateway.",
                             CONFIG_TB_MQTT_HOST);
                } else if (event->error_handle->esp_tls_last_esp_err ==
                           ESP_ERR_ESP_TLS_CONNECTION_TIMEOUT) {
                    ESP_LOGE(TAG, "TCP connect timeout to %s:%d. Check gateway/NAT/firewall.",
                             CONFIG_TB_MQTT_HOST, CONFIG_TB_MQTT_PORT);
                }
            }
            break;

        case MQTT_EVENT_DATA:
            tb_rpc_handle_message(event);
            break;

        default:
            break;
    }
}

esp_err_t thingsboard_mqtt_start(void)
{
    char broker_uri[96];
    snprintf(broker_uri, sizeof(broker_uri), "mqtt://%s:%d",
             CONFIG_TB_MQTT_HOST, CONFIG_TB_MQTT_PORT);
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = broker_uri,
        .credentials.username = CONFIG_TB_ACCESS_TOKEN,
    };

    s_mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    if (!s_mqtt_client) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(esp_mqtt_client_register_event(s_mqtt_client,
                                                   ESP_EVENT_ANY_ID,
                                                   thingsboard_mqtt_event_handler,
                                                   NULL));

    ESP_LOGI(TAG, "Connecting to %s", broker_uri);
    return esp_mqtt_client_start(s_mqtt_client);
}

esp_err_t thingsboard_mqtt_publish_telemetry(const char *json)
{
    if (!s_mqtt_client || !s_mqtt_connected) {
        return ESP_ERR_INVALID_STATE;
    }

    int msg_id = esp_mqtt_client_publish(s_mqtt_client,
                                         "v1/devices/me/telemetry",
                                         json,
                                         0,
                                         1,
                                         0);
    if (msg_id < 0) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Telemetry published: %s", json);
    return ESP_OK;
}
