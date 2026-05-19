#include <assert.h>
#include <inttypes.h>
#include <stdarg.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "mbcontroller.h"
#include "modbus_params.h"

#include "master_control.h"
#include "mb_config.h"
#include "network_eth.h"
#include "thingsboard_mqtt.h"

static const char *TAG = "MASTER";

#define MB_PORT_NUM                (CONFIG_MB_UART_PORT_NUM)
#define MB_DEV_SPEED               (CONFIG_MB_UART_BAUD_RATE)
#define UPDATE_CIDS_TIMEOUT_MS     500
#define UPDATE_CIDS_TIMEOUT_TICS   (UPDATE_CIDS_TIMEOUT_MS / portTICK_PERIOD_MS)
#define POLL_TIMEOUT_MS            1
#define POLL_TIMEOUT_TICS          (POLL_TIMEOUT_MS / portTICK_PERIOD_MS)
#define TELEMETRY_PUBLISH_MS       2000
#define TELEMETRY_PUBLISH_LOOPS    (TELEMETRY_PUBLISH_MS / UPDATE_CIDS_TIMEOUT_MS)
#define MASTER_MAX_CIDS            num_device_parameters
#define MASTER_PARAM_CACHE_SIZE    8

typedef struct {
    bool triggered;
    uint16_t cid;
    uint8_t slave_addr;
    const char *param_key;
    const char *param_units;
    float value;
    float min;
    float max;
} master_alarm_info_t;

static bool s_param_cache_valid[CID_COUNT];
static uint8_t s_param_cache[CID_COUNT][MASTER_PARAM_CACHE_SIZE];
static bool s_alarm_state[CID_COUNT];
static uint32_t s_telemetry_loop_count;
static bool s_telemetry_value_valid[CID_COUNT];
static float s_telemetry_value[CID_COUNT];
static SemaphoreHandle_t s_modbus_mutex;

static void master_set_error(char *err_msg, size_t err_msg_size,
                             const char *fmt, ...)
{
    if (!err_msg || err_msg_size == 0) {
        return;
    }

    va_list args;
    va_start(args, fmt);
    vsnprintf(err_msg, err_msg_size, fmt, args);
    va_end(args);
}

static void master_modbus_lock(void)
{
    if (s_modbus_mutex) {
        xSemaphoreTake(s_modbus_mutex, portMAX_DELAY);
    }
}

static void master_modbus_unlock(void)
{
    if (s_modbus_mutex) {
        xSemaphoreGive(s_modbus_mutex);
    }
}

static void *master_get_param_data(const mb_parameter_descriptor_t *desc)
{
    assert(desc && desc->param_offset != 0);

    switch (desc->mb_param_type) {
        case MB_PARAM_HOLDING:
            return (void *)&holding_reg_params + desc->param_offset - 1;
        case MB_PARAM_INPUT:
            return (void *)&input_reg_params + desc->param_offset - 1;
        case MB_PARAM_COIL:
            return (void *)&coil_reg_params + desc->param_offset - 1;
        case MB_PARAM_DISCRETE:
            return (void *)&discrete_reg_params + desc->param_offset - 1;
        default:
            ESP_LOGE(TAG, "CID%u: unknown param type", (unsigned)desc->cid);
            return NULL;
    }
}

static esp_err_t master_read_parameter(const mb_parameter_descriptor_t *desc,
                                       void *data_ptr, uint8_t *type)
{
    esp_err_t err = mbc_master_get_parameter(desc->cid,
                                             (char *)desc->param_key,
                                             (uint8_t *)data_ptr, type);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Slave#%u CID%u (%s) read FAIL 0x%x (%s)",
                 desc->mb_slave_addr, desc->cid, desc->param_key,
                 (int)err, esp_err_to_name(err));
    }
    return err;
}

static const mb_parameter_descriptor_t *master_find_descriptor_by_key(const char *key)
{
    if (!key) {
        return NULL;
    }

    for (uint16_t cid = 0; cid < MASTER_MAX_CIDS; cid++) {
        const mb_parameter_descriptor_t *desc = NULL;
        esp_err_t err = mbc_master_get_cid_info(cid, &desc);
        if (err == ESP_ERR_NOT_FOUND) {
            break;
        }
        if (err == ESP_OK && desc && strcmp(desc->param_key, key) == 0) {
            return desc;
        }
    }

    return NULL;
}

static int32_t master_to_raw_value(uint16_t cid, double value)
{
    switch (cid) {
        case CID_S1_ALARM_TEMP_HI:
        case CID_S1_ALARM_TEMP_LO:
            return (int32_t)(value * 10.0);

        case CID_S3_VFD_FREQ_SETPOINT:
        case CID_S3_VFD_MAX_FREQ:
            return (int32_t)(value * 100.0);

        case CID_S3_VFD_ACCEL_TIME:
        case CID_S3_VFD_DECEL_TIME:
            return (int32_t)(value * 10.0);

        default:
            return (int32_t)value;
    }
}

esp_err_t master_control_write_cid(uint16_t cid,
                                   double value,
                                   char *err_msg,
                                   size_t err_msg_size)
{
    const mb_parameter_descriptor_t *desc = NULL;
    esp_err_t err = mbc_master_get_cid_info(cid, &desc);
    if (err != ESP_OK || !desc) {
        master_set_error(err_msg, err_msg_size, "CID%u not found", cid);
        return (err == ESP_OK) ? ESP_ERR_NOT_FOUND : err;
    }

    if (!(desc->access & PAR_PERMS_WRITE)) {
        master_set_error(err_msg, err_msg_size, "%s is read-only", desc->param_key);
        return ESP_ERR_NOT_ALLOWED;
    }

    uint8_t type = desc->param_type;
    esp_err_t write_err = ESP_ERR_NOT_SUPPORTED;

    master_modbus_lock();
    if (desc->param_type == PARAM_TYPE_U8) {
        uint8_t raw = value != 0.0 ? 1 : 0;
        write_err = mbc_master_set_parameter(desc->cid,
                                             (char *)desc->param_key,
                                             &raw,
                                             &type);
    } else if (desc->param_type == PARAM_TYPE_U16) {
        int32_t raw_i32 = master_to_raw_value(desc->cid, value);
        if (raw_i32 < desc->param_opts.min || raw_i32 > desc->param_opts.max) {
            master_modbus_unlock();
            master_set_error(err_msg, err_msg_size,
                             "%s raw value %" PRIi32 " out of range [%d, %d]",
                             desc->param_key, raw_i32,
                             desc->param_opts.min, desc->param_opts.max);
            return ESP_ERR_INVALID_ARG;
        }
        uint16_t raw = (uint16_t)raw_i32;
        write_err = mbc_master_set_parameter(desc->cid,
                                             (char *)desc->param_key,
                                             (uint8_t *)&raw,
                                             &type);
    } else if (desc->param_type == PARAM_TYPE_FLOAT) {
        float raw = (float)value;
        write_err = mbc_master_set_parameter(desc->cid,
                                             (char *)desc->param_key,
                                             (uint8_t *)&raw,
                                             &type);
    }
    master_modbus_unlock();

    if (write_err != ESP_OK) {
        master_set_error(err_msg, err_msg_size, "%s write failed: %s",
                         desc->param_key, esp_err_to_name(write_err));
        return write_err;
    }

    ESP_LOGI(TAG, "RPC write OK: CID%u %s = %.3f",
             desc->cid, desc->param_key, value);
    return ESP_OK;
}

esp_err_t master_control_write_key(const char *key,
                                   double value,
                                   char *err_msg,
                                   size_t err_msg_size)
{
    const mb_parameter_descriptor_t *desc = master_find_descriptor_by_key(key);
    if (!desc) {
        master_set_error(err_msg, err_msg_size, "%s not found", key ? key : "key");
        return ESP_ERR_NOT_FOUND;
    }

    return master_control_write_cid(desc->cid, value, err_msg, err_msg_size);
}

static bool master_should_log_parameter(const mb_parameter_descriptor_t *desc,
                                        const void *ptr)
{
    if (desc->cid >= CID_COUNT) return true;

    size_t size = desc->param_size;
    if (size > MASTER_PARAM_CACHE_SIZE) size = MASTER_PARAM_CACHE_SIZE;

    bool changed = !s_param_cache_valid[desc->cid] ||
                   memcmp(s_param_cache[desc->cid], ptr, size) != 0;
    if (changed) {
        memcpy(s_param_cache[desc->cid], ptr, size);
        s_param_cache_valid[desc->cid] = true;
    }
    return changed;
}

static bool master_alarm_state_changed(uint16_t cid, bool triggered)
{
    if (cid >= CID_COUNT) return true;

    bool changed = (s_alarm_state[cid] != triggered);
    s_alarm_state[cid] = triggered;
    return changed;
}

static float master_scale_u16_value(uint16_t cid, int32_t raw)
{
    switch (cid) {
        case CID_S1_TEMP:
        case CID_S1_HUMID:
        case CID_S1_ALARM_TEMP_HI:
        case CID_S1_ALARM_TEMP_LO:
            return (float)raw / 10.0f;

        case CID_S3_VFD_OUTPUT_FREQ:
        case CID_S3_VFD_FREQ_SETPOINT:
        case CID_S3_VFD_MAX_FREQ:
            return (float)raw / 100.0f;

        case CID_S3_VFD_OUTPUT_CURR:
        case CID_S3_VFD_OUTPUT_TORQUE:
        case CID_S3_VFD_ACCEL_TIME:
        case CID_S3_VFD_DECEL_TIME:
            return (float)raw / 10.0f;

        case CID_S5_MOXA_AI_CH0:
        case CID_S5_MOXA_AI_CH1:
        case CID_S5_MOXA_AI_CH2:
        case CID_S5_MOXA_AI_CH3:
            return 4.0f + ((float)raw * 16.0f / 65535.0f);

        default:
            return (float)raw;
    }
}

static int32_t master_get_u16_raw(const mb_parameter_descriptor_t *desc,
                                  const void *ptr)
{
    uint16_t raw_u16 = *(uint16_t *)ptr;
    return (desc->param_opts.min < 0) ? (int16_t)raw_u16 : raw_u16;
}

static float master_get_alarm_value(const mb_parameter_descriptor_t *desc,
                                    const void *ptr)
{
    if (desc->param_type == PARAM_TYPE_FLOAT) {
        return *(float *)ptr;
    }
    if (desc->param_type == PARAM_TYPE_U16) {
        return master_scale_u16_value(desc->cid, master_get_u16_raw(desc, ptr));
    }
    return (float)(*(uint8_t *)ptr);
}

static float master_get_alarm_min(const mb_parameter_descriptor_t *desc)
{
    return (desc->param_type == PARAM_TYPE_U16)
        ? master_scale_u16_value(desc->cid, desc->param_opts.min)
        : (float)desc->param_opts.min;
}

static float master_get_alarm_max(const mb_parameter_descriptor_t *desc)
{
    return (desc->param_type == PARAM_TYPE_U16)
        ? master_scale_u16_value(desc->cid, desc->param_opts.max)
        : (float)desc->param_opts.max;
}

static void master_update_telemetry_cache(const mb_parameter_descriptor_t *desc,
                                          const void *ptr)
{
    if (desc->cid >= CID_COUNT) return;

    s_telemetry_value[desc->cid] = master_get_alarm_value(desc, ptr);
    s_telemetry_value_valid[desc->cid] = true;
}

static bool master_check_float(const mb_parameter_descriptor_t *desc,
                               const void *ptr, bool log_value)
{
    float val = *(float *)ptr;

    if (log_value) {
        ESP_LOGI(TAG, "Slave#%u CID%u %-26s = %8.3f %-6s",
                 desc->mb_slave_addr, desc->cid,
                 desc->param_key, val, desc->param_units);
    }

    return (val > (float)desc->param_opts.max ||
            val < (float)desc->param_opts.min);
}

static bool master_check_u16(const mb_parameter_descriptor_t *desc,
                             const void *ptr, bool log_value)
{
    int32_t raw = master_get_u16_raw(desc, ptr);
    float val = master_scale_u16_value(desc->cid, raw);

    if (log_value) {
        ESP_LOGI(TAG, "Slave#%u CID%u %-26s = %8.3f %-6s (raw=%" PRIi32 ")",
                 desc->mb_slave_addr, desc->cid,
                 desc->param_key, val, desc->param_units, raw);
    }

    return (raw > desc->param_opts.max || raw < desc->param_opts.min);
}

static bool master_check_bit(const mb_parameter_descriptor_t *desc,
                             const void *ptr, bool log_value)
{
    uint8_t state = *(uint8_t *)ptr;

    if (log_value) {
        ESP_LOGI(TAG, "Slave#%u CID%u %-26s = %s (0x%02X)",
                 desc->mb_slave_addr, desc->cid, desc->param_key,
                 state ? "ON" : "OFF", state);
    }

    return false;
}

static void master_update_alarm(const mb_parameter_descriptor_t *desc,
                                const void *ptr,
                                bool triggered,
                                bool log_value,
                                master_alarm_info_t *alarm)
{
    bool alarm_changed = master_alarm_state_changed(desc->cid, triggered);

    if (triggered) {
        if (alarm) {
            alarm->triggered = true;
            alarm->cid = desc->cid;
            alarm->slave_addr = desc->mb_slave_addr;
            alarm->param_key = desc->param_key;
            alarm->param_units = desc->param_units;
            alarm->value = master_get_alarm_value(desc, ptr);
            alarm->min = master_get_alarm_min(desc);
            alarm->max = master_get_alarm_max(desc);
        }

        if (log_value || alarm_changed) {
            ESP_LOGW(TAG, "Alarm: slave#%u CID%u %s is **%.3f %s** out of range [%.3f, %.3f]",
                     desc->mb_slave_addr, desc->cid, desc->param_key,
                     master_get_alarm_value(desc, ptr), desc->param_units,
                     master_get_alarm_min(desc), master_get_alarm_max(desc));
        }
    } else if (alarm_changed) {
        ESP_LOGI(TAG, "Alarm cleared: slave#%u CID%u %s",
                 desc->mb_slave_addr, desc->cid, desc->param_key);
    }
}

static esp_err_t master_poll_one(uint16_t cid, master_alarm_info_t *alarm)
{
    const mb_parameter_descriptor_t *desc = NULL;
    esp_err_t err = mbc_master_get_cid_info(cid, &desc);
    if (err != ESP_OK) return err;

    void *ptr = master_get_param_data(desc);
    assert(ptr);

    uint8_t type = 0;
    master_modbus_lock();
    err = master_read_parameter(desc, ptr, &type);
    master_modbus_unlock();
    if (err != ESP_OK) {
        return err;
    }

    bool log_value = master_should_log_parameter(desc, ptr);
    bool triggered = false;

    if (desc->param_type == PARAM_TYPE_FLOAT) {
        triggered = master_check_float(desc, ptr, log_value);
    } else if (desc->param_type == PARAM_TYPE_U16) {
        triggered = master_check_u16(desc, ptr, log_value);
    } else {
        triggered = master_check_bit(desc, ptr, log_value);
    }

    master_update_telemetry_cache(desc, ptr);
    master_update_alarm(desc, ptr, triggered, log_value, alarm);
    vTaskDelay(POLL_TIMEOUT_TICS);
    return ESP_OK;
}

static void master_poll_all(master_alarm_info_t *alarm)
{
    for (uint16_t cid = 0; cid < MASTER_MAX_CIDS; cid++) {
        esp_err_t err = master_poll_one(cid, alarm);
        if (err == ESP_ERR_NOT_FOUND) break;
    }
}

static size_t master_json_append(char *json, size_t json_size, size_t len,
                                 const char *fmt, ...)
{
    if (len >= json_size) {
        return len;
    }

    va_list args;
    va_start(args, fmt);
    int written = vsnprintf(json + len, json_size - len, fmt, args);
    va_end(args);

    if (written < 0) {
        return len;
    }

    size_t next = len + (size_t)written;
    return (next >= json_size) ? (json_size - 1) : next;
}

static void master_publish_slave_telemetry(uint8_t slave_addr)
{
    char json[768];
    size_t len = 0;
    bool has_field = false;

    len = master_json_append(json, sizeof(json), len, "{");

    if (slave_addr == MB_DEVICE_ADDR1 &&
        s_telemetry_value_valid[CID_S1_TEMP] &&
        s_telemetry_value_valid[CID_S1_HUMID]) {
        len = master_json_append(json, sizeof(json), len,
                                 "\"Temperature\":%.3f,\"Humidity\":%.3f",
                                 s_telemetry_value[CID_S1_TEMP],
                                 s_telemetry_value[CID_S1_HUMID]);
        has_field = true;
    }

    for (uint16_t cid = 0; cid < MASTER_MAX_CIDS; cid++) {
        const mb_parameter_descriptor_t *desc = NULL;
        esp_err_t err = mbc_master_get_cid_info(cid, &desc);
        if (err == ESP_ERR_NOT_FOUND) break;
        if (err != ESP_OK || !desc || desc->mb_slave_addr != slave_addr) {
            continue;
        }
        if (desc->cid >= CID_COUNT || !s_telemetry_value_valid[desc->cid]) {
            continue;
        }

        len = master_json_append(json, sizeof(json), len,
                                 "%s\"%s\":%.3f",
                                 has_field ? "," : "",
                                 desc->param_key,
                                 s_telemetry_value[desc->cid]);
        has_field = true;
    }

    len = master_json_append(json, sizeof(json), len, "}");

    if (!has_field) {
        return;
    }

    esp_err_t err = thingsboard_mqtt_publish_telemetry(json);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "Slave#%u telemetry publish failed: %s",
                 slave_addr, esp_err_to_name(err));
    }
}

static void master_publish_telemetry(void)
{
    s_telemetry_loop_count++;
    if (s_telemetry_loop_count < TELEMETRY_PUBLISH_LOOPS) {
        return;
    }
    s_telemetry_loop_count = 0;

    master_publish_slave_telemetry(MB_DEVICE_ADDR1);
    master_publish_slave_telemetry(MB_DEVICE_ADDR2);
    master_publish_slave_telemetry(MB_DEVICE_ADDR3);
    master_publish_slave_telemetry(MB_DEVICE_ADDR4);
    master_publish_slave_telemetry(MB_DEVICE_ADDR5);
}

static void master_operation_func(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Start continuous polling - %u CIDs across %d slaves",
             num_device_parameters, 5);

    while (true) {
        master_alarm_info_t alarm = { 0 };
        master_poll_all(&alarm);
        master_publish_telemetry();
        vTaskDelay(UPDATE_CIDS_TIMEOUT_TICS);
    }
}

static esp_err_t master_init(void)
{
    s_modbus_mutex = xSemaphoreCreateMutex();
    MB_RETURN_ON_FALSE((s_modbus_mutex != NULL), ESP_ERR_NO_MEM, TAG, "mutex create fail");

    mb_communication_info_t comm = {
        .port = MB_PORT_NUM,
#if CONFIG_MB_COMM_MODE_ASCII
        .mode = MB_MODE_ASCII,
#else
        .mode = MB_MODE_RTU,
#endif
        .baudrate = MB_DEV_SPEED,
        .parity = MB_PARITY_NONE,
    };

    void *handler = NULL;
    esp_err_t err = mbc_master_init(MB_PORT_SERIAL_MASTER, &handler);
    MB_RETURN_ON_FALSE((handler && err == ESP_OK), ESP_ERR_INVALID_STATE, TAG, "init fail");

    err = mbc_master_setup((void *)&comm);
    MB_RETURN_ON_FALSE((err == ESP_OK), ESP_ERR_INVALID_STATE, TAG, "setup fail");

    err = uart_set_pin(MB_PORT_NUM, CONFIG_MB_UART_TXD, CONFIG_MB_UART_RXD,
                       CONFIG_MB_UART_RTS, UART_PIN_NO_CHANGE);
    MB_RETURN_ON_FALSE((err == ESP_OK), ESP_ERR_INVALID_STATE, TAG, "uart_set_pin fail");

    err = mbc_master_start();
    MB_RETURN_ON_FALSE((err == ESP_OK), ESP_ERR_INVALID_STATE, TAG, "start fail");

    err = uart_set_mode(MB_PORT_NUM, UART_MODE_RS485_HALF_DUPLEX);
    MB_RETURN_ON_FALSE((err == ESP_OK), ESP_ERR_INVALID_STATE, TAG, "set_mode fail");
    vTaskDelay(5);

    err = mbc_master_set_descriptor(device_parameters, num_device_parameters);
    MB_RETURN_ON_FALSE((err == ESP_OK), ESP_ERR_INVALID_STATE, TAG, "set_descriptor fail");

    ESP_LOGI(TAG, "Master init OK - %u params", num_device_parameters);
    return ESP_OK;
}

void app_main(void)
{
    ESP_ERROR_CHECK(network_eth_init_wait());
    ESP_ERROR_CHECK(master_init());
    ESP_ERROR_CHECK(thingsboard_mqtt_start());
    vTaskDelay(10);
    master_operation_func(NULL);
}
