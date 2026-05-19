#pragma once

#include "esp_err.h"

esp_err_t thingsboard_mqtt_start(void);
esp_err_t thingsboard_mqtt_publish_telemetry(const char *json);
