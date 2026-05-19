#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

esp_err_t master_control_write_cid(uint16_t cid,
                                   double value,
                                   char *err_msg,
                                   size_t err_msg_size);

esp_err_t master_control_write_key(const char *key,
                                   double value,
                                   char *err_msg,
                                   size_t err_msg_size);

