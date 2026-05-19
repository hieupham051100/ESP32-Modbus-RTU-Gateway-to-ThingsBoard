set(PROJECT_NAME "modbus_master")

idf_component_register(SRCS "master.c" "mb_config.c" "network_eth.c" "thingsboard_mqtt.c"
                        INCLUDE_DIRS "."
                        REQUIRES mqtt json esp-tls esp_eth esp_netif esp_event espressif__ethernet_init)
