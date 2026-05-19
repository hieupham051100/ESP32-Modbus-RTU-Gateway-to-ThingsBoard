#include <assert.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "esp_eth.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "ethernet_init.h"
#include "lwip/ip4_addr.h"

#define NETWORK_ETH_CONNECTED_BIT BIT0

static const char *TAG = "NETWORK_ETH";

static EventGroupHandle_t s_eth_event_group;

static esp_err_t network_eth_set_dns_server(esp_netif_t *netif,
                                            uint32_t addr,
                                            esp_netif_dns_type_t type)
{
    if (addr && (addr != IPADDR_NONE)) {
        esp_netif_dns_info_t dns = { 0 };
        dns.ip.u_addr.ip4.addr = addr;
        dns.ip.type = ESP_IPADDR_TYPE_V4;
        ESP_ERROR_CHECK(esp_netif_set_dns_info(netif, type, &dns));
    }
    return ESP_OK;
}

static void network_eth_set_static_ip(esp_netif_t *netif)
{
    if (esp_netif_dhcpc_stop(netif) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to stop DHCP client");
        return;
    }

    esp_netif_ip_info_t ip = { 0 };
    ip.ip.addr = ipaddr_addr(CONFIG_GW_ETH_STATIC_IP_ADDR);
    ip.netmask.addr = ipaddr_addr(CONFIG_GW_ETH_STATIC_NETMASK_ADDR);
    ip.gw.addr = ipaddr_addr(CONFIG_GW_ETH_STATIC_GW_ADDR);

    if (esp_netif_set_ip_info(netif, &ip) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set static IP info");
        return;
    }

    ESP_LOGI(TAG, "Static IP configured: %s, netmask: %s, gw: %s",
             CONFIG_GW_ETH_STATIC_IP_ADDR,
             CONFIG_GW_ETH_STATIC_NETMASK_ADDR,
             CONFIG_GW_ETH_STATIC_GW_ADDR);

    ESP_ERROR_CHECK(network_eth_set_dns_server(netif,
                                               ipaddr_addr(CONFIG_GW_ETH_DNS_MAIN),
                                               ESP_NETIF_DNS_MAIN));
    ESP_ERROR_CHECK(network_eth_set_dns_server(netif,
                                               ipaddr_addr(CONFIG_GW_ETH_DNS_BACKUP),
                                               ESP_NETIF_DNS_BACKUP));
    
    esp_netif_dns_info_t dns_check;
    esp_netif_get_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns_check);
    ESP_LOGI(TAG, "DNS Main set to: " IPSTR, 
             IP2STR(&dns_check.ip.u_addr.ip4));
}

static void network_eth_event_handler(void *arg,
                                      esp_event_base_t event_base,
                                      int32_t event_id,
                                      void *event_data)
{
    if (event_base == ETH_EVENT && event_id == ETHERNET_EVENT_CONNECTED) {
        network_eth_set_static_ip((esp_netif_t *)arg);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Ethernet got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_eth_event_group, NETWORK_ETH_CONNECTED_BIT);
    }
}

esp_err_t network_eth_init_wait(void)
{
    s_eth_event_group = xEventGroupCreate();
    if (!s_eth_event_group) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(esp_netif_init());

    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    uint8_t eth_port_cnt = 0;
    esp_eth_handle_t *eth_handles = NULL;
    ESP_ERROR_CHECK(ethernet_init_all(&eth_handles, &eth_port_cnt));
    if (eth_port_cnt == 0 || eth_handles == NULL) {
        ESP_LOGE(TAG, "No Ethernet device detected");
        return ESP_FAIL;
    }
    if (eth_port_cnt > 1) {
        ESP_LOGW(TAG, "Multiple Ethernet devices detected, using the first one");
    }

    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&cfg);
    assert(eth_netif);

    ESP_ERROR_CHECK(esp_netif_attach(eth_netif, esp_eth_new_netif_glue(eth_handles[0])));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(ETH_EVENT,
                                                        ESP_EVENT_ANY_ID,
                                                        &network_eth_event_handler,
                                                        eth_netif,
                                                        NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                        IP_EVENT_ETH_GOT_IP,
                                                        &network_eth_event_handler,
                                                        eth_netif,
                                                        NULL));

    ESP_ERROR_CHECK(esp_eth_start(eth_handles[0]));

    EventBits_t bits = xEventGroupWaitBits(s_eth_event_group,
                                           NETWORK_ETH_CONNECTED_BIT,
                                           pdFALSE,
                                           pdFALSE,
                                           pdMS_TO_TICKS(CONFIG_GW_ETH_CONNECT_TIMEOUT_MS));
    if (!(bits & NETWORK_ETH_CONNECTED_BIT)) {
        ESP_LOGE(TAG, "Ethernet link not ready after %d ms",
                 CONFIG_GW_ETH_CONNECT_TIMEOUT_MS);
        return ESP_ERR_TIMEOUT;
    }

    return ESP_OK;
}
