#pragma once
#include <cstdint>
#include <cstddef>
#include "esp_err.h"
#include "esp_eth_driver.h"
struct esp_netif_ip_info_t { struct { uint32_t addr; } ip; };
struct esp_ip6_addr_t { uint8_t addr[16]; };
esp_err_t esp_netif_get_ip_info(esp_netif_t *, esp_netif_ip_info_t *);
int esp_netif_get_all_ip6(esp_netif_t *, esp_ip6_addr_t *);
esp_err_t esp_netif_receive(esp_netif_t *, void *, size_t, void *);
