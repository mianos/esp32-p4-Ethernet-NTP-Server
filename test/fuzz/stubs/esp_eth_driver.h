#pragma once
#include <cstdint>
#include <cstddef>
#include "esp_err.h"
typedef void *esp_eth_handle_t;
struct esp_eth_mac_s;
typedef struct esp_eth_mac_s esp_eth_mac_t;
struct esp_netif_obj;
typedef struct esp_netif_obj esp_netif_t;
typedef struct { uint32_t seconds; uint32_t nanoseconds; } eth_mac_time_t;
enum esp_eth_io_cmd_t {
    ETH_CMD_G_MAC_ADDR = 1,
    ETH_MAC_ESP_CMD_CLEAR_TDES0_CFG_BITS = 2,
    ETH_MAC_ESP_CMD_SET_TDES0_CFG_BITS = 3,
};
constexpr int EMAC_PTP_CLK_SRC_XTAL = 0;
constexpr int ETH_PTP_DIGITAL_ROLLOVER = 0;
struct eth_mac_ptp_config_t {
    int clk_src;
    float clk_src_period_ns;
    float required_accuracy_ns;
    int roll_type;
};
esp_err_t esp_eth_ioctl(esp_eth_handle_t, esp_eth_io_cmd_t, void *);
esp_err_t esp_eth_update_input_path_info(esp_eth_handle_t, esp_err_t (*)(esp_eth_handle_t, uint8_t *, uint32_t, void *, void *), void *);
esp_err_t esp_eth_transmit_ctrl_vargs(esp_eth_handle_t, void *, int, ...);
esp_err_t esp_eth_mac_ptp_enable(esp_eth_mac_t *, eth_mac_ptp_config_t *);
esp_err_t esp_eth_mac_ptp_disable(esp_eth_mac_t *);
esp_err_t esp_eth_mac_enable_ts4all(esp_eth_mac_t *, bool);
esp_err_t esp_eth_mac_set_ptp_time(esp_eth_mac_t *, eth_mac_time_t *);
esp_err_t esp_eth_mac_adj_ptp_time(esp_eth_mac_t *, int32_t);
