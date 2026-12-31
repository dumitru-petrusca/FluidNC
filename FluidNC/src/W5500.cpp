// Copyright (c) 2025 -	Dumitru Petrusca
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "Config.h"
#include "W5500.h"
#include "Machine/MachineConfig.h"
#include "Channel.h"
#include "Report.h"
#include "Driver/sdspi.h"
#include <ETH.h>
#include <Network.h>
#include <WiFi.h>
#include "driver/spi_master.h"
#include "esp_event.h"
#include "esp_mac.h"
#include "lwip/sockets.h"
#include <unistd.h>
#include <cstdio>
#include <cstring>

void W5500::afterParse() {}

void W5500::init() {
    std::string msg;
    if (!_cs.defined()) {
        msg = "The CS pin is required for W5500";
    } else if (!_interrupt.defined()) {
        msg = "The interrupt pin is required for W5500";
    } else if (_ip.empty()) {
        msg = "The IP address is required for W5500";
    } else if (_gateway.empty()) {
        msg = "The geteway is required for W5500";
    } else if (_netmask.empty()) {
        msg = "The netmask is required for W5500";
    } else if (!config->_vspi->defined()) {
        msg = "VSPI is required for W5500";
    }
    if (!msg.empty()) {
        log_error(msg);
    }
    _err = msg.empty() ? ESP_OK :  ESP_ERR_INVALID_ARG;
    if (_err != ESP_OK) {
        return;
    }
    
    log_info("W5500 cs:" << _cs.name() << " interrupt:" << _interrupt.name() << 
                  " ip:" << _ip << " gateway:" << _gateway << " netmask:" << _netmask <<
                  (_wolMac.empty() ? "" : " wol_mac:") << _wolMac);
    _cs.setAttr(Pin::Attr::Output);
    _interrupt.setAttr(Pin::Attr::Input);
     
    _err = setupW5500();
    if (_err != ESP_OK) {
        log_error("W5500 initializatin error: " << _err);
    }
}

esp_err_t W5500::setupW5500() {
    // TCP/IP stack and default event loop, without starting WiFi (WiFi.begin() would turn STA on)
    if (!Network.begin()) {
        return ESP_FAIL;
    }

    // Initialize TCP/IP network interface
    RETURN_IF_ERROR(esp_netif_init());
    esp_netif_config_t cfg       = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t*       eth_netif = esp_netif_new(&cfg);

    esp_eth_mac_t* eth_mac = NULL;
    esp_eth_phy_t* eth_phy = NULL;

    gpio_install_isr_service(0);  // Should this be in gpio?

    spi_device_interface_config_t devcfg = {
        .command_bits = 16, // Address phase in W5500 SPI frame
        .address_bits = 8,  // Control phase in W5500 SPI frame
        .mode = 0,
        .clock_speed_hz = 12 * 1000 * 1000,
        .spics_io_num = _cs.getNative(Pin::Capabilities::Output | Pin::Capabilities::Native), // SCS
        .queue_size = 20};
    // Since IDF 5 the W5500 driver adds the SPI device to the bus itself
    eth_w5500_config_t w5500_config = ETH_W5500_DEFAULT_CONFIG(VSPI_HOST, &devcfg);
    w5500_config.int_gpio_num       = _interrupt.getNative(Pin::Capabilities::Input | Pin::Capabilities::Native);  // INT
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_mac = esp_eth_mac_new_w5500(&w5500_config, &mac_config);
    if (eth_mac == NULL) {
        log_e("esp_eth_mac_new_w5500 failed");
        return ESP_FAIL;
    }

    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.reset_gpio_num   = -1;  // TODO make this configurable
    eth_phy = esp_eth_phy_new_w5500(&phy_config);
    if (eth_phy == NULL) {
        log_e("esp_eth_phy_new_w5500 failed");
        return ESP_FAIL;
    }

    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(eth_mac, eth_phy);
    esp_eth_handle_t eth_handle = NULL;
    RETURN_IF_ERROR(esp_eth_driver_install(&eth_config, &eth_handle));

    // Unique per board: the Ethernet MAC derived from the chip's factory (eFuse) base MAC
    uint8_t macArr[6];
    RETURN_IF_ERROR(esp_read_mac(macArr, ESP_MAC_ETH));
    RETURN_IF_ERROR(esp_eth_ioctl(eth_handle, ETH_CMD_S_MAC_ADDR, macArr));

    // Attach Ethernet driver to TCP/IP stack 
    RETURN_IF_ERROR(esp_netif_attach(eth_netif, esp_eth_new_netif_glue(eth_handle)));

    esp_netif_ip_info_t ip_info;
    ip_info.ip.addr      = esp_ip4addr_aton(_ip.c_str());
    ip_info.gw.addr      = esp_ip4addr_aton(_gateway.c_str());
    ip_info.netmask.addr = esp_ip4addr_aton(_netmask.c_str());
    RETURN_IF_ERROR(esp_netif_dhcpc_stop(eth_netif));  // Stop DHCP client
    RETURN_IF_ERROR(esp_netif_set_ip_info(eth_netif, &ip_info));

    if (!_wolMac.empty()) {
        // Wake the PC once the link first comes up after boot (FluidNC powers up with the machine)
        RETURN_IF_ERROR(esp_event_handler_register(ETH_EVENT, ETHERNET_EVENT_CONNECTED, &W5500::onEthConnected, this));
    }

    // Start Ethernet driver state machine 
    RETURN_IF_ERROR(esp_eth_start(eth_handle));

    return ESP_OK;
}

void W5500::onEthConnected(void* arg, const char* base, int32_t id, void* data) {
    auto self = static_cast<W5500*>(arg);
    if (self->_wolBootSent) {
        return;
    }
    self->_wolBootSent = true;
    xTaskCreate(&W5500::wolBootTask, "wol", 3072, self, 1, nullptr);
}

void W5500::wolBootTask(void* arg) {
    auto self = static_cast<W5500*>(arg);
    // the netif comes up with the link; give it and the PC's NIC a moment, then repeat in case one is missed
    vTaskDelay(pdMS_TO_TICKS(1500));
    for (int i = 0; i < 3; i++) {
        self->sendWakeOnLan();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    vTaskDelete(nullptr);
}

bool W5500::parseWolMac(uint8_t mac[6]) {
    unsigned int b[6];
    char         sep[5];
    if (sscanf(_wolMac.c_str(), "%2x%c%2x%c%2x%c%2x%c%2x%c%2x", &b[0], &sep[0], &b[1], &sep[1], &b[2], &sep[2], &b[3], &sep[3], &b[4],
               &sep[4], &b[5]) != 11) {
        return false;
    }
    for (int i = 0; i < 5; i++) {
        if (sep[i] != ':' && sep[i] != '-') {
            return false;
        }
    }
    for (int i = 0; i < 6; i++) {
        mac[i] = uint8_t(b[i]);
    }
    return true;
}

Error W5500::sendWakeOnLan() {
    uint8_t mac[6];
    if (_wolMac.empty() || !parseWolMac(mac)) {
        log_error("W5500 wol_mac must be set as AA:BB:CC:DD:EE:FF");
        return Error::InvalidValue;
    }
    if (!started()) {
        log_error("W5500 is not running");
        return Error::AnotherInterfaceBusy;
    }
    // magic packet: 6 x 0xFF, then the MAC 16 times
    uint8_t packet[102];
    memset(packet, 0xFF, 6);
    for (int i = 0; i < 16; i++) {
        memcpy(packet + 6 + i * 6, mac, 6);
    }

    // subnet broadcast (e.g. 192.168.2.255) so it leaves through the Ethernet interface without ARP
    uint32_t    ip       = esp_ip4addr_aton(_ip.c_str());
    uint32_t    netmask  = esp_ip4addr_aton(_netmask.c_str());
    sockaddr_in to       = {};
    to.sin_family        = AF_INET;
    to.sin_port          = htons(9);
    to.sin_addr.s_addr   = (ip & netmask) | ~netmask;

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        log_error("Wake-on-LAN: no socket");
        return Error::MessageFailed;
    }
    int yes = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes));
    int sent = sendto(sock, packet, sizeof(packet), 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
    int err  = errno;
    close(sock);
    if (sent != int(sizeof(packet))) {
        log_error("Wake-on-LAN send failed: " << err);
        return Error::MessageFailed;
    }
    log_info("Wake-on-LAN sent to " << _wolMac);
    return Error::Ok;
}

bool W5500::started() {
    return _err == ESP_OK;
}