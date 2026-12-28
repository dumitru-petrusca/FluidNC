// Copyright (c) 2025 -	Dumitru Petrusca
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Configuration/Configurable.h"
#include "Pin.h"
#include "Error.h"
#include <cstdint>
#include <esp_event.h>

#define RETURN_IF_ERROR(expr)               \
    do {                                    \
        int __err = (expr);                 \
        if (__err != ESP_OK) return __err;  \
    } while (0)

class W5500 : public Configuration::Configurable {
public:
    Pin _interrupt;
    Pin _cs;
    std::string _ip;
    std::string _gateway;
    std::string _netmask;
    /** MAC address of the PC to wake (Wake-on-LAN) once the link first comes up after boot; empty = off. */
    std::string _wolMac;
    esp_err_t _err = ESP_ERR_INVALID_STATE;
   
    W5500() {};
    W5500(const W5500&)            = delete;
    W5500& operator=(const W5500&) = delete;
    ~W5500() {};

    void init();
    bool started();

    /** Broadcasts a Wake-on-LAN magic packet for `wol_mac` on the Ethernet subnet. */
    Error sendWakeOnLan();

    void group(Configuration::HandlerBase& handler) override {
       handler.item("cs_pin", _cs);
       handler.item("interrupt_pin", _interrupt);
       handler.item("ip", _ip);
       handler.item("gateway", _gateway);
       handler.item("netmask", _netmask);
       handler.item("wol_mac", _wolMac);
    }

    void afterParse() override;

private:
    esp_err_t setupW5500();
    bool      parseWolMac(uint8_t mac[6]);
    bool      _wolBootSent = false;  // send at most once per boot: a sleeping PC re-negotiating the link must not wake itself
    static void onEthConnected(void* arg, esp_event_base_t base, int32_t id, void* data);
    static void wolBootTask(void* arg);
};
