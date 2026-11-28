/*
  enet.c - Ethernet for the grblHAL networking plugin (Telnet, WebSocket)

  Part of grblHAL driver for Teknic ClearCore

  Based on enet.c of the grblHAL iMXRT1062 driver, Copyright (c) 2020-2026 Terje Io
  Copyright (c) 2026 Adam G. Sweeney

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

// The ClearCore library provides the MAC, PHY, lwIP (NO_SYS) and the network interface; the
// grblHAL networking plugin the Telnet and WebSocket servers and the network settings. All lwIP
// calls are made from the foreground: the library's Ethernet interrupt only flags received frames.

#include "driver.h"

#if ETHERNET_ENABLE

#include <stdio.h>
#include <string.h>

#include "lwip/netif.h"
#include "lwip/dhcp.h"
#include "lwip/timeouts.h"
#include "lwip/udp.h"

#include "grbl/report.h"
#include "grbl/task.h"
#include "grbl/nvs_buffer.h"
#include "networking/networking.h"

#include "clearcore_shim.h"
#include "enet.h"

static bool dhcp_running = false;
static char IPAddress[IP4ADDR_STRLEN_MAX], if_name[NETIF_NAMESIZE] = "";
static network_services_t services = {0}, allowed_services;
static nvs_address_t nvs_address;
static network_settings_t ethernet, network;
static char netservices[NETWORK_SERVICES_LEN] = "";
static network_flags_t network_status = {};

// A read-only broadcast request lets an Ethernet-only sender find this board without
// opening the single-client Telnet stream or changing grblHAL state.
#define DISCOVERY_PORT 27320
static const char discovery_request[] = "GRBLHAL_DISCOVER/1";

static void discovery_recv (void *arg, struct udp_pcb *pcb, struct pbuf *request,
                            const ip_addr_t *sender, u16_t port)
{
    char data[sizeof(discovery_request)] = {0};
    if(request && network_status.link_up && network_status.ip_aquired &&
       request->tot_len == sizeof(discovery_request) - 1 &&
       pbuf_copy_partial(request, data, sizeof(discovery_request) - 1, 0) == sizeof(discovery_request) - 1 &&
       memcmp(data, discovery_request, sizeof(discovery_request) - 1) == 0) {
        char reply[48];
        int length = snprintf(reply, sizeof(reply), "GRBLHAL_CLEARCORE/1 %u",
                              network.services.telnet ? network.telnet_port : 0);
        if(length > 0 && length < (int)sizeof(reply)) {
            struct pbuf *response = pbuf_alloc(PBUF_TRANSPORT, (u16_t)length, PBUF_RAM);
            if(response) {
                memcpy(response->payload, reply, (size_t)length);
                udp_sendto(pcb, response, sender, port);
                pbuf_free(response);
            }
        }
    }
    if(request)
        pbuf_free(request);
}

// lwIP time base (NO_SYS).
u32_t sys_now (void)
{
    return hal.get_elapsed_ticks();
}

static network_info_t *get_info (const char *interface)
{
    static network_info_t info = {};

    if(interface == if_name) {

        struct netif *netif = cc_enet_netif();

        memcpy(&info.status, &network, sizeof(network_settings_t));
        strcpy(info.status.ip, IPAddress);

        if(info.status.ip_mode == IpMode_DHCP) {
            *info.status.gateway = '\0';
            *info.status.mask = '\0';
        }

        info.interface = (const char *)if_name;
        info.is_ethernet = true;
        info.link_up = network_status.link_up;
        info.mbps = 100;
        info.status.services = services;

        if(netif) {
            if(network_status.link_up) {
                ip4addr_ntoa_r(netif_ip_gw4(netif), info.status.gateway, IP4ADDR_STRLEN_MAX);
                ip4addr_ntoa_r(netif_ip_netmask4(netif), info.status.mask, IP4ADDR_STRLEN_MAX);
            }
            sprintf(info.mac, MAC_FORMAT_STRING, netif->hwaddr[0], netif->hwaddr[1], netif->hwaddr[2], netif->hwaddr[3], netif->hwaddr[4], netif->hwaddr[5]);
        }

        return &info;
    }

    return NULL;
}

static void status_event_out (void *data)
{
    networking.event(if_name, (network_status_t){ .value = (uint32_t)data });
}

static void status_event_publish (network_flags_t changed)
{
    task_add_immediate(status_event_out, (void *)((network_status_t){ .changed = changed, .flags = network_status }).value);
}

// Address assigned (DHCP) or interface up (static): start the services.
static void netif_status_callback (struct netif *netif)
{
    if(netif->ip_addr.addr == 0 || !network_status.link_up)
        return;

    ip4addr_ntoa_r(netif_ip_addr4(netif), IPAddress, IP4ADDR_STRLEN_MAX);

#if TELNET_ENABLE
    if(network.services.telnet && !services.telnet)
        services.telnet = telnetd_init(network.telnet_port);
#endif
#if WEBSOCKET_ENABLE
    if(network.services.websocket && !services.websocket)
        services.websocket = websocketd_init(network.websocket_port);
#endif

    if(!network_status.ip_aquired) {
        network_status.ip_aquired = On;
        status_event_publish((network_flags_t){ .ip_aquired = On });
    }
}

// The library's PHY interrupt tracks the link; its lwIP has no link callbacks, so it is polled.
static void link_check (void *data)
{
    bool up = cc_enet_link_up();

    if(up != network_status.link_up) {

        struct netif *netif = cc_enet_netif();
        network_flags_t changed = { .link_up = On };

        if((network_status.link_up = up)) {
            netif_set_link_up(netif);
            if(network.ip_mode == IpMode_DHCP && !dhcp_running)
                dhcp_running = dhcp_start(netif) == ERR_OK;
            else if(network.ip_mode == IpMode_Static)
                netif_status_callback(netif);
        } else {
            netif_set_link_down(netif);
            if(network.ip_mode == IpMode_DHCP && network_status.ip_aquired) {
                changed.ip_aquired = On;
                network_status.ip_aquired = Off;
            }
        }

        status_event_publish(changed);
    }

    task_add_delayed(link_check, NULL, LINK_CHECK_INTERVAL);
}

// Every ms: received frames, lwIP timers, then one of the services in turn.
static void enet_poll (void *data)
{
    static uint32_t n = 0;

    cc_enet_poll();

    if(network_status.link_up) switch(++n) {
#if TELNET_ENABLE
        case 1:
            if(services.telnet)
                telnetd_poll();
            break;
#endif
#if WEBSOCKET_ENABLE
        case 2:
            if(services.websocket)
                websocketd_poll();
            break;
#endif
        default:
            n = 0;
            break;
    }
}

bool enet_start (void)
{
    if(nvs_address != 0) {

        struct netif *netif;

        *IPAddress = '\0';
        memcpy(&network, &ethernet, sizeof(network_settings_t));

        if(network.telnet_port == 0)
            network.telnet_port = NETWORK_TELNET_PORT;
        if(network.websocket_port == 0)
            network.websocket_port = NETWORK_WEBSOCKET_PORT;
        if(network.ip_mode == IpMode_AutoIP)
            network.ip_mode = IpMode_DHCP; // AutoIP is not set up in the library's lwIP

        cc_enet_setup();
        netif = cc_enet_netif();
        netif_set_link_down(netif); // Until link_check sees the PHY link.

        if(network.ip_mode == IpMode_Static)
            netif_set_addr(netif, (ip4_addr_t *)&network.ip, (ip4_addr_t *)&network.mask, (ip4_addr_t *)&network.gateway);

        netif_set_status_callback(netif, netif_status_callback);
#if LWIP_NETIF_HOSTNAME
        netif_set_hostname(netif, network.hostname);
#endif
        netif_index_to_name(netif_get_index(netif), if_name);

        struct udp_pcb *discovery = udp_new();
        if(discovery) {
            if(udp_bind(discovery, IP_ADDR_ANY, DISCOVERY_PORT) == ERR_OK)
                udp_recv(discovery, discovery_recv, NULL);
            else
                udp_remove(discovery);
        }

        network_status.interface_up = On;
        status_event_publish((network_flags_t){ .interface_up = On });

        task_add_systick(enet_poll, NULL);
        task_add_delayed(link_check, NULL, LINK_CHECK_INTERVAL);
    }

    return nvs_address != 0;
}

/* Settings */

static inline void set_addr (char *ip, ip4_addr_t *addr)
{
    memcpy(ip, addr, sizeof(ip4_addr_t));
}

static void ethernet_settings_load (void);
static void ethernet_settings_restore (void);
static status_code_t ethernet_set_ip (setting_id_t setting, char *value);
static char *ethernet_get_ip (setting_id_t setting);
static status_code_t ethernet_set_services (setting_id_t setting, uint_fast16_t int_value);
static uint32_t ethernet_get_services (setting_id_t id);

static const setting_group_detail_t ethernet_groups [] = {
    { Group_Root, Group_Networking, "Networking" }
};

static const setting_detail_t ethernet_settings[] = {
    { Setting_NetworkServices, Group_Networking, "Network Services", NULL, Format_Bitfield, netservices, NULL, NULL, Setting_NonCoreFn, ethernet_set_services, ethernet_get_services, NULL, { .reboot_required = On } },
    { Setting_Hostname, Group_Networking, "Hostname", NULL, Format_String, "x(64)", NULL, "64", Setting_NonCore, ethernet.hostname, NULL, NULL, { .reboot_required = On } },
    { Setting_IpMode, Group_Networking, "IP Mode", NULL, Format_RadioButtons, "Static,DHCP", NULL, NULL, Setting_NonCore, &ethernet.ip_mode, NULL, NULL, { .reboot_required = On } },
    { Setting_IpAddress, Group_Networking, "IP Address", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_Gateway, Group_Networking, "Gateway", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_NetMask, Group_Networking, "Netmask", NULL, Format_IPv4, NULL, NULL, NULL, Setting_NonCoreFn, ethernet_set_ip, ethernet_get_ip, NULL, { .reboot_required = On } },
    { Setting_TelnetPort, Group_Networking, "Telnet port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.telnet_port, NULL, NULL, { .reboot_required = On } },
    { Setting_WebSocketPort, Group_Networking, "Websocket port", NULL, Format_Int16, "####0", "1", "65535", Setting_NonCore, &ethernet.websocket_port, NULL, NULL, { .reboot_required = On } }
};

static const setting_descr_t ethernet_settings_descr[] = {
    { Setting_NetworkServices, "Network services to enable." },
    { Setting_Hostname, "Network hostname." },
    { Setting_IpMode, "IP Mode." },
    { Setting_IpAddress, "Static IP address." },
    { Setting_Gateway, "Static gateway address." },
    { Setting_NetMask, "Static netmask." },
    { Setting_TelnetPort, "(Raw) Telnet port number listening for incoming connections." },
    { Setting_WebSocketPort, "Websocket port number listening for incoming connections." }
};

static void ethernet_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&ethernet, sizeof(network_settings_t), true);
}

static status_code_t ethernet_set_ip (setting_id_t setting, char *value)
{
    ip_addr_t addr;

    if(ip4addr_aton(value, &addr) != 1)
        return Status_InvalidStatement;

    status_code_t status = Status_OK;

    switch(setting) {

        case Setting_IpAddress:
            set_addr(ethernet.ip, &addr);
            break;

        case Setting_Gateway:
            set_addr(ethernet.gateway, &addr);
            break;

        case Setting_NetMask:
            set_addr(ethernet.mask, &addr);
            break;

        default:
            status = Status_Unhandled;
            break;
    }

    return status;
}

static char *ethernet_get_ip (setting_id_t setting)
{
    static char ip[IPADDR_STRLEN_MAX];

    switch(setting) {

        case Setting_IpAddress:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.ip, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_Gateway:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.gateway, ip, IPADDR_STRLEN_MAX);
            break;

        case Setting_NetMask:
            ip4addr_ntoa_r((const ip_addr_t *)&ethernet.mask, ip, IPADDR_STRLEN_MAX);
            break;

        default:
            *ip = '\0';
            break;
    }

    return ip;
}

static status_code_t ethernet_set_services (setting_id_t setting, uint_fast16_t int_value)
{
    ethernet.services.mask = int_value & allowed_services.mask;

    return Status_OK;
}

static uint32_t ethernet_get_services (setting_id_t id)
{
    return (uint32_t)ethernet.services.mask;
}

static void ethernet_settings_restore (void)
{
    ip4_addr_t addr;

    memset(&ethernet, 0, sizeof(network_settings_t));

    strcpy(ethernet.hostname, NETWORK_HOSTNAME);
    ethernet.ip_mode = (ip_mode_t)NETWORK_IPMODE;

    if(ip4addr_aton(NETWORK_IP, &addr) == 1)
        set_addr(ethernet.ip, &addr);
    if(ip4addr_aton(NETWORK_GATEWAY, &addr) == 1)
        set_addr(ethernet.gateway, &addr);
    if(ip4addr_aton(NETWORK_IPMODE == 0 ? NETWORK_MASK : "255.255.255.0", &addr) == 1)
        set_addr(ethernet.mask, &addr);

    ethernet.telnet_port = NETWORK_TELNET_PORT;
    ethernet.websocket_port = NETWORK_WEBSOCKET_PORT;
    ethernet.services.mask = allowed_services.mask;

    hal.nvs.memcpy_to_nvs(nvs_address, (uint8_t *)&ethernet, sizeof(network_settings_t), true);
}

static void ethernet_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&ethernet, nvs_address, sizeof(network_settings_t), true) != NVS_TransferResult_OK)
        ethernet_settings_restore();

    ethernet.services.mask &= allowed_services.mask;
}

// Called from driver_init: before the settings are loaded from flash.
bool enet_init (void)
{
    static setting_details_t setting_details = {
        .groups = ethernet_groups,
        .n_groups = sizeof(ethernet_groups) / sizeof(setting_group_detail_t),
        .settings = ethernet_settings,
        .n_settings = sizeof(ethernet_settings) / sizeof(setting_detail_t),
        .descriptions = ethernet_settings_descr,
        .n_descriptions = sizeof(ethernet_settings_descr) / sizeof(setting_descr_t),
        .save = ethernet_settings_save,
        .load = ethernet_settings_load,
        .restore = ethernet_settings_restore
    };

    if((nvs_address = nvs_alloc(sizeof(network_settings_t)))) {
        networking_init();
        settings_register(&setting_details);
        networking.get_info = get_info;
        allowed_services.mask = networking_get_services_list((char *)netservices).mask;
    }

    return nvs_address != 0;
}

#endif // ETHERNET_ENABLE
