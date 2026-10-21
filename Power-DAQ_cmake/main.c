/**
  ******************************************************************************
  * file           : main.c
  * brief          : Main program body
  *                  Calls target system initialization then loop in main.
  ******************************************************************************
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "mx_freertos_app.h"
#include "mx_phy1.h"
#include "mx_lwip.h"
#include "lwip/tcpip.h"
#include "lwip/netif.h"
#include "node_config.h"
#include "eth_ptp.h"
#include "ptp_servo.h"
#if PTP_SCOPE_TIMESTAMP
#include "ptp_scope.h"
#endif
#include "fw_version.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
struct netif gnetif;

/* Private functions prototype -----------------------------------------------*/

/* Overrides the generated MAC (mx_eth1.c) with NODE_MAC_ADDR. lwIP and the PTP clock identity read
 * it back from these registers, so call after mx_eth1_init() and before mx_lwip_init(). The high
 * register is written first: the MAC latches the address on the low-register write. */
static void set_node_mac(void)
{
    static const uint8_t mac[6] = NODE_MAC_ADDR;
    ETH1->MACA0HR = (ETH1->MACA0HR & 0xFFFF0000UL) | ((uint32_t)mac[5] << 8) | mac[4];
    ETH1->MACA0LR = ((uint32_t)mac[3] << 24) | ((uint32_t)mac[2] << 16) | ((uint32_t)mac[1] << 8) | mac[0];
}

int __io_putchar(int ch) // Enables printf() to be used with UART2
{
    /* A byte takes ~87 us at 115200: 2 ms only expires if the UART is stuck */
    HAL_UART_Transmit(mx_usart2_uart_gethandle(), (uint8_t *)&ch, 1, 2); 
    return ch;
}

/**
  * brief:  The application entry point.
  * retval: none but we specify int to comply with C99 standard
  */
int main(void)
{
  /** System Init: this code placed in targets folder initializes your system.
    * It calls the initialization (and sets the initial configuration) of the peripherals.
    * You can use STM32CubeMX to generate and call this code or not in this project.
    * It also contains the HAL initialization and the initial clock configuration.
    */
  if (mx_system_init() != SYSTEM_OK)
  {
    return (-1);
  }
  else
  {
    // Clear debug terminal screen and print a boot message
    printf("\033[2J\033[H"); 
    printf("\r\n\r\n===== BOOT =====\r\n\r\n");
    printf("Firmware %s, %s at %u.%u.%u.%u\r\n", FW_VERSION, NODE_ID,
           NODE_IP_ADDR0, NODE_IP_ADDR1, NODE_IP_ADDR2, NODE_IP_ADDR3);

    hal_eth_handle_t *heth1 = mx_eth1_init(); // Initialize the ETH1 peripheral and get its handle
    if (heth1 == NULL) {
        printf("Error initializing ETH1\n");
    }
    set_node_mac();

    ptp_core_init(); // Initialize the PTP core
    ptp_servo_init(); // Initialize the clock discipline servo
    
    mx_lwip_init(); // Initialize the LwIP stack with the ETH1 handle and link mode
    mx_phy_link_mode_t link_mode;
    mx_phy1_get_interface()->get_link_mode(&link_mode);

    ip4_addr_t ipaddr, netmask, gw;
    IP4_ADDR(&ipaddr,  NODE_IP_ADDR0,  NODE_IP_ADDR1,  NODE_IP_ADDR2,  NODE_IP_ADDR3);
    IP4_ADDR(&netmask, NODE_NETMASK_ADDR0, NODE_NETMASK_ADDR1, NODE_NETMASK_ADDR2, NODE_NETMASK_ADDR3);
    IP4_ADDR(&gw,      NODE_GW_ADDR0,  NODE_GW_ADDR1,  NODE_GW_ADDR2,  NODE_GW_ADDR3);

    // Add and configure the Ethernet netif (static IP from node_config.h) tcpip_input ensures packets are processed on the tcpip thread. 
    if (netif_add(&gnetif, &ipaddr, &netmask, &gw,
                  mx_lwip_get_interface_context_1(),
                  mx_lwip_init_interface_1,
                  tcpip_input) == NULL) {
        printf("netif_add failed\n");
    }

    netif_set_default(&gnetif);
    netif_set_up(&gnetif);

    if (app_synctasks_init() != 0) // Initialize the application tasks and start the scheduler
    {
      return (-1);
    }

#if PTP_SCOPE_TIMESTAMP
    if (!ptp_scope_start())
    {
      printf("PTP: scope timestamp output could not start\r\n");
    }
#endif

    vTaskStartScheduler(); // Start the FreeRTOS scheduler

    while (1) {}
  }
} /* end main */

