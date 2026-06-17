/**
** This confidential and proprietary code may be used only as authorized
** by licensing agreement from Xylon d.o.o.
** In the event of publication, the following notice is applicable:
**
** Copyright 2024 - Xylon d.o.o.
** All rights reserved.
**
** The entire notice above must be reproduced on all authorized copies.
*****************************************************************************/
/****************************************************************************/
/**
*
* @file gpioirq.cpp
*
* This component implements GPIO interrupt handling.
*
* @brief GPIO interrupt handling.
*
* <pre>
* MODIFICATION HISTORY:
*
* Ver  Who  Date     Changes
* ---- ---- -------- -------------------------------------------------------
*
* </pre>
*
*****************************************************************************/



/***************************** Include Files ********************************/
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <netinet/ether.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <filesystem>
#include <future>
#include <regex>
#include <string>

#include "gpio_pincfg.h"


/****************************** Definitions *********************************/
#define ETH_IFACE_NAME "eth0"


#define IRQ_CHIP        "/sys/devices/platform/amba_pl@0/80000000.gpio/gpio"
#define DESER_INTB      0
#define ADC_ALERTn      1
#define SLP_OC_ALERTn   2
#define SLP_SW_FAULTn   3
#define IGN_OC_ALERTn   4
#define IGN_SW_FAULTn   5

#define OUT_CHIP        "/sys/devices/platform/amba_pl@0/80020000.gpio/gpio"
#define SLP_SW_DIAG_EN  6
#define SLP_SW_EN       7
#define IGN_SW_DIAG_EN  9
#define IGN_SW_EN       10


#define PRINT           printf
#define DEBUG_PRINT     printf
#define ERROR_PRINT     printf



/************************** Function Definitions ****************************/
int send_eth(uint16_t data)
{
    /* Open the raw socket */
    int sock = socket(AF_PACKET, SOCK_RAW, IPPROTO_RAW);
    if (sock == -1)
    {
        ERROR_PRINT("socket() failed\n");
        return -1;
    }
    
    /* Get the index of the interface to send on */
    struct ifreq ifidx;
    memset(&ifidx, 0, sizeof(ifidx));
    strncpy(ifidx.ifr_name, ETH_IFACE_NAME, IFNAMSIZ-1);
    if (ioctl(sock, SIOCGIFINDEX, &ifidx) < 0)
    {
        ERROR_PRINT("ioctl(SIOCGIFINDEX) failed\n");
        close(sock);
        return -1;
    }

    /* Get the MAC address of the interface to send on */
    struct ifreq ifmac;
    memset(&ifmac, 0, sizeof(ifmac));
    strncpy(ifmac.ifr_name, ETH_IFACE_NAME, IFNAMSIZ-1);
    if (ioctl(sock, SIOCGIFHWADDR, &ifmac) < 0)
    {
        ERROR_PRINT("ioctl(SIOCGIFHWADDR) failed\n");
        close(sock);
        return -1;
    }

    /* Construct the packet */
    unsigned char dstmac[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    char sendbuf[256];
    struct ether_header * eh = (struct ether_header *)sendbuf;
    /* Fill in Ethernet header */
    memcpy(eh->ether_shost, ifmac.ifr_hwaddr.sa_data, 6);
    memcpy(eh->ether_dhost, dstmac, 6);
    eh->ether_type = htons(ETH_P_802_EX1);
    size_t txlen = sizeof(*eh);
    sendbuf[txlen + 0] = data >> 8;
    sendbuf[txlen + 1] = data & 0xFF;
    txlen += 2;

    /* Destination address */
    struct sockaddr_ll dstaddr;
    dstaddr.sll_ifindex = ifidx.ifr_ifindex;
    memcpy(dstaddr.sll_addr, dstmac, 6);
    dstaddr.sll_halen = ETH_ALEN;

    /* Send the packet */
    if (sendto(sock, sendbuf, txlen, 0, (struct sockaddr *)&dstaddr, sizeof(dstaddr)) < 0)
    {
        ERROR_PRINT("sendto() failed\n");
        close(sock);
        return -1;
    }

    close(sock);
    
    return 0;
}


int register_irq(unsigned int pin, char const * edge)
{
    /* Export the GPIO pin */
    char buff[64];
    int len;
    int fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening export %u failed\n", pin);
        return fd;
    }
    sprintf(buff, "%u", pin);
    len = write(fd, buff, strlen(buff) + 1);
    close(fd);
    fd = -1;
    if (len != (strlen(buff) + 1))
    {
        ERROR_PRINT("Writing export %u failed (%d, %d)\n", pin, len, errno);
        return fd;
    }

    /* Register the interrupt */
    sprintf(buff, "/sys/class/gpio/gpio%u/edge", pin);
    fd = open(buff, O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening edge %u failed\n", pin);
        return fd;
    }
    len = write(fd, edge, strlen(edge) + 1);
    close(fd);
    fd = -1;
    if (len != (strlen(edge) + 1))
    {
        ERROR_PRINT("Writing edge %u failed\n", pin);
        return fd;
    }
    
    /* Open the value fd */
    sprintf(buff, "/sys/class/gpio/gpio%u/value", pin);
    fd = open(buff, O_RDONLY | O_NONBLOCK);
    if (fd < 0)
    {
        ERROR_PRINT("Opening value %u failed\n", pin);
    }
    
    return fd;
}


int register_output(unsigned int pin, char const * direction)
{
    /* Export the GPIO pin */
    char buff[64];
    int len;
    int fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening export %u failed\n", pin);
        return fd;
    }
    sprintf(buff, "%u", pin);
    len = write(fd, buff, strlen(buff) + 1);
    close(fd);
    fd = -1;
    if (len != (strlen(buff) + 1))
    {
        ERROR_PRINT("Writing export %u failed (%d, %d)\n", pin, len, errno);
        return fd;
    }

    /* Set the direction */
    sprintf(buff, "/sys/class/gpio/gpio%u/direction", pin);
    fd = open(buff, O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening direction %u failed\n", pin);
        return fd;
    }
    len = write(fd, direction, strlen(direction) + 1);
    close(fd);
    fd = -1;
    if (len != (strlen(direction) + 1))
    {
        ERROR_PRINT("Writing direction %u failed\n", pin);
        return fd;
    }
    
    /* Open the value fd */
    sprintf(buff, "/sys/class/gpio/gpio%u/value", pin);
    fd = open(buff, O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening value %u failed\n", pin);
    }
    return fd;
}


void handle_irq_out(unsigned int irqpin, unsigned int outpin, unsigned int initval)
{
    char buff[16];
    struct pollfd poll_fd;
    int fdout;
    int fdirq;
    int first_pass = 1;
    char const * changeto;

    if (initval != 0)
    {
        fdout = register_output(outpin, "high");
        changeto = "0";
    }
    else
    {
        fdout = register_output(outpin, "low");
        changeto = "1";
    }
    if (fdout < 0)
    {
        return;
    }
    
    fdirq = register_irq(irqpin, "falling");
    if (fdirq < 0)
    {
        close(fdout);
        return;
    }

    while (1)
    {
        int rtn;
        memset(&poll_fd, 0, sizeof(poll_fd));
        poll_fd.fd = fdirq;
        poll_fd.events = POLLPRI;
        PRINT("handle_irq_out\n");
                     
        /* Wait for the IRQ */
        rtn = poll(&poll_fd, 1, -1);
        if (rtn < 0)
        {
            ERROR_PRINT("Polling %u failed\n", irqpin);
            break;
        }

        if (poll_fd.revents & POLLPRI)
        {
            PRINT("GPIO IRQ %u activated, \n",
                        irqpin);
            rtn = read(poll_fd.fd, buff, sizeof(buff));
            lseek(poll_fd.fd, 0, SEEK_SET);
            
            if (!first_pass || ((rtn > 0) && (buff[0] == '0')))
            {
                rtn = write(fdout, changeto, strlen(changeto) + 1);
                if (rtn != (strlen(changeto) + 1))
                {
                    ERROR_PRINT("Writing value %u failed\n", outpin);
                }
                else
                {
                    PRINT("GPIO IRQ %u activated, setting %u to %s\n",
                        irqpin, outpin, changeto);
                }
            }
            else
            {
                PRINT("GPIO IRQ %u activated, skip setting %u to %s (F=%d V=%c)\n",
                    irqpin, outpin, changeto, first_pass, buff[0]);
            }
            first_pass = 0;
        }
    }
    
    close(fdirq);
    close(fdout);
}


void handle_irq_send(unsigned int irqpin, uint16_t value)
{
    char buff[16];
    struct pollfd poll_fd;
    int first_pass = 1;
    
    int fdirq = register_irq(irqpin, "falling");
    if (fdirq < 0)
    {
        return;
    }

    while (1)
    {
        int rtn;
        memset(&poll_fd, 0, sizeof(poll_fd));
        poll_fd.fd = fdirq;
        poll_fd.events = POLLPRI;

        /* Wait for the IRQ */
        rtn = poll(&poll_fd, 1, -1);
        if (rtn < 0)
        {
            ERROR_PRINT("Polling %u failed\n", irqpin);
            break;
        }

        if (poll_fd.revents & POLLPRI)
        {
            rtn = read(poll_fd.fd, buff, sizeof(buff));
            lseek(poll_fd.fd, 0, SEEK_SET);
            
            if (!first_pass || ((rtn > 0) && (buff[0] == '0')))
            {
                if (send_eth(value) == 0)
                {
                    PRINT("GPIO IRQ %u activated, sending 0x%04X\n", irqpin, value);
                }
            }
            else
            {
                PRINT("GPIO IRQ %u activated, skip sending 0x%04X (F=%d V=%c)\n",
                    irqpin, value, first_pass, buff[0]);
            }
            first_pass = 0;
        }
    }
    
    close(fdirq);
}

extern "C"  {
  int get_gpio_chip_number(char const * path)
  {
    int num = -1;
    
    std::error_code ec;
    if (std::filesystem::is_directory(path, ec))
    {
        std::string const gpiochip("gpiochip");
        std::regex expr(gpiochip + "\\d+");
        for (auto & it : std::filesystem::directory_iterator(path))
        {
            if (std::filesystem::is_directory(it, ec))
            {
                std::string filename = it.path().filename().string();
                if (std::regex_match(filename, expr))
                {
                    if (-1 == num)
                    {
                        num = std::stoi(filename.substr(gpiochip.length()));
                    }
                    else
                    {
                        // Multiple entries not allowed
                        num = -1;
                        break;
                    }
                }
            }
        }
    }

    if (num < 0)
    {
        ERROR_PRINT("No valid GPIO chip found in '%s'\n", path);
    }

    return num;
  }
}

void start_gpio_irq_handling()
{
    try
    {
        int irqchip = get_gpio_chip_number(IRQ_CHIP);
        int outchip = get_gpio_chip_number(OUT_CHIP);
        
        PRINT("GPIO irqchip %d\n", irqchip);
        PRINT("GPIO outchip %d \n",outchip);
        PRINT("GPIO outchip + IGN_SW_EN %d \n",outchip + IGN_SW_EN);
        PRINT("GPIO irqchip + IGN_SW_FAULTn %d \n",irqchip + IGN_SW_FAULTn);
        
        
        if ((irqchip >= 0) && (outchip >= 0))
        {
            auto h1 = std::async(std::launch::async, &handle_irq_out,  irqchip + IGN_SW_FAULTn, outchip + IGN_SW_EN,      1);
            auto h2 = std::async(std::launch::async, &handle_irq_out,  irqchip + IGN_OC_ALERTn, outchip + IGN_SW_DIAG_EN, 0);
            auto h3 = std::async(std::launch::async, &handle_irq_out,  irqchip + SLP_SW_FAULTn, outchip + SLP_SW_EN,      1);
            auto h4 = std::async(std::launch::async, &handle_irq_out,  irqchip + SLP_OC_ALERTn, outchip + SLP_SW_DIAG_EN, 0);
            auto h5 = std::async(std::launch::async, &handle_irq_send, irqchip + ADC_ALERTn,    0xFF01);
            auto h6 = std::async(std::launch::async, &handle_irq_send, irqchip + DESER_INTB,    0xFF02);
        }
    }

    catch (std::exception const & e)
    {
        ERROR_PRINT("Failed: %s\n", e.what());
    }
}


int main_1()
{
    start_gpio_irq_handling();
    return 0;
}


extern "C"  {

int register_output_1(unsigned int pin, char const * direction, GpioInitstruct  *gpio_cfg)
{
    /* Export the GPIO pin */
    char buff[64];
    int len;
    int fd = open("/sys/class/gpio/export", O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening export %u failed\n", pin);
        return fd;
    }
	
	gpio_cfg->PIN_Num = pin;
    //printf("gpio_cfg.PIN_Num %d \n",gpio_cfg->PIN_Num);

    sprintf(buff, "%u", pin);
    len = write(fd, buff, strlen(buff) + 1);
    close(fd);
    fd = -1;
    if (len != (strlen(buff) + 1))
    {
        ERROR_PRINT("Writing export %u failed (%d, %d)\n", pin, len, errno);
        return fd;
    }

    /* Set the direction */
    sprintf(buff, "/sys/class/gpio/gpio%u/direction", pin);
    fd = open(buff, O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening direction %u failed\n", pin);
        return fd;
    }
   // printf("Bfr %s buff\n",buff);
	memcpy(&(gpio_cfg->direction_path[0]),buff,strlen(buff)+1);
  //  printf("Aft %s gpio_cfg.direction_path[0] \n",gpio_cfg->direction_path);
	gpio_cfg->i32_direction_fd = fd;

    len = write(fd, direction, strlen(direction) + 1);
    close(fd);
    fd = -1;
	
	
    if (len != (strlen(direction) + 1))
    {
        ERROR_PRINT("Writing direction %u failed\n", pin);
        return fd;
    }
    
    /* Open the value fd */
    sprintf(buff, "/sys/class/gpio/gpio%u/value", pin);
    fd = open(buff, O_WRONLY);
	
	
	if (fd < 0)
    {
        ERROR_PRINT("Opening value %u failed\n", pin);
    }
	
	gpio_cfg->i32_value_fd = fd;
	memcpy(&(gpio_cfg->value_path[0]),buff,strlen(buff)+1);
    return fd;
}
}


extern "C"  {

int deregister_output_1(unsigned int pin, char const * direction, GpioInitstruct  *gpio_cfg)
{
    /* Export the GPIO pin */
    char buff[64];
    int len;
    int fd = open("/sys/class/gpio/unexport", O_WRONLY);
    if (fd < 0)
    {
        ERROR_PRINT("Opening export %u failed\n", pin);
        return fd;
    }
	gpio_cfg->PIN_Num = pin;
    //printf("gpio_cfg.PIN_Num %d \n",gpio_cfg->PIN_Num);

    sprintf(buff, "%u", pin);
    len = write(fd, buff, strlen(buff) + 1);
    close(fd);
    fd = -1;
    if (len != (strlen(buff) + 1))
    {
        ERROR_PRINT("Writing export %u failed (%d, %d)\n", pin, len, errno);
        return fd;
    }
    return 0;

}
}

