#ifndef UART_H
#define UART_H

#include <pthread.h>
#include <termios.h>
#include <stddef.h>
#include <stdint.h>
#include "sharedlib.h"

// UART file descriptor
extern int uart_filestream;

typedef enum volcano_uart_cmd
{
    REQ_FW_VER = 0x0,
    FILE_TRANSFER,
    DIO_OP,
    ADC_OP,
    REBOOT,
}volcano_uart_cmd;

// Function prototypes
int uart_init(const char *device, int baudrate);
int uart_write(uint8_t *data, size_t length);
int uart_read(uint8_t *buffer, size_t length);
void uart_deinit();
int uart_tx_rx(uint8_t u8_RelayNumber, uint8_t u8_RelayOperation, uint8_t oprntype);
void * Uartintersocthread(void * pconfig); 
int Uart_intersocthreadcreate();
int Uart_intersocinit();
void Uart_SetTxparms(uint8_t * buf, uint16_t txlen); 
bool Intersoc_InitVolcanoUart(const char * device , int baudrate);
#endif // UART_H

