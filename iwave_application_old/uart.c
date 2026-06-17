#include "uart.h"
#include "intersoc.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <semaphore.h>

/* */
int uart_filestream = -1;
static sem_t sem;
//TODO Check how to import it
volcano_ctx ctx; 

/*    here is the strategy */
int uart_init(const char *device, int baudrate) 
{

   uart_filestream = open("/dev/ttyPS1", O_RDWR | O_NOCTTY | O_NONBLOCK ); //Open UART in Non blockmode

   if ( uart_filestream == -1 ) 
   {
       // Error opening UART
      perror("Failed to open UART");
      return -1;
   }

    // Configure UART
   struct termios options;
   tcgetattr(uart_filestream, &options);
   options.c_cflag = B115200 | CS8 | CLOCAL | CREAD; // Set baud rate, 8-bit data, local connection, enable receiver
   options.c_iflag = IGNPAR; // Ignore framing errors and parity errors
   options.c_oflag = 0;
   options.c_lflag = 0;
   tcflush(uart_filestream, TCIFLUSH);
   tcsetattr(uart_filestream, TCSANOW, &options);
   /* give the volcano time out of 2000 msecs (2 secs) as of now */
   ctx.timeout_ns = 2 * 1e9;

   return 0;
}



/*    here is the strategy */
int uart_write(uint8_t *data, size_t length) 
{
   int count = write(uart_filestream, data, length);
   if (count < 0) 
   {
      perror("UART TX error");
      return -1;
   }
   return count;
}

/* here is the strategy */
int uart_read(uint8_t *buffer, size_t length) 
{
   int rx_length = read(uart_filestream, buffer, length);

   if ( rx_length < 0 ) 
   {
      if (errno != EAGAIN) 
      {
         perror("UART RX error");
         return -1;
      }
   } 
   else if ( rx_length == 0 ) 
   {
      printf("No data received yet\n");
      return 0;
   }else 
   {
      buffer[rx_length] = '\0';
      printf("Received: %d\n", rx_length);
   }
   return rx_length;
}

/* here is the strategy */
int uart_tx_rx(uint8_t parm1, uint8_t parm2, uint8_t oprntype)
{

   uint8_t data[30] = {0};
   /* there are 7 bytes as of now */
   uint16_t len = 7, CRCvalue = 0;
   uint8_t command = 0;
   int status = 0;
   int recvlen = 0;
  
   /* formulate the data */ 
   data[0] = (uint8_t)((len & 0xFF00) >> 8u);//[Length] [Command/Response ID] [Data] [CRC]
   data[1] = (uint8_t)(len & 0xFF);
   data[2] = oprntype;
   data[3] = parm1;
   data[4] = parm2;
   CRCvalue = SharedLib_CalculateCRCPoly16(&data[0],5);
   data[5] = (uint8_t)((CRCvalue & 0xFF00 ) >> 8u);
   data[6] = (uint8_t) (CRCvalue & 0xFF);

   //[ADC ID] [ADC Op] [count]
   
   Uart_SetTxparms(data,len);
   ctx.currstate = e_waitforVolcanoresponse;
   /* This takes care of sending teh Uart Tx Data */
   sem_post(&sem);

   /* here starts the reception */
   /* Wait for rsponse from volcano with timeout */
   /* Record teh start time and start calling uart_rx in loop */
   /* once the timeout expires or uart rx data received , exit the loop */ 
   intersoc_first_ts(&ctx);

   while (  intersoc_finddiff(&ctx) == 0 )
   {

      /* Receive the max len as of now */
      recvlen = uart_read(ctx.data_buff,255);

      /* TODO check for conetnt of data recived */
      if ( recvlen > 0 )
      {
         printf("Some uart data received with len %d !!! \n",recvlen);
         printf("uart data received first 3 bytes %d %d %d !!! \n",ctx.data_buff[0], ctx.data_buff[1], ctx.data_buff[2]);
         ctx.currstate = e_responsercvd;
         break;
      }

   }
   printf("uart_rx_rx  exit status %d !!! \n",ctx.currstate);
   return ctx.currstate;

}

void uart_deinit() 
{
    close(uart_filestream);
}

/* ***************************/


/* TODO Comments */
int Uart_intersocinit()
{

   int u16_initstatus = uart_init(NULL,115200);
   printf("Uart init Status %d \n",u16_initstatus);

   int ret = Uart_intersocthreadcreate();
   if ( ret != 0 )
   {
      printf("Uart intersoc Communication Failed %d \n",ret);
      return ret;
   }
   return 0;
}

/************************************************************************/
/************************************************************************/
/* TODO Comments */
int Uart_intersocthreadcreate()
{
   int ret;
   pthread_t thrdid1;
   bool result;

   int semres = sem_init(&sem,0,0);
   if ( semres != 0 )
   {
      printf("Uart semaphore Status failed %d \n",semres);
      return semres;
   }

   ret = pthread_create( &(thrdid1),NULL,\
              Uartintersocthread,NULL );

   if ( ret != 0 )
   {
      printf("Uart create Thread Status %d \n",ret);
      return ret;
   }

}

/************************************************************************/
/*  This thread has to receive the tokens and functional ids from dvlab and 
*   forward on UArt to volcano and wait for response from volcano side.                                                                    
************************************************************************/
/* TODO Comments */
void * Uartintersocthread(void * pconfig) 
{
   printf("\n Uart InterSoc Thread Entered\n");
   int i_result = 0;

   /*TODO Exit loop based on varoable state  */
   while (1)
   {
      if ( ( i_result = sem_wait(&sem) ) == 0 )
      {
         printf("sem posted to do uart transmission\n");
         {
           Intersoc_starttx();
         }
      }
   }
   pthread_exit(NULL);

}



/* TODO Comments */
void intersoc_first_ts(volcano_ctx *ctx)
{
    ctx->last_op_step_timestamp = intersoc_timestamp(ctx);
}

/* TODO Comments */
uint64_t intersoc_timestamp(volcano_ctx *ctx)
{
   struct timespec ts;
   int err = clock_gettime(CLOCK_MONOTONIC, &ts);
   if (err < 0)
   {
      return 0;
   }
   return (ts.tv_sec * 1e9) + ts.tv_nsec;
}

/* TODO Comments */
int intersoc_finddiff(volcano_ctx *ctx)
{
    if (ctx->last_op_step_timestamp > 0)
    {
       uint64_t delta = intersoc_timestamp(ctx) - ctx->last_op_step_timestamp;
       if ( delta > ctx->timeout_ns )
       {
          return -1;
       }
    }
    return 0;
}

/* TODO Comments */
 void Uart_SetTxparms(uint8_t * buf, uint16_t txlen)
 {
   /* */
   printf ("Uart_SetTxparms data len %d\n",txlen);
   ctx.currstate = e_readyfortx_rx;
   ctx.datasize = txlen;
   memcpy(ctx.data_buff,buf,ctx.datasize);
    //txsoctype = esoc_onlymed;
}
 
/* TODO Comments */
void Intersoc_starttx()
{
   static bool socflag = 0;
   int status = 0;

   // printf("Intersoc_GetTxparms get med \n");
   if ( ctx.currstate == e_readyfortx_rx )
   {

      printf("send teh data and signal the uart thread;\n");
    
      /*  */
      // send teh data and signal the uart thread;
      status = uart_write(&ctx.data_buff[0],ctx.datasize);

      if ( status > 0 )
      ctx.currstate = e_waitforVolcanoresponse;
      // return status;
   }

}
