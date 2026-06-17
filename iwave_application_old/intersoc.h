# if  !defined (__INTERSOC_H__)
#define __INTERSOC__H


#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <signal.h>
#include <semaphore.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
typedef u_int8_t uint8_t;


#define INTERSOC_BUF_LEN 320
#define INTERSOC_RSPNSTIME_SECS 2
#define TIMER_SIG SIGRTMAX   /* our timer notification signal  */
#define SM_TOKEN_NO_TKN_RSLTS 2 /* TODO Check with santosh  */

/* 
   Intersoc Communication States
   Handled in Inter soc thread;
*/
typedef enum e_intersocstates
{

	/* TODO Comments
	
	/* required conditions 
	   for all state 
	   transistions 
	*/
   e_initintersoc = 0,// TODO Remove this later
   e_readyfortx_rx,
   e_waitforVolcanoresponse,
   e_responsercvd,
   e_invalidintersocstate
}e_intersocstates;

/* TODO Comments */
typedef enum esoctype
{
   esoc_Base = 0,
   esoc_Host,
   esoc_Medium,
   esoc_High,
   esoc_volcano
}esoc_Type;

/* TODO Comments */
typedef enum esoctxsoc
{
   esoc_onlymed = 0,
   esoc_onlyhigh = 1,
   esoc_bothsoc = 2,
   esoc_invalidsoc = 3
}esoc_Txsoc;

#if 0
typedef struct intersoc_txparms
{
   /* */
   uint8_t txbuf[INTERSOC_BUF_LEN];
   esoc_Type txsoc;
   uint16_t txlen;
}intersoc_txparms;
#endif

/* TODO Comments */
typedef struct volcano_ctx
{
   /*    */
   uint8_t data_buff[300];
   size_t data_sent;
   size_t datasize;
   size_t receivesize;
   e_intersocstates currstate;
   uint64_t last_op_step_timestamp;
   uint64_t timeout_ns;

}volcano_ctx;


/* TODO Comments */
int Intersoc_ThreadCreate();
void * InterSocThread(void * pConfig);
uint64_t intersoc_timestamp(volcano_ctx *ctx);
int intersoc_finddiff(volcano_ctx *ctx);
void intersoc_first_ts(volcano_ctx *ctx);
int Intersoc_Init ();
void Intersoc_starttx();
bool Intersoc_InitVolcano();





#endif
