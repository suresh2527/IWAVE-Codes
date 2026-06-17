#include "intersoc.h"

/* TODO Comments */
intersoc_txparms txdatamed;
intersoc_txparms txdatahigh;
uint8_t txsoc_cnt;
esoc_Txsoc txsoctype =  esoc_invalidsoc;
/* */


/* TODO Comments */
void Uart_SetTxparms(uint8_t * buf, uint16_t txlen)
{
   /* */
   printf ("Uart_SetTxparms data len %d\n",txlen);
   ctx.datasize = txlen;
   memcpy(ctx.data_buff,buf,ctx->datasize);
   //txsoctype = esoc_onlymed;
}


/* TODO Comments */
void Intersoc_starttx()
{

   static bool socflag = 0;
   // printf("Intersoc_GetTxparms get med \n");
   if ( ctx.currstate == e_readyfortx_rx )
   {
      //printf("  \
        );
      /*  */
      // send teh data and signal the uart thread;
      status = uart_write(&ctx->data_buff[0],ctx->datasize);
      if ( status > 0 )
      ctx->currstate = e_waitforVolcanoresponse;
      // return status;
   }

}

/************************************************************************/
/*                                                                      */
/************************************************************************/
void Intersoc_Validate(intersoc_ctx *ctx)
{
	/* we check the state of validation of 
       both slaves in callee function */	
    return ;
}


_Bool Intersoc_InitBase(intersoc_ctx * ctx)
{
 	 return true;
}

/* TODO Comments  */
void Intersoc_ping(intersoc_ctx * ctx)
{

}

/* TODO Comments  */
void Intersoc_pingresp(intersoc_ctx *ctx)
{
}


/*   */
void intersochndler(int sig, siginfo_t *si, void *uc)
{
}


/** *******************************************

*********************************************/
void Intersoc_UpdateComStatus(intersoc_ctx *ctx )
{

}


void Intersoc_inittesttimer()
{


}

void testhndler(int sig, siginfo_t *si, void *uc)
{
   printf("\n Hit testhndler \n");
   uint8_t * txbuf = "Hi I am Token data";

   Intersoc_tkntx(txbuf,esoc_Medium,strlen(txbuf));
}


/* TODO Comments */
void intersoc_first_ts(intersoc_ctx *ctx)
{
    ctx->last_op_step_timestamp = intersoc_timestamp(ctx);
}

/* TODO Comments */
uint64_t intersoc_timestamp(intersoc_ctx *ctx)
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
int intersoc_finddiff(intersoc_ctx *ctx)
{
    if (ctx->last_op_step_timestamp > 0)
    {
        uint64_t delta = intersoc_timestamp(ctx) - ctx->last_op_step_timestamp;
        if (delta > ctx->timeout_ns)
        {
            return -1;
        }
    }
    return 0;
}
