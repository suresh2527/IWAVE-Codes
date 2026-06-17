/*
 *  intersoc_ver1.c
 *
 *  Created by: Anand B
 *  11/9/2023:
 *      
 */

#include "intersoc.h"
#include "sdcard.h"


static sem_t sem;
//TODO Check how to import it
extern uint8_t u8_IZCR_Buffer[SHAREDTESTRESULTS_DATASIZE];
extern uint8_t txsoc_cnt;



/* TODO Comments */
int Intersoc_Init ()
{
   printf("InterSoc main thread Entered on Base\n");
   int ret = Intersoc_ThreadCreate();
   if ( ret != 0 )
   {
      printf("Intersoc Communication Failed %d \n",ret);
      return ret;
   }
   return 0;
}

/************************************************************************/
/************************************************************************/
/* TODO Comments */
int Intersoc_ThreadCreate()
{
   int ret;
   pthread_t thrdid1;
   ret = pthread_create(&(thrdid1),NULL,\
              InterSocThread,NULL );

   if ( ret != 0 )
   {
      printf("Thread Status %d \n",ret);
     return ret;
   }
   
   int semres = sem_init(&sem,0,0);
   if ( semres != 0 )
   {
      printf("semaphore Status failed %d \n",semres);
      return semres;
   }
      
}

/************************************************************************/
/*                                                                      */
/************************************************************************/
/* TODO Comments */
void * InterSocThread(void * pconfig) 
{

     printf("\nInterSocThread Entered\n");

    _Bool result ;
    int8_t i = 0,soccnt = 0;

    intersoc_ctx ctx;
    result = Intersoc_InitBase(&ctx);
    if ( result != false)
    {
       printf("\nValidation in Progres !!! Plz wait \
       ...till med and high soc respond to Base soc requests\n");
       (void)Intersoc_Validate(&ctx);
    }
   
    if ( ctx.currstate != e_readyfortx_rx )
    {
       printf("Slave soc is unresponsive with current state  \
         being %d !! thrd exited !!!\n", ctx.currstate);
       /*  */
       pthread_exit(NULL);
    }

    printf("\nValidation completed \
                \\/ready to tx tkn !!!\n");

    while (1)
    {
       if ( ( result = sem_wait(&sem) ) == 0 )
       {
         
          printf("\n sem posted curr state %d \
            and new state %d!!! first time \n",ctx.currstate,\
            ctx.newstate);
         {
            Intersoc_GetTxparms(&ctx,txsoc_cnt);
            Intersoc_TxTkns(&ctx);
            Intersoc_RxTknRslts(&ctx);
         }
       }
    }
    pthread_exit(NULL);
}


/* TODO Comments */
void Intersoc_tkntx(uint8_t * buf,esoc_Type soc,uint16_t txlen)
{

   Intersoc_SetTxparms(buf,soc,txlen);
   /*    */
   sem_post(&sem);
   
}

/* TODO Comments */
void Intersoc_TxTkns( intersoc_ctx *ctx )
{

   ssize_t n = 0;
   int i = 0, r = 0, retrycnt = 2;

   // Filling server information
   memset(&ctx->servaddr, 0, sizeof(ctx->servaddr));
   ctx->servaddr.sin_family = AF_INET;
   esoc_Type soc = ctx->txparms.txsoc;
   
   //updates new state to transmit token
   printf("\n Intersoc_TxTkns for soc %d\n",soc);
   Intersoc_UpdateState(soc,ctx);
   ctx->currstate = ctx->newstate;


   // done/
   if ( soc == esoc_Medium )
   {
       r = inet_pton(AF_INET,ctx->if_medip,&(ctx->servaddr.sin_addr));
       ctx->servaddr.sin_port = htons(8080);
   }
   else
   {
      r = inet_pton(AF_INET,ctx->if_highip,&(ctx->servaddr.sin_addr));
      ctx->servaddr.sin_port = htons(8040);
   }

   while ( ( ctx->sendcnt <= 3 ) )
   {

      
      // Attempting send
      if ( soc == esoc_Medium )
      {
          
         n = sendto(ctx->udpskt_med, ctx->txparms.txbuf, ctx->txparms.txlen, 0,
          (const struct sockaddr *) &ctx->servaddr, sizeof(ctx->servaddr));
      }
      else
      {
         n = sendto(ctx->udpskt_high, ctx->txparms.txbuf, ctx->txparms.txlen, 0,
          (const struct sockaddr *) &ctx->servaddr, sizeof(ctx->servaddr));
      }
     
      //printf("\n Intersoc_TxTkns inside %d and n%d!!!\n",ctx->sendcnt,n);
        
   
      /*   */
      if ( n >  0 )
      {

        /* 
          send success,wait for ack response 
          from slave soc ;
        */
        //updates new state to wait for ack
        //printf("\n Intersoc_TxTkns before curr satte %d and sendcnt %d \n",ctx->currstate,ctx->sendcnt);
        //printf("\n Intersoc_TxTkns came here 1\n");
        Intersoc_UpdateState(soc,ctx);
        ctx->currstate = ctx->newstate;
        
        /*
         start udp reception here for receiving the 
         token ack before receiving the test results
         from token handler.c file ;
         ACK not reecived status is handled in function
         Intersoc_rxtokenack itself; hence returning 
         here itself;
         */

        // printf("\n Intersoc_TxTkns after curr satte %d\n",ctx->currstate);
         Intersoc_rxtokenack(ctx);
         return;
      }
   
      // slave did not respond to "token send request" 
      // it failed to send ack ;
      if ( ( n < 0 ) )
      {
         if ( (errno == EAGAIN ) || (errno == EWOULDBLOCK) )
         {
           printf ( "token data failed to send to slave soc %d \
              \n",soc);
         }

        /* we keep retrying with retry 
         counts */

        /* let us re send tokens until all retries 
           get exhausted as send is failing 
           continously;Note we dont use timer based
           logic for resending tokens;
        */
         ctx->sendcnt--;
         continue;
     }

   }
   
   // coming here means send token failed 
   // for all retries; This part is not 
   // yet tested
   // printf("\n Intersoc_TxTkns came here 2\n");
   Intersoc_UpdateState(soc,ctx);
   ctx->currstate = ctx->newstate;
   //done

   /* 
      if we come here ,it 
      indicates send token to slave 
      has failed ; Hence update 
      test results as failure;
      This part is not 
      yet tested
       */
   Intersoc_UpdateComStatus(ctx);
}





/* TODO Comments  */
void Intersoc_rxtokenack(intersoc_ctx *ctx)
{
   e_intersocstates currstate;
   socklen_t len = sizeof(ctx->servaddr);
   ssize_t n = 0 ;
   //esoc_Type soc = ctx->soc;
    esoc_Type soc = ctx->txparms.txsoc;

   //printf("Intersoc_rxtokenack hit \n");


    /* This is done for while loop condition 
       for current soc ??? */
   if ( ( soc == esoc_Medium ))
   {
      currstate = e_waitformedtxack;
   }
   else if ( ( soc == esoc_High ))
   {
      currstate = e_waitforhightxack;
   }

   //printf("Intersoc_rxtokenack hit curr state %d \n",ctx->currstate);
   ctx->receivesize = 1024;//??TODO chekc Is this needed ??

   /* TODO write comments   */
   intersoc_first_ts(ctx);

   while ( ctx->currstate == currstate )
   {

      if ( soc == esoc_Medium )
      {
         n = recvfrom(ctx->udpskt_med, ctx->data_received, \
              ctx->receivesize, 0,(struct sockaddr *restrict) \
              &ctx->servaddr, &len);
      }
      else
      {
         n = recvfrom(ctx->udpskt_high, ctx->data_received,\
              ctx->receivesize, 0,(struct sockaddr *restrict) \
             &ctx->servaddr, &len);
      }

      if ( n > 0 )
      {

         printf("token ack recvd from slave soc %d and size %d\n",soc,ctx->receivesize);
         /* 
         Token ack received from slave soc 
         before timer expiry,
        
        */
         // The new state is changed to wait for token
         // test results rcvd from slave below here
         // after verifying the ack string received;
         //printf("\n Intersoc_rxtokenack came here 2\n");
         Intersoc_UpdateState(soc,ctx);
         ctx->currstate = ctx->newstate;
         return;
         
      }
      else if ( n < 0 )
      {
         //printf("token ack not recvd from slave n %ld\n",n);
         if ( ( errno == EAGAIN ) || ( errno == EWOULDBLOCK ) )
         {
      
            // try again to recive if the socket is busy;
            // coming here means,
            // we attempt to receive until
            // time (value is timeout_ns) 
            // elapses  for token ack reception;
            if ( intersoc_finddiff(ctx) == 0 )
            {
               continue;
            }
            else
            {
               //
               printf("\n Intersoc !! tokenack not received \n");
               Intersoc_UpdateState(soc,ctx);
               ctx->currstate = ctx->newstate;
               return;
            }
         }
      }

  }
   
   // identify why while loop was broken 
   // there are two cases 
   // because of success case --
   // (case a -- we received ack from slave for token
   //  sent to master )
   // or failure case (case b i e timer expired;
   // while loop broken becoz of state condn at 
   // line no 340 )
    
   
    
   
    /* 
     i e we send no of byets received , 
     soc type and ctx for actual 
     received bytes;
    */

    // for case b mentioned above , we have to send the 
    // negative results to host app i .e we ddint receive 
    // ack from slave sock for token sent from master;
    // hence calling this function;to send NACK to host
    Intersoc_UpdateComStatus(ctx);
}

/* TODO Comments  */
void Intersoc_RxTknRslts(intersoc_ctx *ctx)
{
   
   e_intersocstates currstate;
   //esoc_Type soc = ctx->soc;


   ssize_t n = 0;
   socklen_t len;
   esoc_Type soc = ctx->txparms.txsoc;

   /* This is done for while loop condition
      for current soc ??? */
   if ( ( soc == esoc_Medium ))
   {
      currstate = e_waitfortstrsltsmed;
   }
   else if ( ( soc == esoc_High ))
   {
      currstate = e_waitfortstrsltshigh;
   }

   
   /* TODO write comments */
   intersoc_first_ts(ctx);
   while ( ctx->currstate == currstate )
   {
      if ( soc == esoc_Medium )
      {
         n = recvfrom(ctx->udpskt_med, ctx->data_received, ctx->receivesize, 0,
             (struct sockaddr *restrict) &ctx->servaddr, &len);
      }
      else
      {
         n = recvfrom(ctx->udpskt_high, ctx->data_received, ctx->receivesize, 0,
         (struct sockaddr *restrict) &ctx->servaddr, &len);
      }

   
      /* 
         Test results received from slave soc 
         before timer expiry, 
     */
     if ( n > 0 )
     {
        
        // The state is changed to test results received
        printf("\n Intersoc_RxTknRslts test rslts received from soc %d\n",soc);
        Intersoc_UpdateState(soc,ctx);
        ctx->currstate = ctx->newstate;
        return;
     }
     else if ( n < 0 )
     {

         if ( ( errno == EAGAIN ) || \
             ( errno == EWOULDBLOCK ) )
         {

            /*
             try again if the socket is busy
             try again to recive if the socket is busy;
             coming here means,
             we attempt to receive until
             time elapses of timeout_ns for rslts
             reception; 
            */
            if (intersoc_finddiff(ctx) == 0)
            {
               continue;
            }
            else
            {
              //
               printf("\n Intersoc_RxTknRslts timeout for soc %d\n",soc);
               Intersoc_UpdateState(soc,ctx);
               ctx->currstate = ctx->newstate;
               return;
            }
         }
     }


   }

   /* 
      i e we send no of byets received , 
   soc type and ctx for actual 
   received bytes;
   send failed results ;
   */
   /* TODO Add cond check if token not reached slave itslef
    i e above while loop never enters even once also inside
   */
   Intersoc_UpdateComStatus(ctx);
}



/* TODO Comments */
/* TODO Refactor this code ;Avoid Code Duplication  */
void Intersoc_UpdateState(esoc_Type soc,intersoc_ctx * ctx)
{
   e_intersocstates currstate = ctx->currstate;
   e_intersocstates newstate = e_invalidintersocstate;
   uint8_t i = 0;
 
   switch(currstate)
   {
      case e_waitforvalidation:
      {
         switch(soc)
         {

            case esoc_Medium:
            if (!strncmp (ctx->data_received,"Hi I am Med",strlen("Hi I am Med"))) \
            {
               newstate = e_validatemedsuccess;
            }
            else if (!strcmp(ctx->data_received,"")) \
            {
               newstate = e_validationfailed;
            }
            break;

           case esoc_High:
           if (!strcmp (ctx->data_received,"Hi I am High")) \
           {
              newstate = e_validatehighsuccess;
           }
           else if (!strcmp (ctx->data_received,"")) \
           {
              newstate = e_validationfailed;
           }
           break;

         default:
           break;
       }
     
       ctx->newstate = newstate;
       if (( newstate == \
          e_validatemedsuccess ) ||
          ( newstate == \
            e_validatehighsuccess ))
       {
          ctx->currstate = \
          ctx->newstate = \
          e_readyfortx_rx;
       }

     }
     break;

     case e_readyfortx_rx:
        if ( soc == esoc_Medium )
              newstate = e_transmittokentomed;
        else if ( soc == esoc_High )
              newstate = e_transmittokentohigh;

              ctx->newstate = newstate;
        break;

     case e_transmittokentomed:
     case e_transmittokentohigh:
        /* Transmit token to slave is succesful */
        if ( ( soc == esoc_Medium ) &&  \
               ( ctx->sendcnt != 0 ) )
             newstate= e_waitformedtxack;
        else if ( ( soc == esoc_High ) &&  \
                ( ctx->sendcnt != 0 ) )
             newstate = e_waitforhightxack;

        /*  Transmit token to slave failed */
        /*  All retries exhausted */
        if (( soc == esoc_Medium ) &&  \
              ( ctx->sendcnt == 0 ) )
        {
           newstate = e_txtoken2medfailed;
        }
        else if ( ( soc == esoc_High ) && \
           ( ctx->sendcnt == 0 ) )
        {
           newstate = e_txtoken2highfailed;
        }

        ctx->newstate = newstate;
        break;
     case e_waitformedtxack:
     case e_waitforhightxack:
         switch(soc)
         {

           case esoc_Medium:
          //printf("e_waitformedtxack hit\n");
           if (!strncmp (ctx->data_received,"Token received on Med",\
                 strlen("Token received on Med"))) \
           {
              //printf("token ack recvd from slave med\n");
              newstate = e_waitfortstrsltsmed;
              memset(ctx->data_received,0,100);
           }
           else if (!strcmp (ctx->data_received,"")) \
           {
               newstate = e_txtoken2medfailed;
           }
           break;

           case esoc_High:

           if (!strncmp (ctx->data_received,"Token received on High",\
                strlen("Token received on High"))) \
           {
              //printf("token ack recvd from slave high\n");
              newstate = e_waitfortstrsltshigh;
              memset(ctx->data_received,0,100);
              
           }
           else if (!strcmp (ctx->data_received,"")) \
           {
              newstate = e_txtoken2highfailed;
           }
           break;

           default:
            break;
        }

         ctx->newstate = newstate;
         break;

     case e_waitfortstrsltsmed:
     case e_waitfortstrsltshigh:
         switch(soc)
         {
      
            case esoc_Medium:
            //printf("tst rslts waiting from slave med...\n");
            if  ( ( ctx->data_received[SM_TOKENIDINDEX]  \
                     == SM_TOKEN_CONFIRMATION ) \
                )
            {

               //printf("test rslts recvd from slave len med %d\n",ctx->data_received[SM_TOKENRESPLENINDEX]);
               newstate = e_readyfortx_rx;
               memcpy( u8_IZCR_Buffer, &ctx->data_received[0],\
               ctx->data_received[SM_TOKENRESPLENINDEX] + ctx->data_received[SM_TOKENRESPLENINDEX]);
               /* a + b */

               /* The first (a) SM_TOKENRESPLENINDEX copies the b0 and len fields from test reulst buffer
                  and second (b) SM_TOKENRESPLENINDEX copies the actual test results of size
                  data_received[SM_TOKENRESPLENINDEX];

                  Sam for high soc also;

                   */
                #if 0
               for ( i = 0 ; i < ctx->data_received[SM_TOKENRESPLENINDEX]; i++)
               {
                  printf("test rslts recvd from slave med contetnts 0x%x\n",u8_IZCR_Buffer[i]);
               }
               #endif

            }
            else if ( ( ctx->data_received[SM_TOKENIDINDEX] \
                           == SM_TOKEN_NO_TKN_RSLTS ) \
            )
            {
               printf("test rslts not recvd from slave med\n");
               newstate = e_medtstrsltsrxfail;
            }
            break;

            /*    */
            case esoc_High:
            //printf("tst rslts waiting from slave high...\n");

            if  ( ( ctx->data_received[SM_TOKENIDINDEX] \
                        == SM_TOKEN_CONFIRMATION ) \
                )
            {

               //printf("test rslts recvd from slave high len %d\n",\
               ctx->data_received[SM_TOKENRESPLENINDEX]);

               newstate = e_readyfortx_rx;
               memcpy (u8_IZCR_Buffer, &ctx->data_received[0], \
               ctx->data_received[SM_TOKENRESPLENINDEX] + ctx->data_received[SM_TOKENRESPLENINDEX]);

            }
            else if ( ( ctx->data_received[SM_TOKENIDINDEX] \
                       == SM_TOKEN_NO_TKN_RSLTS ) \
                    )
            {
               printf("test rslts not recvd from slave high\n");
               newstate = e_hightstrsltsrxfail;
            }

            break;

            default:
            break;
      }
      ctx->newstate = newstate;
      break;

      case e_rsltsrcvdmed:
      case e_rsltsrcvdhigh:
         switch(soc)
         {
      
            case esoc_Medium:
            //printf("\n");
            newstate = e_readyfortx_rx;
            break;
            
            /*    */
            case esoc_High:
            newstate = e_readyfortx_rx;
            break;

            default:
            break;
         }
      ctx->newstate = newstate;
      break;

      default:
         ctx->newstate = e_invalidintersocstate;
      break;
   }
}
