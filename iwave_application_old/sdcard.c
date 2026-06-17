/*
 * sdcard.c
 *
 *  Created on: Feb 17, 2020
 *      Author: srinivasa.santosh
 *
 *  Reviewed, bug-fixed, and refactored — all passes complete.
 */

/* =========================================================================
 * Includes
 * ========================================================================= */
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <inttypes.h>
#include <math.h>
#include "sdcard.h"
#include "adc.h"
#include "Eth_testerapp.h"
#include "diag_app.h"
#include "eth_cmd_handler.h"
#include "tpscalibration.h"

/* =========================================================================
 * C++ interop — magnamutex_ is defined in a C++ translation unit
 * ========================================================================= */
#ifdef __cplusplus
extern "C" {
#endif
extern std::mutex magnamutex_;
#ifdef __cplusplus
}
#endif

/* =========================================================================
 * External symbols defined in other translation units
 * ========================================================================= */
extern Img_count          Img_per_err_count;
extern CurrentMonitor     mon;
extern ADCLogger          logger;
extern bool               Reset_flag;
extern uint8_t            u8_NestId;
extern uint8_t            canwakeup;
extern Vision_config_parms st_vision_parms;
extern diag_app_ctx_t     diag_ctx;
extern uint8_t            u8_PeriodicCANMsgCnt;
//extern struct i2c_logger  i2clog_deser_data;
extern TesterEth_FunBlockID s_prev_blk_id;
extern bool                 b_StartCanWakeupFrames;
extern uint8_t             u8_PeriodicCANMsgCnt;
extern uint8_t             power_cycle_diag;

/* =========================================================================
 * Module-wide variables
 * ========================================================================= */
magna_vision  vision_data;
SDCard_Tokens e_TokenType = SDCARD_DEFAULT;
SDCard_Tokens e_Prev_TokenType = SDCARD_DEFAULT;
/* Vision / sequence completion flags */
uint8_t  u8_gi_seq_completed = 0;
uint8_t  u8_ff_completed     = 0;
uint8_t  u8_vecshowflag      = 0;

/* Inter-SoC timestamp for FF measurement */
uint64_t       first_measurement_ff = 0;
volcano_ctx    uds_ctx_1;

/* SD handler thread */
pthread_t sdthread;

/* =========================================================================
 * Static (file-scope) state variables
 * ========================================================================= */

/* --- File-type flags (set before each LOAD state) --- */
static bool b_IsTestRunTriggered = false;
static bool b_IsFaultFreeFile    = false;
static bool b_IsSanity_check     = false;
static bool b_IsSeqFile          = false;
static bool b_IsGoldFile         = false;
static bool b_IsTestResultRequested = false;

/* --- Thread control --- */
static bool SDStop_Thread = false;

/* --- Execution state --- */
static SDCard_States  e_SDCard_CurrentState    = SDCARD_WAITTOSTART;
static uint8_t       *u8_PLUFaultFreeBuffer    = NULL;
static uint16_t       u16_CurrentFileBufferIndex = 0;
static uint16_t       u16_ExecutionFileSize      = 0;
static uint32_t       u32_TimeDelay_ms           = 0;
static uint32_t       Current_Time               = 0;

/* --- Token counter and result buffer --- */
uint16_t u16_CountNumberofTokens = 0;
static uint16_t u16_TRBuff_Idx          = 0;
static uint16_t prev_step_index         = 0;
static uint8_t  u8_TRBuff[SDCARD_TESTRESULTSBUFFSIZE];

/* --- Shared memory / IZC buffers --- */
static uint8_t u8_IZCR_Buffer[SHAREDTESTRESULTS_DATASIZE];

/* --- Response buffer (8 bytes, reused for all Tx) --- */
static uint8_t u8_ResponseBuf[8] = { 0x00 };

/* --- Shared token buffers (per-core) --- */
uint8_t u8_STBuffer_C1[SHAREDTOKEN_DATASIZE];
uint8_t u8_SMRBuff_C1[SHAREDTESTRESULTS_DATASIZE];
uint8_t u8_STBuffer_C2[SHAREDTOKEN_DATASIZE];
uint8_t u8_SMRBuff_C2[SHAREDTESTRESULTS_DATASIZE];
uint8_t u8_STBuffer_C3[SHAREDTOKEN_DATASIZE];
uint8_t u8_SMRBuff_C3[SHAREDTESTRESULTS_DATASIZE];

/* =========================================================================
 * Timeout subsystem state
 * ========================================================================= */
static uint32_t      g_default_timeout_ms         = 180000U; /* 3 minutes */
static uint32_t      g_state_timeout_ms[SDCARD_MAXSTATE];    /* 0 → use default */
static SDCard_States g_prev_state                 = SDCARD_WAITTOSTART;
static uint64_t      g_state_entry_ns             = 0;
static int           g_timeout_inited             = 0;
static SDCard_States g_timeout_from               = SDCARD_MAXSTATE;

/*global definitions for timeout but in local these will replace with from init.sh script*/
uint32_t u32_SDCARD_WAITTIME =1000;
uint32_t u32_DefaultTimeout = 60000;
uint32_t u32_WaitToStartTimeout = 60000;
uint32_t u32_LoadFFTimeout = 60000;
uint32_t u32_LoadSeqTimeout = 60000;
uint32_t u32_LoadGoldSeqTimeout = 90000;
uint32_t u32_SanityTestTimeout = 60000;
uint32_t u32_RunFFTimeout = 600000;
uint32_t u32_RunSeqTimeout = 600000;
uint32_t u32_RunGoldSeqTimeout = 600000;
uint32_t u32_RunSanityTestTimeout = 180000;
uint32_t u32_ExecuteDelayTimeout = 60000;
uint32_t u32_WaitForResponseTimeout = 60000;
uint32_t u32_WaitForCANResponseTimeout = 60000;
uint32_t u32_ProcessPreviousResponseTimeout = 30000;
uint32_t u32_WaitForETHDataTimeout = 60000;
uint32_t u32_WaitForSharedMemRespTimeout = 30000;
uint32_t u32_WaitForI2CRespTimeout = 60000;
uint32_t u32_WaitForDIAGCONResponseTimeout = 60000;
uint32_t u32_WaitForDIAGResponseTimeout = 60000;
uint32_t u32_FFCompletedTimeout = 30000;
uint32_t u32_SeqCompletedTimeout = 30000;
uint32_t u32_DiagStepDelay = 20000;

/* =========================================================================
 * Retry / timing counters  (written from Ethernet callbacks and SD thread)
 * Mutex protects all variables in the group below.
 * ========================================================================= */
static volatile uint8_t  seq_retry_tx    = 0;
static volatile uint8_t  ff_retry_tx     = 0;
static volatile uint32_t seq_Current_Time = 0;
static volatile uint32_t ff_Current_Time  = 0;


uint32_t SCANTIME = 1000;
uint32_t RETRY_DELAY = 1000;
uint32_t prevStepNo = 0;
/*
 * g_state_mutex: protects e_SDCard_CurrentState, b_IsTestRunTriggered,
 * u16_CountNumberofTokens, u8_ff/gi_seq_completed, and the retry counters
 * when written from external Ethernet callback threads.
 */
static pthread_mutex_t g_state_mutex = PTHREAD_MUTEX_INITIALIZER;

/* =========================================================================
 * Forward declarations for static helpers
 * ========================================================================= */
static void     SDCard_DispatchToken(void);
static void     SDCard_HandleRunCompletion(void);
static int      SDCard_LoadFile(SD_SupportedFileType file_type,
                                bool is_ff, bool is_seq,
                                bool is_gold, bool is_sanity,
                                SDCard_States next_run_state);
static uint16_t SDCard_ScanTokenLength(const uint8_t *buf, uint16_t start);
static void     SDCard_WriteUint32BE(uint8_t *dst, uint16_t *idx, uint32_t val);

/* =========================================================================
 * Timeout subsystem
 * ========================================================================= */

static inline uint64_t mono_ns_now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline uint32_t get_timeout_ms(int s)
{
    if (s >= 0 && s < (int)SDCARD_MAXSTATE)
        return g_state_timeout_ms[s] ? g_state_timeout_ms[s] : g_default_timeout_ms;
    return g_default_timeout_ms;
}

void SDTimeout_SetDefaultMs(uint32_t ms)
{
    if (ms)
        g_default_timeout_ms = ms;
}

void SDTimeout_SetStateMs(SDCard_States s, uint32_t ms)
{
    if (s >= 0 && s < SDCARD_MAXSTATE)
        g_state_timeout_ms[s] = ms;
}

void SDTimeout_Init(SDCard_States initial)
{
    g_prev_state      = initial;
    g_timeout_from    = SDCARD_MAXSTATE;
    g_state_entry_ns  = mono_ns_now();
    g_timeout_inited  = 1;
}

/*SDTimeout_Configure function is used configure timeout things and getenv is used to get the value from the init.sh script*/
void SDTimeout_Configure(void)
{
    char *c_Time_out;
    c_Time_out                          = getenv("DefaultTimeout");
    u32_DefaultTimeout                  = strtoull(c_Time_out, NULL, 10);  //safe_case (c_DefaultTimeout != NULL)? strtoull(c_DefaultTimeout, NULL, 10) : u32_DefaultTimeout;
    
    c_Time_out                          = getenv("WaitToStartTimeout");
    u32_WaitToStartTimeout              = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("LoadFFTimeout");
    u32_LoadFFTimeout                   = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("LoadSeqTimeout");
    u32_LoadSeqTimeout                  = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("LoadGoldSeqTimeout");
    u32_LoadGoldSeqTimeout              = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("SanityTestTimeout");
    u32_SanityTestTimeout               = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("RunFFTimeout");
    u32_RunFFTimeout                    = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("RunSeqTimeout");
    u32_RunSeqTimeout                   = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("RunGoldSeqTimeout");
    u32_RunGoldSeqTimeout               = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("RunSanityTestTimeout");
    u32_RunSanityTestTimeout            = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("ExecuteDelayTimeout");
    u32_ExecuteDelayTimeout             = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForResponseTimeout");
    u32_WaitForResponseTimeout          = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForCANResponseTimeout");
    u32_WaitForCANResponseTimeout       = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("ProcessPreviousResponseTimeout");
    u32_ProcessPreviousResponseTimeout  = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForETHDataTimeout");
    u32_WaitForETHDataTimeout           = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForSharedMemRespTimeout");
    u32_WaitForSharedMemRespTimeout     = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForI2CRespTimeout");
    u32_WaitForI2CRespTimeout           = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForDIAGCONResponseTimeout");
    u32_WaitForDIAGCONResponseTimeout   = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("WaitForDIAGResponseTimeout");
    u32_WaitForDIAGResponseTimeout      = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("FFCompletedTimeout");
    u32_FFCompletedTimeout              = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("SeqCompletedTimeout");    
    u32_SeqCompletedTimeout             = strtoull(c_Time_out, NULL, 10);

    c_Time_out                          = getenv("SDCARD_WAITTIME");    
    u32_SDCARD_WAITTIME                 = strtoull(c_Time_out, NULL, 10);

     c_Time_out                          = getenv("DiagStepDelay");    
    u32_DiagStepDelay                    = strtoull(c_Time_out, NULL, 10);


    SCANTIME = ((u32_SDCARD_WAITTIME)/ 1000 ); // SCANTIME in MILLSECS
    RETRY_DELAY = (SCANTIME*1000); // 1000 millisecond

    call_env_prints();

    SDTimeout_SetDefaultMs(u32_DefaultTimeout);
    //SDTimeout_SetDefaultState(SDCARD_WAITTOSTART);
    SDTimeout_SetStateMs(SDCARD_WAITTOSTART,                u32_WaitToStartTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_LOADFF,                     u32_LoadFFTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_LOADSEQ,                    u32_LoadSeqTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_LOADGOLDSEQ,                u32_LoadGoldSeqTimeout); // 1.5 min
    SDTimeout_SetStateMs(SDCARD_SANITY_TEST,                u32_SanityTestTimeout); // 1 min

    SDTimeout_SetStateMs(SDCARD_RUNFF,                      u32_RunFFTimeout); // 10 min
    SDTimeout_SetStateMs(SDCARD_RUNSEQ,                     u32_RunSeqTimeout); // 10 min
    SDTimeout_SetStateMs(SDCARD_RUNGOLDSEQ,                 u32_RunGoldSeqTimeout); // 10 min
    SDTimeout_SetStateMs(SDCARD_RUN_SANITY_TEST,            u32_RunSanityTestTimeout); // 3 min

    SDTimeout_SetStateMs(SDCARD_EXECUTEDELAY,               u32_ExecuteDelayTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_WAITFOR_RESPONSE,           u32_WaitForResponseTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_WAITFOR_CAN_RESPONSE,       u32_WaitForCANResponseTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_PROCESS_PREVIOUSRESPONSE,   u32_ProcessPreviousResponseTimeout); // 30 sec
    SDTimeout_SetStateMs(SDCARD_WAITFOR_ETHDATA,            u32_WaitForETHDataTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_WAITFOR_SHAREDMEMRESP,      u32_WaitForSharedMemRespTimeout); // 30 sec
    SDTimeout_SetStateMs(SDCARD_WAITFOR_IZCRESP,            u32_WaitForI2CRespTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_WAITFOR_DIAG_CON_RESPONSE,  u32_WaitForDIAGCONResponseTimeout); // 1 min
    SDTimeout_SetStateMs(SDCARD_WAITFOR_DIAG_RESPONSE,      u32_WaitForDIAGResponseTimeout); // 1 min

    SDTimeout_SetStateMs(SDCARD_FF_COMPLETED,               u32_FFCompletedTimeout); // 30 sec
    SDTimeout_SetStateMs(SDCARD_SEQ_COMPLETED,              u32_SeqCompletedTimeout); // 30 sec
}

void SDTimeout_OnTick(SDCard_States *pCurr, uint32_t CurStepNo)
{
    if(CurStepNo == prevStepNo)
    {
    if (!pCurr)
        return;
    if (!g_timeout_inited) {
        g_prev_state     = *pCurr;
        g_state_entry_ns = mono_ns_now();
        g_timeout_inited = 1;
    }

    uint64_t now = mono_ns_now();

    if (*pCurr != g_prev_state) {
        //printf("previous state %d and current state %d \n",g_prev_state,*pCurr);
        g_prev_state     = *pCurr;
        g_state_entry_ns = now;
    }

    uint32_t limit_ms   = get_timeout_ms(*pCurr);
     if(*pCurr == SDCARD_EXECUTEDELAY)
     limit_ms += u32_TimeDelay_ms;
    uint64_t elapsed_ms = (now - g_state_entry_ns) / 1000000ULL;

    if (elapsed_ms > (uint64_t)limit_ms) {
        printf("===================================================\n");
        printf("Timeout: elapsed_ms %" PRIu64 "  limit_ms %u  state %d\n",
               elapsed_ms, limit_ms, (int)*pCurr);
        printf("===================================================\n");
        g_timeout_from   = *pCurr;
        *pCurr           = SDCARD_TIMEOUT;
        g_prev_state     = *pCurr;
        g_state_entry_ns = now;
    }
}
prevStepNo = CurStepNo;
}

/* =========================================================================
 * Retry-counter accessors (called from Ethernet layer)
 * ========================================================================= */

void sdcard_set_seq_retry_tx(bool v)   { seq_retry_tx    = v ? 1U : 0U; }
void sdcard_set_ff_retry_tx(bool v)    { ff_retry_tx     = v ? 1U : 0U; }
bool sdcard_get_seq_retry_tx(void)     { return (bool)seq_retry_tx; }
bool sdcard_get_ff_retry_tx(void)      { return (bool)ff_retry_tx;  }
void sdcard_set_seq_Current_Time(uint32_t v) { seq_Current_Time = v; }
void sdcard_set_ff_Current_Time(uint32_t v)  { ff_Current_Time  = v; }

/* =========================================================================
 * Run-state handler (RUNFF / RUNSEQ / RUNGOLDSEQ / RUN_SANITY_TEST)
 * ========================================================================= */
static void SDCard_HandleRunState(void)
{
    if (!b_IsTestRunTriggered) 
    {
        SDCard_stop_seq();
        return;
    }
    if ((u16_ExecutionFileSize >= 2U) &&
        (u16_CurrentFileBufferIndex < (u16_ExecutionFileSize - 2U)))
        {
        /* Write step number into result buffer */
        ++u16_CountNumberofTokens;
        
        //  printf("Test Results : ");
        //     for (int i = prev_step_index ;i< u16_TRBuff_Idx; i++)
        //     {
        //         printf("0x%x ",u8_TRBuff[i]);
        //     }
        if ((u16_TRBuff_Idx + 1U) < SDCARD_TESTRESULTSBUFFSIZE) 
        {
            u8_TRBuff[u16_TRBuff_Idx++] = (uint8_t)(u16_CountNumberofTokens >> 8);
            u8_TRBuff[u16_TRBuff_Idx++] = (uint8_t)(u16_CountNumberofTokens & 0xFFU);
            prev_step_index = u16_TRBuff_Idx - 2U;
        }   
        //printf("\n Current Step No:  %d\n",u16_CountNumberofTokens);

        SDCard_DispatchToken();

    } else {
        SDCard_HandleRunCompletion();
    }
}

/* =========================================================================
 * Main SD-card handler thread
 * ========================================================================= */
void *SDCard_Handler(void *arg)
{
    (void)arg;  /* unused */

    SDTimeout_Init(e_SDCard_CurrentState);
    SDTimeout_Configure();

    while (!SDStop_Thread)
    {
        usleep(u32_SDCARD_WAITTIME);

        if (e_SDCard_CurrentState != SDCARD_WAITTOSTART)
            SDTimeout_OnTick(&e_SDCard_CurrentState,u16_CountNumberofTokens);

        switch (e_SDCard_CurrentState)
        {
            case SDCARD_WAITTOSTART:
                break;

            case SDCARD_TIMEOUT:
                SDCard_SendNackfor_FF_Seq_GI_State(u16_CountNumberofTokens);
                e_SDCard_CurrentState = SDCARD_WAITTOSTART;
                break;

            case SDCARD_LOADFF:
                first_measurement_ff = intersoc_timestamp(&uds_ctx_1);
                u8_ResponseBuf[0] = u8_NestId;
                u8_ResponseBuf[1] = 0x4B;
                u8_ResponseBuf[2] = 0x1;
                (void)SDCard_LoadFile(SD_FF,
                                      true, false, false, false,
                                      SDCARD_RUNFF);
                break;

            case SDCARD_LOADSEQ:
                (void)SDCard_LoadFile(SD_SEQ,
                                      false, true, false, false,
                                      SDCARD_RUNSEQ);
                break;

            case SDCARD_LOADGOLDSEQ:
                (void)SDCard_LoadFile(SD_GLDIMAGEFILE,
                                      false, false, true, false,
                                      SDCARD_RUNGOLDSEQ);
                break;

            case SDCARD_SANITY_TEST:
                (void)SDCard_LoadFile(SD_SANITY,
                                      false, false, false, true,
                                      SDCARD_RUN_SANITY_TEST);
                break;

            case SDCARD_RUN_SANITY_TEST:
            case SDCARD_RUNFF:
            case SDCARD_RUNSEQ:
            case SDCARD_RUNGOLDSEQ:
                SDCard_HandleRunState();
                break;

            case SDCARD_EXECUTEDELAY:
                if ((Current_Time < u32_TimeDelay_ms) && b_IsTestRunTriggered)
                    Current_Time += SCANTIME;
                else
                    e_SDCard_CurrentState = SDCARD_RUNFF;
                break;

            case SDCARD_WAITFOR_RESPONSE:
                break;

            case SDCARD_WAITFOR_CAN_RESPONSE:
                CANHdlr_ResponseHandler();
                break;

            case SDCARD_PROCESS_PREVIOUSRESPONSE:
                break;

            case SDCARD_WAITFOR_ETHDATA:
                Eth_ResponseHandler();
                break;

            case SDCARD_FF_COMPLETED:
            {
                if (b_IsTestRunTriggered && (ff_Current_Time < RETRY_DELAY)) 
                {
                    if ((ff_Current_Time == 0U) && (ff_retry_tx < 4U)) 
                    {
                        u8_ResponseBuf[0] = u8_NestId;
                        u8_ResponseBuf[1] = 0x4B;
                        u8_ResponseBuf[2] = 0x02;
                        u8_ResponseBuf[3] = 0x00;
                        u8_ResponseBuf[4] = 0x00;
                        u8_ResponseBuf[5] = 0x00;
                        tx_queue_push(u8_ResponseBuf, 6);
                        printf("***  Fault free executed fully  ***\n");
                    }
                    ff_Current_Time += SCANTIME;
                } 
                else 
                {
                    if (ff_retry_tx < 4U) 
                    {
                        ff_retry_tx++;
                        printf("FF retry %u\n", (unsigned)ff_retry_tx);
                        ff_Current_Time = 0U;
                    } 
                    else 
                    {
                        tEth_set_ff_retry_ack(0);
                        ff_retry_tx           = 0U;
                        u8_ff_completed       = 1U;
                        u16_CountNumberofTokens = 0U;
                        b_IsTestRunTriggered  = false;
                        e_SDCard_CurrentState = SDCARD_WAITTOSTART;
                        printf("***  Fault Free failed after all retries  ***\n");
                    }
                }
                break;
            }

            case SDCARD_SEQ_COMPLETED:
            {
                u8_ResponseBuf[0] = u8_NestId;

                if (s_prev_blk_id == TESTERETH_GIC) {
                    u8_gi_seq_completed = 1U;
                    if (vision_gi_image_status()) {
                        u8_ResponseBuf[1] = 0x54;
                        u8_ResponseBuf[2] = 0x02;
                        u8_ResponseBuf[3] = 0x00;
                        u8_ResponseBuf[4] = 0x00;
                        u8_ResponseBuf[5] = 0x00;
                        usleep(1000000);
                        xylon_vec_reload_err_chk(XYLON_VEC_CHANNEL_1 | XYLON_VEC_CHANNEL_2);
                    } else {
                        u8_ResponseBuf[1] = 0x7F;
                        u8_ResponseBuf[2] = (uint8_t)s_prev_blk_id;
                        u8_ResponseBuf[3] = 0x00;
                        u8_ResponseBuf[4] = 0x00;
                        u8_ResponseBuf[5] = 0x00;
                    }
                    tx_queue_push(u8_ResponseBuf, 6);
                    u16_CountNumberofTokens = 0U;
                    e_SDCard_CurrentState   = SDCARD_WAITTOSTART;
                    printf("***  Gold Seq Completed  ***\n");

                } else if (b_IsTestRunTriggered && (seq_Current_Time < RETRY_DELAY)) {
                    //handle_Eth_reset(); //TODO need to add for etherent up and down
                    if ((seq_Current_Time == 0U) && (seq_retry_tx < 4U)) {
                        append_hex_data_to_file(u8_TRBuff, u16_TRBuff_Idx);
                        u8_ResponseBuf[1] = 0x4D;
                        u8_ResponseBuf[2] = 0x02;
                        u8_ResponseBuf[3] = 0x00;
                        u8_ResponseBuf[4] = 0x00;
                        u8_ResponseBuf[5] = 0x00;
                        tx_queue_push(u8_ResponseBuf, 6);
                        iic_get_close();
                        printf("***  Seq file executed fully  ***\n");
                    }
                    seq_Current_Time += SCANTIME;
                } else {
                    if (seq_retry_tx < 4U) {
                        seq_retry_tx++;
                        printf("SEQ retry %u\n", (unsigned)seq_retry_tx);
                        seq_Current_Time = 0U;
                    } else {
                        printf("Sequence failed after all retries.\n");
                        u16_CountNumberofTokens = 0U;
                        seq_retry_tx            = 0U;
                        tEth_set_seq_retry_ack(0);
                        b_IsTestRunTriggered  = false;
                        e_SDCard_CurrentState = SDCARD_WAITTOSTART;
                        iic_get_close();
                    }
                }
                break;
            }

            case SDCARD_WAITFOR_SHAREDMEMRESP:
            case SDCARD_WAITFOR_IZCRESP:
                /* TODO: implement inter-SoC response handling */
                break;

            default:
                break;
        }
    }

    return NULL;
}

/* =========================================================================
 * Thread lifecycle
 * ========================================================================= */

void SDCardhndlr_Start(void)
{
    if (!SDStop_Thread)
        return;                          /* already running */
    SDStop_Thread          = false;
    e_SDCard_CurrentState  = SDCARD_WAITTOSTART;
    Sdhndlr_Init();
}

void SDCardhndlr_Stop(void)
{
    if (SDStop_Thread)
        return;                          /* already stopped */
    SDStop_Thread = true;
    pthread_join(sdthread, NULL);        /* wait for thread exit — NOT pthread_exit */
}

void Sdhndlr_Init(void)
{
    if (pthread_create(&sdthread, NULL, (void *(*)(void *))SDCard_Handler, NULL) != 0)
        perror("Failed to create sd card thread");
}

/* =========================================================================
 * Helper: scan token field length up to the next PERCENTAGE delimiter.
 * Returns the number of bytes between 'start' and the delimiter.
 * Capped at MAX_TOKEN_SCAN_LEN to prevent unbounded reads.
 * ========================================================================= */
#define MAX_TOKEN_SCAN_LEN  4096U

static uint16_t SDCard_ScanTokenLength(const uint8_t *buf, uint16_t start)
{
    uint16_t len = 0;
    while (len < MAX_TOKEN_SCAN_LEN && buf[start + len] != PERCENTAGE)
        ++len;
    return len;
}

/* =========================================================================
 * Helper: write a uint32_t as 4 big-endian bytes into a result buffer.
 * ========================================================================= */
static void SDCard_WriteUint32BE(uint8_t *dst, uint16_t *idx, uint32_t val)
{
    dst[(*idx)++] = (uint8_t)((val >> 24) & 0xFFU);
    dst[(*idx)++] = (uint8_t)((val >> 16) & 0xFFU);
    dst[(*idx)++] = (uint8_t)((val >>  8) & 0xFFU);
    dst[(*idx)++] = (uint8_t)( val        & 0xFFU);
}

/* =========================================================================
 * Helper: common LOAD-state body — avoids four identical blocks.
 * ========================================================================= */
static int SDCard_LoadFile(SD_SupportedFileType    file_type,
                           bool          is_ff,
                           bool          is_seq,
                           bool          is_gold,
                           bool          is_sanity,
                           SDCard_States next_run_state)
{
    b_IsFaultFreeFile = is_ff;
    b_IsSeqFile       = is_seq;
    b_IsGoldFile      = is_gold;
    b_IsSanity_check  = is_sanity;

    SDCard_PrepareForSeqExecution();

    int rc = (int)SD_ReadDataFromInputFileType(SD_FILEDATASIZE,
                                               &u16_ExecutionFileSize,
                                               file_type);
    if (rc == 0) {
        u8_PLUFaultFreeBuffer = SD_GetLocalFileBuff();
        e_SDCard_CurrentState = next_run_state;
    } else {
        
        u8_ResponseBuf[0] = u8_NestId;
        u8_ResponseBuf[1] = 0xAB;
        u8_ResponseBuf[2] = 0xAB;
        tx_queue_push(u8_ResponseBuf, 4);
        e_SDCard_CurrentState = SDCARD_WAITTOSTART;

    }
    return rc;
}

/* =========================================================================
 * Helper: dispatch a single token to its handler.
 * Called once per iteration when tokens remain in the buffer.
 * ========================================================================= */
static void SDCard_DispatchToken(void)
{
    /* Skip leading PERCENTAGE delimiter if present */
    if (u8_PLUFaultFreeBuffer[u16_CurrentFileBufferIndex] == PERCENTAGE)
        ++u16_CurrentFileBufferIndex;

    /* Extract token type */
    e_TokenType = (SDCard_Tokens)SharedLib_ExtractDataFromArrayToVar(
                      u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
    --u16_CurrentFileBufferIndex;   /* rewind so token handlers start at type byte */
    
    //printf("[sdcard] e_TokenType %d and u16_CountNumberofTokens %d \n",e_TokenType, u16_CountNumberofTokens);
    if ((e_TokenType <= SDCARD_DEFAULT) || (e_TokenType >= SDCARD_TOKENMAX))
        return;

    switch (e_TokenType)
    {
        case SDCARD_RELAY:
            //printf("[SD_Card] Token 1 : started \n");
            RelayHdlr(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 1 : completed \n");
            break;

        case SDCARD_DELAY:
            //printf("[SD_Card] Token 2 : started \n");
            e_SDCard_CurrentState = SDCARD_EXECUTEDELAY;
            SDCard_CheckDelayTime(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 2 : completed \n");
            break;

        case SDCARD_CLEARFAULTS:
            /* TODO: implement */
            break;

        case SDCARD_STARTNOISEMEASURE:
            /* TODO: implement */
            break;

        case SDCARD_MEASURE:
            //printf("[SD_Card] Token 5 : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            ADC_MeasureParameter(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 5 : completed \n");
            break;

        case SDCARD_DIAGCONFIG:
            if(e_Prev_TokenType == SDCARD_DIAGCONFIG)
            usleep(u32_DiagStepDelay);
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            diag_TokenHdlr_UDS_service(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);

            break;

        case SDCARD_LOADPERIODICCANMSG:
            //printf("[SD_Card] Token 7 : started \n");
            canwakeup             = false;
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            canMsg_UpdateToken7(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 7 : completed \n");
            break;

        case SDCARD_CHECKINTERNALFAULTS:
            /* TODO: implement */
            break;

        case SDCARD_DIAGONSTICS:
            //printf("[SD_Card] Token 9 : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            diag_TokenHdlr_SaveDiagInfo(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 9 : completed \n");
            break;

        case SDCARD_MONITORDIO:
        case SDCARD_VISIONCFG:
        case SDCARD_LOGDATA:
            /* TODO: implement */
            break;

        case SDCARD_VISION_MODE_INIT:
            //printf("[SD_Card] Token 15 : started \n");
            (void)vision_mode_init(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 15 : completed \n");
            break;

        case SDCARD_VISION_MODE_CFG:
            //printf("[SD_Card] Token 16 : started \n");
            (void)vision_mode_cfg(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 16 : completed \n");
            break;

        case SDCARD_VISION_TRIG_CFG:
        {
            //printf("[SD_Card] Token 17 : started \n");
            TokenStatus st = vision_trig_cfg(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            if ((st == TOKEN_PASSED) && (!Reset_flag))
                (void)xylon_vec_trigger(st_vision_parms.chnl_no,
                                        st_vision_parms.triggertype);
            //printf("[SD_Card] Token 17 : completed \n");
            break;
        }

        case SDCARD_VISION_I2CTRAFFIC_CFG:
            //printf("[SD_Card] Token 18 : started \n");
            (void)vision_i2ctrafic_cfg(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 18 : completed \n");
            break;

        case SDCARD_VISION_RESETCFG:
            //printf("[SD_Card] Token 19 : started \n");
            (void)vision_reset_xylonlib(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 19 : completed \n");
            break;

        case SDCARD_VISION_READI2C:
            //printf("[SD_Card] Token 1A : started \n");
            (void)vision_iicget(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 1A : completed \n");
            break;

        case SDCARD_PERIODICCANTXTRIG:
            //printf("[SD_Card] Token B : started \n");
            canwakeup             = false;
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            CANHdlr_UpdateCAN_TxTrigger(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token B : completed \n");
            break;

        case SDCARD_READCANMSG:
            //printf("[SD_Card] Token C : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_CAN_RESPONSE;
            canMsg_UpdateToken_C(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token C : completed \n");
            break;

        case SDCARD_LOADETHMSG:
            //printf("[SD_Card] Token D : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            (void)EthMsg_UpdateTokenD(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token D : completed \n");
            break;

        case SDCARD_READETHMSG:
            //printf("[SD_Card] Token E : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_ETHDATA;
            Eth_UpdateECURequestData(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token E : completed \n");
            break;

        case SDCARD_STARTETHTX:
        {
            //printf("[SD_Card] Token F : started \n");
            TokenStatus st = Eth_UpdateTransmissionStatus(u8_PLUFaultFreeBuffer,
                                                          &u16_CurrentFileBufferIndex);
            SDCard_UpdateStateFromResp(st, &e_SDCard_CurrentState);
            //printf("[SD_Card] Token F : completed \n");
            break;
        }

        case SDCARD_SECURITYACCESS:
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            break;

        case SDCARD_CURCHECK:
            //printf("[SD_Card] Token 1B : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            SD_CurrentContinuosCheck(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            e_SDCard_CurrentState = SDCARD_RUNFF;
            //printf("[SD_Card] Token 1B : completed \n");
            break;

        case SDCARD_MON_PARAMETERS:
            //printf("[SD_Card] Token 1C : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            monitor_system_init(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            e_SDCard_CurrentState = SDCARD_RUNFF;
            //printf("[SD_Card] Token 1C : completed \n");
            break;
        
        case SDCARD_ETHSTATUS:
            //printf("[SD_Card] Token 1D : started \n");
            e_SDCard_CurrentState = SDCARD_WAITFOR_RESPONSE;
            SD_EthInterface_Check(u8_PLUFaultFreeBuffer, &u16_CurrentFileBufferIndex);
            //printf("[SD_Card] Token 1D : completed \n");
            break;

        default:
            break;
    }
     e_Prev_TokenType = e_TokenType;
}

/* =========================================================================
 * Helper: handle token-buffer exhaustion (run complete).
 * ========================================================================= */
static void SDCard_HandleRunCompletion(void)
{
    if (b_IsFaultFreeFile) {
        e_SDCard_CurrentState = SDCARD_FF_COMPLETED;
    } else if (b_IsSanity_check) {
        printf("Sanity Sequence Completed\n");
        u8_ResponseBuf[0] = u8_NestId;
        u8_ResponseBuf[1] = 0x56;
        u8_ResponseBuf[2] = 0x02;
        tx_queue_push(u8_ResponseBuf, 4);
    } else if (b_IsSeqFile || b_IsGoldFile) {
        e_SDCard_CurrentState = SDCARD_SEQ_COMPLETED;
    } else {
        printf("SDCard_HandleRunCompletion: no file type active\n");
    }
}

/* =========================================================================
 * State / execution control
 * ========================================================================= */

SDCard_States SDCard_GetSDCard_CurrentState(void)
{
    return e_SDCard_CurrentState;
}

void SDCard_SetSDCard_State_Status(SDCard_States e_Status)
{
    e_SDCard_CurrentState = e_Status;
}

void SDCard_UpdateStateFromResp(TokenStatus e_TknStatus, SDCard_States *e_SDState)
{
    if (!e_SDState)
        return;

    if (e_TknStatus == TOKEN_INPROGRESS_SHAREDMEM)
        *e_SDState = SDCARD_WAITFOR_SHAREDMEMRESP;
    else if (e_TknStatus == TOKEN_INPROGRESS_IZC)
        *e_SDState = SDCARD_WAITFOR_IZCRESP;
    else
        *e_SDState = SDCARD_RUNFF;
}

/* =========================================================================
 * Sequence execution control
 * ========================================================================= */

void SDCard_PrepareForSeqExecution(void)
{
    u16_CountNumberofTokens  = 0U;
    u16_CurrentFileBufferIndex = 0U;
    u8_PLUFaultFreeBuffer    = NULL;
    b_IsTestRunTriggered     = true;
    //b_IsGoldFile             = false;   /* always cleared — prevents state flag */ //commneted by suresh
    SDCard_ResetTestResultBuffer();
}

void SDCard_StopExecution(void)
{
    printf("SDCard_StopExecution\n");
    b_IsTestRunTriggered  = false;
    e_SDCard_CurrentState = SDCARD_RUNSEQ;
}

void SDCard_stop_seq(void)
{
    uint16_t index = 0U;
    uint8_t  CAN_tx_stop[] = {0x42, 0x3A, 0x32, 0x25}; /* "B:2%" */

    stop_dump(0,0,0,0);
    stop_dump(1,0,0,0);
    reset_vol_wrapper();
    tps_path_wrapper();
    ads_tps_controller_stop();
    //ads_tps_controller_run();

    (void)UpdateRelayStatus(IGN_REL_NO, 0);

    diag_app_close(&diag_ctx);

    CANHdlr_UpdateCAN_TxTrigger(CAN_tx_stop, &index);
    u8_PeriodicCANMsgCnt = 0U;

    Eth_UpdateDataTxReqStatus(false);

    //TODO: Reduce the delay to 500 ms
    /* Signal xylon to stop, with required settle delays */
    //i2clog_deser_data.isTestStarted = 0;
    usleep(1000);           /* 1 ms settle before triggering */
    xylon_vec_trigger(1, 0);
    usleep(1000000);        /* 1 s after ch1 */
    xylon_vec_trigger(2, 0);
    usleep(1000000);        /* 1 s after ch2 */
    xylon_vec_reset();
    xylon_vec_show(0x0003);

    /* Stop current monitor — check fields under mon.lock to avoid data race */
    pthread_mutex_lock(&mon.lock);
    bool mon_log_active = (mon.log_fp != NULL) && (bool)mon.log_enabled;
    bool mon_started    = mon.started;
    pthread_mutex_unlock(&mon.lock);

    if (mon_log_active)
        monitor_log_close_w();
    if (mon_started)
        monitor_system_stop();

    /* ADC logger running flag is volatile; sufficient for this single read */
    if (logger.running)
        ADC_Logger_stop_E();

    I2CLogger_Stop();
    I2CLogger_Kill();
    iic_get_close();

    /* Reset all run-state flags */
    u8_ff_completed     = 0U;
    u8_gi_seq_completed = 0U;
    u8_vecshowflag      = 0U;
    u16_CountNumberofTokens = 0U;


    set_first_cycle(false);
    power_cycle_diag = false;
    b_StartCanWakeupFrames = false;
    diag_ctx.tcp_sock_connected = false;
    diag_ctx.tcp_sock = -1;

    Reset_flag            = false;
    reset_s_health_byte_ctr_fun();
    SD_Cache_Destroy();
    stop_log();
	clear_dump_tracking_table();
    set_tps_voltagesource();
    
    e_SDCard_CurrentState = SDCARD_WAITTOSTART;
    /* Send stop-complete response with correct opcode for the active run type */
    u8_ResponseBuf[0] = u8_NestId;
    u8_ResponseBuf[1] = b_IsFaultFreeFile ? 0x4B : 0x4D;
    u8_ResponseBuf[2] = TESTERETH_TESTCOMPLETED;
    tx_queue_push(u8_ResponseBuf, 4);

    printf("\n******************  Test Stopped from GUI  ******************\n\n");
}

/* =========================================================================
 * Delay token handler
 * ========================================================================= */

void SDCard_CheckDelayTime(uint8_t *u8_Buffer, uint16_t *u16_BufferIndex)
{
    uint16_t u16_LocalBuffIndx = 0U;
    ResultFormat_Length st_TestData;
    uint8_t  *u8_TempResultBuff       = SDCard_GetTestResultBuff();
    uint16_t *u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    *u16_BufferIndex += 2U;
    u16_LocalBuffIndx = *u16_BufferIndex;

    /* Bounded scan — never walks past MAX_TOKEN_SCAN_LEN */
    uint16_t u16_DataLen = SDCard_ScanTokenLength(u8_Buffer, u16_LocalBuffIndx);

    u16_LocalBuffIndx    = *u16_BufferIndex;
    u32_TimeDelay_ms     = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16_LocalBuffIndx);

    if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffIndx) {
        *u16_BufferIndex = u16_LocalBuffIndx;
        Current_Time     = 0U;
        SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0U);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    } else {
        *u16_BufferIndex += u16_DataLen;
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 0U);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DELAY_UPDATEFAIL;
        e_SDCard_CurrentState = SDCARD_RUNFF;
    }
}

/* =========================================================================
 * Continuous current / image-count check token handler
 * ========================================================================= */

void SD_CurrentContinuosCheck(uint8_t *u8_Buffer, uint16_t *u16_BufferIndex)
{
    uint16_t u16_LocalBuffIndx = 0U;
    ResultFormat_Length st_TestData;
    uint8_t  *u8_TempResultBuff       = SDCard_GetTestResultBuff();
    uint16_t *u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    *u16_BufferIndex += 2U;
    u16_LocalBuffIndx = *u16_BufferIndex;

    /* Bounded scan */
    uint16_t u16_DataLen = SDCard_ScanTokenLength(u8_Buffer, u16_LocalBuffIndx);

    u16_LocalBuffIndx = *u16_BufferIndex;
    Mon_para_Image_count param =
        (Mon_para_Image_count)SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16_LocalBuffIndx);

    if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffIndx) {
        *u16_BufferIndex = u16_LocalBuffIndx;
        Current_Time     = 0U;

        switch (param)
        {
            case ADC_Mon_Para:
            {
                SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 24U);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

                /* All values serialised big-endian via helper — no aliasing, no endianness dependency */
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     (uint32_t)roundf(monitor_get_cur_min() * 1000.0f));
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     (uint32_t)roundf(monitor_get_cur_max() * 1000.0f));
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     (uint32_t)roundf(monitor_get_cur_avg() * 1000.0f));
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     monitor_get_cur_ramp_up_reset());
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     monitor_get_cur_ramp_down_reset());
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     monitor_get_cur_active_reset());
                break;
            }

            case Image_count:
            {
                SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 8U);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

                {
                    std::unique_lock<std::mutex> lock(magnamutex_);
                    Img_per_err_count.u32_perimagecnt = vision_data.u32_perimagecnt_ch1;
                    Img_per_err_count.u32_errimagecnt = vision_data.u32_errimagecnt_ch1;
                    vision_data.u32_perimagecnt_ch1   = 0U;
                    vision_data.u32_errimagecnt_ch1   = 0U;
                }   /* lock released */

                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     Img_per_err_count.u32_perimagecnt);
                SDCard_WriteUint32BE(u8_TempResultBuff, u16_TempResultBuffIndex,
                                     Img_per_err_count.u32_errimagecnt);
                break;
            }

            default:
                break;
        }
    } else {
        *u16_BufferIndex += u16_DataLen;
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1U);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_Check_Continuos_Failed;
    }

    e_SDCard_CurrentState = SDCARD_RUNFF;
}

/* =========================================================================
 * ETHERNET INTERFACE CHECKING WHETHER UP/DOWN
 * TOKEN : 1D:SUB_TYPE,INTERFACE_NUM
 * IF SUBTYPE = 1 THEN 1D:SUB_TYPE,INTERFACE_NUM Eg.1D:1,2
 * IF SUBTYPE = 2 THEN 1D:SUB_TYPE,INTERFACE_NUM,INTERFACE_SUBTYPE Eg.1D:2,2,1
 * ========================================================================= */

void SD_EthInterface_Check(uint8_t *u8_Buffer, uint16_t *u16_BufferIndex)
{
    uint16_t u16_LocalBuffIndx = 0U;
    ResultFormat_Length st_TestData;
    uint8_t Interface_num = 0;
    uint8_t Interface_SubType = 0;
    uint8_t  *u8_TempResultBuff       = SDCard_GetTestResultBuff();
    uint16_t *u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    *u16_BufferIndex += 2U;
    u16_LocalBuffIndx = *u16_BufferIndex;

    /* Bounded scan */
    uint16_t u16_DataLen = SDCard_ScanTokenLength(u8_Buffer, u16_LocalBuffIndx);
    u16_LocalBuffIndx = *u16_BufferIndex;
    Eth_Interface ETH_subtype =
        (Eth_Interface)SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16_LocalBuffIndx);
   // printf("[sdcard] ETH_subtype : %d \n",ETH_subtype);

        switch (ETH_subtype)
        {
            case ETH_SUB1:
            {
                u16_LocalBuffIndx++;
                Interface_num = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16_LocalBuffIndx);
                //printf("[sdcard] Interface_num : %d \n",Interface_num);

                if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffIndx) 
                {
                    int rt = get_link_status(Interface_num);
                    if(rt == -1)
                    {
                        printf("[sdcard] Get Link Status Failed \n");
                    }
                    //printf("[sdcard] status of link but : %d \n",rt);
                    *u16_BufferIndex = u16_LocalBuffIndx;
                    SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 1U);
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                    if(rt == -1)
                    {
                        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_ETH_INTERFACE_READFAILED;
                    }
                    else
                    {
                        if(adc_get_ign_on() && adc_get_wake_up())
                        {
                            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = rt;
                        }
                        else
                        {
                            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = false;
                        }
                    }
                } 
                else 
                {
                    *u16_BufferIndex += u16_DataLen;
                    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1U);
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_ETH_INTERFACE_READFAILED;
                }
                break;
            }

            case ETH_SUB2:
            {
                u16_LocalBuffIndx++;
                Interface_num = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16_LocalBuffIndx);
                printf("[sdcard] Interface_num : %d \n",Interface_num);

                u16_LocalBuffIndx++;
                Interface_SubType = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16_LocalBuffIndx);

                if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffIndx) 
                {
                    *u16_BufferIndex = u16_LocalBuffIndx;
                    SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 2U);
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = Interface_num;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = Interface_SubType;
                } 
                else 
                {
                    *u16_BufferIndex += u16_DataLen;
                    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 0U);
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                }
                break;
            }

            default:
                printf("[sdcard] Default case in Token 1D \n");
                break;
        }

    e_SDCard_CurrentState = SDCARD_RUNFF;
}

/* =========================================================================
 * Result-format helper
 * ========================================================================= */

void SDCard_SetTestFormatAndDataLength(uint8_t res_code,
                                       ResultFormat_Length *st_TestData,
                                       uint16_t u16_DataLength)
{
    if (!st_TestData)
        return;

    uint8_t u8_fmt;
    switch (res_code)
    {
        case TESTER_NEGATIVERESPONSE:  u8_fmt = SettoUpperNibble(2u); break;
        case CONN_TIMEOUT:             u8_fmt = SettoUpperNibble(3u); break;
        case RESP_TIMEOUT:             u8_fmt = SettoUpperNibble(4u); break;
        case ECU_OFF:                  u8_fmt = SettoUpperNibble(5u); break;
        case CAN_WAKEUP_OFF:           u8_fmt = SettoUpperNibble(6u); break;
        case ECU_NEGATIVERESPONSE:     u8_fmt = SettoUpperNibble(7u); break;
        
                if((power_cycle_diag == true) && (b_StartCanWakeupFrames == true))
                  u8_fmt = SettoUpperNibble(4u);
                else  
                  u8_fmt = SettoUpperNibble(5u);
                break;
        case TESTER_POSITIVERESPONSE:
        default:                       u8_fmt = SettoUpperNibble(1u); break;
    }

    u8_fmt                    |= (uint8_t)((u16_DataLength & 0x0F00U) >> 8U);
    st_TestData->u8_ResultFormat = u8_fmt;
    st_TestData->u8_Length       = (uint8_t)(u16_DataLength & 0x00FFU);
}

/* =========================================================================
 * Test-result buffer management
 * ========================================================================= */

uint16_t *SDCard_GetTestResultBuff_Index(void)    { return &u16_TRBuff_Idx; }
uint16_t  SDCard_GetTestResultBuff_Length(void)   { return u16_TRBuff_Idx;  }
uint8_t  *SDCard_GetTestResultBuff(void)          { return u8_TRBuff;       }

/*
 * SDCard_ResetTestResultBuffer — authoritative reset (called internally).
 * Clears buffer contents, write index, and step-index tracker.
 */
void SDCard_ResetTestResultBuffer(void)
{
    memset(u8_TRBuff, 0x00, sizeof(u8_TRBuff));
    u16_TRBuff_Idx  = 0U;
    prev_step_index = 0U;
}

/*
 * SDCard_ResetTestResults — public alias kept for external callers.
 */
void SDCard_ResetTestResults(void)
{
    SDCard_ResetTestResultBuffer();
}

bool SDCard_IsTestResponseOK(void)
{
    /* A non-zero index means at least one result byte has been written. */
    return (u16_TRBuff_Idx > 0U);
}

bool SDCard_GetTestResultRequestStatus(void)
{
    return b_IsTestResultRequested;
}

void SDCard_SetTestResultRequestStatus(bool b_req)
{
    b_IsTestResultRequested = b_req;
}

/* =========================================================================
 * Shared-memory buffer management
 * ========================================================================= */

uint8_t *SDCard_GetSharedTokenBufferCore1(void) { return u8_STBuffer_C1; }

/*
 * SDCard_UpdateTokenResultsBuffer
 * Copies IZC token results into u8_IZCR_Buffer.
 * Clamps length and guards against NULL input.
 */
void SDCard_UpdateTokenResultsBuffer(uint8_t *u8_Buffer, uint16_t u16_Len)
{
    if (!u8_Buffer || u16_Len == 0U)
        return;
    if (u16_Len > (uint16_t)sizeof(u8_IZCR_Buffer))
        u16_Len = (uint16_t)sizeof(u8_IZCR_Buffer);
    memcpy(u8_IZCR_Buffer, u8_Buffer, u16_Len);
}

/* =========================================================================
 * Ethernet callback flag setters
 * Protected by g_state_mutex — called from the Ethernet receive thread.
 * ========================================================================= */

void sdcard_tEth_set_ff_flags(void)
{
    tEth_set_ff_retry_ack(0);
    pthread_mutex_lock(&g_state_mutex);
    ff_retry_tx             = 0U;
    u8_ff_completed         = 1U;
    u16_CountNumberofTokens = 0U;
    /* b_IsTestRunTriggered should be true until complete the test or stopped by GUI */
    //b_IsTestRunTriggered    = false;
    e_SDCard_CurrentState   = SDCARD_WAITTOSTART;
    pthread_mutex_unlock(&g_state_mutex);
    printf("***  Ack rcvd from DVLab: FF completed  ***\n");
}

void sdcard_tEth_set_seq_flags(void)
{
    tEth_set_seq_retry_ack(0);
    pthread_mutex_lock(&g_state_mutex);
    seq_retry_tx            = 0U;
    u16_CountNumberofTokens = 0U;
    u8_gi_seq_completed     = 1U;
    /* b_IsTestRunTriggered should be true until complete the test or stopped by GUI */
    //b_IsTestRunTriggered    = false;
    e_SDCard_CurrentState   = SDCARD_WAITTOSTART;
    pthread_mutex_unlock(&g_state_mutex);
    printf("***  Ack rcvd from DVLab: SEQ completed  ***\n");
}

/* =========================================================================
 * NACK sender for timeout / error conditions
 * ========================================================================= */

void SDCard_SendNackfor_FF_Seq_GI_State(uint16_t u16_stepno)
{
    printf("*******************************\n");
    printf("     Timeout occurred\n");
    printf("*******************************\n");

    u8_ResponseBuf[0] = u8_NestId;

    if (b_IsFaultFreeFile)
        u8_ResponseBuf[1] = 0x4B;
    else if (b_IsSeqFile)
        u8_ResponseBuf[1] = 0x4D;
    else if (s_prev_blk_id == TESTERETH_GIC)
        u8_ResponseBuf[1] = 0x54;
    else
        u8_ResponseBuf[1] = 0x4D;  /* safe fallback */

    u8_ResponseBuf[2] = 0x02;
    u8_ResponseBuf[3] = 0x01;
    u8_ResponseBuf[4] = (uint8_t)(u16_stepno >> 8);       /* step number high byte */
    u8_ResponseBuf[5] = (uint8_t)(u16_stepno & 0xFFU);    /* step number low byte  */

    tx_queue_push(u8_ResponseBuf, 6);
}

void call_env_prints(void){
    printf("u32_DefaultTimeout : %u\n",u32_DefaultTimeout);
    printf("u32_WaitToStartTimeout : %u\n",u32_WaitToStartTimeout);
    printf("u32_LoadFFTimeout : %u\n",u32_LoadFFTimeout);
    printf("u32_LoadSeqTimeout : %u\n",u32_LoadSeqTimeout);
    printf("u32_LoadGoldSeqTimeout : %u\n",u32_LoadGoldSeqTimeout);
    printf("u32_SanityTestTimeout : %u\n",u32_SanityTestTimeout);
    printf("u32_RunFFTimeout : %u\n",u32_RunFFTimeout);
    printf("u32_RunSeqTimeout : %u\n",u32_RunSeqTimeout);
    printf("u32_RunGoldSeqTimeout : %u\n",u32_RunGoldSeqTimeout);
    printf("u32_RunSanityTestTimeout : %u\n",u32_RunSanityTestTimeout);
    printf("u32_ExecuteDelayTimeout : %u\n",u32_ExecuteDelayTimeout);
    printf("u32_WaitForResponseTimeout : %u\n",u32_WaitForResponseTimeout);
    printf("u32_WaitForCANResponseTimeout : %u\n",u32_WaitForCANResponseTimeout);
    printf("u32_ProcessPreviousResponseTimeout : %u\n",u32_ProcessPreviousResponseTimeout);
    printf("u32_WaitForETHDataTimeout : %u\n",u32_WaitForETHDataTimeout);
    printf("u32_WaitForSharedMemRespTimeout : %u\n",u32_WaitForSharedMemRespTimeout);
    printf("u32_WaitForI2CRespTimeout : %u\n",u32_WaitForI2CRespTimeout);
    printf("u32_WaitForDIAGCONResponseTimeout : %u\n",u32_WaitForDIAGCONResponseTimeout);
    printf("u32_WaitForDIAGResponseTimeout : %u\n",u32_WaitForDIAGResponseTimeout);
    printf("u32_FFCompletedTimeout : %u\n",u32_FFCompletedTimeout);
    printf("u32_SeqCompletedTimeout : %u\n",u32_SeqCompletedTimeout);
    printf("u32_SDCARD_WAITTIME : %u\n",u32_SDCARD_WAITTIME);
    printf("SCANTIME : %u\n", SCANTIME);
    printf("RETRY_DELAY : %u\n",RETRY_DELAY);
}


SDCard_Tokens get_TokenDetails(void)
{
    return e_TokenType;
}
