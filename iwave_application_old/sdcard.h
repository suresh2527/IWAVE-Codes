/*
 * sdcard.h
 *
 *  Created on: Feb 17, 2020
 *      Author: srinivasa.santosh
 */

#ifndef APPLICATION_SDCARD_SDCARD_H_
#define APPLICATION_SDCARD_SDCARD_H_

#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
/**
 * @All Include should come here
 * @Begin
 */

/**
 * @End
 */

typedef struct Kernel_TimeDelayStruct
{
	uint32_t u32_CurrentTime;
}Kernel_TimeDelayStruct;

/**
 * @All Macros should come here
 * @Begin
 */

//#define WAITTIME (1000)  // WAITTIME IN MICROSECS
// #define SCANTIME ( (u32_SDCARD_WAITTIME)/ 1000 ) // SCANTIME in MILLSECS
// #define RETRY_DELAY (SCANTIME*1000) // 1000 millisecond
#define ON  1
#define OFF 0
#if 0
#ifndef true
#define true     ( 1 == 1 )             /* Boolean value for true  */
#endif

#ifndef false
#define false    ( 1 == 0 )             /* Boolean value for false */
#endif
#endif
//#define SDCARD_BACKSLASH_ASCII			0x5C
#define SDCARD_FILESIZE_MAX          	3000

/* AB Changed it to 1100 Bytes - A crash was seen in function SharedLib_ExtractDatafromArray 
   for E token ; Hence changed;
*/
//#define SDCARD_TESTRESULTSBUFFSIZE    	1100
//#define SDCARD_TESTRESULTSBUFFSIZE    100
#define SDCARD_TESTRESULTSBUFFSIZE    	50*1024

#define SM_TOKENIDINDEX               0
#define SM_TOKENDATAINDEX             1

#define SM_TOKENRESPINDEX             0
#define SM_TOKENRESPLENINDEX          1
#define SM_TOKENRESPDATAINDEX         2
#define SM_TOKEN_IZC_METADATA_LEN     0x2  

#define SM_TOKENHEADER                0xA0
#define SM_TOKEN_CONFIRMATION         0xB0
#define SM_TOKEN_POSITIVERESP         0x80
#define SM_TOKEN_RESP                 0x80


#define CONFIG_CAN_CHANNEL0			0
#define CONFIG_CAN_CHANNEL1			1
#define CONFIG_CAN_CHANNEL2			2

#define SYSTEM_MEMORY_1KB           1024
#define SYSTEM_MEMORY_1MB           (1024 * 1024)
#define ETH_DATALEN_MAX             16384//1024//((1024)*(1024)) //1024//96//64


#define SHAREDTOKEN_DATASIZE          1000   // Limit can extend to 2000
#define SHAREDTESTRESULTS_DATASIZE    5000//1500   // Limit can extend to 5000

#define TOKEN_IDOFFSET                2
#define TOKEN_TOKENENDOFFSET          2


#define SM_TOKENIDINDEX               0
#define SM_TOKENDATAINDEX             1

#define SM_TOKENRESPINDEX             0
#define SM_TOKENRESPLENINDEX          1
#define SM_TOKENRESPDATAINDEX         2

#define SM_TOKENHEADER                0xA0
#define SM_TOKEN_CONFIRMATION         0xB0
#define SM_TOKEN_POSITIVERESP         0x80
#define SM_TOKEN_RESP                 0x80

#define TESTERETH_TESTCOMPLETED     0x02

//extern bool g_StepTimeout_flag;
typedef enum TokenStatus
{
	TOKEN_FAILED = 0,
	TOKEN_INPROGRESS_SHAREDMEM,
	TOKEN_INPROGRESS_IZC,
	TOKEN_PASSED,
}TokenStatus;


typedef enum SDCard_States{
	SDCARD_WAITTOSTART = 0,
	SDCARD_LOADFF,
	SDCARD_LOADSEQ,
	SDCARD_LOADGOLDSEQ,
	SDCARD_SANITY_TEST,
	SDCARD_RUNFF,
	SDCARD_RUNSEQ,
	SDCARD_RUNGOLDSEQ,
	SDCARD_EXECUTEDELAY,
	SDCARD_WAITFOR_RESPONSE,
	SDCARD_WAITFOR_CAN_RESPONSE,
	SDCARD_PROCESS_PREVIOUSRESPONSE,
	//SDCARD_WAITFOR_MULTIFRAMERESP,
	SDCARD_WAITFOR_ETHDATA,
	SDCARD_WAITFOR_SHAREDMEMRESP,
	SDCARD_WAITFOR_IZCRESP,
	SDCARD_WAITFOR_DIAG_CON_RESPONSE,
	SDCARD_WAITFOR_DIAG_RESPONSE,
	SDCARD_RUN_SANITY_TEST,
	SDCARD_FF_COMPLETED,
	SDCARD_SEQ_COMPLETED,
	SDCARD_TIMEOUT,
	SDCARD_EXECUTE_TOKEN,
	SDCARD_MAXSTATE,
}SDCard_States;



typedef enum SDCard_Tokens {
	SDCARD_DEFAULT = 0x00,
	SDCARD_RELAY = 0x01,
	SDCARD_DELAY,
	SDCARD_CLEARFAULTS,
	SDCARD_STARTNOISEMEASURE,
	SDCARD_MEASURE,
	SDCARD_DIAGCONFIG,
	SDCARD_LOADPERIODICCANMSG,
	SDCARD_CHECKINTERNALFAULTS,
	SDCARD_DIAGONSTICS,
	SDCARD_VISIONCFG,//Token 0xA
	SDCARD_PERIODICCANTXTRIG,
	SDCARD_READCANMSG,
	SDCARD_LOADETHMSG,
	SDCARD_READETHMSG,
	SDCARD_STARTETHTX,
	SDCARD_CRC_CHECK,
	SDCARD_COUNTER_CHECK,
	SDCARD_SECURITYACCESS,
	SDCARD_MONITORDIO,
	SDCARD_LOGDATA,
	SDCARD_VISION_MODE_INIT,
	SDCARD_VISION_MODE_CFG,
	SDCARD_VISION_TRIG_CFG,
	SDCARD_VISION_I2CTRAFFIC_CFG,
	SDCARD_VISION_RESETCFG,
    SDCARD_VISION_READI2C,
	SDCARD_CURCHECK,
	SDCARD_MON_PARAMETERS,
	SDCARD_ETHSTATUS,
	SDCARD_TOKENMAX
}SDCard_Tokens;

typedef enum SDCard_Token_D_SubTypes
{
   // SDCARD_TOKEN_D_MAX_SRC_DST_CONFIG = 0x0,
	SDCARD_TOKEN_D_SRC_DST_CONFIG = 0x0,
	SDCARD_TOKEN_D_PAYLOAD_CONFIG = 0x1,
	SDCARD_TOKEN_D_MAX_CONFIG = 0x2,
}SDCard_Token_D_SubTypes;

typedef enum SDCard_Token_7_SubTypes
{
    SDCARD_TOKEN_7_CHANNEL_CONFIG = 0x0,
	SDCARD_TOKEN_7_PAYLOAD_CONFIG = 0x1,
	SDCARD_TOKEN_7_CANWAKEUP_CONFIG = 0x2,
	SDCARD_TOKEN_7_MAX_CONFIG = 0x3,
}SDCard_Token_7_SubTypes;

typedef enum SDCard_Token_C_SubTypes
{
    SDCARD_TOKEN_C_CAN_READ = 0x0,
	SDCARD_TOKEN_C_CAN_WRITE = 0x1,
	SDCARD_TOKEN_C_CAN_READ_WRIITE = 0x2,
	SDCARD_TOKEN_C_MAX_CONFIG = 0x3,
}SDCard_Token_C_SubTypes;

typedef enum Tester_ResponseType
{
    TESTER_POSITIVERESPONSE = 0,
    TESTER_NEGATIVERESPONSE,
    CONN_TIMEOUT,
    RESP_TIMEOUT,
    ECU_OFF,
    CAN_WAKEUP_OFF,
    ECU_NEGATIVERESPONSE
}Tester_ResponseType;

/**
 *
 */
typedef enum Tester_Module
{
	TESTERCANHDLR,
	CANHANDLER,
	SDCARD,
	RELAYHDLR,
}Tester_Module;


typedef enum Mon_para_Image_count
{
	ADC_Mon_Para = 1,
	Image_count
}Mon_para_Image_count;

typedef enum Eth_Interface
{
	ETH_SUB1 = 1,
	ETH_SUB2
}Eth_Interface;


typedef struct ResultFormat_Length
{
	uint8_t u8_ResultFormat;
	uint8_t u8_Length;
}ResultFormat_Length;

typedef struct SDCard_DIDReadStruct
{
	uint16_t u16_DID_value;
	uint16_t u16_DID_Prev_value;
	uint16_t u16_DID_StartReadByte;
	uint16_t u16_DID_EndReadByte;
}SDCard_DIDReadStruct;

typedef enum TokenErrorCode
{
	ERR_SECURITY_ACCESS_TOKENUPDATE_FAIL,
	ERR_SET_DIAG_TOKENUPDATE_FAIL,
	ERR_UPDATEPERIODICCANMESSAGE_TOKENUPDATE_FAIL,
	ERR_CAN_CHANNEL_CONFIG_FAIL,
	ERR_READDID_TOKENUPDATE_FAIL,
	ERR_CHECKCAN_TOKENUPDATE_FAIL,
	ERR_MEASURE_TOKENUPDATE_FAIL,
	ERR_CHECKFAULT_TOKENUPDATE_FAIL,
	ERR_CANTRIGGER_TOKENUPDATE_FAIL,
	ERR_CRC_UPDATEFAIL,
	ERR_COUNTER_UPDATEFAIL,
	ERR_TIMEOUT_FROM_ECU,
	ERR_LOADETHMSG_UPDATEFAIL,
	ERR_TOKEN_D_SUBTYPE1_UPDATEFAIL,
	ERR_TOKEN_D_SUBTYPE2_UPDATEFAIL,
	ERR_LOADETHMSG_EXCEEDED_MAX_DEST_COUNT,
	ERR_LOADETHMSG_EXCEEDED_MAX_PAYLOAD_COUNT,
	ERR_READETHMSG_UPDATEFAIL,
	ERR_STARTETHTX_UPDATEFAIL,
	ERR_TOKEN_F_UPDATEFAIL,
	ERR_RELAY_UPDATEFAIL,
	ERR_DIAG_CONFIG_UPDATE_FAIL,
	ERR_DIAG_UDS_SERVICE_FAIL,
	ERR_DIAG_UDS_SERVICE_ADDRESS_LENGTH_FAIL,
	ERR_DELAY_UPDATEFAIL,
	ERR_VISION_MODE_INIT_UPDATEFAIL,
  	ERR_VISION_MODE_CFG_UPDATEFAIL,
  	ERR_VISION_TRIG_CFG_UPDATEFAIL,
	ERR_VISION_I2CTRAFFIC_CFG_UPDATEFAIL,
	ERR_VISION_RESETCFG_UPDATEFAIL,
  	ERR_VISION_IICGET_UPDATEFAIL,
	ERR_CAN_DUMP,
	ERR_ETH_DUMP,
    ERR_Check_Continuos_Failed,
	ERR_ETH_INTERFACE_READFAILED
} TokenErrorCode;


/**
 *
 */
typedef enum Tester_ErrorCode
{
	TESTER_RESPONSE_OK,
	ERR_SDCARD_NOT_PRESENT,
	ERR_FUNCTION_NOT_SUPPORTED,
	ERR_SUB_FUNCTION_NOT_SUPPORTED,
	ERR_DIRECTORY_NOT_CREATED,
	ERR_FF_SEQ_FILE_WRITE_FAILED,
	ERR_FF_SEQ_FILE_READ_FAILED,
	ERR_GOLD_SEQ_FILE_READ_FAILED,
	ERR_SANITY_TEST_FAILED,
	ERR_DELETE_EXISTING_FILE_FAILED,
	ERR_REQ_OUT_OF_RANGE
}Tester_ErrorCode;

typedef struct Tester_Response
{
	Tester_ResponseType e_ResponseType;
	Tester_Module e_Module;
	Tester_ErrorCode e_ErrorCode;
	uint8_t u8_CANChannel;
	uint8_t u8_DLC;
	uint32_t u32_ResponseID ; 
}Tester_Response;

/**
 * @All function Prototypes should come here
 * @Begin#define ETH_DATALEN_MAX          ((1024)*(1024))//1024//96//64
 */
void Sdhndlr_Init();

void SDCard_Handler( void );

void SDCard_ParseToken(uint8_t *u8_DataBuffer);

void SDCard_CheckDelayTime(uint8_t* u8_Buffer, uint16_t *u16_BufferIndex);

SDCard_States SDCard_GetSDCard_CurrentState(void);

void SDCard_SetSDCard_State_Status(SDCard_States e_Status );

void SDCard_ResetTestResults( void );

bool SDCard_GetTestResultRequestStatus( void );

void SDCard_SetTestResultRequestStatus(bool b_TestResultRequest);

void SDCard_PrepareForSeqExecution(void);

void SDCard_SetTestFormatAndDataLength(uint8_t res_code,ResultFormat_Length *st_TestData, uint16_t u16_DataLength);

uint16_t* SDCard_GetTestResultBuff_Index(void);

uint16_t SDCard_GetTestResultBuff_Length(void);

uint8_t* SDCard_GetTestResultBuff(void);

uint8_t* SDCard_GetSharedTokenBufferCore1( void );

uint8_t* SDCard_GetSharedTestResultsBufferCore1( void );

void SDCard_UpdateStateFromResp(TokenStatus e_TknStatus, SDCard_States *e_SDState);

bool SDCard_IsTestResponseOK( void );

void SDCard_UpdateTokenResultsBuffer(uint8_t* u8_Buffer, uint16_t u16_Len);

uint8_t* SDCard_GetSharedTokenBufferCore2( void );

uint8_t* SDCard_GetSharedTestResultsBufferCore2( void );

uint8_t* SDCard_GetSharedTokenBufferCore3( void );

uint8_t* SDCard_GetSharedTestResultsBufferCore3( void );

void SDCard_ResetTestResultBuffer( void );

void SDCard_StopExecution(void);

void SDCard_stop_seq (void);

void SDCard_ParseTokenD(SDCard_Token_D_SubTypes TokenD_SubType,uint8_t* u8_PLUFaultFreeBuffer,
      uint16_t * u16_CurrentFileBufferIndex );

void SD_CurrentContinuosCheck(uint8_t* u8_Buffer, uint16_t* u16_BufferIndex);
void SD_EthInterface_Check(uint8_t *u8_Buffer, uint16_t *u16_BufferIndex);

void sdcard_set_seq_retry_tx(bool v);
void sdcard_set_ff_retry_tx(bool v);

bool sdcard_get_seq_retry_tx(void);
bool sdcard_get_ff_retry_tx(void);

void sdcard_set_seq_Current_Time(uint32_t v);
void sdcard_set_ff_Current_Time(uint32_t v);
void SDCard_SendNackfor_FF_Seq_GI_State(uint16_t u16_stepno);
void SDCardhndlr_Start(void);
void SDCardhndlr_Stop(void);
void call_env_prints(void);
SDCard_Tokens get_TokenDetails(void);
void *SDTimeout_Thread(void *arg);
// bool GetTimeoutFlag(void);
// bool SetTimeoutFlag(bool v);

#endif /* APPLICATION_SDCARD_SDCARD_H_ */
