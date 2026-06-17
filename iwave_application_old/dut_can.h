//ADD error codes here
#ifndef APPLICATION_DUT_CAN__H_
#define APPLICATION_DUT_CAN__H
#pragma once
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include "sharedlib.h"
#include "sdcard.h"
#include "sd.h"
#include "adc.h"
 
#define CANHDLR_PERIODIC_CANMSGCNT_MAX           100
#define CANHDLR_CAN_RX_BUFFSIZE     			 4095
#define CANHDLR_DUT_FRAME_DATA_STARTPOS			0x00
#define Ext_Id_Mask 							0x1FFFFFFF
#define MAX_11_BIT_CAN_ID_VALUE						0x7FF
#define CANHDLR_START_CAN_PERIODIC_TX			0x01
#define CANHDLR_STOP_CAN_PERIODIC_TX			0x02
#define CANHDLR_START_CANDUMP					0x03
#define CANHDLR_STOP_CANDUMP					0x04
#define CANHDLR_START_WAKEUP_TX					0x05
#define CANHDLR_STOP_WAKEUP_TX					0x06
#define CANHDLR_MINIMUM_CAN_CHANNEL             0x01
#define CANHDLR_BASE_CAN_CHANNEL				0x06//0x01
#define CANHDLR_MEDIUM_CAN_CHANNEL				0x03
#define CANHDLR_HIGH_CAN_CHANNEL				0x02
#define CANHDLR_MAX_CAN_CHANNEL					0x04
#define CANHDLR_CAN_DATALEN_MAX					0x100
#define CANHDLR_CAN_TOKENTYPEINDEXLEN       	3   // Which has token ID, ':' and '%'
#define CANHDLR_PERIODIC_CANMSGCNT_MAX_ALL      (100*CANHDLR_MAX_CAN_CHANNEL)
#define CANHDLR_MAX_RETRY_COUNT					4 //wait for 4 retry of 1
#define CANHDLR_MAX_RESPONSE_WAITTIME			1000 // wait for 1 second

typedef enum CAN_CH
{
  CAN_CH0 = 0,
  CAN_CH1,
  CAN_CH2,
  CAN_CH3
};



struct canfd_channel 
{
    int sockfd;
    pthread_t thread;
    uint8_t ch_no;
    char can_interface[10];     
    bool read; // Flag to control the start/stop condition
    bool write;
    pthread_cond_t cond;
    pthread_mutex_t mutex;
};

typedef struct CANHdlr_TransmitMessage_Struct
{
	bool b_IsFD;
	bool b_IsExtended;
	uint8_t  u8_CANChannel;
	uint8_t  u8_DLC;
	uint32_t u32_RequestID;
	uint32_t u32_ResponseID;
	uint8_t u8_CANdata[64];
} CANHdlr_TransmitMessage_Struct;

typedef struct CANHdlr_WaitRetryCount_Struct
{
	uint16_t u16_Wait_Count;
	uint16_t u16_Retry_Count;
} CANHdlr_WaitRetryCount_Struct;

typedef enum CANHdlr_ByteOrder{
	CANHDLR_INTEL = 0,
	CANHDLR_MOTOROAL,
}CANHdlr_ByteOrder;

typedef enum CANHdlr_CANFrame_Type{
	CANHDLR_CAN_CLASSIC = 0,
	CANHDLR_CAN_FD
}CANHdlr_CANFrame_Type;

typedef enum CANHdlr_RX_MessageState{
	CANHDLR_RX_RESPONSEDEFAULT = 0,
	CANHDLR_RESPONSE_RECEIVED,
	CANHDLR_WAIT_FOR_RESPONSE,
}CANHdlr_RX_MessageState;

typedef enum CANHdlr_CRC_Counter_Modes
{
	CANHDLR_DISABLEALL = 0,
	CANHDLR_ONLYCRC_EN,
	CANHDLR_ONLYCOUNTER_EN,
	CANHDLR_BOTHCRCCOUNTER_EN
}CANHdlr_CRC_Counter_Modes;

typedef enum CANHdlr_FW_ErrorCode {
	CANHDLR_NEGATIVE_RESPONSE_FROM_DUT		= 0xD1,
	CANHDLR_TIMEOUT_FROM_DUT				= 0xD2,
}CANHdlr_FW_ErrorCode;

typedef enum CANHdlr_UDS_NRC{
	CANHDLR_NEGATIVERESPONSESID = 0x7F,
	CANHDLR_PENDINGRESPONSE 	= 0x78,

}CANHdlr_UDS_NRC;

typedef struct CANHdlr_CANMsgStruct{
	bool b_IsDiagRequestID;
	bool b_IsReadDIDToken;
	CANHdlr_TransmitMessage_Struct st_Transmit;
	CANHdlr_WaitRetryCount_Struct st_WaitRetryCount;
	uint16_t u16_DID_value;
	uint16_t u16_DID_StartReadByte;
	uint16_t u16_DID_EndReadByte;
	uint16_t u16_StartBit;
	uint16_t u16_SignalLen;
	uint16_t u16_TotalByteLen;
	uint32_t u32_MulFactor;
	CANHdlr_ByteOrder e_ByteOrder;
	CANHdlr_RX_MessageState e_RX_ResponseState;
}CANHdlr_CANMsgStruct;

typedef struct CANHdlr_PeriodicMsgStruct{
	bool b_IsCRCcheckEnabled;
	bool b_IsCRCUpdated;
	bool b_IsCounterEnabled;
	bool b_IsCounterUpdated;
	bool b_Iscanwakeup;
	uint8_t u8_CRC_Initial_Value;
	uint32_t u32_CounterStepIncrement;
	uint16_t u16_CRC_StartBitPos;
	uint8_t u8_CounterLength;
	uint16_t u16_Periodicity;
	uint16_t u16_PeriodicityCounter;
	uint16_t u16_CounterStartBitPos;
	uint32_t u32_MinCount;
	uint32_t u32_MaxCount;
	uint32_t u32_CurrentCounterValue;
	CANHdlr_CRC_Counter_Modes e_ConfigType;
	CRC_Polynomial  e_CRC_Type;
	CANHdlr_TransmitMessage_Struct st_Transmit;
} CANHdlr_PeriodicMsgStruct;

typedef enum CANHdlr_CANIDType {
	CANHDLR_CAN_FMT_STDID, /*!< Standard Format, 11 bits identifier */
	CANHDLR_CAN_FMT_EXTID  /*!< Extended Format, 29 bits identifier */
}CANHdlr_CANIDType;

uint8_t remove_duplicates(uint8_t arr[], uint8_t size) ;

int init_can_fd_socket(const char *can_interface) ;

void CAN_Write_Dut(CANHdlr_TransmitMessage_Struct *msg,struct canfd_channel *channel);

void CANHdlr_TransmitPeriodicCANMessage(struct canfd_channel *channel);

void Read_CAN(struct canfd_channel *channel);

void *canfd_thread(void *arg) ;

void destroy_all_threads(void);

void start_stop_threads(struct canfd_channel *channels,uint8_t tx_rx_channels[],uint8_t len,bool read,bool write);

void stop_all_threads(struct canfd_channel *channels) ;

void dutcaninit(uint8_t ch_no,uint8_t interface_no);

bool CANHdlr_IsCanMsgPresent(CANHdlr_PeriodicMsgStruct *st_CANMsgList, uint8_t u8_MsgCnt, CANHdlr_PeriodicMsgStruct *st_NewList);

TokenStatus canMsg_UpdateToken7( uint8_t* u8_PLUFaultFreeBuffer, uint16_t * u16_CurrentFileBufferIndex );

TokenStatus CANHDLR_CAN_CH_CONFIG( uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);

TokenStatus CANHdlr_UpdateMsgList ( uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex ,bool IsWakeup);

TokenStatus canMsg_UpdateToken_C( uint8_t* u8_PLUFaultFreeBuffer, uint16_t * u16_CurrentFileBufferIndex );

void CANHdlr_Write_CAN_Msg(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);

void CANHdlr_Read_CAN_Msg(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);

void CANHdlr_Read_Write_CAN_Msg(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);

void CANHdlr_ResponseHandler(void);

void CANHdlr_UpdateCAN_TxTrigger(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);

void CANHdlr_TimeOutFromDUT(void);

void CANHdlr_ResetRespHdlr(void);
void CANHdlr_UpdateCRCandCounter(void);
void CANHdlr_UpdateCounter(CANHdlr_PeriodicMsgStruct *st_CanBuff);
void CANHdlr_UpdateCRC(CANHdlr_PeriodicMsgStruct *st_CanBuff);
#endif

