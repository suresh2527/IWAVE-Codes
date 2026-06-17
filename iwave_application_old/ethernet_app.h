/*
 * Ethernet_app.h
 *
 *  Created on: Jun 15, 2020
 *      Author: srinivasa.santosh
 */

#ifndef SRC_ETHERNET_APP_H_
#define SRC_ETHERNET_APP_H_
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdlib.h>
#include <stdint.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/types.h>
#include <semaphore.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>

#include "plusock.h"
#include "common.h"
#include "sd.h"
#include "sdcard.h"
#include "sharedlib.h"
#include "intersoc.h"
#include "EthChannelDef.h"



//#define ETH_TESTERRUNTIMECFG_EN
#define ETHER_ENABLE_STATICMACADDR  1

#define ETH_COREADDRPOS          6

#define ETH_PLU_ETHER_MACADDRSIZE   6

#define ETH_PLU_ETHER_ZUMACADDRPOS  5

#define ETH_PLU_ETHER_IPADDRSIZE    4

//#define ETH_AXICHANNELS_MAX         1
//#define ETH_AXICHANNELS_MAX         5
#define ETH_AXICHANNELS_MAX         6

#define ETH_CHANNELPERZU            6

#define ETH_CHANNELMAX              8

#define ETH_PERIODICMSGPERCH        5

#define ETH_MAXDESTADDPERCH        	3// -July 12 th2024

#define ETH_TOTALMSGCNTMAX          ETH_AXICHANNELS_MAX * ETH_PERIODICMSGPERCH

#define ETH_MAXTIMEPERIOD_MS        10

#define ETH_PLU_START_DATATX        0x01

#define ETH_PLU_STOP_DATATX         0x02

#define ETH_PLU_ETHER_CONFIG        0x03

#define ETH_PLU_IPERF_NEST_TO_NEST_CONFIG        0x04

#define ETH_PLU_IPERF_NEST_TO_ECU_CONFIG         0x05

#define START_ETHDUMP				0x06

#define STOP_ETHDUMP				0x07

#define ETH_IP_MASK                 0x00FFFFFF

#define ETH_TOKENTYPEINDEXLEN       3   // Which has token ID, ':' and '%'

#define ETH_TRIGGERTOKENLEN         4   // Example format is F:0%

#define ETH_VLAN_IDMASK             0x0FFF

#define ETH_VLAN_PRIORITY_POS       13

#define MAX_THREADS_ETH				6 //-July 12 th2024

#define ETHERNET_MAXRESPONSE_TIME   20//200 // TODO Santosh - Verify

// Macro to indicate PDU data start  byte position
#define ETH_PDU_DATASTARTBYTEPOS      	8

#define ETH_MAX_PDU_ID      			3

#define ETH_MAX_DESTINATION 			3

#define ONE_MILLI_SEC					1000000

#define ONE_SEC							1

#define MAX_ETH_SIZE					1420 //Aug 7th Anand B
//#define MAX_ETH_SIZE					100

#define MAX_RETRIES						(10u)

#define IP_ADDRESS_ARRAYSIZE          (15)


/* our Eth timer notification signal  */
#define TIMER_SIG SIGRTMAX     

typedef union sigval Eth_SignalVal_Union;

typedef void (*Eth_ThreadFuncPtr)(Eth_SignalVal_Union);

typedef struct sigevent Eth_SigEvent_Struct;

typedef struct itimerspec Eth_TimerInit_Struct;

typedef float float32_t;

typedef double float64_t;

/*Socket data structures*/
typedef struct sockaddr SOCKADDR;

typedef struct sockaddr_in SOCKADDR_IN;

typedef uint32_t SOCKET;

/**
 * @brief: Enum to indicate Ethernet type
 */
typedef enum EthernetFailType
{
	ETHHDLR_NEGATIVERESPONSESID = 0x7F,
	ETHERNET_RX_ERROR = 0xF1,
	ETHERNET_RX_TIMEOUT = 0xF2,
}EthernetFailType;

typedef enum EthernetType
{
	ETHERNET_UDP = 0,
	ETHERNET_TCP,
	ETHERNET_PTP,
	ETHERNET_MAXTYPE
}EthernetType;

/**
 * @brief: Enum to indicate Ethernet type
 */
typedef enum EthChannelProtocol//EthernetType
{
	ETHERNET_UDP_FPM = 0,
	ETHERNET_TCP_FPM,
	ETHERNET_PTP_FPM,
	ETHERNET_MAXTYPE_FPM
}EthChannelProtocol;//EthernetType


/**
 * @brief: Enum to indicate Ethernet Mode
 */
typedef enum EthernetMode
{
	ETHERNET_CLIENTMODE = 0,
	ETHERNET_SERVERMODE,
	ETHERNET_MAXMODE
}EthernetMode;

/**
 * @brief: Enum to indicate Ethernet Mode
 */
typedef enum EthernetZU
{
	ETHERNET_BASE = 1,
	ETHERNET_MEDIUM,
	ETHERNET_HIGH
}EthernetZU;

/**
 * @brief: Enum for Ethernet channel number.
 */
typedef enum ETH_IperfChannelNumber
{

	ETHERNET_IPERF_CHANNEL0 = 0,
	ETHERNET_IPERF_CHANNEL1,
	ETHERNET_IPERF_CHANNEL2,
	ETHERNET_IPERF_CHANNEL3,
	ETHERNET_IPERF_CHANNEL4,
	ETHERNET_IPERF_CHANNEL5,
	ETHERNET_IPERF_CHANNEL6,
	ETHERNET_IPERF_CHANNEL7,
	ETHERNET_IPERF_CHANNEL_MAX
}ETH_IperfChannelNumber;

/**
 * @brief: Enum for Ethernet channel number.
 */
typedef enum ETH_ChannelNumber
{
	ETHERNET_CHANNEL0 = 0,
	ETHERNET_CHANNEL1,
	ETHERNET_CHANNEL2,
	ETHERNET_CHANNEL3,
	ETHERNET_CHANNEL4 ,
	ETHERNET_CHANNEL5,
	ETHERNET_CHANNEL_MAX
}ETH_ChannelNumber;


/**
 * @brief: Enum for Ethernet channel number.
 */
typedef enum ETH_DestNumber
{
	ETHERNET_FIRST_DEST = 0,
	ETHERNET_SECOND_DEST,
	ETHERNET_THIRD_DEST,
	ETHERNET_DEST_MAX
}ETH_DestNumber;

/**
 * @brief: Enum to indicate Ethernet CRC & COUNTER Mode enable status
 */
typedef enum Eth_CRC_Counter_Modes
{
	ETHERNET_DISABLEALL = 0,
	ETHERNET_ONLYCRC_EN,
	ETHERNET_ONLYCOUNTER_EN,
	ETHERNET_BOTHCRCCOUNTER_EN
}Eth_CRC_Counter_Modes;


typedef enum SeqManager
{
	Seq_Manager_IDLE = 1,
	Seq_Manager_START_CAPTURE_ETH_PACKET = 2,
	Seq_Manager_EXTRACT_DATA = 3
}SeqManager;


#define ETH_TESTERPROTOCOL   ETHERNET_UDP
#define ETH_TESTERMODE       ETHERNET_CLIENTMODE


/**
 * @brief: Structure to store Ethernet transmission data and source and destination IP/Port numbers
 */
typedef struct ETH_Message_Struct
{
	bool   b_IsDataReadyToTx;
	bool   b_IsCRCcheckEnabled;
	bool   b_IsCRCUpdated;
	bool   b_IsCounterEnabled;
	bool   b_IsCounterUpdated;
	uint8_t  u8_CounterLength;
	uint8_t  u8_Payload[ETH_DATALEN_MAX];
	uint16_t u16_CRC_StartBitPos;
	uint16_t u16_DataLength;
	uint16_t u16_Periodicity;
	uint16_t u16_PeriodicityCtr;
	uint16_t u16_CounterStartBitPos;
	uint32_t u32_MinCount;
	uint32_t u32_MaxCount;
	uint32_t u32_CurrentCounterValue;
	uint32_t u32_CounterStepIncrement;
	CRC_Polynomial  e_CRC_Type;
}ETH_Message_Struct;

#if 1
typedef enum ETHHdlr_ByteOrder{
	ETHHDLR_INTEL = 0,
	ETHHDLR_MOTOROAL,
}ETHHdlr_ByteOrder;
#endif 
/**
 * @brief: Structure to store one time Ethernet data transmission and reception data and source and destination IP/Port numbers
 */
typedef struct ETH_ReadECU_MessageStruct
{
	bool    b_IsNewTokenRequested;
	uint32_t ip4_DestIPAddr;
	uint16_t u16_DestPort;
	uint8_t  u8_ChannelNumber;
	uint8_t  u8_PDU_IDLength;
	uint8_t  u8_rawrequired;
	uint16_t u16_RxDataLength;
	uint16_t u16_StartBItPos;
	uint16_t u16_PDU_IDStartBytePos;
	uint16_t u16_PDU_DataStartBytePos;
	uint16_t u16_PDU_DataLength;
	uint32_t u32_PDU_ID;
	ETHHdlr_ByteOrder e_ByteOrder;
}ETH_ReadECU_MessageStruct;

#if 1
/**
* @brief Structure to hold destination ip and port numbers details
*/
typedef struct ETH_Channel_Struct
{
	uint8_t u8_MacAddress[ETH_PLU_ETHER_MACADDRSIZE];
	uint16_t u16_PortNum;
	uint8_t ip4_IPAddr[IP_ADDRESS_ARRAYSIZE];
	uint32_t ip4_GateWay;
	uint32_t ip4_NetMask;
}ETH_Channel_Struct;


// TODO check for class , subnet and gateway
/**
* @brief Structure to store Source channel details and Ethernet protocol type as TCP/UDP
*/
typedef struct ETH_SrcChannel_Struct
{
	bool  b_IsEthernetConfigured;
	EthernetType e_TypeOfProtocol;
	EthernetMode e_ModeOfEhternet;
	ETH_Channel_Struct st_SrcChannelCfg;
	uint8_t u8_IsVlanTagPresent;
	uint8_t  u8_VLAN_Prio;
	uint16_t u16_VLAN_ID;
}ETH_SrcChannel_Struct; // //__attribute__((packed)); Check if required as we are passing the structure


/**
* @brief Structure to hold destination channel details
*/
typedef struct ETH_DstChannel_Struct
{
	bool  b_IsPeriodicData;
	uint8_t u8_PayloadCount;
	uint8_t u8_DestCount;
	/* Added By Anand 3 members */
	uint8_t u8_IsPDUPresent;
	uint8_t u8_PDUID_Length;
	uint16_t u16_PDU_DataLength;
	ETH_Channel_Struct st_DstChannelCfg;
	ETH_Message_Struct st_PayloadCfg[ETH_MAX_PDU_ID];
	//ETH_Message_Struct st_PayloadCfg;
}ETH_DstChannel_Struct;
#endif 

/* GM FPM Logi bricks Based Eth structure */
typedef struct ETH_Channel_Struct_FPM {

	EthChannelProtocolE e_TypeOfProtocol;
	EthernetMode e_ModeOfEhternet;
	uint16_t u16_local_PortNum;
	uint8_t local_IPAddr[4];
	
	uint8_t u8_IsVlanTagPresent;
	uint8_t  u8_VLAN_Prio;
	uint16_t u16_VLAN_ID;
	
	uint16_t u16_remote_portNum;
	uint8_t remote_IPAddr[4];
	
	uint8_t u8_IsPDUPresent;
	uint8_t u8_PDUID_Start_byte;
	uint16_t u16_PDUID_Length;
	uint8_t u8_PDU_Data_Start_byte;
	uint16_t u16_PDU_DataLength;
	
	ETH_Message_Struct st_PayloadCfg;
 
} ETH_Channel_Struct_FPM;



/**
* @brief: Structure to store Server/Client mode and Ethernet protocol type as TCP/UDP
*/
typedef struct ETH_PacketCfgStruct
{
	bool b_IsEthernetConfigured; // TODO
	bool  b_IsPeriodicData;
	bool b_IsNewDataReceived;
	uint8_t u8_DestAddressCount;
	uint8_t  u8_RxPayload[ETH_DATALEN_MAX];
	bool b_Capture;
	uint16_t u16_RxDataLength;
	ETH_SrcChannel_Struct st_SrcChannelCfg;
	ETH_DstChannel_Struct st_SelDstChannel;
}ETH_PacketCfgStruct;

#if 0

/**
* @brief Structure to hold destination ip and port numbers details
*/
typedef struct ETH_IperfNestToNest_Struct
{
	uint8_t u8_ServerChannelNum;
	uint8_t u8_ClientChannelNum;
}ETH_IperfNestToNest_Struct;

/**
* @brief Structure to hold destination ip and port numbers details
*/
//typedef struct __attribute__((packed)) ETH_IperfNestToECU_Struct

typedef struct ETH_IperfNestToECU_Struct
{
	uint8_t u8_NestChannelNum;
	EthernetMode e_ModeOfEhternet;
	ETH_SrcChannel_Struct st_SrcChannelCfg;
	uint32_t ip4_IPAddr;
}ETH_IperfNestToECU_Struct; //__attribute__((packed)); Check if required as we are passing the structure


typedef struct ETH_Check_Message_Struct
{
	bool  b_IsNewRequestSet;
	uint16_t u16_StartBit;
	uint16_t u16_Length;
	uint16_t u16_StartByte;
	uint16_t u16_EndByte;
}ETH_Check_Message_Struct;
#endif

/*Socket Configuration Structure */
typedef struct
{
	SOCKET sock;
	SOCKADDR_IN Client;
	SOCKADDR_IN Server;
	socklen_t slen;
	int32_t portNum;
	int32_t ipAddr;/*LDRA_INSPECTED 67 X*/
}SockCfg;

typedef enum
{
	SOCK_OK = 0,
	SOCK_CREATION_FAILURE = -1,
	SOCK_REINIT_FAILURE = -2,
	SOCK_INVALID_PARAMETER = -3,
	SOCK_BINDERROR = -4,
	SOCK_CONNECTION_FAILURE = -5,

}Sock_ErrorCodes;


int32_t Eth_CreateandInitializeSocket(SockCfg *sockCfg,ETH_PacketCfgStruct *st_EtherConfigPtr);

int32_t Eth_ReInitializeSocket(SockCfg *sockCfg);

void Eth_CloseConnection(SockCfg *sockCfg);

void Eth_SockOpts(SockCfg *sockCfg, int32_t flag, int32_t value);

int32_t Eth_UDP_Recieve(SockCfg *sockCfg, void *pBuf, uint32_t len);

int32_t Eth_UDP_Send(SockCfg *sockCfg, void *pBuf, uint32_t len);

TokenStatus Eth_ConfigureEthernetMode( uint8_t *u8_Buffer, uint16_t *u16_SDC_RAMBufIndex );

TokenStatus Eth_UpdateDataTxReqStatus(bool b_Status);

void Eth_ConfigureChannel(uint8_t u8_Channel, ETH_PacketCfgStruct *st_EtherConfigPtr);

//void Eth_ConfigureAxiChannel(uint8_t u8_AXI_Channel, ETH_PacketCfgStruct *st_EtherConfigPtr);

bool Eth_ValidateRxData( uint8_t *u8_RxData, uint16_t u16_DataLen, ETH_ReadECU_MessageStruct *st_PacketPtr);

ETH_PacketCfgStruct* Eth_GetChannelConfiguration(ETH_ChannelNumber e_Channel);

//ETH_CallBackConfigStruct* Eth_GetChannelCallBackConfig(ETH_ChannelNumber e_Channel, ETH_DestNumber e_DestNumber);

void Eth_HandleTxProc( void );

void Eth_ProcessRxData( void );

//void Eth_MonitorInputData( void );

void Eth_ClearPDUInfo( void );

TokenStatus Eth_UpdateMessage(uint8_t *Buf, uint16_t *u16_SDC_RAMBufIndex);

TokenStatus Eth_UpdateECURequestData(uint8_t *Buf, uint16_t *u16_SDC_RAMBufIndex);

TokenStatus Eth_UpdateTransmissionStatus(uint8_t *u8_Buf, uint16_t *u16_SDC_RAMBufIndex);

//err_t Eth_TxData(struct tcp_pcb *pcb_tcp, uint8_t *u8_DataBuff, uint16_t u16_DataLen);
uint16_t Eth_CopyRxTestData(uint8_t *u8_OutPutBufferPtr);

bool Eth_IsRequestedDataReceived( void );

bool Eth_IsRxDataErrorSet( void );

void Eth_ResetChannelData( uint8_t u8_ChannelNum );

bool Eth_IsNewDataReceived( uint8_t u8_ChannelNum );

void Eth_UpdateCounter(ETH_Message_Struct *st_EtherBuff);

void Eth_UpdateCRC(ETH_Message_Struct *st_EtherBuff);

void Eth_UpdateCRCandCounter( void );

void Eth_setTimernBase(uint8_t u8_cnt);

void Eth_setTimernMed(uint8_t u8_cnt);

void Eth_StartRxThreadsOnMed( uint8_t u8_ChannelNum );

void Eth_copyrevarr ( uint8_t * array, int cnt,uint8_t * reversedarr, \
	uint16_t *revarrcnt );

void Eth_StartRxThreadsOnBase( uint8_t u8_ChannelNum );
void Eth_StartTxThreadsOnBase( uint8_t u8_ChannelNum );
void Eth_StartTxThreadsOnMed( uint8_t u8_ChannelNum );
void Eth_ResponseHandler(void);
void uint32_to_u8_array(uint32_t value, uint8_t array[4]) ;


//static void  Eth_RxThreadCh0(void *pConfig);
//void * Eth_RxThreadCh1(void *pConfig);
//void * Eth_RxThreadCh2(void *pConfig);
//void * Eth_RxThreadCh3(void *pConfig);
//void * Eth_RxThreadCh4(void *pConfig);
// void * Eth_RxThreadCh5(void *pConfig);

// void * Eth_TxThreadCh0(void *pConfig);
//void * Eth_TxThreadCh1(void *pConfig);
//void * Eth_TxThreadCh2(void *pConfig);
//void * Eth_TxThreadCh3(void *pConfig);
//void * Eth_TxThreadCh4(void *pConfig);
// void * Eth_TxThreadCh5(void *pConfig);



void Eth_revbufcntent(uint8_t * array, uint8_t * reversedarr,\
           uint16_t * revarrcnt );
void Eth_cleartokenparms();
TokenStatus EthMsg_UpdateTokenD( uint8_t* u8_PLUFaultFreeBuffer, uint16_t * u16_CurrentFileBufferIndex );
TokenStatus EthMsg_UpdateTokenD_Subtype2(uint8_t *Buf, uint16_t *u16_SDC_RAMBufIndex);
TokenStatus EthMsg_UpdateTokenD_Subtype1(uint8_t *Buf, uint16_t *u16_SDC_RAMBufIndex);
#endif /* SRC_ETHERNET_APP_H_ */
