#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <stdlib.h>
#include <stdint.h>
#include "Eth_testerapp.h"
#include "EthCmdApi.h"
#include "ethernet_app.h"
#include <semaphore.h>


static bool b_IsCheckMsgHandled = false, b_IsDataTxTriggered = false, b_IsRxDataErrorSet = false;

static ETH_ReadECU_MessageStruct st_ReadPacket;


static ETH_PacketCfgStruct st_EthPacket[ETH_CHANNELMAX]; // Allocated one extra byte as MAX will also has PS side Ethernet channel
ETH_Channel_Struct_FPM Eth_GMFPM_Channel[ETH_CHANNELMAX];
static bool DTknSubtype1,DTknSubtype2;

uint8_t u8_TesterEtherMacAddress[ETH_PLU_ETHER_MACADDRSIZE] = { 0x28, 0x07, 0x27, 0xA1, 0xE7, 0x00};

#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
static uint8_t u8_TxDataParcerBuf[ETH_DATALEN_MAX];
static uint8_t u8_RxDataParcerBuf[ETH_DATALEN_MAX];
/* TODO AnandB Check this out-Remove here  */
//static ComHdlr_TxRxComStatus e_ComStatus;
#endif

static uint8_t u8_TriggeredRxData[ETH_DATALEN_MAX];

static uint8_t u8_EthRspnsRcvdflag = 0;

static uint32_t u32_PrevPDU_ID = 0;

static uint8_t u8_PrevChNum = 0xFF; // Setting to max value to avoid conflicts with channel 0

extern uint8_t power_cycle ; // required for TCP Connecct -- Prabhu

EthChannelIdT pchannel_no[ETH_CHANNELMAX];

static uint8_t u8_Total_No_Channels = 0;

//extern bool Reset_flag;

/************************************************************************/
/* @Function: Eth_revbufcntent                                            */
/* @brief  : Function to reverse the IP address array                   */
/*                                                                      */
/* @param[in]: array - Input IP address array                           */
/* @param[in]: reversedarr - array holding output ;                     */
/*             reversed array contents ;                                */
/* @param[in]: revarrcnt - Array Index  ;                               */
/* @return : Returns void                                               */
/************************************************************************/
void Eth_revbufcntent( uint8_t * array, uint8_t * reversedarr, uint16_t * revarrcnt )
{

  int i, j, count = 0,cntofdots = 0;

  while (array[count] != '\0' )
  {
    count++;
  }

  j = count - 1;

  for ( i = 0; i < count; i++ )
  {

    if ( array[j] == '.' )
    {
      //printf("passing %c and temp %d\n",array[j+1],cntofdots);
      Eth_copyrevarr(&array[j+1],cntofdots,reversedarr,revarrcnt);
      cntofdots = 0;
      j--;
      continue;
    }

    cntofdots++;
    j--;
  }
  //printf("last time j %d and temp  %d\n",j,cntofdots);
  Eth_copyrevarr(&array[j+1],cntofdots,reversedarr,revarrcnt);
  reversedarr[count] = '\0';
  //printf("REv string %s and glb %d\n",reversedarr,*revarrcnt);


}


/************************************************************************/
/* @Function: Eth_copyrevarr                                            */
/* @brief  : Function to swap and copy the array contents               */
/*                                                                      */
/* @param[in]: array - Input IP address array                           */
/* @param[in]: cnt -   Length of Input  array                           */
/* @param[in]: reversedarr - array holding output ;                     */
/*             (reversed and swapped array contents ;                   */
/* @param[in]: revarrcnt - Array Index  ;                               */
/* @return : Returns void                                               */
/************************************************************************/
void Eth_copyrevarr ( uint8_t * array, int cnt,uint8_t * reversedarr, \
    uint16_t *revarrcnt )
{
  int j = 0;
  for ( j = 0; j < cnt; j++ )
  {
    //printf("copyrevarr %c and cnt %d and index %d\n",array[j],cnt,*revarrcnt);
    reversedarr[(*revarrcnt)++] = array[j];
  }
  reversedarr[(*revarrcnt)++] = '.';

}

/************************************************************************/
/* @Function: check_power_cycle                                            */
/* @brief  : Function to convert IP address into array                   */
/*                                                                      */
/* @param[in]: uint32 in hex format                           */
/*                              */
/* @return : Returns void                                               */
/************************************************************************/
void check_power_cycle (void)
{
  if(power_cycle == 0)
  {
    power_cycle = 1;           			
    for(u_int8_t u8_ChannelNum = 0; u8_ChannelNum < u8_Total_No_Channels; u8_ChannelNum++)
    {
      destory_channel(pchannel_no[u8_ChannelNum]);                
      pchannel_no[u8_ChannelNum] = create_channel(Eth_GMFPM_Channel[u8_ChannelNum].e_TypeOfProtocol,\
          Eth_GMFPM_Channel[u8_ChannelNum].e_ModeOfEhternet, \
          Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr, \
          Eth_GMFPM_Channel[u8_ChannelNum].u16_local_PortNum, \
          Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr, \
          Eth_GMFPM_Channel[u8_ChannelNum].u16_remote_portNum);
      printf("check_power_cycle pChannel num is %u \n",pchannel_no[u8_ChannelNum]);
      if(pchannel_no[u8_ChannelNum] > 0)
      {
        //Set Tx Data
        bool ret = set_tx_data(pchannel_no[u8_ChannelNum], Eth_GMFPM_Channel[u8_ChannelNum].st_PayloadCfg.u8_Payload,\
            Eth_GMFPM_Channel[u8_ChannelNum].st_PayloadCfg.u16_DataLength);
        printf("check_power_cycle ret values ret1 %d \n",ret);			
        //Set Tx Period
        ret = set_tx_period(pchannel_no[u8_ChannelNum], Eth_GMFPM_Channel[u8_ChannelNum].st_PayloadCfg.u16_Periodicity);
        printf("check_power_cycle ret values ret2 %d \n",ret);
      }
    }
  }
}
/************************************************************************/
/* @Function: uint32_to_u8_array                                            */
/* @brief  : Function to convert IP address into array                   */
/*                                                                      */
/* @param[in]: uint32 in hex format                           */
/*                              */
/* @return : Returns void                                               */
/************************************************************************/

void uint32_to_u8_array(uint32_t value, uint8_t array[4]) 
{
  array[0] = (value >> 24) & 0xFF; // Extract the highest 8 bits
  array[1] = (value >> 16) & 0xFF; // Extract the next 8 bits
  array[2] = (value >> 8) & 0xFF;  // Extract the next 8 bits
  array[3] = value & 0xFF;         // Extract the lowest 8 bits
}

/**************************************************************************************/
/* @Function: Eth_UpdateCounter                                                       */
/* @brief  : Function to update counter to CAN frames                                 */
/* @param[in]: st_CanBuff- CAN Structure where we need to update counter values       */
/* @return : void                                                                     */
/**************************************************************************************/
void Eth_UpdateCounter ( ETH_Message_Struct *st_EtherBuff )
{
  uint32_t u32_Counter = 0;
  uint8_t u8SatrtByte = 0;

  // Take local copy of current counter for reference
  // TODO ??? Anand ; should we start with min value here;
  // here it starts with zero as it is global variable..
  u32_Counter = st_EtherBuff->u32_CurrentCounterValue;

  if ( st_EtherBuff->u32_CurrentCounterValue == 0 )
  {
    u32_Counter = st_EtherBuff->u32_MinCount;
  }

  // Check for counter limitations and update the counter
  if((u32_Counter + st_EtherBuff->u32_CounterStepIncrement) > st_EtherBuff->u32_MaxCount)
  {
    st_EtherBuff->u32_CurrentCounterValue = st_EtherBuff->u32_MinCount;
  }
  else
  {
    st_EtherBuff->u32_CurrentCounterValue += st_EtherBuff->u32_CounterStepIncrement;
  }

  // Converting bit position to byte position.
  // Here reducing the length by 1 because the ECU byte counting starts from 1 to number of bytes
  // Where as the Nest byte counting starts from 0 to number of bytes.
  u8SatrtByte = (st_EtherBuff->u16_CounterStartBitPos / 8);

  // Adding PDU data start position as the buffer contains PDU id and data length parameters
  // Here counter start position is considered from the end of PDU data length.
  u8SatrtByte += ETH_PDU_DATASTARTBYTEPOS;



  //TODO: counter cannot be 32bits always..Anand done;
  if ( st_EtherBuff->u8_CounterLength >= 16 )
  {
    st_EtherBuff->u8_Payload[u8SatrtByte++] = (uint8_t) ((st_EtherBuff->u32_CurrentCounterValue >> 24) & 0xFF);
    st_EtherBuff->u8_Payload[u8SatrtByte++] = (uint8_t) ((st_EtherBuff->u32_CurrentCounterValue >> 16) & 0xFF);
    st_EtherBuff->u8_Payload[u8SatrtByte++] = (uint8_t) ((st_EtherBuff->u32_CurrentCounterValue >> 8 ) & 0xFF);
    st_EtherBuff->u8_Payload[u8SatrtByte]   = (uint8_t) ((st_EtherBuff->u32_CurrentCounterValue) & 0xFF);
  }
  else
  {
    st_EtherBuff->u8_Payload[u8SatrtByte++] = (uint8_t) ((st_EtherBuff->u32_CurrentCounterValue >> 8 ) & 0xFF);
    st_EtherBuff->u8_Payload[u8SatrtByte]   = (uint8_t) ((st_EtherBuff->u32_CurrentCounterValue) & 0xFF);
  }

  // Update the counter value to CAN frame.
  //SharedLib_UpdateDataToBuffer(&st_EtherBuff->u8_Payload[0], st_EtherBuff->u32_CurrentCounterValue, st_EtherBuff->u16_CounterStartBitPos, );

  st_EtherBuff->b_IsCounterUpdated = true;
}


/**************************************************************************************/
/* @Function: Eth_UpdateCRC                                                         */
/* @brief  : Function to update CRC to CAN frames                                     */
/* @param[in]: st_CanBuff- CAN Structure where we need to update CRC values           */
/* @return : void                                                                     */
/**************************************************************************************/
void Eth_UpdateCRC(ETH_Message_Struct *st_EtherBuff)
{
  uint8_t u8_crc = 0, u8_CrcPoly = 0;
  uint16_t u16_CRCBytePos = 0, u16_CRCDataLength = 0, u16_TimeStampBytePos = 0;
  static uint16_t u16_CurrentTimeStamp = 7100;

  // Converting bit position to byte position.
  // Here reducing the length by 1 because the ECU byte counting starts from 1 to number of bytes
  // Where as the Nest byte counting starts from 0 to number of bytes.
  u16_CRCDataLength = (st_EtherBuff->u16_CRC_StartBitPos / BITS_PER_BYTE);

  // Adding PDU data start position as the buffer contains PDU id and data length parameters
  // Which is not part of CRC calculations.
  //Enable and disable this for checking- Anand;iff we comment this CRC will get inserted at zerpth location in payload
  u16_CRCBytePos = u16_CRCDataLength + ETH_PDU_DATASTARTBYTEPOS;

  //#warning Time stamp is test code and need to modify once the requirement comes.
  u16_TimeStampBytePos = u16_CRCBytePos - 2;
  u16_CurrentTimeStamp += 10;




  // Check CRC type and calculate the CRC accordingly
  //printf("Eth_UpdateCRCandCounter CRC !!! %d \n",st_EtherBuff->e_CRC_Type);
  //printf("Eth_UpdateCRCandCounter CRC before !!! %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u8_crc,st_EtherBuff->u16_DataLength );
  switch(st_EtherBuff->e_CRC_Type)
  {
    case CRC_POLYNOMIAL_8_BITTYPE1:
    case CRC_POLYNOMIAL_8_BITTYPE2:
      {
        // Check for polynomial and parse to crc function
        if (st_EtherBuff->e_CRC_Type == CRC_POLYNOMIAL_8_BITTYPE1)
        {
          u8_CrcPoly = CAN_CRC8_POLYNOMIAL_0x1D;
        }
        else
        {
          u8_CrcPoly = CAN_CRC8_POLYNOMIAL_0x2F;
        }

        // Calculate the CRC for input frame
        u8_crc = SharedLib_CalculateCRCPoly8(&st_EtherBuff->u8_Payload[ETH_PDU_DATASTARTBYTEPOS], u16_CRCDataLength, u8_CrcPoly);

        st_EtherBuff->u8_Payload[u16_CRCBytePos] = u8_crc;
        //printf("Eth_UpdateCRCandCounter CRC !!! %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u8_crc,st_EtherBuff->u16_DataLength );



        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        //SharedLib_UpdateDataToBuffer(&st_EtherBuff->u8_Payload[0], (uint32_t)(u8_crc & 0xFF), st_EtherBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_8BIT);
        st_EtherBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_POLYNOMIAL_16_BIT:
      {
        uint16_t u16_crc = 0;

        //#warning Time stamp is test code and need to modify once the requirement comes.
        // Update TimeStamp
        //st_EtherBuff->u8_Payload[u16_TimeStampBytePos++] = (uint8_t)(u16_CurrentTimeStamp >> 8);
        //st_EtherBuff->u8_Payload[u16_TimeStampBytePos]   = (uint8_t)(u16_CurrentTimeStamp);

        u16_crc = SharedLib_CalculateCRCPoly16(&st_EtherBuff->u8_Payload[ETH_PDU_DATASTARTBYTEPOS], u16_CRCDataLength);
        //anand u16_crc = SharedLib_CalculateCRCPoly16(&st_EtherBuff->u8_Payload[0], st_EtherBuff->u16_DataLength );


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position;
        // Anand ; u16_CRCBytePos is always zero ;should we insert it at st_EtherBuff->u16_CRC_StartBitPos ???;TODO Check??
        st_EtherBuff->u8_Payload[u16_CRCBytePos++] = (uint8_t)(u16_crc >> 8);
        st_EtherBuff->u8_Payload[u16_CRCBytePos]   = (uint8_t)(u16_crc);
        //printf("Eth_UpdateCRCandCounter CRC !!! %d %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u16_crc,st_EtherBuff->u16_DataLength,CRC_POLYNOMIAL_16_BIT );

        //SharedLib_UpdateDataToBuffer(&st_EtherBuff->u8_Payload[0], (uint32_t)(u16_crc & 0xFFFF), st_EtherBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_16BIT);
        st_EtherBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_POLYNOMIAL_32_BITTYPE1:
    case CRC_POLYNOMIAL_32_BITTYPE2:
      {
        uint32_t u32_crc = 0, u32_CrcPoly = 0;

        // Check for polynomial and parse to crc function
        if ( st_EtherBuff->e_CRC_Type == CRC_POLYNOMIAL_32_BITTYPE1 )
        {
          u32_CrcPoly = CAN_CRC32_POLYNOMIAL_0x04C11DB7;
        }
        else
        {
          u32_CrcPoly = CAN_CRC32_POLYNOMIAL_0XF4ACFB13;
        }

        // Calculate the CRC for input frame
        u32_crc = SharedLib_CalculateCRCPoly32(&st_EtherBuff->u8_Payload[ETH_PDU_DATASTARTBYTEPOS], u16_CRCDataLength, u32_CrcPoly);
        //printf("Eth_UpdateCRCandCounter CRC !!! %d %d %u %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u32_crc,st_EtherBuff->u16_DataLength,u32_CrcPoly );

        st_EtherBuff->u8_Payload[u16_CRCBytePos++] = (uint8_t)(u32_crc >> 24);
        st_EtherBuff->u8_Payload[u16_CRCBytePos++] = (uint8_t)(u32_crc >> 16);
        st_EtherBuff->u8_Payload[u16_CRCBytePos++] = (uint8_t)(u32_crc >> 8);
        st_EtherBuff->u8_Payload[u16_CRCBytePos]   = (uint8_t)(u32_crc);


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        //SharedLib_UpdateDataToBuffer(&st_EtherBuff->u8_Payload[0], (uint32_t)u32_crc, st_EtherBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_32BIT);
        st_EtherBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_POLYNOMIAL_64_BIT:
      {
        uint64_t u64_crc = 0;

        // Calculate the CRC for input frame
        u64_crc = SharedLib_CalculateCRCPoly64(&st_EtherBuff->u8_Payload[ETH_PDU_DATASTARTBYTEPOS], u16_CRCDataLength);
        //printf("we dont update crc to payload here !!!!Eth_UpdateCRCandCounter CRC !!! %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u64_crc,st_EtherBuff->u16_DataLength );


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        //SharedLib_UpdateDataToBuffer(&st_EtherBuff->u8_Payload[0], (uint32_t)u64_crc, st_EtherBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_64BIT);
        st_EtherBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_LOOKUP_TABLE_8BIT:
      {
        // Calculate the CRC for input frame
        u8_crc = SharedLib_CalculateCRCLookupTable8bit(st_EtherBuff->u32_CurrentCounterValue);
        //printf("Not tested Eth_UpdateCRCandCounter CRC !!! %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u8_crc,st_EtherBuff->u16_DataLength );


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        SharedLib_UpdateDataToBuffer(&st_EtherBuff->u8_Payload[0], (uint32_t)(u8_crc & 0xFF), st_EtherBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_8BIT);
        st_EtherBuff->b_IsCRCUpdated = true;

        break;
      }
    default:
      break;
  }
}


/**************************************************************************************/
/* @Function: Eth_UpdateCRCandCounter                                                 */
/* @brief  : Function to update CRC and counter to CAN frames                         */
/*                                                                                    */
/* @return : void                                                                     */
/**************************************************************************************/
void Eth_UpdateCRCandCounter( void )
{
  uint8_t u8_ChaNum = 0, u8_PayloadIndex = 0, u8_DestAddIndex = 0, u8_PayloadIndexCnt = 0, u8_DestAddressNum = 0;
  ETH_Message_Struct *st_DataPtr;
  //  printf("Eth_UpdateCRCandCounter  Eth_UpdateCRCandCounter \n");

  for(u8_ChaNum = 0; u8_ChaNum <  u8_Total_No_Channels; u8_ChaNum++) // 
  {
    if (st_EthPacket[u8_ChaNum].b_IsEthernetConfigured)
    {
      /* 
         st_PayloadCfg[0] --- Here we are accesing st_PayloadCfg individually by ech separate Tx 
         thread; Hence for this corresponding call of Eth_UpdateCRCandCounter, we are 
         accessing 0th st_PayloadCfg among ETH_MAX_PDU_ID values;  */
      st_DataPtr = (ETH_Message_Struct *)&Eth_GMFPM_Channel[u8_ChaNum].st_PayloadCfg;

      //printf("Eth_UpdateCRCandCounter 1 and 2  ,3 ,4!!! %d and %d and %d and %d\n",\
      st_DataPtr->b_IsCounterEnabled,st_DataPtr->b_IsCRCcheckEnabled,u8_PayloadIndex,u8_ChaNum );

      // Check and update counter to CAN frame
      //if(st_DataPtr->b_IsCounterEnabled && ( !st_DataPtr->b_IsCounterUpdated ))
      if ( st_DataPtr->b_IsCounterEnabled )
      {
        printf("Eth_UpdateCRCandCounter counter !!! \n");
        Eth_UpdateCounter(st_DataPtr);
        // Reset the CRC flag just to make sure re calculate the CRC as per the new counter value
        st_DataPtr->b_IsCRCUpdated = false;
      }

      // Check and update CRC to CAN frame
      //if(st_DataPtr->b_IsCRCcheckEnabled && ( !st_DataPtr->b_IsCRCUpdated ))
      if ( st_DataPtr->b_IsCRCcheckEnabled )
      {
        //printf("Eth_UpdateCRCandCounter CRC !!! \n");
        Eth_UpdateCRC(st_DataPtr);
      }

    }
  }
}


/**************************************************************************************/
/* @Function: Eth_ProcessRxData                                                       */
/* @brief  : Function to process received data from Ethernet                          */
/* @return : void                                                                     */
/**************************************************************************************/
void Eth_ProcessRxData( void )
{
  bool b_IsIdMatchFound = false;
  uint8_t u8_ChNum = 0;

  // Check for new data is available or not.
  if (1)//if (st_ReadPacket.b_IsNewTokenRequested)
  {
    printf("Eth_ProcessRxData b_IsNewTokenRequested  \n");
    u8_ChNum = st_ReadPacket.u8_ChannelNumber;

    if (st_ReadPacket.u32_PDU_ID)
    {
      printf("Eth_ProcessRxData u8_ChNum  %d\n",u8_ChNum);

      // Check for old PDU ID, If already present then no need to read again and use existing data.
      if ((u32_PrevPDU_ID == st_ReadPacket.u32_PDU_ID) && (u8_PrevChNum == u8_ChNum))
      {
        st_ReadPacket.b_IsNewTokenRequested = false;

        // Set to true to indicate validation is completed.
        b_IsCheckMsgHandled = true;
      }
      else
      {
        b_IsIdMatchFound = Eth_ValidateRxData(&u8_TriggeredRxData[0],st_EthPacket[u8_ChNum].u16_RxDataLength, \
            &st_ReadPacket );

        printf("Eth_ProcessRxData b_IsIdMatchFound %d and  \
            st_EthPacket[u8_ChNum].u16_RxDataLength %d\n",b_IsIdMatchFound, \
            st_EthPacket[u8_ChNum].u16_RxDataLength);
        // Check for PDU ID match
        if ( b_IsIdMatchFound )
        {
          printf("Eth_ProcessRxData Pdu Id found  \n");
          st_ReadPacket.b_IsNewTokenRequested = false;

          // Set to true to indicate validation is completed.
          b_IsCheckMsgHandled = true;

          u32_PrevPDU_ID = st_ReadPacket.u32_PDU_ID;
          u8_PrevChNum = u8_ChNum;
        }
      }
    }
    else
    {
      printf("Eth_ProcessRxData u8_PrevChNum != u8_ChNum   \n");
      // Check for channel match and copy the data if the previous frame is different than current frame

      b_IsRxDataErrorSet = false;

      // Set to true to indicate validation is completed.
      b_IsCheckMsgHandled = true;

      st_ReadPacket.b_IsNewTokenRequested = false;
      printf("Eth_ProcessRxData u8_PrevChNum != u8_ChNum  End !!! \n");
    }

    st_EthPacket[u8_ChNum].b_IsNewDataReceived = false;
  }
  printf("Eth_ProcessRxData End !!!  \n");
}

/************************************************************************/
/* @Function: Eth_ClearPDUInfo                                        */
/* @brief  : Function to  reset the PDU variable and buffer data        */
/*                                                                      */
/*  @return : void                                                      */
/************************************************************************/
void Eth_ClearPDUInfo( void )
{
  memset(u8_TriggeredRxData, 0x00, ETH_DATALEN_MAX);
  u32_PrevPDU_ID = 0;
  u8_PrevChNum = 0xFF;
}

/**************************************************************************************/
/* @Function: Eth_ValidateRxData                                                    */
/* @brief  : Function to validate ECU response with calculations factors              */
/* @return : void                                                                     */
/**************************************************************************************/
bool Eth_ValidateRxData( uint8_t *u8_RxData, uint16_t u16_DataLen, ETH_ReadECU_MessageStruct *st_PacketPtr)
{
  bool b_Status = false;
  uint32_t u32_PDU_Id = 0, u32_Pdu_DataLen = 0, u32_DataIndex = 0;
  printf("Eth_ValidateRxData u16_DataLen %d,st_PacketPtr->u16_PDU_DataLength %d ,st_PacketPtr->u8_PDU_IDLength %d\n", u16_DataLen ,st_PacketPtr->u16_PDU_DataLength ,st_PacketPtr->u8_PDU_IDLength);
  // Check for min length of data before extract
  while ((u32_DataIndex + st_PacketPtr->u16_PDU_DataLength + st_PacketPtr->u8_PDU_IDLength) < u16_DataLen)
  {

    printf("Eth_ValidateRxData 0-> %d, 1-> %d , 2-> %d, 3-> %d\n",  u8_RxData[u32_DataIndex] ,u8_RxData[u32_DataIndex+1] ,u8_RxData[u32_DataIndex+2],u8_RxData[u32_DataIndex+3]);

    // Extract PDU ID from rx buffer
    u32_PDU_Id = (uint32_t)(((uint32_t)u8_RxData[u32_DataIndex] << 24) | ((uint32_t)u8_RxData[u32_DataIndex+1] << 16) |
        ((uint32_t)u8_RxData[u32_DataIndex+2] << 8) | (u8_RxData[u32_DataIndex+3]) );

    // Update the index to point next variable
    u32_DataIndex += st_PacketPtr->u8_PDU_IDLength;
    printf("Eth_ValidateRxData 1st u32_DataIndex %d\n",  u32_DataIndex);

    // Extract PDU Data length from rx buffer
    u32_Pdu_DataLen = (uint32_t)(((uint32_t)u8_RxData[u32_DataIndex] << 24) | ((uint32_t)u8_RxData[u32_DataIndex+1] << 16) |
        ((uint32_t)u8_RxData[u32_DataIndex+2] << 8) | (u8_RxData[u32_DataIndex+3]) );

    printf("Eth_ValidateRxData u16_DataLen %d \n, u32_PDU_Id 0x%x\n, Extracted u32_Pdu_DataLen %d\n, st_PacketPtr->u16_PDU_DataLength %d \n",u16_DataLen,u32_PDU_Id,u32_Pdu_DataLen,u32_DataIndex);

    // Update the index to point next variable
    u32_DataIndex += st_PacketPtr->u16_PDU_DataLength;
    printf("Eth_ValidateRxData 2nd DataIndex u32_DataIndex %d\n",u32_DataIndex);

    // Check for PDU ID match
    if ( u32_PDU_Id == st_PacketPtr->u32_PDU_ID )
    {
      printf("Eth_ValidateRxData PDU_Id Match happened\n");
      // Check for data length match and update the error if the length mismatches
      if ( ((u32_Pdu_DataLen + u32_DataIndex) <= u16_DataLen))
      {

        Eth_ClearPDUInfo();
        // Copy the application data of length u32_Pdu_DataLen to local buffer.
        printf("Eth_ValidateRxData Extracted Data copied 0x%x \n",u8_RxData[u32_DataIndex]);
        memcpy(u8_TriggeredRxData, &u8_RxData[u32_DataIndex], u32_Pdu_DataLen);
        b_IsRxDataErrorSet = false;
      }
      else
      {
        b_IsRxDataErrorSet = true;
      }
      b_Status = true;

      break;
    }
    else
    {
      u32_DataIndex += u32_Pdu_DataLen;
    }
  }
  printf("Eth_ValidateRxData End !!!  \n");

  return b_Status;
}

/************************************************************************/
/* @Function: Eth_ResponseHandler                                       */
/* @brief  : Function to check for new data on particular channel       */
/*                                                                      */
/* @param[in]: u8_ChannelNum - Input channel number                     */
/* @return : Returns status flag                                        */
/************************************************************************/
void Eth_ResponseHandler(void)
{

  ResultFormat_Length st_TestData;
  uint16_t u16_NumberOfBytesCopied = 0,count;

#if (CURRENT_ZU == ZU_BASE)
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif


  printf("Eth_ResponseHandler  b_IsCheckMsgHandled ..%d u8_EthRspnsRcvdflag %d\n",b_IsCheckMsgHandled,u8_EthRspnsRcvdflag);

  /* Thsi flag is set to true in rx thread indicates data received */
  if ( u8_EthRspnsRcvdflag == true )
  {

     u8_EthRspnsRcvdflag = false;
     printf("Eth_ResponseHandler Data received !!! \
             Calling Eth_ProcessRxData to copy the Data based on PDU ID  \n");

     Eth_ProcessRxData();

    // Copy the Rx data to test results buffer, Data length also handled in below function
    // TODO Remove this
    st_ReadPacket.e_ByteOrder = (ETHHdlr_ByteOrder)0;

    u16_NumberOfBytesCopied = SharedLib_ExtractDatafromArray_new(u8_TriggeredRxData, \
        ((uint8_t *)u8_TempResultBuff + ((*u16_TempResultBuffIndex) + 2)), \
        st_ReadPacket.u16_StartBItPos, st_ReadPacket.u16_RxDataLength, st_ReadPacket.e_ByteOrder,0 );
    printf("Eth_ResponseHandler u16_NumberOfBytesCopied %d *u16_TempResultBuffIndex %d \n",u16_NumberOfBytesCopied,*u16_TempResultBuffIndex);

#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))

    SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, u16_NumberOfBytesCopied);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

    (*u16_TempResultBuffIndex) += u16_NumberOfBytesCopied;
    printf("Eth_ResponseHandler st_TestData.u8_Length %d \n",st_TestData.u8_Length);
    

   // printf("Eth_ResponseHandler SDCARD_RUNFF Set !! \n");
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);// TODO Check for this

#else

    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, u16_NumberOfBytesCopied);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

    (*u16_TempResultBuffIndex) += u16_NumberOfBytesCopied;

    for ( count = 0; count < st_TestData.u8_Length; count++ )
    {
      printf("Eth_ResponseHandler u8_TempResultBuff %d \n",u8_TempResultBuff[count]);
    }
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
    // TODO Do for other chnls on Med and also for Base SOC ;
    TokenHdlr_UpdateResultsBuffer();
    Eth_ResetChannelData(st_ReadPacket.u8_ChannelNumber);
    TokenHdlr_UpdateEthReadTknStatus();
#endif

  }
  /* data does not come ; wait until it comes (if so ) and if does not come , send a Negative response
     then transit the sdcard state to RUN FF for next token to be parsed */
  else
  {
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))

    SDCard_SetTestFormatAndDataLength(RESP_TIMEOUT,&st_TestData, 2);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ETHHDLR_NEGATIVERESPONSESID;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ETHERNET_RX_TIMEOUT;

    printf("Eth_ResponseHandler at End SDCARD_RUNFF Set in Timeout!!(*u16_TempResultBuffIndex) %d\n",(*u16_TempResultBuffIndex));
    for ( int count = 0; count < 10 ;count++ )
    {
      printf("Token E Negative case u8_TempResultBuff %d \n",u8_TempResultBuff[count]);
    }
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);

#else
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 2);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ETHHDLR_NEGATIVERESPONSESID;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ETHERNET_RX_TIMEOUT;

    printf("Eth_ResponseHandler Token hdlr Timed Out!!!! \n");
    TokenHdlr_UpdateResultsBuffer();
    Eth_ResetChannelData((st_ReadPacket.u8_ChannelNumber));
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
    TokenHdlr_UpdateEthReadTknStatus();
#endif

  }
}

/****************************************************************************/
/* @Function: Eth_UpdateECURequestData   (Token E)                          */
/* @brief  : Function to update TCP configuration and other parameters      */
/* @param[in]: u8_Buf - buffer which has token details                      */
/* @param[in]: u16_SDC_RAMBufIndex - Token buffer current index             */
/*                                                                          */
/* @return : void                                                           */
/****************************************************************************/
TokenStatus Eth_UpdateECURequestData(uint8_t *Buf, uint16_t *u16_SDC_RAMBufIndex)
{
  TokenStatus e_Status = TOKEN_FAILED;
  uint16_t u16BufferIndex = 0,u16_i = 0;
  uint16_t u16_DataLen = 0,u16_ParcerLen = 0,u16_revarrcnt = 0;
  uint8_t ip_array[4];
  ResultFormat_Length st_TestData;
  uint8_t u8_ChannelNum = 0;

#if (CURRENT_ZU == ZU_BASE)
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

  SharedLib_ExtractDataFromArrayToVar( Buf, u16_SDC_RAMBufIndex );
  (*u16_SDC_RAMBufIndex)++;

  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while( Buf[u16BufferIndex] != PERCENTAGE )
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex;

  u8_ChannelNum = st_ReadPacket.u8_ChannelNumber = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  printf("Eth_UpdateECURequestData  channel number %u\n",st_ReadPacket.u8_ChannelNumber );
  u16BufferIndex++;

  // extract Destination IP address
//  st_ReadPacket.ip4_DestIPAddr = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
//  u16BufferIndex++;

  /*Convert IP address from u32 number to array format  */
//  uint32_to_u8_array(st_ReadPacket.ip4_DestIPAddr,ip_array);
//  printf("Eth_UpdateECURequestData  Dest.. IP address in str format %u\n",ip_array[3] );

  //Extract Dest port number
//  st_ReadPacket.u16_DestPort = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
//  printf("Eth_UpdateECURequestData  Dest.. port %u\n",st_ReadPacket.u16_DestPort);
//  u16BufferIndex++;

  /* extract israwdatarequested Field */
  st_ReadPacket.u8_rawrequired = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  printf("Eth_UpdateECURequestData  u8_rawrequired %d\n", st_ReadPacket.u8_rawrequired);
  u16BufferIndex++;

  // copy the PDU id from the token.
  printf("Token E Before st_ReadPacket.u32_PDU_ID  0x%x and index %d Buf char %c \n",st_ReadPacket.u32_PDU_ID,u16BufferIndex,Buf[u16BufferIndex]);
  st_ReadPacket.u32_PDU_ID = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  printf("Token E  st_ReadPacket.u32_PDU_ID  0x%x and index %d \n",st_ReadPacket.u32_PDU_ID,u16BufferIndex);

  if ( st_ReadPacket.u8_rawrequired == 0 )
  {
    u16BufferIndex++;
    // Copy start bit position which is used to verify in receive buffer.
    st_ReadPacket.u16_StartBItPos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    printf("Eth_UpdateECURequestData  u16_StartBItPos %d\n",st_ReadPacket.u16_StartBItPos );
    u16BufferIndex++;

    // Copy Rx frame data length
    st_ReadPacket.u16_RxDataLength = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    printf("Eth_UpdateECURequestData  u16_RxDataLength %d and index %d \n",st_ReadPacket.u16_RxDataLength,u16BufferIndex );
    /* Aug 19th 2024 */
    //st_ReadPacket.u16_RxDataLength = st_ReadPacket.u16_RxDataLength / 8;
    st_EthPacket[st_ReadPacket.u8_ChannelNumber].u16_RxDataLength = st_ReadPacket.u16_RxDataLength;

    if ( st_ReadPacket.u32_PDU_ID != 0)
    {

       if ( Eth_GMFPM_Channel[u8_ChannelNum].u8_IsPDUPresent == 1 )
       {
            // PDU ID Length;
          st_ReadPacket.u8_PDU_IDLength = Eth_GMFPM_Channel[u8_ChannelNum].u16_PDUID_Length;
              // PDU DataLength
          st_ReadPacket. u16_PDU_DataLength = Eth_GMFPM_Channel[u8_ChannelNum].u16_PDU_DataLength;
       }
    }
  }
  else if ( st_ReadPacket.u8_rawrequired == 1 )
  {
    /* In this case extract entire raw frame to test Buffer */
    st_ReadPacket.u16_StartBItPos = 0;
    /* u16_RxDataLength updated in Rx Thread with read Bytes length */
    printf("Eth_UpdateECURequestData   u16_RxDataLength %d\n", st_ReadPacket.u16_RxDataLength);
  }
#if 0 
  if ( st_ReadPacket.u32_PDU_ID )
  {

    u16BufferIndex++;

    // Extract PUD ID start byte position
    st_ReadPacket.u16_PDU_IDStartBytePos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    printf("Token E  u16_PDU_IDStartBytePos %d \n",st_ReadPacket.u16_PDU_IDStartBytePos);
    u16BufferIndex++;

    // Extract PUD ID length
    st_ReadPacket.u8_PDU_IDLength = (uint8_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    printf("Token E  u8_PDU_IDLength %d \n",st_ReadPacket.u8_PDU_IDLength );
    u16BufferIndex++;

    // Extract PUD data start byte position
    st_ReadPacket.u16_PDU_DataStartBytePos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    printf("Token E  u16_PDU_DataStartBytePos %d \n",st_ReadPacket.u16_PDU_DataStartBytePos);
    u16BufferIndex++;

    // Extract PUD data length
    st_ReadPacket.u16_PDU_DataLength = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    printf("Token E  u16_PDU_DataLength %d \n",st_ReadPacket.u16_PDU_DataLength);
  }
#endif
  // Check for buffer indexes and confirm the data copy
  if ((*u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
  {

    printf("Entered Token E if case\n");
    uint8_t rxfilter[4] = { 0x0,0x0,0x0,0x0 };
    uint8_t rxMask[4] = { 0xFF,0xFF,0xFF,0xFF };
    uint32_t len =  16384;

   bool ret = set_rx_filter(pchannel_no[u8_ChannelNum],rxfilter,rxMask);
    printf("ret values ret1 %u \n",ret);
sleep(1);
   // check_power_cycle();
     printf("do_rx - pchannel is %u \n",pchannel_no[u8_ChannelNum]);
    bool ret3 = do_rx(pchannel_no[u8_ChannelNum],u8_TriggeredRxData,&len);
    
      printf("data recevd 0x%x, 0x%x, 0x%x, 0x%x and len %d ret3 %d \n", \
          u8_TriggeredRxData[0],u8_TriggeredRxData[1],u8_TriggeredRxData[2],u8_TriggeredRxData \
          [3],len,ret3);
    

    if ( st_ReadPacket.u8_rawrequired )
    {
       st_ReadPacket.u16_StartBItPos = 0;
 
       /* 
         u16_RxDataLength is measured in units of BITS ;
         Here in this case for full raw packet in VIP it becomes 1408 Bits ( raw packet length
         is actually 1408 BYTES ); Hence convert from BITS to Bytes; len -1 is done 
         to compensate extra byte handled in sharedlib.c file;
       */
       st_ReadPacket.u16_RxDataLength = (len - 1 ) * 8;
    }
    if ( len != 0 )
    {
       st_ReadPacket.u16_RxDataLength = 1408 ;//1408 Bytes of length for 1 single VIP Ethernet Packet;
       u8_EthRspnsRcvdflag = true;
    }

    // Clear the flag to inform ecu message validation in progress and set when its done.
    b_IsCheckMsgHandled = false;

    *u16_SDC_RAMBufIndex = u16BufferIndex;
    st_ReadPacket.b_IsNewTokenRequested = true;

    /* 
       we have commented state transition , since once Token E comes , we have to wait for data reception
       in response handler with timeout; state transition is handled in response handler; The 
       filling of result bytes for this current token E is also done in response handler ;
       The response handler is started in sdcard.c file once this function returns;

     */

    //SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
    //u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    //u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

#if CURRENT_ZU == ZU_BASE
    //SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
    /* Both State Mgmt and Updating test results Buffer 
       is done in tokenhdlr.c file in Eth response handler */
    //TokenHdlr_UpdateResultsBuffer();
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
    e_Status = TOKEN_PASSED;
  }

  /* Failure to Parse the Token is handled below */
  else
  {
    printf("Eneterd else in Token E \n");

    //SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 1);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_SET_DIAG_TOKENUPDATE_FAIL;
    /* TOD Add Results update code block here - Base and Med */

    // Add the data length to skip the token if it has wrong taken data.
    *u16_SDC_RAMBufIndex += u16_DataLen;
  }

#if 0
  /* Perform intersoc transmission for med tokens */
#if ((CURRENT_ZU == ZU_BASE))

  else if((st_ReadPacket.u8_ChannelNumber >= ETH_CHANNELPERZU ) && (st_ReadPacket.u8_ChannelNumber < ETH_CHANNELMAX))
  {

    SDCard_SetSDCard_State_Status (SDCARD_WAITFOR_IZCRESP);
    u8_TxDataParcerBuf[SM_TOKENIDINDEX] = SM_TOKENHEADER;

    // Reducing the token by 2 steps to point the token to token ID -
    u16BufferIndex = *u16_SDC_RAMBufIndex - 2;

    /* Append Token header (above) and copy entire token Buff to perform Inter soc  */
    u16_ParcerLen = u16_DataLen + ETH_TOKENTYPEINDEXLEN + 1;
    memcpy(&u8_TxDataParcerBuf[SM_TOKENDATAINDEX], &Buf[u16BufferIndex], u16_ParcerLen);
    Intersoc_tkntx( &u8_TxDataParcerBuf[SM_TOKENIDINDEX], esoc_Medium, u16_ParcerLen);

    printf ("Eth_UpdateECURequestData Data and u16_ParcerLen %d and datalen %d ,u16BufferIndex %d *u16_SDC_RAMBufIndex %d \n", \
        u16_ParcerLen,u16_DataLen,u16BufferIndex,*u16_SDC_RAMBufIndex );

#if 0
    //printf ("Eth_UpdateMessage Data u8_TxDataParcerBuf \n");
    for (int i = 0; i < u16_ParcerLen; i++ )
    {
      printf("Eth_UpdateECURequestData u8_TxDataParcerBuf 0x%x \n",u8_TxDataParcerBuf[i]);
    }
#endif

    *u16_SDC_RAMBufIndex += u16_DataLen;

    printf ("Eth_UpdateECURequestData After Data and u16_ParcerLen %d and datalen %d ,u16BufferIndex %d *u16_SDC_RAMBufIndex %d \n", \
        u16_ParcerLen,u16_DataLen,u16BufferIndex,*u16_SDC_RAMBufIndex );

    e_Status = TOKEN_INPROGRESS_IZC;

  }
#endif
#endif

  printf("Eth_UpdateECURequestData  e_Status %d\n",e_Status);
  return(e_Status);
}


/****************************************************************************/
/* @Function: Update_ETH_Message (Token F)                                  */
/* @brief  : Function to update TCP data transmission request               */
/* @param[in]: u8_Buf - buffer which has token details                      */
/* @param[in]: u16_SDC_RAMBufIndex - Token buffer current index             */
/*                                                                          */
/* @return : returns token copy status: true/false -- Success/Fail          */
/****************************************************************************/
TokenStatus Eth_UpdateTransmissionStatus(uint8_t *u8_Buf, uint16_t * u16_SDC_RAMBufIndex )
{
  uint8_t u8_CommandType = 0;
  uint16_t u16_ParcerLen = 0, u16_intersocindex = 0;
  uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0;
  TokenStatus b_UpdateStatus = TOKEN_FAILED;
  bool b_IsItTxTrigger = false;
  ResultFormat_Length st_TestData;
  char interface_id[255] ="";
  char id[512];
  uint16_t vlan_id[ETH_CHANNELMAX] = {0};
  uint8_t no_of_interfaces;
  uint8_t ch_no[ETH_CHANNELMAX] = {-1};
  uint8_t u8_log_format;
  int status =0;

#if (CURRENT_ZU == ZU_BASE)
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

  *u16_SDC_RAMBufIndex += 2;
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (u8_Buf[u16_LocalBuffCnt] != PERCENTAGE)
  {
    ++u16_DataLen;
    u16_LocalBuffCnt++;
    // printf("Eth_UpdateTransmissionStatus  0x%x\n",u8_Buf[u16_LocalBuffCnt]);
  }
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  // Extract command type from token.
  u8_CommandType = SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);
  //printf("Eth_UpdateTransmissionStatus u8_CommandType %d u16_LocalBuffCnt %d u16_DataLen %d u16BufferIndex %d\n",\
      u8_CommandType,u16_LocalBuffCnt,u16_DataLen,u16_LocalBuffCnt);

  if (u8_CommandType == START_ETHDUMP)
  {
      u16_LocalBuffCnt++;
     u8_log_format =  (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);
     //  printf("log format is %d\n",u8_log_format);
    u16_LocalBuffCnt++;
      no_of_interfaces =  (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);
      //printf("no,of interfaces is %d \n",no_of_interfaces);
      if(no_of_interfaces)
      {
        u16_LocalBuffCnt++;

        //printf("Entered n0.of interface for loop\n");
        for(int i = 0 ; i < no_of_interfaces ; i++)
        {
          ch_no[i] =  (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);
          u16_LocalBuffCnt++;
           vlan_id[i] =  (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);     
           printf("ethernet_app.c ch_no is %d vlanid extracted token is %x\n",ch_no[i],vlan_id[i]);   
        }
      }
      else
      {
        for(int i =0 ; i < ETH_CHANNELMAX ; i++ )
        {
         ch_no[i] = -1;
         vlan_id[i] = 0;
        }        
      }			
   
  }
  if(u8_CommandType == STOP_ETHDUMP)
  {
    u16_LocalBuffCnt++;
    no_of_interfaces = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);
   
    if(no_of_interfaces)
    {
      for(int i =0 ; i < no_of_interfaces; i++ )
      {
         u16_LocalBuffCnt++;
        ch_no[i] =  (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        vlan_id[i] =  (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_Buf, &u16_LocalBuffCnt);   
        printf("stop ethdump :no_of_interfaces %d ch_no %d vlan_id %x\n",no_of_interfaces,ch_no[i],vlan_id[i]);
      }
    }
    else
    {
      for(int i =0 ; i < ETH_CHANNELMAX ; i++ )
      {
         ch_no[i] = -1;
         vlan_id[i]= 0;
      }

    } 
  }
  // Check for Ethernet data transmission trigger status

  if ((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt )
  {
    *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;

    switch(u8_CommandType)
    {
      case ETH_PLU_START_DATATX:
        {
          printf("start ethernet tx \n");
          b_UpdateStatus = Eth_UpdateDataTxReqStatus(true);
          b_IsItTxTrigger = true;		
          break;
        }
      case ETH_PLU_STOP_DATATX :
        {
          printf("stop ethernet tx \n");
          b_UpdateStatus = Eth_UpdateDataTxReqStatus(false);
          b_IsItTxTrigger = true;       
          break;
        }

      case ETH_PLU_IPERF_NEST_TO_NEST_CONFIG :
        {		
          //b_UpdateStatus = Eth_ConfigIperfNestToNest(u8_Buf, &u16BufferIndex);
          break;
        }
      case ETH_PLU_IPERF_NEST_TO_ECU_CONFIG :
        {		
          //b_UpdateStatus = Eth_ConfigIperfNestToEcu(u8_Buf, &u16BufferIndex);
          break;
        }
      case START_ETHDUMP:
        {
          //start_stop_threads(&channels,u8_CAN_Rx_Channels,u8_CAN_Rx_Channels_Index,START_RW);
        //  status = start_dump(interface_id,0,u8_log_format,ch_no,vlan_id); // 1 for CAN, 0 for Ethernet
        status = start_dump(no_of_interfaces,0,u8_log_format,&ch_no[0],&vlan_id[0]); // 1 for CAN, 0 for Ethernet
          break;
        }
      case STOP_ETHDUMP:
        {
          status = stop_dump(0,no_of_interfaces,ch_no[0],vlan_id[0]);
          break;
        }
      default:
        break;
    }
    if (status == 0)
    {
      SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    }
    else
    {
      SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_ETH_DUMP;
    }
    //TOD Remove this and test
    //e_Status = TOKEN_PASSED;
  }
  /* Failure to Parse the Token is handled below */
  else
  {
    /* Reenable this tmrw Dec 6th A negative case missed */
    // Add the data length to skip the token if it has wrong taken data.
    *u16_SDC_RAMBufIndex += u16_DataLen;
    printf("Token F parsing Error \n");

    *u16_SDC_RAMBufIndex += u16_DataLen;
    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_TOKEN_F_UPDATEFAIL;

  }
  SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
  return (b_UpdateStatus);
}


/**************************************************************************************/
/* @Function: Eth_UpdateDataTxReqStatus                                             */
/* @brief  : Function to Update data transmission request status                      */
/* @param[in]: b_Status - status of transmission trigger                              */
/* @return : returns update status- true/false - Success/Failure                      */
/**************************************************************************************/
TokenStatus Eth_UpdateDataTxReqStatus(bool b_Status)
{
  TokenStatus e_UpdateStatus = TOKEN_FAILED;
  uint8_t u8_cnt = 0;
  ResultFormat_Length st_TestData;
  uint8_t u8_ChannelNum = 0;

#if (CURRENT_ZU == ZU_BASE)
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

  check_power_cycle();
  if ( b_Status == true )
  {
    for(u8_ChannelNum = 0 ; u8_ChannelNum < u8_Total_No_Channels; u8_ChannelNum++)
    {
      printf("start tx - pchannel is %u \n",pchannel_no[u8_ChannelNum]);
      if(pchannel_no[u8_ChannelNum] != 0)
      {
        bool ret =start_tx(pchannel_no[u8_ChannelNum]);
        printf("start tx - ret is %d \n",ret);
      }
    }
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    //  SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
#else
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif

    // u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    //  u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

#if CURRENT_ZU == ZU_BASE
    //SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
    TokenHdlr_UpdateResultsBuffer();
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif

    b_IsDataTxTriggered = b_Status;
    e_UpdateStatus = TOKEN_PASSED;
  }
  else
  {			
    for(u8_ChannelNum = 0 ; u8_ChannelNum < u8_Total_No_Channels; u8_ChannelNum++)
    {
      if(pchannel_no[u8_ChannelNum] != 0)
      {
        printf("stop pchannel is %u \n",pchannel_no[u8_ChannelNum]);
        bool ret = stop_tx(pchannel_no[u8_ChannelNum]);
        printf("stop - ret is %d \n",ret);
      }
    }

#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    //  SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
#else
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif

    //   u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    //   u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;


#if CURRENT_ZU == ZU_BASE
    //SDCard_SetSDCard_State_Status(SDCARD_RUNFF);//TODO verify this - Jan 31
#else
    //TokenHdlr_SetTestFormatAndDataLength(&st_TestData, u16_DataLength);
    TokenHdlr_UpdateResultsBuffer();
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif

    b_IsDataTxTriggered = b_Status;
    e_UpdateStatus = TOKEN_PASSED;
  }
  return e_UpdateStatus;
}

/****************************************************************************/
/* @Function:TokenStatus EthMsg_UpdateTokenD                            	*/
/* @brief  : 															    */
/*           				                                                */
/* @return : 				                                                */
/****************************************************************************/
TokenStatus EthMsg_UpdateTokenD( uint8_t* u8_PLUFaultFreeBuffer, uint16_t * u16_CurrentFileBufferIndex )
{
  SDCard_Token_D_SubTypes e_TokenD_SubType;
  uint16_t u16BufferIndex = 0;
  TokenStatus status;

  u16BufferIndex = *u16_CurrentFileBufferIndex + 2;

  e_TokenD_SubType = (SDCard_Token_D_SubTypes)SharedLib_ExtractDataFromArrayToVar(u8_PLUFaultFreeBuffer, \
      &u16BufferIndex);

  printf("EthMsg_UpdateTokenD Token D subtype %d \n",e_TokenD_SubType );
  u16BufferIndex++;

  switch (e_TokenD_SubType)
  {
    case SDCARD_TOKEN_D_SRC_DST_CONFIG:
      status = EthMsg_UpdateTokenD_Subtype1(u8_PLUFaultFreeBuffer, &u16BufferIndex);
      printf("EthMsg_UpdateTokenD subtype 0 completed\n");
     // DTknSubtype1 = true;
      break;
    case SDCARD_TOKEN_D_PAYLOAD_CONFIG:
      status = EthMsg_UpdateTokenD_Subtype2(u8_PLUFaultFreeBuffer, &u16BufferIndex);
     // DTknSubtype2 = true;
      break;
    default:
      break;
  }
  *u16_CurrentFileBufferIndex = u16BufferIndex;
  return status;
}


/****************************************************************************/
/* @Function:TokenStatus EthMsg_UpdateTokenD_Subtype1                            	*/
/* @brief  : 															    */
/*           				                                                */
/* @return : 				                                                */
/****************************************************************************/

TokenStatus EthMsg_UpdateTokenD_Subtype1(uint8_t *u8_Buffer, uint16_t *u16_SDC_RAMBufIndex)
{

  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0;

  ResultFormat_Length st_TestData;
  uint32_t u32_GenData = 0;
  uint8_t u8_ChannelNum = 0;

#if (CURRENT_ZU == ZU_BASE)
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

 // *u16_SDC_RAMBufIndex += 2;
  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (u8_Buffer[u16BufferIndex] != PERCENTAGE)
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Copy channel number
  u8_ChannelNum = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
  printf("Eth_ConfigureEthernetMode  u8_ChannelNum %u \n",u8_ChannelNum);
  u16BufferIndex++;

  // Extract Ethernet protocol type(TCP/UDP) from token
  Eth_GMFPM_Channel[u8_ChannelNum].e_TypeOfProtocol = (EthChannelProtocolE)SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
  printf("Eth_ConfigureEthernetMode  e_TypeOfProtocol %u \n",Eth_GMFPM_Channel[u8_ChannelNum].e_TypeOfProtocol );
  u16BufferIndex++;	

  // Extract mode(Server/Client) of Ethernet
  Eth_GMFPM_Channel[u8_ChannelNum].e_ModeOfEhternet = (EthernetMode)SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
  printf("Eth_ConfigureEthernetMode  e_ModeOfEhternet %u \n",Eth_GMFPM_Channel[u8_ChannelNum].e_ModeOfEhternet );
  u16BufferIndex++;

  // extract Source IP address
  u32_GenData = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex );
  printf("Eth_ConfigureEthernetMode  Source IP address %x\n",u32_GenData );

  //convert ip address into array 
  uint32_to_u8_array(u32_GenData,Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr);
  printf("uint8_t IP array: [%u, %u, %u, %u]\n", Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr[0],Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr[1],\
      Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr[2], Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr[3]);
  u16BufferIndex++;

  // Copy Source Port Number
  Eth_GMFPM_Channel[u8_ChannelNum].u16_local_PortNum =SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
  printf("Eth_ConfigureEthernetMode Port no %u\n",Eth_GMFPM_Channel[u8_ChannelNum].u16_local_PortNum);
  u16BufferIndex++;

  //extract Vlan id 
  Eth_GMFPM_Channel[u8_ChannelNum].u8_IsVlanTagPresent = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
  u16BufferIndex++;
  printf("Token_D2 u8_IsVlanTagPresent %u\n",Eth_GMFPM_Channel[u8_ChannelNum].u8_IsVlanTagPresent  );

  // Check for VLAN id and read priority only if the u8_IsVlanTagPresent is set
  if ( Eth_GMFPM_Channel[u8_ChannelNum].u8_IsVlanTagPresent == 1 )
  {
    Eth_GMFPM_Channel[u8_ChannelNum].u16_VLAN_ID = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
    u16BufferIndex++;

    printf("Token_D2 u16_VLAN_ID %u\n",Eth_GMFPM_Channel[u8_ChannelNum].u16_VLAN_ID  );

    Eth_GMFPM_Channel[u8_ChannelNum].u8_VLAN_Prio = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
    u16BufferIndex++;
    printf("Token_D2 u8_VLAN_Prio %u\n", Eth_GMFPM_Channel[u8_ChannelNum].u8_VLAN_Prio);

  }	

  // extract Destination IP address.
  u32_GenData = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex );
  printf("Eth_UpdateMessage Dest IP address %x \n",u32_GenData );

  //convert ip into array
  uint32_to_u8_array(u32_GenData,Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr);
  printf("uint8_t IP array: [%u, %u, %u, %u]\n", Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr[0],Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr[1],\
      Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr[2], Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr[3]);
  u16BufferIndex++;

  // Copy Destination Port Number.
  Eth_GMFPM_Channel[u8_ChannelNum].u16_remote_portNum = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
  u16BufferIndex++;
  printf("Eth_UpdateMessage IP Port No %u\n", Eth_GMFPM_Channel[u8_ChannelNum].u16_remote_portNum);

  // IsPDU Present;
  Eth_GMFPM_Channel[u8_ChannelNum].u8_IsPDUPresent = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);

  if ( Eth_GMFPM_Channel[u8_ChannelNum].u8_IsPDUPresent == 1 )
  {
    u16BufferIndex++;
     Eth_GMFPM_Channel[u8_ChannelNum].u8_PDUID_Start_byte = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
    u16BufferIndex++;

    // PDU ID Length;
    Eth_GMFPM_Channel[u8_ChannelNum].u16_PDUID_Length = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
    u16BufferIndex++;

     Eth_GMFPM_Channel[u8_ChannelNum].u8_PDU_Data_Start_byte = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);
    u16BufferIndex++;

    // PDU DataLength
    Eth_GMFPM_Channel[u8_ChannelNum].u16_PDU_DataLength = SharedLib_ExtractDataFromArrayToVar(u8_Buffer, &u16BufferIndex);

  }

  // Check the Token values extracted which should be equal to the ram buffer index

  if ( ( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
  {
    *u16_SDC_RAMBufIndex = u16BufferIndex;
    if(pchannel_no[u8_ChannelNum] == 0 )
    {		               
      pchannel_no[u8_ChannelNum] = create_channel(Eth_GMFPM_Channel[u8_ChannelNum].e_TypeOfProtocol,\
          Eth_GMFPM_Channel[u8_ChannelNum].e_ModeOfEhternet, \
          Eth_GMFPM_Channel[u8_ChannelNum].local_IPAddr, \
          Eth_GMFPM_Channel[u8_ChannelNum].u16_local_PortNum, \
          Eth_GMFPM_Channel[u8_ChannelNum].remote_IPAddr, \
          Eth_GMFPM_Channel[u8_ChannelNum].u16_remote_portNum);   

      u8_Total_No_Channels++;//counting the no.of channels created     
    }		
     printf("pChannel num is %u & ch_no is %d\n",pchannel_no[u8_ChannelNum],u8_ChannelNum);
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
#else
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

#if CURRENT_ZU == ZU_BASE
    
   SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
    TokenHdlr_UpdateResultsBuffer();
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
      return 	TOKEN_PASSED;
  } 
  else 
  {
    //  st_Payload->b_IsDataReadyToTx = false;
    printf("Token D sub type 1 else case entered \n ");

    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_TOKEN_D_SUBTYPE1_UPDATEFAIL;

    *u16_SDC_RAMBufIndex += u16_DataLen;
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    return 	TOKEN_FAILED;
  }
}

/****************************************************************************/
/* @Function:TokenStatus EthMsg_UpdateTokenD_Subtype2                      	*/
/* @brief  : 															    */
/*           				                                                */
/* @return : 				                                                */
/****************************************************************************/

TokenStatus EthMsg_UpdateTokenD_Subtype2(uint8_t *Buf, uint16_t *u16_SDC_RAMBufIndex)
{

  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0;

  ResultFormat_Length st_TestData;
  uint8_t u8_PayloadIndexNum = 0;
  uint16_t u16_Cnt = 0;
  uint8_t u8_ChannelNum = 0;

  Eth_CRC_Counter_Modes e_ConfigType = ETHERNET_DISABLEALL;

  ETH_Message_Struct *st_Payload;


#if (CURRENT_ZU == ZU_BASE)
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

//  *u16_SDC_RAMBufIndex += 2;
  u16BufferIndex = *u16_SDC_RAMBufIndex;
  // Loop to find out complete frame data length
  while (Buf[u16BufferIndex] != PERCENTAGE) 
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Copy channel number
  u8_ChannelNum = (uint8_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  u16BufferIndex++;
 
  st_Payload = (ETH_Message_Struct *) &Eth_GMFPM_Channel[u8_ChannelNum].st_PayloadCfg;

  // Copy frame periodicity
  st_Payload->u16_Periodicity = ((uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex));
  printf("Eth_UpdateMessage st_Payload->u16_Periodicity %d\n",st_Payload->u16_Periodicity);
  u16BufferIndex++;

  // Copy frame data length
  st_Payload->u16_DataLength = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  printf("Eth_UpdateMessage st_Payload->u16_DataLength  %d\n",st_Payload->u16_DataLength );
  u16BufferIndex++;

  // Copy the data from the token.
  u16_Cnt = SharedLib_ExtractPayload(Buf, &u16BufferIndex, &st_Payload->u8_Payload[0], st_Payload->u16_DataLength);
  printf("Eth_UpdateMessage u16_Cnt  %d\n",u16_Cnt );
  u16BufferIndex++;

  // Check whether data has been copied properly or not.
  if ( u16_Cnt == st_Payload->u16_DataLength ) 
  {
    st_Payload->b_IsDataReadyToTx = true;
  }
  else
  {
    st_Payload->b_IsDataReadyToTx = false;
  }

  e_ConfigType = (Eth_CRC_Counter_Modes) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  printf("Eth_UpdateMessage e_ConfigType  %d\n",e_ConfigType );

  switch (e_ConfigType) 
  {
    case ETHERNET_ONLYCRC_EN: 
      {
        u16BufferIndex++;

        // Extract CRC start byte position from token
        st_Payload->u16_CRC_StartBitPos = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract CRC polynomial type from token
        st_Payload->e_CRC_Type = (CRC_Polynomial) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);

        // Enable the CRC check
        st_Payload->b_IsCRCcheckEnabled = true;
        printf("Eth_UpdateMessage st_Payload->b_IsCRCcheckEnabled  %d u16_CRC_StartBitPos %d\n",st_Payload->b_IsCRCcheckEnabled,st_Payload->u16_CRC_StartBitPos  );

        break;
      }

    case ETHERNET_ONLYCOUNTER_EN: 
      {
        u16BufferIndex++;

        // Extract the Counter start bit position from token
        st_Payload->u16_CounterStartBitPos = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract the Counter length from token
        st_Payload->u8_CounterLength = (uint8_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract the min Counter from token
        st_Payload->u32_MinCount = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract the max Counter from token
        st_Payload->u32_MaxCount = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract the Counter step increment from token
        st_Payload->u32_CounterStepIncrement = SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        //u16BufferIndex++;
        printf("Eth_UpdateMessage u16_CounterStartBitPos  %d u32_MaxCount %d\n",st_Payload->u16_CounterStartBitPos,st_Payload->u32_MaxCount  );


        // Enable the Counter check
        st_Payload->b_IsCounterEnabled = true;
        break;
      }

    case ETHERNET_BOTHCRCCOUNTER_EN: 
      {
        u16BufferIndex++;

        // Extract CRC start byte position from token
        st_Payload->u16_CRC_StartBitPos = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract CRC polynomial type from token
        st_Payload->e_CRC_Type = (CRC_Polynomial) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Enable the CRC check
        st_Payload->b_IsCRCcheckEnabled = true;

        // Extract the Counter start bit position from token
        st_Payload->u16_CounterStartBitPos = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract the Counter length from token
        st_Payload->u8_CounterLength = (uint8_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;

        // Extract the min Counter from token
        st_Payload->u32_MinCount = SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);
        u16BufferIndex++;

        // Extract the max Counter from token
        st_Payload->u32_MaxCount = SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);
        u16BufferIndex++;

        // Extract the Counter step increment from token
        st_Payload->u32_CounterStepIncrement = SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);


        printf("Eth_UpdateMessage ETHERNET_BOTHCRCCOUNTER_EN %d  %d %d %d %d %d %d \n",st_Payload->u16_CRC_StartBitPos, \
            st_Payload->e_CRC_Type,st_Payload->u16_CounterStartBitPos,st_Payload->u8_CounterLength, \
            st_Payload->u32_MinCount,st_Payload->u32_MaxCount,st_Payload->u32_CounterStepIncrement \
            );
        // Enable the Counter check
        st_Payload->b_IsCounterEnabled = true;
        break;
      }

    default:
      {
        // Do not update the buffer index as its the last byte.= *u16_SDC_RAMBufIndex
        printf("Eth_UpdateMessage default case e_ConfigType  %d\n",e_ConfigType );
        break;
      }
  }

  // TODO Make this as sub/standard function
  if (( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
  {
    //printf("Token D Sub type 2  *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex  \n");      

    //Set Tx Data
    bool ret = set_tx_data(pchannel_no[u8_ChannelNum],st_Payload->u8_Payload,st_Payload->u16_DataLength);
    //printf("Token D Sub type 2  ret values ret1 %d \n",ret);

    //Set Tx Period
    ret = set_tx_period(pchannel_no[u8_ChannelNum],st_Payload->u16_Periodicity);
    //printf("Token D Sub type 2  ret values ret2 %d \n",ret);

#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
#else
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif

    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

#if CURRENT_ZU == ZU_BASE
    printf("Token D Sub type 2 Enterd in #if CURRENT_ZU == ZU_BASE \n");

    *u16_SDC_RAMBufIndex = u16BufferIndex;
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);

#else
    TokenHdlr_UpdateResultsBuffer();
    //TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
      return 	TOKEN_FAILED;
  } 
  else 
  {
    printf("Token D Sub type 2  else case entered \n");
    // st_Payload->b_IsDataReadyToTx = false;

    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_TOKEN_D_SUBTYPE2_UPDATEFAIL;

    *u16_SDC_RAMBufIndex += u16_DataLen;
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    return 	TOKEN_FAILED;
  }
  
}

