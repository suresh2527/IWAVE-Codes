/*
 * sharedlib.c
 *
 *  Created on: Mar 20, 2020
 *      Author: srinivasa.santosh
 */
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include "sharedlib.h"


/**************************************************************************************/
/* @Function: Ether_ExtractPayload                                                    */
/* @brief  : Function to extract the payload data from tokens and combine tokens by   */
/*           nibbles till it finds percentage operator                                */
/*                                                                                    */
/* @param[in] : Buff - Input buffer from which the data need to be copied             */
/* @param[out]: u16_BufIndex - Buffer index which need to be used to copy the data    */
/* @param[out]: CopyBuff - Output buffer where the data copied from input buffer      */
/* @param[in] : u16_DataLen - Data length which we need to copy                       */
/* @return : void                                                                     */
/**************************************************************************************/
uint16_t SharedLib_ExtractPayload(uint8_t* Buff, uint16_t *u16_BufIndex, uint8_t* CopyBuff, uint16_t u16_DataLen)
{
  uint8_t u8_ctr = 0, u8_GenVar = 0;
  uint16_t u16_Cnt = 0;

  for(u16_Cnt = 0; u16_Cnt < u16_DataLen; u16_Cnt++)
  {
    // Checking for the last byte in the token and copying the data.
    if((Buff[*u16_BufIndex] != PERCENTAGE) && (Buff[*u16_BufIndex + 1] != PERCENTAGE))
    {
      // Merge the data into bytes.
      for(u8_ctr = 0; u8_ctr < 2; u8_ctr++)
      {
        if((Buff[*u16_BufIndex] > 0x40) && (Buff[*u16_BufIndex] < 0x47))
        {
          u8_GenVar = ((u8_GenVar << 4) | (uint8_t)(Buff[*u16_BufIndex] - 0x37));
        }
        else
        {
          u8_GenVar = ((u8_GenVar << 4) | (uint8_t)(Buff[*u16_BufIndex] - 0x30));
        }
        (*u16_BufIndex)++;
      }
      CopyBuff[u16_Cnt] = u8_GenVar;
    }
    else
    {
      break;
    }
  }

  return u16_Cnt;
}


/**************************************************************************************/
/* @Function: SharedLib_ExtractDataFromArrayToVar                                     */
/* @brief  : Function to extract the data from tokens and combine tokens by nibbles   */
/*           till it finds comma operator                                             */
/*                                                                                    */
/* @param[in] : u8_BuffPtr - Input buffer from which the data need to be copied       */
/* @param[out]: u16_BufIndex - Buffer index which need to be used to copy the data    */
/* @return : returns extracted data                                                   */
/**************************************************************************************/
uint32_t SharedLib_ExtractDataFromArrayToVar ( uint8_t* u8_BuffPtr, uint16_t *u16_BufIndex)
{
  uint32_t u32_Var = 0;
  uint8_t u8_Cnt = 0;

  //printf("SharedLib_..u8_BuffPtr at entry 0x%x \n", u8_BuffPtr[*u16_BufIndex] );

  // Extract the data until the comma operator appears
  while((u8_BuffPtr[*u16_BufIndex] != COMMA) && (u8_BuffPtr[*u16_BufIndex] != PERCENTAGE)
      && (u8_BuffPtr[*u16_BufIndex] != DOT) && (u8_BuffPtr[*u16_BufIndex] != COLON))
  {
    // Check for hex value limit from 0x0A to 0x0F
    if((u8_BuffPtr[*u16_BufIndex] > 0x40) && (u8_BuffPtr[*u16_BufIndex] < 0x47))
    {
      //printf("SharedLib_ if part \n");
      u32_Var = ((u32_Var << 4) | (uint8_t)(u8_BuffPtr[*u16_BufIndex] - 0x37));
    }
    else
    {
      //printf("SharedLib_ else part \n");
      u32_Var = ((u32_Var << 4) | (uint8_t)(u8_BuffPtr[*u16_BufIndex] - 0x30));
    }

    //printf("SharedLib_..u8_BuffPtr in loop 0x%x and u16_BufIndex \n", u8_BuffPtr[*u16_BufIndex]);
    (*u16_BufIndex)++;
    u8_Cnt++;
  }
  //printf("SharedLib_..u8_Cnt %d and buf ind...%d\n", u8_Cnt,(*u16_BufIndex));
  return u32_Var;
}

/**************************************************************************************/
/* @Function: SharedLib_ExtractMsgFromArray                                           */
/* @brief  : Function to extract the Message from tokens and combine tokens by nibbles*/
/*           till it finds comma operator                                             */
/*                                                                                    */
/* @param[in] : u8_SrcBuffPtr - Input buffer from which the data need to be copied    */
/* @param[in] : u8_DesBuffPtr - Output buffer to which the data will be copied        */
/* @param[out]: u16_BufIndex - Buffer index which need to be used to copy the data    */
/* @return : returns data length                                                      */
/**************************************************************************************/
uint8_t SharedLib_ExtractMsgFromArray(uint8_t* u8_SrcBuffPtr, uint8_t* u8_DesBuffPtr, uint16_t *u16_BufIndex)
{
  uint8_t u8_Cnt = 0, u8_DataLen = 0;

  // Extract the data until the comma operator appears
  while((u8_SrcBuffPtr[*u16_BufIndex] != COMMA) && (u8_SrcBuffPtr[*u16_BufIndex] != PERCENTAGE)
      && (u8_SrcBuffPtr[*u16_BufIndex] != DOT))
  {
    // Check for hex value limit from 0x0A to 0x0F
    if((u8_SrcBuffPtr[*u16_BufIndex] > 0x40) && (u8_SrcBuffPtr[*u16_BufIndex] < 0x47))
    {
      u8_DesBuffPtr[u8_DataLen] = ((u8_DesBuffPtr[u8_DataLen] << 4) | (uint8_t)(u8_SrcBuffPtr[*u16_BufIndex] - 0x37));
    }
    else
    {
      u8_DesBuffPtr[u8_DataLen] = ((u8_DesBuffPtr[u8_DataLen] << 4) | (uint8_t)(u8_SrcBuffPtr[*u16_BufIndex] - 0x30));
    }
    (*u16_BufIndex)++;
    ++u8_Cnt;

    // Check for count to increment data length which points next byte
    if(u8_Cnt == 2)
    {
      u8_DataLen++;
      u8_Cnt = 0;
    }
  }
  return u8_DataLen;
}

/*******************************************************************************************/
/* @Function: SharedLib_ExtractDataFromArrayToArray                                        */
/* @brief  : Function to extract the data from input Array and keeps in output array       */
/*           from the given input bit position to requested number of bits                 */
/*                                                                                         */
/* @param[in] : u8_InPutBuffPtr - Input buffer from which the data need to be copied       */
/* @param[out]: u8_OutPutBuffPtr- Output buffer to which the data need to be copied        */
/* @param[in] : u16_StartBitPos - Start bit position from where the data need to be copied */
/* @param[in] : u16_NumOfBitsToRead - Number of bits to be copied from input buffer        */
/* @return : returns copied data count                                                     */
/*******************************************************************************************/
uint16_t SharedLib_ExtractDataFromArrayToArray(uint8_t* u8_InPutBuffPtr, uint8_t* u8_OutPutBuffPtr, uint16_t u16_StartBitPos, uint16_t u16_NumOfBitsToRead)
{
  uint16_t u16_BuffIndexCtr = 0;
  uint16_t u16_BytePos = 0;
  uint16_t u16_NoOfBytesToRead = 0, u16_EndBitPos = 0;
  uint8_t  u8_BitPos = 0, u8_LastByteDiff = 0;
  uint16_t u16_CopiedDataCnt = 0;

  // Extract the copy data start bit position and byte position
  u8_BitPos  = u16_StartBitPos % BITS_PER_BYTE;
  u16_BytePos = u16_StartBitPos / BITS_PER_BYTE;

  // Extract Number of bytes to read, end bit position in buffer also last byte difference which is used to find the bit position.
  u16_NoOfBytesToRead = u16_NumOfBitsToRead / BITS_PER_BYTE;
  u16_EndBitPos       = u16_NumOfBitsToRead % BITS_PER_BYTE;
  u8_LastByteDiff     = BITS_PER_BYTE - u8_BitPos;

  // Copy the data from input buffer to output buffer using bit and byte position
  for ( u16_BuffIndexCtr = 0; u16_BuffIndexCtr < u16_NoOfBytesToRead; u16_BuffIndexCtr++)
  {
    u8_OutPutBuffPtr[u16_BuffIndexCtr] = ((u8_InPutBuffPtr[u16_BytePos] >> u8_BitPos) | (u8_InPutBuffPtr[u16_BytePos+1] << u8_LastByteDiff));
    u16_BytePos++;
    u16_CopiedDataCnt++;
  }

  // Check for end bit position and copy the last byte data.
  if(u16_EndBitPos != 0)
  {
    // Check whether the data is shared between two bytes or single byte.
    if(u16_EndBitPos < u8_LastByteDiff)
    {
      u8_OutPutBuffPtr[u16_BuffIndexCtr] = (u8_InPutBuffPtr[u16_BytePos] >> u8_BitPos);
    }
    else
    {
      u8_OutPutBuffPtr[u16_BuffIndexCtr] = ((u8_InPutBuffPtr[u16_BytePos] >> u8_BitPos) | (u8_InPutBuffPtr[u16_BytePos+1] << u8_LastByteDiff));
    }
    u16_CopiedDataCnt++;

    // Apply bit masking to clear extra bit data
    u8_OutPutBuffPtr[u16_BuffIndexCtr] = (u8_OutPutBuffPtr[u16_BuffIndexCtr] & (~(0xFF << u16_EndBitPos)));
  }

  return (u16_CopiedDataCnt);
}


/*******************************************************************************************/
/* @Function: SharedLib_UpdateDataToBuffer                                                 */
/* @brief  : Function to copy the data input data in array from given bit position         */
/*                                                                                         */
/* @param[in] : u8_BufferPtr - Input buffer where we need to copy the data                 */
/* @param[out]: u32_DataToBeCopied- Data which need to be copied                           */
/* @param[in] : u16_BitPosition - Start bit position from where the data need to be copied */
/* @param[in] : u8_NoOfBits - Number of bits to be copied from input variable              */
/* @return : void                                                                          */
/*******************************************************************************************/
void SharedLib_UpdateDataToBuffer(uint8_t* u8_BufferPtr, uint32_t u32_DataToBeCopied, uint16_t u16_BitPosition, uint8_t u8_NoOfBits)
{
  uint8_t u8_Index = 0, u8_ShiftIndex = 0;
  uint8_t u8_BytePos = 0, u8_BitPos = 0;
  uint8_t u8_NoOfBytesToCopy = 0;
  volatile uint8_t u8_LocalCopy = 0;
  volatile uint8_t u8_mask = 0;

  // Extract the copy data start bit position and byte position
  u8_BitPos = u16_BitPosition % BITS_PER_BYTE;
  u8_BytePos = u16_BitPosition / BITS_PER_BYTE;

  // Extract Number of bytes to copy
  u8_NoOfBytesToCopy = u8_NoOfBits / BITS_PER_BYTE;

  // Copy the initial bytes
  //u8_LocalCopy = (uint8_t)((((uint8_t)u8_BufferPtr[u8_BytePos] << (BITS_PER_BYTE - u8_BitPos)) & 0xFF) >> (BITS_PER_BYTE - u8_BitPos));
  //u8_BufferPtr[u8_BytePos] = (uint8_t)(u32_DataToBeCopied << u8_BitPos);
  u8_mask = ~(((1 << u8_NoOfBits) -1) << u8_BitPos);
  u8_BufferPtr[u8_BytePos] = (u8_BufferPtr[u8_BytePos] & u8_mask);
  u8_LocalCopy = (uint8_t)(u32_DataToBeCopied << u8_BitPos);
  u8_BufferPtr[u8_BytePos] |= u8_LocalCopy;
  u8_BytePos++;

  // Copy the rest bytes if the data count is more than 1 byte.
  for(u8_Index = 1; u8_Index < u8_NoOfBytesToCopy; u8_Index++)
  {
    u8_ShiftIndex = (BITS_PER_BYTE*u8_Index)-u8_BitPos;
    u8_BufferPtr[u8_BytePos] = (uint8_t)(u32_DataToBeCopied >> u8_ShiftIndex) & (0xFF);
    u8_BytePos++;
  }

  if(u8_BitPos != 0 )
  {
    // Copy the extra bits to array if the byte position is not from start of byte.
    u8_LocalCopy = (u8_BufferPtr[u8_BytePos] >> u8_BitPos) << u8_BitPos;
    u8_ShiftIndex = ((BITS_PER_BYTE*u8_Index) - u8_BitPos);
    u8_BufferPtr[u8_BytePos] = (uint8_t)(u32_DataToBeCopied >> u8_ShiftIndex) & (DATAMASK >> u8_ShiftIndex);
    u8_BufferPtr[u8_BytePos] |= u8_LocalCopy;
  }
}


/***************************************************************************
 * Function Name        : SharedLib_Pow
 *
 * Interface Description: This local function will calculate x raise to the power n
 *
 * Return Value         : none
 *
 ****************************************************************************/
uint32_t SharedLib_Pow(uint8_t x,uint8_t n)
{
  uint8_t i;
  uint32_t u32number = 1;

  for (i = 0; i < n; ++i)
  {
    u32number *= x;
  }

  return(u32number);
}

/***************************************************************************
 * Function Name        : SharedLib_DPow
 *
 * Interface Description: This local function will calculate x raise to the power y
 *
 * Return Value         : none
 *
 ****************************************************************************/
float SharedLib_DPow(float x,uint8_t y)
{
  uint8_t j;

  float f32number = 1;

  for (j = 0; j < y; ++j)
  {
    f32number *= x;
  }

  return(f32number);
}

/***************************************************************************
 * Function Name        : SharedLib_DivideBy10
 *
 * Interface Description: This local function will calculate divide by 10
 *
 * Return Value         : none
 *
 ****************************************************************************/
uint32_t SharedLib_DivideBy10(uint32_t input)
{
  //we're multiplying by a close approximation of 1/10 * 2^32 and then removing the 2^32
  uint64_t factor = 0x1999999A;//1/10 * 2^32

  factor = factor * input;
  factor = factor >> 32;

  return factor;
}

/*******************************************************************************
 * Function Name: 	SharedLib_CalculateCRC16
 * Summary:   		Generate 16-bits CRC
 * Interval: 		None
 * Source :  		CANMsgHandler.c
 * Note:			                                         16   12   5
 this is the CCITT CRC 16 polynomial X  + X  + X  + 1.
 This works out to be 0x1021, but the way the algorithm works
 lets us use 0x8408 (the reverse of the bit pattern).  The high
 bit is always assumed to be set, thus we only use 16 bits to
 represent the 17 bit value.
 * Version:          1.60
 *******************************************************************************/

uint16_t SharedLib_CalculateCRC16(uint8_t *data_p, uint16_t u16length)
{
  uint8_t i;
  uint16_t data;
  uint16_t crc = 0xffff;

  if (u16length == 0)
    return (~crc);

  do
  {
    for (i=0, data=(uint16_t)0xff & *data_p++;i < 8; i++, data >>= 1)
    {
      if ((crc & 0x0001) ^ (data & 0x0001))
        crc = (crc >> 1) ^ POLY;//POLY = 0x8408
      else  crc >>= 1;
    }
  } while (--u16length);

  crc = ~crc;
  data = crc;
  crc = (crc << 8) | (data >> 8 & 0xff);
  return (crc);
}
/**************************************************************************************/
/* @Function: SharedLib_CalculateCRCLookupTable8bit                                   */
/* @brief  : Function to pick CRC from lookup table                                   */
/*                                                                                    */
/* @param[in] : u8_BufferPtr - Input buffer for which CRC need to be calculated       */
/* @param[out]: u8_DataLength - Buffer data length                                    */
/* @return : u8_Crc - returns calculated CRC                                          */
/**************************************************************************************/
uint8_t SharedLib_CalculateCRCLookupTable8bit(uint32_t u32_CounterValue)
{
  uint8_t u8_Crc = 0x00;

  u8_Crc = (0x0F - u32_CounterValue) | 0xF0;

  return(u8_Crc);
}
/**************************************************************************************/
/* @Function: SharedLib_CalculateCRCPoly8                                             */
/* @brief  : Function to calculate CRC with 8 bit polynomial                          */
/*                                                                                    */
/* @param[in] : u8_BufferPtr - Input buffer for which CRC need to be calculated       */
/* @param[out]: u8_DataLength - Buffer data length                                    */
/* @return : u8_Crc - returns calculated CRC                                          */
/**************************************************************************************/
uint8_t SharedLib_CalculateCRCPoly8(uint8_t* u8_BufferPtr, uint8_t u8_DataLength, uint8_t u8_CrcPolynomial)
{
  uint8_t u8_Crc =  CAN_CRC8_INITIALVALUE_ZERO;// Changes done for DCU
  uint8_t u8_Index = 0, u8_InnerLoop = 0;

  for(u8_Index = 0; u8_Index < u8_DataLength; u8_Index++)
  {
    u8_Crc ^= u8_BufferPtr[u8_Index];

    for(u8_InnerLoop = 0; u8_InnerLoop < BITS_PER_BYTE; u8_InnerLoop++)
    {
      if( (u8_Crc & CAN_CRC8_MASKVALUE) > 0 )
      {
        u8_Crc = ((u8_Crc << 1) ^ u8_CrcPolynomial);
      }
      else
      {
        u8_Crc = (u8_Crc << 1);
      }
    }
  }

 // u8_Crc = u8_Crc ^ CAN_CRC8_XORVALUE_ZERO;// Changes done for DCU -- Prabhu (13th Jan.2026)

  return(u8_Crc);
}


/**************************************************************************************/
/* @Function: SharedLib_CalculateCRCPoly16                                            */
/* @brief  : Function to calculate CRC with 16 bit polynomial                         */
/*                                                                                    */
/* @param[in] : u8_BufferPtr - Input buffer for which CRC need to be calculated       */
/* @param[out]: u8_DataLength - Buffer data length                                    */
/* @return : u16_Crc - returns calculated CRC                                         */
/**************************************************************************************/
uint16_t SharedLib_CalculateCRCPoly16(uint8_t* u8_BufferPtr, uint8_t u8_DataLength)
{
  uint16_t u16_Crc = CAN_CRC16_INITIALVALUE;
  uint8_t u8_Index = 0, u8_InnerLoop = 0;

  for (u8_Index = 0; u8_Index < u8_DataLength; u8_Index++)
  {
    u16_Crc ^= ((uint16_t)u8_BufferPtr[u8_Index] << BITS_PER_BYTE);

    for (u8_InnerLoop = 0; u8_InnerLoop < BITS_PER_BYTE; u8_InnerLoop++)
    {
      if( (u16_Crc & CAN_CRC16_MASKVALUE) > 0 )
      {
        u16_Crc = ((u16_Crc << 1) ^ CAN_CRC16_POLYNOMIAL_0x1021 );
      }
      else
      {
        u16_Crc = (u16_Crc << 1);
      }
    }
  }
  u16_Crc = u16_Crc ^ CAN_CRC16_XORVALUE;

  return(u16_Crc);
}

/**************************************************************************************/
/* @Function: SharedLib_CalculateCRCPoly32                                            */
/* @brief  : Function to calculate CRC with 32 bit polynomial                         */
/*                                                                                    */
/* @param[in] : u8_BufferPtr - Input buffer for which CRC need to be calculated       */
/* @param[out]: u8_DataLength - Buffer data length                                    */
/* @return : u32_Crc - returns calculated CRC                                         */
/**************************************************************************************/
uint32_t SharedLib_CalculateCRCPoly32(uint8_t* u8_BufferPtr, uint8_t u8_DataLength, uint32_t u32_CrcPolynomial)
{
  uint32_t u32_Crc = CAN_CRC32_INITIALVALUE;
  uint8_t u8_Index = 0, u8_InnerLoop = 0;

  for(u8_Index = 0; u8_Index < u8_DataLength; u8_Index++)
  {

    u32_Crc ^=  ( 0xFF & (uint32_t)u8_BufferPtr[u8_Index] );


    for ( u8_InnerLoop = 0; u8_InnerLoop < BITS_PER_BYTE; u8_InnerLoop++ )
    {

      if ( ( u32_Crc & CAN_CRC32_MASKVALUE ) > 0 )
      {
        u32_Crc = ((u32_Crc >> 1) ^ u32_CrcPolynomial);
      }
      else
      {
        u32_Crc = (u32_Crc >> 1);
      }
    }
  }
  u32_Crc = u32_Crc ^ CAN_CRC32_XORVALUE;


  return(u32_Crc);
}

/**************************************************************************************/
/* @Function: SharedLib_CalculateCRCPoly64                                            */
/* @brief  : Function to calculate CRC with 64 bit polynomial                         */
/*                                                                                    */
/* @param[in] : u8_BufferPtr - Input buffer for which CRC need to be calculated       */
/* @param[out]: u8_DataLength - Buffer data length                                    */
/* @return : u64_Crc - returns calculated CRC                                         */
/**************************************************************************************/
uint64_t SharedLib_CalculateCRCPoly64(uint8_t* u8_BufferPtr, uint8_t u8_DataLength)
{
  uint64_t u64_Crc = CAN_CRC64_INITIALVALUE;
  uint8_t u8_Index = 0, u8_InnerLoop = 0;

  for(u8_Index = 0; u8_Index < u8_DataLength; u8_Index++)
  {
    u64_Crc ^=  ( 0xFF & (uint64_t)u8_BufferPtr[u8_Index] );

    for(u8_InnerLoop = 0; u8_InnerLoop < BITS_PER_BYTE; u8_InnerLoop++)
    {
      if( (u64_Crc & CAN_CRC64_MASKVALUE) > 0 )
      {
        u64_Crc = ((u64_Crc >> 1) ^ CAN_CRC64_POLYNOMIAL);
      }
      else
      {
        u64_Crc = (u64_Crc >> 1);
      }
    }
  }

  u64_Crc = u64_Crc ^ CAN_CRC64_XORVALUE;

  return(u64_Crc);
}

/**
 *
 */
uint16_t SharedLib_CalculateByteFromBit(uint16_t u16_BitNumber)
{
  div_t div_result;

  if(u16_BitNumber < 8)
  {
    //should return 1 byte
    return 0;
  }
  else
  {
    div_result = div(u16_BitNumber, 8);
    div_result.quot = (div_result.rem > 0)?(div_result.quot+1):div_result.quot;
    return (div_result.quot);
  }
}

/**
 *
 */
BytePosStruct SharedLib_CalculateMotorolaStartEndByte(uint16_t u16StartBit, uint16_t u16SignalLen)
{
  uint16_t u16_Temp_1 = 0, u16_Temp_2 = 0, u16_Temp_3 = 0;
  BytePosStruct st_BytePos;

  st_BytePos.u16_EndBytePos = (u16StartBit >> 0x03);

  if(st_BytePos.u16_EndBytePos == 0)
  {
    st_BytePos.u16_StartBytePos = 0;
  }
  else
  {
    if( (u16SignalLen) <= (BITS_PER_BYTE - (u16StartBit % BITS_PER_BYTE)) )
    {
      st_BytePos.u16_StartBytePos = st_BytePos.u16_EndBytePos;
    }
    else
    {
      //if the signal is spread across multiple bytes, come here!
      u16_Temp_1 = (BITS_PER_BYTE - (u16StartBit % BITS_PER_BYTE));
      u16_Temp_2 = u16SignalLen - u16_Temp_1;
      u16_Temp_3 = (u16_Temp_2 >> 0x03);

      if (u16_Temp_2 % BITS_PER_BYTE)
      {
        u16_Temp_3 = u16_Temp_3 + 1;
      }
      st_BytePos.u16_StartBytePos = st_BytePos.u16_EndBytePos - u16_Temp_3; //find the start byte
    }
  }
  st_BytePos.u16_TotalLen = ((st_BytePos.u16_EndBytePos - st_BytePos.u16_StartBytePos ) + 1u);

  return st_BytePos;
}



/*
 *
 *
 */

uint16_t SharedLib_ExtractDatafromArray ( uint8_t* u8_InputBufferPtr, uint8_t* u8_OutputBufferPtr, uint16_t u16_StartBitPos, uint16_t u16_NumOfBitsToRead, uint8_t u8_ByteOrder,uint8_t u8_reverse_array)
{
  uint16_t u16_TempVar = 0, u16StartByte = 0, u16EndByte = 0, u16Length = 0;
  /* 
     This buffer was made large as E token (length in bits field) 
     is 1000 ; A crash was seen ;Hence fixed
   */
  uint8_t u8_TempBuffeer[1500] = {0x00};
  uint16_t u16_BuffIndexCtr = 0, u16_EndBitPos = 0;
  uint8_t  u8_LastByteDiff = 0, u8_BitPos = 0;
  uint16_t u16_CopiedDataCnt = 0, u16_BytePos = 0;

  /*Motorola Format Start Byte and End Byte Calculation*/
  if(u8_ByteOrder == SHAREDLIB_MOTOROAL)
  {
    u16EndByte = (u16_StartBitPos >> 0x03);

    if(u16EndByte == 0)
    {
      u16StartByte = 0;
    }

    else
    {
      if((u16_NumOfBitsToRead) <= (BITS_PER_BYTE - (u16_StartBitPos % BITS_PER_BYTE)) )
      {
        u16StartByte = u16EndByte;
      }

      else
      {
        u16_TempVar = ((u16_NumOfBitsToRead - (BITS_PER_BYTE - (u16_StartBitPos % BITS_PER_BYTE))) >> 0x03);

        if (((u16_NumOfBitsToRead - (BITS_PER_BYTE - (u16_StartBitPos % BITS_PER_BYTE)))) % BITS_PER_BYTE)
        {
          u16_TempVar ++;
        }

        u16StartByte = u16EndByte - u16_TempVar; //find the start byte
      }
    }

    u16Length = u16EndByte - u16StartByte + 1;
    memcpy(u8_TempBuffeer, (u8_InputBufferPtr + u16StartByte), u16Length);
    SharedLib_ReverseArray(u8_TempBuffeer, 0, u16Length -1);
  }

  /*Intel Format Start Byte and End Byte Calculation*/
  else
  {
    u16StartByte  = u16_StartBitPos / BITS_PER_BYTE;
    u16_TempVar = u16_NumOfBitsToRead / BITS_PER_BYTE;
    u16EndByte = u16StartByte + u16_TempVar;
    u16Length = u16EndByte - u16StartByte + 1;
    //printf("SharedLib_Extra 1 u16Length %d, u16StartByte %d u16_NumOfBitsToRead %d u16_TempVar %d\n",u16Length,u16StartByte,u16_NumOfBitsToRead,u16_TempVar);
    memcpy(u8_TempBuffeer, (u8_InputBufferPtr + u16StartByte), u16Length);
#if 0
    for ( u16_BuffIndexCtr = 0; u16_BuffIndexCtr < u16_TempVar;u16_BuffIndexCtr++)
    {
      printf("u8_TempBuffeer 0x%x\n",u8_TempBuffeer[u16_BuffIndexCtr]);
    }
#endif 

  }


  u8_BitPos  = u16_StartBitPos % BITS_PER_BYTE;
  u16_EndBitPos       = u16_NumOfBitsToRead % BITS_PER_BYTE;
  u8_LastByteDiff     = BITS_PER_BYTE - u8_BitPos;
  u16_BytePos = 0;

  // Copy the data from input buffer to output buffer using bit and byte position
  for ( u16_BuffIndexCtr = 0; u16_BuffIndexCtr < u16Length - 1; u16_BuffIndexCtr++)
  {
    u8_OutputBufferPtr[u16_BuffIndexCtr] = ((u8_TempBuffeer[u16_BytePos] >> u8_BitPos) | (u8_TempBuffeer[u16_BytePos + 1] << u8_LastByteDiff));
    u16_BytePos++;
    u16_CopiedDataCnt++;
  }

  //printf("SharedLib_Extra 2..  u16_BuffIndexCtr ,u16_BytePos ..%d %d \n",u16_BuffIndexCtr , u16_BytePos );
  // Check for end bit position and copy the last byte data.
#if 0
  for ( u16_BuffIndexCtr = 0; u16_BuffIndexCtr < u16_TempVar;u16_BuffIndexCtr++)
  {
    printf("2 u8_TempBuffeer 0x%x\n",u8_OutputBufferPtr[u16_BuffIndexCtr]);
  }
#endif
  if (u16_EndBitPos != 0)
  {
    // Check whether the data is shared between two bytes or single byte.
    if(u16_EndBitPos < u8_LastByteDiff)
    {
      u8_OutputBufferPtr[u16_BuffIndexCtr] = (u8_TempBuffeer[u16_BytePos] >> u8_BitPos );
    }
    else
    {
      u8_OutputBufferPtr[u16_BuffIndexCtr] = ((u8_TempBuffeer[u16_BytePos] >> u8_BitPos) | (u8_TempBuffeer[u16_BytePos+1] << u8_LastByteDiff));
    }
    u16_CopiedDataCnt++;

    // Apply bit masking to clear extra bit data
    u8_OutputBufferPtr[u16_BuffIndexCtr] = (u8_OutputBufferPtr[u16_BuffIndexCtr] & (~(0xFF << u16_EndBitPos)));
  }
#if 0
  for ( u16_BuffIndexCtr = 0; u16_BuffIndexCtr < u16_TempVar;u16_BuffIndexCtr++)
  {
    printf("3 u8_TempBuffeer 0x%x\n",u8_OutputBufferPtr[u16_BuffIndexCtr]);
  }
#endif 

  if ( u8_reverse_array == 1 ) //--- VIP purpose its changed 
  {
    SharedLib_ReverseArray(u8_OutputBufferPtr, 0, u16_CopiedDataCnt - 1);
  }

  return u16_CopiedDataCnt;
}

/*
 *
 *
 */
void SharedLib_ReverseArray(uint8_t* u8_InputBufferPtr, uint16_t u16_StartPos, uint16_t u16_EndPos)
{
  uint8_t u8_Temp;

  while (u16_StartPos < u16_EndPos)
  {
    u8_Temp = u8_InputBufferPtr[u16_StartPos];
    u8_InputBufferPtr[u16_StartPos] = u8_InputBufferPtr[u16_EndPos];
    u8_InputBufferPtr[u16_EndPos] = u8_Temp;
    u16_StartPos++;
    u16_EndPos--;
  }
}



/**
 * @brief Safely extracts an arbitrary bitfield from an input byte array.
 * @param u8_InputBufferPtr   Pointer to raw received CAN buffer (64 bytes for FD)
 * @param u8_OutputBufferPtr  Pointer to destination result buffer
 * @param u16_StartBitPos     The bit position where the signal starts
 * @param u16_NumOfBitsToRead Total number of bits to extract
 * @param u8_ByteOrder        1 = Motorola/Big Endian, 0 = Intel/Little Endian
 * @param u8_reverse_array    1 = Invert output byte order at the end, 0 = Keep natural layout
 * @return uint16_t           Number of bytes written to the output buffer
 */
uint16_t SharedLib_ExtractDatafromArray_new(uint8_t* u8_InputBufferPtr, uint8_t* u8_OutputBufferPtr, 
                                        uint16_t u16_StartBitPos, uint16_t u16_NumOfBitsToRead, 
                                        uint8_t u8_ByteOrder, uint8_t u8_reverse_array)
{
    // Sanity checks to prevent memory faults
    if (!u8_InputBufferPtr || !u8_OutputBufferPtr || u16_NumOfBitsToRead == 0)
    {
        return 0;
    }

    uint16_t u16_BitExtractedBits = 0;
    uint16_t u16_OutByteIdx = 0;

    // Calculate exactly how many bytes the output will require (ceiling division)
    uint16_t u16_ExpectedOutBytes = (u16_NumOfBitsToRead + 7) / BITS_PER_BYTE;

    // Initialize the destination segment to clear out stale memory
    for (uint16_t i = 0; i < u16_ExpectedOutBytes; i++)
    {
        u8_OutputBufferPtr[i] = 0x00;
    }

    // Extract exactly bit by bit to cleanly abstract byte/bit boundaries
    while (u16_BitExtractedBits < u16_NumOfBitsToRead)
    {
        uint16_t u16_TargetSrcBit = 0;
        
        if (u8_ByteOrder == SHAREDLIB_MOTOROAL)
        {
            /* 
             * Motorola Standard (Big Endian):
             * Signals run backward across byte segments relative to their start bit.
             * Example: Start bit 12, length 8. 
             * Bits read sequentially: 12, 13, 14, 15, 8, 9, 10, 11 (Standard DBC layout)
             */
            int32_t s32_BytePos = (int32_t)(u16_StartBitPos / BITS_PER_BYTE);
            int32_t s32_BitOffset = (int32_t)(u16_StartBitPos % BITS_PER_BYTE);
            
            // Move backward across the buffer as we read bits forward
            int32_t s32_BitIndexInSignal = (int32_t)u16_BitExtractedBits;
            int32_t s32_CurrentBitOffset = s32_BitOffset - (s32_BitIndexInSignal % BITS_PER_BYTE);
            int32_t s32_CurrentByteOffset = s32_BytePos + (s32_BitIndexInSignal / BITS_PER_BYTE);
            
            if (s32_CurrentBitOffset < 0)
            {
                s32_CurrentBitOffset += BITS_PER_BYTE;
                s32_CurrentByteOffset -= 2 * (s32_BitIndexInSignal / BITS_PER_BYTE) + 1; 
                // Adjusts for standard CAN matrix layout mappings
                // Alternate direct mapping formula depending on your DBC spec format:
                // s32_CurrentByteOffset = (u16_StartBitPos - u16_BitExtractedBits) / BITS_PER_BYTE;
            }
            
            // Simplified direct standard layout check:
            int32_t s32_DirectCalc = (int32_t)u16_StartBitPos - (int32_t)u16_BitExtractedBits;
            if (s32_DirectCalc < 0) 
            {
                break; // Boundary safety check
            }
            u16_TargetSrcBit = (uint16_t)s32_DirectCalc;
        }
        else
        {
            // Intel Standard (Little Endian):
            // Bit fields run forward sequentially without complex layout transformations
            u16_TargetSrcBit = u16_StartBitPos + u16_BitExtractedBits;
        }

        uint16_t u16_SrcBytePos  = u16_TargetSrcBit / BITS_PER_BYTE;
        uint8_t  u8_SrcBitOffset = u16_TargetSrcBit % BITS_PER_BYTE;

        // Isolate the single target bit from source array
        uint8_t u8_BitVal = (u8_InputBufferPtr[u16_SrcBytePos] >> u8_SrcBitOffset) & 0x01;

        // Map it directly into its packed spot inside the destination byte sequence
        uint8_t u8_DstBitOffset = u16_BitExtractedBits % BITS_PER_BYTE;
        u16_OutByteIdx          = u16_BitExtractedBits / BITS_PER_BYTE;

        u8_OutputBufferPtr[u16_OutByteIdx] |= (u8_BitVal << u8_DstBitOffset);
        
        u16_BitExtractedBits++;
    }

    // Final written output calculation
    uint16_t u16_CopiedDataCnt = (u16_BitExtractedBits + 7) / BITS_PER_BYTE;

    // Apply custom post-processing byte swap if explicitly forced by the platform configuration
    if (u8_reverse_array == 1 && u16_CopiedDataCnt > 1)
    {
        SharedLib_ReverseArray(u8_OutputBufferPtr, 0, u16_CopiedDataCnt - 1);
    }

    return u16_CopiedDataCnt;
}

/**************************************************************************************/
/* @Function: SharedLib_CopyVarToBuff                                                 */
/* @brief  : Function to copy input variable to buffer(Big endane)                    */
/*                                                                                    */
/* @param[in] : u32_InVar - Input variable which needs to be copied to output buffer  */
/* @param[out] : u8_OutBuf - Output buffer to which the variable need to be copied    */
/* @param[in]: u8_NoBytes - Number of bytes which needs to be extract and copy        */
/* @return : u8_Cnt - returns data length                                             */
/**************************************************************************************/
uint8_t SharedLib_CopyVarToBuff(uint32_t u32_InVar, uint8_t *u8_OutBuf, uint8_t u8_NoBytes)
{
  uint8_t u8_Cnt = 0;

  for(u8_Cnt = 0; u8_Cnt < u8_NoBytes; u8_Cnt++)
  {
    u8_OutBuf[u8_Cnt] = (uint8_t)(u32_InVar >> ((u8_NoBytes - (u8_Cnt + 1)) * 8));
  }

  return u8_Cnt;
}

/**************************************************************************************/
/* @Function: SharedLib_CopyBuffToVar                                                 */
/* @brief  : Function to copy input buffer to variable(Big endane)                    */
/*                                                                                    */
/* @param[in] : u8_InBuf - Output buffer to which the variable need to be copied      */
/* @param[in]: u8_NoBytes - Number of bytes which needs to be extract and copy        */
/* @return : u32_Var - returns data                                                   */
/**************************************************************************************/
uint32_t SharedLib_CopyBuffToVar(uint8_t *u8_InBuf, uint8_t u8_NoBytes)
{
  uint8_t u8_Cnt = 0;
  uint32_t u32_Var = 0;

  for(u8_Cnt = 0; u8_Cnt < u8_NoBytes; u8_Cnt++)
  {
    u32_Var |= ((uint32_t)u8_InBuf[u8_Cnt] << ((u8_NoBytes - (u8_Cnt + 1)) * 8));
  }
  return u32_Var;
}
