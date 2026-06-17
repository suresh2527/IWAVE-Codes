/*
 * sharedlib.h
 *
 *  Created on: Mar 20, 2020
 *      Author: srinivasa.santosh
 */

#ifndef SHAREDLIB_SHAREDLIB_H_
#define SHAREDLIB_SHAREDLIB_H_

#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>

#define DOT									   0x2E//ASCII of '.'
#define PERCENTAGE             0x25//ASCII of 'PERCENTAGE'
#define NEWLINE								 0x0A//ASCII of 'LINE FEED'
#define CARRIAGE_RETURN				 0x0D//ASCII of 'CARRIAGE_RETURN'
#define COMMA								   0x2C//ASCII of 'COMMA'
#define HIPHEN								 0x2D//ASCII of 'HIPHEN or -ve symbol'
#define DECIMAL								 0x2E//ASCII of 'DECIMAL'
#define HASHTAG								 0x23//ASCII of 'HASHTAG'
#define COLON								   0x3A//ASCII of 'COLON'
#define POLY								   0x8408

#define CAN_CRC8_POLYNOMIAL_0x1D               0x1D
#define CAN_CRC8_POLYNOMIAL_0x2F               0x2F
#define CAN_CRC8_INITIALVALUE_NORMAL           0xFF
#define CAN_CRC8_XORVALUE_NORMAL               0xFF
#define CAN_CRC8_INITIALVALUE_ZERO		       0x00
#define CAN_CRC8_XORVALUE_ZERO                 0x00
#define CAN_CRC8_MASKVALUE                     0x80

#define CAN_CRC16_POLYNOMIAL_0x1021            0x1021
#define CAN_CRC16_POLYNOMIAL_0x8408            0x8408

#define CAN_CRC16_INITIALVALUE                 0xFFFF
#define CAN_CRC16_XORVALUE                     0x0000
#define CAN_CRC16_MASKVALUE                    0x8000

#define CAN_CRC32_POLYNOMIAL_0x04C11DB7        (0x04C11DB7uL)
#define CAN_CRC32_POLYNOMIAL_0XF4ACFB13        (0XF4ACFB13uL)
#define CAN_CRC32_INITIALVALUE                 (0xFFFFFFFFuL)
#define CAN_CRC32_XORVALUE                     (0xFFFFFFFFuL)
#define CAN_CRC32_MASKVALUE                    0x1

#define CAN_CRC64_POLYNOMIAL				   (0x42F0E1EBA9EA3693uLL)
#define CAN_CRC64_INITIALVALUE				   (0xFFFFFFFFFFFFFFFFuLL)
#define CAN_CRC64_XORVALUE					   (0xFFFFFFFFFFFFFFFFuLL)
#define CAN_CRC64_MASKVALUE					   0x1

#define DATAMASK                               0xFFFFFFFF

// Macro to indicate bits per byte
#define BITS_PER_BYTE                          8
#define CRC_BITLENGTH_8BIT                     8

#define SettoUpperNibble(x)					   (x<<4)

typedef struct BytePosStruct
{
	uint16_t u16_StartBytePos;
	uint16_t u16_EndBytePos;
	uint16_t u16_TotalLen;
}BytePosStruct;

typedef enum CRC_Polynomial
{
	CRC_POLYNOMIAL_8_BITTYPE1 = 0,
	CRC_POLYNOMIAL_8_BITTYPE2,
	CRC_POLYNOMIAL_16_BIT,
	CRC_POLYNOMIAL_32_BITTYPE1,
	CRC_POLYNOMIAL_32_BITTYPE2,
	CRC_POLYNOMIAL_64_BIT,
	CRC_LOOKUP_TABLE_8BIT
}CRC_Polynomial;

typedef enum SharedLib_ByteOrder{
	SHAREDLIB_INTEL = 0,
	SHAREDLIB_MOTOROAL,
}SharedLib_ByteOrder;

uint32_t SharedLib_ExtractDataFromArrayToVar(uint8_t* u8_BuffPtr, uint16_t *u16_BufIndex);

uint8_t SharedLib_ExtractMsgFromArray(uint8_t* u8_SrcBuffPtr, uint8_t* u8_DesBuffPtr, uint16_t *u16_BufIndex);

uint16_t SharedLib_ExtractDataFromArrayToArray(uint8_t* u8_InPutBuffPtr, uint8_t* u8_OutPutBuffPtr, uint16_t u16_StartBitPos, uint16_t u16_NumOfBitsToRead);

void SharedLib_UpdateDataToBuffer(uint8_t* u8_BufferPtr, uint32_t u32_DataToBeCopied, uint16_t u16_BitPosition, uint8_t u8_NoOfBits);

float SharedLib_DPow(float x,uint8_t y);

uint32_t SharedLib_Pow(uint8_t x,uint8_t n);

uint32_t SharedLib_DivideBy10(uint32_t input);

uint16_t SharedLib_CalculateCRC16(uint8_t *data_p, uint16_t u16length);

uint8_t SharedLib_CalculateCRCPoly8(uint8_t* u8_BufferPtr, uint8_t u8_DataLength, uint8_t u8_CrcPolynomial);

uint16_t SharedLib_CalculateCRCPoly16(uint8_t* u8_BufferPtr, uint8_t u8_DataLength);

uint32_t SharedLib_CalculateCRCPoly32(uint8_t* u8_BufferPtr, uint8_t u8_DataLength, uint32_t u32_CrcPolynomial);

uint64_t SharedLib_CalculateCRCPoly64(uint8_t* u8_BufferPtr, uint8_t u8_DataLength);

uint8_t SharedLib_CalculateCRCLookupTable8bit(uint32_t u32_CounterValue);

uint16_t SharedLib_CalculateByteFromBit(uint16_t u16_BitNumber);

BytePosStruct SharedLib_CalculateMotorolaStartEndByte(uint16_t u16_SignalPos, uint16_t u16_SignalLen);

uint16_t SharedLib_ExtractDatafromArray ( uint8_t* u8_InputBufferPtr, uint8_t* u8_OutputBufferPtr, uint16_t u16_StartBitPos, uint16_t u16_NumOfBitsToRead, uint8_t u8_ByteOrder,uint8_t u8_reverse_array);
uint16_t SharedLib_ExtractDatafromArray_new ( uint8_t* u8_InputBufferPtr, uint8_t* u8_OutputBufferPtr, uint16_t u16_StartBitPos, uint16_t u16_NumOfBitsToRead, uint8_t u8_ByteOrder,uint8_t u8_reverse_array);

void SharedLib_ReverseArray(uint8_t* u8_InputBufferPtr, uint16_t u16_StartPos, uint16_t u16_EndPos);

uint8_t SharedLib_CopyVarToBuff(uint32_t u32_InVar, uint8_t *u8_OutBuf, uint8_t u8_NoBytes);

uint32_t SharedLib_CopyBuffToVar(uint8_t *u8_InBuf, uint8_t u8_NoBytes);

uint16_t SharedLib_ExtractPayload(uint8_t* Buff, uint16_t *u16_BufIndex, uint8_t* CopyBuff, uint16_t u16_DataLen);

#endif /* SHAREDLIB_SHAREDLIB_H_ */
