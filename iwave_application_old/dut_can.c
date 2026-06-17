#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <net/if.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/can/bcm.h>
#include <linux/can/error.h>


#include "dut_can.h"
#include "diag_app.h"

extern diag_app_ctx_t diag_ctx;
uint8_t u8_PeriodicCANMsgCnt = 0;
static bool b_StartPeriodicFrames;
bool b_StartCanWakeupFrames;
static bool b_IsTransmitSingleShotMsg ;
static uint8_t u8_SingleShotCANMsgCnt = 0;

static CANHdlr_PeriodicMsgStruct st_CAN_PeriodicMsgList[CANHDLR_PERIODIC_CANMSGCNT_MAX];

static uint8_t u8_CAN_RxBuffer[CANHDLR_CAN_RX_BUFFSIZE];

uint8_t u8_TxDataParcerBuf[CANHDLR_CAN_DATALEN_MAX];

static uint8_t u8_RxDataParcerBuf[CANHDLR_CAN_DATALEN_MAX];

static CANHdlr_CANMsgStruct st_CANMsgStruct;

static uint8_t u8_CAN_Tx_Channels[CANHDLR_PERIODIC_CANMSGCNT_MAX_ALL];
static uint8_t u8_CAN_Tx_Channels_Index = 0;
static uint8_t u8_CAN_Rx_Channels[CANHDLR_MAX_CAN_CHANNEL];
static uint8_t u8_CAN_Rx_Channels_Index = 0;

struct canfd_channel channels[CANHDLR_MAX_CAN_CHANNEL];

extern uint8_t canwakeup; 

/**************************************************************************************
 * @Function:    remove_duplicates
 * @Brief:       Removes duplicate values from an unsorted 1D array in-place.
 * 
 * @param:       arr[] - The array to process
 * @param:       size  - Current number of elements in the array
 * @return:      uint8_t - The new size of the array after removal
 **************************************************************************************/
uint8_t remove_duplicates(uint8_t arr[], uint8_t size) 
{
    int i, j, k;
 
    // Step through each element in the array
    for (i = 0; i < size; i++) {
        
        // Compare current element (i) with all subsequent elements (j)
        for (j = i + 1; j < size; j++) {
            
            // If a match is found, it's a duplicate
            if (arr[i] == arr[j]) {
                
                // Shift all following elements one position to the left
                for (k = j; k < size - 1; k++) {
                    arr[k] = arr[k + 1];
                }
                
                // Decrement size since one element was removed
                size--; 
                
                // Stay at the same index 'j' for the next iteration 
                // to check the new element shifted into this position
                j--; 
            }
        }
    }
    
    // Return the updated count of unique elements
    return size;
}

/**************************************************************************************/
/* @Function: CANHdlr_UpdateCounter                                                       */
/* @brief  : Function to update counter to CAN frames                                 */
/* @param[in]: st_CanBuff- CAN Structure where we need to update counter values       */
/* @return : void                                                                     */
/**************************************************************************************/
void CANHdlr_UpdateCounter ( CANHdlr_PeriodicMsgStruct *st_CanBuff )
{
  uint32_t u32_Counter = 0;
  uint8_t u8SatrtByte = 0;

  // Take local copy of current counter for reference
  // TODO ??? Anand ; should we start with min value here;
  // here it starts with zero as it is global variable..
 
  if ( st_CanBuff->u32_CurrentCounterValue == 0 )
  {
    st_CanBuff->u32_CurrentCounterValue = st_CanBuff->u32_MinCount;
  }
 // printf("CANHdlr_UpdateCounter u32_CounterStepIncrement is %x & u32_MaxCount is %x & u32_MinCount is %x & u32_CurrentCounterValue is %x\n " ,\
			st_CanBuff->u32_CounterStepIncrement,st_CanBuff->u32_MaxCount,st_CanBuff->u32_MinCount,st_CanBuff->u32_CurrentCounterValue);
  // Check for counter limitations and update the counter
  if((st_CanBuff->u32_CurrentCounterValue + st_CanBuff->u32_CounterStepIncrement) > st_CanBuff->u32_MaxCount)
  {
    st_CanBuff->u32_CurrentCounterValue = st_CanBuff->u32_MinCount;
  }
  else
  {
    st_CanBuff->u32_CurrentCounterValue += st_CanBuff->u32_CounterStepIncrement;
  }

  // Converting bit position to byte position.
  // Here reducing the length by 1 because the ECU byte counting starts from 1 to number of bytes
  // Where as the Nest byte counting starts from 0 to number of bytes.
  u8SatrtByte = (st_CanBuff->u16_CounterStartBitPos / 8);

  // Adding PDU data start position as the buffer contains PDU id and data length parameters
  // Here counter start position is considered from the end of PDU data length.
  //u8SatrtByte += u16_CRCBytePos;



  //TODO: counter cannot be 32bits always..Anand done;
  if ( st_CanBuff->u8_CounterLength >= 32 )
  {
    st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte++] = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue >> 24) & 0xFF);
    st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte++] = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue >> 16) & 0xFF);
    st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte++] = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue >> 8 ) & 0xFF);
    st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte]   = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue) & 0xFF);
  }
  else if (( st_CanBuff->u8_CounterLength >= 16 ))
  {
    st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte++] = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue >> 8 ) & 0xFF);
    st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte]   = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue) & 0xFF);
  }
  else
  {
	//printf("CANHdlr_UpdateCounter entered else case\n");
	st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte]   = (uint8_t) ((st_CanBuff->u32_CurrentCounterValue) );
	//printf("CANHdlr_UpdateCounter st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte]  is %x\n",st_CanBuff->st_Transmit.u8_CANdata[u8SatrtByte] );
  }

  // Update the counter value to CAN frame.
  //SharedLib_UpdateDataToBuffer(&st_CanBuff->st_Transmit.u8_CANdata[0], st_CanBuff->u32_CurrentCounterValue, st_CanBuff->u16_CounterStartBitPos, );

  st_CanBuff->b_IsCounterUpdated = true;
}


/**************************************************************************************/
/* @Function: CANHdlr_UpdateCRC                                                         */
/* @brief  : Function to update CRC to CAN frames                                     */
/* @param[in]: st_CanBuff- CAN Structure where we need to update CRC values           */
/* @return : void                                                                     */
/**************************************************************************************/
void CANHdlr_UpdateCRC(CANHdlr_PeriodicMsgStruct *st_CanBuff)
{
  uint8_t u8_crc = 0, u8_CrcPoly = 0;
  uint16_t u16_CRCBytePos = 0, u16_CRCDataLength = 0, u16_TimeStampBytePos = 0;
  static uint16_t u16_CurrentTimeStamp = 7100;

  // Converting bit position to byte position.
  // Here reducing the length by 1 because the ECU byte counting starts from 1 to number of bytes
  // Where as the Nest byte counting starts from 0 to number of bytes.
  u16_CRCDataLength = (st_CanBuff->u16_CRC_StartBitPos / BITS_PER_BYTE);
	
  // Adding PDU data start position as the buffer contains PDU id and data length parameters
  // Which is not part of CRC calculations.
  //Enable and disable this for checking- Anand;iff we comment this CRC will get inserted at zerpth location in payload
  u16_CRCBytePos = u16_CRCDataLength;// + u16_CRCBytePos;

  //#warning Time stamp is test code and need to modify once the requirement comes.
 // u16_TimeStampBytePos = u16_CRCBytePos - 2;
 // u16_CurrentTimeStamp += 10;




  // Check CRC type and calculate the CRC accordingly
 // printf("CANHdlr_UpdateCRCandCounter CRC !!! %d \n",st_CanBuff->e_CRC_Type);
  //printf("CANHdlr_UpdateCRCandCounter CRC before !!! %d %d\n",u16_CRCDataLength,u16_CRCBytePos,u8_crc );
  switch(st_CanBuff->e_CRC_Type)
  {
    case CRC_POLYNOMIAL_8_BITTYPE1:
    case CRC_POLYNOMIAL_8_BITTYPE2:
      {
        // Check for polynomial and parse to crc function
        if (st_CanBuff->e_CRC_Type == CRC_POLYNOMIAL_8_BITTYPE1)
        {
         // printf("CANHdlr_UpdateCRC CRC_POLYNOMIAL_8_BITTYPE1 entered\n");
			u8_CrcPoly = CAN_CRC8_POLYNOMIAL_0x1D;
        }
        else
        {
          u8_CrcPoly = CAN_CRC8_POLYNOMIAL_0x2F;
        }
	//	st_CanBuff->st_Transmit.u8_CANdata[0] = 0xCB;
		st_CanBuff->st_Transmit.u8_CANdata[0] = st_CanBuff->u8_CRC_Initial_Value;
	//	printf("st_CanBuff->st_Transmit.u8_CANdata[0] is %x\n",st_CanBuff->st_Transmit.u8_CANdata[0]);
        // Calculate the CRC for input frame
       // u8_crc = SharedLib_CalculateCRCPoly8(&st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos], u16_CRCDataLength, u8_CrcPoly);
	   u8_crc = SharedLib_CalculateCRCPoly8(&st_CanBuff->st_Transmit.u8_CANdata[0], 8, u8_CrcPoly);

        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos] = u8_crc;
      //  printf("CANHdlr_UpdateCRCandCounter CRC !!! %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u8_crc );



        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        //SharedLib_UpdateDataToBuffer(&st_CanBuff->st_Transmit.u8_CANdata[0], (uint32_t)(u8_crc & 0xFF), st_CanBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_8BIT);
        st_CanBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_POLYNOMIAL_16_BIT:
      {
        uint16_t u16_crc = 0;

        //#warning Time stamp is test code and need to modify once the requirement comes.
        // Update TimeStamp
        //st_CanBuff->st_Transmit.u8_CANdata[u16_TimeStampBytePos++] = (uint8_t)(u16_CurrentTimeStamp >> 8);
        //st_CanBuff->st_Transmit.u8_CANdata[u16_TimeStampBytePos]   = (uint8_t)(u16_CurrentTimeStamp);

        u16_crc = SharedLib_CalculateCRCPoly16(&st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos], u16_CRCDataLength);
        //anand u16_crc = SharedLib_CalculateCRCPoly16(&st_CanBuff->st_Transmit.u8_CANdata[0], st_CanBuff->u16_DataLength );


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position;
        // Anand ; u16_CRCBytePos is always zero ;should we insert it at st_CanBuff->u16_CRC_StartBitPos ???;TODO Check??
        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos++] = (uint8_t)(u16_crc >> 8);
        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos]   = (uint8_t)(u16_crc);
        //printf("CANHdlr_UpdateCRCandCounter CRC !!! %d %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u16_crc,st_CanBuff->u16_DataLength,CRC_POLYNOMIAL_16_BIT );

        //SharedLib_UpdateDataToBuffer(&st_CanBuff->st_Transmit.u8_CANdata[0], (uint32_t)(u16_crc & 0xFFFF), st_CanBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_16BIT);
        st_CanBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_POLYNOMIAL_32_BITTYPE1:
    case CRC_POLYNOMIAL_32_BITTYPE2:
      {
        uint32_t u32_crc = 0, u32_CrcPoly = 0;

        // Check for polynomial and parse to crc function
        if ( st_CanBuff->e_CRC_Type == CRC_POLYNOMIAL_32_BITTYPE1 )
        {
          u32_CrcPoly = CAN_CRC32_POLYNOMIAL_0x04C11DB7;
        }
        else
        {
          u32_CrcPoly = CAN_CRC32_POLYNOMIAL_0XF4ACFB13;
        }

        // Calculate the CRC for input frame
        u32_crc = SharedLib_CalculateCRCPoly32(&st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos], u16_CRCDataLength, u32_CrcPoly);
        //printf("CANHdlr_UpdateCRCandCounter CRC !!! %d %d %u %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u32_crc,st_CanBuff->u16_DataLength,u32_CrcPoly );

        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos++] = (uint8_t)(u32_crc >> 24);
        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos++] = (uint8_t)(u32_crc >> 16);
        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos++] = (uint8_t)(u32_crc >> 8);
        st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos]   = (uint8_t)(u32_crc);


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        //SharedLib_UpdateDataToBuffer(&st_CanBuff->st_Transmit.u8_CANdata[0], (uint32_t)u32_crc, st_CanBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_32BIT);
        st_CanBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_POLYNOMIAL_64_BIT:
      {
        uint64_t u64_crc = 0;

        // Calculate the CRC for input frame
        u64_crc = SharedLib_CalculateCRCPoly64(&st_CanBuff->st_Transmit.u8_CANdata[u16_CRCBytePos], u16_CRCDataLength);
        //printf("we dont update crc to payload here !!!!CANHdlr_UpdateCRCandCounter CRC !!! %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u64_crc,st_CanBuff->u16_DataLength );


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        //SharedLib_UpdateDataToBuffer(&st_CanBuff->st_Transmit.u8_CANdata[0], (uint32_t)u64_crc, st_CanBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_64BIT);
        st_CanBuff->b_IsCRCUpdated = true;

        break;
      }

    case CRC_LOOKUP_TABLE_8BIT:
      {
        // Calculate the CRC for input frame
        u8_crc = SharedLib_CalculateCRCLookupTable8bit(st_CanBuff->u32_CurrentCounterValue);
        //printf("Not tested CANHdlr_UpdateCRCandCounter CRC !!! %d %d %d %d \n",u16_CRCDataLength,u16_CRCBytePos,u8_crc,st_CanBuff->u16_DataLength );


        // Update the CRC value in CAN frame.
        // Multiply the byte position to bits per byte as the library function will copy the data as per pit position
        SharedLib_UpdateDataToBuffer(&st_CanBuff->st_Transmit.u8_CANdata[0], (uint32_t)(u8_crc & 0xFF), st_CanBuff->u16_CRC_StartBitPos, CRC_BITLENGTH_8BIT);
        st_CanBuff->b_IsCRCUpdated = true;

        break;
      }
    default:
      break;
  }
}


/**************************************************************************************/
/* @Function: CANHdlr_UpdateCRCandCounter                                                 */
/* @brief  : Function to update CRC and counter to CAN frames                         */
/*                                                                                    */
/* @return : void                                                                     */
/**************************************************************************************/
void CANHdlr_UpdateCRCandCounter( void )
{
  uint8_t u8_msg_count = 0, u8_PayloadIndex = 0, u8_DestAddIndex = 0, u8_PayloadIndexCnt = 0, u8_DestAddressNum = 0;
  CANHdlr_PeriodicMsgStruct *st_DataPtr;
  //  printf("CANHdlr_UpdateCRCandCounter  CANHdlr_UpdateCRCandCounter \n");

  for(u8_msg_count = 0; u8_msg_count <  u8_PeriodicCANMsgCnt; u8_msg_count++) // 
  {
   // if (st_EthPacket[u8_msg_count].b_IsEthernetConfigured)
    {
      /* 
         st_PayloadCfg[0] --- Here we are accesing st_PayloadCfg individually by ech separate Tx 
         thread; Hence for this corresponding call of CANHdlr_UpdateCRCandCounter, we are 
         accessing 0th st_PayloadCfg among ETH_MAX_PDU_ID values;  */
      st_DataPtr = (CANHdlr_PeriodicMsgStruct *)&st_CAN_PeriodicMsgList[u8_msg_count];

      //printf("CANHdlr_UpdateCRCandCounter 1 and 2  ,3 ,4!!! %d and %d and %d and %d\n",\
      st_DataPtr->b_IsCounterEnabled,st_DataPtr->b_IsCRCcheckEnabled,u8_PayloadIndex,u8_msg_count );

      // Check and update counter to CAN frame
      if(st_DataPtr->b_IsCounterEnabled && ( !st_DataPtr->b_IsCounterUpdated ))
     // if ( st_DataPtr->b_IsCounterEnabled )
      {
       // printf("CANHdlr_UpdateCRCandCounter counter !!! \n");
        CANHdlr_UpdateCounter(st_DataPtr);
        // Reset the CRC flag just to make sure re calculate the CRC as per the new counter value
        st_DataPtr->b_IsCRCUpdated = false;
      }

      // Check and update CRC to CAN frame
      if(st_DataPtr->b_IsCRCcheckEnabled && ( !st_DataPtr->b_IsCRCUpdated ))
      //if ( st_DataPtr->b_IsCRCcheckEnabled )
      {
        //printf("CANHdlr_UpdateCRCandCounter CRC !!! \n");
        CANHdlr_UpdateCRC(st_DataPtr);
      }

    }
  }
}
/**************************************************************************************
 * @Function:    init_can_fd_socket
 * @Brief:       Initializes a CAN Flexible Data-rate (FD) socket for a given interface.
 * 
 * @param:       can_interface - String name of the interface (e.g., "can0")
 * @return:      int - The file descriptor for the socket, or -1 on failure
 **************************************************************************************/
int init_can_fd_socket(const char *can_interface) 
{
    int s;
    struct ifreq ifr;
    struct sockaddr_can addr;

    // Create a raw CAN socket using the PF_CAN protocol family
    s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (s < 0) {
        perror("Socket creation failed");
        return -1;
    }

    // Resolve the interface index (e.g., convert "can0" to a system index)
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, can_interface, IFNAMSIZ - 1);
    ifr.ifr_name[IFNAMSIZ - 1] = '\0';

    if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) 
    {
        perror("IOCTL failed");
        close(s);
        return -1;
    }

    // Bind the socket to the specific CAN interface found above
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) 
    {
        perror("Bind failed");
        close(s);
        return -1;
    }

    // Inside your init function:
    can_err_mask_t err_mask = CAN_ERR_BUSOFF; 
    if (setsockopt(s, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask, sizeof(err_mask)) < 0) {
        perror("Error filter setup failed");
    }

    // Enable CAN FD support to allow frames larger than 8 bytes
    int enable_canfd = 1;
    if (setsockopt(s, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd, sizeof(enable_canfd)) < 0) 
    {
        perror("CAN FD enable failed");
        close(s);
        return -1;
    }

    // Set the socket to non-blocking mode so read/write operations don't hang
    int flags = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, flags | O_NONBLOCK);

    return s;
}
/**************************************************************************************
 * @Function:    CAN_Write_Dut
 * @Brief:       Transmits a CAN message to the Device Under Test (DUT) via the 
 *               specified channel, supporting both Standard CAN and CAN FD.
 * 
 * @param:       msg     - Pointer to the transmission message structure containing 
 *                         ID, DLC, data, and FD flags.
 * @param:       channel - Pointer to the channel structure containing the socket 
 *                         file descriptor.
 * @return:      void
 **************************************************************************************/
void CAN_Write_Dut(CANHdlr_TransmitMessage_Struct *msg, struct canfd_channel *channel)
{
    int status;
    static uint16_t threadcnt = 0;
    // Check if the message is flagged for CAN Flexible Data-rate (FD)
    if (msg->b_IsFD == CANHDLR_CAN_FD)
    {
        struct canfd_frame frame;
        memset(&frame, 0, sizeof(frame));

        // Assign the CAN ID and set the Extended Frame Format (EFF) flag if ID > 0x7FF
        frame.can_id = msg->u32_RequestID;
        if (frame.can_id > MAX_11_BIT_CAN_ID_VALUE)
            frame.can_id |= CAN_EFF_FLAG;

        // Set payload length and enable Bit Rate Switching (BRS)
        frame.len = msg->u8_DLC;
        frame.flags |= CANFD_BRS;

        // Copy data from source message to the CAN FD frame buffer
        memcpy(frame.data, msg->u8_CANdata, frame.len);

        // Perform the non-blocking write to the socket
        status = write(channel->sockfd, &frame, sizeof(frame));
      //  printf("CAN_Write_Dut  canfd_frame: channel no %d & status is %d\n",channel->ch_no, status);

    }
    else
    {
        // Handle standard Classical CAN frames (up to 8 bytes)
        struct can_frame frame;
        memset(&frame, 0, sizeof(frame));

        frame.can_id = msg->u32_RequestID;
        if (frame.can_id > MAX_11_BIT_CAN_ID_VALUE)
            frame.can_id |= CAN_EFF_FLAG;

        frame.can_dlc = msg->u8_DLC;
        memcpy(frame.data, msg->u8_CANdata, frame.can_dlc);

        status = write(channel->sockfd, &frame, sizeof(frame));
       //  printf("CAN_Write_Dut  canframe: channel no %d & status is %d\n",channel->ch_no, status);
   }
    // Error Handling
    if (status < 0) 
    {
        if (errno == ENOBUFS) 
        {
            fprintf(stderr, "Buffer stuck (105) on %s. Resetting this channel...\n", channel->can_interface);

            // 1. Close the current broken socket
            close(channel->sockfd);

            // 2. Format a command specifically for this interface (e.g., "can0")
            char cmd[128];
            snprintf(cmd, sizeof(cmd), "ip link set %s down && ip link set %s up", 
                    channel->can_interface, channel->can_interface);
            
            // 3. Execute the reset
            system(cmd);

            // 4. Re-open the socket for this channel only
            channel->sockfd = init_can_fd_socket(channel->can_interface);

            if (channel->sockfd < 0) {
                fprintf(stderr, "Critical: Re-init failed for %s\n", channel->can_interface);
            }
        }

        if (errno != EAGAIN) 
        {
            if (threadcnt++ % 2000 == 0) {
                printf("CAN_Write_Dut Error %d: %s\n", errno, strerror(errno));
            }
        }
    }

}

/**************************************************************************************
 * @Function:	CANHdlr_TransmitPeriodicCANMessage
 * @Brief:		Iterates through a list of periodic messages and transmits them 
 *              based on their individual periodicity timers. Also handles 
 *              high-priority single-shot messages.
 * 
 * @param:      channel - Pointer to the CAN FD channel structure to transmit on
 * @return: 	void
 **************************************************************************************/
void CANHdlr_TransmitPeriodicCANMessage(struct canfd_channel *channel)
{	
	uint8_t u8_Counter = 0;	
	int32_t i32_Ret = 0, result;
	static int32_t flag = 0;
	
	// Loop through all defined periodic CAN messages
	for (u8_Counter = 0; u8_Counter < u8_PeriodicCANMsgCnt; u8_Counter++)				
	{
		// Only process messages assigned to the current channel number
		if ( st_CAN_PeriodicMsgList[u8_Counter].st_Transmit.u8_CANChannel == channel->ch_no ) 
		{
			// Check if message is a specialized 'Wakeup' frame
			if (st_CAN_PeriodicMsgList[u8_Counter].b_Iscanwakeup)
			{
				if(b_StartCanWakeupFrames)
				{
					if( st_CAN_PeriodicMsgList[u8_Counter].u16_Periodicity > 0 ) 
					{							
						// Increment local timer counter
						st_CAN_PeriodicMsgList[u8_Counter].u16_PeriodicityCounter++;

						// Check if timer has reached the defined periodicity limit
						if ( st_CAN_PeriodicMsgList[u8_Counter].u16_Periodicity == st_CAN_PeriodicMsgList[u8_Counter].u16_PeriodicityCounter )
						{	
							CANHdlr_UpdateCRCandCounter();					
							CAN_Write_Dut((CANHdlr_TransmitMessage_Struct*)&st_CAN_PeriodicMsgList[u8_Counter].st_Transmit, channel);
							
							// Reset timer and update status flags
							st_CAN_PeriodicMsgList[u8_Counter].u16_PeriodicityCounter = 0;
							st_CAN_PeriodicMsgList[u8_Counter].b_IsCounterUpdated 	= false;
							st_CAN_PeriodicMsgList[u8_Counter].b_IsCRCUpdated 		= false;
						}								
					}
				}
			}
			else // Handle standard periodic frames
			{
				if(b_StartPeriodicFrames)
				{
					if( st_CAN_PeriodicMsgList[u8_Counter].u16_Periodicity > 0 ) 
					{							
						st_CAN_PeriodicMsgList[u8_Counter].u16_PeriodicityCounter++;

						if ( st_CAN_PeriodicMsgList[u8_Counter].u16_Periodicity == st_CAN_PeriodicMsgList[u8_Counter].u16_PeriodicityCounter )
						{
							CANHdlr_UpdateCRCandCounter();
							CAN_Write_Dut((CANHdlr_TransmitMessage_Struct*)&st_CAN_PeriodicMsgList[u8_Counter].st_Transmit, channel);
							
							st_CAN_PeriodicMsgList[u8_Counter].u16_PeriodicityCounter = 0;
							st_CAN_PeriodicMsgList[u8_Counter].b_IsCounterUpdated 	= false;
							st_CAN_PeriodicMsgList[u8_Counter].b_IsCRCUpdated 		= false;
						}								
					}
				}
			}
		}								
	}		
	
	// Handle single-shot (one-time) message requests
	if(b_IsTransmitSingleShotMsg)
	{	
		if ( st_CANMsgStruct.st_Transmit.u8_CANChannel == channel->ch_no )
		{
			printf("Entered in b_IsTransmitSingleShotMsg \n");
			CAN_Write_Dut((CANHdlr_TransmitMessage_Struct*)&st_CANMsgStruct.st_Transmit, channel);
			
			// Clear the flag to prevent re-transmission
			b_IsTransmitSingleShotMsg = false;
		}
	}
}

/**************************************************************************************
 * @Function:    Read_CAN
 * @Brief:       Reads incoming CAN/CAN FD frames from the socket and checks if they 
 *               match a pending request's expected Response ID.
 * 
 * @param:       channel - Pointer to the channel structure containing the socket FD
 * @return:      void
 **************************************************************************************/
#if 0
void Read_CAN(struct canfd_channel *channel)
{
	int rcvd_bytes;

	// Handle CAN Flexible Data-rate (FD) frames
	if (st_CANMsgStruct.st_Transmit.b_IsFD == CANHDLR_CAN_FD )
	{
		struct canfd_frame fd_frame;
		rcvd_bytes = read(channel->sockfd, &fd_frame, sizeof(struct canfd_frame));
        printf("Read_CAN fd_frame: received bytes is %d\n",rcvd_bytes);
		// Only process if data was read and the system is actively waiting for a response
		if ( (rcvd_bytes > 0)  && ( st_CANMsgStruct.e_RX_ResponseState == CANHDLR_WAIT_FOR_RESPONSE ) )
		{					
			// Mask out status bits (like EFF/RTR) and compare with expected Response ID
			if(st_CANMsgStruct.st_Transmit.u32_ResponseID == (fd_frame.can_id & Ext_Id_Mask))
			{		
                printf("received data id is %x\n",)		
				// Copy received payload into the global Rx buffer starting from the defined position
				memcpy(u8_CAN_RxBuffer, &fd_frame.data[CANHDLR_DUT_FRAME_DATA_STARTPOS], rcvd_bytes);
				
				// Transition state machine to signal data is ready for processing
				st_CANMsgStruct.e_RX_ResponseState = CANHDLR_RESPONSE_RECEIVED;		
            
                for(int i =0 ; i < rcvd_bytes ;i++)
                {
                    printf("Read_CAN fd_frame: data is 0x%x \n",u8_CAN_RxBuffer[i]);
                }
            
			}
		}
	}
	else // Handle Standard Classical CAN frames
	{
		struct can_frame std_frame;
		rcvd_bytes = read(channel->sockfd, &std_frame, sizeof(struct can_frame));
		printf("Read_CAN std_frame: received bytes is %d\n",rcvd_bytes);
		if (rcvd_bytes > 0)  
		{	
            printf("Read_CAN : received bytes is %d\n",rcvd_bytes);
			// Check for ID match; if found, reset ResponseID to prevent duplicate processing
			if(st_CANMsgStruct.st_Transmit.u32_ResponseID == std_frame.can_id)
			{
				st_CANMsgStruct.st_Transmit.u32_ResponseID = 0xFFFFFFFF;
				
				memcpy(u8_CAN_RxBuffer, &std_frame.data[CANHDLR_DUT_FRAME_DATA_STARTPOS], rcvd_bytes);
				st_CANMsgStruct.e_RX_ResponseState = CANHDLR_RESPONSE_RECEIVED;
                for(int i =0 ; i < rcvd_bytes ;i++)
                {
                    printf("Read_CAN std_frame : data is 0x%x \n",u8_CAN_RxBuffer[i]);
                }
            
			}
		}
	}
}
    #endif

    void Read_CAN(struct canfd_channel *channel)
{
    int rcvd_bytes;

    // Check state guard early to save processing cycles
    if (st_CANMsgStruct.e_RX_ResponseState != CANHDLR_WAIT_FOR_RESPONSE)
    {
        return; 
    }

    // Handle CAN Flexible Data-rate (FD) frames
    if (st_CANMsgStruct.st_Transmit.b_IsFD == CANHDLR_CAN_FD)
    {
        struct canfd_frame fd_frame;
        rcvd_bytes = read(channel->sockfd, &fd_frame, sizeof(struct canfd_frame));
        printf("Read_CAN fd_frame: received bytes is %d\n", rcvd_bytes);

        if (rcvd_bytes > 0)
        {					
            // Mask out status bits and compare with expected Response ID
            if (st_CANMsgStruct.st_Transmit.u32_ResponseID == (fd_frame.can_id & Ext_Id_Mask))
            {		
                printf("received data id is %x\n", (fd_frame.can_id & Ext_Id_Mask)); // FIXED: Added missing argument
                
                // Calculate safe payload copy length based on the starting offset
                if (fd_frame.len > CANHDLR_DUT_FRAME_DATA_STARTPOS) {
                    int copy_len = fd_frame.len - CANHDLR_DUT_FRAME_DATA_STARTPOS;
                    
                    memcpy(u8_CAN_RxBuffer, &fd_frame.data[CANHDLR_DUT_FRAME_DATA_STARTPOS], copy_len); // FIXED: Copy payload len, not struct size
                    st_CANMsgStruct.e_RX_ResponseState = CANHDLR_RESPONSE_RECEIVED;		
                
                    for (int i = 0; i < copy_len; i++)
                    {
                        printf("Read_CAN fd_frame: data is 0x%x \n", u8_CAN_RxBuffer[i]);
                    }
                }
            }
        }
    }
    else // Handle Standard Classical CAN frames
    {
        struct can_frame std_frame;
        rcvd_bytes = read(channel->sockfd, &std_frame, sizeof(struct can_frame));
        printf("Read_CAN std_frame: received bytes is %d\n", rcvd_bytes);

        if (rcvd_bytes > 0)  
        {	
            // FIXED: Applied Ext_Id_Mask to handle extended/standard bits uniformly
            if (st_CANMsgStruct.st_Transmit.u32_ResponseID == (std_frame.can_id & Ext_Id_Mask))
            {
                st_CANMsgStruct.st_Transmit.u32_ResponseID = 0xFFFFFFFF;
                
                if (std_frame.can_dlc > CANHDLR_DUT_FRAME_DATA_STARTPOS) {
                    int copy_len = std_frame.can_dlc - CANHDLR_DUT_FRAME_DATA_STARTPOS;
                    
                    memcpy(u8_CAN_RxBuffer, &std_frame.data[CANHDLR_DUT_FRAME_DATA_STARTPOS], copy_len); // FIXED: Copy dlc size, not struct size
                    st_CANMsgStruct.e_RX_ResponseState = CANHDLR_RESPONSE_RECEIVED;
                    
                    for (int i = 0; i < copy_len; i++)
                    {
                        printf("Read_CAN std_frame : data is 0x%x \n", u8_CAN_RxBuffer[i]);
                    }
                }
            }
        }
    }
}

/**************************************************************************************
 * @Function:	canfd_thread
 * @Brief:		Thread worker function that manages high-precision periodic CAN 
 *              communication (1ms cycle) using mutex synchronization and 
 *              absolute timing.
 * 
 * @param:      arg - Pointer to a canfd_channel structure defining the target interface
 * @return: 	void* - Standard pthread return (unused in infinite loop)
 **************************************************************************************/
void *canfd_thread(void *arg) 
{
    struct canfd_channel *channel = (struct canfd_channel *)arg;
    struct timespec next_time;

    // Get current monotonic clock time to establish a baseline for periodic execution
    clock_gettime(CLOCK_MONOTONIC, &next_time);

    while (1) 
    {
        // Enter critical section to check for active read/write requests
        pthread_mutex_lock(&channel->mutex);

        // Wait efficiently for a signal if both read and write are currently disabled
        while (!(channel->read || channel->write))
            pthread_cond_wait(&channel->cond, &channel->mutex);

        // Snapshot the flags to minimize time spent holding the lock
        int do_read  = channel->read;
        int do_write = channel->write;

        pthread_mutex_unlock(&channel->mutex);

        // Process transmissions (Periodic and Single-Shot)
        if (do_write)
        {
          //  printf("do_write -->Thread %ld: can interface is %s \n",pthread_self(), channel->can_interface);
            CANHdlr_TransmitPeriodicCANMessage(channel);
        }
        // Process incoming messages
        if (do_read)
        {
          //  printf("do_read --->Thread %ld: can interface is %s \n",pthread_self(), channel->can_interface);
            Read_CAN(channel);
        }
        // Calculate the next wake-up time (exactly 1ms from the start of the current cycle)
        next_time.tv_nsec += 1000000; // Add 1,000,000 nanoseconds
        if (next_time.tv_nsec >= 1000000000) {
            next_time.tv_sec++;
            next_time.tv_nsec -= 1000000000;
        }


        // Sleep until the exact absolute time calculated to avoid drift over time
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_time, NULL);
        
    }
}

/**************************************************************************************
 * @Function:    destroy_all_threads
 * @Brief:       Gracefully stops, joins, and cleans up resources for all active 
 *               CAN FD threads and sockets.
 * 
 * @return:      void
 **************************************************************************************/ 
void destroy_all_threads(void)
{
    // Signal all threads to stop processing (sets internal stop/exit flags)
    stop_all_threads(&channels[0]);

    // Iterate through all available CAN channels
    for (int i = 0; i < CANHDLR_MAX_CAN_CHANNEL; i++) 
    {
        // Wait for each specific thread to finish its current execution cycle and exit
        pthread_join(channels[i].thread, NULL);
        
        // Release the socket file descriptor back to the operating system
        close(channels[i].sockfd);
    }
}
/**************************************************************************************
 * @Function:    start_stop_threads
 * @Brief:       Enables or disables communication (Read/Write) for specific CAN 
 *               channels by updating flags and signaling waiting threads.
 * 
 * @param:       channels[]       - Array of CAN channel control structures
 * @param:       tx_rx_channels[] - List of channel indices to be updated
 * @param:       len              - Number of items in tx_rx_channels array
 * @param:       read             - Boolean to enable/disable reading
 * @param:       write            - Boolean to enable/disable writing
 * @return:      void
 **************************************************************************************/ 
void start_stop_threads(struct canfd_channel *channels, uint8_t tx_rx_channels[], uint8_t len, bool read, bool write) 
{
    // Filter out duplicate channel indices to avoid redundant mutex operations
    uint8_t size = remove_duplicates(tx_rx_channels, len);

    // Iterate through the unique list of channels to update their state
    for (int index = 0; index < size; index++)
    {       
        int ch_no = tx_rx_channels[index];

        // Safely update thread control flags under mutex protection
        pthread_mutex_lock(&channels[ch_no].mutex);
        
        channels[ch_no].read = read;   // Update Read permission
        channels[ch_no].write = write; // Update Write permission
        
        // Wake the specific thread if it is currently blocked on pthread_cond_wait
        pthread_cond_signal(&channels[ch_no].cond);  
        
        pthread_mutex_unlock(&channels[ch_no].mutex);
    }
}

/**************************************************************************************
 * @Function:    stop_all_threads
 * @Brief:       Disables communication across all available CAN channels by 
 *               resetting read and write flags for every thread.
 * 
 * @param:       channels - Pointer to the array of CAN FD channel structures
 * @return:      void
 **************************************************************************************/ 
void stop_all_threads(struct canfd_channel *channels) 
{
    // Iterate through every possible CAN channel defined in the system
    for (int ch_no = 0; ch_no < CANHDLR_MAX_CAN_CHANNEL; ch_no++) 
    {
        // Lock the specific channel's mutex to ensure thread-safe flag updates
        pthread_mutex_lock(&channels[ch_no].mutex);
        
        // Disable both Read and Write operations for the thread
        channels[ch_no].read = false;
        channels[ch_no].write = false; 
        
        // Release the lock so the thread can see the updated status
        pthread_mutex_unlock(&channels[ch_no].mutex);
    }
}

/**************************************************************************************
 * @Function:    dutcaninit
 * @Brief:       Initializes the CAN FD socket, sets up synchronization primitives, 
 *               and spawns the dedicated worker thread for a specific CAN channel.
 * 
 * @param:       ch_no        - Internal index for the channel in the channels array
 * @param:       interface_no - The physical interface number (e.g., 0 for "can0")
 * @return:      void
 **************************************************************************************/
void dutcaninit(uint8_t ch_no, uint8_t interface_no)
{
    // Assign the internal channel tracking ID
    channels[ch_no].ch_no = ch_no;

    // Construct the interface string (e.g., "can0", "can1")
    snprintf(channels[ch_no].can_interface, sizeof(channels[ch_no].can_interface), "can%d", interface_no);

    // Only initialize if the socket is not already open
    if (channels[ch_no].sockfd <= 0)
    {
        // Open and configure the raw CAN FD socket
        channels[ch_no].sockfd = init_can_fd_socket(channels[ch_no].can_interface);

        if (channels[ch_no].sockfd < 0) 
        {
            fprintf(stderr, "CAN init failed for %s\n", channels[ch_no].can_interface);
            return;
        }

        // Initialize thread synchronization objects (Mutex and Condition Variable)
        pthread_mutex_init(&channels[ch_no].mutex, NULL);
        pthread_cond_init(&channels[ch_no].cond, NULL);

        // Set initial state to idle (no active communication)
        channels[ch_no].read = false;
        channels[ch_no].write = false;

        // Create the background thread to handle 1ms periodic processing
        if (pthread_create(&channels[ch_no].thread, NULL, canfd_thread, &channels[ch_no]) != 0)
        {
            perror("Thread create failed");
            // Note: In a production environment, consider closing the socket here on failure
        }
    }
}
/**************************************************************************************
 * @Function:    CANHdlr_IsCanMsgPresent
 * @Brief:       Searches for a CAN message in an existing list. If the message 
 *               (RequestID + Channel) exists, it updates the entry with new data.
 * 
 * @param:       st_CANMsgList - Pointer to the array of existing periodic messages
 * @param:       u8_MsgCnt     - Number of messages currently in the list
 * @param:       st_NewList    - Pointer to the new message structure to find/update
 * @return:      bool          - true if message was found and updated, false otherwise
 **************************************************************************************/
bool CANHdlr_IsCanMsgPresent(CANHdlr_PeriodicMsgStruct *st_CANMsgList, uint8_t u8_MsgCnt, CANHdlr_PeriodicMsgStruct *st_NewList)
{
    uint8_t u8_GenCnt = 0;
    bool b_Status = false;

    // Iterate through the existing message list
    for ( u8_GenCnt = 0; u8_GenCnt < u8_MsgCnt; u8_GenCnt++ )
    {
        // Check if both the Request ID and the CAN Channel match the new entry
        if (( st_CANMsgList->st_Transmit.u32_RequestID == st_NewList->st_Transmit.u32_RequestID ) &&
            ( st_CANMsgList->st_Transmit.u8_CANChannel == st_NewList->st_Transmit.u8_CANChannel ))
        {
            // Match found: Update the existing entry with the new message configuration
            memcpy(st_CANMsgList, st_NewList, sizeof(CANHdlr_PeriodicMsgStruct));
            b_Status = true;
            break;
        }
        else
        {
            // No match: Move pointer to the next element in the array
            st_CANMsgList++;
        }
    }
    
    return b_Status;
}


/**************************************************************************************
* Token Parser API starts
 **************************************************************************************/
/**************************************************************************************
 * @Function:    canMsg_UpdateToken7
 * @Brief:       Parses and dispatches Token 7 configurations from an SD card buffer,
 *               handling channel setup, payload updates, and CAN wakeup sequences.
 * 
 * @param:       u8_PLUFaultFreeBuffer      - Input buffer containing token data
 * @param:       u16_CurrentFileBufferIndex - Pointer to the current offset in the buffer
 * @return:      TokenStatus                - Success or error status of the update
 **************************************************************************************/
TokenStatus canMsg_UpdateToken7( uint8_t* u8_PLUFaultFreeBuffer, uint16_t * u16_CurrentFileBufferIndex )
{
    SDCard_Token_7_SubTypes e_Token7_SubType;
    uint16_t u16BufferIndex = 0;
    TokenStatus status = TOKEN_FAILED; // Default status if no case is hit

    // Start parsing 2 bytes ahead of the current index (skipping token ID/header)
    u16BufferIndex = *u16_CurrentFileBufferIndex + 2;
    
    // Extract the specific subtype of Token 7 to determine the next action
    e_Token7_SubType = (SDCard_Token_7_SubTypes)SharedLib_ExtractDataFromArrayToVar(u8_PLUFaultFreeBuffer, \
                          &u16BufferIndex);

    u16BufferIndex++; // Increment index past the subtype byte

    switch (e_Token7_SubType)
    {
       case SDCARD_TOKEN_7_CHANNEL_CONFIG:
            // Configure CAN FD channels (IDs, interfaces, and bitrates)
            status = CANHDLR_CAN_CH_CONFIG(u8_PLUFaultFreeBuffer, &u16BufferIndex);	
            break;

       case SDCARD_TOKEN_7_PAYLOAD_CONFIG:
            // Update the standard periodic message transmission list
            status = CANHdlr_UpdateMsgList(u8_PLUFaultFreeBuffer, &u16BufferIndex, false);			
            break;	

       case SDCARD_TOKEN_7_CANWAKEUP_CONFIG:
            // Update the specialized CAN wakeup frame list
            status = CANHdlr_UpdateMsgList(u8_PLUFaultFreeBuffer, &u16BufferIndex, true);			
            break;		

       default:
          // Handle unknown subtypes here if necessary
          break;
    }

    // Update the external buffer pointer for the next token in the sequence
    *u16_CurrentFileBufferIndex = u16BufferIndex;
    
    return status;		
}

/**************************************************************************************
 * @Function:    CANHDLR_CAN_CH_CONFIG
 * @Brief:       Parses CAN channel configuration data, initializes the hardware 
 *               interface via dutcaninit, and records the success or failure 
 *               result into the test result buffer.
 * 
 * @param:       u8_TokenBuffer      - Buffer containing the configuration token
 * @param:       u16_SDC_RAMBufIndex - Pointer to current index in the token buffer
 * @return:      TokenStatus         - TOKEN_PASSED on success, TOKEN_FAILED on failure
 **************************************************************************************/
TokenStatus CANHDLR_CAN_CH_CONFIG(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
    uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0;
    ResultFormat_Length st_TestData;

    // Retrieve shared result buffer pointers for logging pass/fail status
    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
    
    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

    // Scan forward to determine the total data length until the delimiter (PERCENTAGE)
    while (u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
    {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }
    
    // Reset local counter to extract actual configuration parameters
    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

    // Extract the Channel Number and physical Interface Number (e.g., can0, can1)
    uint8_t CH_No = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    //printf("CANHDLR_CAN_CH_CONFIG : CH_No is %d\n",CH_No);

    uint8_t Interface_No = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("CANHDLR_CAN_CH_CONFIG : Interface_No is %d\n",Interface_No);

    // Validate that all expected data was parsed correctly
    if((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt)
    {
        // Initialize the socket and spawn the handler thread
        dutcaninit(CH_No, Interface_No);

        if(!canwakeup)
        {
            *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
            
            // Set up positive response formatting
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
            SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0);
#else
            TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif
            // Write result format and length to the result buffer
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            
#if CURRENT_ZU == ZU_BASE
            SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#endif
        }
        return TOKEN_PASSED;
    }
    else
    {
        // Handle Parsing Failure
        if(!canwakeup)
        {
            *u16_SDC_RAMBufIndex += u16_DataLen;
            
            // Set up negative response formatting with error code
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
            SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
#else
            TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
#endif
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CAN_CHANNEL_CONFIG_FAIL;

#if CURRENT_ZU == ZU_BASE
            SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#endif
        }
        return TOKEN_FAILED;
    }
}

/**************************************************************************************
 * @Function:    CANHdlr_UpdateMsgList
 * @Brief:       Parses CAN message configurations (IDs, DLC, Data, CRC, Counters) from 
 *               the token buffer and adds or updates them in the periodic message list.
 * 
 * @param:       u8_TokenBuffer      - Buffer containing the tokenized message data
 * @param:       u16_SDC_RAMBufIndex - Current read index in the token buffer
 * @param:       IsWakeup            - Boolean flag indicating if this is a wakeup frame
 * @return:      TokenStatus         - Status of the operation (PASSED/FAILED)
 **************************************************************************************/
TokenStatus CANHdlr_UpdateMsgList ( uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex ,bool IsWakeup)
{

	uint16_t u16_LocalBuffCnt = 0, u16_ParcerLen = 0, u16_DataLen = 0,templocalcnt = 0;
	CANHdlr_PeriodicMsgStruct st_CANNewMsg;
	CANHdlr_CRC_Counter_Modes e_ConfigType;
	ResultFormat_Length st_TestData;
	uint8_t u8_cnt = 0,count = 0,i = 0;
	uint8_t u8_CANChannel_Tkn7;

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

   // printf("CANHdlr_UpdateMsgList t* u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);

	memset(&st_CANNewMsg, 0x00, sizeof(CANHdlr_PeriodicMsgStruct));

//	*u16_SDC_RAMBufIndex += 2;
	u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

	// Loop to find out complete frame data length
	while ( u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE )
	{
		++u16_DataLen; //This variable is used for while sending test results;analyse this
		u16_LocalBuffCnt++;
	}
	u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;
	
	//uint8_t sub_type = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
	//u16_LocalBuffCnt++;

    u8_CAN_Tx_Channels[u8_PeriodicCANMsgCnt] = st_CANNewMsg.st_Transmit.u8_CANChannel = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
	//printf("CANHdlr_UpdateMsgList 1 u8_CANChannel %d  \n",st_CANNewMsg.st_Transmit.u8_CANChannel);
	u16_LocalBuffCnt++;

	st_CANNewMsg.b_Iscanwakeup = IsWakeup;
	// Belongs to Base
#if CURRENT_ZU == ZU_BASE
	if((st_CANNewMsg.st_Transmit.u8_CANChannel >= 0) && (st_CANNewMsg.st_Transmit.u8_CANChannel < CANHDLR_BASE_CAN_CHANNEL))
#elif CURRENT_ZU == ZU_MEDIUM
	if((st_CANNewMsg.st_Transmit.u8_CANChannel >= CANHDLR_BASE_CAN_CHANNEL) && (st_CANNewMsg.st_Transmit.u8_CANChannel <= (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)))
#elif CURRENT_ZU == ZU_HIGH
	if((st_CANNewMsg.st_Transmit.u8_CANChannel > (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)) && (st_CANNewMsg.st_Transmit.u8_CANChannel <= CANHDLR_MAX_CAN_CHANNEL))
#endif
	{
	    
		st_CANNewMsg.st_Transmit.u32_RequestID = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
	//	printf("CANHdlr_UpdateMsgList 1 u32_RequestID %d  \n",st_CANNewMsg.st_Transmit.u32_RequestID);

		st_CANNewMsg.st_Transmit.b_IsExtended 	= st_CANNewMsg.st_Transmit.u32_RequestID > MAX_11_BIT_CAN_ID_VALUE ? CANHDLR_CAN_FMT_EXTID : CANHDLR_CAN_FMT_STDID;
    //    printf("CANHdlr_UpdateMsgList is Extended %d \n",st_CANNewMsg.st_Transmit.b_IsExtended );
		u16_LocalBuffCnt++;
		
		st_CANNewMsg.u16_Periodicity = ((uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt));			
	//	printf("CANHdlr_UpdateMsgList2 u16_Periodicity %d \n",st_CANNewMsg.u16_Periodicity);
		u16_LocalBuffCnt++;
		st_CANNewMsg.u16_PeriodicityCounter = 0;
		
		st_CANNewMsg.st_Transmit.u8_DLC = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer,&u16_LocalBuffCnt);
		u16_LocalBuffCnt++;
	//	printf("CANHdlr_UpdateMsgList3 dlc %d\n",st_CANNewMsg.st_Transmit.u8_DLC);

		// Copy the data from the token.
		u8_cnt = (uint8_t)SharedLib_ExtractMsgFromArray(u8_TokenBuffer, &st_CANNewMsg.st_Transmit.u8_CANdata[0], &u16_LocalBuffCnt );
	//	printf("CANHdlr_UpdateMsgList u8_cnt  %d \n",u8_cnt);
		st_CANNewMsg.u8_CRC_Initial_Value = st_CANNewMsg.st_Transmit.u8_CANdata[0];
	//	printf("st_CANNewMsg.u8_CRC_Initial_Value is %x\n",st_CANNewMsg.u8_CRC_Initial_Value);
		u16_LocalBuffCnt++;
		

		st_CANNewMsg.st_Transmit.b_IsFD = (bool)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

	//	printf("CANHdlr_UpdateMsgList b_IsFD  %d \n",st_CANNewMsg.st_Transmit.b_IsFD);
		u16_LocalBuffCnt++;
       
		e_ConfigType = (CANHdlr_CRC_Counter_Modes)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

        //TODOD print them
		//1st_CANNewMsg.st_Transmit.u8_CANChannel ,u8_cnt
        
      // printf("CANHdlr_UpdateMsgList Config type %d \n",e_ConfigType);

		switch(e_ConfigType)
		{
			case CANHDLR_ONLYCRC_EN:
			{
				u16_LocalBuffCnt++;

				// Extract CRC start byte position from token
				st_CANNewMsg.u16_CRC_StartBitPos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract CRC polynomial type from token
				st_CANNewMsg.e_CRC_Type = (CRC_Polynomial)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

				// Enable the CRC check
				st_CANNewMsg.b_IsCRCcheckEnabled = true;

				break;
			}

			case CANHDLR_ONLYCOUNTER_EN:
			{
				u16_LocalBuffCnt++;

				// Extract the Counter start bit position from token
				st_CANNewMsg.u16_CounterStartBitPos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the Counter length from token
				st_CANNewMsg.u8_CounterLength = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the min Counter from token
				st_CANNewMsg.u32_MinCount = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the max Counter from token
				st_CANNewMsg.u32_MaxCount = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the Counter step increment from token
				st_CANNewMsg.u32_CounterStepIncrement = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				//u16BufferIndex++;

				// Enable the Counter check
				st_CANNewMsg.b_IsCounterEnabled = true;
				break;
			}

			case CANHDLR_BOTHCRCCOUNTER_EN:
			{
				u16_LocalBuffCnt++;

				// Extract CRC start byte position from token
				st_CANNewMsg.u16_CRC_StartBitPos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract CRC polynomial type from token
				st_CANNewMsg.e_CRC_Type = (CRC_Polynomial)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Enable the CRC check
				st_CANNewMsg.b_IsCRCcheckEnabled = true;

				// Extract the Counter start bit position from token
				st_CANNewMsg.u16_CounterStartBitPos = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the Counter length from token
				st_CANNewMsg.u8_CounterLength = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the min Counter from token
				st_CANNewMsg.u32_MinCount = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the max Counter from token
				st_CANNewMsg.u32_MaxCount = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
				u16_LocalBuffCnt++;

				// Extract the Counter step increment from token
				st_CANNewMsg.u32_CounterStepIncrement = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

				// Enable the Counter check
				st_CANNewMsg.b_IsCounterEnabled = true;

				break;
			}

			default:
			{
				// Do not update the buffer index as its the last byte.
				break;
			}
		}
		
		if ( ( ( u8_PeriodicCANMsgCnt == 0 ) ||
			( !CANHdlr_IsCanMsgPresent(&st_CAN_PeriodicMsgList[0], u8_PeriodicCANMsgCnt,\
			&st_CANNewMsg) ) ) && ( u8_PeriodicCANMsgCnt < CANHDLR_PERIODIC_CANMSGCNT_MAX ) )
		{
			
			memcpy ( ( void *)&st_CAN_PeriodicMsgList[u8_PeriodicCANMsgCnt],(void *)&st_CANNewMsg,\
			sizeof(CANHdlr_PeriodicMsgStruct ) );    
			uint8_t percity = st_CAN_PeriodicMsgList[u8_PeriodicCANMsgCnt].u16_Periodicity;

			u8_PeriodicCANMsgCnt++;
        //    printf("u8_PeriodicCANMsgCnt is %d\n",u8_PeriodicCANMsgCnt);
		}
		else
		{
			// Discard the message
		}
		

		if(!canwakeup)
		{
		// Check for buffer indexes and confirm the data copy
		if((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt)
		{
			*u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
			SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
#else
			TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
			
#if CURRENT_ZU == ZU_BASE
			
			SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
			return TOKEN_PASSED;
#else
			TokenHdlr_UpdateResultsBuffer();
			//TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
		}

		else
		{
			*u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
			SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
#else
			TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
#endif
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_UPDATEPERIODICCANMESSAGE_TOKENUPDATE_FAIL;
			printf("CANHdlr_UpdateMsgList Negative case\n");
            for (count = 0; count < 10;count++)
			{
               printf("CANHdlr_UpdateMsgList u8_TempResultBuff %d \n",u8_TempResultBuff[count]);
			}
#if CURRENT_ZU == ZU_BASE
			SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
		}
			return TOKEN_FAILED;
#else
			TokenHdlr_UpdateResultsBuffer();
			//TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
		}

	}

#if CURRENT_ZU == ZU_BASE

	else
	{
       /*  This prevents timing issues wrt sd card handler */
	   SDCard_SetSDCard_State_Status(SDCARD_WAITFOR_IZCRESP);

       u8_TxDataParcerBuf[SM_TOKENIDINDEX] = SM_TOKENHEADER;

	   // Reducing the token by 2 steps to point the token to token ID
	   u16_LocalBuffCnt = *u16_SDC_RAMBufIndex - 2 ;

       // pass % char (of next token) as of now ;
	   // TODO understand the impications if any;
	   u16_ParcerLen = u16_DataLen + CANHDLR_CAN_TOKENTYPEINDEXLEN + 1 ; 

      // printf ("CANHdlr_UpdateMsgList Data u16_LocalBuffCnt %d  and u16_ParcerLen %d and datalen %d \n",u16_LocalBuffCnt, u16_ParcerLen,u16_DataLen);
#if 0
       for ( i = 0; i < u16_ParcerLen; i++ )
	   {
          printf("CANHdlr_UpdateMsgList Data 0x%x \n",u8_TokenBuffer[i]);
	   }
#endif
       memcpy( &u8_TxDataParcerBuf[SM_TOKENDATAINDEX], &u8_TokenBuffer[u16_LocalBuffCnt], u16_ParcerLen);
       
#if 0
       //printf ("CANHdlr_UpdateMsgList Data u8_TxDataParcerBuf \n");

	   for ( i = 0; i < u16_ParcerLen; i++ )
	   {
          printf("CANHdlr_UpdateMsgList u8_TxDataParcerBuf 0x%x \n",u8_TxDataParcerBuf[i]);
	   }
#endif
       

       *u16_SDC_RAMBufIndex += u16_DataLen; //anand moved up

      // printf("Token for medium/high  len %d and *u16_SDC_RAMBufIndex %d and chnl no %d \n",u16_ParcerLen,*u16_SDC_RAMBufIndex,u8_CANChannel_Tkn7);

       /*  Send the token buf, soc and other details for Intersoc thread */
      // if ( (u8_CANChannel_Tkn7 == 2) || (u8_CANChannel_Tkn7 == 3) || ( u8_CANChannel_Tkn7 == 4 ) )
	  if(st_CANNewMsg.st_Transmit.u8_CANChannel >= CANHDLR_BASE_CAN_CHANNEL)
       {
         // Intersoc_tkntx( &u8_TxDataParcerBuf[SM_TOKENIDINDEX], esoc_Medium, u16_ParcerLen);
        //  printf("Token 7 for medium\n");
       }
        
	   //SDCard_SetSDCard_State_Status(SDCARD_WAITFOR_IZCRESP);

       //TODO Wait state till medium/high sends token results
	}
    return TOKEN_PASSED;

#endif
}

/**************************************************************************************
 * @Function:    canMsg_UpdateToken_C
 * @Brief:       Parses and dispatches Token C sub-types for synchronous CAN operations,
 *               including raw read, raw write, and combined read-write (request/response).
 * 
 * @param:       u8_PLUFaultFreeBuffer      - Input buffer containing token data
 * @param:       u16_CurrentFileBufferIndex - Pointer to current offset in the buffer
 * @return:      TokenStatus                - Success or error status of the operation
 **************************************************************************************/
TokenStatus canMsg_UpdateToken_C( uint8_t* u8_PLUFaultFreeBuffer, uint16_t * u16_CurrentFileBufferIndex )
{
    SDCard_Token_C_SubTypes e_Token_C_SubType;
    uint16_t u16BufferIndex = 0;
    TokenStatus status = TOKEN_FAILED; // Initialized to failure by default

    // Skip the 2-byte Token ID header
    u16BufferIndex = *u16_CurrentFileBufferIndex + 2;
	
    // Extract the specific Token C action (Read, Write, or Read-Write)
    e_Token_C_SubType = (SDCard_Token_C_SubTypes)SharedLib_ExtractDataFromArrayToVar(u8_PLUFaultFreeBuffer, \
                          &u16BufferIndex);

    u16BufferIndex++; // Move past the subtype byte
	
    switch (e_Token_C_SubType)
    {
       case SDCARD_TOKEN_C_CAN_READ:
            // Execute a standalone CAN read operation
            CANHdlr_Read_CAN_Msg(u8_PLUFaultFreeBuffer, &u16BufferIndex);				
            break;

       case SDCARD_TOKEN_C_CAN_WRITE:
            // Execute a standalone CAN write/transmit operation
            CANHdlr_Write_CAN_Msg(u8_PLUFaultFreeBuffer, &u16BufferIndex);			
            break;	

       case SDCARD_TOKEN_C_CAN_READ_WRIITE:
            // Execute a combined Request-Response CAN operation
            CANHdlr_Read_Write_CAN_Msg(u8_PLUFaultFreeBuffer, &u16BufferIndex);			
            break;		

       default:
            // Handle undefined Token C sub-types
            break;
    }

    // Update the main buffer index so the caller can find the next token
    *u16_CurrentFileBufferIndex = u16BufferIndex;
    
    return status;		
}


/**************************************************************************************
 * @Function:    CANHdlr_Read_CAN_Msg
 * @Brief:       Parses Token C parameters to configure a CAN Read operation. It sets
 *               the expected Response ID, signal position, and transitions the system
 *               into a waiting state to capture the incoming frame.
 * 
 * @param:       u8_TokenBuffer      - Buffer containing the tokenized read command
 * @param:       u16_SDC_RAMBufIndex - Current read index in the token buffer
 * @return:      void
 **************************************************************************************/
void CANHdlr_Read_CAN_Msg(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
    uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0;
    ResultFormat_Length st_TestData;

    // 1. Setup Result Buffer Pointers based on Hardware Core
#if ( CURRENT_ZU == ZU_BASE )
    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
    uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

    // 2. Calculate Total Data Length until the PERCENTAGE delimiter
    while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
    {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }

    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;
    
    // 3. Extract Target CAN Channel
    st_CANMsgStruct.st_Transmit.u8_CANChannel = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u8_CAN_Rx_Channels[u8_CAN_Rx_Channels_Index] = st_CANMsgStruct.st_Transmit.u8_CANChannel;
    u16_LocalBuffCnt++;
    
    // 4. Validate Channel assignment for the current ZU Core
#if CURRENT_ZU == ZU_BASE
    if ( st_CANMsgStruct.st_Transmit.u8_CANChannel < CANHDLR_BASE_CAN_CHANNEL )
#elif CURRENT_ZU == ZU_MEDIUM
    if(( st_CANMsgStruct.st_Transmit.u8_CANChannel >= CANHDLR_BASE_CAN_CHANNEL) && ( st_CANMsgStruct.st_Transmit.u8_CANChannel <= (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)))
#elif CURRENT_ZU == ZU_HIGH
    if ( (st_CANMsgStruct.st_Transmit.u8_CANChannel > (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)) && (st_CANMsgStruct.st_Transmit.u8_CANChannel <= CANHDLR_MAX_CAN_CHANNEL) )
#endif
    {
        memset(&st_CANMsgStruct, 0x00, sizeof(CANHdlr_CANMsgStruct));
        
        // 5. Extract Read Parameters (ID to watch, signal position, and format)
        st_CANMsgStruct.st_Transmit.u32_ResponseID = (uint32_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        printf("CANHdlr_Read_CAN_Msg : u32_ResponseID %x \n",st_CANMsgStruct.st_Transmit.u32_ResponseID);
        st_CANMsgStruct.u16_StartBit = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        printf("CANHdlr_Read_CAN_Msg : u16_StartBit %x \n",st_CANMsgStruct.u16_StartBit);
        st_CANMsgStruct.u16_SignalLen = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        printf("CANHdlr_Read_CAN_Msg : u16_SignalLen %x \n",st_CANMsgStruct.u16_SignalLen);
        st_CANMsgStruct.u32_MulFactor = (uint32_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        printf("CANHdlr_Read_CAN_Msg : u32_MulFactor %x \n",st_CANMsgStruct.u32_MulFactor);
        st_CANMsgStruct.st_Transmit.b_IsFD = (bool)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        printf("CANHdlr_Read_CAN_Msg : b_IsFD %d \n",st_CANMsgStruct.st_Transmit.b_IsFD);
        st_CANMsgStruct.e_ByteOrder = (CANHdlr_ByteOrder)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        printf("CANHdlr_Read_CAN_Msg : e_ByteOrder %x \n",st_CANMsgStruct.e_ByteOrder);
        // 6. Finalize Setup if Parsing Succeeded
        if ((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt)
        {           
           *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;

           // Prepare the RX buffer and transition to WAIT state
           st_CANMsgStruct.e_RX_ResponseState = CANHDLR_WAIT_FOR_RESPONSE;
           memset(u8_CAN_RxBuffer, 0x00, CANHDLR_CAN_RX_BUFFSIZE);

           // Enable the RX processing in the background threads
           start_stop_threads(&channels[0], u8_CAN_Rx_Channels, 1, true, (b_StartPeriodicFrames || b_StartCanWakeupFrames));
             
           #if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
              SDCard_SetSDCard_State_Status(SDCARD_WAITFOR_CAN_RESPONSE);
           #else
              TokenHdlr_SetSDCard_State_Status(TOKENHDLR_WAITFOR_RESPONSE);
           #endif
        }
        else
        {
            // 7. Handle Parsing Mismatch (Negative Response)
            *u16_SDC_RAMBufIndex += u16_DataLen;
            printf("CANHdlr_Read_CAN_Msg : Parsing Error\n");

        #if CURRENT_ZU == ZU_BASE
            SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CHECKCAN_TOKENUPDATE_FAIL;
        #else
            TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CHECKCAN_TOKENUPDATE_FAIL;
            TokenHdlr_UpdateResultsBuffer();
            TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
        #endif
        }
    }
}

/**************************************************************************************
 * @Function:    CANHdlr_Write_CAN_Msg
 * @Brief:       Parses Token C parameters to configure a single-shot CAN transmission.
 *               It extracts the ID, DLC, and payload, then triggers the transmission
 *               via the background worker thread.
 * 
 * @param:       u8_TokenBuffer      - Buffer containing the tokenized write command
 * @param:       u16_SDC_RAMBufIndex - Current read index in the token buffer
 * @return:      void
 **************************************************************************************/
void CANHdlr_Write_CAN_Msg(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
    uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0;
    ResultFormat_Length st_TestData;
    uint8_t u8_cnt = 0;

    // 1. Setup Result Buffer Pointers based on Hardware Core
#if ( CURRENT_ZU == ZU_BASE )
    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
    uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

    // 2. Calculate Total Data Length until the PERCENTAGE delimiter
    while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
    {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }

    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;
    
    // 3. Extract Target CAN Channel
    st_CANMsgStruct.st_Transmit.u8_CANChannel = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u8_CAN_Rx_Channels[u8_CAN_Rx_Channels_Index] = st_CANMsgStruct.st_Transmit.u8_CANChannel;
    u16_LocalBuffCnt++;
    
    // 4. Validate Channel assignment for the current ZU Core
#if CURRENT_ZU == ZU_BASE
    if ( st_CANMsgStruct.st_Transmit.u8_CANChannel < CANHDLR_BASE_CAN_CHANNEL )
#elif CURRENT_ZU == ZU_MEDIUM
    if(( st_CANMsgStruct.st_Transmit.u8_CANChannel >= CANHDLR_BASE_CAN_CHANNEL) && ( st_CANMsgStruct.st_Transmit.u8_CANChannel <= (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)))
#elif CURRENT_ZU == ZU_HIGH
    if ( (st_CANMsgStruct.st_Transmit.u8_CANChannel > (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)) && (st_CANMsgStruct.st_Transmit.u8_CANChannel <= CANHDLR_MAX_CAN_CHANNEL) )
#endif
    {
        // Reset the message structure before filling it with write parameters
        memset(&st_CANMsgStruct, 0x00, sizeof(CANHdlr_CANMsgStruct));

        // 5. Extract Transmission Parameters (Request ID, DLC, and Payload)
        st_CANMsgStruct.st_Transmit.u32_RequestID = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        
        st_CANMsgStruct.st_Transmit.u8_DLC = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;

        u8_cnt = SharedLib_ExtractMsgFromArray(u8_TokenBuffer, &st_CANMsgStruct.st_Transmit.u8_CANdata[0], &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
    
        st_CANMsgStruct.st_Transmit.b_IsFD = (bool)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

        // 6. Finalize Setup and trigger Transmission
        if ((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt)
        {           
            *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;

            // Flag this message for immediate "Single Shot" transmission
            b_IsTransmitSingleShotMsg = true;
    
            // Signal threads to process the write request
            start_stop_threads(&channels[0], u8_CAN_Rx_Channels, 1, false, (b_IsTransmitSingleShotMsg || b_StartCanWakeupFrames));
                        
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
            // Record success result for Base Core
            SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
            // Transition state for Medium/High Cores
            TokenHdlr_SetSDCard_State_Status(TOKENHDLR_WAITFOR_RESPONSE);
#endif
        }
        else
        {
            // 7. Handle Parsing Mismatch (Negative Response)
            *u16_SDC_RAMBufIndex += u16_DataLen;
            printf("CANHdlr_WRITE_CAN_Msg : Parsing Error\n");
                
#if CURRENT_ZU == ZU_BASE
            SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CHECKCAN_TOKENUPDATE_FAIL;
            SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
            TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CHECKCAN_TOKENUPDATE_FAIL;
            TokenHdlr_UpdateResultsBuffer();
            TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
        }
    }
}
/**************************************************************************************
 * @Function:    CANHdlr_Read_Write_CAN_Msg
 * @Brief:       Executes a combined CAN Request-Response operation. It transmits a 
 *               specified CAN frame (Single-Shot) and immediately transitions to a 
 *               waiting state to capture a matching response frame.
 * 
 * @param:       u8_TokenBuffer      - Buffer containing the tokenized command
 * @param:       u16_SDC_RAMBufIndex - Current read index in the token buffer
 * @return:      void
 **************************************************************************************/
void CANHdlr_Read_Write_CAN_Msg(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
    uint16_t u16_LocalBuffCnt = 0, u16_ParcerLen = 0, u16_DataLen = 0;
    ResultFormat_Length st_TestData;
    uint8_t u8_cnt = 0;

    // 1. Initialize Result Buffer pointers based on the target architecture
#if ( CURRENT_ZU == ZU_BASE )
    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
    uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

    // 2. Determine the total data length until the PERCENTAGE delimiter
    while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
    {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }

    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;
    
    // 3. Extract the target CAN Channel
    st_CANMsgStruct.st_Transmit.u8_CANChannel = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u8_CAN_Rx_Channels[u8_CAN_Rx_Channels_Index] = st_CANMsgStruct.st_Transmit.u8_CANChannel;
    u16_LocalBuffCnt++;
    
    // 4. Validate if the channel belongs to the current processor (Base/Medium/High)
#if CURRENT_ZU == ZU_BASE
    if ( st_CANMsgStruct.st_Transmit.u8_CANChannel < CANHDLR_BASE_CAN_CHANNEL )
#elif CURRENT_ZU == ZU_MEDIUM
    if(( st_CANMsgStruct.st_Transmit.u8_CANChannel >= CANHDLR_BASE_CAN_CHANNEL) && ( st_CANMsgStruct.st_Transmit.u8_CANChannel <= (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)))
#elif CURRENT_ZU == ZU_HIGH
    if ( (st_CANMsgStruct.st_Transmit.u8_CANChannel > (CANHDLR_MINIMUM_CAN_CHANNEL + CANHDLR_MEDIUM_CAN_CHANNEL)) && (st_CANMsgStruct.st_Transmit.u8_CANChannel <= CANHDLR_MAX_CAN_CHANNEL) )
#endif
    {
        // 5. Local Processing: Extract Request and Response parameters
        memset(&st_CANMsgStruct, 0x00, sizeof(CANHdlr_CANMsgStruct));

        // Transmission parameters
        st_CANMsgStruct.st_Transmit.u32_RequestID = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        st_CANMsgStruct.st_Transmit.u8_DLC = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        u8_cnt = SharedLib_ExtractMsgFromArray(u8_TokenBuffer, &st_CANMsgStruct.st_Transmit.u8_CANdata[0], &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;

        // Expected Response parameters
        st_CANMsgStruct.st_Transmit.u32_ResponseID = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        st_CANMsgStruct.u16_StartBit = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        st_CANMsgStruct.u16_SignalLen = (uint16_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        st_CANMsgStruct.u32_MulFactor = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        st_CANMsgStruct.st_Transmit.b_IsFD = (bool)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        st_CANMsgStruct.e_ByteOrder = (CANHdlr_ByteOrder) SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

        // 6. Execute Operation if parsing is successful
        if ((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt)
        {           
           *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;

           // Set state machine to wait for response and clear RX buffer
           st_CANMsgStruct.e_RX_ResponseState = CANHDLR_WAIT_FOR_RESPONSE;
           memset(u8_CAN_RxBuffer, 0x00, CANHDLR_CAN_RX_BUFFSIZE);
         
           // Trigger Single-Shot Transmission and enable RX threads
           b_IsTransmitSingleShotMsg = true;
           start_stop_threads(&channels[0], u8_CAN_Rx_Channels, 1, true, (b_IsTransmitSingleShotMsg || b_StartCanWakeupFrames));    
                        
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
           SDCard_SetSDCard_State_Status(SDCARD_WAITFOR_CAN_RESPONSE);
#else
           TokenHdlr_SetSDCard_State_Status(TOKENHDLR_WAITFOR_RESPONSE);
#endif
        }
        else
        {
            // Parsing failure handling
            *u16_SDC_RAMBufIndex += u16_DataLen;
             printf("CANHdlr_READ_WRITE_CAN_Msg : Parsing Error\n");
#if CURRENT_ZU == ZU_BASE
            SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CHECKCAN_TOKENUPDATE_FAIL;
#else
            TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CHECKCAN_TOKENUPDATE_FAIL;
            TokenHdlr_UpdateResultsBuffer();
            TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
        }
    }
#if CURRENT_ZU == ZU_BASE
    else // 7. Remote Dispatch: If the channel belongs to a different processor (Slave)
    {
       SDCard_SetSDCard_State_Status(SDCARD_WAITFOR_IZCRESP);
       u8_TxDataParcerBuf[SM_TOKENIDINDEX] = SM_TOKENHEADER;

       // Point back to the start of the token for forwarding
       u16_LocalBuffCnt = *u16_SDC_RAMBufIndex - 2;
       u16_ParcerLen = u16_DataLen + CANHDLR_CAN_TOKENTYPEINDEXLEN + 1; 

       // Copy token data for Inter-Processor Communication (IPC)
       memcpy(&u8_TxDataParcerBuf[SM_TOKENDATAINDEX], &u8_TokenBuffer[u16_LocalBuffCnt], u16_ParcerLen);
       *u16_SDC_RAMBufIndex += u16_DataLen;

       // Forward based on target channel range (Medium or High Processor)
       if (st_CANMsgStruct.st_Transmit.u8_CANChannel > CANHDLR_BASE_CAN_CHANNEL && 
           st_CANMsgStruct.st_Transmit.u8_CANChannel <= CANHDLR_MEDIUM_CAN_CHANNEL)
       {
           // Intersoc_tkntx( &u8_TxDataParcerBuf[SM_TOKENIDINDEX], esoc_Medium, u16_ParcerLen);
       }
       else if(st_CANMsgStruct.st_Transmit.u8_CANChannel > CANHDLR_MEDIUM_CAN_CHANNEL && 
               st_CANMsgStruct.st_Transmit.u8_CANChannel <= CANHDLR_HIGH_CAN_CHANNEL)
       {
           // Intersoc_tkntx( &u8_TxDataParcerBuf[SM_TOKENIDINDEX], esoc_High, u16_ParcerLen);
       }
    }
#endif
}


/**************************************************************************************
 * @Function:	CANHdlr_IsCANResponseReceived
 * @Brief:		Used for checking response status from ECU
 * @
 * @return: 	SDCard_States
 *
 **************************************************************************************/
/*SDCard_States*/ 
void CANHdlr_ResponseHandler(void)
{
	//printf("CANHdlr_ResponseHandler entered \n");
	uint16_t u16_StartBit = 0, u16_BitsToRead = 0;
	ResultFormat_Length st_TestData;
	uint8_t count = 0;
	uint8_t * u8_CAN_Buf_ptr = NULL;

#if (CURRENT_ZU == ZU_BASE) 
	uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
	//Get Result Buffer Index
	uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
	//Get Result Buffer
	uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
	//Get Result Buffer Index
	uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

	uint16_t u16_NumberOfBytesCopied = 0, u16_TempResultBuffIndex_Pos = 0;

#if !((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
	TokenHdlr_States e_TokenHdlr_State = TOKENHDLR_MAXSTATE;
#endif

	//SDCard_States e_StatusReturn = SDCARD_MAXSTATE;
	//printf("st_CANMsgStruct.e_RX_ResponseState %u \n",st_CANMsgStruct.e_RX_ResponseState);
	switch(st_CANMsgStruct.e_RX_ResponseState)
	{

	case CANHDLR_RX_RESPONSEDEFAULT:
	{
		break;
	}

	case CANHDLR_RESPONSE_RECEIVED:
	{      
		start_stop_threads(&channels[0],u8_CAN_Rx_Channels,1,false,(b_StartPeriodicFrames || b_StartCanWakeupFrames)); //length is 1 for rx since we read c token only one at a time
		//u8_CAN_Buf_ptr = &u8_CAN_RxBuffer[0];
        printf("CANHdlr_ResponseHandler CANHDLR_RESPONSE_RECEIVED \n");
		
		/* Handling DUT Non Diag RX messages Start */
            for(int i =0 ;i < 64;i++)
            {
                printf("%x ", u8_CAN_RxBuffer[i]);
            }
			u16_NumberOfBytesCopied = SharedLib_ExtractDatafromArray_new(&u8_CAN_RxBuffer[0], ((uint8_t *)u8_TempResultBuff +\
			 ((*u16_TempResultBuffIndex) + 2)), st_CANMsgStruct.u16_StartBit, st_CANMsgStruct.u16_SignalLen, st_CANMsgStruct.e_ByteOrder,1);
			 printf("\n CANHdlr_ResponseHandler u16_NumberOfBytesCopied:%d and Byte Order:%d start bit:%d length:%d\n",u16_NumberOfBytesCopied,st_CANMsgStruct.e_ByteOrder,st_CANMsgStruct.u16_StartBit,st_CANMsgStruct.u16_SignalLen);

			//e_TokenHdlr_State = TOKENHDLR_RUNFF;
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))

			SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, u16_NumberOfBytesCopied);
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

			(*u16_TempResultBuffIndex) += u16_NumberOfBytesCopied;
          /* printf("CANHdlr_ResponseHandler st_TestData.u8_Length %d \n",st_TestData.u8_Length);
            for ( count = 0; count < st_TestData.u8_Length; count++ )
		    {
				 printf("CANHdlr_ResponseHandler u8_TempResultBuff %d \n",u8_TempResultBuff[count]);
			}
            */
			//printf("CANHdlr_ResponseHandler SDCARD_RUNFF Set !! \n");
			SDCard_SetSDCard_State_Status(SDCARD_RUNFF);   // TODO Check for this
			 

#else

			TokenHdlr_SetTestFormatAndDataLength(&st_TestData, u16_NumberOfBytesCopied);
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
			u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

			(*u16_TempResultBuffIndex) += u16_NumberOfBytesCopied;

			for ( count = 0; count < st_TestData.u8_Length; count++ )
			{
			  // printf("CANHdlr_IsCANResponseReceived u8_TempResultBuff %d \n",u8_TempResultBuff[count]);
			}
			//TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
			TokenHdlr_UpdateCANReadTknStatus();
#endif
		/********************************************************************/

		/*Reset retry count, wait count and change the state after receiving the response*/
		CANHdlr_ResetRespHdlr();

#if CURRENT_ZU == ZU_BASE
		SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
		//e_StatusReturn = SDCARD_TOKENEXECUTED;
		TokenHdlr_UpdateResultsBuffer();
		//TokenHdlr_SetSDCard_State_Status(e_TokenHdlr_State);
#endif
		break;
	
	}
	case CANHDLR_WAIT_FOR_RESPONSE:
	{
		// printf("CANHdlr_ResponseHandler enteredCANHDLR_WAIT_FOR_RESPONSE Time Out !!! \n");
		st_CANMsgStruct.st_WaitRetryCount.u16_Wait_Count++;

		if ( st_CANMsgStruct.st_WaitRetryCount.u16_Wait_Count \
		      >= CANHDLR_MAX_RESPONSE_WAITTIME )
		{
			// Timeout No response even after MAX_RETRY_COUNT retry
			if ( st_CANMsgStruct.st_WaitRetryCount.u16_Retry_Count
			     >= CANHDLR_MAX_RETRY_COUNT )
			{

		       printf("CANHdlr_ResponseHandler CANHDLR_WAIT_FOR_RESPONSE Time Out !!! \n");
			   //CANHdlr_TimeOutFromDUT();
			   start_stop_threads(&channels[0],u8_CAN_Rx_Channels,1,false,(b_StartPeriodicFrames || b_StartCanWakeupFrames)); //length is 1 for rx since we read c token only one at a time
			 	CANHdlr_TimeOutFromDUT();	
			   //Reset retry count, wait count and change the state after receiving the response
			   CANHdlr_ResetRespHdlr();

#if CURRENT_ZU == ZU_BASE
				//e_StatusReturn = SDCARD_RUNFF;
				SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
				//e_StatusReturn = SDCARD_TOKENEXECUTED;
				TokenHdlr_UpdateResultsBuffer();
				//TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
				TokenHdlr_UpdateCANReadTknStatus();
#endif
			}

			//Retry for MAX_RETRY_COUNT times
			else
			{
				printf("CAN Response Handler time out else case entered to increase retry count\n");
				//Increase retry count, Reset wait count and change the state after receiving the response
				st_CANMsgStruct.st_WaitRetryCount.u16_Wait_Count = 0;
				st_CANMsgStruct.st_WaitRetryCount.u16_Retry_Count++;

				//st_CANMsgStruct.st_WaitRetryCount.u16_Retry_Count = \
				 (st_CANMsgStruct.st_WaitRetryCount.u16_Retry_Count >= CANHDLR_MAX_RETRY_COUNT) ? \
				 CANHDLR_MAX_RETRY_COUNT : st_CANMsgStruct.st_WaitRetryCount.u16_Retry_Count;

#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
				SDCard_SetSDCard_State_Status(SDCARD_WAITFOR_CAN_RESPONSE);   // TODO Check for this
#else
				//TokenHdlr_SetSDCard_State_Status(TOKENHDLR_WAITFOR_RESPONSE);//anand Dec 28 - 2023
#endif

			}
		}

		break;
	}

	default:
	{
		break;
	}

	}

}
/**************************************************************************************
 * @Function:    CANHdlr_UpdateCAN_TxTrigger
 * @Brief:       Controls the global state of CAN operations, including starting/stopping
 *               periodic transmissions, wakeup frames, and packet logging (candump).
 * 
 * @param:       u8_TokenBuffer      - Buffer containing the trigger command token
 * @param:       u16_SDC_RAMBufIndex - Current read index in the token buffer
 * @return:      void
 **************************************************************************************/
void CANHdlr_UpdateCAN_TxTrigger(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
    uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0;
    uint8_t u8_Trigger = 0, no_of_interfaces, u8_log_format;
    ResultFormat_Length st_TestData;
    char interface_id[40] = "";
    char *id;
    int status = 0;
    uint8_t ch_no[CANHDLR_MAX_CAN_CHANNEL] = {-1};
    uint16_t vlan_id[CANHDLR_MAX_CAN_CHANNEL] = {0};
    
    // 1. Setup Result Buffer Pointers
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
    uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

    // Skip Token ID
    *u16_SDC_RAMBufIndex += 2;
    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

    // 2. Calculate Token Length
    while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
    {
       ++u16_DataLen;
       u16_LocalBuffCnt++;
    }
   
    u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;  
    u8_Trigger = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    printf("CANHdlr_UpdateCAN_TxTrigger : Trigger command is %d\n",u8_Trigger);
    // 3. Handle Special Payload for Logging (CANDUMP)
    if (u8_Trigger == CANHDLR_START_CANDUMP)
    {
        u16_LocalBuffCnt++;
        u8_log_format = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        u16_LocalBuffCnt++;
        no_of_interfaces = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
        
        if(no_of_interfaces)
        {
            for(int i = 0; i < no_of_interfaces; i++)
            {
                 u16_LocalBuffCnt++;
                 ch_no[i] = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
                     
            }
        }
        else
        {
             snprintf(interface_id, sizeof(interface_id), "any");
                for(int i =0 ; i < CANHDLR_MAX_CAN_CHANNEL ; i++ )
                {
                    ch_no[i] = -1;
                    vlan_id[i] = 0;
                }
        }        
    }

    // 4. Validate Parsing and Execute Global State Change
    if (( *u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt)
    {
        *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
        switch(u8_Trigger)
        {
            case CANHDLR_START_CAN_PERIODIC_TX:
                b_StartPeriodicFrames = true;
                start_stop_threads(&channels[0], u8_CAN_Tx_Channels, u8_PeriodicCANMsgCnt, false, (b_StartPeriodicFrames || b_StartCanWakeupFrames));
                break;       

            case CANHDLR_STOP_CAN_PERIODIC_TX:
                b_StartPeriodicFrames = false;    
                printf("CANHDLR_STOP_CAN_PERIODIC_TX\n ");
                start_stop_threads(&channels[0], u8_CAN_Tx_Channels, u8_PeriodicCANMsgCnt, false, (b_StartPeriodicFrames || b_StartCanWakeupFrames));
                break;            

            case CANHDLR_START_CANDUMP:
               // status = start_dump(interface_id,1,u8_log_format,0,0); //CAN =1
               status = start_dump(no_of_interfaces,1,u8_log_format,&ch_no[0],&vlan_id[0]); //CAN =1
                break;

            case CANHDLR_STOP_CANDUMP:
                status = stop_dump(1,0,0,0); // interface =0, vlanid =0 for CAN
                break;

            case CANHDLR_START_WAKEUP_TX:
                b_StartCanWakeupFrames = true;
                adc_set_wake_up(true);
                start_stop_threads(&channels[0], u8_CAN_Tx_Channels, u8_PeriodicCANMsgCnt, false, ( b_StartCanWakeupFrames || b_StartPeriodicFrames));                    
                break;

            case CANHDLR_STOP_WAKEUP_TX:
                b_StartCanWakeupFrames = false;
                adc_set_wake_up(false);
                if(diag_ctx.tcp_sock_connected) diag_app_close(&diag_ctx);
                start_stop_threads(&channels[0], u8_CAN_Tx_Channels, u8_PeriodicCANMsgCnt, false,(b_StartCanWakeupFrames || b_StartPeriodicFrames));
                break;

            default: break;
        }

        // 5. Update Results (If not in a special wakeup sequence)
        if(!canwakeup)
        {
            #if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
                if(status == 0)
                {
                    uint8_t resp_len = (u8_Trigger == CANHDLR_START_CANDUMP || u8_Trigger == CANHDLR_STOP_CANDUMP) ? 2 : 0;
                    SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, resp_len);
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                    
                    if(resp_len == 2)
                    {
                        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = u8_Trigger;
                        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = true;
                    }
                }
                else
                {
                    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CAN_DUMP;
                }
            #else
                TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
            #endif

            #if CURRENT_ZU == ZU_BASE
                SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
            #else
                TokenHdlr_UpdateResultsBuffer();
            #endif
        }
    }
    else // 6. Handle Parsing Error
    {
        if(!canwakeup)            
        {
            *u16_SDC_RAMBufIndex += u16_DataLen;
            #if CURRENT_ZU == ZU_BASE
                SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CANTRIGGER_TOKENUPDATE_FAIL;
                SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
            #else
                TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_CANTRIGGER_TOKENUPDATE_FAIL;
                TokenHdlr_UpdateResultsBuffer();
                TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
            #endif
        }
    }
}
/**************************************************************************************
 * @Function:    CANHdlr_TimeOutFromDUT
 * @Brief:       Records a timeout error in the test result buffer when the Device 
 *               Under Test (DUT) fails to respond within the expected window.
 * 
 * @return:      void
 **************************************************************************************/
void CANHdlr_TimeOutFromDUT(void)
{
    ResultFormat_Length st_TestData;
    uint8_t* u8_TempResultBuff;
    uint16_t* u16_TempResultBuffIndex;

    // 1. Resolve Result Buffer pointers based on the current ZU architecture
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    u8_TempResultBuff = SDCard_GetTestResultBuff();
    u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    // Configure result format for a Timeout response with a 2-byte payload
    SDCard_SetTestFormatAndDataLength(RESP_TIMEOUT, &st_TestData, 2);
#else
    u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
    u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
    
    // Configure result format for non-base cores
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 2);
#endif

    // 2. Write the Response Header (Format and Length)
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

    // 3. Write the Error Payload: Negative Response SID and the specific Timeout code
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = CANHDLR_NEGATIVERESPONSESID;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = CANHDLR_TIMEOUT_FROM_DUT;
}

/**************************************************************************************
 * @Function:    CANHdlr_ResetRespHdlr
 * @Brief:       Resets the CAN response handler state machine and associated 
 *               counters to their default values.
 * 
 * @return:      void
 **************************************************************************************/
void CANHdlr_ResetRespHdlr(void)
{
    // Reset retry and wait counters used for tracking response windows
    st_CANMsgStruct.st_WaitRetryCount.u16_Retry_Count = 0; 
    st_CANMsgStruct.st_WaitRetryCount.u16_Wait_Count = 0;

    // Revert the RX state machine to the idle/default state
    st_CANMsgStruct.e_RX_ResponseState = CANHDLR_RX_RESPONSEDEFAULT;
}
