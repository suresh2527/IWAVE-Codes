/**
 * @file vision_app.cpp
 * @brief Vision application implementation for video processing and I2C communication.
 * @author Anand Bhavikatti
 * @date 2025-01-01
 * @version 2.5.5
 */
#include "vision_app.hpp"
#include <inttypes.h>



int xylon_init(int argc, char *argv[]);
int xylon_deinit();

/* ========================================================================= */
/* EXTERNAL DECLARATIONS */
/* ========================================================================= */

/** @brief Previous block ID for sequence tracking */
extern TesterEth_FunBlockID s_prev_blk_id;

/** @brief Fast-forward completion flag */
extern uint8_t u8_ff_completed;

/** @brief Golden image sequence completion flag */
extern uint8_t u8_gi_seq_completed;

/** @brief Xylon vec_show() call flag */
extern uint8_t u8_vecshowflag;

/** @brief Reset flag for system state */
extern bool Reset_flag;

/** @brief File path buffer for SD card operations */
extern char FilePath[FILE_PATH_SIZE];

/* ========================================================================= */
/* CONSTANTS */
/* ========================================================================= */

/** @brief Maximum size for device address string */
#define DEVADDR_STR_SIZE 16

/* ========================================================================= */
/* GLOBAL VARIABLES */
/* ========================================================================= */

/** @brief Device address string from deser.ini (e.g., "0x6c") */
char g_devAddrStr[DEVADDR_STR_SIZE];

/** @brief Device address numeric value (e.g., 0x6c) */
uint32_t g_devAddrVal = 0;

/** @brief Device address found flag */
bool g_devAddrFound = false;

/** @brief Vision configuration parameters */
     Vision_config_parms st_vision_parms;

/** @brief Vision logging parameters */
 	 Vision_config_parms st_vision_logparms;

/* ========================================================================= */
/* I2C LOGGER GLOBAL STATE */
/* ========================================================================= */

/** @brief Initialization mutex for I2C logger */
static pthread_mutex_t g_init_mtx = PTHREAD_MUTEX_INITIALIZER;

/** @brief I2C logger initialization flag */
static bool g_initialized = false;

/** @brief I2C logger thread state */
static I2CLoggerState g_i2clogger = { 0 };

/* ========================================================================= */
/* I2C DEVICE GLOBAL STATE */
/* ========================================================================= */

/** @brief Cached I2C file descriptor */
static int g_i2c_fd = -1;

/** @brief Last used I2C slave address */
static uint8_t g_last_addr = 0xFF;

/** @brief Last used I2C bus number */
static int g_current_bus = -1;




/****************************************************************************/
/* @Function: vision_UpdateMessage  (Token 10)                              */
/* @brief  : Function to extract parameters from tokens and update  xylon   */
/*           library with these parameters;                                 */
/* @param[in]:                                                              */
/* @param[in]: -                                                            */
/*                                                                          */
/* @return :                                                                */
/****************************************************************************/
TokenStatus vision_UpdateMessage(uint8_t * Buf, uint16_t * u16_SDC_RAMBufIndex) 
{
   return TOKEN_FAILED;
}

/**
 * @brief Set logging parameters (Token 0x11) - NOT IMPLEMENTED.
 *
 * @param[in] Buf Token buffer from SD card
 * @param[in,out] u16_SDC_RAMBufIndex Current buffer index
 *
 * @return Always returns TOKEN_FAILED
 *
 * @note Placeholder for future implementation
 */
TokenStatus vision_setloggingparms(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{
   return TOKEN_FAILED;
}

/* ========================================================================= */
/* TOKEN HANDLERS - VISION MODE INITIALIZATION */
/* ========================================================================= */

/**
 * @brief Initialize vision mode (Token 0x10).
 *
 * @details
 * Parses channel number and mode flags from token buffer, then initializes
 * Xylon video library with specified configuration.
 *
 * **Token Format:** `10:channel,modes%`
 *
 * **Operations:**
 * - Extract channel number and mode flags
 * - Call xylon_vec_init() if not already initialized
 * - Call xylon_vec_show() to enable video display
 * - Write positive/negative response to result buffer
 *
 * @param[in] Buf Token buffer from SD card
 * @param[in,out] u16_SDC_RAMBufIndex Current buffer index (updated on return)
 *
 * @return TOKEN_PASSED on success, TOKEN_FAILED on parsing error
 *
 * @pre Buf != NULL
 * @pre u16_SDC_RAMBufIndex != NULL
 *
 * @post st_vision_parms updated with parsed parameters
 * @post Xylon library initialized (if not already done)
 * @post Result buffer contains response
 */
TokenStatus vision_mode_init(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{

  TokenStatus e_Status = TOKEN_PASSED;
  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0, tempindex = 0;
  int8_t retval = 0;
  uint16_t u16_ChannelNum = 0, option = 0;
  ResultFormat_Length st_TestData;
  eVision_typeofconfig typeoftest;
  eVision_typeoftrigger triggertype;
  uint32_t value = 0;
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
  
  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (Buf[u16BufferIndex] != PERCENTAGE) 
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex + 2;

  // Copy channel number
  u16_ChannelNum = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  st_vision_parms.chnl_no = u16_ChannelNum;
  
  
  u16BufferIndex++;
  st_vision_parms.typeofevent.params.modes = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  
// TODO -check for range of modes value and chnl value and declare token as pass / fail
//  if (  //TODO -check for range of modes value and chnl value) // two cases of failure ; parsing fail and out of range vlaue;handle both separately
//  else
//  {
//     printf("vision_setloggingparms token 0xB  failed \n");
//     e_Status = TOKEN_FAILED;
//  }

    if ( e_Status == TOKEN_PASSED )
    {

       if ( ( u8_ff_completed == 0) || ( u8_gi_seq_completed == 0 ))
       {

          printf("calling xylon_vec_init \n");
          xylon_vec_init(st_vision_parms.chnl_no, st_vision_parms.typeofevent.params.modes);
       }

       //if (  ( st_vision_parms.typeofevent.params.modes &  0xFE ) )
       if ( u8_vecshowflag == 0 )
       {
          xylon_vec_show(0xC003);
          u8_vecshowflag = 1;
          printf("vision_mode_init calling vec show\n");
       }

    }
    
    // printf("[vision] checking flag of step timeout before %d\n",g_StepTimeout_flag);
    // if( g_StepTimeout_flag == true  )
    // {
        if ( ( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex ) 
        {
            *u16_SDC_RAMBufIndex = u16BufferIndex;
            SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            //printf("vision_mode_init at last * u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);
            SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
        }
        else
        {
            *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
            SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_MODE_INIT_UPDATEFAIL;
            SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
            printf(" vision_mode_init at last ERR_VISION_PARMS_UNKNOWN %d \n",*u16_TempResultBuffIndex);

        }
    //}
    // g_StepTimeout_flag = true;
    // printf("[vision] checking flag of step timeout after %d\n",g_StepTimeout_flag);
    return e_Status;
}

/* ========================================================================= */
/* TOKEN HANDLERS - VISION MODE CONFIGURATION */
/* ========================================================================= */

/**
 * @brief Configure vision mode (Token 0x11).
 *
 * @details
 * Parses channel number, configuration option, and value from token buffer,
 * then configures Xylon video library.
 *
 * **Token Format:** `11:channel,cfg_option,cfg_value%`
 *
 * **Operations:**
 * - Extract channel number, config option, and config value
 * - Call xylon_vec_config() with parsed parameters
 * - Write positive/negative response to result buffer
 *
 * @param[in] Buf Token buffer from SD card
 * @param[in,out] u16_SDC_RAMBufIndex Current buffer index (updated on return)
 *
 * @return TOKEN_PASSED on success, TOKEN_FAILED on parsing error
 *
 * @pre Buf != NULL
 * @pre u16_SDC_RAMBufIndex != NULL
 *
 * @post st_vision_parms updated with parsed parameters
 * @post Xylon library configured
 * @post Result buffer contains response
 */
TokenStatus vision_mode_cfg(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{
  TokenStatus e_Status = TOKEN_PASSED;
  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0, tempindex = 0;
  int8_t retval = 0;
  uint16_t u16_ChannelNum = 0, option = 0;
  ResultFormat_Length st_TestData;
  eVision_typeofconfig typeoftest;
  eVision_typeoftrigger triggertype;
  uint32_t value = 0;
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  
  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (Buf[u16BufferIndex] != PERCENTAGE) 
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex + 2;

  // Copy channel number
  u16_ChannelNum = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  st_vision_parms.chnl_no = u16_ChannelNum;
  
  
  u16BufferIndex++;
  st_vision_parms.typeofevent.params.cfgoption = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  
  u16BufferIndex++;
  st_vision_parms.typeofevent.params.cfgvalue = (uint32_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  
  
// TODO -check for range of cfg option , cfg value and chnl no
//   and declare token as pass / fail
//  if (  )
//  else
//  {
//     printf("vision_setloggingparms token 0xB  failed \n");
//     e_Status = TOKEN_FAILED;
//  }

   if ( e_Status == TOKEN_PASSED )
   {

      if ( ( u8_ff_completed == 0) || ( u8_gi_seq_completed == 0 ) )
      {

         printf("calling xylon_vec_config  \n");
         xylon_vec_config( st_vision_parms.chnl_no, st_vision_parms.typeofevent.params.cfgoption, \
          st_vision_parms.typeofevent.params.cfgvalue );
      }
   }
  
   if ( ( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
   {
       *u16_SDC_RAMBufIndex = u16BufferIndex;
       SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
       u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
       u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
       //printf("vision_mode_cfg at last * u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);
       SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
   }
   else
   {

      *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
      SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_MODE_CFG_UPDATEFAIL;
      SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
      printf(" vision_mode_cfg at last ERR_VISION_PARMS_UNKNOWN %d \n",*u16_TempResultBuffIndex);

   }
   return e_Status;
  
}

/*uint32_t my_get_itr_no(uint8_t type)
{
    uint32_t arr[3] = {1, 2, 2};

    if (type < 3)
        return arr[type];

    return 0;
}*/


/* ========================================================================= */
/* TOKEN HANDLERS - TRIGGER CONFIGURATION */
/* ========================================================================= */

/**
 * @brief Configure trigger settings (Token 0x12).
 *
 * @details
 * Parses channel number and trigger type (start/stop) from token buffer.
 * On trigger stop, returns file counts for periodic images, I2C logs, and error images.
 *
 * **Token Format:** `12:channel,trigger_type%`
 *
 * **Trigger Types:**
 * - 0x0: Stop capture (returns file counts)
 * - 0x1: Start capture (registers iteration callback)
 *
 * **Response (on stop):**
 * - Byte 0-1: Periodic image count (16-bit)
 * - Byte 2-3: I2C log count (16-bit, if duration > 0)
 * - Byte 4-5: Error image count (16-bit)
 *
 * @param[in] Buf Token buffer from SD card
 * @param[in,out] u16_SDC_RAMBufIndex Current buffer index (updated on return)
 *
 * @return TOKEN_PASSED on success, TOKEN_FAILED on parsing error
 *
 * @pre Buf != NULL
 * @pre u16_SDC_RAMBufIndex != NULL
 *
 * @post st_vision_parms updated with parsed parameters
 * @post Iteration callback registered (on start)
 * @post Result buffer contains file counts (on stop)
 */
TokenStatus vision_trig_cfg(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{

  TokenStatus e_Status = TOKEN_PASSED;
  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0, tempindex = 0;
  int8_t retval = 0;

  uint16_t u16_ChannelNum = 0, option = 0,imagecnt = 0, errorimgcnt  = 0, i2ccount = 0;

  ResultFormat_Length st_TestData;
  eVision_typeofconfig typeoftest;
  eVision_typeoftrigger triggertype;
  uint32_t value = 0;
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  
  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (Buf[u16BufferIndex] != PERCENTAGE) 
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex + 2;

  // Copy channel number
  u16_ChannelNum = (uint16_t) SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
  st_vision_parms.chnl_no = u16_ChannelNum;
  u16BufferIndex++;
    
  st_vision_parms.triggertype = (eVision_typeoftrigger)SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);
  
// TODO -check for range of trg value , chnl no
// and declare token as pass / fail
//  if (  )
//  else
//  {
//     printf("vision_setloggingparms token 0xB  failed \n");
//     e_Status = TOKEN_FAILED;
//  }

    if ( ( st_vision_parms.triggertype == 0x1 ) && ( Reset_flag == false ) )
    {
       /* create new folder with iteration and chnl number 
          if start capture is received in token */
       xylon_register_itrno_callback(st_vision_parms.chnl_no , &get_itr_no, FilePath);
    }
    
    
    if ( ( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
    {

       *u16_SDC_RAMBufIndex = u16BufferIndex;

       if ( ( s_prev_blk_id == TESTERETH_TRIGGERSEQ ) &&  ( st_vision_parms.triggertype == 0x0 ) )

       {
          
          SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 6);
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
         
          /* The no of files is having 2 bytes which dont fit in - code changes required  */
          /* what needs to be done  */

          /* if no of files is > 255, incremnt the cntr
             first get the return of vision_get_filecount in uint16 type;
             then send it as 2 separate bytes in results buff;
             do the same for  err  i2c images

        */
          imagecnt = vision_get_filecount( u16_ChannelNum, XYLON_VEC_CONF_LOG_PER_IMAGE );
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ( imagecnt & 0xFF00 ) >> 8;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = imagecnt & 0x00FF;

          if ( st_vision_logparms.logParms.duration != 0 )
          {
             i2ccount = vision_get_filecount(u16_ChannelNum, XYLON_VEC_CONF_LOG_IIC);
             u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ( i2ccount & 0xFF00 ) >> 8;
             u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = i2ccount & 0x00FF;
          }
          else
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = 0;
          
          /* TODO Update them once it is completed  */
          errorimgcnt = vision_get_filecount(u16_ChannelNum,XYLON_VEC_CONF_LOG_ERROR_IMAGE);

          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ( errorimgcnt & 0xFF00 ) >> 8;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = errorimgcnt & 0x00FF;

          //u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = 0;//vision_obj_periodicvideo_count();
          //u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = 0;//vision_obj_video_errors_count();

       }
       else
       {
          SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
       }

      // printf("vision_trig_cfg at last * u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);
       SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    }
    else
    {

      *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
      SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_TRIG_CFG_UPDATEFAIL;
      SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
      printf(" vision_trig_cfg at last ERR_VISION_PARMS_UNKNOWN %d \n",*u16_TempResultBuffIndex);

    }
    
    /* The actual trigger (both start/stop) are handled in sdcard.c file */
    return e_Status;

 
}

/* ========================================================================= */
/* TOKEN HANDLERS - I2C TRAFFIC CONFIGURATION */
/* ========================================================================= */

/**
 * @brief Configure I2C traffic logging (Token 0x13).
 *
 * @details
 * Parses I2C logger run status and duration from token buffer, then
 * initializes, starts, or stops I2C logger thread.
 *
 * **Token Format:**
 * - Init: `13:0,duration%`
 * - Start: `13:1%`
 * - Stop: `13:2%`
 *
 * **Run Status:**
 * - 0: Initialize logger with duration
 * - 1: Start logger thread
 * - 2: Stop logger thread
 *
 * @param[in] Buf Token buffer from SD card
 * @param[in,out] u16_SDC_RAMBufIndex Current buffer index (updated on return)
 *
 * @return TOKEN_PASSED on success, TOKEN_FAILED on I2C logger error
 *
 * @pre Buf != NULL
 * @pre u16_SDC_RAMBufIndex != NULL
 *
 * @post st_vision_logparms updated with parsed parameters
 * @post I2C logger initialized/started/stopped
 * @post Result buffer contains response
 */
TokenStatus vision_i2ctrafic_cfg(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{

  TokenStatus e_Status = TOKEN_PASSED;
  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0, tempindex = 0;
  int8_t retval = 0;
  uint16_t u16_ChannelNum = 0, option = 0;
  ResultFormat_Length st_TestData;
  eVision_typeofconfig typeoftest;
  eVision_typeoftrigger triggertype;
  uint32_t value = 0;
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
  extern struct i2c_logger i2clog_deser_data;

  
  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (Buf[u16BufferIndex] != PERCENTAGE) 
  {
    ++u16_DataLen;
    u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex + 2;

  st_vision_logparms.logParms.i2c_run_status = (uint8_t)SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);
  //printf (" st_vision_logparms.logParms.i2c_run_status %d \n", st_vision_logparms.logParms.i2c_run_status);

  
  if (st_vision_logparms.logParms.i2c_run_status == 0)    // 18:0,1388 
  {
      u16BufferIndex++;
      st_vision_logparms.logParms.duration = (uint32_t)SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);
      //printf (" st_vision_logparms.logParms.duration %d \n", st_vision_logparms.logParms.duration );

      int rc = I2CLogger_Init("/run/media/mmcblk0p1/i2c_logging.sh", "0x3", st_vision_logparms.logParms.duration);
      if (rc < 0) 
      {
         fprintf(stderr, "Init error %d\n", rc);
         return TOKEN_FAILED;
      }
      if (rc == 1) 
      {
         printf("Already initialized\n");
      }
  }
  else if (st_vision_logparms.logParms.i2c_run_status == 1)   // 18:1
  {   
      if(Reset_flag == false)
      I2CLogger_Start(); 
      //printf("Running? %d\n", I2CLogger_IsRunning());
  }
  else if (st_vision_logparms.logParms.i2c_run_status == 2)  // 18:2
  {
      I2CLogger_Stop();
  }
  
 // TODO -check for range of i2c_run_status value , duration
// and declare token as pass / fail
//  if (  )
//  else
//  {
//     printf("vision_setloggingparms token 0xB  failed \n");
//     e_Status = TOKEN_FAILED;
//  }
    if ( ( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
    {
       *u16_SDC_RAMBufIndex = u16BufferIndex;
       SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
       u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
       u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
       //printf("vision_i2ctrafic_cfg at last * u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);
       SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    }
    else
    {

      *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
      SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_I2CTRAFFIC_CFG_UPDATEFAIL;
      SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
      printf(" vision_i2ctrafic_cfg at last ERR_VISION_PARMS_UNKNOWN %d \n",*u16_TempResultBuffIndex);

    }

    return e_Status;
}

/* ========================================================================= */
/* TOKEN HANDLERS - RESET CONFIGURATION */
/* ========================================================================= */

/**
 * @brief Reset Xylon library (Token 0x14).
 *
 * @details
 * Parses reset status from token buffer, then resets Xylon video library
 * and restores default display settings.
 *
 * **Token Format:** `14:reset_status%`
 *
 * **Operations:**
 * - Call xylon_vec_reset() to reset library state
 * - Call xylon_vec_show(0x0003) to show only channels 1 and 2
 *
 * @param[in] Buf Token buffer from SD card
 * @param[in,out] u16_SDC_RAMBufIndex Current buffer index (updated on return)
 *
 * @return TOKEN_PASSED on success, TOKEN_FAILED on parsing error
 *
 * @pre Buf != NULL
 * @pre u16_SDC_RAMBufIndex != NULL
 *
 * @post Xylon library reset
 * @post Display shows only channels 1 and 2 (no overlay)
 * @post Result buffer contains response
 */
TokenStatus vision_reset_xylonlib(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{

  TokenStatus e_Status = TOKEN_PASSED;
  uint16_t u16_DataLen = 0, u16_ParcerLen = 0, u16BufferIndex = 0, tempindex = 0;
  int8_t retval = 0;
  uint16_t u16_ChannelNum = 0, option = 0;
  ResultFormat_Length st_TestData;
  eVision_typeofconfig typeoftest;
  eVision_typeoftrigger triggertype;
  uint32_t value = 0;
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  
  u16BufferIndex = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while (Buf[u16BufferIndex] != PERCENTAGE)
  {
     ++u16_DataLen;
     u16BufferIndex++;
  }

  u16BufferIndex = *u16_SDC_RAMBufIndex + 2;

  st_vision_logparms.logParms.resetstatus = (uint32_t)SharedLib_ExtractDataFromArrayToVar(Buf,&u16BufferIndex);
  

  // TODO -check for range of reset sattus/value , 
  // and declare token as pass / fail
  //  if (  )
  //  else
  //  {
  //     printf("vision_setloggingparms token 0xB  failed \n");
  //     e_Status = TOKEN_FAILED;
  //  }

   if ( e_Status == TOKEN_PASSED )
   {

      xylon_vec_reset();
      /* 
         reset the display to show only chn1 and chnl2 ; no overlay 
         needed if previously shown. 
      */
      xylon_vec_show(0x0003); 
   }

   if ( ( *u16_SDC_RAMBufIndex + u16_DataLen) == u16BufferIndex )
   {
       *u16_SDC_RAMBufIndex = u16BufferIndex;
       SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, 0);
       u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
       u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
       printf("vision_reset_xylonlib  at last * u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);
       SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    }
    else
    {

      *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
      SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_RESETCFG_UPDATEFAIL;
      SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
      printf(" vision_reset_xylonlib at last ERR_VISION_PARMS_UNKNOWN %d \n",*u16_TempResultBuffIndex);
    }
    return e_Status;
}

/* ========================================================================= */
/* I2C OPERATIONS - DEVICE MANAGEMENT */
/* ========================================================================= */

/**
 * @brief Close I2C file descriptor and reset global state.
 *
 * @details
 * Closes cached I2C file descriptor and resets all global I2C state variables.
 * Should be called during cleanup or when switching to a different I2C subsystem.
 *
 * @post g_i2c_fd = -1
 * @post g_last_addr = 0xFF
 * @post g_current_bus = -1
 */
void iic_get_close(void)
{
    if (g_i2c_fd >= 0)
    {
        close(g_i2c_fd);
        g_i2c_fd = -1;
        g_last_addr = 0xFF;
        g_current_bus = -1;
    }
}

#if 0
uint8_t iic_get(uint8_t u8_bus, uint8_t addr, uint8_t page_no, uint8_t reg_addr)
{
   
    char filename[20];

    // Check if bus has changed
    if (g_current_bus != u8_bus)
    {
        // Bus changed: close previous fd
        if (g_i2c_fd >= 0)
        {
            close(g_i2c_fd);
            g_i2c_fd = -1;
        }
        // Update current bus
        g_current_bus = u8_bus;
        g_last_addr = 0xFF; // Reset last address since bus changed
    }

    // Open the bus if not open
    if (g_i2c_fd < 0)
    {
        snprintf(filename, sizeof(filename), "/dev/i2c-%u", u8_bus);
        g_i2c_fd = open(filename, O_RDWR);
        if (g_i2c_fd < 0)
        {
            perror("Failed to open the I2C bus");
            return 0xFF;
        }
        g_last_addr = 0xFF; // reset address after reopening
    }

    // Set slave address if it changed
    if (addr != g_last_addr)
    {
        if (ioctl(g_i2c_fd, I2C_SLAVE, addr) < 0)
        {
            perror("Failed to set I2C slave address");
            close(g_i2c_fd);
            g_i2c_fd = -1;
            return 0xFF;
        }
        g_last_addr = addr;
    }
   
    // Write register address
    if (write(g_i2c_fd, &reg_addr, 1) != 1)
    {
        perror("Failed to write register address");
        return 0xFF;
    }

    // Read data
    uint8_t buf;
    if (read(g_i2c_fd, &buf, 1) != 1)
    {
        perror("Failed to read data");
        return 0xFF;
    }

    return buf;

}
#endif

/**
 * @brief Read single I2C register (backward compatibility wrapper).
 *
 * @details
 * Calls iic_get_multi() with length=1 for backward compatibility with
 * existing code. New code should use iic_get_multi() directly.
 *
 * @param[in] u8_bus I2C bus number (0-based)
 * @param[in] addr I2C slave address (7-bit)
 * @param[in] page_no Page number (unused, for API compatibility)
 * @param[in] reg_addr Register address
 *
 * @return Register value on success, 0xFF on error
 *
 * @deprecated Use iic_get_multi() for new code
 *
 * @see iic_get_multi()
 */
uint8_t iic_get(uint8_t u8_bus, uint8_t addr, uint8_t page_no, uint8_t reg_addr)
{
    uint8_t buf;
    uint8_t result = iic_get_multi(u8_bus, addr, page_no, reg_addr, 1, &buf);

    if (result == 0) {
        return 0xFF; /* Error */
    }

    return buf;
}

/**
 * @brief Read multiple consecutive I2C registers (optimized burst read).
 *
 * @details
 * Reads u8_len consecutive registers starting from reg_addr using a single
 * burst read transaction for optimal performance. Falls back to individual
 * reads if burst read fails.
 *
 * **Performance:**
 * - Burst read: 1 write() + 1 read() = 2 system calls
 * - Individual reads: 2N system calls (N = number of registers)
 *
 * **Error Codes (in out_buf):**
 * - 0xFF: Bus open failed
 * - 0xFE: Slave address set failed
 * - 0xFD: Register address write failed
 * - 0xFC: Register data read failed
 *
 * @param[in] u8_bus I2C bus number (0-based)
 * @param[in] addr I2C slave address (7-bit)
 * @param[in] page_no Page number (unused, for API compatibility)
 * @param[in] reg_addr Starting register address
 * @param[in] u8_len Number of consecutive registers to read (1-64)
 * @param[out] out_buf Output buffer (must be >= u8_len bytes)
 *
 * @return Number of registers successfully read (0 on total failure)
 *
 * @pre out_buf != NULL
 * @pre u8_len > 0 && u8_len <= IIC_MAX_REG_READ
 * @pre out_buf has space for at least u8_len bytes
 *
 * @post out_buf contains register values (or error codes)
 *
 * @warning NOT thread-safe (uses global state)
 *
 * @see iic_get()
 */
/* ═══════════════════════════════════════════════════════════════════════
* I2C TIMING CONFIGURATION
* ═══════════════════════════════════════════════════════════════════════ */

/* Delays in microseconds */
#define I2C_WRITE_TO_READ_DELAY_US 100 /**< Delay after write before read (100µs) */
#define I2C_INTER_BYTE_DELAY_US 50 /**< Delay between individual byte operations (50µs) */
#define I2C_BUS_SETTLE_DELAY_US 10 /**< Delay for bus to settle (10µs) */
#define I2C_RETRY_DELAY_US 1000 /**< Delay between retries (1ms) */

/* Maximum retries for transient errors */
#define I2C_MAX_RETRIES 3

/* ═══════════════════════════════════════════════════════════════════════
* HELPER FUNCTION: Sleep with microsecond precision
* ═══════════════════════════════════════════════════════════════════════ */

static inline void i2c_delay_us(uint32_t microseconds) {
    usleep(microseconds);
}

/* ═══════════════════════════════════════════════════════════════════════
* MAIN FUNCTION WITH PROPER TIMING
* ═══════════════════════════════════════════════════════════════════════ */

uint8_t iic_get_multi(uint8_t u8_bus, uint8_t addr, uint8_t page_no,
    uint8_t reg_addr, uint8_t u8_len, uint8_t* out_buf)
{
    char filename[20];
    uint8_t success_count = 0;
    ssize_t bytes_read = 0;
    bool burst_read_success = false;

    /* Suppress unused parameter warning */
    (void)page_no;

    /* -----------------------------------------------------------------
     * Validate input parameters
     * ----------------------------------------------------------------- */

    if (!out_buf) {
        fprintf(stderr, "[iic_get_multi] ERROR: NULL output buffer\n");
        return 0;
    }

    if (u8_len == 0 || u8_len > IIC_MAX_REG_READ) {
        fprintf(stderr, "[iic_get_multi] ERROR: Invalid length %u (must be 1-%u)\n",
            u8_len, IIC_MAX_REG_READ);
        memset(out_buf, 0xFF, u8_len);
        return 0;
    }

    /* -----------------------------------------------------------------
     * Handle bus change (close old fd, reopen new bus)
     * ----------------------------------------------------------------- */

    if (g_current_bus != u8_bus) {
        /* Bus changed: close previous fd */
        if (g_i2c_fd >= 0) {
            close(g_i2c_fd);
            g_i2c_fd = -1;
        }
        /* Update current bus */
        g_current_bus = u8_bus;
        g_last_addr = 0xFF;
    }

    /* -----------------------------------------------------------------
     * Open I2C bus if not already open
     * ----------------------------------------------------------------- */

    if (g_i2c_fd < 0) {
        snprintf(filename, sizeof(filename), "/dev/i2c-%u", u8_bus);
        g_i2c_fd = open(filename, O_RDWR);
        if (g_i2c_fd < 0) {
            fprintf(stderr, "[iic_get_multi] ERROR: Failed to open %s: %s\n",
                filename, strerror(errno));
            memset(out_buf, 0xFF, u8_len);
            return 0;
        }
        g_last_addr = 0xFF;

        /*  NEW: Allow bus to settle after opening */
        i2c_delay_us(I2C_BUS_SETTLE_DELAY_US);
    }

    /* -----------------------------------------------------------------
     * Set I2C slave address if changed
     * ----------------------------------------------------------------- */

    if (addr != g_last_addr) {
        if (ioctl(g_i2c_fd, I2C_SLAVE, addr) < 0) {
            fprintf(stderr, "[iic_get_multi] ERROR: Failed to set I2C slave "
                "address 0x%02X: %s\n", addr, strerror(errno));
            close(g_i2c_fd);
            g_i2c_fd = -1;
            g_last_addr = 0xFF;
            memset(out_buf, 0xFE, u8_len);
            return 0;
        }
        g_last_addr = addr;

        /*  NEW: Allow address change to settle */
        i2c_delay_us(I2C_BUS_SETTLE_DELAY_US);
    }

    /* -----------------------------------------------------------------
     * OPTIMIZED: Attempt single burst read transaction WITH RETRY
     * ----------------------------------------------------------------- */

    for (uint8_t retry = 0; retry < I2C_MAX_RETRIES && !burst_read_success; retry++) {
        if (retry > 0) {
            fprintf(stderr, "[iic_get_multi] INFO: Retry attempt %u/%u for burst read\n",
                retry + 1, I2C_MAX_RETRIES);
            i2c_delay_us(I2C_RETRY_DELAY_US);
        }

        /* Step 1: Write starting register address */
        if (write(g_i2c_fd, &reg_addr, 1) == 1) {

            /*  CRITICAL: Delay between write and read */
            i2c_delay_us(I2C_WRITE_TO_READ_DELAY_US);

            /* Step 2: Read all consecutive registers */
            bytes_read = read(g_i2c_fd, out_buf, u8_len);

            if (bytes_read == (ssize_t)u8_len) {
                /*  SUCCESS: All registers read */
                burst_read_success = true;
                success_count = u8_len;
                break;
            }
            else if (bytes_read > 0) {
                /*  PARTIAL SUCCESS */
                fprintf(stderr, "[iic_get_multi] WARNING: Partial read "
                    "(expected %u bytes, got %zd bytes)\n",
                    u8_len, bytes_read);

                burst_read_success = true;
                success_count = (uint8_t)bytes_read;

                /* Fill remaining registers with error code */
                for (uint8_t i = success_count; i < u8_len; i++) {
                    out_buf[i] = 0xFC;
                }
                break;
            }
            else {
                /*  Read returned 0 or error */
                fprintf(stderr, "[iic_get_multi] WARNING: Burst read failed "
                    "(attempt %u/%u): %s\n",
                    retry + 1, I2C_MAX_RETRIES, strerror(errno));
            }
        }
        else {
            /*  Write failed */
            fprintf(stderr, "[iic_get_multi] WARNING: Failed to write register "
                "address 0x%02X (attempt %u/%u): %s\n",
                reg_addr, retry + 1, I2C_MAX_RETRIES, strerror(errno));
        }
    }

    /* -----------------------------------------------------------------
     * FALLBACK: Individual register reads (if burst read failed)
     * ----------------------------------------------------------------- */

    if (!burst_read_success) {
        fprintf(stderr, "[iic_get_multi] INFO: Falling back to individual reads\n");

        success_count = 0;

        for (uint16_t i = 0; i < u8_len; i++) {
            uint8_t current_reg = reg_addr + (uint8_t)i;
            bool read_success = false;

            /* Retry individual register read */
            for (uint8_t retry = 0; retry < I2C_MAX_RETRIES && !read_success; retry++) {
                if (retry > 0) {
                    i2c_delay_us(I2C_RETRY_DELAY_US);
                }

                /* Write register address */
                if (write(g_i2c_fd, &current_reg, 1) != 1) {
                    if (retry == I2C_MAX_RETRIES - 1) {
                        fprintf(stderr, "[iic_get_multi] ERROR: Failed to write register "
                            "address 0x%02X after %u retries: %s\n",
                            current_reg, I2C_MAX_RETRIES, strerror(errno));
                        out_buf[i] = 0xFD;
                    }
                    continue;
                }

                /*  CRITICAL: Delay between write and read */
                i2c_delay_us(I2C_WRITE_TO_READ_DELAY_US);

                /* Read register data */
                ssize_t result = read(g_i2c_fd, &out_buf[i], 1);

                if (result == 1) {
                    /*  Success */
                    read_success = true;
                    success_count++;
                    break;
                }
                else if (result == 0) {
                    /*  Read returned 0 bytes */
                    if (retry == I2C_MAX_RETRIES - 1) {
                        fprintf(stderr, "[iic_get_multi] ERROR: Read returned 0 bytes "
                            "for register 0x%02X after %u retries\n",
                            current_reg, I2C_MAX_RETRIES);
                        out_buf[i] = 0xFC;
                    }
                }
                else {
                    /*  Read error */
                    if (retry == I2C_MAX_RETRIES - 1) {
                        fprintf(stderr, "[iic_get_multi] ERROR: Failed to read register "
                            "0x%02X after %u retries: %s\n",
                            current_reg, I2C_MAX_RETRIES, strerror(errno));
                        out_buf[i] = 0xFC;
                    }
                }
            }

            /*  NEW: Delay between individual register reads */
            if (i < u8_len - 1) {
                i2c_delay_us(I2C_INTER_BYTE_DELAY_US);
            }
        }
    }

    return success_count;
}

#if 0
uint8_t iic_get_multi(uint8_t u8_bus, uint8_t addr, uint8_t page_no,
    uint8_t reg_addr, uint8_t u8_len, uint8_t* out_buf)
{
    char filename[20];
    uint8_t success_count = 0;
    ssize_t bytes_read = 0;
    bool burst_read_success = false;

    /* -----------------------------------------------------------------
     * Validate input parameters
     * ----------------------------------------------------------------- */

    if (!out_buf) {
        fprintf(stderr, "[iic_get_multi] ERROR: NULL output buffer\n");
        return 0;
    }

    if (u8_len == 0 || u8_len > IIC_MAX_REG_READ) {
        fprintf(stderr, "[iic_get_multi] ERROR: Invalid length %u (must be 1-%u)\n",
            u8_len, IIC_MAX_REG_READ);
        memset(out_buf, 0xFF, u8_len); /* Fill with error code */
        return 0;
    }

    /* -----------------------------------------------------------------
     * Handle bus change (close old fd, reopen new bus)
     * ----------------------------------------------------------------- */

    if (g_current_bus != u8_bus) {
        /* Bus changed: close previous fd */
        if (g_i2c_fd >= 0) {
            close(g_i2c_fd);
            g_i2c_fd = -1;
        }
        /* Update current bus */
        g_current_bus = u8_bus;
        g_last_addr = 0xFF; /* Reset last address since bus changed */
    }

    /* -----------------------------------------------------------------
     * Open I2C bus if not already open
     * ----------------------------------------------------------------- */

    if (g_i2c_fd < 0) {
        snprintf(filename, sizeof(filename), "/dev/i2c-%u", u8_bus);
        g_i2c_fd = open(filename, O_RDWR);
        if (g_i2c_fd < 0) {
            fprintf(stderr, "[iic_get_multi] ERROR: Failed to open %s: %s\n",
                filename, strerror(errno));
            memset(out_buf, 0xFF, u8_len); /* Fill with error code */
            return 0;
        }
        g_last_addr = 0xFF; /* Reset address after reopening */
    }

    /* -----------------------------------------------------------------
     * Set I2C slave address if changed
     * ----------------------------------------------------------------- */

    if (addr != g_last_addr) {
        if (ioctl(g_i2c_fd, I2C_SLAVE, addr) < 0) {
            fprintf(stderr, "[iic_get_multi] ERROR: Failed to set I2C slave "
                "address 0x%02X: %s\n", addr, strerror(errno));
            close(g_i2c_fd);
            g_i2c_fd = -1;
            g_last_addr = 0xFF;
            memset(out_buf, 0xFE, u8_len); /* Fill with error code */
            return 0;
        }
        g_last_addr = addr;
    }

    /* -----------------------------------------------------------------
     * OPTIMIZED: Attempt single burst read transaction
     * ----------------------------------------------------------------- */

     /* -----------------------------------------------------------------
      * Step 1: Write starting register address (single write)
      * ----------------------------------------------------------------- */
    if (write(g_i2c_fd, &reg_addr, 1) == 1) {
        /* -----------------------------------------------------------------
         * Step 2: Read all consecutive registers (single read)
         * ----------------------------------------------------------------- */
        bytes_read = read(g_i2c_fd, out_buf, u8_len);

        if (bytes_read == (ssize_t)u8_len) {
            /*  SUCCESS: All registers read in single burst transaction */
            burst_read_success = true;
            success_count = u8_len;
        }
        else if (bytes_read > 0) {
            /*  PARTIAL SUCCESS: Some registers read, rest failed */
            fprintf(stderr, "[iic_get_multi] WARNING: Partial read "
                "(expected %u bytes, got %zd bytes)\n",
                u8_len, bytes_read);

            burst_read_success = true;
            success_count = (uint8_t)bytes_read;

            /* Fill remaining registers with error code */
            for (uint8_t i = success_count; i < u8_len; i++) {
                out_buf[i] = 0xFC; /* Error code: read failed */
            }
        }
        else {
            /*  Read failed: Will fall through to individual reads */
            fprintf(stderr, "[iic_get_multi] ERROR: Burst read failed: %s\n",
                strerror(errno));
            burst_read_success = false;
        }
    }
    else {
        /*  Write failed: Will fall through to individual reads */
        fprintf(stderr, "[iic_get_multi] ERROR: Failed to write register "
            "address 0x%02X: %s\n", reg_addr, strerror(errno));
        burst_read_success = false;
    }

    /* -----------------------------------------------------------------
     * FALLBACK: Individual register reads (if burst read failed)
     * ----------------------------------------------------------------- */

    if (!burst_read_success) {
        fprintf(stderr, "[iic_get_multi] INFO: Falling back to individual reads\n");

        success_count = 0;

        for (uint8_t i = 0; i < u8_len; i++) {
            uint8_t current_reg = reg_addr + i;

            /* Write register address */
            if (write(g_i2c_fd, &current_reg, 1) != 1) {
                fprintf(stderr, "[iic_get_multi] ERROR: Failed to write register "
                    "address 0x%02X: %s\n", current_reg, strerror(errno));
                out_buf[i] = 0xFD; /* Error code: write failed */
                continue; /* Try next register */
            }

            /* Read register data */
            if (read(g_i2c_fd, &out_buf[i], 1) != 1) {
                fprintf(stderr, "[iic_get_multi] ERROR: Failed to read register "
                    "0x%02X: %s\n", current_reg, strerror(errno));
                out_buf[i] = 0xFC; /* Error code: read failed */
                continue; /* Try next register */
            }

            /* Success */
            success_count++;
        }
    }

    return success_count;
}

#endif

#if 0
/**
 * @brief Read one byte from an I2C device register using a single atomic transaction.
 *
 * This function avoids separate write()/read() syscalls and avoids I2C_SLAVE ioctl.
 * It uses I2C_RDWR with two messages (write register address, then read data),
 * which is more reliable and prevents EPERM/EBUSY issues seen with plain write().
 *
 * Address notes:
 * - Pass 7-bit slave address (e.g., 0x36). Do NOT left-shift.
 * - reg_addr is 8-bit. For 16-bit registers.
 *
 * Error handling:
 * - Retries limited times on EBUSY/ETIMEDOUT/EREMOTEIO.
 * - Returns 0xFF on failure.
 *
 * @param u8_bus I2C bus index (e.g., 0, 1, 2)
 * @param addr 7-bit I2C device address (e.g., 0x36)
 * @param page_no Unused here (kept for API compatibility)
 * @param reg_addr 8-bit register address
 * @return uint8_t Register value on success, 0xFF on error
 */
uint8_t iic_get(uint8_t u8_bus, uint8_t addr, uint8_t page_no, uint8_t reg_addr)
{
   printf("bus: %d and addr: %d and reg_addr: %d\n", u8_bus, addr, reg_addr);
    (void)page_no; // Not used in this variant

    // Reopen the device if bus changed
    if (g_current_bus != (int)u8_bus) {
        if (g_i2c_fd >= 0) {
            close(g_i2c_fd);
            g_i2c_fd = -1;
        }
        g_current_bus = u8_bus;
        g_last_addr = 0xFF;
    }

    // Open device node if needed
    if (g_i2c_fd < 0) {
        char filename[32];
        snprintf(filename, sizeof(filename), "/dev/i2c-%u", u8_bus);
        g_i2c_fd = open(filename, O_RDWR | O_CLOEXEC);
        if (g_i2c_fd < 0) {
            // Permissions or missing node: run as root or fix udev/group
            perror("open(/dev/i2c-X) failed");
            return 0xFF;
        }
    }

    // Prepare  write-then-read transaction
    uint8_t wbuf[1] = { reg_addr };
    uint8_t rbuf[1] = { 0 };

    struct i2c_msg msgs[2];
    memset(msgs, 0, sizeof(msgs));

    // 1) Write register address
    msgs[0].addr = addr; // 7-bit address
    msgs[0].flags = 0; // Write
    msgs[0].len = sizeof(wbuf);
    msgs[0].buf = wbuf;

    // 2) Read register value
    msgs[1].addr = addr; // Same addr
    msgs[1].flags = I2C_M_RD; // Read
    msgs[1].len = sizeof(rbuf);
    msgs[1].buf = rbuf;

    struct i2c_rdwr_ioctl_data xfer = {
        .msgs = msgs,
        .nmsgs = 2
    };
    printf("rc fd : %d\n",g_i2c_fd);
    // Bounded retries on common transient errors
    const int max_retries = 3;
    for (int attempt = 0; attempt < max_retries; ++attempt) {
      printf("inside retrys\n");
        if (ioctl(g_i2c_fd, I2C_RDWR, &xfer) == 0) {
            printf("success i2c\n");
            return rbuf[0]; // Success
        }
        printf("failed and after sucess\n");
        int e = errno;
        if (e == EBUSY || e == ETIMEDOUT || e == EREMOTEIO) {
            perror("Read failed : ");
            usleep(2000 * (attempt + 1));  
            continue;
        }

        // EPERM/EACCES -> permission issue (not a logic bug)
        // Other errors: break and return 0xFF
        break;
    }
    printf("came end\n");
    return 0xFF;
}

#endif


/**
 * @brief Extract I2C read parameters from token buffer and execute read.
 *
 * @details
 * **MODIFIED in v2.5.5:** Now supports multi-register reads via u8_len parameter.
 *
 * **Token Format:**
 * - Direct access: `1A:1,bus,addr,len,reg`
 * - Indirect access: `1A:2,bus,addr,page,len,reg`
 *
 * **Response Format (Positive):**
 * ```
 * [ResultFormat | Length | Data1 | Data2 | ... | DataN]
 * ```
 *
 * **Response Format (Negative):**
 * ```
 * [ResultFormat | Length | ErrorCode]
 * ```
 *
 * @param Buf Token buffer from SD card
 * @param u16_SDC_RAMBufIndex Current buffer index (updated on return)
 *
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_iicget(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex)
{
    TokenStatus e_Status = TOKEN_PASSED;
    uint16_t u16_DataLen = 0;
    uint16_t u16BufferIndex = 0;
    ResultFormat_Length st_TestData;
    st_iic_get st_iic_obj;
    uint8_t read_buf[IIC_MAX_REG_READ];
    uint8_t success_count = 0;

    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
    uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    /* -----------------------------------------------------------------
     * Find complete frame data length (scan until PERCENTAGE delimiter)
     * ----------------------------------------------------------------- */

    u16BufferIndex = *u16_SDC_RAMBufIndex;
    while (Buf[u16BufferIndex] != PERCENTAGE) {
        ++u16_DataLen;
        u16BufferIndex++;
    }

    u16BufferIndex = *u16_SDC_RAMBufIndex + 2; /* Skip command header */

    /* -----------------------------------------------------------------
     * Read deserializer device address from config file
     * ----------------------------------------------------------------- */

    int rc = read_deser_ini_devaddr("/run/media/mmcblk0p1/plf_vip_ppi_raw12_yuv422/deser.ini");

    if (rc == 0 && g_devAddrFound) {
        /* Device address found and loaded into g_devAddrVal */
    }
    else if (rc == 1) {
        fprintf(stderr, "[vision_iicget] WARNING: devAddr not found in deser.ini\n");
    }
    else {
        fprintf(stderr, "[vision_iicget] ERROR: Failed to open deser.ini\n");
    }

    /* ?????????????????????????????????????????????????????????????????
     * Parse token parameters
     * ????????????????????????????????????????????????????????????????? */

     /* Sub-type: 1=direct, 2=indirect (with page) */
    st_iic_obj.u8_sub_type = (uint8_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    u16BufferIndex++;

    /* I2C bus number */
    st_iic_obj.u8_bus = (uint8_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    u16BufferIndex++;

    /* I2C slave address (override with deser.ini value if available) */
    st_iic_obj.u8_addr = (uint8_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    if (g_devAddrFound) {
        st_iic_obj.u8_addr = (g_devAddrVal >> 1); /* Convert 8-bit to 7-bit address */
    }
    u16BufferIndex++;

    /* Page number (for indirect access only) */
    if (st_iic_obj.u8_sub_type == INDIRECT_REG_ACCESS) {
        st_iic_obj.u16_page_no = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
        u16BufferIndex++;
    }
    else {
        st_iic_obj.u16_page_no = 0;
    }

    /* -----------------------------------------------------------------
     * Extract length and starting register address 
     * ----------------------------------------------------------------- */

     /* Number of registers to read */
    st_iic_obj.u8_len = (uint8_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);
    u16BufferIndex++;

    /* Starting register address */
    st_iic_obj.u16_reg = (uint16_t)SharedLib_ExtractDataFromArrayToVar(Buf, &u16BufferIndex);

    /* -----------------------------------------------------------------
     * Validate parameters
     * ----------------------------------------------------------------- */

    if (st_iic_obj.u8_len == 0 || st_iic_obj.u8_len > IIC_MAX_REG_READ) {
        fprintf(stderr, "[vision_iicget] ERROR: Invalid length %u (must be 1-%u)\n",
            st_iic_obj.u8_len, IIC_MAX_REG_READ);
        *u16_SDC_RAMBufIndex += u16_DataLen;
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_IICGET_UPDATEFAIL;
        SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
        return TOKEN_FAILED;
    }

    /* -----------------------------------------------------------------
     * Validate buffer index (ensure we parsed entire token correctly)
     * ----------------------------------------------------------------- */

    if ((*u16_SDC_RAMBufIndex + u16_DataLen) != u16BufferIndex) {
        fprintf(stderr, "[vision_iicget] ERROR: Token parsing mismatch "
            "(expected %u, got %u)\n",
            *u16_SDC_RAMBufIndex + u16_DataLen, u16BufferIndex);
        *u16_SDC_RAMBufIndex += u16_DataLen;
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_IICGET_UPDATEFAIL;
        SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
        return TOKEN_FAILED;
    }

    /* -----------------------------------------------------------------
     * Perform I2C read operation (multi-register)
     * ----------------------------------------------------------------- */

     /* Read consecutive registers starting from u16_reg */
    success_count = iic_get_multi(st_iic_obj.u8_bus,
        st_iic_obj.u8_addr,
        (uint8_t)st_iic_obj.u16_page_no,
        (uint8_t)st_iic_obj.u16_reg,
        st_iic_obj.u8_len,
        read_buf);

    /* -----------------------------------------------------------------
     * Write result to output buffer
     * ----------------------------------------------------------------- */

    *u16_SDC_RAMBufIndex = u16BufferIndex;

    if (success_count > 0) {
        /* Positive response: write all register values */
        SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, st_iic_obj.u8_len);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

        /* Copy all register values to result buffer */
        for (uint8_t i = 0; i < st_iic_obj.u8_len; i++) {
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = read_buf[i];
        }
    }
    else {
        /* Negative response: I2C read failed */
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_VISION_IICGET_UPDATEFAIL;
        fprintf(stderr, "[vision_iicget] ERROR: I2C read failed (success_count=0)\n");
    }

    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    return e_Status;
}

/* ========================================================================= */
/* GOLDEN IMAGE OPERATIONS */
/* ========================================================================= */

/**
 * @brief Check golden image presence and validity.
 *
 * @details
 * Scans golden image directories for both channels and validates that at
 * least 2 golden image files exist per channel. If found, performs golden
 * image rerun operations (rename, copy to video checker directory).
 *
 * **Golden Image Paths:**
 * - Channel 1: `{FilePath}/GoldenImage/ImageGold_1/`
 * - Channel 2: `{FilePath}/GoldenImage/ImageGold_2/`
 *
 * @return true if golden images found and valid, false otherwise
 *
 * @pre FilePath global variable must be set
 *
 * @post Golden images copied to video_checker directory (if valid)
 */
bool vision_gi_image_status(void)
{

   std::error_code ec;
   printf("File path %s \n",FilePath);
   char fullPath_ch1[200];
   char fullPath_ch2[200];
   char fullPath[200];
   char command[200];
   uint8_t u8_itrn = 0;

   snprintf((char *)fullPath_ch1,200,"%s/GoldenImage/ImageGold_1/",FilePath);
   snprintf((char *)fullPath_ch2,200,"%s/GoldenImage/ImageGold_2/",FilePath);
   int file_count_1 = 0,file_count_2 = 0;

   try {
        // Iterate through the directory entries
     for (const auto& entry : std::filesystem::directory_iterator(fullPath_ch1)) {
         // Check if the entry is a regular file (not a directory or other special file)
         if (std::filesystem::is_regular_file(entry.status())) {
             file_count_1++;
             memcpy(fullPath,fullPath_ch1,200);
       }
    }

    //std::cout << "Number of files in " << fullPath.c_str() << ": " << file_count << std::endl;
    printf("Number of files in %s is %d \n",fullPath_ch1 ,file_count_1);

    // Iterate through the directory entries
    for ( const auto& entry : std::filesystem::directory_iterator(fullPath_ch2) ) {
         // Check if the entry is a regular file ( not a directory or other special file )
         if (std::filesystem::is_regular_file(entry.status())) {
             file_count_2++;
       }
    }
    //std::cout << "Number of files in " << fullPath.c_str() << ": " << file_count << std::endl;
    printf ("Number of files in %s is %d \n", fullPath_ch2 ,file_count_2);

  } catch (const std::filesystem::filesystem_error& e) {
     //std::cerr << "Error accessing directory: " << e.what() << std::endl;
     printf("Error accessing GI directory %s \n" ,fullPath_ch1);
     printf("Error accessing GI directory %s \n" ,fullPath_ch2);
  }

   //TODO  filecount > 1 or 2 ???? ; FIX this low priority issue wrt GI; write comments
   if ( ( file_count_1 >= 2 ) || ( file_count_2 >= 2 ) )
   {

      for ( u8_itrn = 1; u8_itrn <= 2; u8_itrn++)
      {

         ( u8_itrn == 1 ) ? memcpy(fullPath,fullPath_ch1,200):memcpy(fullPath,fullPath_ch2,200);
         xylon_gi_rerun_oprns( fullPath, u8_itrn );
         snprintf((char *)command,200,"ls -l /run/media/mmcblk0p1/video_checker/*.raw");
         if ( system(command)  == 0 ) 
         { 
            printf("==========================================================\n");
            printf("                                                          \n");
            printf("*******Golden Image presence confirmed for path %s *******\n",fullPath);
            printf("                                                          \n");
            printf("==========================================================\n");

         }
      }
      return 1;
  }
  else
  {
     printf("XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX\n");
     printf("                                                                   \n");
     printf("*****Golden Image file does not exist for path %s !!!!!!!!!!!!!!!! \n",fullPath);
     printf("                                                                   \n");
     printf("XXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXXX\n");
     printf("                                                                   \n");
     return 0;

  }
}

/**
 * @brief Perform golden image rerun operations (rename, copy).
 *
 * @details
 * Changes permissions, renames, and copies golden image files to the
 * video checker directory for comparison operations.
 *
 * **Operations:**
 * 1. chmod 777 on all .raw files in Path
 * 2. Rename first .raw file to imggold{itrn}.raw
 * 3. Copy renamed file to /run/media/mmcblk0p1/video_checker/
 *
 * @param[in] Path Directory path containing golden image files
 * @param[in] itrn Iteration number (1 for channel 1, 2 for channel 2)
 *
 * @pre Path != NULL
 * @pre Path contains at least one .raw file
 *
 * @post Golden image file copied to video_checker directory
 */
void xylon_gi_rerun_oprns(char* Path, uint8_t itrn)
{

   char command[200];
   snprintf((char *)command,200,"chmod 777  %s*.raw",Path);
   if ( system(command)  == 0 ) 
   {
      //printf("Successfully changed the permissions of the  file \n");
   }

   
   snprintf((char *)command,200,"mv %s*.raw  %simggold%u.raw",Path,Path,itrn);

   //printf("command is %s \n",command);
   if ( system(command)  == 0 ) 
   {
     // printf("Successfully renamed the GI raw file \n");
   }

   snprintf((char *)command,200,"cp %simggold%u.raw  /run/media/mmcblk0p1/video_checker/",Path,itrn);

   if ( system(command)  == 0 ) 
   {
      //printf("Successfully copied the GI raw file \n");
   }
}
/* ========================================================================= */
/* FILE COUNTING OPERATIONS */
/* ========================================================================= */

/**
 * @brief Get file count for specified channel and file type.
 *
 * @details
 * Counts the number of files in the directory corresponding to the specified
 * channel and file type. Handles rollover for counts > 255 using a 16-bit
 * return value.
 *
 * **Return Value Format:**
 * - Bits [15:8]: Rollover counter (0-255)
 * - Bits [7:0]: File count (0-255)
 *
 * @param[in] u16_ChannelNum Channel number (0-based)
 * @param[in] filetype File type (eVision_log_types)
 *
 * @return Merged value (rollover_counter << 8 | file_count)
 *
 * @note Info.txt file is excluded from count
 */
uint16_t vision_get_filecount(uint16_t u16_ChannelNum, uint8_t filetype)
{

   std::error_code ec;
   char fullPath[100];

   //snprintf((char *)fullPath,100,"%s/",xylon_get_path_details(u16_ChannelNum,filetype));
   printf("vision_obj_file_count file path %s\n",fullPath);

   uint8_t file_count_1 = 0; 
   uint8_t cntr_chnl_1 = 0;
   uint16_t merged_value = 0;

   try {
        // Iterate through the directory entries
     for ( const auto& entry : std::filesystem::directory_iterator(fullPath)) {
         // Check if the entry is a regular file (not a directory or other special file)
         if ( std::filesystem::is_regular_file(entry.status())) {

             file_count_1++;
             if ( file_count_1 == 255 )
             {
                file_count_1 = 0;
                cntr_chnl_1++;
                if ( cntr_chnl_1 == 255 )
                {
                   printf(" !!!!! Roll over counter reached max value for filetype %d \n",filetype);
                   cntr_chnl_1 = 0;
                }
             }
       }
    }

    /* remove Info.txt file from count list */
    file_count_1--;
    merged_value = ( ( cntr_chnl_1 | 0xff00 ) << 8 ) | file_count_1;
    printf("Number of files in %s counter %d and no of files is %d \n",fullPath ,cntr_chnl_1, file_count_1);

  } catch (const std::filesystem::filesystem_error& e) {
      printf("Error accessing directory %s \n", fullPath);
  }
  return merged_value; 

}

int32_t vision_obj_i2cfile_count()
{
   return 0;
}

int32_t vision_obj_errorimage_count()
{
   return 0;
}

int32_t vision_obj_periodicvideo_count()
{
   return 0;
}

int32_t vision_obj_video_errors_count()
{
   return 0;
}

/* ========================================================================= */
/* I2C LOGGER - HELPER FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Add milliseconds to timespec structure.
 *
 * @details
 * Helper function for I2C logger thread timing. Adds specified milliseconds
 * to a timespec structure, handling nanosecond overflow correctly.
 *
 * @param[in,out] ts Pointer to timespec structure (modified in-place)
 * @param[in] ms Milliseconds to add
 *
 * @pre ts != NULL
 * @pre ts->tv_nsec < 1,000,000,000
 *
 * @post ts updated with added time
 */
static inline void ts_add_ms(struct timespec* ts, unsigned ms)
{
    ts->tv_sec += ms / 1000;
    long add_ns = (long)(ms % 1000) * 1000000L;
    ts->tv_nsec += add_ns;

    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

/**
 * @brief Get current monotonic time.
 *
 * @details
 * Helper function for I2C logger thread timing. Returns current time from
 * CLOCK_MONOTONIC (not affected by system time changes).
 *
 * @return Current monotonic time
 */
static inline struct timespec now_mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts;
}

/* ========================================================================= */
/* I2C LOGGER - INITIALIZATION */
/* ========================================================================= */

/**
 * @brief Initialize I2C logger with script path and periodicity.
 *
 * @details
 * Initializes the I2C logger thread infrastructure with specified script
 * path, arguments, and execution period. Can only be initialized once;
 * subsequent calls return 1 without re-initializing.
 *
 * **Default Values:**
 * - script_path: "/run/media/mmcblk0p1/i2c_logging.sh"
 * - script_arg: "0x3"
 * - period_ms: 1000 (if 0 passed)
 *
 * @param[in] script_path Path to I2C logging script (NULL = use default)
 * @param[in] script_arg Script argument (NULL = use default "0x3")
 * @param[in] period_ms Execution period in milliseconds (0 = use default 1000ms)
 *
 * @return 0 on success, 1 if already initialized, negative errno on error
 *
 * @post g_initialized = true on success
 * @post g_i2clogger structure initialized
 */
int I2CLogger_Init(const char* script_path, const char* script_arg, unsigned period_ms)
{
    pthread_mutex_lock(&g_init_mtx);

    if (g_initialized) {
        pthread_mutex_unlock(&g_init_mtx);
        return 1; /* Already initialized */
    }

    memset(&g_i2clogger, 0, sizeof(g_i2clogger));

    if (pthread_mutex_init(&g_i2clogger.mtx, NULL) != 0) {
        pthread_mutex_unlock(&g_init_mtx);
        return -errno;
    }

    if (pthread_cond_init(&g_i2clogger.cv, NULL) != 0) {
        pthread_mutex_unlock(&g_init_mtx);
        return -errno;
    }

    g_i2clogger.created = false;
    g_i2clogger.should_run = false;
    g_i2clogger.terminate = false;
    g_i2clogger.period_ms = period_ms ? period_ms : 1000;
    g_i2clogger.script_path = strdup(script_path ? script_path : "/run/media/mmcblk0p1/i2c_logging.sh");
    g_i2clogger.script_arg = strdup(script_arg ? script_arg : "0x3");

    if (!g_i2clogger.script_path || !g_i2clogger.script_arg) {
        pthread_mutex_unlock(&g_init_mtx);
        return -ENOMEM;
    }

    /* Read device address from deser.ini */
    int rc = read_deser_ini_devaddr("/run/media/mmcblk0p1/plf_vip_ppi_raw12_yuv422/deser.ini");

    if (rc == 0 && g_devAddrFound) {
        printf("Found devAddr: %s (numeric 0x%x)\n", g_devAddrStr, g_devAddrVal);
    }
    else if (rc == 1) {
        printf("variable devAddr not found\n");
    }
    else {
        printf("Error opening deser.ini\n");
    }

    g_initialized = true;
    pthread_mutex_unlock(&g_init_mtx);
    return 0;
}

/**
 * @brief I2C logger thread function.
 *
 * @details
 * Main thread function for I2C logger. Executes I2C logging script
 * periodically until stopped or terminated. Uses condition variable
 * for efficient sleep/wakeup mechanism.
 *
 * **Thread Lifecycle:**
 * 1. Wait for should_run signal
 * 2. Execute script via system()
 * 3. Sleep until next period (using pthread_cond_timedwait)
 * 4. Repeat until terminate signal received
 *
 * @param[in] arg Unused (required by pthread API)
 *
 * @return NULL (required by pthread API)
 *
 * @note This function runs in a separate thread
 */
static void* i2c_logger_thread(void* arg)
{
    (void)arg;
    char cmd[512];

    for (;;) {
        pthread_mutex_lock(&g_i2clogger.mtx);

        /* Wait for start signal */
        while (!g_i2clogger.should_run && !g_i2clogger.terminate) {
            pthread_cond_wait(&g_i2clogger.cv, &g_i2clogger.mtx);
        }

        if (g_i2clogger.terminate) {
            pthread_mutex_unlock(&g_i2clogger.mtx);
            break;
        }

        unsigned period_ms = g_i2clogger.period_ms;
        const char* path = g_i2clogger.script_path ? g_i2clogger.script_path : "/run/media/mmcblk0p1/i2c_logging.sh";
        const char* argx = g_i2clogger.script_arg ? g_i2clogger.script_arg : "0x3";
        pthread_mutex_unlock(&g_i2clogger.mtx);

        /* Schedule next absolute wakeup */
        struct timespec next = now_mono();
        ts_add_ms(&next, period_ms);

        /* Build and execute command */
        int n = snprintf(cmd, sizeof(cmd), "%s %s", path, argx);
        if (n < 0 || (size_t)n >= sizeof(cmd)) {
            fprintf(stderr, "i2c_logger: command too long or format error\n");
        }
        else {
            int rc = system(cmd);
            if (rc == -1) {
                fprintf(stderr, "i2c_logger: system() failed: %s\n", strerror(errno));
            }
            else if (WIFEXITED(rc) && WEXITSTATUS(rc) != 0) {
                /* Script exited with non-zero status (commented out for less verbosity) */
                // fprintf(stderr, "i2c_logger: script exit code=%d\n", WEXITSTATUS(rc));
            }
            else if (WIFSIGNALED(rc)) {
                fprintf(stderr, "i2c_logger: script killed by signal %d\n", WTERMSIG(rc));
            }
        }

        /* Wait until next period or state change */
        pthread_mutex_lock(&g_i2clogger.mtx);
        while (!g_i2clogger.terminate && g_i2clogger.should_run) {
            int r = pthread_cond_timedwait(&g_i2clogger.cv, &g_i2clogger.mtx, &next);
            (void)r;
            if (!g_i2clogger.should_run) {
                break;
            }
            /* If timed out, loop to execute next period */
            break;
        }
        pthread_mutex_unlock(&g_i2clogger.mtx);
    }

    return NULL;
}

/* ========================================================================= */
/* I2C LOGGER - CONTROL FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Start I2C logger thread.
 *
 * @details
 * Creates and starts the I2C logger thread if not already created, or
 * resumes execution if thread was previously stopped.
 *
 * **Behavior:**
 * - First call: Creates thread and starts execution
 * - Subsequent calls: Resumes execution if stopped
 *
 * @return 0 on success, 1 if already running, negative errno on error
 *
 * @pre I2CLogger_Init() must be called first
 *
 * @post Thread created and running (if not already created)
 * @post g_i2clogger.should_run = true
 */
int I2CLogger_Start(void)
{
    if (!g_initialized) {
        return -EINVAL;
    }

    pthread_mutex_lock(&g_i2clogger.mtx);

    if (!g_i2clogger.created) {
        /* First start: create thread */
        g_i2clogger.should_run = true;
        g_i2clogger.terminate = false;

        int rc = pthread_create(&g_i2clogger.th, NULL, i2c_logger_thread, NULL);
        if (rc != 0) {
            pthread_mutex_unlock(&g_i2clogger.mtx);
            return -rc;
        }

        g_i2clogger.created = true;
        pthread_mutex_unlock(&g_i2clogger.mtx);
        return 0;
    }

    if (g_i2clogger.should_run) {
        pthread_mutex_unlock(&g_i2clogger.mtx);
        return 1; /* Already running */
    }

    /* Resume execution */
    g_i2clogger.should_run = true;
    pthread_cond_signal(&g_i2clogger.cv);
    pthread_mutex_unlock(&g_i2clogger.mtx);
    return 0;
}

/**
 * @brief Check if I2C logger is currently running.
 *
 * @details
 * Thread-safe check of I2C logger running state.
 *
 * @return 1 if running, 0 if not running or not initialized
 */
int I2CLogger_IsRunning(void)
{
    if (!g_initialized) {
        return 0;
    }

    pthread_mutex_lock(&g_i2clogger.mtx);
    int r = (g_i2clogger.created && g_i2clogger.should_run) ? 1 : 0;
    pthread_mutex_unlock(&g_i2clogger.mtx);
    return r;
}

/**
 * @brief Stop I2C logger thread (pause execution).
 *
 * @details
 * Pauses I2C logger execution without destroying the thread. Thread can
 * be resumed later with I2CLogger_Start().
 *
 * @return 0 on success, 1 if not created, 2 if already stopped, negative errno on error
 *
 * @pre I2CLogger_Init() must be called first
 *
 * @post g_i2clogger.should_run = false
 * @post Thread remains alive but paused
 */
int I2CLogger_Stop(void)
{
    if (!g_initialized) {
        return -EINVAL;
    }

    pthread_mutex_lock(&g_i2clogger.mtx);

    if (!g_i2clogger.created) {
        pthread_mutex_unlock(&g_i2clogger.mtx);
        return 1; /* Not created -> nothing to stop */
    }

    if (!g_i2clogger.should_run) {
        pthread_mutex_unlock(&g_i2clogger.mtx);
        return 2; /* Already stopped */
    }

    g_i2clogger.should_run = false;
    pthread_cond_signal(&g_i2clogger.cv);
    pthread_mutex_unlock(&g_i2clogger.mtx);
    return 0;
}

/**
 * @brief Kill I2C logger thread and clean up resources.
 *
 * @details
 * Terminates the I2C logger thread and frees all allocated resources.
 * After calling this function, the module is uninitialized and can be
 * initialized again with I2CLogger_Init().
 *
 * **Cleanup Operations:**
 * 1. Signal thread termination
 * 2. Wait for thread to exit (pthread_join)
 * 3. Free script_path and script_arg strings
 * 4. Destroy mutex and condition variable
 * 5. Reset global state
 *
 * @return 0 on success, 1 if not initialized
 *
 * @post g_initialized = false
 * @post All resources freed
 * @post Thread terminated
 */
int I2CLogger_Kill(void)
{
    pthread_mutex_lock(&g_init_mtx);

    if (!g_initialized) {
        pthread_mutex_unlock(&g_init_mtx);
        return 1; /* Nothing to kill */
    }

    pthread_mutex_unlock(&g_init_mtx);

    pthread_mutex_lock(&g_i2clogger.mtx);

    if (!g_i2clogger.created) {
        /* Even if not created, deinit resources */
        pthread_mutex_unlock(&g_i2clogger.mtx);
    }
    else {
        /* Signal termination and wait for thread to exit */
        g_i2clogger.terminate = true;
        pthread_cond_signal(&g_i2clogger.cv);
        pthread_mutex_unlock(&g_i2clogger.mtx);
        pthread_join(g_i2clogger.th, NULL);
    }

    /* Clean up resources */
    if (g_i2clogger.script_path) {
        free(g_i2clogger.script_path);
        g_i2clogger.script_path = NULL;
    }

    if (g_i2clogger.script_arg) {
        free(g_i2clogger.script_arg);
        g_i2clogger.script_arg = NULL;
    }

    pthread_mutex_destroy(&g_i2clogger.mtx);
    pthread_cond_destroy(&g_i2clogger.cv);

    pthread_mutex_lock(&g_init_mtx);
    memset(&g_i2clogger, 0, sizeof(g_i2clogger));
    g_initialized = false;
    pthread_mutex_unlock(&g_init_mtx);

    return 0;
}

/* ========================================================================= */
/* INI FILE PARSING - HELPER FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Trim leading and trailing whitespace from string.
 *
 * @details
 * Modifies string in-place by moving pointer past leading whitespace
 * and null-terminating after last non-whitespace character.
 *
 * @param[in,out] s String to trim (modified in-place)
 *
 * @return Pointer to trimmed string (may differ from input pointer)
 *
 * @pre s != NULL
 *
 * @post Leading and trailing whitespace removed
 */
static char* trim(char* s)
{
    char* end;

    /* Skip leading whitespace */
    while (*s && isspace((unsigned char)*s)) {
        s++;
    }

    if (*s == '\0') {
        return s;
    }

    /* Find end of string */
    end = s + strlen(s) - 1;

    /* Trim trailing whitespace */
    while (end > s && isspace((unsigned char)*end)) {
        end--;
    }

    end[1] = '\0';
    return s;
}

/**
 * @brief Remove inline C++ style comments from string.
 *
 * @details
 * Searches for "//" in string and terminates string at that position,
 * effectively removing the comment and everything after it.
 *
 * @param[in,out] s String to process (modified in-place)
 *
 * @pre s != NULL
 *
 * @post String terminated at first "//" occurrence (if found)
 */
static void strip_cpp_comment(char* s)
{
    char* p = strstr(s, "//");
    if (p) {
        *p = '\0';
    }
}

/* ========================================================================= */
/* INI FILE PARSING - DEVICE ADDRESS EXTRACTION */
/* ========================================================================= */

/**
 * @brief Read deserializer device address from INI file.
 *
 * @details
 * Parses deser.ini file to extract the device address from a line matching:
 * `variable devAddr = 0xXX`
 *
 * **Supported Formats:**
 * - `variable devAddr = 0x6C`
 * - `variable devAddr 0x6c` (without '=')
 * - Inline comments: `variable devAddr = 0x6C // comment`
 *
 * **Global Variables Updated:**
 * - g_devAddrStr: Canonical hex string (e.g., "0x6c")
 * - g_devAddrVal: Numeric value (e.g., 0x6c)
 * - g_devAddrFound: true if found, false otherwise
 *
 * @param[in] filepath Path to deser.ini file
 *
 * @return 0 on success, 1 if devAddr not found, 2 on file open error
 *
 * @pre filepath != NULL
 *
 * @post Global variables updated if devAddr found
 *
 * @note Supports both uppercase and lowercase hex notation
 */
int read_deser_ini_devaddr(const char* filepath)
{
    FILE* file = fopen(filepath, "r");
    if (!file) {
        perror("Failed to open deser.ini");
        return 2;
    }

    char line[512];

    while (fgets(line, sizeof(line), file)) {
        /* Strip newline(s) */
        size_t len = strlen(line);
        while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
            line[--len] = '\0';
        }

        /* Remove // comments and trim */
        strip_cpp_comment(line);
        char* l = trim(line);

        if (*l == '\0') {
            continue; /* Skip empty line */
        }

        // Tokenize
        char buf[512];
        strncpy(buf, l, sizeof(buf) - 1);
        buf[sizeof(buf) - 1] = '\0';

        char* tok = strtok(buf, " \t");
        if (!tok) {
            continue;
        }

        /* Expect "variable" */
        if (strcmp(tok, "variable") != 0) {
            continue;
        }

        /* Expect "devAddr" */
        tok = strtok(NULL, " \t");
        if (!tok || strcmp(tok, "devAddr") != 0) {
            continue;
        }

        // Next token may be "="
        tok = strtok(NULL, " \t");
        if (!tok) {
            continue;
        }

        if (strcmp(tok, "=") == 0) {
            tok = strtok(NULL, " \t");
            if (!tok) {
                continue;
            }
        }

        // tok should be the address token (e.g., 0x6C or 0x6c)
        // Parse numeric value; base 0 supports 0x/0X and decimal if needed
        char *endptr = NULL;
        unsigned long val = strtoul(tok, &endptr, 0);
        if (endptr == tok) {
            // Not a valid number; keep scanning other lines
            continue;
        }

        // Store canonical hex string and numeric value
        snprintf(g_devAddrStr, sizeof(g_devAddrStr), "0x%x", (unsigned int)val);
        g_devAddrVal = (uint32_t)val;
        g_devAddrFound = true;

        fclose(file);
        return 0; // success
    }

    fclose(file);
    g_devAddrFound = false;
    g_devAddrVal = 0;
    g_devAddrStr[0] = '\0';
    return 1; // not found
}


