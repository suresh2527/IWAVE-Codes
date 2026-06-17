/**
 * @file vision_app.h
 * @brief Vision application API for video processing and I2C communication.
 * @author Anand Bhavikatti
 * @version 2.5.5
 * @date 2025-01-01
 */

#ifndef VISION_APP_H
#define VISION_APP_H

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include <stddef.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <linux/i2c.h> 
#include <linux/i2c-dev.h>

#include "FileHandlerT.h"
#include "sharedlib.h"
#include "sdcard.h"
#include "sd.h"
#include "VecCmdApi.h"
#include "Eth_testerapp.h"

/* ========================================================================= */
/* CONSTANTS */
/* ========================================================================= */

/** @brief Maximum number of registers in single I2C read operation */
#define IIC_MAX_REG_READ 64

/** @brief Direct register access (no page number) */
#define DIRECT_REG_ACCESS 1

/** @brief Indirect register access (with page number) */
#define INDIRECT_REG_ACCESS 2

/* ========================================================================= */
/* TYPE DEFINITIONS - ENUMERATIONS */
/* ========================================================================= */

/**
 * @brief Vision configuration type.
 */
typedef enum {
    INVALID_CONFIG = 0, /**< Invalid configuration */
    TEST = 1, /**< Test configuration */
    TRIGGER = 2, /**< Trigger configuration */
    RESULTS = 3 /**< Results configuration */
} eVision_typeofconfig;

/**
 * @brief Vision trigger type.
 */
typedef enum {
    eVision_triggerInvalid = 0, /**< Invalid trigger */
    eVision_triggerStart = 1, /**< Start capture */
    eVision_triggerStop = 2 /**< Stop capture */
} eVision_typeoftrigger;

/**
 * @brief Xylon library logging modes.
 */
typedef enum {
    XYLON_VEC_CONF_LOG_INVALID = 0, /**< Invalid mode */
    XYLON_VEC_CONF_LOG_CONTINOUS = 1, /**< Continuous logging */
    XYLON_VEC_CONF_LOG_SPECIFIC_NO_OF_FRAMES = 2, /**< Log specific frame count */
    XYLON_VEC_CONF_LOG_SPECIFIC_DURATION = 3, /**< Log for specific duration */
    XYLON_VEC_CONF_LOG_SPECIFIC_PERIODICITY = 4 /**< Log at specific intervals */
} eVision_log_modes;

/**
 * @brief Xylon library log file types.
 */
typedef enum {
    XYLON_VEC_CONF_LOG_PER_IMAGE = 0x0, /**< Periodic images */
    XYLON_VEC_CONF_LOG_ERROR_IMAGE, /**< Error images */
    XYLON_VEC_CONF_LOG_IMAGE_GOLD, /**< Golden images */
    XYLON_VEC_CONF_LOG_VIDEO, /**< Video files */
    XYLON_VEC_CONF_LOG_VIDEO_ERROR, /**< Video error files */
    XYLON_VEC_CONF_LOG_IIC = 0x5 /**< I2C log files */
} eVision_log_types;

/* ========================================================================= */
/* TYPE DEFINITIONS - STRUCTURES */
/* ========================================================================= */

/**
 * @brief Vision configuration parameters.
 */
typedef struct {
    uint8_t cfgoption; /**< Configuration option ID */
    uint16_t modes; /**< Mode bitmask */
    uint32_t cfgvalue; /**< Configuration value */
} cfgparms;

/**
 * @brief Vision frame parameters union.
 */
typedef union {
    cfgparms params; /**< Configuration parameters */
    struct unused; /**< Unused (reserved for future) */
} Vision_Frame_parms;

/**
 * @brief Vision frame event flags.
 */
typedef struct {
    bool firstframe_ts_evt; /**< First frame timestamp event */
    bool black_img_evt; /**< Black image detected */
    bool incomplete_img_evt; /**< Incomplete image detected */
    bool frozen_img_evt; /**< Frozen image detected */
    bool pixelznerr_img_evt; /**< Pixel zero error detected */
    bool noisy_img_evt; /**< Noisy image detected */
    bool misnglines_img_evt; /**< Missing lines detected */
    bool misngpixels_img_evt; /**< Missing pixels detected */
} Vision_Frame_events;

/**
 * @brief Active channel information.
 */
typedef struct {
    uint16_t channel_0; /**< Channel 0 status */
    uint16_t channel_1; /**< Channel 1 status */
} Vision_chnlInfo;

/**
 * @brief Vision logging parameters (Token 0x13).
 */
typedef struct {
    eVision_log_types logtype; /**< Log file type */
    uint8_t i2c_run_status; /**< I2C logger run status (0=init, 1=start, 2=stop) */
    uint8_t resetstatus; /**< Reset status */
    uint32_t duration; /**< Logging duration in milliseconds */
} Vision_log_parms;

/**
 * @brief Vision configuration parameters (all tokens).
 */
typedef struct {
    uint16_t chnl_no; /**< Channel number */
    uint32_t periodicity; /**< Logging periodicity */
    eVision_typeofconfig typeoftest; /**< Configuration type */
    Vision_Frame_parms typeofevent; /**< Event parameters */
    Vision_Frame_parms resultparams; /**< Result parameters */
    eVision_typeoftrigger triggertype; /**< Trigger type */
    Vision_log_parms logParms; /**< Logging parameters */
} Vision_config_parms;

/**
 * @brief I2C register read request structure.
 */
typedef struct {
    uint8_t u8_sub_type; /**< Access type (DIRECT_REG_ACCESS or INDIRECT_REG_ACCESS) */
    uint8_t u8_bus; /**< I2C bus number (0-based) */
    uint8_t u8_addr; /**< I2C slave address (7-bit) */
    uint16_t u16_page_no; /**< Page number (indirect access only) */
    uint16_t u16_reg; /**< Starting register address */
    uint8_t u8_len; /**< Number of consecutive registers to read (1-64) */
} st_iic_get;

/**
 * @brief I2C logger thread state.
 */
typedef struct {
    pthread_t th; /**< Thread handle */
    pthread_mutex_t mtx; /**< Mutex for state protection */
    pthread_cond_t cv; /**< Condition variable for signaling */
    bool created; /**< Thread created flag */
    bool should_run; /**< Run/pause state */
    bool terminate; /**< Termination request flag */
    unsigned period_ms; /**< Execution period in milliseconds */
    char* script_path; /**< Script path (e.g., "/run/media/mmcblk0p1/i2c_logging.sh") */
    char* script_arg; /**< Script argument (e.g., "0x3") */
} I2CLoggerState;

/* ========================================================================= */
/* FUNCTION PROTOTYPES - TOKEN HANDLERS */
/* ========================================================================= */

/**
 * @brief Update message parameters (Token 0x10) - NOT IMPLEMENTED.
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_FAILED (not implemented)
 */
TokenStatus vision_UpdateMessage(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Set logging parameters (Token 0x11) - NOT IMPLEMENTED.
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_FAILED (not implemented)
 */
TokenStatus vision_setloggingparms(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Initialize vision mode (Token 0x10).
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_mode_init(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Configure vision mode (Token 0x11).
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_mode_cfg(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Configure trigger settings (Token 0x12).
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_trig_cfg(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Configure I2C traffic logging (Token 0x13).
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_i2ctrafic_cfg(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Reset Xylon library (Token 0x14).
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_reset_xylonlib(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/**
 * @brief Read I2C registers (Token 0x1A).
 * @param Buf Token buffer
 * @param u16_SDC_RAMBufIndex Buffer index pointer
 * @return TOKEN_PASSED on success, TOKEN_FAILED on error
 */
TokenStatus vision_iicget(uint8_t* Buf, uint16_t* u16_SDC_RAMBufIndex);

/* ========================================================================= */
/* FUNCTION PROTOTYPES - I2C OPERATIONS */
/* ========================================================================= */

/**
 * @brief Read multiple consecutive I2C registers (optimized burst read).
 * @param u8_bus I2C bus number (0-based)
 * @param addr I2C slave address (7-bit)
 * @param page_no Page number (0 if not used)
 * @param reg_addr Starting register address
 * @param u8_len Number of registers to read (1-64)
 * @param out_buf Output buffer (must be >= u8_len bytes)
 * @return Number of registers successfully read (0 on total failure)
 */
uint8_t iic_get_multi(uint8_t u8_bus, uint8_t addr, uint8_t page_no,
                      uint8_t reg_addr, uint8_t u8_len, uint8_t* out_buf);

/**
 * @brief Read single I2C register (backward compatibility wrapper).
 * @deprecated Use iic_get_multi() instead
 * @param u8_bus I2C bus number
 * @param addr I2C slave address
 * @param page_no Page number (0 if not used)
 * @param reg_addr Register address
 * @return Register value (0xFF on error)
 */
uint8_t iic_get(uint8_t u8_bus, uint8_t addr, uint8_t page_no, uint8_t reg_addr);

/**
 * @brief Close I2C file descriptor and reset global state.
 */
void iic_get_close(void);

/* ========================================================================= */
/* FUNCTION PROTOTYPES - I2C LOGGER */
/* ========================================================================= */

/**
 * @brief Initialize I2C logger with script path and periodicity.
 * @param script_path Path to I2C logging script (NULL = use default)
 * @param script_arg Script argument (NULL = use default "0x3")
 * @param period_ms Execution period in milliseconds (0 = use default 1000ms)
 * @return 0 on success, 1 if already initialized, negative errno on error
 */
int I2CLogger_Init(const char* script_path, const char* script_arg, unsigned period_ms);

/**
 * @brief Start I2C logger thread.
 * @return 0 on success, 1 if already running, negative errno on error
 */
int I2CLogger_Start(void);

/**
 * @brief Check if I2C logger is currently running.
 * @return 1 if running, 0 if not running
 */
int I2CLogger_IsRunning(void);

/**
 * @brief Stop I2C logger thread (pause).
 * @return 0 on success, 1 if not created, 2 if already stopped, negative errno on error
 */
int I2CLogger_Stop(void);

/**
 * @brief Kill I2C logger thread and clean up resources.
 * @return 0 on success, 1 if not initialized
 */
int I2CLogger_Kill(void);

/* ========================================================================= */
/* FUNCTION PROTOTYPES - GOLDEN IMAGE */
/* ========================================================================= */

/**
 * @brief Check golden image presence and validity.
 * @return true if golden images found and valid, false otherwise
 */
bool vision_gi_image_status(void);

/**
 * @brief Perform golden image rerun operations (rename, copy).
 * @param Path Directory path containing golden image files
 * @param itrn Iteration number (1 for channel 1, 2 for channel 2)
 */
void xylon_gi_rerun_oprns(char* Path, uint8_t itrn);

/* ========================================================================= */
/* FUNCTION PROTOTYPES - FILE COUNTING */
/* ========================================================================= */

/**
 * @brief Get file count for specified channel and file type.
 * @param chno Channel number (0-based)
 * @param filetype File type (eVision_log_types)
 * @return Merged value (rollover_counter << 8 | file_count)
 */
uint16_t vision_get_filecount(uint16_t chno, uint8_t filetype);

/**
 * @brief Get I2C log file count - NOT IMPLEMENTED.
 * @return 0 (not implemented)
 */
int32_t vision_get_i2cfile_count(void);

/**
 * @brief Get error image count - NOT IMPLEMENTED.
 * @return 0 (not implemented)
 */
int32_t vision_get_errorimage_count(void);

/**
 * @brief Get periodic video count - NOT IMPLEMENTED.
 * @return 0 (not implemented)
 */
int32_t vision_get_periodicvideo_count(void);

/**
 * @brief Get video error count - NOT IMPLEMENTED.
 * @return 0 (not implemented)
 */
int32_t vision_get_video_errors_count(void);

/* ========================================================================= */
/* FUNCTION PROTOTYPES - UTILITIES */
/* ========================================================================= */

/**
 * @brief Validate token parameters.
 * @param events Event bitmask
 * @param typeoftest Configuration type
 * @param triggertype Trigger type
 * @return true if valid, false otherwise
 */
bool validatetokenparms(uint8_t events, eVision_typeofconfig typeoftest, 
                        eVision_typeoftrigger triggertype);

/**
 * @brief Extract bit fields from frame parameters.
 * @param typeofframe Frame parameters
 * @param events Output event structure
 */
void functionbitextract(Vision_Frame_parms typeofframe, Vision_Frame_events* events);

/**
 * @brief Read deserializer device address from INI file.
 * @param filepath Path to deser.ini file
 * @return 0 on success, 1 if devAddr not found, -1 on file open error
 */
int read_deser_ini_devaddr(const char* filepath);

/* ========================================================================= */
/* EXTERNAL FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Get iteration number for file naming.
 * @param filetype File type (eVision_log_types)
 * @return Iteration number
 */
extern uint32_t get_itr_no(uint8_t filetype);
//extern uint32_t get_itr_no(void);

#endif /* VISION_APP_H */
