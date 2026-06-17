/**
 * @file adc.h
 * @brief ADC monitoring and logging interface for INA238 current/voltage sensors
 * @author srinivasa.santosh, anand.bhavikatti
 * @date July 03, 2024
 *
 * This module provides:
 * - Real-time current/voltage monitoring with configurable thresholds
 * - High-speed data logging (CSV format) with automatic file rotation
 * - Sleep current measurement with offset calibration
 * - Thread-safe state management for concurrent access
 */

#ifndef ADC_MONITOR_H
#define ADC_MONITOR_H

// #ifdef __cplusplus
// extern "C" {
// #endif

/******************************************************************************
 * INCLUDES
 *****************************************************************************/
#if 0
#include <stdio.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>
#include <stdint.h>
#include <string.h>
#include "Eth_testerapp.h"
#include "i2c.h"
#include "uart.h"
#endif

#if 1
 #include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <time.h>
#endif

/******************************************************************************
 * CONSTANTS AND MACROS
 *****************************************************************************/
/** @defgroup ADC_Constants ADC Configuration Constants
 * @{
 */
#define ADC_CONFIG_MAX 7 /**< Maximum ADC configurations */
#define ADC_CONVERSION_FACTOR 5 /**< ADC conversion multiplier */
#define HWMON_INA238_DEVICE_MAX 5 /**< Max INA238 devices */
#define LOG_PATH_MAX 256 /**< Maximum log path length */
#define LOG_ROLL_BYTES (500ULL * 1024ULL * 1024ULL) /**< 500 MB log rotation threshold */
#define FLUSH_EVERY_LINES 200 /**< Flush buffer every N lines (~2s at 10ms) */
#define SAMPLE_PERIOD_MS 20 /**< ADC sampling period in milliseconds */
#define FILE_BUFFER_BYTES (1 << 20) /**< 1 MB file buffer */
#define FDATASYNC_INTERVAL_MS 1000 /**< fsync interval (1 second) */
/** @} */

/******************************************************************************
 * TYPE DEFINITIONS
 *****************************************************************************/

/**
 * @brief ADC measurement units
 */
typedef enum {
    ADC_VOLTAGE = 1, /**< Voltage measurement (mV) */
    ADC_CURRENT, /**< Current measurement (mA) */
    ADC_UNIT_MAX /**< Sentinel value */
} ADC_units_e;

/**
 * @brief INA238 device addresses
 */
typedef enum {
    IGN_INA_0x40 = 0, /**< IGN current sensor at 0x40 */
    SLEEP_INA_0x41 = 1 /**< Sleep current sensor at 0x41 */
} INA_VALUES_e;

/**
 * @brief System current measurement lines
 */
typedef enum {
    ADC_RUN_CURRENT = 1, /**< Run/IGN current line */
    ADC_SLEEP_CURRENT, /**< Sleep current line */
    ADC_SYS_CUR_MAX /**< Sentinel value */
} ADC_system_current_lines_e;

/**
 * @brief Monitor state machine states
 */
typedef enum {
    STATE_IDLE = 0, /**< Idle, waiting for activation */
    STATE_RAMP_UP, /**< Ramping up, ignoring transients */
    STATE_ACTIVE, /**< Active monitoring */
    STATE_RAMP_DOWN /**< Ramping down, ignoring transients */
} monitor_state_t;

/**
 * @brief Token subtypes for SD card commands
 */
typedef enum {
    SDCARD_TOKEN_1C_PASSING_THRESHOLD_RAMPDELAY = 0x1, /**< Configure threshold & ramp delay */
    SDCARD_TOKEN_1C_ADClOGGER = 0x2 /**< Start ADC logger */
} SDCard_Token_1C_SubTypes;

/**
 * @brief ADC measurement request structure
 */
typedef struct {
    uint8_t u8_SocId; /**< SoC identifier */
    uint8_t u8_Measureparam; /**< Parameter to measure (voltage/current) */
    uint8_t u8_Line; /**< ADC line number */
} ADC_Measurement_St;

/**
 * @brief ADC parameter configuration
 */
typedef struct {
    uint8_t u8_slave_add; /**< I2C slave address */
    uint8_t u8_reg_add; /**< Register address */
    uint8_t u8_unit; /**< Measurement unit */
    uint8_t u8_current_type; /**< Current type (run/sleep) */
} ADC_Para_St;

/**
 * @brief INA238 device list
 */
typedef struct {
    int32_t i32_deviceindex[HWMON_INA238_DEVICE_MAX]; /**< Device indices */
} ADC_ina238list;

/**
 * @brief Fast timestamp cache (avoids repeated strftime calls)
 */
typedef struct {
    time_t cached_sec; /**< Cached second value */
    char sec_prefix[20]; /**< Cached "YYYYMMDD_HHMMSS_" prefix */
} TSCache;

/**
 * @brief High-speed ADC data logger
 */
typedef struct {
    pthread_t thread; /**< Logger thread handle */
    volatile int running; /**< Thread running flag */
    
    /* File handling */
    FILE* fp; /**< Active log file stream */
    char dir[256]; /**< Log directory path */
    unsigned file_index; /**< File rotation index */
    uint64_t bytes_written; /**< Bytes written to current file */
    
    /* Sync policy */
    uint32_t flush_every_lines; /**< Flush buffer every N lines */
    uint32_t lines_since_flush; /**< Line counter for periodic flush */
    uint64_t last_fsync_ms; /**< Last fdatasync timestamp (ms) */
    
    /* Configuration */
    uint8_t adc_line; /**< ADC line to read (0=IGN, 1=SLEEP) */
    uint32_t period_ms; /**< Sampling period in milliseconds */
    
    /* Timestamp cache */
    TSCache ts_cache; /**< Timestamp formatting cache */
} ADCLogger;

/**
 * @brief Current monitor with statistics and logging
 */
typedef struct {
    /* Statistics */
    float current_min; /**< Minimum current observed (A) */
    float current_max; /**< Maximum current observed (A) */
    uint64_t current_count; /**< Number of valid samples */
    float current_avg; /**< Running average current (A) */
    
    /* Reset counters */
    uint32_t ramp_up_reset_count; /**< Resets during ramp-up */
    uint32_t active_reset_count; /**< Resets during active state */
    uint32_t ramp_down_reset_count; /**< Resets during ramp-down */
    
    /* Threshold and ramp configuration */
    float threshold; /**< Current threshold (A) */
    int ramp_delay_ms; /**< Ramp-up delay (ms) */
    int ramp_down_delay_ms; /**< Ramp-down delay (ms) */
    bool ramp_up_active; /**< Ramp-up in progress */
    bool ramp_down_active; /**< Ramp-down in progress */
    
    /* Thread control */
    monitor_state_t state; /**< Current state */
    pthread_t thread_id; /**< Monitor thread handle */
    volatile bool running; /**< Thread running flag */
    volatile bool started; /**< Thread created flag */
    
    /* Configuration */
    uint8_t line; /**< INA line to read (0=IGN, 1=SLEEP) */
    
    /* Logging */
    int log_enabled; /**< Logging enabled flag */
    FILE* log_fp; /**< Log file stream */
    char log_dir[LOG_PATH_MAX]; /**< Log directory */
    char log_path[LOG_PATH_MAX]; /**< Current log file path */
    uint64_t log_bytes; /**< Bytes written to current log */
    
    /* Synchronization */
    pthread_mutex_t lock; /**< Protects all fields */
    
    /* Timestamp cache */
    TSCache ts_cache; /**< Timestamp formatting cache */
} CurrentMonitor;


/** Measurement result status codes */
#define ADC_RESULT_SUCCESS 0 /**< Measurement successful */
#define ADC_RESULT_INVALID_SOC -1 /**< Invalid SOC type */
#define ADC_RESULT_INVALID_PARAM -2 /**< Invalid measurement parameter */
#define ADC_RESULT_INVALID_LINE -3 /**< Invalid line number */
#define ADC_RESULT_IGN_OFF -4 /**< Ignition off (voltage unavailable) */
#define ADC_RESULT_WAKE_OFF -5 /**< Wake-up off (current unavailable) */
#define ADC_RESULT_UART_FAIL -6 /**< UART communication failed */
#define ADC_RESULT_SLEEP_INIT_FAIL -7 /**< Sleep state init failed */

/* ========================================================================= */
/* TYPE DEFINITIONS */
/* ========================================================================= */

/**
 * @brief ADC measurement result structure.
 *
 * @details
 * Contains the measured value and status code from adc_measure_common().
 */
typedef struct {
    int32_t value; /**< Measured value (mV for voltage, mA for current, µA for sleep) */
    int32_t status; /**< Status code (0=success, <0=error, see ADC_RESULT_*) */
} adc_result_t;

/******************************************************************************
 * GLOBAL VARIABLES (EXTERN)
 *****************************************************************************/
extern uint8_t canwakeup; /**< CAN wakeup flag */

/******************************************************************************
 * FUNCTION PROTOTYPES - System Initialization
 *****************************************************************************/

/**
 * @brief Initialize ADC system (must be called once before any operations)
 * @return 0 on success, negative error code on failure
 * @retval 0 Success
 * @retval -1 OF-node validation failed
 * @retval -2 No INA238 device found
 * @retval -3 Failed to open sysfs attributes
 */
int adc_system_init(void);

/**
 * @brief Deinitialize ADC system (call at shutdown)
 */
void adc_system_deinit(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - ADC Measurement
 *****************************************************************************/

/**
 * @brief Measure voltage on specified ADC line
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @return Voltage in millivolts (mV), -1 on error
 */
int32_t ADC_Measure_Voltage(uint8_t line);

/**
 * @brief Measure current on specified ADC line
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @return Current in milliamperes (mA), -1 on error
 */
int32_t ADC_Measure_Current(uint8_t line);

/**
 * @brief Process ADC measurement token from SD card
 * @param u8_TokenBuffer Token buffer containing command
 * @param u16_BufferIndex Pointer to current buffer index (updated)
 */
void ADC_MeasureParameter(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex);

/******************************************************************************
 * FUNCTION PROTOTYPES - Sleep Current Measurement
 *****************************************************************************/

/**
 * @brief Measure sleep current with offset compensation
 * @return Sleep current in microamperes (µA)
 */
float sleep_current_measure(void);

/**
 * @brief Measure shunt voltage for sleep current calculation
 * @return Sleep current in microamperes (µA)
 */
float measure_shunt_vltg(void);

/**
 * @brief Measure and store sleep current offset
 * @return 1 if measurement performed, 0 if skipped or error
 */
int Measure_sleep_offset(void);

/**
 * @brief Read stored sleep current offset from file
 * @return Offset value in microamperes (µA), -1 on error
 */
float read_offset(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - Current Monitor
 *****************************************************************************/

/**
 * @brief Initialize current monitor structure
 * @param m Pointer to CurrentMonitor structure
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @param threshold Current threshold in amperes (A)
 * @param ramp_delay_ms Ramp-up delay in milliseconds
 */
void monitor_init(CurrentMonitor* m, uint8_t line, float threshold, int ramp_delay_ms);

/**
 * @brief Start current monitor thread
 * @param m Pointer to CurrentMonitor structure
 * @return 0 on success, -EBUSY if already started, negative error code on failure
 */
int monitor_start(CurrentMonitor* m);

/**
 * @brief Stop current monitor thread
 * @param m Pointer to CurrentMonitor structure
 * @return 0 on success
 */
int monitor_stop(CurrentMonitor* m);

/**
 * @brief Initialize and configure monitor system from token
 * @param u8_TokenBuffer Token buffer containing configuration
 * @param u16_BufferIndex Pointer to current buffer index (updated)
 */
void monitor_system_init(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex);

/**
 * @brief Start global monitor system
 * @return 0 on success, negative error code on failure
 */
int monitor_system_start(void);

/**
 * @brief Stop global monitor system
 * @return 0 on success
 */
int monitor_system_stop(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - Monitor Statistics
 *****************************************************************************/

/**
 * @brief Get minimum current observed
 * @return Minimum current in amperes (A), 0.0 if no samples
 */
float monitor_get_cur_min(void);

/**
 * @brief Get maximum current observed
 * @return Maximum current in amperes (A), 0.0 if no samples
 */
float monitor_get_cur_max(void);

/**
 * @brief Get average current
 * @return Average current in amperes (A), 0.0 if no samples
 */
float monitor_get_cur_avg(void);

/**
 * @brief Get ramp-up reset count
 * @return Number of threshold violations during ramp-up
 */
uint32_t monitor_get_cur_ramp_up_reset(void);

/**
 * @brief Get ramp-down reset count
 * @return Number of threshold violations during ramp-down
 */
uint32_t monitor_get_cur_ramp_down_reset(void);

/**
 * @brief Get active state reset count
 * @return Number of threshold violations during active monitoring
 */
uint32_t monitor_get_cur_active_reset(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - Logging
 *****************************************************************************/

/**
 * @brief Open log file for current monitor
 * @param m Pointer to CurrentMonitor structure
 * @param dir Log directory path
 * @return 0 on success, negative error code on failure
 */
int monitor_log_open(CurrentMonitor* m, const char* dir);

/**
 * @brief Close log file for current monitor
 * @param m Pointer to CurrentMonitor structure
 */
void monitor_log_close(CurrentMonitor* m);

/**
 * @brief Close global monitor log (wrapper)
 */
void monitor_log_close_w(void);

/**
 * @brief Rotate log file (create new file when size limit reached)
 * @param m Pointer to CurrentMonitor structure
 * @return 0 on success, negative error code on failure
 * @note Caller must hold m->lock
 */
int monitor_log_rotate(CurrentMonitor* m);

/**
 * @brief Write data sample to log file
 * @param m Pointer to CurrentMonitor structure
 * @param time_stamp Timestamp string (YYYYMMDD_HHMMSS_mmm)
 * @param voltage_A Voltage in volts (V)
 * @param current_A Current in amperes (A)
 * @param min_cur Minimum current snapshot (A)
 * @param max_cur Maximum current snapshot (A)
 * @param avg_cur Average current snapshot (A)
 * @param rst_cnt Reset count snapshot
 */
void monitor_log_write_drop(CurrentMonitor* m, char* time_stamp, float voltage_A,
                            float current_A, float min_cur, float max_cur,
                            float avg_cur, uint32_t rst_cnt);

/******************************************************************************
 * FUNCTION PROTOTYPES - ADC Logger
 *****************************************************************************/

/**
 * @brief Start high-speed ADC logger
 * @param lg Pointer to ADCLogger structure
 * @param dir Log directory path
 * @param adc_line ADC line to log (0=IGN, 1=SLEEP)
 * @param flush_every_lines Flush buffer every N lines (0 = use default 200)
 * @return 0 on success, -1 on failure
 */
int ADCLogger_Start(ADCLogger* lg, const char* dir, uint8_t adc_line, uint32_t flush_every_lines);

/**
 * @brief Stop ADC logger
 * @param lg Pointer to ADCLogger structure
 */
void ADCLogger_Stop(ADCLogger* lg);

/**
 * @brief Stop global ADC logger (wrapper)
 */
void ADC_Logger_stop_E(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - Utilities
 *****************************************************************************/

/**
 * @brief Ensure directory exists (create if needed)
 * @param path Directory path
 * @return 0 on success, negative error code on failure
 */
int ensure_dir_exists(const char* path);

/**
 * @brief Generate timestamp-based filename
 * @param out Output buffer for filename
 * @param out_sz Output buffer size
 * @note Format: YYYYMMDD_HHMMSS_mmm.csv
 */
void make_timestamp_filename(char* out, size_t out_sz);

/******************************************************************************
 * FUNCTION PROTOTYPES - Global State Control
 *****************************************************************************/

/**
 * @brief Set IGN_ON global flag
 * @param v Value (0 or 1)
 */
void adc_set_ign_on(int v);

/**
 * @brief Set WAKE_UP global flag
 * @param v Value (0 or 1)
 */
void adc_set_wake_up(int v);

/**
 * @brief Get IGN_ON global flag
 * @return Current value (0 or 1)
 */
int adc_get_ign_on(void);

/**
 * @brief Get WAKE_UP global flag
 * @return Current value (0 or 1)
 */
int adc_get_wake_up(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - Sleep State Synchronization
 *****************************************************************************/

/**
 * @brief Initialize sleep state synchronization (thread-safe, idempotent)
 * @return 0 on success, error code on failure
 */
int sleep_state_init(void);

/**
 * @brief Destroy sleep state synchronization (call at shutdown only)
 */
void sleep_state_destroy(void);

/**
 * @brief Get sleep state mutex (auto-initializes)
 * @return Pointer to mutex, NULL on init failure
 */
pthread_mutex_t* sleep_state_get_lock(void);

/**
 * @brief Get sleep state condition variable (auto-initializes)
 * @return Pointer to condition variable, NULL on init failure
 */
pthread_cond_t* sleep_state_get_cond(void);

/**
 * @brief Set sleep measurement active flag (caller must hold lock)
 * @param active Active state (true/false)
 */
void sleep_state_set_active_locked(bool active);

/**
 * @brief Get sleep measurement active flag (caller must hold lock)
 * @return Active state (true/false)
 */
bool sleep_state_is_active_locked(void);

/**
 * @brief Mark sleep measurement as active (internal locking)
 */
void sleep_state_mark_active(void);

/**
 * @brief Mark sleep measurement as inactive and broadcast (internal locking)
 */
void sleep_state_mark_inactive_and_broadcast(void);


/**
 * @brief Common ADC measurement function (unified logic).
 *
 * @details
 * **NEW in v2.5.27:** Single function for all ADC measurements.
 *
 * Handles:
 * - Jupiter/VIP voltage measurements (requires IGN_ON)
 * - Jupiter/VIP run current measurements (requires IGN_ON && WAKE_UP)
 * - Jupiter/VIP sleep current measurements (with synchronization)
 * - Volcano UART-based measurements
 *
 * **Validation:**
 * - SOC type: Must be SOC_MASTER_VIP_JUP or SOC_SLAVE_VOLCANO
 * - Measurement parameter: Must be ADC_VOLTAGE or ADC_CURRENT
 * - Line number: Must be 1-2 for Jupiter/VIP, any for Volcano
 *
 * **Return Values:**
 * - result.status = 0: Success, result.value contains measurement
 * - result.status < 0: Error, result.value = 0 (see ADC_RESULT_* codes)
 *
 * **Thread Safety:**
 * - Sleep current measurement uses mutex/condvar synchronization
 * - Safe to call from multiple threads (sleep state protected)
 *
 * **Units:**
 * - Voltage: millivolts (mV)
 * - Run current: milliamps (mA)
 * - Sleep current: microamps (µA)
 *
 * @param u8_SocId SOC type (SOC_MASTER_VIP_JUP or SOC_SLAVE_VOLCANO)
 * @param u8_Measureparam Measurement parameter (ADC_VOLTAGE or ADC_CURRENT)
 * @param u8_Line Line number (1-based, 1=run current, 2=sleep current)
 *
 * @return adc_result_t structure containing value and status
 *
 * @pre None
 * @post If sleep current measured, sleep state set inactive and waiters notified
 *
 * @note For Volcano measurements, result.value is always 0 (UART response
 * stored in global buffer by uart_tx_rx()).
 */
adc_result_t adc_measure_common(uint8_t u8_SocId,
    uint8_t u8_Measureparam,
    uint8_t u8_Line);

// #ifdef __cplusplus
// }
// #endif

#endif /* ADC_MONITOR_H */