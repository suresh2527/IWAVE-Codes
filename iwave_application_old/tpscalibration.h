/*
 * tpscalibration.h
 *
 *  Created on: Nov 28, 2025
 *      Author: srinivasa.santosh
 */

#ifndef TPSCALIBRATION_H_
#define TPSCALIBRATION_H_

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <pthread.h>
#include <math.h>
#include <linux/i2c-dev.h>
#include "power_src_ipc.h"
#include "adc.h"

/* ============================ ADS7138 ADC Register Definitions ============================ */

/** @defgroup ADS7138_Opcodes ADS7138 I2C Opcodes
 * @{
 */
#define ADS7138_OPCODE_READ 0x10 /**< Read operation opcode */
#define ADS7138_OPCODE_WRITE 0x08 /**< Write operation opcode */
/** @} */

/** @defgroup ADS7138_Registers ADS7138 Register Addresses
 * @{
 */
#define ADS7138_REG_SYSTEM_STATUS 0x00 /**< System status register */
#define ADS7138_REG_GENERAL_CFG 0x01 /**< General configuration register */
#define ADS7138_REG_DATA_CFG 0x02 /**< Data configuration register */
#define ADS7138_REG_OSR_CFG 0x03 /**< Oversampling ratio configuration */
#define ADS7138_REG_OPMODE_CFG 0x04 /**< Operating mode configuration */
#define ADS7138_REG_PIN_CFG 0x05 /**< Pin configuration register */
#define ADS7138_REG_SEQUENCE_CFG 0x10 /**< Sequence configuration register */
#define ADS7138_REG_CHANNEL_SEL 0x11 /**< Channel selection register */
/** @} */

/** @defgroup ADS7138_Config ADS7138 Configuration Bits
 * @{
 */
#define ADS7138_GENERAL_CFG_RST 0x01 /**< Software reset bit */
#define ADS7138_DATA_CFG_CH_ID 0x10 /**< Include channel ID in data */
/** @} */

/** @defgroup ADS7138_Limits ADS7138 Voltage Reference Limits
 * @{
 */
#define ADS7138_VREF_MV_MIN 2350 /**< Minimum voltage reference (mV) */
#define ADS7138_VREF_MV_MAX 5500 /**< Maximum voltage reference (mV) */
/** @} */

/* ============================ TPS55288 Buck-Boost Converter Definitions ============================ */

/** @defgroup TPS55288_Registers TPS55288 Register Addresses
 * @{
 */
#define TPS55288_REG_VREF_LOW 0x00 /**< Voltage reference low byte (bits 0-7) */
#define TPS55288_REG_VREF_HIGH 0x01 /**< Voltage reference high byte (bits 8-9) */
#define TPS55288_REG_MODE 0x06 /**< Mode control register */
#define TPS03_REG_MODE 0x03 /**< Mode control register */
/** @} */

/** @defgroup TPS55288_Masks TPS55288 Register Bit Masks
 * @{
 */
#define VREF_HIGH_MSB_MASK 0x03 /**< Mask for upper 2 bits of 10-bit VREF */
#define TPS55288_MODE_OE_MASK 0x80 /**< Output Enable bit mask */
#define TPS03_MODE_OE_MASK 0x03
#define TPS55288_MODE_DISCHG_MASK 0x10 /**< Output Enable bit mask */

/** @} */

/** @defgroup TPS55288_Constants TPS55288 Calculation Constants
 * @{
 */
#define INTFB_CONST 0.0564 /**< Internal feedback constant for voltage calculation */
/** @} */

/* ============================ Data Structures ============================ */

/**
 * @struct ads7138_data_t
 * @brief ADS7138 ADC device data structure
 * 
 * Contains the file descriptor and calibration data for the ADS7138 ADC.
 */
typedef struct {
	int fd; /**< I2C file descriptor for the ADS7138 device */
	unsigned int lsb_uv; /**< LSB value in microvolts (calculated from VREF) */
} ads7138_data_t;

/**
 * @struct ctrl_t
 * @brief Main controller structure for voltage regulation system
 * 
 * This structure contains all state information for the closed-loop
 * voltage control system, including device handles, thread management,
 * setpoints, measurements, and acknowledgment tracking.
 */
//typedef struct {
//	/* Device handles */
//	ads7138_data_t ads; /**< ADS7138 ADC device data */
//	int tps_fd; /**< TPS55288 I2C file descriptor */
//
//	/* Device configuration */
//	const char* bus; /**< I2C bus device path (e.g., "/dev/i2c-32") */
//	uint8_t ads_addr; /**< ADS7138 I2C address (7-bit) */
//	uint8_t tps_addr; /**< TPS55288 I2C address (7-bit) */
//	unsigned int ads_vref_mv; /**< ADC voltage reference in millivolts */
//	unsigned int ads_channel; /**< ADC channel to monitor (0-7) */
//
//	/* Thread management */
//	pthread_t thread; /**< Control thread handle */
//	pthread_t menu_thr; /**< Menu/IPC thread handle */
//	pthread_mutex_t lock; /**< Mutex for thread synchronization */
//	int run; /**< Run flag: 1=running, 0=stop */
//
//	/* Voltage setpoints and measurements */
//	int target_mV; /**< User target voltage in mV (0=disable, -1=unset) */
//	int old_target_mV; /**< Last applied user target in mV */
//	double offset_v; /**< Offset voltage added to target (in volts) */
//	int last_ads_mV; /**< Last measured voltage from ADS in mV */
//	int drift_to_target_mV; /**< Voltage error: ADS - Target (mV) */
//	int ads_enabled; /**< ADC measurement enabled flag (1=enabled) */
//
//	/* TPS output state */
//	double last_applied_v; /**< Last applied voltage to TPS (target + offset) in volts */
//	int oe_enabled; /**< Output Enable state (1=enabled, 0=disabled) */
//
//	int calibration_done; /* Flag: calibration completed for current target */
//    int calibration_target_mV; /* Target voltage that was calibrated */
//
//	/* IPC acknowledgment tracking */
//	int ack_pending; /**< Acknowledgment pending flag (1=pending) */
//	uint32_t ack_req_id; /**< Request ID for acknowledgment */
//	uint16_t ack_target_mV; /**< Requested target voltage in mV for ack */
//	/* CAN wakeup tracking */
//	uint8_t last_can_wakeup; /**< Last CAN wakeup state (0/1/2) */ // ← NEW
//	time_t can_wakeup_start_time; /**< Time when CAN wakeup started */ // ← NEW
//	int can_wakeup_calibrating; /**< Flag: 1=calibrating for 20s */ // ← NEW
//
//	/* ═══════════════════════════════════════════════════════════════
//	* CONTINUOUS CALIBRATION STATE (NEW - unified approach)
//	* ═══════════════════════════════════════════════════════════════ */
//	int continuous_cal_active; /**< Flag: 1=continuous calibration active, 0=inactive */
//	time_t continuous_cal_start_time; /**< Start time of continuous calibration (seconds) */
//	int continuous_cal_target_mV; /**< Target voltage for continuous calibration (mV) */
//	struct timespec last_cal_timespec; /**< High-resolution timestamp of last calibration cycle */
//} ctrl_t;

typedef struct {
    /* Device handles */
    ads7138_data_t ads; /**< ADS7138 ADC device data */
    int tps_fd; /**< TPS55288 I2C file descriptor */

    /* Device configuration */
    const char* bus; /**< I2C bus device path (e.g., "/dev/i2c-32") */
    uint8_t ads_addr; /**< ADS7138 I2C address (7-bit) */
    uint8_t tps_addr; /**< TPS55288 I2C address (7-bit) */
    unsigned int ads_vref_mv; /**< ADC voltage reference in millivolts */
    unsigned int ads_channel; /**< ADC channel to monitor (0-7) */

    /* Thread management */
    pthread_t thread; /**< Control thread handle */
    pthread_t menu_thr; /**< Menu/IPC thread handle */
    pthread_mutex_t lock; /**< Mutex for thread synchronization */
    int run; /**< Run flag: 1=running, 0=stop */

    /* Voltage setpoints and measurements */
    int target_mV; /**< User target voltage in mV (0=disable, -1=unset) */
    int old_target_mV; /**< Last applied user target in mV */
    double offset_v; /**< Offset voltage added to target (in volts) */
    int last_ads_mV; /**< Last measured voltage from ADS in mV */
    int drift_to_target_mV; /**< Voltage error: ADS - Target (mV) */
    int ads_enabled; /**< ADC measurement enabled flag (1=enabled) */

    /* TPS output state */
    double last_applied_v; /**< Last applied voltage to TPS (target + offset) in volts */
    int oe_enabled; /**< Output Enable state (1=enabled, 0=disabled) */

    /* Legacy calibration state (Phase 2 & 3) */
    int calibration_done; /**< Flag: calibration completed for current target */
    int calibration_target_mV; /**< Target voltage that was calibrated */

    /* IPC acknowledgment tracking */
    int ack_pending; /**< Acknowledgment pending flag (1=pending) */
    uint32_t ack_req_id; /**< Request ID for acknowledgment */
    uint16_t ack_target_mV; /**< Requested target voltage in mV for ack */

    /* CAN wakeup tracking (DEPRECATED - kept for compatibility) */
    uint8_t last_can_wakeup; /**< Last CAN wakeup state (0/1/2) */
    time_t can_wakeup_start_time; /**< Time when CAN wakeup started (DEPRECATED) */
    int can_wakeup_calibrating; /**< Flag: 1=calibrating for 20s (DEPRECATED) */

    /* ═══════════════════════════════════════════════════════════════
     * CONTINUOUS CALIBRATION STATE (NEW - unified approach)
     * ═══════════════════════════════════════════════════════════════ */
    int continuous_cal_active; /**< Flag: 1=continuous calibration active, 0=inactive */
    time_t continuous_cal_start_time; /**< Start time of continuous calibration (seconds) */
    int continuous_cal_target_mV; /**< Target voltage for continuous calibration (mV) */
    struct timespec last_cal_timespec; /**< High-resolution timestamp of last calibration cycle */
} ctrl_t;

/* ============================ Function Prototypes ============================ */

/* ===== I2C Communication Functions ===== */

/**
 * @brief Opens an I2C device and sets the slave address
 * @param dev_path Path to the I2C device (e.g., "/dev/i2c-32")
 * @param addr7 7-bit I2C slave address
 * @return File descriptor on success, -1 on failure
 */
static int i2c_open_device(const char* dev_path, uint8_t addr7);

/**
 * @brief Opens an I2C device and sets the slave address (alternative)
 * @param devpath Path to the I2C device
 * @param addr 7-bit I2C slave address
 * @return File descriptor on success, -1 on failure
 */
static int i2c_open_set_slave(const char* devpath, uint8_t addr);

/**
 * @brief Writes a single byte to an I2C register
 * @param fd I2C file descriptor
 * @param reg Register address
 * @param val Value to write
 * @return 0 on success, -1 on failure
 */
static int i2c_write8(int fd, uint8_t reg, uint8_t val);

/**
 * @brief Reads a single byte from an I2C register
 * @param fd I2C file descriptor
 * @param reg Register address
 * @param val Pointer to store the read value
 * @return 0 on success, negative error code on failure
 */
static int i2c_read8(int fd, uint8_t reg, uint8_t* val);

/* ===== ADS7138 ADC Functions ===== */

/**
 * @brief Reads a single register from the ADS7138 ADC
 * @param data Pointer to ADS7138 device data structure
 * @param reg Register address to read
 * @param val Pointer to store the read value
 * @return 0 on success, -1 on failure
 */
static int ads7138_read_reg(const ads7138_data_t* data, uint8_t reg, uint8_t* val);

/**
 * @brief Writes a single register to the ADS7138 ADC
 * @param data Pointer to ADS7138 device data structure
 * @param reg Register address to write
 * @param value Value to write to the register
 * @return 0 on success, -1 on failure
 */
static int ads7138_write_reg(const ads7138_data_t* data, uint8_t reg, uint8_t value);

/**
 * @brief Reads a 16-bit word from the ADS7138 ADC
 * @param data Pointer to ADS7138 device data structure
 * @param word Pointer to store the 16-bit word (MSB first)
 * @return 0 on success, -1 on failure
 */
static int ads7138_read_word(const ads7138_data_t* data, uint16_t* word);

/**
 * @brief Waits for the ADS7138 to be ready by polling the system status register
 * @param data Pointer to ADS7138 device data structure
 * @return Status register value on success, -ETIMEDOUT on timeout
 */
static int ads7138_wait_ready(const ads7138_data_t* data);

/**
 * @brief Initializes the ADS7138 ADC with specified voltage reference and oversampling
 * @param data Pointer to ADS7138 device data structure
 * @param vref_mv Voltage reference in millivolts (must be 2350-5500 mV)
 * @param osr_cfg Oversampling ratio configuration (-1 to skip OSR configuration)
 * @return 0 on success, negative error code on failure
 * 
 * @details This function performs the following:
 * - Validates voltage reference range
 * - Calculates LSB value in microvolts
 * - Performs software reset
 * - Configures data format, pins, and operating mode
 * - Optionally sets oversampling ratio
 */
static int ads7138_init(ads7138_data_t* data, unsigned vref_mv, int osr_cfg);

/**
 * @brief Reads a single ADC conversion from a specified channel
 * @param data Pointer to ADS7138 device data structure
 * @param channel Channel number to read (0-7)
 * @param raw12 Pointer to store the 12-bit raw ADC value
 * @param ch_out Pointer to store the channel ID from the conversion result
 * @return 0 on success, negative error code on failure
 * 
 * @details Selects the channel, reads the conversion result, and extracts
 * the channel ID and 12-bit value from the 16-bit word.
 */
static int ads7138_read_one(const ads7138_data_t* data, unsigned channel, 
                            uint16_t* raw12, unsigned* ch_out);

/**
 * @brief Converts a 12-bit ADC code from channel 7 to millivolts
 * @param code12 12-bit ADC code (0-4095)
 * @return Voltage in millivolts
 * 
 * @details Channel 7 has a voltage divider with ratio 9.25:1.
 * Formula: V = 9.25 × code × 3.3V / 4096
 */
static int ads7138_code_to_mV_ch7(uint16_t code12);

/* ===== TPS55288 Buck-Boost Converter Functions ===== */

/**
 * @brief Calculates the internal reference voltage from desired output voltage
 * @param vout Desired output voltage in volts
 * @return Internal reference voltage (clamped to 1.2V max)
 * 
 * @details Uses the internal feedback constant to calculate the reference voltage.
 * Formula: Vref = INTFB_CONST × Vout (clamped to 1.2V)
 */
static inline double calc_ref_from_vout(double vout);

/**
 * @brief Converts reference voltage to 10-bit DAC counts
 * @param ref Reference voltage in volts
 * @return DAC counts (0-1023)
 * 
 * @details Formula: counts = (Vref - 0.045V) × 1000 / 1.129
 * Result is clamped to 0-1023 range.
 */
static inline unsigned int ref_to_counts(double ref);

/**
 * @brief Writes the voltage reference DAC counts to TPS55288 registers
 * @param fd I2C file descriptor
 * @param counts 10-bit DAC counts (0-1023)
 * @return 0 on success, -1 on failure
 * 
 * @details The 10-bit value is split across two registers:
 * - VREF_LOW: Lower 8 bits
 * - VREF_HIGH: Upper 2 bits (preserving other bits in the register)
 */
static int tps_write_vref_counts(int fd, unsigned int counts);

/**
 * @brief Sets the TPS55288 output voltage
 * @param fd I2C file descriptor
 * @param vout Desired output voltage in volts (clamped to 1.0-20.0V)
 * @return 0 on success, -1 on failure
 * 
 * @details This function:
 * - Clamps the voltage to valid range (1.0-20.0V)
 * - Calculates the required internal reference voltage
 * - Converts reference voltage to DAC counts
 * - Writes the counts to the TPS55288 registers
 */
static int tps_set_vout(int fd, double vout);

/**
 * @brief Enables or disables the TPS55288 output
 * @param fd I2C file descriptor
 * @param enable 1 to enable output, 0 to disable
 * @return 0 on success, -1 on failure
 * 
 * @details Reads the MODE register, modifies the OE (Output Enable) bit,
 * and writes it back to enable or disable the converter output.
 */
int tps_set_oe(int fd, int enable);
static int tps_set_SR(int fd);

/* ===== Controller Functions ===== */

/**
 * @brief Writes a value to a memory-mapped register using devmem command
 * @param addr Physical memory address
 * @param width Data width in bits (8, 16, or 32)
 * @param val Value to write
 * 
 * @warning This uses system() call which is not recommended for production code.
 * Consider using /dev/mem with mmap() for better performance and safety.
 */
static void devmem_call(uint32_t addr, uint32_t width, uint32_t val);

/**
 * @brief Reads the current voltage from the ADS7138 ADC
 * @param c Pointer to controller structure
 * @param out_mV Pointer to store the measured voltage in millivolts
 * @return 0 on success, -EIO on failure
 * 
 * @details This function:
 * - Reads the raw 12-bit ADC value from the configured channel
 * - Verifies the channel ID matches the expected channel
 * - Converts the raw value to millivolts using the channel 7 calibration
 */
static int ads_read_mV(ctrl_t* c, int* out_mV);

/**
 * @brief Applies the TPS output voltage based on target and offset
 * @param c Pointer to controller structure
 * 
 * @details This function implements the core voltage control logic:
 * - If target ≤ 0: Disables TPS output
 * - Otherwise: Calculates output voltage = target + offset,
 * clamps to valid range (1.0-20.0V), programs the TPS55288,
 * enables the output, and sends acknowledgment if pending.
 * 
 * The offset is used to compensate for voltage drop or calibration errors.
 */
static void apply_tps(ctrl_t* c);

/**
 * @brief Prints the current controller status (must be called with lock held)
 * @param c Pointer to controller structure
 * 
 * @details Displays:
 * - Power path states (TPS_PATH, TPS_SEL_PATH, IGN_ON)
 * - Output enable status
 * - ADS measurement status
 * - Target voltage, offset, and applied voltage
 * - Measured voltage and drift from target
 */
static void print_status_locked(const ctrl_t* c);

/**
 * @brief Main control thread that monitors and adjusts voltage
 * @param arg Pointer to controller structure (ctrl_t*)
 * @return NULL
 * 
 * @details This thread implements a closed-loop voltage control system:
 * 
 * **Power Path Management:**
 * - Detects TPS_PATH state changes
 * - Enables/disables regulator and ignition GPIOs
 * - Sets default voltage (13.5V) when path is enabled
 * 
 * **Voltage Monitoring:**
 * - Reads actual voltage from ADS7138 ADC
 * - Calculates drift from target voltage
 * 
 * **Voltage Correction (when IGN_ON and target > 0):**
 * - Measures voltage and compares to target
 * - If error > tolerance (50mV), applies correction
 * - Iteratively adjusts until within tolerance (max 5 iterations)
 * - Ensures applied voltage never goes below target
 * - Formula: new_vout = target + offset + (target - measured)
 * 
 * **Loop Rate:** 200ms (5 Hz)
 */
static void* control_thread(void* arg);

/**
 * @brief Parses a string to a double value
 * @param s Input string
 * @param out_v Pointer to store the parsed double value
 * @return 0 on success, -1 on failure
 * 
 * @details Helper function for parsing command-line or IPC string values.
 */
static int parse_double(const char* s, double* out_v);

/**
 * @brief Menu thread that waits for new voltage targets via IPC
 * @param arg Pointer to controller structure (ctrl_t*)
 * @return NULL
 * 
 * @details This thread:
 * - Waits for new power source configuration via IPC
 * - Updates the target voltage in the controller
 * - Sets the TPS_PATH flag based on the power source
 * - Marks acknowledgment as pending (sent by apply_tps)
 * 
 * The actual voltage application and acknowledgment are handled
 * by the control thread to ensure proper synchronization.
 */
static void* menu_thread(void* arg);

/* ===== Public API Functions ===== */

/**
 * @brief Main entry point for the ADS/TPS voltage controller
 * @return 0 on success, 1 on failure
 * 
 * @details This function:
 * - Initializes IPC for receiving voltage targets
 * - Opens and initializes the ADS7138 ADC
 * - Opens and initializes the TPS55288 buck-boost converter
 * - Starts the control thread (voltage monitoring and correction)
 * - Starts the menu thread (IPC command reception)
 * - Waits for threads to complete
 * - Cleans up resources
 * 
 * The controller implements a closed-loop voltage regulation system:
 * - Target voltage is received via IPC
 * - Actual voltage is measured by ADS7138 ADC
 * - TPS55288 output is adjusted to match target
 * - Offset compensation is applied for calibration
 */
int ads_tps_controller_run(void);

/**
 * @brief Wrapper function to read and display ADS voltage
 * 
 * @details This is a test/debug function that reads the voltage from the ADS7138
 * and prints it to the console. Used for testing and verification purposes.
 */
int ads_wrapper(void);

/**
 * @brief Wrapper function to read and display ADS voltage
 * 
 * @details This is a test/debug function that reads the voltage from the ADS7138
 * and prints it to the console. Used for testing and verification purposes.
 */
void ads_tps_controller_stop(void);
void tps_path_wrapper(void);
void calibration_stop_continuous(ctrl_t* c);

/*new function for vsense response*/
int vsense_test_feedback_line(void);

#endif /* TPSCALIBRATION_H_ */