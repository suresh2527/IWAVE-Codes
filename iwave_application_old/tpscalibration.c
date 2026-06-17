#include "tpscalibration.h"
#include "gpio.h"

/* ============================ CONSTANTS AND DEFINITIONS ============================ */

/* Device Configuration Constants */
#define I2C_BUS_DEVICE "/dev/i2c-32"
#define ADS7138_I2C_ADDRESS (0x17U)
#define TPS55288_I2C_ADDRESS (0x74U)
#define ADS7138_VREF_MILLIVOLTS (3300U)

/* I2C Communication Constants */
#define I2C_WRITE_BUFFER_SIZE (2U)
#define I2C_READ_BUFFER_SIZE (1U)
#define I2C_REGISTER_WRITE_SIZE (3U)
#define I2C_WORD_SIZE (2U)

/* ADS7138 ADC Constants */
#define ADS7138_MAX_CHANNEL (7U)
#define ADS7138_RESOLUTION_BITS (12U)
#define ADS7138_MAX_CODE (4096U)
#define ADS7138_HALF_CODE (2048U)
#define ADS7138_CHANNEL_ID_MASK (0x0FU)
#define ADS7138_DATA_SHIFT (4U)
#define ADS7138_DATA_MASK (0x0FFFU)
#define ADS7138_WAIT_TIMEOUT_US (5000U)
#define ADS7138_WAIT_STEP_US (100U)
#define ADS7138_WAIT_INITIAL (0U)

/* ADS7138 Channel 7 Calibration Constants */
#define ADS7138_CH7_VREF_VOLTS (3.3)
#define ADS7138_CH7_RESOLUTION (4096.0)
#define MILLIVOLTS_PER_VOLT (1000.0)

/* TPS55288 Voltage Reference Constants */
#define TPS55288_VREF_BITS (10U)
#define TPS55288_VREF_MAX_COUNTS (1023U)
#define TPS55288_VREF_MIN_COUNTS (0U)
#define TPS55288_VREF_COUNTS_MASK (0x3FFU)
#define TPS55288_VREF_LOW_BYTE_MASK (0xFFU)
#define TPS55288_VREF_HIGH_SHIFT (8U)
#define TPS55288_VREF_OFFSET_VOLTS (0.045)
#define TPS55288_VREF_STEP_MILLIVOLTS (1.129)
#define TPS55288_VREF_STEP_MULTIPLIER (1000.0)
#define TPS55288_MAX_INTERNAL_VREF (1.2)

/* TPS55288 Output Voltage Limits */
#define TPS55288_VOUT_MIN_VOLTS (1.0)
#define TPS55288_VOUT_MAX_VOLTS (19.0)

/* Control Loop Constants */
//#define VOLTAGE_TOLERANCE_MV (100) /* ±50 mV tolerance */
//#define SETTLING_TIME_US (100000U) /* 100 ms settling time */
//#define SETTLING_TIME_US (5000U) /* 5 ms settling time */
#define MAX_CORRECTION_ITERATIONS (10) /* Max correction attempts */
//#define CONTROL_LOOP_PERIOD_US (200000U) /* 200 ms main loop period */
#define CONTROL_LOOP_PERIOD_US (5000U) /* 50 ms main loop period */
#define IPC_TIMEOUT_MS (100) /* 100 ms IPC timeout */

/* Default Voltage Settings */
#define DEFAULT_STARTUP_VOLTAGE_V (13.5)
#define DEFAULT_STARTUP_VOLTAGE_MV (13500)
#define VOLTAGE_DISABLED (0)
#define VOLTAGE_UNSET (-1)

/* GPIO Pin Definitions */
#define GPIO_REG_EN_PIN (e_Gpio_Posn_12) /* Regulator enable pin */
#define GPIO_IGN_ON_PIN (e_Gpio_Posn_11) /* Ignition ON pin */
#define GPIO_STATE_LOW (0)
#define GPIO_STATE_HIGH (1)

/* Memory-mapped Register Constants (for devmem) */
#define DEVMEM_ADDR_BASE (0x80020000U)
#define DEVMEM_WIDTH_32BIT (32U)
#define DEVMEM_VALUE_REG_EN (0x1000U)
#define DEVMEM_VALUE_IGN_ON (0x1800U)
#define DEVMEM_VALUE_ALL_OFF (0x0000U)

/* String Buffer Sizes */
#define DEVMEM_CMD_BUFFER_SIZE (128)

/* Boolean State Values */
#define STATE_FALSE (0)
#define STATE_TRUE (1)
#define STATE_DISABLED (0)
#define STATE_ENABLED (1)

/* Initial Offset Value */
#define INITIAL_OFFSET_VOLTS (0.0)

/* Conversion Constants */
#define MICROVOLTS_PER_MILLIVOLT (1000U)
#define MILLIVOLTS_PER_VOLT_INT (1000)

/* Array Indices */
#define ARRAY_INDEX_0 (0)
#define ARRAY_INDEX_1 (1)

/* Test/Debug Constants */
#define ADS_WRAPPER_TEST_ITERATIONS (1)

#define SHIFT_BYTE 8
/* ============================ GLOBAL VARIABLES ============================ */

/* ═══════════════════════════════════════════════════════════════════════
* MODULE 1: CONSTANTS AND CONFIGURATION
* ═══════════════════════════════════════════════════════════════════════ */

/* Voltage limits and defaults */
#define VOLTAGE_DISABLED 0
#define VOLTAGE_UNSET (-1)
#define DEFAULT_STARTUP_VOLTAGE_V 12.0

/* Voltage conversion constants */
#define MILLIVOLTS_PER_VOLT 1000.0
#define MILLIVOLTS_PER_VOLT_INT 1000

/* TPS55288 hardware limits */
#define TPS55288_VOUT_MIN_VOLTS 1.0
#define TPS55288_VOUT_MAX_VOLTS 19.0

/* ═══════════════════════════════════════════════════════════════════════
* ASYMMETRIC VOLTAGE TOLERANCE
* Prevents voltage from dropping below target while allowing slight overshoot
* ═══════════════════════════════════════════════════════════════════════ */
#define VOLTAGE_TOLERANCE_HIGH_MV 200 /* Allow +200mV above target */
#define VOLTAGE_TOLERANCE_LOW_MV 50 /* Allow -50mV below target (minimum droop) */

/* ═══════════════════════════════════════════════════════════════════════
* ASYMMETRIC CALIBRATION CORRECTION
* Aggressive correction when voltage is LOW (prevent droop)
* Gentle correction when voltage is HIGH (prevent oscillation)
* ═══════════════════════════════════════════════════════════════════════ */
#define CALIBRATION_LOW_FRACTION 0.20 /* 20% correction when voltage too low */
#define CALIBRATION_HIGH_FRACTION 0.02 /* 2% correction when voltage too high */
#define CALIBRATION_MIN_STEP_MV 10 /* Minimum 10mV step */
#define CALIBRATION_MAX_STEP_MV 100 /* Maximum 100mV step */

/* ═══════════════════════════════════════════════════════════════════════
* CALIBRATION TIMING
* Faster interval = quicker response to voltage droop
* ═══════════════════════════════════════════════════════════════════════ */
#define CALIBRATION_INTERVAL_MS 10 /* 10ms calibration interval (was 20ms) */

/* Timing constants */
#define INITIAL_SETTLING_MULTIPLIER 5
#define TARGET_CHANGE_SETTLING_MULTIPLIER 5000
#define CONTROL_LOOP_PERIOD_US 2000

/* ADC validation limits */
#define ADC_MIN_VALID_MV 0
#define ADC_MAX_VALID_MV 25000

/* State definitions */
#define STATE_TRUE 1
#define STATE_FALSE 0
#define STATE_ENABLED 1
#define STATE_DISABLED 0

/* GPIO states */
#define GPIO_STATE_HIGH 1
#define GPIO_STATE_LOW 0

/* ADC clamping helper */
#define ADC_OVERSHOOT_TOLERANCE_MV 500

/* Hardware limit safety margin */
#define HARDWARE_LIMIT_MARGIN_MV 500

/* I2C retry parameters */
#define MAX_I2C_RETRIES 10
#define RETRY_BACKOFF_US 1000

/* ADC filtering configuration */
#define ADC_NUM_SAMPLES 50
#define ADC_SAMPLE_INTERVAL_US 500

/* Ramp configuration */
#define RAMP_NUM_STEPS 10

/* IPC timeout */
#define IPC_TIMEOUT_MS 100


ctrl_t c;

// ADS7138_CH7_VOLTAGE_DIVIDER changed to environment variable.
static double ads7138_ch7_voltage_divider = 9.25;

/* Power Path State Variables */
static volatile int TPS_PATH = STATE_FALSE; /* TPS power path enabled flag */
static volatile int TPS_SEL_PATH = STATE_FALSE; /* TPS path selected flag */
static volatile int IGN_ON = STATE_FALSE; /* Ignition ON flag */
// Global flag for controller state
static volatile int g_controller_initialized = 0;
static uint16_t last_target_mV = 0;
static uint8_t counter = 0;
/* ============================ I2C Helper Functions ============================ */

/**
* @brief Opens an I2C device and sets the slave address
* @param dev_path Path to the I2C device (e.g., "/dev/i2c-32")
* @param addr7 7-bit I2C slave address
* @return File descriptor on success, -1 on failure
*/
static int i2c_open_device(const char* dev_path, uint8_t addr7) {
    int fd = open(dev_path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "open(%s) failed: %s\n", dev_path, strerror(errno));
        return -1;
    }
    if (ioctl(fd, I2C_SLAVE, addr7) < 0) {
        fprintf(stderr, "I2C_SLAVE 0x%02X failed: %s\n", addr7, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

/* ============================ ADS7138 ADC Functions ============================ */

/**
* @brief Reads a single register from the ADS7138 ADC
* @param data Pointer to ADS7138 device data structure
* @param reg Register address to read
* @param val Pointer to store the read value
* @return 0 on success, -1 on failure
*/
static int ads7138_read_reg(const ads7138_data_t* data, uint8_t reg, uint8_t* val) {
    uint8_t tx[I2C_WRITE_BUFFER_SIZE] = { ADS7138_OPCODE_READ, reg };
    ssize_t w = write(data->fd, tx, sizeof(tx));
    if (w != (ssize_t)sizeof(tx)) return -1;
    ssize_t r = read(data->fd, val, I2C_READ_BUFFER_SIZE);
    if (r != I2C_READ_BUFFER_SIZE) return -1;
    return 0;
}

/**
* @brief Writes a single register to the ADS7138 ADC
* @param data Pointer to ADS7138 device data structure
* @param reg Register address to write
* @param value Value to write to the register
* @return 0 on success, -1 on failure
*/
static int ads7138_write_reg(const ads7138_data_t* data, uint8_t reg, uint8_t value) {
    uint8_t tx[I2C_REGISTER_WRITE_SIZE] = { ADS7138_OPCODE_WRITE, reg, value };
    ssize_t w = write(data->fd, tx, sizeof(tx));
    if (w != (ssize_t)sizeof(tx)) return -1;
    return 0;
}

/**
* @brief Reads a 16-bit word from the ADS7138 ADC
* @param data Pointer to ADS7138 device data structure
* @param word Pointer to store the 16-bit word (MSB first)
* @return 0 on success, -1 on failure
*/
static int ads7138_read_word(const ads7138_data_t* data, uint16_t* word) {
    uint8_t rx[I2C_WORD_SIZE] = { 0 };
    ssize_t r = read(data->fd, rx, sizeof(rx));
    if (r != (ssize_t)sizeof(rx)) return -1;
    *word = ((uint16_t)rx[ARRAY_INDEX_0] << SHIFT_BYTE) | rx[ARRAY_INDEX_1];
    return 0;
}

/**
* @brief Waits for the ADS7138 to be ready by polling the system status register
* @param data Pointer to ADS7138 device data structure
* @return Status register value on success, -ETIMEDOUT on timeout
*/
static int ads7138_wait_ready(const ads7138_data_t* data) {
    unsigned int waited = ADS7138_WAIT_INITIAL;
    uint8_t status = 0;

    while (waited < ADS7138_WAIT_TIMEOUT_US) {
        if (ads7138_read_reg(data, ADS7138_REG_SYSTEM_STATUS, &status) == 0)
        return status;
        usleep(ADS7138_WAIT_STEP_US);
        waited += ADS7138_WAIT_STEP_US;
    }
    return -ETIMEDOUT;
}

/**
* @brief Initializes the ADS7138 ADC with specified voltage reference and oversampling
* @param data Pointer to ADS7138 device data structure
* @param vref_mv Voltage reference in millivolts (must be between ADS7138_VREF_MV_MIN and ADS7138_VREF_MV_MAX)
* @param osr_cfg Oversampling ratio configuration (-1 to skip OSR configuration)
* @return 0 on success, negative error code on failure
*
* This function:
* 1. Validates the voltage reference
* 2. Calculates LSB value in microvolts
* 3. Resets the device
* 4. Configures data format, pin configuration, and operating mode
* 5. Optionally sets oversampling ratio
*/
static int ads7138_init(ads7138_data_t* data, unsigned vref_mv, int osr_cfg) {
    /* Validate voltage reference range */
    if (vref_mv < ADS7138_VREF_MV_MIN || vref_mv > ADS7138_VREF_MV_MAX)
    return -EINVAL;

    /* Calculate LSB value in microvolts for 12-bit ADC */
    data->lsb_uv = (unsigned)((vref_mv * MICROVOLTS_PER_MILLIVOLT + ADS7138_HALF_CODE) / ADS7138_MAX_CODE);

    /* Wait for device to be ready */
    if (ads7138_wait_ready(data) < 0) return -EIO;

    /* Perform software reset */
    if (ads7138_write_reg(data, ADS7138_REG_GENERAL_CFG, ADS7138_GENERAL_CFG_RST) < 0) return -EIO;

    /* Wait for reset to complete */
    if (ads7138_wait_ready(data) < 0) return -EIO;

    /* Configure data format to include channel ID */
    if (ads7138_write_reg(data, ADS7138_REG_DATA_CFG, ADS7138_DATA_CFG_CH_ID) < 0) return -EIO;

    /* Configure pins (all as analog inputs) */
    if (ads7138_write_reg(data, ADS7138_REG_PIN_CFG, 0x00) < 0) return -EIO;

    /* Set operating mode (manual mode) */
    if (ads7138_write_reg(data, ADS7138_REG_OPMODE_CFG, 0x00) < 0) return -EIO;

    /* Configure sequence (single channel) */
    if (ads7138_write_reg(data, ADS7138_REG_SEQUENCE_CFG, 0x00) < 0) return -EIO;

    /* Configure oversampling ratio if specified */
    if (osr_cfg >= 0) {
        if (ads7138_write_reg(data, ADS7138_REG_OSR_CFG, (uint8_t)osr_cfg) < 0) return -EIO;
    }
    return 0;
}

/**
* @brief Reads a single ADC conversion from a specified channel
* @param data Pointer to ADS7138 device data structure
* @param channel Channel number to read (0-7)
* @param raw12 Pointer to store the 12-bit raw ADC value
* @param ch_out Pointer to store the channel ID from the conversion result
* @return 0 on success, negative error code on failure
*
* This function:
* 1. Selects the specified channel
* 2. Reads the 16-bit conversion result
* 3. Extracts the channel ID (lower 4 bits) and 12-bit value (upper 12 bits)
*/
static int ads7138_read_one(const ads7138_data_t* data, unsigned channel, uint16_t* raw12, unsigned* ch_out) {
    /* Validate channel number */
    if (channel > ADS7138_MAX_CHANNEL) return -EINVAL;

    /* Select the channel for conversion */
    if (ads7138_write_reg(data, ADS7138_REG_CHANNEL_SEL, (uint8_t)channel) < 0) return -EIO;

    /* Read the 16-bit conversion result */
    uint16_t word = 0;
    if (ads7138_read_word(data, &word) < 0) return -EIO;

    /* Extract channel ID (bits 0-3) and 12-bit value (bits 4-15) */
    unsigned ch = word & ADS7138_CHANNEL_ID_MASK;
    uint16_t value12 = (word >> ADS7138_DATA_SHIFT) & ADS7138_DATA_MASK;

    /* Return channel ID and raw value */
    if (ch_out) *ch_out = ch;
    if (raw12) *raw12 = value12;
    return 0;
}

/**
* @brief Converts a 12-bit ADC code from channel 7 to millivolts
* @param code12 12-bit ADC code (0-4095)
* @return Voltage in millivolts
*
* Channel 7 has a voltage divider with ratio 9.25:1
* Formula: V = 9.25 * code * 3.3V / 4096
*/
static int ads7138_code_to_mV_ch7(uint16_t code12) {

    //printf("[tps] new env variable : %.3f\n",ads7138_ch7_voltage_divider);

    double volts = ads7138_ch7_voltage_divider * (double)code12 *
    ADS7138_CH7_VREF_VOLTS / ADS7138_CH7_RESOLUTION;
    return (int)lround(volts * MILLIVOLTS_PER_VOLT);
}


/* ============================ TPS55288 Buck-Boost Converter Functions ============================ */

/**
* @brief Opens an I2C device and sets the slave address (duplicate of i2c_open_device)
* @param devpath Path to the I2C device
* @param addr 7-bit I2C slave address
* @return File descriptor on success, -1 on failure
*/
static int i2c_open_set_slave(const char* devpath, uint8_t addr) {
    int fd = open(devpath, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "open(%s) failed: %s\n", devpath, strerror(errno));
        return -1;
    }
    if (ioctl(fd, I2C_SLAVE, addr) < 0) {
        fprintf(stderr, "I2C_SLAVE 0x%02X failed: %s\n", addr, strerror(errno));
        close(fd);
        return -1;
    }
    return fd;
}

/**
* @brief Writes a single byte to a TPS55288 register
* @param fd I2C file descriptor
* @param reg Register address
* @param val Value to write
* @return 0 on success, -1 on failure
*/
static int i2c_write8(int fd, uint8_t reg, uint8_t val) {
    uint8_t buf[I2C_WRITE_BUFFER_SIZE] = { reg, val };
    ssize_t n = write(fd, buf, I2C_WRITE_BUFFER_SIZE);
    return (n == I2C_WRITE_BUFFER_SIZE) ? 0 : -1;
}

/**
* @brief Reads a single byte from a TPS55288 register
* @param fd I2C file descriptor
* @param reg Register address
* @param val Pointer to store the read value
* @return 0 on success, negative error code on failure
*/
static int i2c_read8(int fd, uint8_t reg, uint8_t* val) {
    if (!val) return -EINVAL;

    /* Write register address */
    ssize_t w = write(fd, &reg, I2C_READ_BUFFER_SIZE);
    if (w != I2C_READ_BUFFER_SIZE) return -errno;

    /* Read register value */
    uint8_t rx = 0;
    ssize_t r = read(fd, &rx, I2C_READ_BUFFER_SIZE);
    if (r != I2C_READ_BUFFER_SIZE) return -errno;

    *val = rx;
    return 0;
}

/**
* @brief Calculates the internal reference voltage from desired output voltage
* @param vout Desired output voltage in volts
* @return Internal reference voltage (clamped to 1.2V max)
*
* Uses the internal feedback constant to calculate the reference voltage
* Formula: Vref = INTFB_CONST * Vout (clamped to 1.2V)
*/
static inline double calc_ref_from_vout(double vout) {
    double ref = INTFB_CONST * vout;
    return (ref > TPS55288_MAX_INTERNAL_VREF) ? TPS55288_MAX_INTERNAL_VREF : ref;
}

/**
* @brief Converts reference voltage to 10-bit DAC counts
* @param ref Reference voltage in volts
* @return DAC counts (0-1023)
*
* Formula: counts = (Vref - 0.045V) * 1000 / 1.129
* Result is clamped to 0-1023 range
*/
static inline unsigned int ref_to_counts(double ref) {
    double steps_f = (ref - TPS55288_VREF_OFFSET_VOLTS) * TPS55288_VREF_STEP_MULTIPLIER /
    TPS55288_VREF_STEP_MILLIVOLTS;
    long steps = (steps_f >= 0.0) ? (long)ceil(steps_f) : (long)floor(steps_f);

    if (steps < TPS55288_VREF_MIN_COUNTS)
    steps = TPS55288_VREF_MIN_COUNTS;
    if (steps > TPS55288_VREF_MAX_COUNTS)
    steps = TPS55288_VREF_MAX_COUNTS;

    return (unsigned int)steps;
}

/**
* @brief Writes the voltage reference DAC counts to TPS55288 registers
* @param fd I2C file descriptor
* @param counts 10-bit DAC counts (0-1023)
* @return 0 on success, -1 on failure
*
* The 10-bit value is split across two registers:
* - VREF_LOW: Lower 8 bits
* - VREF_HIGH: Upper 2 bits (preserving other bits in the register)
*/
static int tps_write_vref_counts(int fd, unsigned int counts) {
    counts &= TPS55288_VREF_COUNTS_MASK; /* Mask to 10 bits */

    /* Lower 8 bits */
    uint8_t low = (uint8_t)(counts & TPS55288_VREF_LOW_BYTE_MASK);

    /* Upper 2 bits */
    uint8_t high_bits = (uint8_t)((counts >> TPS55288_VREF_HIGH_SHIFT) & VREF_HIGH_MSB_MASK);

    /* Write lower 8 bits */
    if (i2c_write8(fd, TPS55288_REG_VREF_LOW, low) != 0) return -1;

    /* Read current high register value */
    uint8_t cur_high = 0;
    if (i2c_read8(fd, TPS55288_REG_VREF_HIGH, &cur_high) != 0) return -1;

    /* Merge upper 2 bits while preserving other bits */
    uint8_t new_high = (cur_high & ~VREF_HIGH_MSB_MASK) | high_bits;

    /* Write updated high register */
    if (i2c_write8(fd, TPS55288_REG_VREF_HIGH, new_high) != 0) return -1;

    return 0;
}

/**
* @brief Sets the TPS55288 output voltage
* @param fd I2C file descriptor
* @param vout Desired output voltage in volts (clamped to 1.0-20.0V)
* @return 0 on success, -1 on failure
*
* This function:
* 1. Clamps the voltage to valid range (1.0-20.0V)
* 2. Calculates the required internal reference voltage
* 3. Converts reference voltage to DAC counts
* 4. Writes the counts to the TPS55288 registers
*/
static int tps_set_vout(int fd, double vout) {
    /* Clamp voltage to valid range */
    if (vout < TPS55288_VOUT_MIN_VOLTS)
    vout = TPS55288_VOUT_MIN_VOLTS;
    if (vout > TPS55288_VOUT_MAX_VOLTS)
    vout = TPS55288_VOUT_MAX_VOLTS;
    //printf("[TPS_SET_VOUT] Final appilied to TPS %.3f\n",vout);
    /* Calculate reference voltage */
    double ref = calc_ref_from_vout(vout);

    /* Convert to DAC counts */
    unsigned int counts = ref_to_counts(ref);

    /* Write to registers */
    return tps_write_vref_counts(fd, counts);
}

/**
* @brief Enables or disables the TPS55288 output
* @param fd I2C file descriptor
* @param enable 1 to enable output, 0 to disable
* @return 0 on success, -1 on failure
*
* This function reads the MODE register, modifies the OE (Output Enable) bit,
* and writes it back to enable or disable the converter output.
*/
int tps_set_oe(int fd, int enable) {
    /* Read current mode register */
    uint8_t mode = 0;
    int rc = (i2c_read8(fd, TPS55288_REG_MODE, &mode) != 0);
    if(rc != 0) 
    {
        printf("[tps] I2C read failed with error code: %d\n", rc);
        return -1;
    }
    /* Set or clear the OE bit */
    if (enable)
    mode |= TPS55288_MODE_OE_MASK;
    else {
        mode &= ~TPS55288_MODE_OE_MASK;
    }
    

    /* Write updated mode register */
    return i2c_write8(fd, TPS55288_REG_MODE, mode);
}

static int tps_set_DISCHG(int fd) {
    /* Read current mode register */
    uint8_t mode = 0;
    int rc = (i2c_read8(fd, TPS55288_REG_MODE, &mode) != 0);
    if(rc != 0) 
    {
        printf("[tps] I2C read failed with error code: %d\n", rc);
        return -1;
    }
    /* Set the DICHG bit */ 
    mode |= TPS55288_MODE_DISCHG_MASK;
    //printf("[tps] TPS DISCHG Register Mode : %u \n",mode);
    /* Write updated mode register */
    return i2c_write8(fd, TPS55288_REG_MODE, mode);
}

static int tps_set_SR(int fd) {
    /* Read current mode register */
    uint8_t mode = 0;
    int rc = (i2c_read8(fd, TPS03_REG_MODE, &mode) != 0);
    if(rc != 0) 
    {
        printf("[tps] I2C read failed with error code: %d\n", rc);
        return -1;
    }
    mode |= TPS03_MODE_OE_MASK;
    //printf("[tps] TPS03 Register Mode : %u \n",mode);
    /* Write updated mode register */
    return i2c_write8(fd, TPS03_REG_MODE, mode);
}

/* ============================ Controller Functions ============================ */

/**
* @brief Writes a value to a memory-mapped register using devmem command
* @param addr Physical memory address
* @param width Data width in bits (8, 16, or 32)
* @param val Value to write
*
* Note: This uses system() call which is not recommended for production code.
* Consider using /dev/mem with mmap() for better performance and safety.
*/
static void devmem_call(uint32_t addr, uint32_t width, uint32_t val) {
    char cmd[DEVMEM_CMD_BUFFER_SIZE];
    snprintf(cmd, sizeof(cmd), "devmem 0x%08X %u 0x%X", addr, width, val);
    (void)system(cmd);
}

/**
* @brief Reads the current voltage from the ADS7138 ADC
* @param c Pointer to controller structure
* @param out_mV Pointer to store the measured voltage in millivolts
* @return 0 on success, -EIO on failure
*
* This function:
* 1. Reads the raw 12-bit ADC value from the configured channel
* 2. Verifies the channel ID matches the expected channel
* 3. Converts the raw value to millivolts using the channel 7 calibration
*/
static int ads_read_mV(ctrl_t* c, int* out_mV) {
    uint16_t raw12 = 0;
    unsigned ch = 0;

    /* Read ADC value from configured channel */
    if (ads7138_read_one(&c->ads, c->ads_channel, &raw12, &ch) < 0)
    return -EIO;

    /* Verify channel ID matches */
    if (ch != c->ads_channel)
    return -EIO;

    /* Convert to millivolts */
    int mv = ads7138_code_to_mV_ch7(raw12);
    *out_mV = mv;
    return 0;
}

static void apply_tps(ctrl_t* c) {
    /* ═══════════════════════════════════════════════════════════════
     * Read all state atomically under mutex protection
     * ═══════════════════════════════════════════════════════════════ */
    pthread_mutex_lock(&c->lock);
    int target_mV = c->target_mV;
    double offset_v = c->offset_v;
    int ack_pending = c->ack_pending;
    uint32_t ack_req_id = c->ack_req_id;
    uint16_t ack_target_mV = c->ack_target_mV;
    pthread_mutex_unlock(&c->lock);

    //printf("[apply_tps] ═══════════════════════════════════════════════\n");
    /*printf("[apply_tps] ENTRY: target_mV=%d, ack_pending=%d, ack_req_id=%u\n",
           target_mV, ack_pending, ack_req_id);*/

    /* ═══════════════════════════════════════════════════════════════
     * If target is 0 or negative, disable output
     * ═══════════════════════════════════════════════════════════════ */
    if (target_mV < VOLTAGE_DISABLED) {
        printf("[apply_tps] Target < 0, disabling output\n");
        (void)tps_set_oe(c->tps_fd, STATE_DISABLED);
        
        pthread_mutex_lock(&c->lock);
        c->oe_enabled = STATE_DISABLED;
        c->last_applied_v = INITIAL_OFFSET_VOLTS;
        pthread_mutex_unlock(&c->lock);

        /* Send acknowledgment immediately for disable (no calibration needed) */
        if (ack_pending) {
            printf("[apply_tps] Sending ACK for disable (req_id=%u, voltage=0)\n", ack_req_id);
            power_src_signal_applied(ack_req_id, VOLTAGE_DISABLED);
            pthread_mutex_lock(&c->lock);
            c->ack_pending = STATE_FALSE;
            pthread_mutex_unlock(&c->lock);
        }
        
        printf("[apply_tps] EXIT (disabled)\n");
        printf("[apply_tps] ═══════════════════════════════════════════════\n");
        return;
    }

    /* ═══════════════════════════════════════════════════════════════
     * Calculate output voltage with offset
     * ═══════════════════════════════════════════════════════════════ */
    double tgt_v = (double)target_mV / MILLIVOLTS_PER_VOLT;
    double vout = tgt_v + offset_v;
    //printf("[apply_tps] vout voltage : %lf and target_mV : %lf and offset_v %lf\n",vout,target_mV,offset_v);
    /* Clamp to valid range */
    if (vout < TPS55288_VOUT_MIN_VOLTS)
        vout = TPS55288_VOUT_MIN_VOLTS;
    if (vout > TPS55288_VOUT_MAX_VOLTS)
        vout = TPS55288_VOUT_MAX_VOLTS;

    /*printf("[apply_tps] Calculated: tgt_v=%.3fV, offset=%.3fV, vout=%.3fV\n",
           tgt_v, offset_v, vout);*/

    /* ═══════════════════════════════════════════════════════════════
     * Apply voltage and enable output
     * ═══════════════════════════════════════════════════════════════ */
    //printf("[apply_tps] Calling tps_set_vout(fd=%d, vout=%.3fV)\n", c->tps_fd, vout);
    int rc_vout = tps_set_vout(c->tps_fd, vout);
    //printf("[apply_tps] tps_set_vout returned: %d\n", rc_vout);
    
    if (rc_vout == 0) {
        //printf("[apply_tps] Calling tps_set_oe(fd=%d, enable=1)\n", c->tps_fd);
        int rc_oe = tps_set_oe(c->tps_fd, STATE_ENABLED);
        //printf("[apply_tps] tps_set_oe returned: %d\n", rc_oe);
        
        pthread_mutex_lock(&c->lock);
        c->oe_enabled = STATE_ENABLED;
        c->last_applied_v = vout;
        pthread_mutex_unlock(&c->lock);

        /* ═══════════════════════════════════════════════════════════════
         * DO NOT SEND ACK HERE - Wait for calibration to complete
         * ACK will be sent after calibration succeeds or fails
         * ═══════════════════════════════════════════════════════════════ */
        //printf("[apply_tps] Voltage applied, ACK will be sent after calibration\n");
    } else {
        printf("[apply_tps] tps_set_vout FAILED, not enabling output\n");
        
        /* Send failure ACK immediately if voltage application failed */
        if (ack_pending) {
            printf("[apply_tps] Sending FAILURE ACK (req_id=%u, voltage=0)\n", ack_req_id);
            power_src_signal_applied(ack_req_id, VOLTAGE_DISABLED);
            pthread_mutex_lock(&c->lock);
            c->ack_pending = STATE_FALSE;
            pthread_mutex_unlock(&c->lock);
        }
    }
    
    pthread_mutex_lock(&c->lock);
    int oe_enabled = c->oe_enabled;
    double last_applied_v = c->last_applied_v;
    pthread_mutex_unlock(&c->lock);
    
    /*printf("[apply_tps] EXIT: oe_enabled=%d, last_applied_v=%.3fV\n",
           oe_enabled, last_applied_v);*/
    //printf("[apply_tps] ═══════════════════════════════════════════════\n");
}


/**
* @brief Main control thread that monitors and adjusts voltage
* @param arg Pointer to controller structure (ctrl_t*)
* @return NULL
*
* This thread implements a closed-loop voltage control system:
*
* 1. **Power Path Management:**
* - Detects TPS_PATH state changes
* - Enables/disables regulator and ignition GPIOs
* - Sets default voltage (13.5V) when path is enabled
*
* 2. **Voltage Monitoring:**
* - Reads actual voltage from ADS7138 ADC
* - Calculates drift from target voltage
*
* 3. **Voltage Correction (when IGN_ON and target > 0):**
* - Measures voltage and compares to target
* - If error > tolerance (50mV), applies correction
* - Iteratively adjusts until within tolerance (max 2 iterations)
* - Ensures applied voltage never goes below target
* - Formula: new_vout = target + offset + (target - measured)
*
* 4. **Loop Rate:** 50ms (20 Hz)
*/

/* ═══════════════════════════════════════════════════════════════════════
* MODULE 1: CONSTANTS AND CONFIGURATION
* ═══════════════════════════════════════════════════════════════════════ */

/* Voltage limits and defaults */
#define VOLTAGE_DISABLED 0
#define VOLTAGE_UNSET (-1)
#define DEFAULT_STARTUP_VOLTAGE_V 12.0

/* Voltage conversion constants */
#define MILLIVOLTS_PER_VOLT 1000.0
#define MILLIVOLTS_PER_VOLT_INT 1000

/* TPS55288 hardware limits */
#define TPS55288_VOUT_MIN_VOLTS 1.0
#define TPS55288_VOUT_MAX_VOLTS 19.0

/* ═══════════════════════════════════════════════════════════════════════
* ASYMMETRIC VOLTAGE TOLERANCE (CRITICAL FOR PROFESSIONAL PSU)
* ═══════════════════════════════════════════════════════════════════════ */
#define VOLTAGE_TOLERANCE_HIGH_MV 100 /* Allow +200mV overshoot */
#define VOLTAGE_TOLERANCE_LOW_MV 50 /* Allow -50mV undershoot */

/* ═══════════════════════════════════════════════════════════════════════
* CALIBRATION STEP LIMITS (PREVENT OSCILLATION AND INSTABILITY)
* ═══════════════════════════════════════════════════════════════════════ */
#define CALIBRATION_MIN_STEP_MV 10 /* Minimum correction step (10mV) */
#define CALIBRATION_MAX_STEP_MV 500 /* Maximum correction step (500mV) */

/* Calibration parameters */
uint16_t VOLTAGE_TOLERANCE_MV = 200; /* Legacy symmetric tolerance */
#define CALIBRATION_MAX_STEPS 20
#define CALIBRATION_STEP_DIVISOR 20.0

/* Aggressive low-voltage correction */
#define CALIBRATION_LOW_FRACTION 0.20 /* 20% correction when low */
#define CALIBRATION_HIGH_FRACTION 0.02 /* 2% correction when high */

/* Faster calibration interval */
#define CALIBRATION_INTERVAL_MS 10 /* 10ms instead of 20ms */

/* Timing constants */
uint32_t SETTLING_TIME_US = 50000;
#define INITIAL_SETTLING_MULTIPLIER 5
#define TARGET_CHANGE_SETTLING_MULTIPLIER 5000
#define CONTROL_LOOP_PERIOD_US 2000
#define CALIBRATION_DURATION_SEC 20

/* ADC validation limits */
#define ADC_MIN_VALID_MV 0
#define ADC_MAX_VALID_MV 25000

/* State definitions */
#define STATE_TRUE 1
#define STATE_FALSE 0
#define STATE_ENABLED 1
#define STATE_DISABLED 0

/* GPIO states */
#define GPIO_STATE_HIGH 1
#define GPIO_STATE_LOW 0

/* ADC clamping helper */
#define ADC_OVERSHOOT_TOLERANCE_MV 500

/* Hardware limit safety margin */
#define HARDWARE_LIMIT_MARGIN_MV 500

/* I2C retry parameters */
#define MAX_I2C_RETRIES 10
#define RETRY_BACKOFF_US 1000

/* ADC filtering configuration */
#define ADC_NUM_SAMPLES 50
#define ADC_SAMPLE_INTERVAL_US 10

/* Ramp configuration */
#define RAMP_NUM_STEPS 10

/* Calibration configuration */
#define CALIB_PHASE2_STEPS 20

/* IPC timeout */
#define IPC_TIMEOUT_MS 100

/* Final offset to apply if calibration fails to converge */
#define CALIBRATION_FINAL_OFFSET_MV 100
/* ═══════════════════════════════════════════════════════════════════════
 * MODULE 2: ADC FILTERING
 * ═══════════════════════════════════════════════════════════════════════ */

 /**
  * Validate ADC reading is within acceptable range
  * @param adc_mv - ADC reading in mV
  * @return 1 if valid, 0 if invalid
  */
static int adc_is_valid(int adc_mv) {
    return (adc_mv > ADC_MIN_VALID_MV && adc_mv <= ADC_MAX_VALID_MV);
}

/**
 * Read ADC voltage with multi-sample filtering
 * @param c - Controller state
 * @param mv_out - Output: filtered voltage in mV
 * @return 0 on success, -1 on error
 */
static int adc_read_filtered(ctrl_t* c, int* mv_out) {
    int samples[ADC_NUM_SAMPLES];
    int valid_samples = 0;

    /* Take multiple samples */
    for (int i = 0; i < ADC_NUM_SAMPLES; i++) {
        int sample = 0;
        if (ads_read_mV(c, &sample) == 0 && valid_samples < ADC_NUM_SAMPLES) {
            samples[valid_samples++] = sample;
        }
        if (i < ADC_NUM_SAMPLES - 1) {
            usleep(ADC_SAMPLE_INTERVAL_US);
        }
    }

    if (valid_samples == 0) {
        return -1; /* All reads failed */
    }

    /* Calculate average */
    long long sum = 0;
    for (int i = 0; i < valid_samples; i++) {
        sum += samples[i];
    }

    *mv_out = (int)(sum / valid_samples);
    return 0;
}

/**
 * Clamp ADC reading to applied voltage (prevent overshoot)
 * @param c - Controller state
 * @param adc_mv - Raw ADC reading in mV
 * @return Clamped voltage in mV
 */
static int adc_clamp_to_applied(ctrl_t* c, int adc_mv) {
    pthread_mutex_lock(&c->lock);
    int oe_enabled = c->oe_enabled;
    double last_applied_v = c->last_applied_v;
    pthread_mutex_unlock(&c->lock);

    if (!oe_enabled) {
        return adc_mv;
    }

    int applied_mv = (int)lround(last_applied_v * MILLIVOLTS_PER_VOLT);
    int max_allowed_mv = applied_mv + ADC_OVERSHOOT_TOLERANCE_MV;

    if (adc_mv > max_allowed_mv) {
        return applied_mv;
    }
    return adc_mv;
}

/* ═══════════════════════════════════════════════════════════════════════
 * MODULE 3: VOLTAGE RAMP
 * ═══════════════════════════════════════════════════════════════════════ */

 /**
  * Apply voltage change in gradual steps
  * @param c - Controller state
  * @param from_mV - Starting voltage in mV
  * @param to_mV - Target voltage in mV
  * @return 0 on success, -1 on error
  */
static int voltage_ramp_apply(ctrl_t* c, int from_mV, int to_mV) {
    if (from_mV == to_mV) {
        printf("[RAMP] No change needed (%d mV)\n", from_mV);
        return 0;
    }

    /* Use signed int to support both upward and downward ramps */
    int step_size = (to_mV - from_mV) / RAMP_NUM_STEPS;
    if (step_size == 0) {
        step_size = (to_mV > from_mV) ? 1 : -1;
    }

    int temp_voltage = from_mV;

    printf("[RAMP] Applying %d mV → %d mV in %d steps (step_size=%d mV)\n",
        from_mV, to_mV, RAMP_NUM_STEPS, step_size);

    while (temp_voltage != to_mV) {
        temp_voltage += step_size;

        /* Avoid overshoot */
        if ((step_size > 0 && temp_voltage > to_mV) ||
            (step_size < 0 && temp_voltage < to_mV)) {
            temp_voltage = to_mV;
        }

        /* Convert to volts for TPS */
        double temp_v = (double)temp_voltage / MILLIVOLTS_PER_VOLT;

        /* Safety: clamp to hardware limits */
        if (temp_v < TPS55288_VOUT_MIN_VOLTS) temp_v = TPS55288_VOUT_MIN_VOLTS;
        if (temp_v > TPS55288_VOUT_MAX_VOLTS) temp_v = TPS55288_VOUT_MAX_VOLTS;

        if (tps_set_oe(c->tps_fd, STATE_ENABLED) != 0) {
            printf("[RAMP] tps_set_oe failed at %d mV\n", temp_voltage);
            return -1;
        }
        if (tps_set_vout(c->tps_fd, temp_v) != 0) {
            printf("[RAMP] tps_set_vout failed at %d mV\n", temp_voltage);
            return -1;
        }

        /* Save state */
        pthread_mutex_lock(&c->lock);
        c->oe_enabled = STATE_ENABLED;
        c->last_applied_v = temp_v;
        pthread_mutex_unlock(&c->lock);

        usleep(SETTLING_TIME_US);
    }

    printf("[RAMP] Ramp complete: %d mV and final appilied %lf v\n", to_mV, c->last_applied_v);
    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════
 * MODULE 4: CALIBRATION (20-SECOND CONTINUOUS + LEGACY)
 * ═══════════════════════════════════════════════════════════════════════ */

 /**
  *   CHECK IGN SWITCH STATE - CRITICAL SAFETY CHECK
  * @return 1 if IGN is ON, 0 if IGN is OFF
  */
static int calibration_check_ign_switch(void) {
    int ign_state = IGN_ON;

    if (!ign_state) {
        printf("[CALIB]   IGN SWITCH IS OFF - ABORTING CALIBRATION\n");
        return STATE_FALSE;
    }

    return STATE_TRUE;
}

/* ═══════════════════════════════════════════════════════════════════════
 * MODULE 4: STATE MACHINE
 * ═══════════════════════════════════════════════════════════════════════ */

 /**
  * Send ACK if pending
  * @param c - Controller state
  */
static void state_send_ack_if_pending(ctrl_t* c) {
    pthread_mutex_lock(&c->lock);
    int should_send = c->ack_pending;
    uint32_t req_id = c->ack_req_id;
    uint16_t ack_voltage = c->ack_target_mV;
    if (should_send) {
        c->ack_pending = STATE_FALSE;
    }
    pthread_mutex_unlock(&c->lock);

    if (should_send) {
        power_src_signal_applied(req_id, ack_voltage);
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * MODULE 5: CALIBRATION (CONTINUOUS WITH ASYMMETRIC TOLERANCE)
 * ═══════════════════════════════════════════════════════════════════════ */

/**
 * Check if voltage is within acceptable asymmetric tolerance
 * @param target_mV - Target voltage in mV
 * @param adc_mV - Measured voltage in mV
 * @return 1 if acceptable, 0 if needs correction
 * 
 * Asymmetric tolerance allows:
 * - Small overshoot (+200mV) - acceptable for most loads
 * - Minimal undershoot (-50mV) - prevents voltage droop
 */
static int voltage_is_acceptable(int target_mV, int adc_mV) {
    int error_mv = adc_mV - target_mV;
    
    /* Check if voltage is too high */
    if (error_mv > VOLTAGE_TOLERANCE_HIGH_MV) {
        printf("[TOLERANCE] Voltage too HIGH: %d mV > target + %d mV\n",
               adc_mV, VOLTAGE_TOLERANCE_HIGH_MV);
        return 0; /* Needs correction */
    }
    
    /* Check if voltage is too low */
    if (error_mv < -VOLTAGE_TOLERANCE_LOW_MV) {
        printf("[TOLERANCE] Voltage too LOW: %d mV < target - %d mV\n",
               adc_mV, VOLTAGE_TOLERANCE_LOW_MV);
        return 0; /* Needs correction */
    }
    
    /* Within acceptable range */
    return 1;
}


/* Aggressive low-voltage correction */
#define CALIBRATION_LOW_FRACTION 0.20 /* 20% correction when low */
#define CALIBRATION_HIGH_FRACTION 0.02 /* 2% correction when high */

/* Faster calibration interval */
#define CALIBRATION_INTERVAL_MS 10 /* 10ms instead of 20ms */

/**
 * Perform single-cycle calibration correction with asymmetric tolerance
 * @param c - Controller state
 * @param target_mV - Target voltage in mV
 * @return 0 on success, -1 on error
 * 
 * Asymmetric correction strategy:
 * - Voltage LOW: Aggressive 20% correction (prevent droop)
 * - Voltage HIGH: Gentle 2% correction (prevent oscillation)
 */
static int calibration_single_cycle(ctrl_t* c, int target_mV) {
    /* ═══════════════════════════════════════════════════════════════
     * CRITICAL: Don't calibrate if target is 0V!
     * ═══════════════════════════════════════════════════════════════ */
    if (target_mV <= VOLTAGE_DISABLED) {
        return 0;
    }

    /* ═══════════════════════════════════════════════════════════════
     * CRITICAL: Check IGN switch before calibration
     * ═══════════════════════════════════════════════════════════════ */
    if (!calibration_check_ign_switch()) {
        return -1;
    }

    /* Read current voltage from ADC */
    int adc_mv = 0;
    if (adc_read_filtered(c, &adc_mv) != 0) {
        return -1;
    }

    /* Clamp ADC to applied voltage */
    adc_mv = adc_clamp_to_applied(c, adc_mv);

    /* Validate ADC reading */
    if (!adc_is_valid(adc_mv)) {
        return -1;
    }

    /* Calculate voltage error */
    int error_mv = target_mV - adc_mv; /* Positive = too low, Negative = too high */

    /* Update drift tracking */
    pthread_mutex_lock(&c->lock);
    c->last_ads_mV = adc_mv;
    c->drift_to_target_mV = error_mv;
    pthread_mutex_unlock(&c->lock);

    /* ═══════════════════════════════════════════════════════════════
     * ASYMMETRIC TOLERANCE CHECK
     * Uses VOLTAGE_TOLERANCE_HIGH_MV and VOLTAGE_TOLERANCE_LOW_MV
     * ═══════════════════════════════════════════════════════════════ */
    if (voltage_is_acceptable(target_mV, adc_mv)) {
        return 0; /* Within acceptable range - no correction needed */
    }

    /* ═══════════════════════════════════════════════════════════════
     * ASYMMETRIC CORRECTION STRATEGY
     * Uses CALIBRATION_LOW_FRACTION and CALIBRATION_HIGH_FRACTION
     * ═══════════════════════════════════════════════════════════════ */
    double correction_fraction;
    
    if (error_mv > 0) {
        /* Voltage is TOO LOW - use aggressive correction */
        correction_fraction = CALIBRATION_LOW_FRACTION; /* 20% per cycle */
        
        static int low_warning_count = 0;
        if (low_warning_count < 5) {
            printf("[CAL_ASYM]  Voltage LOW: %.3fV < %.3fV (applying %d%% correction)\n",
                   adc_mv / 1000.0, target_mV / 1000.0, 
                   (int)(CALIBRATION_LOW_FRACTION * 100));
            low_warning_count++;
        }
    } else {
        /* Voltage is TOO HIGH - use gentle correction */
        correction_fraction = CALIBRATION_HIGH_FRACTION; /* 2% per cycle */
        
        static int high_warning_count = 0;
        if (high_warning_count < 5) {
            printf("[CAL_ASYM] Voltage HIGH: %.3fV > %.3fV (applying %d%% correction)\n",
                   adc_mv / 1000.0, target_mV / 1000.0,
                   (int)(CALIBRATION_HIGH_FRACTION * 100));
            high_warning_count++;
        }
    }

    /* Calculate required correction */
    pthread_mutex_lock(&c->lock);
    //double current_tps_v = c->last_applied_v;
    double current_offset_v = c->offset_v;
    pthread_mutex_unlock(&c->lock);

    /* Calculate full correction needed */
    double full_correction_v = (double)error_mv / MILLIVOLTS_PER_VOLT;
    
    /* Apply asymmetric correction fraction */
    double step_correction_v = full_correction_v * correction_fraction;
    
    /* Convert to mV for limit checking */
    int step_correction_mv = (int)lround(step_correction_v * MILLIVOLTS_PER_VOLT);
    int abs_step_mv = (step_correction_mv >= 0) ? step_correction_mv : -step_correction_mv;
    int abs_error_mv = (error_mv >= 0) ? error_mv : -error_mv;
    
    /* Apply minimum step limit (prevent tiny adjustments) */
    if (abs_step_mv < CALIBRATION_MIN_STEP_MV) {
        if (abs_error_mv < CALIBRATION_MIN_STEP_MV) {
            /* Error is tiny, apply full correction */
            step_correction_v = full_correction_v;
        } else {
            /* Enforce minimum step */
            step_correction_v = (error_mv >= 0) ? 
                (CALIBRATION_MIN_STEP_MV / (double)MILLIVOLTS_PER_VOLT) :
                (-CALIBRATION_MIN_STEP_MV / (double)MILLIVOLTS_PER_VOLT);
        }
    }
    
    /* Apply maximum step limit (prevent large jumps) */
    if (abs_step_mv > CALIBRATION_MAX_STEP_MV) {
        step_correction_v = (error_mv >= 0) ?
            (CALIBRATION_MAX_STEP_MV / (double)MILLIVOLTS_PER_VOLT) :
            (-CALIBRATION_MAX_STEP_MV / (double)MILLIVOLTS_PER_VOLT);
    }
    
    /* Calculate new offset and TPS voltage */
    double new_offset_v = current_offset_v + step_correction_v;
    double target_v = (double)target_mV / MILLIVOLTS_PER_VOLT;
    double new_tps_v = target_v + new_offset_v;

    /* Clamp to TPS hardware limits */
    if (new_tps_v < TPS55288_VOUT_MIN_VOLTS) {
        new_tps_v = TPS55288_VOUT_MIN_VOLTS;
        new_offset_v = new_tps_v - target_v;
    }
    if (new_tps_v > TPS55288_VOUT_MAX_VOLTS) {
        new_tps_v = TPS55288_VOUT_MAX_VOLTS;
        new_offset_v = new_tps_v - target_v;
    }

    /* Check if hardware limit reached */
    //int current_applied_mv = (int)lround(current_tps_v * MILLIVOLTS_PER_VOLT);
    int tps_max_mv = (int)lround(TPS55288_VOUT_MAX_VOLTS * MILLIVOLTS_PER_VOLT);

    if (error_mv > 0 && new_tps_v >= (tps_max_mv)) {
        printf("[CAL_ASYM]   Hardware limit reached, so applying target voltage %d directly \n", target_v);
        //new_tps_v = target_v;
        return 0; /* Hardware limit reached - best effort */
    }

    /* Apply correction via I2C with retry */
    int i2c_retry = 0;
    int i2c_success = 0;

    while (i2c_retry < MAX_I2C_RETRIES) {
        if (tps_set_oe(c->tps_fd, STATE_ENABLED) != 0) {
            i2c_retry++;
            usleep(RETRY_BACKOFF_US);
            continue;
        }
        if (tps_set_vout(c->tps_fd, new_tps_v) != 0) {
            i2c_retry++;
            usleep(RETRY_BACKOFF_US);
            continue;
        }
        i2c_success = 1;
        break;
    }

    if (!i2c_success) {
        printf("[CAL_ASYM]   I2C communication failed after %d retries\n", MAX_I2C_RETRIES);
        return -1;
    }

    /* Update controller state */
    pthread_mutex_lock(&c->lock);
    c->oe_enabled = STATE_ENABLED;
    c->last_applied_v = new_tps_v;
    c->offset_v = new_offset_v;
    pthread_mutex_unlock(&c->lock);

    return 0;
}


/**
 * Start continuous calibration (runs forever until stopped)
 * @param c - Controller state
 * @param target_mV - Target voltage in mV
 */
static void calibration_start_continuous(ctrl_t* c, int target_mV) {
    pthread_mutex_lock(&c->lock);
    
    /* Check IGN switch state (read global variable - acceptable race condition)
     * NOTE: This is safe because:
     * 1. calibration_handle_continuous() rechecks IGN every cycle
     * 2. Worst case: calibration starts but stops immediately
     * 3. No safety impact
     */
    int ign_on = IGN_ON;
    
    if (!ign_on) {
        pthread_mutex_unlock(&c->lock);
        printf("[CONT_CAL] Cannot start calibration - IGN switch is OFF\n");
        return;
    }

    /* Check if already calibrating */
    if (c->continuous_cal_active) {
        if (c->continuous_cal_target_mV != target_mV) {
            printf("[CONT_CAL] Updating calibration target: %d mV → %d mV\n", 
                   c->continuous_cal_target_mV, target_mV);
            c->continuous_cal_target_mV = target_mV;
        }
        pthread_mutex_unlock(&c->lock);
        return;
    }

    /* Start calibration */
    c->continuous_cal_active = STATE_TRUE;
    c->continuous_cal_target_mV = target_mV;

    /* Initialize high-resolution timestamp */
    struct timespec zero_time = { 0, 0 };
    c->last_cal_timespec = zero_time;

    pthread_mutex_unlock(&c->lock);

    printf("[CONT_CAL] ═══════════════════════════════════════════════\n");
    printf("[CONT_CAL] Starting CONTINUOUS calibration (IGN: ON)\n");
    printf("[CONT_CAL] Target: %d mV, Interval: %d ms\n", target_mV, CALIBRATION_INTERVAL_MS);
    printf("[CONT_CAL] Asymmetric tolerance: -%d mV / +%d mV\n", 
           VOLTAGE_TOLERANCE_LOW_MV, VOLTAGE_TOLERANCE_HIGH_MV);
    printf("[CONT_CAL] Correction rates: LOW=%d%% / HIGH=%d%%\n",
           (int)(CALIBRATION_LOW_FRACTION * 100),
           (int)(CALIBRATION_HIGH_FRACTION * 100));
    printf("[CONT_CAL] Will run continuously until target changes or IGN OFF\n");
    printf("[CONT_CAL] ═══════════════════════════════════════════════\n");
}

/**
 * Stop continuous calibration
 * @param c - Controller state
 */
void calibration_stop_continuous(ctrl_t* c) {
    pthread_mutex_lock(&c->lock);
    int was_active = c->continuous_cal_active;
    c->continuous_cal_active = STATE_FALSE;
    c->continuous_cal_start_time = 0;
    c->continuous_cal_target_mV = 0;
    pthread_mutex_unlock(&c->lock);

    if (was_active) {
        printf("[CONT_CAL] Continuous calibration stopped\n");
    }
}

/**
 * Handle continuous calibration (called from control loop)
 * @param c - Controller state
 * @return 0 on success, -1 on error
 */
static int calibration_handle_continuous(ctrl_t* c) {
    pthread_mutex_lock(&c->lock);
    int active = c->continuous_cal_active;
    int target_mV = c->continuous_cal_target_mV;
    int current_target_mV = c->target_mV;
    pthread_mutex_unlock(&c->lock);

    if (!active) {
        return 0; /* Not calibrating */
    }

    /* Stop calibration if target changed to 0V */
    if (current_target_mV <= VOLTAGE_DISABLED) {
        printf("[CONT_CAL] Target changed to 0V, stopping calibration\n");
        calibration_stop_continuous(c);
        return 0;
    }

    /* Check IGN switch during calibration */
    if (!calibration_check_ign_switch()) {
        printf("[CONT_CAL] IGN switch turned OFF during calibration - STOPPING\n");
        calibration_stop_continuous(c);
        return -1;
    }

    /* Check if it's time to calibrate */
    struct timespec current_time;
    clock_gettime(CLOCK_MONOTONIC, &current_time);

    pthread_mutex_lock(&c->lock);
    struct timespec last_cal_time = c->last_cal_timespec;
    pthread_mutex_unlock(&c->lock);

    /* Calculate milliseconds since last calibration */
    long long elapsed_ms;
    
    if (last_cal_time.tv_sec == 0 && last_cal_time.tv_nsec == 0) {
        /* First calibration - force immediate run */
        elapsed_ms = CALIBRATION_INTERVAL_MS;
    } else {
        elapsed_ms = (current_time.tv_sec - last_cal_time.tv_sec) * 1000LL +
            (current_time.tv_nsec - last_cal_time.tv_nsec) / 1000000LL;
    }

    /* Only calibrate if CALIBRATION_INTERVAL_MS has passed */
    if (elapsed_ms < CALIBRATION_INTERVAL_MS) {
        return 0; /* Too soon */
    }

    /* Perform single calibration cycle */
    if (calibration_single_cycle(c, target_mV) != 0) {
        /* Non-critical error - continue */
    }

    /* Update last calibration timestamp */
    pthread_mutex_lock(&c->lock);
    c->last_cal_timespec = current_time;
    pthread_mutex_unlock(&c->lock);

    return 0;
}

/* ═══════════════════════════════════════════════════════════════════════
 * LEGACY CALIBRATION (Phase 2 & 3) - Used for non-20-second scenarios
 * ═══════════════════════════════════════════════════════════════════════ */

 /**
  * Perform Phase 2: Harness loss compensation in 20 steps (LEGACY)
  * @param c - Controller state
  * @param target_mV - Target voltage in mV
  * @return 0 on success, -1 on error
  */
static int calibration_phase2_compensation(ctrl_t* c, int target_mV) {
    /* ═══════════════════════════════════════════════════════════════
     * CRITICAL: Check IGN switch before calibration
     * ═══════════════════════════════════════════════════════════════ */
    if (!calibration_check_ign_switch()) {
        return -1;
    }

    int adc_mv = 0;

    /* Read ADC */
    if (adc_read_filtered(c, &adc_mv) != 0) {
        printf("[PHASE2] ADC read failed\n");
        return -1;
    }

    /* Clamp ADC to never exceed applied voltage */
    adc_mv = adc_clamp_to_applied(c, adc_mv);

    /* Validate ADC reading */
    if (!adc_is_valid(adc_mv)) {
        printf("[PHASE2] Invalid ADC reading: %d mV\n", adc_mv);
        return -1;
    }

    int total_error_mv = target_mV - adc_mv;
    printf("[PHASE2] Measured: %d mV, Error: %d mV\n", adc_mv, total_error_mv);

    /* If already within tolerance, skip compensation */
    int abs_error_mv = (total_error_mv >= 0) ? total_error_mv : -total_error_mv;
    if (abs_error_mv <= VOLTAGE_TOLERANCE_MV) {
        printf("[PHASE2] Already within tolerance (%d mV), skipping compensation\n",
            VOLTAGE_TOLERANCE_MV);
        return 0;
    }

    /* Only compensate for POSITIVE error (harness loss) */
    int compensation_mv = (total_error_mv > 0) ? total_error_mv : 0;

    if (compensation_mv == 0) {
        printf("[PHASE2] No compensation needed (ADC >= target)\n");
        return 0;
    }

    double compensation_v = (double)compensation_mv / MILLIVOLTS_PER_VOLT;
    double target_v = (double)target_mV / MILLIVOLTS_PER_VOLT;

    printf("[PHASE2] Applying %d mV compensation in %d steps\n",
        compensation_mv, CALIB_PHASE2_STEPS);

    /* Apply error in 20 steps */
    for (int step = 1; step <= CALIB_PHASE2_STEPS; step++) {
        /* Check IGN switch during each step */
        if (!calibration_check_ign_switch()) {
            printf("[PHASE2] IGN switch turned OFF during calibration - ABORTING\n");
            return -1;
        }

        double step_offset_v = (compensation_v * step) / (double)CALIB_PHASE2_STEPS;
        double desired_v = target_v + step_offset_v;

        /* Safety: clamp to hardware limits */
        if (desired_v < TPS55288_VOUT_MIN_VOLTS) desired_v = TPS55288_VOUT_MIN_VOLTS;
        if (desired_v > TPS55288_VOUT_MAX_VOLTS) desired_v = TPS55288_VOUT_MAX_VOLTS;
        if (desired_v < target_v) desired_v = target_v;

        if (tps_set_oe(c->tps_fd, STATE_ENABLED) != 0) {
            printf("[PHASE2] tps_set_oe failed at step %d\n", step);
            return -1;
        }
        if (tps_set_vout(c->tps_fd, desired_v) != 0) {
            printf("[PHASE2] tps_set_vout failed at step %d\n", step);
            return -1;
        }

        /* Save state */
        pthread_mutex_lock(&c->lock);
        c->oe_enabled = STATE_ENABLED;
        c->last_applied_v = desired_v;
        c->offset_v = step_offset_v;
        pthread_mutex_unlock(&c->lock);

        usleep(SETTLING_TIME_US);
    }

    printf("[PHASE2] %d-step compensation complete\n", CALIB_PHASE2_STEPS);
    return 0;
}

/**
 * Perform Phase 3: Final verification and correction (LEGACY)
 * @param c - Controller state
 * @param target_mV - Target voltage in mV
 * @return 0 on success, -1 on error
 */
static int calibration_phase3_verification(ctrl_t* c, int target_mV) {
    /* ═══════════════════════════════════════════════════════════════
     * CRITICAL: Check IGN switch before calibration
     * ═══════════════════════════════════════════════════════════════ */
    if (!calibration_check_ign_switch()) {
        return -1;
    }

    int adc_mv = 0;

    printf("[PHASE3] ═══════════════════════════════════════════════\n");
    printf("[PHASE3] Final verification\n");

    /* Read ADS again */
    if (adc_read_filtered(c, &adc_mv) != 0) {
        printf("[PHASE3] ADC read failed\n");
        return -1;
    }

    adc_mv = adc_clamp_to_applied(c, adc_mv);

    pthread_mutex_lock(&c->lock);
    c->last_ads_mV = adc_mv;
    c->drift_to_target_mV = adc_mv - target_mV;
    pthread_mutex_unlock(&c->lock);

    int final_error_mv = target_mV - adc_mv;
    int final_abs_error_mv = (final_error_mv >= 0) ? final_error_mv : -final_error_mv;

    printf("[PHASE3] Measured: %d mV, Error: %d mV (tolerance: %d mV)\n",
        adc_mv, final_error_mv, VOLTAGE_TOLERANCE_MV);

    /* Check if within tolerance */
    if (final_abs_error_mv <= VOLTAGE_TOLERANCE_MV) {
        printf("[PHASE3] Within tolerance, calibration complete  \n");
        return 0;
    }

    /* Apply remaining error (one shot) - only if POSITIVE */
    if (final_error_mv > 0) {
        /* Check IGN switch before final correction */
        if (!calibration_check_ign_switch()) {
            printf("[PHASE3] IGN switch turned OFF - ABORTING final correction\n");
            return -1;
        }

        printf("[PHASE3] Applying remaining error %d mV (one shot)\n", final_error_mv);

        double target_v = (double)target_mV / MILLIVOLTS_PER_VOLT;
        double remaining_offset_v = (double)final_error_mv / MILLIVOLTS_PER_VOLT;

        pthread_mutex_lock(&c->lock);
        double current_offset_v = c->offset_v;
        pthread_mutex_unlock(&c->lock);

        double total_offset_v = current_offset_v + remaining_offset_v;
        double final_desired_v = target_v + total_offset_v;

        /* Safety: clamp to hardware limits */
        if (final_desired_v < TPS55288_VOUT_MIN_VOLTS) final_desired_v = TPS55288_VOUT_MIN_VOLTS;
        if (final_desired_v > TPS55288_VOUT_MAX_VOLTS) final_desired_v = TPS55288_VOUT_MAX_VOLTS;
        if (final_desired_v < target_v) final_desired_v = target_v;

        if (tps_set_oe(c->tps_fd, STATE_ENABLED) != 0) {
            printf("[PHASE3] tps_set_oe failed\n");
            return -1;
        }
        if (tps_set_vout(c->tps_fd, final_desired_v) != 0) {
            printf("[PHASE3] tps_set_vout failed\n");
            return -1;
        }

        /* Save final state */
        pthread_mutex_lock(&c->lock);
        c->oe_enabled = STATE_ENABLED;
        c->last_applied_v = final_desired_v;
        c->offset_v = total_offset_v;
        pthread_mutex_unlock(&c->lock);

        printf("[PHASE3] Final correction applied: %.3f V (total offset: %.3f V)\n",
            final_desired_v, total_offset_v);

        usleep(SETTLING_TIME_US);

        /* Final verification */
        if (adc_read_filtered(c, &adc_mv) == 0) {
            adc_mv = adc_clamp_to_applied(c, adc_mv);
            pthread_mutex_lock(&c->lock);
            c->last_ads_mV = adc_mv;
            c->drift_to_target_mV = adc_mv - target_mV;
            pthread_mutex_unlock(&c->lock);

            int verify_error_mv = target_mV - adc_mv;
            printf("[PHASE3] After correction: Measured=%d mV, Error=%d mV\n",
                adc_mv, verify_error_mv);
        }
    }
    else {
        printf("[PHASE3] Error is negative (%d mV), leaving voltage as-is (safety)\n",
            final_error_mv);
    }

    return 0;
}

/**
 * Handle legacy calibration (Phase 2 & 3) - for non-20-second scenarios
 * @param c - Controller state
 * @param target_mV - Target voltage in mV
 * @return 0 on success, -1 on error
 */
static int calibration_handle_legacy(ctrl_t* c, int target_mV) {
    /* ═══════════════════════════════════════════════════════════════
     * CRITICAL: Check IGN switch before starting calibration
     * ═══════════════════════════════════════════════════════════════ */
    if (!calibration_check_ign_switch()) {
        printf("[CALIB] Cannot start legacy calibration - IGN switch is OFF\n");
        return -1;
    }

    int calibration_success = STATE_TRUE;

    printf("[PHASE2] ═══════════════════════════════════════════════\n");
    printf("[PHASE2] Starting harness loss calibration (IGN: ON)\n");
    printf("[PHASE2] Target: %d mV\n", target_mV);

    /* Perform Phase 2: 20-step compensation */
    if (calibration_phase2_compensation(c, target_mV) != 0) {
        printf("[PHASE2] Compensation failed\n");
        calibration_success = STATE_FALSE;
    }
    else {
        printf("[PHASE2] Compensation complete, settling...\n");
        usleep(SETTLING_TIME_US);

        /* Perform Phase 3: Final verification and correction */
        if (calibration_phase3_verification(c, target_mV) != 0) {
            printf("[PHASE3] Verification failed\n");
            calibration_success = STATE_FALSE;
        }
    }

    /* Mark calibration complete */
    if (calibration_success) {
        printf("[CALIB] LEGACY CALIBRATION SUCCESS  \n");
    }
    else {
        printf("[CALIB] LEGACY CALIBRATION FAILED  \n");
    }

    int adc_v = ads_wrapper();
    printf("[CALIB] ADS voltage at end: %d mV\n", adc_v);
    int ina_v = ADC_Measure_Voltage(0);
    printf("[CALIB] INA voltage at end: %d mV\n", ina_v);

    pthread_mutex_lock(&c->lock);
    c->calibration_done = STATE_TRUE;
    pthread_mutex_unlock(&c->lock);

    return calibration_success ? 0 : -1;
}

/**
 * Handle TPS path rising edge (power enable)
 * @param c - Controller state
 * @return 0 on success, -1 on error
 */
static int state_handle_tps_rising(ctrl_t* c) {
    /* Enable regulator GPIO */
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_HIGH, GPIO_REG_EN_PIN);
    TPS_SEL_PATH = STATE_TRUE;
    usleep(5000);
    
    if (tps_set_SR(c->tps_fd) != 0) {
        printf("[TPS] Warning: tps_set_SR failed\n");
    }
    if (tps_set_DISCHG(c->tps_fd) != 0) {
        printf("[TPS] Warning: tps_set_DISCHG failed\n");
    }

    /* Get/set target voltage */
    pthread_mutex_lock(&c->lock);
    int current_target = c->target_mV;

    /* If no target was ever set, use default */
    if (current_target < VOLTAGE_DISABLED) {
        c->target_mV = (int)lround(DEFAULT_STARTUP_VOLTAGE_V * MILLIVOLTS_PER_VOLT_INT);
        current_target = c->target_mV;
        printf("[TPS] No target set, defaulting to %d mV\n", c->target_mV);
    }

    /* MERGE: CRITICAL FIX - Set old_target_mV to 0 to trigger 0V→Any transition */
    c->old_target_mV = VOLTAGE_DISABLED; // ← This ensures control loop detects transition
    
    /* Reset calibration state */
    c->offset_v = 0.0;
    c->calibration_done = STATE_FALSE;
    c->calibration_target_mV = c->target_mV;

//int target_for_log = c->target_mV;
    pthread_mutex_unlock(&c->lock);

    /* MERGE: DO NOT apply voltage here - let control loop handle it */
    printf("[TPS] Target voltage set to %d mV (will be applied by control loop)\n", 
           current_target);

    /* MERGE: REMOVE voltage ramp application (control loop handles this) */
    /* ═══════════════════════════════════════════════════════════════
     * OLD CODE (REMOVE):
     * printf("[TPS] Applying initial voltage %d mV\n", current_target);
     * if (voltage_ramp_apply(c, 0, current_target) != 0) {
     * printf("[TPS] Initial voltage ramp failed\n");
     * return -1;
     * }
     * ═══════════════════════════════════════════════════════════════ */

    /* MERGE: REMOVE old_target_mV update (already set to VOLTAGE_DISABLED above) */
    /* ═══════════════════════════════════════════════════════════════
     * OLD CODE (REMOVE):
     * pthread_mutex_lock(&c->lock);
     * c->old_target_mV = c->target_mV;
     * pthread_mutex_unlock(&c->lock);
     * ═══════════════════════════════════════════════════════════════ */

    /* MERGE: REMOVE settling delay (control loop handles timing) */
    /* ═══════════════════════════════════════════════════════════════
     * OLD CODE (REMOVE):
     * printf("[TPS] Waiting for voltage to settle...\n");
     * usleep(SETTLING_TIME_US * INITIAL_SETTLING_MULTIPLIER);
     * ═══════════════════════════════════════════════════════════════ */

    /* Enable ignition GPIO */
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_HIGH, GPIO_IGN_ON_PIN);
    IGN_ON = STATE_TRUE;
    printf("[TPS] IGN_ON enabled  \n");

    /* MERGE: REMOVE ADC read (voltage not applied yet) */
    /* ═══════════════════════════════════════════════════════════════
     * OLD CODE (REMOVE):
     * int mv = 0;
     * if (adc_read_filtered(c, &mv) == 0) {
     * printf("[TPS] After initial voltage applied: %d mV\n", mv);
     * }
     * ═══════════════════════════════════════════════════════════════ */

    /* Enable ADC measurements */
    pthread_mutex_lock(&c->lock);
    c->ads_enabled = STATE_ENABLED;
    pthread_mutex_unlock(&c->lock);

    printf("[TPS] Power path ready, ADS enabled\n");
    printf("[TPS] Waiting for control loop to apply voltage...\n");
    printf("[TPS] ═══════════════════════════════════════════════\n");

    return 0;
}

/**
 * Handle TPS path falling edge (power disable)
 * @param c - Controller state
 * @return 0 on success, -1 on error
 */
static int state_handle_tps_falling(ctrl_t* c) {
    printf("[TPS] ═══════════════════════════════════════════════\n");
    printf("[TPS] Power path DISABLED\n");

    /* Stop continuous calibration if active */
    calibration_stop_continuous(c);

    /* Disable TPS output */
    if (tps_set_oe(c->tps_fd, STATE_DISABLED) != 0) {
        printf("[TPS] CRITICAL: Failed to disable TPS output\n");
    }

    pthread_mutex_lock(&c->lock);
    c->oe_enabled = STATE_DISABLED;
    c->offset_v = 0.0;
    c->calibration_done = STATE_FALSE;
    c->calibration_target_mV = VOLTAGE_UNSET;
    pthread_mutex_unlock(&c->lock);

    /* Send ACK if pending */
    state_send_ack_if_pending(c);

    /* Disable regulator and ignition GPIOs */
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_REG_EN_PIN);
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_IGN_ON_PIN);
    TPS_SEL_PATH = STATE_FALSE;
    IGN_ON = STATE_FALSE;
    printf("[TPS] IGN_ON disabled  \n");

    /* Disable ADC measurements */
    pthread_mutex_lock(&c->lock);
    c->ads_enabled = STATE_DISABLED;
    pthread_mutex_unlock(&c->lock);

    printf("[TPS] ═══════════════════════════════════════════════\n");

    return 0;
}

/**
 * Handle target voltage change
 * @param c - Controller state
 * @param old_target_mV - Previous target voltage
 * @param new_target_mV - New target voltage
 * @return 0 on success, -1 on error
 */
static int state_handle_target_change(ctrl_t* c, int old_target_mV, int new_target_mV) {
    printf("[TARGET] Target change detected: %d mV → %d mV\n", old_target_mV, new_target_mV);

    /* Stop continuous calibration if active */
    calibration_stop_continuous(c);

    /* Apply voltage change in 10 steps */
    if (voltage_ramp_apply(c, old_target_mV, new_target_mV) != 0) {
        printf("[TARGET] Voltage ramp failed\n");
        return -1;
    }

    pthread_mutex_lock(&c->lock);
    c->old_target_mV = c->target_mV;
    c->offset_v = 0.0; /* Reset offset for new target */
    c->calibration_done = STATE_FALSE;
    c->calibration_target_mV = c->target_mV;
    pthread_mutex_unlock(&c->lock);

    printf("[TARGET] Target change complete, settling...\n");
    usleep(TARGET_CHANGE_SETTLING_MULTIPLIER);

    return 0;
}

/**
 * Handle target voltage disabled (any voltage → 0V)
 * @param c - Controller state
 * @return 0 on success, -1 on error
 */
static int state_handle_target_disabled(ctrl_t* c) {
    printf("[TPS] ═══════════════════════════════════════════════\n");
    printf("[TPS] Target is 0V, ramping down and disabling output\n");

    /* Stop continuous calibration if active */
    calibration_stop_continuous(c);

    /* ═══════════════════════════════════════════════════════════════
     * STEP 1: Get current applied voltage
     * ═══════════════════════════════════════════════════════════════ */
    pthread_mutex_lock(&c->lock);
    double current_v = c->last_applied_v;
    int oe_enabled = c->oe_enabled;
    pthread_mutex_unlock(&c->lock);

    int current_mv = (int)lround(current_v * MILLIVOLTS_PER_VOLT);

    /* ═══════════════════════════════════════════════════════════════
     * STEP 2: Ramp voltage down to minimum (1.0V) if output is enabled
     * ═══════════════════════════════════════════════════════════════ */
    if (oe_enabled && current_mv > (int)(TPS55288_VOUT_MIN_VOLTS * MILLIVOLTS_PER_VOLT)) {
        int min_mv = (int)(TPS55288_VOUT_MIN_VOLTS * MILLIVOLTS_PER_VOLT); // 1000mV
        
        printf("[TPS] Ramping down: %d mV → %d mV\n", current_mv, min_mv);
        
        if (voltage_ramp_apply(c, current_mv, min_mv) != 0) {
            printf("[TPS] Warning: Voltage ramp down failed\n");
        }
        
        /* Wait for voltage to settle at minimum */
        //usleep(SETTLING_TIME_US);
    }

    /* ═══════════════════════════════════════════════════════════════
     * STEP 3: Disable TPS output
     * ═══════════════════════════════════════════════════════════════ */
    printf("[TPS] Disabling TPS output\n");
    
    if (tps_set_oe(c->tps_fd, STATE_DISABLED) != 0) {
        printf("[TPS] ERROR: Failed to disable output\n");
        return -1;
    }

    /* ═══════════════════════════════════════════════════════════════
     * STEP 4: Update controller state
     * ═══════════════════════════════════════════════════════════════ */
    pthread_mutex_lock(&c->lock);
    c->oe_enabled = STATE_DISABLED;
    c->last_applied_v = 0.0;
    c->offset_v = 0.0;
    c->calibration_done = STATE_FALSE;
    c->calibration_target_mV = VOLTAGE_UNSET;
    pthread_mutex_unlock(&c->lock);

    /* ═══════════════════════════════════════════════════════════════
     * STEP 5: Wait for output capacitors to discharge
     * ═══════════════════════════════════════════════════════════════ */
    printf("[TPS] Waiting for output to discharge...\n");
    usleep(SETTLING_TIME_US); // 50ms 250ms(old) discharge time

    /* ═══════════════════════════════════════════════════════════════
     * STEP 6: Verify ADC reads ~0V
     * ═══════════════════════════════════════════════════════════════ */
    int adc_mv = 0;
    if (adc_read_filtered(c, &adc_mv) == 0) {
        printf("[TPS] ADC after disable: %d mV\n", adc_mv);
        
        if (adc_mv > 500) { // More than 500mV is suspicious
            printf("[TPS] WARNING: ADC still reading %d mV after disable!\n", adc_mv);
        }
    }

    printf("[TPS] Output disabled, voltage = 0V  \n");
    printf("[TPS] ═══════════════════════════════════════════════\n");

    return 0;
}

void Tps_ResponseToCmd(int target_mV, ctrl_t* c)
{
    int read_mv = 0;
    ads_read_mV(c, &read_mv);
    int voltage_error = abs(read_mv - target_mV);
    if (voltage_error <= 500 ) 
    {
        state_send_ack_if_pending(c);
    }
    if(read_mv < 100)
    {   //printf("[tps] ads less than 100mv and counter value %d \n",counter);
        if( counter > 2)
        {
            //printf("[tps] Vsense not connected signal giving to cmd\n");
            power_src_signal_applied(c->ack_req_id, read_mv);
            counter = 0;
        }
        counter++;
    }
}

/* ═══════════════════════════════════════════════════════════════════════
 * MODULE 6: CONTROL THREAD (MAIN ORCHESTRATOR)
 * ═══════════════════════════════════════════════════════════════════════ */

 /**
 * Main control thread - voltage control state machine
 * @param arg - Controller state (ctrl_t*)
 * @return NULL
 * 
 * This thread:
 * 1. Monitors TPS_PATH for power enable/disable events
 * 2. Reads ADC voltage continuously when enabled
 * 3. Detects voltage target changes (0V→Any, Any→0V, Any→Any)
 * 4. Applies voltage changes in smooth steps
 * 5. Runs continuous calibration to maintain target voltage
 * 6. Handles all state transitions cleanly
 */
static void* control_thread(void* arg) {
    ctrl_t* c = (ctrl_t*)arg;
    int last_TPS_PATH = STATE_FALSE;

    /* ═══════════════════════════════════════════════════════════════
     * Read environment variables for runtime configuration
     * ═══════════════════════════════════════════════════════════════ */
    char* c_Time_out = getenv("SETTLING_TIME_US");
    if (c_Time_out != NULL) {
        SETTLING_TIME_US = strtoull(c_Time_out, NULL, 10);
    }

    c_Time_out = getenv("VOLTAGE_TOLERANCE_MV");
    if (c_Time_out != NULL) {
        VOLTAGE_TOLERANCE_MV = strtoull(c_Time_out, NULL, 10);
    }

    printf("[CTRL] Control thread started  \n");

    /* ═══════════════════════════════════════════════════════════════
     * MAIN CONTROL LOOP
     * Runs at 2ms intervals (CONTROL_LOOP_PERIOD_US)
     * ═══════════════════════════════════════════════════════════════ */
    while (STATE_TRUE) {
        /* ═══════════════════════════════════════════════════════════════
         * STEP 1: Check if thread should continue running
         * ═══════════════════════════════════════════════════════════════ */
        pthread_mutex_lock(&c->lock);
        int running = c->run;
        pthread_mutex_unlock(&c->lock);

        if (!running) {
            printf("[CTRL] Exiting (run=0)\n");
            break;
        }

        /* ═══════════════════════════════════════════════════════════════
         * STEP 2: Monitor TPS_PATH for power enable/disable events
         * ═══════════════════════════════════════════════════════════════ */
        int tps_path = TPS_PATH;
        int ads_mv = 0;

        /* TPS_PATH RISING EDGE: Power enable (0V → target) */
        if (tps_path && !last_TPS_PATH) {
            printf("[CTRL] ═══════════════════════════════════════════════\n");
            printf("[CTRL] TPS_PATH RISING EDGE DETECTED\n");
            printf("[CTRL] ═══════════════════════════════════════════════\n");
            
            state_handle_tps_rising(c);
            last_TPS_PATH = STATE_TRUE;
            
            /* MERGE: Add stabilization delay before first control loop iteration
             * This allows GPIO/I2C/TPS to stabilize before voltage application */
            usleep(SETTLING_TIME_US); // 50ms 100ms(old) stabilization delay
            printf("[CTRL] Hardware stabilized, entering control loop\n");
        }
        /* TPS_PATH FALLING EDGE: Power disable (target → 0V) */
        else if (!tps_path && last_TPS_PATH) {
            printf("[CTRL] ═══════════════════════════════════════════════\n");
            printf("[CTRL] TPS_PATH FALLING EDGE DETECTED\n");
            printf("[CTRL] ═══════════════════════════════════════════════\n");
            
            state_handle_tps_falling(c);
            last_TPS_PATH = STATE_FALSE;
        }

        /* ═══════════════════════════════════════════════════════════════
         * STEP 3: Voltage monitoring and control (only when TPS enabled)
         * ═══════════════════════════════════════════════════════════════ */
        pthread_mutex_lock(&c->lock);
        int ads_enabled = c->ads_enabled;
        pthread_mutex_unlock(&c->lock);

        if (tps_path && ads_enabled) {
            /* ═══════════════════════════════════════════════════════════════
             * STEP 3A: Check if we should skip ADC reads
             * Skip if target is 0V and output is disabled (power-down state)
             * ═══════════════════════════════════════════════════════════════ */
            pthread_mutex_lock(&c->lock);
            int target_mV = c->target_mV;
            int oe_enabled = c->oe_enabled;
            pthread_mutex_unlock(&c->lock);

            if (target_mV <= VOLTAGE_DISABLED && !oe_enabled) {
                Tps_ResponseToCmd(target_mV, c);
                /* Output is disabled, no need to read ADC */
                usleep(CONTROL_LOOP_PERIOD_US);
                continue;
            }

            /* ═══════════════════════════════════════════════════════════════
             * STEP 3B: Read current voltage from ADC
             * ═══════════════════════════════════════════════════════════════ */
            int mv = 0;

            if (adc_read_filtered(c, &mv) == 0) {
                /* Clamp ADC to never exceed applied voltage (prevent overshoot) */
                mv = adc_clamp_to_applied(c, mv);

                /* Update controller state with latest ADC reading */
                pthread_mutex_lock(&c->lock);
                c->last_ads_mV = mv;
                int target_mv = (c->target_mV > VOLTAGE_DISABLED) ? c->target_mV : VOLTAGE_DISABLED;
                c->drift_to_target_mV = mv - target_mv;
                ads_mv = mv;
                pthread_mutex_unlock(&c->lock);

                /* ═══════════════════════════════════════════════════════════════
                 * STEP 3C: Handle continuous calibration (if active)
                 * This runs every 20ms to maintain target voltage accuracy
                 * Applies 5% corrections to prevent sudden voltage jumps
                 * ═══════════════════════════════════════════════════════════════ */
                calibration_handle_continuous(c);

                /* ═══════════════════════════════════════════════════════════════
                 * STEP 3D: Detect voltage target transitions
                 * Three types of transitions:
                 * 1. Any voltage → 0V (power disable)
                 * 2. 0V → Any voltage (power enable)
                 * 3. Non-zero voltage change (e.g., 6V → 12V)
                 * ═══════════════════════════════════════════════════════════════ */
                pthread_mutex_lock(&c->lock);
                int old_target = c->old_target_mV;
                int new_target = c->target_mV;
                pthread_mutex_unlock(&c->lock);
                
                /* Check if target changed */
                //int target_changed = (new_target != old_target);
                
                /* Detect transition types */
                int is_any_to_zero = (old_target > VOLTAGE_DISABLED && 
                                      new_target == VOLTAGE_DISABLED);
                
                int is_zero_to_any = (old_target == VOLTAGE_DISABLED && 
                                      new_target > VOLTAGE_DISABLED);
                
                int is_voltage_change = (old_target > VOLTAGE_DISABLED && 
                                         new_target > VOLTAGE_DISABLED && 
                                         old_target != new_target);

                /* ═══════════════════════════════════════════════════════════════
                 * PRIORITY 1: HANDLE ANY VOLTAGE → 0V TRANSITION
                 * Ramp down voltage smoothly before disabling output
                 * This prevents residual voltage and ensures clean shutdown
                 * ═══════════════════════════════════════════════════════════════ */
                if (is_any_to_zero) {
                    printf("[CTRL] ═══════════════════════════════════════════════\n");
                    printf("[CTRL] TRANSITION DETECTED: %d mV → 0V\n", old_target);
                    printf("[CTRL] ═══════════════════════════════════════════════\n");
                    
                    /* Stop any ongoing calibration */
                    calibration_stop_continuous(c);
                    
                    /* Ramp down and disable (handles everything) */
                    state_handle_target_disabled(c);
                    
                    /* Update old_target AFTER handling */
                    pthread_mutex_lock(&c->lock);
                    c->old_target_mV = c->target_mV; // = 0
                    pthread_mutex_unlock(&c->lock);
                    
                    /*send signal to cmd_handler to send reposne to application*/
                    Tps_ResponseToCmd(target_mv, c);
                    printf("[CTRL] Shutdown sequence complete  \n");
                }
                /* ═══════════════════════════════════════════════════════════════
                 * PRIORITY 2: HANDLE 0V → ANY VOLTAGE TRANSITION
                 * Apply voltage in smooth steps, then start continuous calibration
                 * This ensures clean power-up without spikes
                 * ═══════════════════════════════════════════════════════════════ */
                else if (is_zero_to_any) {
                    counter = 0;
                    printf("[CTRL] ═══════════════════════════════════════════════\n");
                    printf("[CTRL] TRANSITION DETECTED: 0V → %d mV\n", new_target);
                    printf("[CTRL] ═══════════════════════════════════════════════\n");
                    
                    /* Stop any ongoing calibration (safety) */
                    calibration_stop_continuous(c);
                    
                    if (voltage_ramp_apply(c, old_target, new_target) == 0) {
                        /* Update controller state */
                        pthread_mutex_lock(&c->lock);
                        c->old_target_mV = c->target_mV;
                        c->offset_v = 0.0;
                        c->calibration_done = STATE_FALSE;
                        c->calibration_target_mV = c->target_mV;
                        pthread_mutex_unlock(&c->lock);
                        
                        /* Start continuous calibration to maintain target */
                        printf("[CTRL] Giving Signal to continuous calibration\n");
                        calibration_start_continuous(c, new_target);
                        /*send signal to cmd_handler to send reposne to application*/
                        Tps_ResponseToCmd(target_mv, c);
                        printf("[CTRL] Power-up sequence complete  \n");
                    } else {
                        printf("[CTRL] ERROR: Voltage ramp failed  \n");
                    }
                }
                /* ═══════════════════════════════════════════════════════════════
                 * PRIORITY 3: HANDLE NON-ZERO VOLTAGE CHANGE
                 * Apply voltage change in smooth steps, then recalibrate
                 * Example: 6V → 12V or 12V → 6V
                 * MERGE: Use continuous calibration instead of legacy for smooth transitions
                 * ═══════════════════════════════════════════════════════════════ */
                else if (is_voltage_change) {
                    counter = 0;
                    printf("[CTRL] ═══════════════════════════════════════════════\n");
                    printf("[CTRL] TRANSITION DETECTED: %d mV → %d mV\n", old_target, new_target);
                    printf("[CTRL] ═══════════════════════════════════════════════\n");
                    
                    /* Stop current calibration */
                    calibration_stop_continuous(c);
                    
                    /* Apply voltage ramp from old to new target in 10 steps */
                    printf("[CTRL] Ramping voltage: %d mV → %d mV (10 steps)\n", 
                           old_target, new_target);
                    
                    if (voltage_ramp_apply(c, old_target, new_target) == 0) {
                        /* Update controller state */
                        pthread_mutex_lock(&c->lock);
                        c->old_target_mV = c->target_mV;
                        c->offset_v = 0.0; /* Reset offset for new target */
                        c->calibration_done = STATE_FALSE;
                        c->calibration_target_mV = c->target_mV;
                        pthread_mutex_unlock(&c->lock);
                        
                        /* Start continuous calibration for new target */
                        printf("[CTRL] Giving Signal to continuous calibration for new target\n");
                        calibration_start_continuous(c, new_target);
                        /*send signal to cmd_handler to send reposne to application*/
                        Tps_ResponseToCmd(target_mv, c);
                        printf("[CTRL] Voltage change complete  \n");
                    } else {
                        printf("[CTRL] ERROR: Voltage ramp failed  \n");
                    }
                }

            } else {
                /* ADC read failed - log error but continue */
                static int adc_error_count = 0;
                if (adc_error_count < 5) { // Log first 5 errors only
                    printf("[CTRL] ADC read failed (error #%d)\n", ++adc_error_count);
                }
            }
        }

        /* ═══════════════════════════════════════════════════════════════
         * STEP 4: Main loop rate control
         * Sleep for 2ms (CONTROL_LOOP_PERIOD_US) to maintain loop timing
         * ═══════════════════════════════════════════════════════════════ */
        usleep(CONTROL_LOOP_PERIOD_US);
    }

    /* ═══════════════════════════════════════════════════════════════
     * Thread cleanup and exit
     * ═══════════════════════════════════════════════════════════════ */
    printf("[CTRL] ═══════════════════════════════════════════════\n");
    printf("[CTRL] Control thread exiting\n");
    printf("[CTRL] ═══════════════════════════════════════════════\n");
    
    return NULL;
}

/**
* @brief Prints the current controller status (must be called with lock held)
* @param c Pointer to controller structure
*
* Displays:
* - Power path states (TPS_PATH, TPS_SEL_PATH, IGN_ON)
* - Output enable status
* - ADS measurement status
* - Target voltage, offset, and applied voltage
* - Measured voltage and drift from target
*/
static void print_status_locked(const ctrl_t* c) {
    printf("----- STATUS -----\n");
    printf("TPS_PATH : %s\n", TPS_PATH ? "TRUE" : "FALSE");
    printf("TPS_SEL_PATH : %s\n", TPS_SEL_PATH ? "TRUE" : "FALSE");
    printf("IGN_ON : %s\n", IGN_ON ? "TRUE" : "FALSE");
    printf("OE (TPS) : %s\n", c->oe_enabled ? "ENABLED" : "DISABLED");
    printf("ADS enabled : %s\n", c->ads_enabled ? "YES" : "NO");
    printf("Target : %s\n", (c->target_mV >= VOLTAGE_DISABLED) ? "SET" : "UNSET");
    printf("Target Voltage : %.3f V\n", (c->target_mV >= VOLTAGE_DISABLED) ?
        (c->target_mV / MILLIVOLTS_PER_VOLT) : INITIAL_OFFSET_VOLTS);
    printf("Offset : %.3f V\n", c->offset_v);
    printf("Applied (T+O) : %.3f V\n", c->last_applied_v);

    if (c->ads_enabled) {
        printf("ADS Measured : %.3f V (%d mV)\n",
            c->last_ads_mV / MILLIVOLTS_PER_VOLT, c->last_ads_mV);
        printf("ADS-Target Diff : %d mV\n", c->drift_to_target_mV);
    }
    else {
        printf("ADS Measured : N/A\n");
        printf("ADS-Target Diff : N/A\n");
    }
    printf("------------------\n");
}


/**
* @brief Menu thread that waits for new voltage targets via IPC
* @param arg Pointer to controller structure (ctrl_t*)
* @return NULL
*
* This thread:
* 1. Waits for new power source configuration via IPC
* 2. Updates the target voltage in the controller
* 3. Sets the TPS_PATH flag based on the power source
* 4. Marks acknowledgment as pending (sent by apply_tps)
*
* The actual voltage application and acknowledgment are handled
* by the control thread to ensure proper synchronization.
*/
static void* menu_thread(void* arg) {
    ctrl_t* c = (ctrl_t*)arg;
    uint32_t last_req_id = 0;

    printf("[MENU] Thread started\n");

    while (STATE_TRUE) {
        power_src_cfg cfg;
        uint32_t req_id = 0;

        /* Wait for new target voltage (100ms timeout) */
        int rc = power_src_wait_new_target(last_req_id, &cfg, IPC_TIMEOUT_MS, &req_id);

        if (rc == 0) {
            /* New target received - update controller state */
            pthread_mutex_lock(&c->lock);
            c->target_mV = (int)cfg.u16_voltage; /* Exact mV target */
            c->ack_pending = STATE_TRUE; /* Mark for acknowledgment */
            c->ack_req_id = req_id;
            c->ack_target_mV = cfg.u16_voltage;

            /* ═══════════════════════════════════════════════════════════════
             * Track CAN wakeup state change
             * ═══════════════════════════════════════════════════════════════ */
            uint8_t new_can_wakeup = cfg.can_wakeup;
            uint8_t old_can_wakeup = c->last_can_wakeup;

            /* Detect 2→1 transition (CAN off → CAN on) */
            if (old_can_wakeup == 2 && new_can_wakeup == 1) {
                int target_mV_local = c->target_mV;
                int ign_on = IGN_ON;
                pthread_mutex_unlock(&c->lock);

                printf("[CAN_WAKEUP] ═══════════════════════════════════════════════\n");
                printf("[CAN_WAKEUP] Transition detected: 2 → 1 (CAN off → CAN on)\n");
                printf("[CAN_WAKEUP] IGN switch state: %s\n", ign_on ? "ON  " : "OFF  ");
                printf("[CAN_WAKEUP] ═══════════════════════════════════════════════\n");

                /* ═══════════════════════════════════════════════════════════════
                 * START 20-SECOND CONTINUOUS CALIBRATION (CAN 2 → 1)
                 * Condition: CAN wakeup transition from off to on
                 * ═══════════════════════════════════════════════════════════════ */
                if (ign_on) {
                    calibration_start_continuous(c, target_mV_local);
                }
                else {
                    printf("[CAN_WAKEUP]   Cannot start calibration - IGN switch is OFF\n");
                }

                pthread_mutex_lock(&c->lock);
            }
            /* Detect 1→2 or 1→0 transition (CAN on → CAN off/disabled) */
            else if (old_can_wakeup == 1 && (new_can_wakeup == 2 || new_can_wakeup == 0)) {
                pthread_mutex_unlock(&c->lock);

                printf("[CAN_WAKEUP] ═══════════════════════════════════════════════\n");
                printf("[CAN_WAKEUP] Transition detected: 1 → %d (CAN on → off)\n", new_can_wakeup);
                printf("[CAN_WAKEUP] ═══════════════════════════════════════════════\n");

                /* Stop continuous calibration */
                calibration_stop_continuous(c);

                pthread_mutex_lock(&c->lock);
            }

            /* Update last CAN wakeup state */
            c->last_can_wakeup = new_can_wakeup;
            pthread_mutex_unlock(&c->lock);

            /* Map source to TPS_PATH (0=disabled, 1=enabled) */
            TPS_PATH = (cfg.u8_source ? STATE_TRUE : STATE_FALSE);

            last_req_id = req_id;
        }
        else if (rc == -ETIMEDOUT) {
            /* Timeout - continue waiting */
            continue;
        }
        else {
            /* Error - exit thread */
            printf("[MENU] IPC error, exiting thread\n");
            break;
        }

        /* Check if controller is still running */
        pthread_mutex_lock(&c->lock);
        int running = c->run;
        pthread_mutex_unlock(&c->lock);

        if (!running) {
            printf("[MENU] Controller stopped, exiting thread\n");
            break;
        }
    }

    /* Signal control thread to stop */
    pthread_mutex_lock(&c->lock);
    c->run = STATE_FALSE;
    pthread_mutex_unlock(&c->lock);

    printf("[MENU] Thread exiting\n");
    return NULL;
}

/**
* @brief Main entry point for the ADS/TPS voltage controller
* @return 0 on success, 1 on failure
*
* This function:
* 1. Initializes IPC for receiving voltage targets
* 2. Opens and initializes the ADS7138 ADC
* 3. Opens and initializes the TPS55288 buck-boost converter
* 4. Starts the control thread (voltage monitoring and correction)
* 5. Starts the menu thread (IPC command reception)
* 6. Waits for threads to complete
* 7. Cleans up resources
*
* The controller implements a closed-loop voltage regulation system:
* - Target voltage is received via IPC
* - Actual voltage is measured by ADS7138 ADC
* - TPS55288 output is adjusted to match target
* - Offset compensation is applied for calibration
*/

int ads_tps_controller_run(void) 
{
    if (g_controller_initialized) 
    {
        fprintf(stderr, "Controller already running\n");
        return 1;
    }

    power_src_ipc_init();

    const char* bus = "/dev/i2c-32";
    const uint8_t ads_addr = 0x17;
    const uint8_t tps_addr = 0x74;
    const unsigned int ads_vref_mv = 3300;
    const unsigned int ads_channel = 7;

    /* Initialize controller structure */
    memset(&c, 0, sizeof(c));
    c.bus = bus;
    c.ads_addr = ads_addr;
    c.tps_addr = tps_addr;
    c.ads_vref_mv = ads_vref_mv;
    c.ads_channel = ads_channel;
    c.target_mV = VOLTAGE_DISABLED;
    c.old_target_mV = VOLTAGE_DISABLED;
    c.offset_v = 0.0;
    c.last_ads_mV = 0;
    c.drift_to_target_mV = 0;
    c.ads_enabled = STATE_DISABLED;
    c.last_applied_v = 0.0;
    c.oe_enabled = STATE_DISABLED;
    c.ack_pending = STATE_FALSE;

    /* Initialize legacy calibration state */
    c.calibration_done = STATE_FALSE;
    c.calibration_target_mV = VOLTAGE_UNSET;

    /* Initialize CAN wakeup tracking */
    c.last_can_wakeup = 0;
    c.can_wakeup_start_time = 0;
    c.can_wakeup_calibrating = STATE_FALSE;

    /* Initialize continuous calibration state */
    c.continuous_cal_active = STATE_FALSE;
    c.continuous_cal_start_time = 0;
    c.continuous_cal_target_mV = 0;
    struct timespec zero_time = { 0, 0 };
    c.last_cal_timespec = zero_time;

    pthread_mutex_init(&c.lock, NULL);

    /* Open ADS device */
    int ads_fd = i2c_open_device(bus, ads_addr);
    if (ads_fd < 0) {
        fprintf(stderr, "ADS open failed; ADS measurements will be unavailable.\n");
        c.ads.fd = -1;
    }
    else {
        c.ads.fd = ads_fd;
        if (ads7138_init(&c.ads, c.ads_vref_mv, -1) != 0) {
            fprintf(stderr, "ADS init failed; ADS measurements disabled.\n");
            close(ads_fd);
            c.ads.fd = -1;
        }
    }

    /* this value is reading from init script*/
    char *c_Time_out = getenv("ADS7138_CH7_VOLTAGE_DIVIDER");
    if (c_Time_out) ads7138_ch7_voltage_divider = strtod(c_Time_out, NULL);

    /* Open TPS device */
    int tps_fd = i2c_open_set_slave(bus, tps_addr);
    if (tps_fd < 0) {
        fprintf(stderr, "TPS open failed.\n");
        if (c.ads.fd >= 0) close(c.ads.fd);
        pthread_mutex_destroy(&c.lock);
        return 1;
    }
    c.tps_fd = tps_fd;

    /* Default: OE disabled and TPS disabled */
    (void)tps_set_oe(c.tps_fd, STATE_DISABLED);
    c.oe_enabled = STATE_DISABLED;

    /* Start control thread */
    c.run = STATE_TRUE;
    if (pthread_create(&c.thread, NULL, control_thread, &c) != 0) {
        fprintf(stderr, "Failed to start control thread.\n");
        close(c.tps_fd);
        if (c.ads.fd >= 0) close(c.ads.fd);
        pthread_mutex_destroy(&c.lock);
        return 1;
    }

    /* Start menu thread */
    if (pthread_create(&c.menu_thr, NULL, menu_thread, &c) != 0) {
        fprintf(stderr, "Failed to start menu thread.\n");
        pthread_mutex_lock(&c.lock);
        c.run = STATE_FALSE;
        pthread_mutex_unlock(&c.lock);
        pthread_join(c.thread, NULL);
        close(c.tps_fd);
        if (c.ads.fd >= 0) close(c.ads.fd);
        pthread_mutex_destroy(&c.lock);
        return 1;
    }

    /* Detach threads to run in background */
    pthread_detach(c.thread);
    pthread_detach(c.menu_thr);

    g_controller_initialized = 1;
    printf("TPS/ADS controller started successfully  \n");
    return 0;
}


/**
* @brief Wrapper function to read and display ADS voltage
*
* This is a test/debug function that reads the voltage from the ADS7138
* and prints it to the console. Currently reads once; the loop is set to
* iterate only once for testing purposes.
*/
void ads_tps_controller_stop(void) {
    if (!g_controller_initialized) {
        fprintf(stderr, "Controller not running\n");
        return;
    }

    printf("Stopping TPS/ADS controller...\n");

    /*pthread_mutex_lock(&c.lock);
    c.run = 0;
    pthread_mutex_unlock(&c.lock);*/

    // Give threads time to exit
    usleep(100000); // 100 millisecond

    (void)tps_set_oe(c.tps_fd, 0);
    /*if (c.tps_fd >= 0) close(c.tps_fd);
    if (c.ads.fd >= 0) close(c.ads.fd);
    pthread_mutex_destroy(&c.lock);

    g_controller_initialized = 0;
    printf("TPS/ADS controller stopped\n");*/
}


/**
* @brief Wrapper function to read and display ADS voltage
*
* This is a test/debug function that reads the voltage from the ADS7138
* and prints it to the console. Currently reads once; the loop is set to
* iterate only once for testing purposes.
*/
int ads_tps_controller_is_running(void) {
    return g_controller_initialized;
}

/**
* @brief Wrapper function to read and display ADS voltage
*
* This is a test/debug function that reads the voltage from the ADS7138
* and prints it to the console. Currently reads once; the loop is set to
* iterate only once for testing purposes.
*/
int ads_wrapper(void)
{
    int mv = 0;
    /* Read voltage (loop set to 1 iteration for testing) */
    for(int i = 0; i < ADS_WRAPPER_TEST_ITERATIONS; i++)
    {
        ads_read_mV(&c, &mv);
        //printf("[ TPS ] Ads voltage %d\n",mv);
    }
return mv;
}


/**
* @brief Wrapper function to read and display ADS voltage
*
* This is a test/debug function that reads the voltage from the ADS7138
* and prints it to the console. Currently reads once; the loop is set to
* iterate only once for testing purposes.
*/
void tps_path_wrapper(void){
    TPS_PATH = 0;
}

/* ═══════════════════════════════════════════════════════════════════════
* VSENSE FEEDBACK LINE TEST IMPLEMENTATION
* 
*  NEW FUNCTION ADDED HERE 
* 
* This function tests whether the VSENSE feedback line is properly connected
* by applying a fixed 6V voltage in 20 steps and verifying ADC readback.
* ═══════════════════════════════════════════════════════════════════════ */

/* VSENSE Test Configuration Constants */
#define VSENSE_TARGET_VOLTAGE_MV 6000 /**< Target voltage: 6V = 6000mV */
#define VSENSE_NUM_STEPS 20 /**< Number of voltage steps */
#define VSENSE_SETTLING_TIME_MS 20 /**< Settling time per step */
#define VSENSE_TOLERANCE_MV 200 /**< Tolerance: ±200mV */
#define VSENSE_MIN_VALID_READING_MV 10 /**< Minimum valid ADC reading */

/* Test result codes */
#define VSENSE_TEST_PASS 1 /**< Test passed  */
#define VSENSE_TEST_FAIL 2 /**< Test failed  */

/**
* @brief Helper function to calculate absolute difference
* @param a First value
* @param b Second value
* @return Absolute difference |a - b|
*/
static inline uint16_t vsense_abs_diff(uint16_t a, uint16_t b) {
    return (a > b) ? (a - b) : (b - a);
}

/**
* @brief Test VSENSE feedback line connectivity
* 
* Test procedure:
* 1. Ramps voltage from 0V to 6V in 20 steps (300mV per step)
* 2. Waits 20ms settling time after each step
* 3. Verifies TPS can set and read back the required voltage
* 4. Verifies ADS reads voltage within ±200mV tolerance
* 5. Detects disconnected feedback (ADS always < 100mV)
* 
* @return VSENSE_TEST_PASS (1) if feedback is connected,
* VSENSE_TEST_FAIL (2) if feedback is disconnected or error
*/
int vsense_test_feedback_line(void) {

    printf(" Target voltage: %u mV (%.3f V)\n", 
           VSENSE_TARGET_VOLTAGE_MV, VSENSE_TARGET_VOLTAGE_MV / 1000.0);
    printf(" Number of steps: %u\n", VSENSE_NUM_STEPS);
    printf(" Settling time per step: %u ms\n", VSENSE_SETTLING_TIME_MS);
    printf(" Final settling time: %u ms\n", VSENSE_SETTLING_TIME_MS);
    printf(" Tolerance: ±%u mV\n", VSENSE_TOLERANCE_MV);
    printf(" Min valid reading: %u mV\n\n", VSENSE_MIN_VALID_READING_MV);

    /* ═══════════════════════════════════════════════════════════════
     * STEP 1: Check if controller is initialized
     * ═══════════════════════════════════════════════════════════════ */
    if (!g_controller_initialized) {
        printf(" Please run ads_tps_controller_run() first\n\n");
        return VSENSE_TEST_FAIL;
    }

    /* ═══════════════════════════════════════════════════════════════
     * STEP 2: Check if TPS and ADS are available
     * ═══════════════════════════════════════════════════════════════ */
    if (c.tps_fd < 0) {
        printf("  ERROR: TPS device not available\n\n");
        return VSENSE_TEST_FAIL;
    }

    if (c.ads.fd < 0) {
        printf("  ERROR: ADS device not available\n\n");
        return VSENSE_TEST_FAIL;
    }

    /* ═══════════════════════════════════════════════════════════════
     * STEP 3: Enable REG_EN (Regulator Enable)
     * ═══════════════════════════════════════════════════════════════ */
    // printf("═══════════════════════════════════════════════════════════════════════\n");
    // printf(" HARDWARE INITIALIZATION\n");
    // printf("═══════════════════════════════════════════════════════════════════════\n\n");

    printf("Enabling REG_EN (GPIO Pin 12)...\n");
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_HIGH, GPIO_REG_EN_PIN);
    TPS_SEL_PATH = STATE_TRUE;
    usleep(5000); // 50ms stabilization delay
    /* ═══════════════════════════════════════════════════════════════
     * STEP 4: Enable TPS output
     * ═══════════════════════════════════════════════════════════════ */
    printf("Enabling TPS output...\n");
    if (tps_set_oe(c.tps_fd, STATE_ENABLED) != 0) {
        printf("  ERROR: Failed to enable TPS output\n\n");

        // Cleanup
        Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_REG_EN_PIN);
        TPS_SEL_PATH = STATE_FALSE;

        return VSENSE_TEST_FAIL;
    }

    /* ═══════════════════════════════════════════════════════════════
     * STEP 5: Enable IGN_ON (Ignition ON)
     * ═══════════════════════════════════════════════════════════════ */
    printf("Enabling IGN_ON (GPIO Pin 11)...\n");
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_HIGH, GPIO_IGN_ON_PIN);
    //IGN_ON = STATE_TRUE;
    usleep(5000); // 5ms stabilization delay

    /* ═══════════════════════════════════════════════════════════════
     * STEP 6: Ramp voltage in 20 steps (0V → 6V)
     * ═══════════════════════════════════════════════════════════════ */
    printf(" VOLTAGE RAMPING (0V → 6V in %u steps)\n", VSENSE_NUM_STEPS);
    uint16_t voltage_step_mv = VSENSE_TARGET_VOLTAGE_MV / VSENSE_NUM_STEPS;
    int ramp_failed = 0;

    for (uint8_t step = 1; step <= VSENSE_NUM_STEPS; step++) {
        /* Calculate target voltage for this step */
        uint16_t target_mv = voltage_step_mv * step;

        /* Ensure final step reaches exact target */
        if (step == VSENSE_NUM_STEPS) {
            target_mv = VSENSE_TARGET_VOLTAGE_MV;
        }

        /* Set voltage via TPS */
        double target_v = (double)target_mv / MILLIVOLTS_PER_VOLT;

        if (tps_set_vout(c.tps_fd, target_v) != 0) {
            printf("  ERROR: Failed to set TPS voltage at step %u (%u mV)\n", 
                   step, target_mv);
            ramp_failed = 1;
            break;
        }

        /* Wait for settling */
        usleep(VSENSE_SETTLING_TIME_MS * 1000);

        /* Print progress every 5 steps */
        if (step % 5 == 0 || step == VSENSE_NUM_STEPS) {
            printf(" Step %2u/%u: %5u mV applied\n", 
                   step, VSENSE_NUM_STEPS, target_mv);
        }
    }

    if (ramp_failed) {
        printf("\n  Voltage ramp FAILED\n\n");

        // Cleanup
        (void)tps_set_oe(c.tps_fd, STATE_DISABLED);
        Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_IGN_ON_PIN);
        //IGN_ON = STATE_FALSE;
        //Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_REG_EN_PIN);
        //TPS_SEL_PATH = STATE_FALSE;

        return VSENSE_TEST_FAIL;
    }

    printf("\n  Voltage ramp complete: %u mV applied\n", VSENSE_TARGET_VOLTAGE_MV);

    /* ═══════════════════════════════════════════════════════════════
     * STEP 7: Wait for final settling
     * ═══════════════════════════════════════════════════════════════ */
    printf("\nWaiting %u ms for final settling...\n", VSENSE_SETTLING_TIME_MS);
    usleep(VSENSE_SETTLING_TIME_MS * 1000);

    /* ═══════════════════════════════════════════════════════════════
     * STEP 8: Read ADS voltage (SINGLE VERIFICATION)
     * ═══════════════════════════════════════════════════════════════ */
    printf(" FINAL VOLTAGE VERIFICATION\n");

    int ads_readback_mv = 0;
    int test_result = VSENSE_TEST_PASS;

    printf("Reading ADS voltage...\n");

    if (adc_read_filtered(&c, &ads_readback_mv) != 0) {
        printf("  ADS read FAILED\n");
        test_result = VSENSE_TEST_FAIL;
    } else {
        printf("  ADS read successful: %d mV\n\n", ads_readback_mv);

        /* ───────────────────────────────────────────────────────────
         * Check 1: Disconnected feedback (ADS < 100mV)
         * ─────────────────────────────────────────────────────────── */
        if (ads_readback_mv < VSENSE_MIN_VALID_READING_MV) {
            printf("  CRITICAL: ADS voltage too low (%d mV)\n", ads_readback_mv);
            printf(" Expected: > %u mV\n", VSENSE_MIN_VALID_READING_MV);
            printf(" Diagnosis: VSENSE feedback line is likely DISCONNECTED\n");
            test_result = VSENSE_TEST_FAIL;
        } 
        /* ───────────────────────────────────────────────────────────
         * Check 2: Voltage tolerance (±200mV)
         * ─────────────────────────────────────────────────────────── */
        else {
            uint16_t error_mv = vsense_abs_diff((uint16_t)ads_readback_mv, 
                                                VSENSE_TARGET_VOLTAGE_MV);

            printf(" Target voltage: %u mV\n", VSENSE_TARGET_VOLTAGE_MV);
            printf(" ADS measured: %d mV\n", ads_readback_mv);
            printf(" Error: %u mV\n", error_mv);
            printf(" Tolerance: ±%u mV\n\n", VSENSE_TOLERANCE_MV);

            if (error_mv > VSENSE_TOLERANCE_MV) {
                printf("  FAILED: Voltage out of tolerance\n");
                printf(" Error %u mV exceeds ±%u mV limit\n", 
                       error_mv, VSENSE_TOLERANCE_MV);
                test_result = VSENSE_TEST_FAIL;
            } else {
                printf("  PASSED: Voltage within tolerance\n");
                printf(" Error %u mV is within ±%u mV limit\n", 
                       error_mv, VSENSE_TOLERANCE_MV);
            }
        }
    }

    /* ═══════════════════════════════════════════════════════════════
     * STEP 9: Cleanup - Disable all outputs
     * ═══════════════════════════════════════════════════════════════ */

    printf("Disabling TPS output...\n");
    (void)tps_set_oe(c.tps_fd, STATE_DISABLED);
    printf("TPS output disabled and Disabling IGN_ON (GPIO Pin 11)...\n");
    Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_IGN_ON_PIN);
    //IGN_ON = STATE_FALSE;
   // printf("  IGN_ON disabled\n\n");


    /* ═══════════════════════════════════════════════════════════════
     * STEP 10: Print final test results
     * ═══════════════════════════════════════════════════════════════ */

    if (test_result == VSENSE_TEST_PASS) {
        printf("Vsense Connected \n");
    } else {
        printf("Vsense Not connected \n");
    }
    printf("\nReturn Code: %d\n\n", test_result);

    return test_result;
}
/* ═══════════════════════════════════════════════════════════════════════
* END OF VSENSE TEST IMPLEMENTATION
* ═══════════════════════════════════════════════════════════════════════ */