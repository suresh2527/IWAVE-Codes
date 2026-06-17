/**
 * @file relay.h
 * @brief Relay control interface for power supply and telltale management
 * @author [Author Name]
 * @date [Date]
 *
 * This module provides:
 * - Power supply relay control (IGN, SLEEP, VBAT, GND)
 * - Telltale relay control (TTL_1 through TTL_4)
 * - Thread-safe relay state management
 * - Integration with sleep state synchronization
 * - Multi-SoC support (VIP/Jupiter and Volcano)
 */

#ifndef RELAY_H_
#define RELAY_H_

// #ifdef __cplusplus
// extern "C" {
// #endif

/******************************************************************************
 * INCLUDES
 *****************************************************************************/
#include <stdint.h>
#include "gpio.h"

/******************************************************************************
 * CONSTANTS AND MACROS
 *****************************************************************************/

/** @defgroup Relay_Telltale_Numbers Telltale Relay Numbers
 * @{
 */
#define TTL_1_REL_NO 0x4 /**< Telltale 1 relay number */
#define TTL_2_REL_NO 0x5 /**< Telltale 2 relay number */
#define TTL_3_REL_NO 0x6 /**< Telltale 3 relay number */
#define TTL_4_REL_NO 0x7 /**< Telltale 4 relay number */
/** @} */

/** @defgroup Relay_PowerSupply_Numbers Power Supply Relay Numbers
 * @{
 */
#define IGN_REL_NO 0x0 /**< IGN (Ignition) relay number */
#define SLEEP_REL_NO 0x1 /**< Sleep mode relay number */
#define VBAT_REL_NO 0x2 /**< VBAT (Battery voltage) relay number */
#define GND_REL_NO 0x3 /**< Ground relay number */
/** @} */

/** @defgroup Relay_States Relay State Definitions
 * @{
 */
#define RELAY_ON 0x01 /**< Relay closed/energized state */
#define RELAY_OFF 0x00 /**< Relay open/de-energized state */
/** @} */

#define VOLTAGE_LIMIT 18500
/******************************************************************************
 * TYPE DEFINITIONS
 *****************************************************************************/

/**
 * @brief Relay operation result codes
 */
typedef enum {
    RELAY_SUCCESS = 0, /**< Operation successful */
    RELAY_ERROR_INVALID_NUM = -1, /**< Invalid relay number */
    RELAY_ERROR_INVALID_OP = -2, /**< Invalid operation */
    RELAY_ERROR_TIMEOUT = -3, /**< Operation timeout */
    RELAY_ERROR_COMM = -4 /**< Communication error */
} RelayStatus_e;

/******************************************************************************
 * FUNCTION PROTOTYPES - Initialization
 *****************************************************************************/

/**
 * @brief Initialize relay subsystem
 * @return 0 on success, negative error code on failure
 * @note Resets all relays to OFF state
 * @note Should be called once during system startup
 */
int32_t relay_init(void);

/******************************************************************************
 * FUNCTION PROTOTYPES - Relay Control
 *****************************************************************************/

/**
 * @brief Update relay state (ON/OFF)
 * @param u8_RelayNumber Relay number (see @ref Relay_PowerSupply_Numbers and @ref Relay_Telltale_Numbers)
 * @param u8_RelayOperation Relay operation (RELAY_ON or RELAY_OFF)
 * @return Current relay status on success, negative error code on failure
 * @note For IGN relay: Waits for sleep measurement completion before switching
 * @note For IGN relay: Closes diagnostic app when turning OFF
 * @note Updates global ADC IGN_ON flag for IGN relay
 * @warning Thread-safe: Uses sleep state synchronization for IGN relay
 */
int32_t UpdateRelayStatus(uint8_t u8_RelayNumber, uint8_t u8_RelayOperation);

/******************************************************************************
 * FUNCTION PROTOTYPES - Token Processing
 *****************************************************************************/

/**
 * @brief Process relay control token from SD card
 * @param u8_TokenBuffer Token buffer containing relay command
 * @param u16_BufferIndex Pointer to current buffer index (updated)
 * @note Token format: [SoC_ID],[Relay_Number],[Relay_Action]
 * @note Supports both VIP/Jupiter (local GPIO) and Volcano (UART) SoCs
 * @note Updates result buffer with operation status
 */
void RelayHdlr(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex);

/******************************************************************************
 * FUNCTION PROTOTYPES - Pattern Buffers
 *****************************************************************************/

/**
 * @brief Get power supply relay pattern buffer
 * @return Pointer to power supply relay pattern array (4 bytes)
 * @note Array contains: [IGN_REL_NO, SLEEP_REL_NO, VBAT_REL_NO, GND_REL_NO]
 */
uint8_t* GetPowerSupplyRelayPatternBuff(void);

/**
 * @brief Get telltale relay pattern buffer
 * @return Pointer to telltale relay pattern array (4 bytes)
 * @note Array contains: [TTL_1_REL_NO, TTL_2_REL_NO, TTL_3_REL_NO, TTL_4_REL_NO]
 */
uint8_t* GetTelltalesRelayPatternBuff(void);

// #ifdef __cplusplus
// }
// #endif

#endif /* RELAY_H_ */