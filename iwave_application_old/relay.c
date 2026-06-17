/**
 * @file relay.c
 * @brief Relay control implementation for power supply and telltale management
 * @author [Author Name]
 * @date [Date]
 *
 * Implementation details:
 * - GPIO-based relay control for VIP/Jupiter SoC
 * - UART-based relay control for Volcano SoC
 * - Sleep state synchronization for IGN relay
 * - Diagnostic app lifecycle management
 * - Thread-safe operation with mutex/condition variables
 */

/******************************************************************************
 * INCLUDES
 *****************************************************************************/
#include "Eth_testerapp.h"
#include "relay.h"
#include "uart.h"
#include "ethernet_app.h"
#include "diag_app.h"
#include "vision_app.hpp"

 #if 0
 #include "relay.h"
#include "Eth_testerapp.h"
#include "uart.h"
#include "adc.h"
#include "ethernet_app.h"
#include "diag_app.h"
#include "vision_app.hpp"
#include <stdio.h>
#include <unistd.h>
#include <pthread.h>
#endif

/******************************************************************************
 * EXTERNAL VARIABLES
 *****************************************************************************/
extern diag_app_ctx_t diag_ctx; /**< Diagnostic application context */

/******************************************************************************
 * PRIVATE GLOBAL VARIABLES
 *****************************************************************************/

/**
 * @brief Telltale relay pattern array
 * @note Contains relay numbers for 4 telltale channels
 */
static uint8_t u8_TelltalesRelayPattern[4] = {
    TTL_1_REL_NO,
    TTL_2_REL_NO,
    TTL_3_REL_NO,
    TTL_4_REL_NO
};

/**
 * @brief Power supply relay pattern array
 * @note Contains relay numbers for power supply channels
 */
static uint8_t u8_PowerSupplyRelayPattern[4] = {
    IGN_REL_NO,
    SLEEP_REL_NO,
    VBAT_REL_NO,
    GND_REL_NO
};

/**
 * @brief Current relay status register
 * @note Tracks the last commanded relay state
 */
static uint8_t u8_Relay_status = 0;

/**
 * @brief Power cycle diagnostic flag
 * @note Tracks IGN relay state for diagnostic purposes
 */
uint8_t power_cycle_diag = true;

/**
 * @brief Power cycle flag
 * @note General power cycle tracking flag
 */
uint8_t power_cycle = true;
uint64_t DIAG_FIN_TIMEOUT; /**< Diagnostic finalization timeout (µs) */

/******************************************************************************
 * PUBLIC FUNCTION IMPLEMENTATIONS - Initialization
 *****************************************************************************/

/**
 * @brief Initialize relay subsystem
 * @return 0 on success
 * @note Resets all relays to OFF state (0x00)
 * @note Initializes global relay status tracking
 */
int32_t relay_init(void) {
    int32_t status = 0;
    const uint8_t u8_init_data = 0x00;

    // Reset global relay status register
    u8_Relay_status = u8_init_data;

    return status;
}

/******************************************************************************
 * PUBLIC FUNCTION IMPLEMENTATIONS - Relay Control
 *****************************************************************************/

/**
 * @brief Update relay state (ON/OFF)
 * @param u8_RelayNumber Relay number (IGN_REL_NO, SLEEP_REL_NO, etc.)
 * @param u8_RelayOperation Relay operation (RELAY_ON=1, RELAY_OFF=0)
 * @return Current relay status on success, negative error code on failure
 *
 * @details
 * **IGN Relay (IGN_REL_NO):**
 * - Closes diagnostic app when turning OFF
 * - Waits for sleep measurement completion (thread-safe)
 * - Controls GPIO pin 11 (IGN_SW_EN)
 * - Updates ADC IGN_ON global flag
 *
 * **SLEEP Relay (SLEEP_REL_NO):**
 * - Controls GPIO pins 6 and 7 simultaneously
 *
 * @note Thread-safe for IGN relay using sleep state mutex/condvar
 * @warning Blocks if sleep measurement is active (IGN relay only)
 */
int32_t UpdateRelayStatus(uint8_t u8_RelayNumber, uint8_t u8_RelayOperation) {
    int32_t status = 0x00;

    switch (u8_RelayNumber) {
        case IGN_REL_NO: {
            // Update diagnostic power cycle flag
            power_cycle_diag = u8_RelayOperation;

            // Close diagnostic app when turning IGN OFF
            if (u8_RelayOperation == false) {
                diag_app_close(&diag_ctx);
            }

            // Wait for diagnostic finalization
            /*
            * TODO This delay will be used during gracefull tcp shutdown
            */
            //usleep(DIAG_FIN_TIMEOUT); 

            // Get sleep state synchronization objects
            pthread_mutex_t* lock = sleep_state_get_lock();
            pthread_cond_t* cond = sleep_state_get_cond();

            if (!lock || !cond) {
                fprintf(stderr, "ERROR: sleep_state not initialized\n");
                return -1;
            }

            pthread_mutex_lock(lock);

            // Wait while sleep measurement is active (prevents interference)
            while (sleep_state_is_active_locked()) {
                printf("Waiting for sleep measurement to complete...\n");
                pthread_cond_wait(cond, lock);
            }

            if((ADC_Measure_Voltage(0)) < VOLTAGE_LIMIT)
            {
                //printf("[relay] voltage %u\n",ADC_Measure_Voltage(0));
                // Control IGN switch GPIO
                Gpio_SetPinValue(OUT_CHIP, u8_RelayOperation, e_Gpio_Posn_11);
                // Update ADC global flag
                adc_set_ign_on(u8_RelayOperation);
            }
            else
            {
                Gpio_SetPinValue(OUT_CHIP, 0, e_Gpio_Posn_11);
                // Update ADC global flag
                adc_set_ign_on(false);
                printf("[Relay] Voltage Exceeds 18V, Turning OFF the IGN Switch \n");
            }

            pthread_mutex_unlock(lock);
            break;
        }

        case SLEEP_REL_NO: {
            /**
             * Check the relay number, ideally sleep relay whould not be called from token or command, 
             * It is part of sleep measurement Token 5
             * 
             */

            //Gpio_SetPinValue(OUT_CHIP, u8_RelayOperation, e_Gpio_Posn_7);
            //Gpio_SetPinValue(OUT_CHIP, u8_RelayOperation, e_Gpio_Posn_6);
            break;
        }

        case VBAT_REL_NO:
        case GND_REL_NO:
            // Reserved for future implementation
            printf("INFO: Relay %d operation %d (not implemented)\n",
                   u8_RelayNumber, u8_RelayOperation);
            break;

        default:
            printf("ERROR: Unknown relay number %d, operation %d\n",
                   u8_RelayNumber, u8_RelayOperation);
            return -1;
    }

    // Update global status register
    u8_Relay_status = u8_RelayOperation;
    status = u8_Relay_status;

    return status;
}

/******************************************************************************
 * PUBLIC FUNCTION IMPLEMENTATIONS - Token Processing
 *****************************************************************************/

/**
 * @brief Process relay control token from SD card
 * @param u8_TokenBuffer Token buffer containing relay command
 * @param u16_BufferIndex Pointer to current buffer index (updated)
 *
 * @details
 * **Token Format:**
 * ```
 * [SoC_ID],[Relay_Number],[Relay_Action]
 * ```
 *
 * **SoC Types:**
 * - SOC_MASTER_VIP_JUP: Local GPIO control
 * - SOC_SLAVE_VOLCANO: UART-based control
 *
 * **Result Format:**
 * - Success: [POSITIVE_RESPONSE][Length][SoC_ID][Relay_Num][Relay_Action]
 * - Failure: [NEGATIVE_RESPONSE][Length][Error_Code]
 *
 * @note Updates global result buffer via SDCard_GetTestResultBuff()
 */
void RelayHdlr(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex) {
    uint8_t* u8_TempResultBuff;
    uint16_t* u16_TempResultBuffIndex;
    ResultFormat_Length st_TestData;
    TypeofSOC e_RlySocId = SOC_DEFAULT;
    uint16_t u16_LocalBuffCnt = 0;
    uint32_t u32_DataLen = 0;
    int32_t status = 0;
    uint8_t u8_RelayNum = 0;
    uint8_t u8_RelayAction = 0;

    // Get result buffer pointers
    u8_TempResultBuff = SDCard_GetTestResultBuff();
    u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    // Skip token identifier (2 bytes)
    *u16_BufferIndex += 2;
    u16_LocalBuffCnt = *u16_BufferIndex;

    // Calculate token data length
    while (u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE) {
        ++u32_DataLen;
        u16_LocalBuffCnt++;
    }
    u16_LocalBuffCnt = *u16_BufferIndex;

    // Extract SoC ID
    e_RlySocId = (TypeofSOC)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    // Extract relay number
    u8_RelayNum = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    // Extract relay action (ON/OFF)
    u8_RelayAction = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

    // Process based on SoC type
    switch (e_RlySocId) {
        case SOC_MASTER_VIP_JUP: {
            // Local GPIO control
            status = UpdateRelayStatus(u8_RelayNum, u8_RelayAction);
            break;
        }

        case SOC_SLAVE_VOLCANO: {
            // UART-based control for Volcano SoC
            printf("INFO: Volcano relay control - Num: %d, Action: %d\n",
                   u8_RelayNum, u8_RelayAction);
            status = uart_tx_rx(u8_RelayNum, u8_RelayAction, DIO_OP);
            break;
        }

        default:
            printf("ERROR: Unknown SoC ID: %d\n", e_RlySocId);
            status = -1;
            break;
    }

    // Validate buffer index
    if ((*u16_BufferIndex + u32_DataLen) == u16_LocalBuffCnt) {
        *u16_BufferIndex = u16_LocalBuffCnt;

        // Prepare positive response
        SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 3);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

        if (e_RlySocId == SOC_MASTER_VIP_JUP) {
            // VIP/Jupiter response
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = e_RlySocId;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = u8_RelayNum;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = u8_RelayAction;
        } else if (e_RlySocId == SOC_SLAVE_VOLCANO) {
            // Volcano response
            printf("INFO: Volcano relay response processing\n");
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = e_RlySocId;

            if (status == e_waitforVolcanoresponse) {
                // Timeout waiting for Volcano response
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = TESTERETH_VOLCANO_RSPNS_NOTRCVD;
            } else if (status == e_responsercvd) {
                // Response received successfully
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = u8_RelayNum;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = u8_RelayAction;
            }
        }
    } else {
        // Buffer index mismatch - negative response
        printf("ERROR: Relay handler buffer index mismatch\n");
        *u16_BufferIndex += u32_DataLen;

        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 2);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = TESTER_NEGATIVERESPONSE;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_RELAY_UPDATEFAIL;
    }
}

/******************************************************************************
 * PUBLIC FUNCTION IMPLEMENTATIONS - Pattern Buffers
 *****************************************************************************/

/**
 * @brief Get power supply relay pattern buffer
 * @return Pointer to power supply relay pattern array (4 bytes)
 * @note Array format: [IGN_REL_NO, SLEEP_REL_NO, VBAT_REL_NO, GND_REL_NO]
 * @warning Do not modify returned buffer directly
 */
uint8_t* GetPowerSupplyRelayPatternBuff(void) {
    return &u8_PowerSupplyRelayPattern[0];
}

/**
 * @brief Get telltale relay pattern buffer
 * @return Pointer to telltale relay pattern array (4 bytes)
 * @note Array format: [TTL_1_REL_NO, TTL_2_REL_NO, TTL_3_REL_NO, TTL_4_REL_NO]
 * @warning Do not modify returned buffer directly
 */
uint8_t* GetTelltalesRelayPatternBuff(void) {
    return &u8_TelltalesRelayPattern[0];
}

/******************************************************************************
 * END OF FILE
 *****************************************************************************/