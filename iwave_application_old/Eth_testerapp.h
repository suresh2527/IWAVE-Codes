/**
 * @file Eth_testerapp.h
 * @brief Top-level public API for the Ethernet tester application.
 *
 * @details
 * This header is the single include that application code needs. It re-exports
 * only the symbols needed by callers outside this library.
 *
 * **Architecture Overview:**
 * ```
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ tEth_Init() │
 * │ ├─ eth_transport_init() (DATA socket, port 5000) │
 * │ ├─ eth_health_transport_init() (HEALTH socket, port 5001) │
 * │ ├─ eth_rx_queue_init() (ring buffer) │
 * │ ├─ eth_tx_queue_init() (priority queues) │
 * │ ├─ eth_cmd_handler_init() (command state) │
 * │ ├─ eth_health_init() (health monitor) │
 * │ └─ Spawn threads: │
 * │ ├─ tx_sender_thread (TX queue → sendto) │
 * │ ├─ eth_rx_recv_thread (recvfrom → RX queue) │
 * │ ├─ eth_health_recv_thread (health recvfrom → RX queue) │
 * │ ├─ eth_cmd_worker_thread (RX queue → dispatch) │
 * │ └─ health_monitor (periodic telemetry) │
 * └─────────────────────────────────────────────────────────────────┘
 * ```
 *
 * **Threading Model:**
 * - **RX threads** (2): Tight recvfrom() loops, no processing
 * - **Worker thread** (1): Pops RX queue, dispatches command handlers
 * - **TX thread** (1): Drains TX queues, calls sendto()
 * - **Health thread** (1): Periodic telemetry (60s interval)
 *
 * **Module Dependencies:**
 * - eth_transport: Socket creation, bind, sendto/recvfrom wrappers
 * - eth_rx_queue: Ring buffer for decoupling RX from processing
 * - eth_tx_queue: Priority queues for response ordering
 * - eth_cmd_handler: Command dispatch and handler implementations
 * - eth_health: Periodic health telemetry
 *
 * @author [Santosh]
 * @date 2026-03-26
 * @version 2.4.26
 */

#ifndef APPLICATION_ETHHANDLER_ETH_TESTERAPP_H_
#define APPLICATION_ETHHANDLER_ETH_TESTERAPP_H_

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

/* Standard library */
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#include <stdbool.h>
#include <stdlib.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <net/if.h>
#include <time.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <ctype.h>
#include <pthread.h>
#include <inttypes.h>

/* BSP / application headers */
#include "can_sock.h"
#include "common.h"
#include "sharedlib.h"
#include "sd.h"
#include "sdcard.h"
#include "relay.h"
#include "adc.h"
#include "power_src_ipc.h"
#include "ethernet_app.h"
#include "vision_app.hpp"

/* Sub-modules (included here so callers only need one include) */
#include "eth_transport.h"
#include "eth_tx_queue.h"
#include "eth_rx_queue.h"
#include "eth_cmd_handler.h"
#include "eth_health.h"

/* ========================================================================= */
/* PROTOCOL CONSTANTS */
/* ========================================================================= */

/** @defgroup PROTOCOL_CONSTANTS Protocol Constants
 * @{
 */

/**
 * @brief Current ZU (Zynq UltraScale+) type.
 *
 * Defines the hardware variant for this build. Used by command handlers
 * to validate hardware-specific operations.
 */
#define CURRENT_ZU ZU_BASE

/**
 * @brief Functional Block ID position in command frame (byte offset).
 */
#define FUNCTIONAL_BLKIDPOS 0U

/**
 * @brief LED number position in OPERATELED command (byte offset).
 */
#define LEDNUM_POS 1U

/**
 * @brief LED status position in OPERATELED command (byte offset).
 */
#define LEDSTATUS_POS 2U

/**
 * @brief Maximum CAN data length (bytes).
 */
#define CAN_DATALEN_MAX 64U

/**
 * @brief Debug start address position in DATASTREAMING command (byte offset).
 */
#define DEBUG_STARTADDRESSPOS 5U

/**
 * @brief Debug data start position in DATASTREAMING command (byte offset).
 */
#define DEBUG_DATASTARTPOS 5U

/**
 * @brief Error code field size (bytes).
 */
#define ERRORCODE_SIZE 4U

/**
 * @brief OEM type start position in SET_OEM_MODULETYPE command (byte offset).
 */
#define OEMTYPE_STARTPOS 1U

/**
 * @brief Module type start position in SET_OEM_MODULETYPE command (byte offset).
 */
#define MODULETYPE_STARTPOS 6U

/**
 * @brief Date/time start position in SET_DATE_TIME command (byte offset).
 */
#define SET_DATE_TIME_STARTPOS 1U

/**
 * @brief Date/time field length (bytes).
 */
#define SET_DATE_TIME_LEN 7U

/**
 * @brief Maximum OEM type string length (bytes).
 */
#define ETH_OEMTYPE_MAXLEN 5U

/**
 * @brief Maximum module type string length (bytes).
 */
#define ETH_MODULETYPE_MAXLEN 8U

/**
 * @brief Positive response offset added to Functional Block ID.
 *
 * Example: READFWVERSION (0x01) → positive response (0x41)
 */
#define TESTERETH_POSITIVERESPCODE 0x40U

/**
 * @brief Negative response service ID (matches UDS NRC byte position).
 */
#define TESTERETH_NEGATIVERESPCODE 0x7FU

/**
 * @brief TRIGGERSEQ sub-command: Start execution.
 */
#define TESTERETH_STARTEXECUTION 0x01U

/**
 * @brief GIC positive response code.
 */
#define TESTERETH_GOLDENIMAGEPOSITIVERESPCODE 0x01U

/**
 * @brief TRIGGERSEQ sub-command: Stop execution.
 */
#define TESTER_ETH_STOPEXECUTION 0x03U

/**
 * @brief TRIGGERSEQ sub-command: Request test results.
 */
#define TESTERETH_REQTESTRESULTS 0x04U

/**
 * @brief Maximum line length for test result parsing (bytes).
 */
#define TESTERETH_MAXLINE 1024U

/**
 * @brief Maximum results per CAN frame (bytes).
 */
#define TESTERCAN_MAXRESULTSPERFRM (CAN_DATALEN_MAX - 2U)

/**
 * @brief Frame counter start value for multi-frame transfers.
 */
#define TESTERETH_FRMCTRSTARTVAL 0x20U

/**
 * @brief Frame counter end value for multi-frame transfers.
 */
#define TESTERETH_FRMCTRENDVAL 0x2FU

/**
 * @brief File size field length (bytes).
 */
#define TESTERETH_FILESIZEVARLEN 4U

/**
 * @brief File CRC field length (bytes).
 */
#define TESTERETH_FILECRCVARLEN 4U

/**
 * @brief File data offset in DOWNLOADFILETOSDCARD frame (byte offset).
 */
#define TESTERETH_FILEDATAOFFSET 0x02U

/**
 * @brief Maximum payload per result frame (minus NestId and counter bytes).
 */
#define TESTERETH_MAXBUFFSIZEPERFRM 1000U

#define ETH_ANNOUNCE_OPCODE   0x00u
#define ETH_FW_MAJOR          0x02u
#define ETH_FW_MINOR          0x04u
#define ETH_FW_PATCH          0x19u
/** @} */ /* PROTOCOL_CONSTANTS */

/* ========================================================================= */
/* ZU TYPE IDENTIFIERS */
/* ========================================================================= */

/** @defgroup ZU_TYPES ZU Type Identifiers
 * @{
 */

/**
 * @brief ZU Base (entry-level hardware).
 */
#define ZU_BASE 1U

/**
 * @brief ZU Medium (mid-range hardware).
 */
#define ZU_MEDIUM 2U

/**
 * @brief ZU High (high-end hardware).
 */
#define ZU_HIGH 3U

/**
 * @brief ZU Plus App (application-specific variant).
 */
#define ZU_PLUAPP 4U

/** @} */ /* ZU_TYPES */

/* ========================================================================= */
/* ENUMERATIONS */
/* ========================================================================= */

/**
 * @brief Functional Block ID enumeration.
 *
 * @details
 * Each value corresponds to the first byte of an incoming UDP datagram.
 * Gaps in the sequence are intentional (legacy / reserved IDs).
 *
 * **Command Categories:**
 * - **System Info:** READFWVERSION, GET_OEM_MODULETYPE, CHECK_DISK_SIZE
 * - **Hardware Control:** RELAYCONTROL, RELAYCONTROL_RT, OPERATELED, CAN_WAKEUP
 * - **Measurement:** MEASUREADC_VI, DATASTREAMING
 * - **File Operations:** SELECTFILETYPE, DOWNLOADFILETOSDCARD, ENDOFFILE, READBACKFILEFROMSDCARD
 * - **Test Execution:** LOADFILETYPE, TRIGGERSEQ, GIC, SANITY_TEST
 * - **Configuration:** SET_OEM_MODULETYPE, SET_DATE_TIME, SET_VOLTAGE
 * - **System Control:** SOFT_RESET, RESET_FIRMWARE
 * - **Retry Handling:** RETRY_FF_ACK, RETRY_SEQ_ACK
 */
typedef enum TesterEth_FunBlockID {
    TESTERETH_INIT = 0, /**< 0x00: Initialization (unused) */
    TESTERETH_READFWVERSION, /**< 0x01: Read firmware version */
    TESTERETH_RELAYCONTROL, /**< 0x02: Relay control (normal) */
    TESTERETH_MEASUREADC_VI, /**< 0x03: Measure ADC voltage/current */
    TESTERETH_DATASTREAMING, /**< 0x04: Stream memory data */
    TESTERETH_SET_OEM_MODULETYPE, /**< 0x05: Set OEM and module type */
    TESTERETH_GET_OEM_MODULETYPE, /**< 0x06: Get OEM and module type */
    TESTERETH_SELECTFILETYPE, /**< 0x07: Select file type for download */
    TESTERETH_DOWNLOADFILETOSDCARD, /**< 0x08: Download file chunk */
    TESTERETH_ENDOFFILE, /**< 0x09: End of file download */
    TESTERETH_READBACKFILEFROMSDCARD, /**< 0x0A: Read file from SD card */
    TESTERETH_LOADFILETYPE, /**< 0x0B: Load FF (functional file) */
    TESTERETH_OPERATELED, /**< 0x0C: Operate LED (no-op) */
    TESTERETH_TRIGGERSEQ, /**< 0x0D: Trigger sequence execution */
    TESTERETH_SET_DATE_TIME, /**< 0x0E: Set system date/time */
    TESTERETH_CHECK_DISK_SIZE, /**< 0x0F: Check disk size */
    TESTERETH_SOFT_RESET, /**< 0x10: Soft reset (reboot/shutdown) */
    TESTERETH_REQ_BOARD_DATA, /**< 0x11: Request board data (reserved) */
    TESTERETH_COMPLETED_DATA, /**< 0x12: Completed data (reserved) */
    TESTERETH_CAN_WAKEUP, /**< 0x13: CAN wake-up control */
    TESTERETH_GIC, /**< 0x14: Golden Image Check */
    TESTERETH_RELAY_CAN_CONTROL,       /* 0x15 */
    TESTERETH_SANITY_TEST, /**< 0x16: Sanity test execution */
    TESTERETH_SET_VOLTAGE, /**< 0x17: Set power supply voltage */
    TESTERETH_RESET_FIRMWARE, /**< 0x18: Reset firmware state */
	TESTERETH_ETH_RESET,               /* 0X19 */
    TESTERETH_RETRY_FF_ACK = 0x4B, /**< 0x4B: FF retry acknowledgment */
    TESTERETH_RETRY_SEQ_ACK = 0x4D, /**< 0x4D: SEQ retry acknowledgment */
    TESTERETH_HEALTH_ACK = 0x60,
    TESTERETH_MAXFUNBLKID /**< Array bound (not a valid command) */
} TesterEth_FunBlockID;

/**
 * @brief Error code enumeration.
 *
 * @details
 * Values are used as indices into the error-string table in eth_cmd_handler.c.
 * TESTERETH_MAX defines the table size — always keep it as the last entry.
 *
 * **Error Categories:**
 * - **Hardware:** WRONGZU, NOCARD, SDANOTMOUNTED
 * - **Configuration:** FOLDERPATHNOTSET, CHECK_DATETIME, CHECK_DISKSIZE
 * - **File Operations:** NOFOLDER, NOFILE, WRONGFILETYPE, NOFRAMESRECEIVED, WRITEFAILED, READFAILED
 * - **Execution:** ALREADYEXECUTING, EXECUTIONFAILED, NOTESTRESULTS
 * - **Protocol:** COUNTERMISMATCH, COMMANDNOTSUPPORTED, VOLCANO_RSPNS_NOTRCVD
 * - **System:** SOFTRESET_FAILED, WRONG_RESET_CALL
 */
typedef enum TesterETH_ErrorCodes {
    TESTERETH_NOERR = 0, /**< 0: No error */
    TESTERETH_WRONGZU, /**< 1: Wrong ZU type */
    TESTERETH_NOCARD, /**< 2: SD card not detected */
    TESTERETH_FOLDERPATHNOTSET, /**< 3: Folder path not set (OEM/module missing) */
    TESTERETH_NOFOLDER, /**< 4: Folder not found */
    TESTERETH_NOFILE, /**< 5: File not found */
    TESTERETH_WRONGFILETYPE, /**< 6: Wrong file type selected */
    TESTERETH_NOFRAMESRECEIVED, /**< 7: No frames received (download timeout) */
    TESTERETH_WRITEFAILED, /**< 8: File write failed */
    TESTERETH_READFAILED, /**< 9: File read failed */
    TESTERETH_CHECKFILETYPEANDFOLDERPATH, /**< 10: Check file type and folder path */
    TESTERETH_CHECK_DATETIME, /**< 11: Date/time not set */
    TESTERETH_CHECK_DISKSIZE, /**< 12: Disk size check failed */
    TESTERETH_ALREADYEXECUTING, /**< 13: Test already executing */
    TESTERETH_COUNTERMISMATCH, /**< 14: Frame counter mismatch */
    TESTERETH_NOTESTRESULTS, /**< 15: No test results available */
    TESTERETH_EXECUTIONFAILED, /**< 16: Test execution failed */
    TESTERETH_COMMANDNOTSUPPORTED, /**< 17: Command not supported */
    TESTERETH_SDANOTMOUNTED, /**< 18: /dev/sda not mounted */
    TESTERETH_SOFTRESET_FAILED, /**< 19: Soft reset failed */
    TESTERETH_VOLCANO_RSPNS_NOTRCVD, /**< 20: Volcano response not received */
    TESTERETH_WRONG_RESET_CALL, /**< 21: Wrong reset sub-type */
	TESTERETH_ETH_RESET_SYSTEMCALL_FAILED, /* 22 */
    TESTERETH_SOCID_RELAYNO_NOTSUPPORTED, /**< 23: SoC_ID or Relay_no out of range */
    TESTERETH_VSENSE_NOT_CONNECTED, /**< 24: Vsense not connected */
	TESTERETH_FF_ITR_NOT_MATCHING,
    TESTERETH_SEQ_ITR_NOT_MATCHING,
    TESTERETH_MAX /**< 25: Array bound (not a valid error) */
} TesterETH_ErrorCodes;

/**
 * @brief Relay type enumeration.
 */
typedef enum RelayType {
    RELAYHDLR_DEFAULT = 0x00, /**< Default relay type */
    RELAYHDLR_LAMP = 0x4C, /**< Lamp relay ('L') */
    RELAYHDLR_POWER = 0x50, /**< Power relay ('P') */
} RelayType;

/**
 * @brief SoC type enumeration.
 */
typedef enum TypeofSOC {
    SOC_DEFAULT = 0x00, /**< Default SoC */
    SOC_MASTER_VIP_JUP = 0x01, /**< Master VIP Jupiter */
    SOC_SLAVE_VOLCANO = 0x02, /**< Slave Volcano */
} TypeofSOC;

/**
 * @brief Measurement type enumeration.
 */
typedef enum Measurement_type {
    VOLTAGE = 1, /**< Voltage measurement */
    CURRENT = 2, /**< Current measurement */
} Measurement_type;

/**
 * @brief Reset sub-type enumeration.
 */
typedef enum SubType_reset {
    TEST_STUCK_RESET = 1, /**< Reset test stuck state */
    XYLON_STOP, /**< Stop Xylon vector triggers */
    LOGS_XYLON_STOP, /**< Stop logs and Xylon */
} SubType_reset;

/**
 * @brief Reset Ethernet sub-type enumeration.
 */
typedef enum SubType_Eth_reset {
    ETH_RESET = 1,
    CAN_RESET,
    OTHERS,
} SubType_Eth_reset;

/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief Magna vision image counters.
 *
 * Tracks periodic and error image counts for two channels.
 */
typedef struct {
    uint32_t u32_perimagecnt_ch1; /**< Periodic image count (channel 1) */
    uint32_t u32_errimagecnt_ch1; /**< Error image count (channel 1) */
    uint32_t u32_perimagecnt_ch2; /**< Periodic image count (channel 2) */
    uint32_t u32_errimagecnt_ch2; /**< Error image count (channel 2) */
    uint32_t u32_errvideocnt_ch1; /**< Error video count (channel 1) */
    uint32_t u32_errvideocnt_ch2; /**< Error video count (channel 2) */
} magna_vision;

/**
 * @brief Image counters (single channel).
 *
 * Tracks periodic and error image counts for one channel.
 */
typedef struct {
    uint32_t u32_perimagecnt; /**< Periodic image count */
    uint32_t u32_errimagecnt; /**< Error image count */
} Img_count;

/* =========================================================================
/* ========================================================================= */
/* PUBLIC API */
/* ========================================================================= */

/**
 * @brief Initialize all sub-modules and spawn worker threads.
 *
 * @details
 * Call order:
 * 1. Read nest ID from hardware switch (gpio_read_nest_id)
 * 2. eth_transport_init() — opens and binds DATA UDP socket
 * 3. eth_health_transport_init() — opens and binds HEALTH UDP socket
 * 4. eth_rx_queue_init() — prepares RX ring buffer
 * 5. eth_tx_queue_init() — prepares TX priority queues
 * 6. eth_cmd_handler_init() — resets command-handler state
 * 7. eth_health_init() — prepares health-monitor condvar
 * 8. Spawn threads:
 * - tx_sender_thread (TX queue → sendto)
 * - eth_rx_recv_thread (recvfrom → RX queue)
 * - eth_health_recv_thread (health recvfrom → RX queue)
 * - eth_cmd_worker_thread (RX queue → dispatch)
 * - health_monitor (periodic telemetry)
 *
 * **Socket Allocation:**
 * - DATA socket: 10.0.0.<nest_id>:5000 (command/result traffic)
 * - HEALTH socket: 10.0.0.<nest_id>:5001 (telemetry traffic)
 *
 * **Thread Lifecycle:**
 * - All threads are detached (no pthread_join required)
 * - All threads run forever (infinite loops)
 * - Process exit terminates all threads
 *
 * **Error Handling:**
 * - Fatal errors (socket creation, thread spawn) call exit(EXIT_FAILURE)
 * - Non-fatal errors logged to stderr
 *
 * @pre BIND_IFACE set to valid interface name (e.g., "eth0")
 * @post All threads spawned and ready to process commands
 *
 * @note Call exactly once at application startup.
 */
void tEth_Init(void);

/**
/**
 * @brief Copy data from memory address to buffer.
 *
 * @details
 * Used by DATASTREAMING command to extract embedded variable values.
 * Casts 32-bit address to pointer (via uintptr_t for portability).
 *
 * **Safety:**
 * - No bounds checking (caller must ensure valid address range)
 * - No alignment checking (may fault on unaligned access)
 * - No MMU protection (may segfault on invalid address)
 *
 * @param Address Source memory address (32-bit)
 * @param u8_Buffer Destination buffer (must be at least u16_DataLen bytes)
 * @param u16_DataLen Number of bytes to copy
 *
 * @pre Address is valid and readable
 * @pre u8_Buffer has at least u16_DataLen bytes allocated
 * @post u8_Buffer contains u16_DataLen bytes from Address
 *
 * @warning No validation performed. Invalid address causes segfault.
 */
void TesterEth_CopyData(uint32_t Address, uint8_t *u8_Buffer,
                        uint16_t u16_DataLen);

/**
 * @brief Append test-result hex data to per-iteration results file.
 *
 * @details
 * Appends hex-formatted data to:
 * `/run/media/sda/<OEM>/<MODULE>/Test_Results/TR_<itr_no>.txt`
 *
 * **File Format:**
 * ```
 * 01 02 03 04 05 06 07 08 09 0A 0B 0C 0D 0E 0F 10
 * 11 12 13 14 15 16 17 18 19 1A 1B 1C 1D 1E 1F 20
 * ...
 * ```
 *
 * **Error Handling:**
 * - Folder creation failure: Logged to stderr, function returns
 * - File open failure: Logged to stderr, function returns
 * - Write failure: Silent (fclose flushes buffer)
 *
 * @param data Pointer to data buffer (must not be NULL)
 * @param dataSize Number of bytes to append
 *
 * @pre SD_GetFolderPath() returns valid path
 * @pre get_itr_no() returns current iteration number
 * @post Data appended to TR_<itr_no>.txt (or error logged)
 *
 * @note Thread-safe (fopen uses per-process file descriptor table).
 */
void append_hex_data_to_file(const uint8_t *data, size_t dataSize);

/**
 * @brief Check if /dev/sda is mounted.
 *
 * @details
 * Parses /proc/mounts to check if /dev/sda appears in mount table.
 *
 * **Implementation:**
 * - Opens /proc/mounts (read-only)
 * - Scans each line for "/dev/sda" prefix
 * - Returns true on first match
 *
 * **Error Handling:**
 * - /proc/mounts open failure: Logged to stderr, returns false
 *
 * @return true if /dev/sda is mounted, false otherwise
 *
 * @pre /proc filesystem mounted (Linux kernel)
 * @post No side effects
 *
 * @note Thread-safe (fopen uses per-process file descriptor table).
 */
bool is_sda_mounted(void);

/**
 * @brief Set FF retry acknowledgment flag.
 *
 * @details
 * Called by RETRY_FF_ACK command handler to signal that FF retry is acknowledged.
 * Flag is read by SD card module to resume FF execution.
 *
 * @param v true = retry acknowledged, false = clear flag
 *
 * @pre None
 * @post s_ff_retry_ack = v
 *
 * @note Thread-safe (volatile flag, single writer).
 */
void tEth_set_ff_retry_ack(bool v);

/**
 * @brief Set SEQ retry acknowledgment flag.
 *
 * @details
 * Called by RETRY_SEQ_ACK command handler to signal that SEQ retry is acknowledged.
 * Flag is read by SD card module to resume SEQ execution.
 *
 * @param v true = retry acknowledged, false = clear flag
 *
 * @pre None
 * @post s_seq_retry_ack = v
 *
 * @note Thread-safe (volatile flag, single writer).
 */
void tEth_set_seq_retry_ack(bool v);

/**
 * @brief Get FF retry acknowledgment flag.
 *
 * @details
 * Called by SD card module to check if FF retry is acknowledged.
 *
 * @return true if retry acknowledged, false otherwise
 *
 * @pre None
 * @post No side effects
 *
 * @note Thread-safe (volatile flag, single reader).
 */
bool tEth_get_ff_retry_ack(void);

/**
 * @brief Get SEQ retry acknowledgment flag.
 *
 * @details
 * Called by SD card module to check if SEQ retry is acknowledged.
 *
 * @return true if retry acknowledged, false otherwise
 *
 * @pre None
 * @post No side effects
 *
 * @note Thread-safe (volatile flag, single reader).
 */
bool tEth_get_seq_retry_ack(void);

/**
 * @brief Signal FF retry flags (called by SD card module).
 *
 * @details
 * Implementation must be provided by sdcard/retry module.
 * Signals that FF retry is needed (e.g., CRC mismatch, timeout).
 *
 * @pre None
 * @post FF retry flags set (implementation-defined)
 *
 * @note Declared here, defined in sdcard module.
 */
void sdcard_tEth_set_ff_flags(void);

/**
 * @brief Signal SEQ retry flags (called by SD card module).
 *
 * @details
 * Implementation must be provided by sdcard/retry module.
 * Signals that SEQ retry is needed (e.g., CRC mismatch, timeout).
 *
 * @pre None
 * @post SEQ retry flags set (implementation-defined)
 *
 * @note Declared here, defined in sdcard module.
 */
void sdcard_tEth_set_seq_flags(void);

/**
 * @brief Sleep for specified milliseconds.
 *
 * @details
 * Uses nanosleep() for sub-second precision. Interruptible by signals.
 *
 * @param milliseconds Sleep duration (milliseconds)
 *
 * @pre milliseconds >= 0
 * @post Thread sleeps for approximately milliseconds (may wake early on signal)
 *
 * @note Thread-safe (per-thread sleep).
 */
void tEth_AnnouncePresence(void);

/* Utility helpers */
void sleep_millis(long milliseconds);

/**
 * @brief Print current time with millisecond precision.
 *
 * @details
 * Prints to stdout in format: "Current time: YYYY-MM-DD HH:MM:SS.mmm"
 *
 * @pre None
 * @post Current time printed to stdout
 *
 * @note Thread-safe (localtime uses thread-local storage on modern glibc).
 */
void print_current_time_with_millis(void);

/**
 * @brief Print current time with millisecond precision.
 *
 * @details
 * Prints to stdout in format: "Current time: YYYY-MM-DD HH:MM:SS.mmm"
 *
 * @pre None
 * @post Current time printed to stdout
 *
 * @note Thread-safe (localtime uses thread-local storage on modern glibc).
 */
void function1(char *buffer, int *Bytes);
void stop_log(void);

#endif /* APPLICATION_ETHHANDLER_ETH_TESTERAPP_H_ */
