/**
 * @file eth_cmd_handler.c
 * @brief Command dispatcher and per-command handler implementations.
 *
 * @details
 * This file contains:
 * - Main dispatcher (eth_cmd_dispatch)
 * - Worker thread (eth_cmd_worker_thread)
 * - Individual handler functions (one per Functional Block ID)
 * - Response helpers (positive/negative response formatting)
 * - Result-frame streaming logic (multi-frame burst transmission)
 *
 * **Flow Architecture:**
 * ```
 * eth_cmd_worker_thread()
 * └─ eth_rx_queue_pop() (blocks when idle)
 * └─ eth_cmd_dispatch() (selects handler by FunBlkID)
 * └─ handle_<CMD>() (one function per command)
 * └─ tx_queue_push() (queues response for TX thread)
 * ```
 *
 * **Handler Naming Convention:**
 * - Static functions: `handle_<command_name>(cmd_ctx_t *ctx)`
 * - Example: `handle_readfwversion()`, `handle_relaycontrol()`
 *
 * **Error Handling:**
 * - All errors return negative responses (NRC format)
 * - Error strings defined in k_err_strings[] table
 * - Handlers NEVER call exit() or abort()
 *
 * @author [Santosh]
 * @date 2026-03-26
 * @version 2.4.26
 */

/**
 * @file  eth_cmd_handler.c
 * @brief Command dispatcher and all per-command handler functions.
 *
 * Flow Architecture:
 *   eth_cmd_worker_thread()
 *     └─ loops on eth_rx_queue_pop()          (blocks when idle)
 *          └─ eth_cmd_dispatch()              (selects handler by FunBlkID)
 *               └─ eth_cmd_<NAME>()           (one function per command)
 *                    └─ tx_queue_push()       (queues response for TX thread)
 *
 * Rules for handler functions:
 *  1. Never call Eth_Write() or sendto() directly.
 *  2. Never call recvfrom() — all input arrives via cmd_ctx_t.
 *  3. May call SD, UART, ADC, relay, GPIO APIs (slow I/O is fine here).
 *  4. Write response bytes into ctx->resp_buf / ctx->resp_len.
 *  5. Set ctx->push_immediate = true for time-critical ACKs.
 */


 /* ========================================================================= */
 /* INCLUDES */
 /* ========================================================================= */

#include "eth_cmd_handler.h"
#include "eth_rx_queue.h"
#include "eth_tx_queue.h"
#include "eth_transport.h"
#include "eth_health.h"
#include "Eth_testerapp.h"
#include "dut_can.h"
#include "tpscalibration.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <errno.h>
#include <inttypes.h>
#include <time.h>
#include <pthread.h>


/* GPIO states */
#define GPIO_STATE_HIGH 1 /* GPIO high level */
#define GPIO_STATE_LOW 0
#define GPIO_IGN_ON_PIN (e_Gpio_Posn_11)
#define GPIO_REG_EN_PIN (e_Gpio_Posn_12) /* Regulator enable pin */
/* -------------------------------------------------------------------------
 * External symbols (other modules / BSP)
 * ------------------------------------------------------------------------- */

// TODO: Remove all externs
extern uint8_t          u8_NestId;
extern uint16_t         u16_CountNumberofTokens;
extern uint8_t          u8_ff_completed;
extern uint8_t          u8_gi_seq_completed;
extern uint8_t          u8_vecshowflag;
extern CurrentMonitor   mon;
extern ADCLogger        logger;
extern bool             Reset_flag;
extern uint8_t          canwakeup;
extern char            *BIND_IFACE;
extern SubType_reset    e_SubType_reset;
uint8_t voltage_source = 0x00;
static uint16_t s_last_voltage_mV = 0xFFFF; /* Invalid initial value */
extern ctrl_t c; 

/* uds_ctx is defined in Eth_testerapp.c — must be declared extern
 * here so that handle_triggerseq() can call intersoc_timestamp(&uds_ctx).
 * Without this declaration the compiler cannot resolve the symbol and the
 * translation unit fails to compile. */
extern volcano_ctx      uds_ctx;

/**
 * @brief Error message lookup table (indexed by TesterETH_ErrorCodes).
 *
 * @details
 * Must match TesterETH_ErrorCodes enum 1-to-1.
 * Used by cmd_write_neg_response() to append human-readable error text.
 *
 * **Format:** "N-Description" where N is the error code.
 */
static const char * const k_err_strings[TESTERETH_MAX] = {
    [TESTERETH_NOERR]                       = "0-No error in packet",
    [TESTERETH_WRONGZU]                     = "1-Selected wrong ZU type",
    [TESTERETH_NOCARD]                      = "2-SD card missing or not working",
    [TESTERETH_FOLDERPATHNOTSET]            = "3-Folder path not set",
    [TESTERETH_NOFOLDER]                    = "4-Input folder not found in SD card",
    [TESTERETH_NOFILE]                      = "5-Input File not found in SD card",
    [TESTERETH_WRONGFILETYPE]               = "6-Input file type is not supported",
    [TESTERETH_NOFRAMESRECEIVED]            = "7-No frames received to write in SD card",
    [TESTERETH_WRITEFAILED]                 = "8-SD card Write failed",
    [TESTERETH_READFAILED]                  = "9-SD card Read failed",
    [TESTERETH_CHECKFILETYPEANDFOLDERPATH]  = "10-Error either in folder path or in file type",
    [TESTERETH_CHECK_DATETIME]              = "11-Error in Set Date & Time",
    [TESTERETH_CHECK_DISKSIZE]              = "12-Error in Check SSD Size",
    [TESTERETH_ALREADYEXECUTING]            = "13-Current execution is not completed",
    [TESTERETH_COUNTERMISMATCH]             = "14-Expected and received counters are not matching",
    [TESTERETH_NOTESTRESULTS]               = "15-Test results are not available",
    [TESTERETH_EXECUTIONFAILED]             = "16-Test execution is failed",
    [TESTERETH_COMMANDNOTSUPPORTED]         = "17-Input command not supported",
    [TESTERETH_SDANOTMOUNTED]               = "18-SDA NOT MOUNTED",
    [TESTERETH_SOFTRESET_FAILED]            = "19-SOFT RESET FAILED",
    [TESTERETH_VOLCANO_RSPNS_NOTRCVD]       = "20-Volcano response not received",
    [TESTERETH_WRONG_RESET_CALL]            = "21-Wrong reset subtype called",
    [TESTERETH_ETH_RESET_SYSTEMCALL_FAILED] = "22-Wrong reset Ethernet called",
    [TESTERETH_SOCID_RELAYNO_NOTSUPPORTED]  = "23-SoC Id or Relay no out of range",
    [TESTERETH_VSENSE_NOT_CONNECTED]        = "24-Vsense not connected"
};

/* -------------------------------------------------------------------------
 * Module-private state
 * ------------------------------------------------------------------------- */

/** Sequence-file frame counters, shared across some command handlers. */
static uint8_t  s_frame_ctr      = TESTERETH_FRMCTRSTARTVAL;
static uint8_t  s_exp_frame_ctr  = TESTERETH_FRMCTRSTARTVAL;
static uint16_t s_frames_rcvd    = 0;
static uint16_t s_out_buf_size   = 0;

/** Previous functional block ID (needed by result-streaming logic). */
TesterEth_FunBlockID s_prev_blk_id = TESTERETH_INIT;

/** True while a file-readback or test-results transmission is pending. */
static bool s_data_requested = false;

/** Timestamp taken at STARTEXECUTION, read at REQTESTRESULTS. */
static uint64_t s_seq_start_ts = 0;

/** Cached power-supply state to detect redundant SET_VOLTAGE requests. */
static uint16_t s_last_applied_mV = 0;
static uint8_t  s_last_source     = 0;
static uint16_t req_mV = 0;
/*
 * The retry-ack flags are owned by Eth_testerapp.c and exposed via
 * tEth_set/get_ff_retry_ack() / tEth_set/get_seq_retry_ack().
 * Duplicate static variables here would shadow those functions — readers
 * calling tEth_get_ff_retry_ack() from Eth_testerapp.c would always see false
 * even after the handler set the local copy.  Removed. Use the accessors below.
 */
#define GPIO_STATE_LOW 0u
#define SOURCE_TPS  1u
#define ETH_HEALTH_PING_RESP 0x60
 /**
  * @brief Write positive response header into command context.
  *
  * @details
  * Appends [NestId | (FunBlkID + 0x40)] to ctx->resp_buf.
  * Handler should call this first, then append payload bytes.
  *
  * **Format:**
  * ```
  * Byte 0: u8_NestId
  * Byte 1: blk_id + CMD_POS_RESPONSE_OFFSET (0x40)
  * ```
  *
  * @param ctx Command context (resp_buf/resp_len modified)
  * @param blk_id Functional Block ID of current command
  *
  * @pre ctx != NULL
  * @pre ctx->resp_len + 2 <= ETH_DATALEN_MAX
  * @post ctx->resp_len incremented by 2
  */

/**
 * @brief Write negative response (NRC) into command context.
 *
 * @details
 * Format: [NestId | 0x7F | FunBlkID | opt_spl_data | error_string]
 *
 * The error string is looked up from k_err_strings[] table.
 * If err_code >= TESTERETH_MAX, defaults to TESTERETH_COMMANDNOTSUPPORTED.
 *
 * **Example:**
 * ```c
 * cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
 * 0, TESTERETH_ALREADYEXECUTING);
 * // Response: [NestId | 0x7F | 0x0B | "13-Current execution is not completed"]
 * ```
 *
 * @param ctx Command context (resp_buf/resp_len modified)
 * @param blk_id Functional Block ID
 * @param spl_data Optional extra byte (0 = omit from response)
 * @param err_code TesterETH_ErrorCodes value (index into k_err_strings[])
 *
 * @return Number of bytes appended to resp_buf
 *
 * @pre ctx != NULL
 * @post ctx->resp_len incremented by (3 or 4) + strlen(error_string)
 * @post Response logged to console
 */
void cmd_write_pos_header(cmd_ctx_t *ctx, uint8_t blk_id)
{
    ctx->resp_buf[ctx->resp_len++] = u8_NestId;
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(blk_id + TESTERETH_POSITIVERESPCODE);
}

/**
 * @brief Write negative response (NRC) into command context.
 *
 * @details
 * Format: [NestId | 0x7F | FunBlkID | opt_spl_data | error_string]
 *
 * The error string is looked up from k_err_strings[] table.
 * If err_code >= TESTERETH_MAX, defaults to TESTERETH_COMMANDNOTSUPPORTED.
 *
 * **Example:**
 * ```c
 * cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
 * 0, TESTERETH_ALREADYEXECUTING);
 * // Response: [NestId | 0x7F | 0x0B | "13-Current execution is not completed"]
 * ```
 *
 * @param ctx Command context (resp_buf/resp_len modified)
 * @param blk_id Functional Block ID
 * @param spl_data Optional extra byte (0 = omit from response)
 * @param err_code TesterETH_ErrorCodes value (index into k_err_strings[])
 *
 * @return Number of bytes appended to resp_buf
 *
 * @pre ctx != NULL
 * @post ctx->resp_len incremented by (3 or 4) + strlen(error_string)
 * @post Response logged to console
 */
uint16_t cmd_write_neg_response(cmd_ctx_t *ctx, uint8_t blk_id,
                                uint8_t spl_data, uint8_t err_code)
{
    if (err_code >= TESTERETH_MAX) err_code = TESTERETH_COMMANDNOTSUPPORTED;

    uint16_t added = 0;
    ctx->resp_buf[ctx->resp_len++] = u8_NestId;                 added++;
    ctx->resp_buf[ctx->resp_len++] = TESTERETH_NEGATIVERESPCODE; added++;
    ctx->resp_buf[ctx->resp_len++] = blk_id;                    added++;

    if (spl_data) {
        ctx->resp_buf[ctx->resp_len++] = spl_data;
        added++;
    }

    const char *estr = k_err_strings[err_code];
    if (!estr) estr = "Unknown error";
    size_t elen = strlen(estr);
    if (elen > (ETH_DATALEN_MAX - ctx->resp_len - 1))
        elen = ETH_DATALEN_MAX - ctx->resp_len - 1;

    memcpy(&ctx->resp_buf[ctx->resp_len], estr, elen);
    ctx->resp_len += (uint16_t)elen;
    added         += (uint16_t)elen;

    printf("[cmd] NEG resp blk=0x%02X err=%u (%s)\n", blk_id, err_code, estr);
    return added;
}

/* -------------------------------------------------------------------------
 * Individual command handlers
 * (Each function fills ctx->resp_buf / ctx->resp_len)
 * ------------------------------------------------------------------------- */

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_READFWVERSION (0x01) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Read firmware version.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x01)
 * Byte 1: ZU type (must match CURRENT_ZU)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * Byte 0: NestId
 * Byte 1: 0x41 (0x01 + 0x40)
 * Byte 2: Month (0x03)
 * Byte 3: Day (0x17)
 * Byte 4: Year (0x1A)
 * Byte 5: Major release (0x02)
 * Byte 6: Feature flags (0x04)
 * Byte 7: Bug-fix level (0x1A)
 * ```
 *
 * **Response Format (Negative):**
 * ```
 * [NestId | 0x7F | 0x01 | ZU_type | "1-Selected wrong ZU type"]
 * ```
 *
 * @param ctx Command context
 */
static void handle_readfwversion(cmd_ctx_t *ctx)
{
    if (ctx->in_buf[ctx->in_idx] != CURRENT_ZU) {
        cmd_write_neg_response(ctx, TESTERETH_READFWVERSION,
                               ctx->in_buf[1], TESTERETH_WRONGZU);
        return;
    }
    cmd_write_pos_header(ctx, TESTERETH_READFWVERSION);
    ctx->resp_buf[ctx->resp_len++] = 0x06;  /* Month */
    ctx->resp_buf[ctx->resp_len++] = 0x0F;  /* Day */
    ctx->resp_buf[ctx->resp_len++] = 0x1A;  /* Year */
    ctx->resp_buf[ctx->resp_len++] = 0x02;  /* Major release */
    ctx->resp_buf[ctx->resp_len++] = 0x05;  /* Feature flags */
    ctx->resp_buf[ctx->resp_len++] = 0x1D;  /* Bug-fix level */
    printf("[cmd] READFWVERSION OK\n");
}

/**
 * @brief Measure ADC voltage or current (Ethernet command handler).
 *
 * @details
 * **MODIFIED in v2.5.0:** Now uses adc_measure_common() for unified logic.
 *
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x03)
 * Byte 1: SOC type (1=Jupiter/VIP, 2=Volcano)
 * Byte 2: Measurement parameter (0=Voltage, 1=Current)
 * Byte 3: Line number (1-based)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x43 | Measured_Value (4 bytes, big-endian, signed)]
 * ```
 *
 * **Response Format (Negative):**
 * ```
 * [NestId | 0x7F | 0x03 | Error_Code]
 * ```
 *
 * **Units:**
 * - Voltage: millivolts (mV)
 * - Run current: milliamps (mA)
 * - Sleep current: microamps (µA)
 *
 * **Error Codes:**
 * - 0x01: Invalid SOC type
 * - 0x02: Invalid measurement parameter
 * - 0x03: Invalid line number
 * - 0x04: Ignition off (voltage unavailable)
 * - 0x05: Wake-up off (current unavailable)
 * - 0x06: UART communication failed
 * - 0x07: Sleep state init failed
 *
 * @param ctx Command context
 */
static void handle_measureadc(cmd_ctx_t* ctx)
{
    /* ═════════════════════════════════════════════════════════════════
     * Parse request parameters
     * ═════════════════════════════════════════════════════════════════ */

    uint8_t soc_type = ctx->in_buf[ctx->in_idx++];
    uint8_t meas_param = ctx->in_buf[ctx->in_idx++];
    uint8_t line = ctx->in_buf[ctx->in_idx++];

    /* ═════════════════════════════════════════════════════════════════
     * Perform measurement using common function (NEW in v2.5.0)
     * ═════════════════════════════════════════════════════════════════ */

    adc_result_t result = adc_measure_common(soc_type, meas_param, line);

    /* ═════════════════════════════════════════════════════════════════
     * Handle errors (send negative response)
     * ═════════════════════════════════════════════════════════════════ */

    if (result.status != ADC_RESULT_SUCCESS) {
        /* Map internal error codes to protocol error codes */
        uint8_t error_code;
        switch (result.status) {
        case ADC_RESULT_INVALID_SOC: error_code = 0x01; break;
        case ADC_RESULT_INVALID_PARAM: error_code = 0x02; break;
        case ADC_RESULT_INVALID_LINE: error_code = 0x03; break;
        case ADC_RESULT_IGN_OFF: error_code = 0x04; break;
        case ADC_RESULT_WAKE_OFF: error_code = 0x05; break;
        case ADC_RESULT_UART_FAIL: error_code = 0x06; break;
        case ADC_RESULT_SLEEP_INIT_FAIL: error_code = 0x07; break;
        default: error_code = 0xFF; break;
        }

        cmd_write_neg_response(ctx, TESTERETH_MEASUREADC_VI, 0, error_code);
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Send positive response with measured value
     * ═════════════════════════════════════════════════════════════════ */

    cmd_write_pos_header(ctx, TESTERETH_MEASUREADC_VI);

    /* Write 4-byte big-endian value */
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)((result.value >> 24) & 0xFF);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)((result.value >> 16) & 0xFF);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)((result.value >> 8) & 0xFF);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(result.value & 0xFF);
}


/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_DATASTREAMING (0x04) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Stream memory contents (debug/diagnostic).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x04)
 * Byte 1: ZU ID (must match CURRENT_ZU)
 * Byte 2: ZU core (unused)
 * Byte 3-4: Copy length (big-endian, uint16_t)
 * Byte 5-8: Start address (big-endian, uint32_t)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x44 | ZU_ID | ZU_Core | Copy_Len (2 bytes) | Data (copy_len bytes)]
 * ```
 *
 * **Safety:**
 * - TesterEth_CopyData() must validate address range
 * - No bounds checking here (assumes safe implementation)
 *
 * @param ctx Command context
 */
static void handle_datastreaming(cmd_ctx_t *ctx)
{
    uint8_t zu_id   = ctx->in_buf[ctx->in_idx++];
    uint8_t zu_core = ctx->in_buf[ctx->in_idx++];

    if (zu_id != CURRENT_ZU) {
        cmd_write_neg_response(ctx, TESTERETH_DATASTREAMING,
                               ctx->in_buf[1], TESTERETH_WRONGZU);
        return;
    }
    uint16_t copy_len = (uint16_t)((ctx->in_buf[ctx->in_idx] << 8) |
                                    ctx->in_buf[ctx->in_idx + 1]);
    ctx->in_idx += 2;

    uint32_t addr = SharedLib_CopyBuffToVar(
                        &ctx->in_buf[DEBUG_STARTADDRESSPOS], 4);

    cmd_write_pos_header(ctx, TESTERETH_DATASTREAMING);
    ctx->resp_buf[ctx->resp_len++] = zu_id;
    ctx->resp_buf[ctx->resp_len++] = zu_core;
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(copy_len >> 8);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(copy_len & 0xFF);

    TesterEth_CopyData(addr, &ctx->resp_buf[DEBUG_DATASTARTPOS], copy_len);
    ctx->resp_len += copy_len;
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_SET_OEM_MODULETYPE (0x05) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Set OEM type and module type (persistent storage).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x05)
 * Byte 1: (unused)
 * Byte 2..N: OEM type string (ETH_OEMTYPE_MAXLEN bytes)
 * Byte N+1..M: Module type string (ETH_MODULETYPE_MAXLEN bytes)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x45 | OEM_Type (ETH_OEMTYPE_MAXLEN) | Module_Type (ETH_MODULETYPE_MAXLEN)]
 * ```
 *
 * **Side Effects:**
 * - Resets iteration number (reset_itr_no)
 * - Writes to persistent storage (SD card)
 *
 * @param ctx Command context
 */
static void handle_set_oem(cmd_ctx_t *ctx)
{
    SD_SetOemModuleInfo(SD_OEMTYPEINFO,
                        &ctx->in_buf[OEMTYPE_STARTPOS],   ETH_OEMTYPE_MAXLEN);
    SD_SetOemModuleInfo(SD_MODULETYPEINFO,
                        &ctx->in_buf[MODULETYPE_STARTPOS], ETH_MODULETYPE_MAXLEN);
    reset_itr_no();

    cmd_write_pos_header(ctx, TESTERETH_SET_OEM_MODULETYPE);
    SD_GetOemModuleInfo(SD_OEMTYPEINFO,
                        &ctx->resp_buf[ctx->resp_len], ETH_OEMTYPE_MAXLEN);
    ctx->resp_len += ETH_OEMTYPE_MAXLEN;
    SD_GetOemModuleInfo(SD_MODULETYPEINFO,
                        &ctx->resp_buf[ctx->resp_len], ETH_MODULETYPE_MAXLEN);
    ctx->resp_len += ETH_MODULETYPE_MAXLEN;
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_GET_OEM_MODULETYPE (0x06) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Get OEM type and module type (from persistent storage).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x06)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x46 | OEM_Type (ETH_OEMTYPE_MAXLEN) | Module_Type (ETH_MODULETYPE_MAXLEN)]
 * ```
 *
 * **Response Format (Negative):**
 * ```
 * [NestId | 0x7F | 0x06 | "3-Folder path not set"]
 * ```
 *
 * @param ctx Command context
 */
static void handle_get_oem(cmd_ctx_t *ctx)
{
    if (!SD_IsOemModuleSet()) {
        cmd_write_neg_response(ctx, TESTERETH_GET_OEM_MODULETYPE,
                               0, TESTERETH_FOLDERPATHNOTSET);
        return;
    }
    cmd_write_pos_header(ctx, TESTERETH_GET_OEM_MODULETYPE);
    SD_GetOemModuleInfo(SD_OEMTYPEINFO,
                        &ctx->resp_buf[ctx->resp_len], ETH_OEMTYPE_MAXLEN);
    ctx->resp_len += ETH_OEMTYPE_MAXLEN;
    SD_GetOemModuleInfo(SD_MODULETYPEINFO,
                        &ctx->resp_buf[ctx->resp_len], ETH_MODULETYPE_MAXLEN);
    ctx->resp_len += ETH_MODULETYPE_MAXLEN;
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_SELECTFILETYPE (0x07) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Select file type for subsequent download.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x07)
 * Byte 1: File type (SD_INI < type < SD_MAXSUPPORTED)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x47 | File_Type]
 * ```
 *
 * **Side Effects:**
 * - Resets file buffer (SD_ResetFileBuffer)
 * - Resets frame counters (s_frame_ctr, s_exp_frame_ctr, s_frames_rcvd)
 *
 * **Validation:**
 * - Rejects if SD card state != SDCARD_WAITTOSTART
 * - Rejects if file type out of range
 *
 * @param ctx Command context
 */
static void handle_selectfiletype(cmd_ctx_t *ctx)
{
    uint8_t file_type = ctx->in_buf[ctx->in_idx];

    if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
        cmd_write_neg_response(ctx, TESTERETH_SELECTFILETYPE,
                               file_type, TESTERETH_ALREADYEXECUTING);
        return;
    }
    if (file_type <= SD_INI || file_type >= SD_MAXSUPPORTED) {
        cmd_write_neg_response(ctx, TESTERETH_SELECTFILETYPE,
                               file_type, TESTERETH_WRONGFILETYPE);
        return;
    }
    SD_SetFileType(file_type);
    SD_ResetFileBuffer();
    s_frame_ctr     = TESTERETH_FRMCTRSTARTVAL;
    s_exp_frame_ctr = TESTERETH_FRMCTRSTARTVAL;
    s_frames_rcvd   = 0;

    cmd_write_pos_header(ctx, TESTERETH_SELECTFILETYPE);
    ctx->resp_buf[ctx->resp_len++] = file_type;
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_DOWNLOADFILETOSDCARD (0x08) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Download file frame to SD card buffer.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x08)
 * Byte 1: Frame counter (0x00..0xFF, rolling)
 * Byte 2..N: File data (up to ETH_DATALEN_MAX - 2 bytes)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x48 | Frames_Received (2 bytes, big-endian)]
 * ```
 *
 * **Frame Counter:**
 * - Starts at 0x00, increments to 0xFF, wraps to 0x00
 * - Mismatch triggers TESTERETH_COUNTERMISMATCH error
 *
 * **Validation:**
 * - Rejects if SD card state != SDCARD_WAITTOSTART
 * - Rejects if OEM/module/datetime not set
 * - Rejects if frame counter mismatch
 *
 * @param ctx Command context
 */
static void handle_download(cmd_ctx_t *ctx)
{
    uint8_t frame_ctr = ctx->in_buf[ctx->in_idx];

    if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
        cmd_write_neg_response(ctx, TESTERETH_DOWNLOADFILETOSDCARD,
                               ctx->in_buf[1], TESTERETH_ALREADYEXECUTING);
        return;
    }
    if (!SD_IsOemModuleSet() || !SD_GetFileType() || !SD_IsDateTimeSet()) {
        cmd_write_neg_response(ctx, TESTERETH_DOWNLOADFILETOSDCARD,
                               0, TESTERETH_CHECKFILETYPEANDFOLDERPATH);
        return;
    }
    if (frame_ctr != s_exp_frame_ctr) {
        cmd_write_neg_response(ctx, TESTERETH_DOWNLOADFILETOSDCARD,
                               s_exp_frame_ctr, TESTERETH_COUNTERMISMATCH);
        return;
    }

    s_exp_frame_ctr++;
    s_frames_rcvd++;
    bytecopy(&ctx->in_buf[TESTERETH_FILEDATAOFFSET],
             ctx->in_len - TESTERETH_FILEDATAOFFSET);

    cmd_write_pos_header(ctx, TESTERETH_DOWNLOADFILETOSDCARD);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_frames_rcvd >> 8);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_frames_rcvd & 0xFF);

    if (s_exp_frame_ctr > TESTERETH_FRMCTRENDVAL)
        s_exp_frame_ctr = TESTERETH_FRMCTRSTARTVAL;
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_ENDOFFILE (0x09) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Finalize file download and write to SD card.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x09)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x49 | Frames_Received (2 bytes) | File_Size (4 bytes) | CRC (4 bytes)]
 * ```
 *
 * **Validation:**
 * - Rejects if SDA not mounted
 * - Rejects if SD card state != SDCARD_WAITTOSTART
 * - Rejects if OEM/module/datetime not set
 * - Rejects if no frames received
 * - Rejects if SD write fails
 *
 * **Side Effects:**
 * - Writes buffered data to SD card (SD_WriteDataToFile)
 * - Computes CRC32 of written file
 *
 * @param ctx Command context
 */
static void handle_endoffile(cmd_ctx_t *ctx)
{
    if (!is_sda_mounted()) {
        cmd_write_neg_response(ctx, TESTERETH_ENDOFFILE,
                               0, TESTERETH_SDANOTMOUNTED);
        return;
    }
    if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
        cmd_write_neg_response(ctx, TESTERETH_ENDOFFILE,
                               0, TESTERETH_ALREADYEXECUTING);
        return;
    }
    if (!SD_IsOemModuleSet() || !SD_GetFileType() || !SD_IsDateTimeSet()) {
        cmd_write_neg_response(ctx, TESTERETH_ENDOFFILE,
                               0, TESTERETH_CHECKFILETYPEANDFOLDERPATH);
        return;
    }
    if (s_frames_rcvd == 0) {
        cmd_write_neg_response(ctx, TESTERETH_ENDOFFILE,
                               0, TESTERETH_NOFRAMESRECEIVED);
        return;
    }
    if (!SD_WriteDataToFile()) {
        cmd_write_neg_response(ctx, TESTERETH_ENDOFFILE,
                               0, TESTERETH_WRITEFAILED);
        return;
    }

    /* FIX-10: Frame count + CRC only appended on SUCCESS path. */
    cmd_write_pos_header(ctx, TESTERETH_ENDOFFILE);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_frames_rcvd >> 8);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_frames_rcvd & 0xFF);
    ctx->resp_len += SharedLib_CopyVarToBuff(
                         (uint32_t)SD_GetLocalFileSize(),
                         &ctx->resp_buf[ctx->resp_len],
                         TESTERETH_FILESIZEVARLEN);
    ctx->resp_len += SharedLib_CopyVarToBuff(
                         (uint32_t)SD_GetIncomingFileCrc(),
                         &ctx->resp_buf[ctx->resp_len],
                         TESTERETH_FILECRCVARLEN);
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_READBACKFILEFROMSDCARD (0x0A) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Read file from SD card and prepare for streaming.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x0A)
 * Byte 1: File type (SD_INI < type < SD_MAXSUPPORTED)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x4A | File_Type | File_Size (4 bytes) | CRC (4 bytes)]
 * ```
 *
 * **Streaming:**
 * - Sets s_data_requested = true
 * - flush_result_frames() sends file data in subsequent frames
 *
 * **Validation:**
 * - Rejects if SD card state != SDCARD_WAITTOSTART
 * - Rejects if file type out of range
 * - Rejects if SD read fails
 *
 * @param ctx Command context
 */
static void handle_readback(cmd_ctx_t *ctx)
{
    uint8_t file_type = ctx->in_buf[ctx->in_idx];

    if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
        cmd_write_neg_response(ctx, TESTERETH_READBACKFILEFROMSDCARD,
                               file_type, TESTERETH_ALREADYEXECUTING);
        return;
    }
    if (file_type <= SD_INI || file_type >= SD_MAXSUPPORTED) {
        cmd_write_neg_response(ctx, TESTERETH_READBACKFILEFROMSDCARD,
                               file_type, TESTERETH_WRONGFILETYPE);
        return;
    }
    SD_SetFileType(file_type);
    SD_ResetFileBuffer();

    if (!SD_ReadDataFromFile()) {
        cmd_write_neg_response(ctx, TESTERETH_READBACKFILEFROMSDCARD,
                               file_type, TESTERETH_READFAILED);
        return;
    }

    cmd_write_pos_header(ctx, TESTERETH_READBACKFILEFROMSDCARD);
    ctx->resp_buf[ctx->resp_len++] = SD_GetFileType();
    ctx->resp_len += SharedLib_CopyVarToBuff(
                         (uint32_t)SD_GetLocalFileSize(),
                         &ctx->resp_buf[ctx->resp_len],
                         TESTERETH_FILESIZEVARLEN);
    ctx->resp_len += SharedLib_CopyVarToBuff(
                         (uint32_t)SD_GetIncomingFileCrc(),
                         &ctx->resp_buf[ctx->resp_len],
                         TESTERETH_FILECRCVARLEN);

    s_data_requested = true;
    s_frame_ctr      = TESTERETH_FRMCTRSTARTVAL;
    s_out_buf_size   = SD_GetLocalFileSize();
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_LOADFILETYPE (0x0B) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Load and execute FF (Functional File) from SD card.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x0B)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x4B | 0x01]
 * ```
 *
 * **Execution Flow:**
 * 1. Send immediate ACK (ctx->push_immediate = true)
 * 2. Start health monitoring (hlth_update(true))
 * 3. Set SD card state to SDCARD_LOADFF
 * 4. SD card thread loads and executes FF
 *
 * **Validation:**
 * - Rejects if SD card state != SDCARD_WAITTOSTART
 * - Rejects if OEM/module/datetime not set
 *
 * **Side Effects:**
 * - Resets retry flags (tEth_set_ff_retry_ack)
 * - Resets retry timestamps (sdcard_set_ff_Current_Time)
 *
 * @param ctx Command context
 */
static void handle_loadff(cmd_ctx_t *ctx, uint8_t filetype)
{ 
    uint8_t trig = ctx->in_buf[ctx->in_idx++];
    //printf("trigger value is %d\n",trig);
    uint32_t dv_ff_itr_no = SharedLib_CopyBuffToVar(&(ctx->in_buf[ctx->in_idx]), 4);
    //printf("[cmd] ItrNo Received From DvLab Thr FF : %d\n",dv_ff_itr_no);
    /*
    if(get_itr_no(filetype) != dv_ff_itr_no)
    {
        cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
                               0, TESTERETH_FF_ITR_NOT_MATCHING);
    }
    */
    if (SD_Cache_Init() != 0) {
    fprintf(stderr, "FATAL: Failed to initialize SD cache\n");
    //return;
    }

    if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
        cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
                               SDCard_GetSDCard_CurrentState() , TESTERETH_ALREADYEXECUTING);
        return;
    }
    if (!SD_IsOemModuleSet() || !SD_IsDateTimeSet()) {
        cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
                               0, TESTERETH_FOLDERPATHNOTSET);
        return;
    }

    SD_set_itr_no(filetype,dv_ff_itr_no);

    /*  s_ff_retry_ack is static in Eth_testerapp.c and is not
     * visible here.  The previous direct assignment compiled to an undeclared-
     * identifier error.  Use the shared accessor instead. */
    tEth_set_ff_retry_ack(false);
    sdcard_set_ff_Current_Time(0);
    sdcard_set_ff_retry_tx(0);

    s_prev_blk_id = TESTERETH_LOADFILETYPE;

    cmd_write_pos_header(ctx, TESTERETH_LOADFILETYPE);
    ctx->resp_buf[ctx->resp_len++] = 0x01;

    /* Send immediately so the host sees the ACK before SD load begins. */
    ctx->push_immediate = true;

    /*only once it has to enable the health after should not call because if call immediatly will send the health packet*/
    if(!(g_hlth_check.isTestStarted == true))
    hlth_update(true);

    SDCard_SetSDCard_State_Status(SDCARD_LOADFF);
    printf("[cmd] LOADFF started\n");
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_TRIGGERSEQ (0x0D) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Trigger sequence execution or request test results.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x0D)
 * Byte 1: Trigger type (1=START, 2=REQRESULTS, 3=STOP)
 * ```
 *
 * **STARTEXECUTION (trigger=1):**
 * - Response: [NestId | 0x4D | 0x01]
 * - Starts sequence execution (SDCARD_LOADSEQ)
 * - Captures start timestamp (s_seq_start_ts)
 * - Sends immediate ACK
 *
 * **REQTESTRESULTS (trigger=2):**
 * - Response: [NestId | 0x4D | 0x02 | Result_Size (4 bytes)]
 * - Prepares result streaming (s_data_requested = true)
 * - Logs elapsed time since STARTEXECUTION
 *
 * **STOPEXECUTION (trigger=3):**
 * - Response: [NestId | 0x4D | 0x03]
 * - Stops health monitoring (hlth_update(false))
 * - Stops SD card execution (SDCard_StopExecution)
 * - Enables CAN wake-up (canwakeup = true)
 *
 * **Validation:**
 * - START: Rejects if SD card state != SDCARD_WAITTOSTART
 * - START: Rejects if OEM/module/datetime not set
 * - REQRESULTS: Rejects if no test results available
 *
 * @param ctx Command context
 */
static void handle_triggerseq(cmd_ctx_t *ctx, uint8_t filetype)
{
     uint8_t trigger = ctx->in_buf[ctx->in_idx++];
    /*
    dv_seq_itr_no = SharedLib_CopyBuffToVar(((uint8_t *)ctx->in_buf[ctx->in_idx]), 4);
    if(get_itr_no(filetype) != dv_seq_itr_no)
    {
        cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
                               0, TESTERETH_SEQ_ITR_NOT_MATCHING);
    }
   */

    if (trigger == TESTERETH_STARTEXECUTION) {

        if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
            cmd_write_neg_response(ctx, TESTERETH_TRIGGERSEQ,
                                   SDCard_GetSDCard_CurrentState()/*trigger*/, TESTERETH_ALREADYEXECUTING);
            return;
        }
        if (!SD_IsOemModuleSet() || !SD_IsDateTimeSet()) {
            cmd_write_neg_response(ctx, TESTERETH_TRIGGERSEQ,
                                   0, TESTERETH_FOLDERPATHNOTSET);
            return;
        }

        /* BUG-A FIX: same as s_ff_retry_ack — use the shared accessor. */
        tEth_set_seq_retry_ack(false);
        sdcard_set_seq_Current_Time(0);
        sdcard_set_seq_retry_tx(0);
        /*commented because it will trigger immediatly and sending health packet when it calls*/
        //hlth_update(trigger);
        uint32_t dv_seq_itr_no = SharedLib_CopyBuffToVar(&(ctx->in_buf[ctx->in_idx]), 4);
        SD_set_itr_no(filetype, dv_seq_itr_no);
        //SD_set_itr_no();
        SDCard_ResetTestResultBuffer();
        SDCard_SetSDCard_State_Status(SDCARD_LOADSEQ);

        /* Record start timestamp — read when REQTESTRESULTS arrives. */
        s_seq_start_ts = intersoc_timestamp(&uds_ctx);
        s_prev_blk_id  = TESTERETH_TRIGGERSEQ;

        cmd_write_pos_header(ctx, TESTERETH_TRIGGERSEQ);
        ctx->resp_buf[ctx->resp_len++] = trigger;
        ctx->push_immediate = true;   /* ACK before SD starts */

    } else if (trigger == TESTERETH_REQTESTRESULTS) {

        uint64_t now  = intersoc_timestamp(&uds_ctx);
        printf("[cmd] SEQ elapsed = %" PRIu64 " ns\n",
               now - s_seq_start_ts);

        s_out_buf_size = SDCard_GetTestResultBuff_Length();
        if (s_out_buf_size == 0) {
            cmd_write_neg_response(ctx, TESTERETH_TRIGGERSEQ,
                                   trigger, TESTERETH_NOTESTRESULTS);
            return;
        }

        s_data_requested = true;
        cmd_write_pos_header(ctx, TESTERETH_TRIGGERSEQ);
        ctx->resp_buf[ctx->resp_len++] = trigger;
        ctx->resp_len += SharedLib_CopyVarToBuff(
                             (uint32_t)s_out_buf_size,
                             &ctx->resp_buf[ctx->resp_len], 4);
        ctx->push_immediate = true;   /* size-report goes immediately */
        //printf("[cmd] Gpio need to Turned OFF After sanity and iteration : %d\n",get_itr_no(SD_SEQ));
        // if(get_itr_no(SD_SEQ) == 0 && (get_tps_voltagesource()) != 0x00)
        // {
        //     printf("[cmd] Gpio Turned OFF After sanity and iteration : %d\n",get_itr_no(SD_SEQ));
        //     Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_HIGH, GPIO_REG_EN_PIN);
        //     Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, GPIO_IGN_ON_PIN);
        // }

    } else if (trigger == TESTER_ETH_STOPEXECUTION) {

        hlth_update(false);
        cmd_write_pos_header(ctx, TESTERETH_TRIGGERSEQ);
        ctx->resp_buf[ctx->resp_len++] = trigger;
        /* FIX-9: push exactly resp_len (3) bytes, not hardcoded 4 */
        tx_queue_push(ctx->resp_buf, ctx->resp_len);
        ctx->resp_len = 0;
        ctx->suppress_auto_send = true;
        SDCard_StopExecution();
        canwakeup = true;

    } else {
        cmd_write_neg_response(ctx, TESTERETH_TRIGGERSEQ,
                               trigger, TESTERETH_COMMANDNOTSUPPORTED);
    }
}

/* --- TESTERETH_RELAYCONTROL / _RT (0x02 / 0x15) ------------------------- */
static void handle_relaycontrol(cmd_ctx_t *ctx, uint8_t blk_id)
{
    TypeofSOC soc_id = (TypeofSOC)ctx->in_buf[ctx->in_idx++];

    switch (soc_id) {
        case SOC_MASTER_VIP_JUP: {
            uint8_t relay_no  = ctx->in_buf[ctx->in_idx++];
            uint8_t relay_opr = ctx->in_buf[ctx->in_idx++];

            /* FIX-7: uint8_t is unsigned — removed always-true >= 0 check */
            if (relay_no > 3) {
                cmd_write_neg_response(ctx, blk_id,
                                       ctx->in_buf[1], TESTERETH_SOCID_RELAYNO_NOTSUPPORTED);
                break;
            }
            (void)UpdateRelayStatus(relay_no, relay_opr);
            cmd_write_pos_header(ctx, blk_id);
            ctx->resp_buf[ctx->resp_len++] = soc_id;
            ctx->resp_buf[ctx->resp_len++] = relay_no;
            ctx->resp_buf[ctx->resp_len++] = relay_opr;
            /* RELAYCONTROL_RT (0x15) positive response → health socket. */
            //if (blk_id == TESTERETH_RELAYCONTROL_RT)
            if (blk_id == TESTERETH_RELAY_CAN_CONTROL)
                ctx->push_health = true;
            break;
        }

        case SOC_SLAVE_VOLCANO: {
            uint8_t relay_no  = ctx->in_buf[ctx->in_idx++];
            uint8_t relay_opr = ctx->in_buf[ctx->in_idx++];

            if (relay_no < 24 || relay_no > 39) {
                cmd_write_neg_response(ctx, blk_id,
                                       ctx->in_buf[1], TESTERETH_SOCID_RELAYNO_NOTSUPPORTED);
                break;
            }
            int status = uart_tx_rx(relay_no, relay_opr, DIO_OP);
            if (status == e_responsercvd) {
                cmd_write_pos_header(ctx, blk_id);
                ctx->resp_buf[ctx->resp_len++] = soc_id;
                ctx->resp_buf[ctx->resp_len++] = relay_no;
                ctx->resp_buf[ctx->resp_len++] = relay_opr;
                /* RELAYCONTROL_RT (0x15) positive response → health socket. */
                //if (blk_id == TESTERETH_RELAYCONTROL_RT)
                 if (blk_id == TESTERETH_RELAY_CAN_CONTROL)
                    ctx->push_health = true;
            } else {
                cmd_write_pos_header(ctx, blk_id);   /* pending NRC */
                ctx->resp_buf[ctx->resp_len - 1] = 0x7F; /* overwrite POS */
                ctx->resp_buf[ctx->resp_len++] = blk_id;
                ctx->resp_buf[ctx->resp_len++] = TESTERETH_VOLCANO_RSPNS_NOTRCVD;
            }
            break;
        }

        default:
            break;
    }
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_SET_DATE_TIME (0x0E) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Set system date and time.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x0E)
 * Byte 1: (unused)
 * Byte 2-7: Date/time data (6 bytes, format defined by SD_SetDateTime)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x4E | Date_Time (6 bytes)]
 * ```
 *
 * **Validation:**
 * - Rejects if OEM/module not set
 *
 * **Side Effects:**
 * - Updates system RTC (SD_SetDateTime)
 * - Marks date/time as set (SD_IsDateTimeSet)
 *
 * @param ctx Command context
 */
static void handle_setdatetime(cmd_ctx_t *ctx)
{
    if (!SD_IsOemModuleSet()) {
        if (SD_Cache_Init() != 0) {
            fprintf(stderr, "FATAL: Failed to initialize SD cache\n");
            //return;
        }
        cmd_write_neg_response(ctx, TESTERETH_SET_DATE_TIME,
                               0, TESTERETH_CHECK_DATETIME);
        return;
    }
    if (SD_Cache_Init() != 0) {
        fprintf(stderr, "FATAL: Failed to initialize SD cache\n");
        //return;
    }
    SD_SetDateTime(&ctx->in_buf[SET_DATE_TIME_STARTPOS], SET_DATE_TIME_LEN);
    cmd_write_pos_header(ctx, TESTERETH_SET_DATE_TIME);
    for (int i = 0; i < SET_DATE_TIME_LEN; i++)
        ctx->resp_buf[ctx->resp_len++] =
            ctx->in_buf[SET_DATE_TIME_STARTPOS + i];
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_CHECK_DISK_SIZE (0x0F) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Check disk size (SSD/SD card capacity).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x0F)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x4F | Disk_Size (16 bytes, ASCII string)]
 * ```
 *
 * **Example:**
 * - "128GB" (padded to 16 bytes)
 *
 * @param ctx Command context
 */
static void handle_checkdisksize(cmd_ctx_t *ctx)
{
    uint8_t *sz = get_disksize();
    cmd_write_pos_header(ctx, TESTERETH_CHECK_DISK_SIZE);
    for (int i = 0; i < 16; i++)
        ctx->resp_buf[ctx->resp_len++] = sz[i];
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_SOFT_RESET (0x10) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Perform soft reset (reboot or shutdown).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x10)
 * Byte 1: Reset type (0=shutdown, 1=reboot)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x50]
 * ```
 *
 * **Response Format (Negative):**
 * ```
 * [NestId | 0x7F | 0x10 | "19-SOFT RESET FAILED"]
 * ```
 *
 * **Commands:**
 * - Reset type 0: `shutdown now`
 * - Reset type 1: `reboot`
 *
 * **Warning:**
 * - System will reboot/shutdown after sending response
 * - Response may not reach host if shutdown is immediate
 *
 * @param ctx Command context
 */
static void handle_softreset(cmd_ctx_t *ctx)
{
    uint8_t rst_type = ctx->in_buf[ctx->in_idx];
    const char *cmd  = rst_type ? "reboot" : "shutdown now";

    if (system(cmd) == -1) {
        cmd_write_neg_response(ctx, TESTERETH_SOFT_RESET,
                               0, TESTERETH_SOFTRESET_FAILED);
    } else {
        cmd_write_pos_header(ctx, TESTERETH_SOFT_RESET);
    }
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_CAN_WAKEUP (0x13) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Enable/disable CAN wake-up frames.
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x13)
 * Byte 1: Enable (0=disable, 1=enable)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x53 | Enable]
 * ```
 *
 * **Response Routing:**
 * - Always sent to health socket (ctx->push_health = true)
 *
 * **Side Effects:**
 * - Enables/disables CAN wake-up frame transmission
 * - Updates ADC wake-up flag (adc_set_wake_up)
 *
 * **CAN Frames:**
 * - Start: {0x42, 0x3A, 0x35, 0x25}
 * - Stop: {0x42, 0x3A, 0x36, 0x25}
 *
 * @param ctx Command context
 */
static void handle_canwakeup(cmd_ctx_t *ctx)
{
    canwakeup = true;
    static const uint8_t tx_start[] = {0x42, 0x3A, 0x35, 0x25};
    static const uint8_t tx_stop[]  = {0x42, 0x3A, 0x36, 0x25};
    uint16_t idx = 0;

    if (ctx->in_buf[ctx->in_idx] == 1) {
        CANHdlr_UpdateCAN_TxTrigger((uint8_t *)tx_start, &idx);
        adc_set_wake_up(true);
    } else {
        CANHdlr_UpdateCAN_TxTrigger((uint8_t *)tx_stop,  &idx);
        adc_set_wake_up(false);
    }

    cmd_write_pos_header(ctx, TESTERETH_CAN_WAKEUP);
    ctx->resp_buf[ctx->resp_len++] = ctx->in_buf[ctx->in_idx];

    /* Positive response goes out on the health socket so CAN wake-up
     * signalling does not compete with command/result traffic on the
     * data socket. */
    ctx->push_health = true;
    canwakeup = false;
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_GIC (0x14) / TESTERETH_SANITY_TEST (0x16) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Execute sequence variant (GIC or Sanity Test).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x14 or 0x16)
 * Byte 1: Trigger (unused, reserved for future)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | (FunBlkID+0x40) | 0x01] (GIC only)
 * [NestId | (FunBlkID+0x40)] (SANITY_TEST)
 * ```
 *
 * **Execution Flow:**
 * 1. Validate SD card state (SDCARD_WAITTOSTART)
 * 2. Validate OEM/module/datetime set
 * 3. Increment iteration number (SD_set_itr_no)
 * 4. Reset test result buffer (SDCard_ResetTestResultBuffer)
 * 5. Set SD card state (SDCARD_LOADGOLDSEQ or SDCARD_SANITY_TEST)
 *
 * **Validation:**
 * - Rejects if SD card state != SDCARD_WAITTOSTART
 * - Rejects if OEM/module/datetime not set
 *
 * @param ctx Command context
 * @param blk_id Functional Block ID (0x14 or 0x16)
 * @param sd_state Target SD card state (SDCARD_LOADGOLDSEQ or SDCARD_SANITY_TEST)
 * @param label Human-readable label for logging
 */
static void handle_seq_variant(cmd_ctx_t *ctx,
                                uint8_t blk_id,
                                SDCard_States sd_state,
                                const char *label)
{
    /* read trigger byte from the packet (was previously missing). */
    uint8_t trigger = ctx->in_buf[ctx->in_idx];

    if (SDCard_GetSDCard_CurrentState() != SDCARD_WAITTOSTART) {
        cmd_write_neg_response(ctx, blk_id,
                               trigger, TESTERETH_ALREADYEXECUTING);
        return;
    }
    if (!SD_IsOemModuleSet() || !SD_IsDateTimeSet()) {
        cmd_write_neg_response(ctx, blk_id, 0, TESTERETH_FOLDERPATHNOTSET);
        return;
    }

    /* TODO 'trigger' is a raw uint8_t from the packet.  Passing it
     * directly to hlth_update(bool) relies on implicit truncation — if the
     * protocol ever sends trigger=0 for a start command this would stop
     * health monitoring silently.  Be explicit: these commands always start
     * a test, so pass true unconditionally. */
    /*commented because it will trigger immediatly and sending health packet when it calls*/
    //hlth_update(true);
    //SD_set_itr_no();
    SDCard_ResetTestResultBuffer();
    SDCard_SetSDCard_State_Status(sd_state);
    s_prev_blk_id = (TesterEth_FunBlockID)blk_id;

    printf("[cmd] %s started\n", label);

    cmd_write_pos_header(ctx, blk_id);
    if (blk_id == TESTERETH_GIC)
        ctx->resp_buf[ctx->resp_len++] = TESTERETH_GOLDENIMAGEPOSITIVERESPCODE;
}

/**
 * @brief Handle combined CAN wakeup and relay control command
 * @param ctx Command context containing input/output buffers
 * @param blk_id Block ID indicating command type
 *
 * @details
 * **Input Buffer Format:**
 * ```
 * [0] = CAN_WAKEUP (0=OFF, 1=ON)
 * [1] = SOC_ID (SOC_MASTER_VIP_JUP or SOC_SLAVE_VOLCANO)
 * [2] = relay_no
 * [3] = relay_opr (RELAY_ON or RELAY_OFF)
 * ```
 *
 * **Processing Order:**
 * 1. Process CAN wakeup command
 * 2. Process relay control command
 * 3. Send single positive response with all results
 *
 * **Response Format:**
 * ```
 * [Header]
 * [CAN_WAKEUP status]
 * [SOC_ID]
 * [relay_no]
 * [relay_opr]
 * ```
 *
 * @note Only one positive response is sent regardless of operations performed
 * @note Response goes to health socket if blk_id == TESTERETH_RELAY_CAN_CONTROL
 * 
 */

static void handle_can_relay_ctrl(cmd_ctx_t* ctx)
{
    uint8_t cmd_voltage_check;
    cmd_voltage_check = ctx->in_buf[ctx->in_idx++];

    int res = vsense_test_feedback_line();

    if (res == 1) {
        /* Write positive response header */
        cmd_write_pos_header(ctx, TESTERETH_RELAY_CAN_CONTROL);

        /* Add response data */
        ctx->resp_buf[ctx->resp_len++] = cmd_voltage_check; /* CAN wakeup status */
    }
    else 
    {
        /* Generic negative response */
        cmd_write_neg_response(ctx, TESTERETH_RELAY_CAN_CONTROL,
        cmd_voltage_check, TESTERETH_VSENSE_NOT_CONNECTED);
    }
    ctx->push_health = true;
}

#if 0
static void handle_can_relay_ctrl(cmd_ctx_t* ctx)
{
    uint8_t can_wakeup_cmd;
    TypeofSOC soc_id;
    uint8_t relay_no;
    uint8_t relay_opr;
    int relay_status = 0;
    bool operation_success = true;

    /* ========================================================================
     * STEP 1: Extract all parameters from input buffer
     * ======================================================================== */
    can_wakeup_cmd = ctx->in_buf[ctx->in_idx++]; // CAN wakeup (0=OFF, 1=ON)
    soc_id = (TypeofSOC)ctx->in_buf[ctx->in_idx++]; // SoC ID
    relay_no = ctx->in_buf[ctx->in_idx++]; // Relay number
    relay_opr = ctx->in_buf[ctx->in_idx++]; // Relay operation

    /* ========================================================================
     * STEP 2: Process CAN Wakeup Command
     * ======================================================================== */
   canwakeup = true;
    
  //  uint8_t config_data[] = {0x37,0x3A,0x30,0x2C,0x30,0x2C,0x30,0x25};  //"7:0,0,0%"
    static const uint8_t tx_start[] = { 0x42, 0x3A, 0x35, 0x25 };
    static const uint8_t tx_stop[] = { 0x42, 0x3A, 0x36, 0x25 };
    uint16_t idx = 0;
  //  uint8_t wakeup_msg[] = {0x37,0x3A,0x32,0x2C,0x30,0x2C,0x31,0x34,0x35,0x2C,0x41,0x2C,0x38,0x2C,0x34,0x35,0x38,0x30,0x34,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x2C,0x30,0x2C,0x30,0x25};
  //  if(canMsg_UpdateToken7(&config_data[0],&idx) == TOKEN_PASSED)
	{
		idx = 0;
    //    if(canMsg_UpdateToken7(&wakeup_msg[0],&idx) == TOKEN_PASSED)
        {
            printf("canwakeup msg updated\n");
            idx = 0;
            if (can_wakeup_cmd == 1) 
            {
                /* Start CAN wakeup frames */
                CANHdlr_UpdateCAN_TxTrigger((uint8_t*)tx_start, &idx);
                adc_set_wake_up(true);
                printf("[cmd] CAN Wakeup: START (1)\n");
            }
            else if (can_wakeup_cmd == 2) 
            {
                /* Stop CAN wakeup frames */
                CANHdlr_UpdateCAN_TxTrigger((uint8_t*)tx_stop, &idx);
                adc_set_wake_up(false);
                printf("[cmd] CAN Wakeup: STOP (2)\n");
            }
            else 
            {
                printf("[cmd] CAN Wakeup: Invalid command (%u)\n", can_wakeup_cmd);
            }
        }
    //    else
        {
    //        printf("CanMsg_UpdateToken7 Failed\n");
        }
    }
    //else
    {
    //    printf("CAN Channel Config Failed\n");
    }
    canwakeup = false;
    /* ========================================================================
     * STEP 3: Process Relay Control Command
     * ======================================================================== */
    switch (soc_id) {
    case SOC_MASTER_VIP_JUP: {
        /* Validate relay number for VIP/Jupiter (0-3) */
        if (relay_no > 3) {
            cmd_write_neg_response(ctx, TESTERETH_RELAY_CAN_CONTROL,
                ctx->in_buf[1], TESTERETH_SOCID_RELAYNO_NOTSUPPORTED);
            return; /* Exit on validation failure */
        }

        /* Update relay status */
        relay_status = UpdateRelayStatus(relay_no, relay_opr);
        if (relay_status < 0) {
            operation_success = false;
        }
        break;
    }

    case SOC_SLAVE_VOLCANO: {
        /* Validate relay number for Volcano (24-39) */
        if (relay_no < 24 || relay_no > 39) {
            cmd_write_neg_response(ctx, TESTERETH_RELAY_CAN_CONTROL,
                ctx->in_buf[1], TESTERETH_SOCID_RELAYNO_NOTSUPPORTED);
            return; /* Exit on validation failure */
        }

        /* Send relay command via UART */
        relay_status = uart_tx_rx(relay_no, relay_opr, DIO_OP);
        if (relay_status != e_responsercvd) {
            operation_success = false;
        }
        break;
    }

    default:
        /* Unknown SoC ID */
        cmd_write_neg_response(ctx, TESTERETH_RELAY_CAN_CONTROL,
            ctx->in_buf[1], TESTERETH_SOCID_RELAYNO_NOTSUPPORTED);
        return;
    }

    /* ========================================================================
     * STEP 4: Send Single Positive Response
     * ======================================================================== */
    if (operation_success) {
        /* Write positive response header */
        cmd_write_pos_header(ctx, TESTERETH_RELAY_CAN_CONTROL);

        /* Add response data */
        ctx->resp_buf[ctx->resp_len++] = can_wakeup_cmd; /* CAN wakeup status */
        ctx->resp_buf[ctx->resp_len++] = soc_id; /* SoC ID */
        ctx->resp_buf[ctx->resp_len++] = relay_no; /* Relay number */
        ctx->resp_buf[ctx->resp_len++] = relay_opr; /* Relay operation */

        /* Route to health socket if RT command */
       // if (blk_id == TESTERETH_RELAYCONTROL_RT) {
            ctx->push_health = true;
       // }
    }
    else {
        /* Send negative response for Volcano timeout */
        if (soc_id == SOC_SLAVE_VOLCANO && relay_status != e_responsercvd) {
            cmd_write_pos_header(ctx, TESTERETH_RELAY_CAN_CONTROL);
            ctx->resp_buf[ctx->resp_len - 1] = 0x7F; /* Overwrite to NRC */
            ctx->resp_buf[ctx->resp_len++] = TESTERETH_RELAY_CAN_CONTROL;
            ctx->resp_buf[ctx->resp_len++] = TESTERETH_VOLCANO_RSPNS_NOTRCVD;
        }
        else {
            /* Generic negative response */
            cmd_write_neg_response(ctx, TESTERETH_RELAY_CAN_CONTROL,
                ctx->in_buf[1], TESTERETH_SOCID_RELAYNO_NOTSUPPORTED);
        }
    }
}
#endif

/**
 * @brief Handle combined voltage setting, CAN wakeup, and relay control command
 * @param ctx Command context containing input/output buffers
 * @param blk_id Block ID indicating command type
 *
 * @details
 * **Input Buffer Format:**
 * ```
 * [0] = voltage_source (SOURCE_TPS, etc.)
 * [1] = voltage_high_byte (MSB)
 * [2] = voltage_low_byte (LSB)
 * [3] = CAN_WAKEUP (1=Start, 2=Stop)
 * [4] = SOC_ID (0=VIP/Jupiter, 1=Volcano)
 * [5] = relay_no (0-3 for VIP, 24-39 for Volcano)
 * [6] = relay_opr (0=OFF, 1=ON)
 * ```
 *
 * **Processing Order:**
 * 1. Process voltage setting command
 * 2. Process CAN wakeup command
 * 3. Process relay control command
 * 4. Send single positive response with all results
 *
 * **Response Format:**
 * ```
 * [Header]
 * [voltage_source]
 * [voltage_req_high]
 * [voltage_req_low]
 * [voltage_status]
 * [voltage_applied_high]
 * [voltage_applied_low]
 * [CAN_WAKEUP status]
 * [SOC_ID]
 * [relay_no]
 * [relay_opr]
 * ```
 *
 * @note Only one positive response is sent regardless of operations performed
 * @note Response goes to health socket if blk_id == TESTERETH_RELAYCONTROL_RT
 */
static void handle_voltage_can_relay_ctrl(cmd_ctx_t* ctx, uint8_t blk_id)
{

    /* Extract parameters */
    voltage_source = ctx->in_buf[ctx->in_idx++];
    req_mV = (uint16_t)((ctx->in_buf[ctx->in_idx] << 8) |
        ctx->in_buf[ctx->in_idx + 1]);
    ctx->in_idx += 2;

    uint8_t can_wakeup_cmd = ctx->in_buf[ctx->in_idx++];
    TypeofSOC soc_id = (TypeofSOC)ctx->in_buf[ctx->in_idx++];
    uint8_t relay_no = ctx->in_buf[ctx->in_idx++];
    uint8_t relay_opr = ctx->in_buf[ctx->in_idx++];

    int relay_status = 0;
    bool relay_success = true;
    uint8_t voltage_status = 0x00;
    uint16_t applied_mV = 0;

    /* ═══════════════════════════════════════════════════════════════
     * DETERMINE WHAT TO PROCESS BASED ON voltage_source
     * ═══════════════════════════════════════════════════════════════ */
    bool process_tps = (voltage_source == 0x01 || voltage_source == 0x02 || voltage_source == 0x00);
    bool process_can_relay = (voltage_source == 0x00 || voltage_source == 0x01);
    printf("[VOLTAGE] Required voltage received : %d\n",req_mV);
    /*printf("[VOLTAGE] voltage_source=0x%02X: TPS=%s, CAN/Relay=%s\n",
           voltage_source,
           process_tps ? "YES" : "NO",
           process_can_relay ? "YES" : "NO");*/

    /* ═══════════════════════════════════════════════════════════════
     * VOLTAGE CONTROL - OPTIMIZED WITH IDEMPOTENCY
     * (Only if process_tps == true)
     * ═══════════════════════════════════════════════════════════════ */

        /* ═══════════════════════════════════════════════════════════════
     * CAN WAKEUP (Only if process_can_relay == true)
     * ═══════════════════════════════════════════════════════════════ */
    if (process_can_relay) 
    {
        canwakeup = true;
    //uint8_t config_data[] = {0x37,0x3A,0x30,0x2C,0x30,0x2C,0x30,0x25};  //"7:0,0,0%"
    static const uint8_t tx_start[] = { 0x42, 0x3A, 0x35, 0x25 };
    static const uint8_t tx_stop[] = { 0x42, 0x3A, 0x36, 0x25 };
    uint16_t idx = 0;
//    uint8_t wakeup_msg[] = {0x37,0x3A,0x32,0x2C,0x30,0x2C,0x31,0x34,0x35,0x2C,0x41,0x2C,0x38,0x2C,0x34,0x35,0x38,0x30,0x34,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x2C,0x30,0x2C,0x30,0x25};
   // if(canMsg_UpdateToken7(&config_data[0],&idx) == TOKEN_PASSED)
	{
		idx = 0;
      //  if(canMsg_UpdateToken7(&wakeup_msg[0],&idx) == TOKEN_PASSED)
        {
     //       printf("canwakeup msg updated\n");
            idx = 0;
            if (can_wakeup_cmd == 1) 
            {
                /* Start CAN wakeup frames */
                CANHdlr_UpdateCAN_TxTrigger((uint8_t*)tx_start, &idx);
                adc_set_wake_up(true);
                printf("[cmd] CAN Wakeup: START (1)\n");
            }
            else if (can_wakeup_cmd == 2) 
            {
                /* Stop CAN wakeup frames */
                CANHdlr_UpdateCAN_TxTrigger((uint8_t*)tx_stop, &idx);
                adc_set_wake_up(false);
                printf("[cmd] CAN Wakeup: STOP (2)\n");
            }
            else 
            {
                printf("[cmd] CAN Wakeup: Invalid command (%u)\n", can_wakeup_cmd);
            }
        }
     //   else
        {
       //     printf("CanMsg_UpdateToken7 Failed\n");
        }
    }
   // else
    {
     //   printf("CAN Channel Config Failed\n");
    }
    canwakeup = false;
    } 
    else {
        printf("[CAN] Skipping CAN wakeup (voltage_source=0x02)\n");
    }

    /* ═══════════════════════════════════════════════════════════════
     * RELAY CONTROL (Only if process_can_relay == true)
     * ═══════════════════════════════════════════════════════════════ */
    if (process_can_relay) {
        switch (soc_id) {
        case SOC_MASTER_VIP_JUP:
            if (relay_no > 3) {
                cmd_write_neg_response(ctx, blk_id, ctx->in_buf[1], TESTERETH_NOCARD);
                return;
            }
            relay_status = UpdateRelayStatus(relay_no, relay_opr);
            if (relay_status < 0) relay_success = false;
            /*printf("[RELAY] SOC_MASTER: relay_no=%d, opr=%d, status=%d\n", 
                   relay_no, relay_opr, relay_status);*/
            break;

        case SOC_SLAVE_VOLCANO:
            if (relay_no < 24 || relay_no > 39) {
                cmd_write_neg_response(ctx, blk_id, ctx->in_buf[1], TESTERETH_NOCARD);
                return;
            }
            relay_status = uart_tx_rx(relay_no, relay_opr, DIO_OP);
            if (relay_status != e_responsercvd) relay_success = false;
            /*printf("[RELAY] SOC_SLAVE: relay_no=%d, opr=%d, status=%d\n", 
                   relay_no, relay_opr, relay_status);*/
            break;

        default:
            cmd_write_neg_response(ctx, blk_id, ctx->in_buf[1], TESTERETH_NOCARD);
            return;
        }
    } else {
        printf("[RELAY] Skipping relay control (voltage_source=0x02)\n");
        /* Set relay_success to true since we're not processing relays */
        relay_success = true;
    }


    static bool first_command = true;
    static uint8_t s_last_source = 0xFF; /* Invalid initial value */
    static uint16_t s_last_applied_mV = 0;

    if (process_tps) {
        /* Determine IPC parameters based on source */
        uint8_t ipc_source;
        uint16_t ipc_voltage;
        bool is_tps_source = (voltage_source == SOURCE_TPS || voltage_source == 0x02);

    if (is_tps_source) {
        ipc_source = 1;
        ipc_voltage = req_mV;
    } else {
        ipc_source = 0;
        ipc_voltage = 0; /* Non-TPS must send 0 */
    }

    /* ═══════════════════════════════════════════════════════════════
     *  CHECK - Skip if same source AND same voltage
     * ═══════════════════════════════════════════════════════════════ */
    bool is_unchanged = false;

    if (is_tps_source && !first_command) {
        /* Only check voltage for TPS (source is always 1 for TPS) */
        //printf("[cmd] ipc_voltage %d and s_last_voltage_mV %d \n",ipc_voltage, s_last_voltage_mV);
        bool voltage_unchanged = (ipc_voltage == s_last_voltage_mV);
        bool source_is_tps = (s_last_source == 1);

        /* Unchanged ONLY if:
         * 1. Current is TPS (is_tps_source = true)
         * 2. Last was also TPS (s_last_source == 1)
         * 3. Voltage is the same (ipc_voltage == s_last_voltage_mV)
         */
        is_unchanged = source_is_tps && voltage_unchanged;
    }

    /* ═══════════════════════════════════════════════════════════════
     * DECISION LOGIC
     * ═══════════════════════════════════════════════════════════════ */
    if (is_unchanged) {
        /*  TPS: Same voltage as last TPS command - use cache */
        printf("[VOLTAGE]  Unchanged TPS request: voltage=%d mV (cached)\n",
               ipc_voltage);
        voltage_status = 0x03; /* Unchanged/cached response */
        applied_mV = s_last_applied_mV;
    }
    else {
        /*  Send IPC for:
         * - All Non-TPS commands
         * - TPS with different voltage
         * - TPS after Non-TPS (cache invalidated)
         * - First command ever
         */

        /* Print diagnostic message */
        if (!is_tps_source) {
            printf("[VOLTAGE]  Non-TPS request: source=%d (fire-and-forget)\n", 
                   voltage_source);
        } else if (first_command) {
            //printf("[VOLTAGE] First TPS command: voltage=%d mV\n", ipc_voltage);
        } else if (s_last_source != 1) {
            /*printf("[VOLTAGE]  TPS after Non-TPS: voltage=%d mV (cache was invalidated)\n",
                   ipc_voltage);*/
        } else {
            /*printf("[VOLTAGE]  TPS voltage changed: %d mV → %d mV\n",
                   s_last_voltage_mV, ipc_voltage);*/
        }

        /* ═══════════════════════════════════════════════════════════════
         * SEND IPC COMMAND TO CONTROL THREAD
         * ═══════════════════════════════════════════════════════════════ */
        //uint32_t req_id = power_src_signal_new_target(ipc_source, ipc_voltage);
        uint32_t req_id = power_src_signal_new_target(ipc_source, ipc_voltage, can_wakeup_cmd);
        int wait_rc = 0;

        if (!is_tps_source) {
            /* ═══════════════════════════════════════════════════════════════
             * NON-TPS PATH: IMMEDIATE RESPONSE (NO WAIT)
             * ═══════════════════════════════════════════════════════════════ */

            /* Set GPIO immediately */
            Gpio_SetPinValue(OUT_CHIP, GPIO_STATE_LOW, e_Gpio_Posn_12);

            /* Assume success - control thread will handle disable in background */
            voltage_status = 0x02; /* Non-TPS success */
            applied_mV = 0;

            printf("[VOLTAGE] Non-TPS path: GPIO=LOW, immediate response\n");

            /* Update cache immediately (no wait needed) */
            first_command = false;
            s_last_source = 0xFF; /* Invalidate */
            s_last_voltage_mV = 0xFFFF; /* Invalidate */
            s_last_applied_mV = 0; /* Invalidate */

            //printf("[VOLTAGE] Non-TPS applied immediately, TPS cache invalidated\n");
            //printf("[VOLTAGE]  Next TPS command will send IPC to control thread\n");
        }
        else {
            /* ═══════════════════════════════════════════════════════════════
             * TPS PATH: WAIT FOR CALIBRATION (NEED ACK)
             * ═══════════════════════════════════════════════════════════════ */

            /* Wait for acknowledgment with 5ms timeout */
            wait_rc = power_src_wait_applied(req_id, &applied_mV, 1100);
            
            /*If requested voltage is 0 volts, irrespective with appilied voltage we need to send 0 volts to results*/
            if(ipc_voltage == 0)
            {
                applied_mV = 0;
            }

            voltage_status = (wait_rc == 0) ? 0x00 : 0x01;
            //printf("[VOLTAGE]  TPS path selected, status=0x%02X\n", voltage_status);

            /* Update TPS cache only on success */
            if (wait_rc == 0) {
                if(applied_mV < 100)
                {
                    printf("[cmd] Vsense not connected Stop the continuous cal and disabling OE bit\n");
                    applied_mV = 0xff;
                    calibration_stop_continuous(&c);
                    if (tps_set_oe(c.tps_fd, false) != 0) 
                    {
                        printf("[TPS] CRITICAL: Failed to disable TPS output\n");
                    }
                }
                s_last_applied_mV = applied_mV;
            } else {
                printf("[VOLTAGE]  Failed to apply TPS voltage (timeout)\n");
            }
                s_last_source = ipc_source; /* 1 */
                s_last_voltage_mV = ipc_voltage;
                first_command = false;
            }
        }
    
    } else {
        /* voltage_source == 0x00: Skip TPS processing */
        printf("[VOLTAGE] Skipping TPS (voltage_source=0x00)\n");
        voltage_status = 0xFF; /* Indicate TPS was not processed */
        applied_mV = 0;
    }

    /* ═══════════════════════════════════════════════════════════════
     * RESPONSE
     * ═══════════════════════════════════════════════════════════════ */
    /* This is negative response if Vsense not connected*/
    if(applied_mV == 0xff )
    {
        cmd_write_neg_response(ctx, blk_id, applied_mV, TESTERETH_NOCARD);
        ctx->push_health = true;
        return;
    }
    
    if (relay_success) {
        cmd_write_pos_header(ctx, blk_id);
        ctx->resp_buf[ctx->resp_len++] = voltage_source;
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(req_mV >> 8);
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(req_mV & 0xFF);
        ctx->resp_buf[ctx->resp_len++] = voltage_status;
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(applied_mV >> 8);
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(applied_mV & 0xFF);
        ctx->resp_buf[ctx->resp_len++] = can_wakeup_cmd;
        ctx->resp_buf[ctx->resp_len++] = soc_id;
        ctx->resp_buf[ctx->resp_len++] = relay_no;
        ctx->resp_buf[ctx->resp_len++] = relay_opr;

        //if (blk_id == TESTERETH_RELAY_CAN_CONTROL) {
            ctx->push_health = true;
        //}
    }
    else {
        if (soc_id == SOC_SLAVE_VOLCANO && relay_status != e_responsercvd) {
            cmd_write_pos_header(ctx, blk_id);
            ctx->resp_buf[ctx->resp_len - 1] = 0x7F;
            ctx->resp_buf[ctx->resp_len++] = blk_id;
            ctx->resp_buf[ctx->resp_len++] = TESTERETH_VOLCANO_RSPNS_NOTRCVD;
        }
        else {
            cmd_write_neg_response(ctx, blk_id, ctx->in_buf[1], TESTERETH_NOCARD);
        }
    }
}

#if 0
/* --- TESTERETH_SET_VOLTAGE (0x17) --------------------------------------- */
static void handle_setvoltage(cmd_ctx_t *ctx)
{
    uint8_t  source = ctx->in_buf[ctx->in_idx++];
    uint16_t req_mV = (uint16_t)((ctx->in_buf[ctx->in_idx]   << 8) |
                                   ctx->in_buf[ctx->in_idx+1]);
    ctx->in_idx += 2;

    printf("[cmd] SET_VOLTAGE source=%u req=%u mV\n", source, req_mV);

    cmd_write_pos_header(ctx, TESTERETH_SET_VOLTAGE);
    ctx->resp_buf[ctx->resp_len++] = source;
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(req_mV >> 8);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(req_mV & 0xFF);

    if (source != SOURCE_TPS) {
        Gpio_SetPinValue(OUT_CHIP, 0, e_Gpio_Posn_12);
        ctx->resp_buf[ctx->resp_len++] = 0x02; /* not-TPS path */
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_last_applied_mV >> 8);
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_last_applied_mV & 0xFF);
        return;
    }

    if (source == s_last_source && req_mV == s_last_applied_mV) {
        /* Idempotent: same request as last applied — no re-apply needed. */
        ctx->resp_buf[ctx->resp_len++] = 0x03; /* unchanged */
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_last_applied_mV >> 8);
        ctx->resp_buf[ctx->resp_len++] = (uint8_t)(s_last_applied_mV & 0xFF);
        return;
    }

    uint32_t req_id    = power_src_signal_new_target(source, req_mV);
    uint16_t applied   = 0;
    int      wait_rc   = power_src_wait_applied(req_id, &applied, 100);

    ctx->resp_buf[ctx->resp_len++] = (wait_rc == 0) ? 0x00 : 0x01;
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(applied >> 8);
    ctx->resp_buf[ctx->resp_len++] = (uint8_t)(applied & 0xFF);

    if (wait_rc == 0) {
        s_last_source     = source;
        s_last_applied_mV = applied;
    }
}

#endif

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_RETRY_FF_ACK (0x4B) / TESTERETH_RETRY_SEQ_ACK (0x4D) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Acknowledge retry request (FF or SEQ).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x4B or 0x4D)
 * ```
 *
 * **Response Format:**
 * - None (handler sets retry flag only)
 *
 * **Side Effects:**
 * - Sets retry acknowledgment flag (tEth_set_ff_retry_ack or tEth_set_seq_retry_ack)
 * - Triggers retry logic in SD card thread (sdcard_tEth_set_ff_flags or sdcard_tEth_set_seq_flags)
 *
 * **Note:**
 * - No positive response sent (host expects retry to resume immediately)
 *
 * @param ctx Command context
 * @param blk_id Functional Block ID (0x4B or 0x4D)
 */
static void handle_retry_ack(cmd_ctx_t *ctx, uint8_t blk_id)
{
    /* TODO: Send positive ACK so host does not wait indefinitely.
     *
     * TODO: sdcard_tEth_set_ff_flags() / sdcard_tEth_set_seq_flags() were declared
     *   but never defined — linker error.  Replaced with the implemented
     *   accessors tEth_set_ff_retry_ack() / tEth_set_seq_retry_ack().
     *
     *  TODO: Setting a local static (now removed) did not propagate to
     *   tEth_get_ff_retry_ack() which reads the copy in Eth_testerapp.c.
     *   Now we call the shared setter directly.
     */
    if (blk_id == TESTERETH_RETRY_FF_ACK) {
        tEth_set_ff_retry_ack(true);
        sdcard_tEth_set_ff_flags();

    } else {
        tEth_set_seq_retry_ack(true);
        sdcard_tEth_set_seq_flags();
    }
    //cmd_write_pos_header(ctx, blk_id);
}

/* ───────────────────────────────────────────────────────────────────────── */
/* TESTERETH_RESET_FIRMWARE (0x18) */
/* ───────────────────────────────────────────────────────────────────────── */

/**
 * @brief Reset firmware state (test stuck, Xylon, logs).
 *
 * @details
 * **Request Format:**
 * ```
 * Byte 0: FunBlkID (0x18)
 * Byte 1: Reset subtype (TEST_STUCK_RESET, XYLON_STOP, LOGS_XYLON_STOP)
 * ```
 *
 * **Response Format (Positive):**
 * ```
 * [NestId | 0x58 | Reset_Subtype]
 * ```
 *
 * **Response Routing:**
 * - TEST_STUCK_RESET: Health socket
 * - XYLON_STOP: Health socket
 * - LOGS_XYLON_STOP: Health socket
 *
 * **Reset Subtypes:**
 *
 * **TEST_STUCK_RESET:**
 * - Resets SD card state to SDCARD_WAITTOSTART
 * - Clears FF/GI/SEQ completion flags
 * - Resets token counter
 *
 * **XYLON_STOP:**
 * - Stops Xylon vector triggers (xylon_vec_trigger)
 * - Resets Xylon vector state (xylon_vec_reset)
 * - Shows Xylon vectors (xylon_vec_show)
 *
 * **LOGS_XYLON_STOP:**
 * - Stops all logging (dump, monitor, ADC logger, I2C logger)
 * - Stops Xylon vector triggers
 * - Resets Xylon vector state
 * - Sets global reset flag (Reset_flag = true)
 *
 * @param ctx Command context
 */
static void handle_reset_firmware(cmd_ctx_t *ctx)
{
    SubType_reset sub = (SubType_reset)ctx->in_buf[ctx->in_idx];

    switch (sub) {

        case TEST_STUCK_RESET: {
            SDCard_PrepareForSeqExecution();
            u8_ff_completed     = 0;
            u8_gi_seq_completed = 0;
            u8_vecshowflag      = 0;
            u16_CountNumberofTokens = 0;

            cmd_write_pos_header(ctx, TESTERETH_RESET_FIRMWARE);
            ctx->resp_buf[ctx->resp_len++] = ctx->in_buf[ctx->in_idx];
            /* Positive response → health socket. */
            TesterEth_PushData_Health(ctx->resp_buf, ctx->resp_len);
            ctx->resp_len = 0;
            ctx->suppress_auto_send = true;

            SDCard_SetSDCard_State_Status(SDCARD_WAITTOSTART);
            printf("[cmd] RESET: TEST_STUCK_RESET done\n");
            break;
        }

        case XYLON_STOP: {
            xylon_vec_trigger(1, 0); usleep(1000000);
            xylon_vec_trigger(2, 0); usleep(1000000);
            xylon_vec_reset();
            xylon_vec_show(0x0003);

            cmd_write_pos_header(ctx, TESTERETH_RESET_FIRMWARE);
            ctx->resp_buf[ctx->resp_len++] = ctx->in_buf[ctx->in_idx];
            /* Positive response → health socket. */
            ctx->push_health = true;
            printf("[cmd] RESET: XYLON_STOP done\n");
            break;
        }

        case LOGS_XYLON_STOP: {
            Reset_flag = true;
            stop_dump(0,0,0,0);
            stop_dump(1,0,0,0);
            if (mon.started)    monitor_system_stop();
            if (logger.running) ADC_Logger_stop_E();
            I2CLogger_Stop();
            xylon_vec_trigger(1, 0); usleep(1000000);
            xylon_vec_trigger(2, 0); usleep(1000000);
            xylon_vec_reset();
            xylon_vec_show(0x0003);

            cmd_write_pos_header(ctx, TESTERETH_RESET_FIRMWARE);
            ctx->resp_buf[ctx->resp_len++] = ctx->in_buf[ctx->in_idx];
            /* Positive response → health socket. */
            TesterEth_PushData_Health(ctx->resp_buf, ctx->resp_len);
            ctx->resp_len = 0;
            ctx->suppress_auto_send = true;
            printf("[cmd] RESET: LOGS_XYLON_STOP done\n");
            break;
        }

        default:
            cmd_write_neg_response(ctx, TESTERETH_RESET_FIRMWARE,
                                   0, TESTERETH_WRONG_RESET_CALL);
            break;
    }
}

/* --- TESTERETH_ETH_RESET (0x19) ------------------------------------ */
//static void handle_Eth_reset(cmd_ctx_t *ctx)
void handle_Eth_reset(void)
{   
    SubType_Eth_reset sub = (SubType_Eth_reset)1;
    uint8_t frame[ETH_DATALEN_MAX];
    uint16_t flen;
    switch (sub) {

        case ETH_RESET: {
            /*make the interafce down and 4s delay*/
            int ret = system("ifconfig eth0 down");
            if (ret == -1) {
                printf("[cmd] Etherent Interface down failed to Reset\n");
                flen = 0;
                /* Header: NestId */
                frame[flen++] = u8_NestId;
                frame[flen++] = 0x21; /* EthReset_CMD_BYTE */
                frame[flen++] = 0xFF; /*Indicates Negative response*/
                /* Iteration number: 4 bytes */
                flen += SharedLib_CopyVarToBuff(get_itr_no(SD_SEQ), &frame[flen], 4);
                TesterEth_PushData(frame, flen);
                
                break;
                }
            usleep(4000000);

            /*make the interafce up and 4s delay*/
            ret = system("ifconfig eth0 up");
            if (ret == -1) {
                printf("[cmd] Etherent Interface up failed to Reset\n");
                flen = 0;
                /* Header: NestId */
                frame[flen++] = u8_NestId;
                frame[flen++] = 0x21; /* EthReset_CMD_BYTE */
                frame[flen++] = 0xFF; /*Indicates Negative response*/
                /* Iteration number: 4 bytes */
                flen += SharedLib_CopyVarToBuff(get_itr_no(SD_SEQ), &frame[flen], 4);
                TesterEth_PushData(frame, flen);
                
                break;
            }
            usleep(4000000);
            
            if(ret >= 0 ) {
                printf("[cmd] Etherent Interface Resetted\n");
                flen = 0;
                /* Header: NestId */
                frame[flen++] = u8_NestId;
                frame[flen++] = 0x21; /* EthReset_CMD_BYTE */
                frame[flen++] = 0x00; /*Indicates Postive response*/
                /* Iteration number: 4 bytes */
                flen += SharedLib_CopyVarToBuff(get_itr_no(SD_SEQ), &frame[flen], 4);
                TesterEth_PushData(frame, flen);
            }
            break;
        }

        case CAN_RESET: {
            printf("[cmd] CAN reset \n");
            break;
        }

        case OTHERS: {
            printf("[cmd] other Reset for Future use \n");
            break;
        }

        default:
        printf("[cmd] default in Interface Function\n");
            /*cmd_write_neg_response(ctx, TESTERETH_ETH_RESET,
                                   0, TESTERETH_ETH_RESET_SYSTEMCALL_FAILED);*/
            break;
    }
}




// void handle_health_ack(cmd_ctx_t *ctx)
// {
//     printf("Health ACK received from dv\n");
//     bool is_error = hlth_ack_rcv(ctx->in_buf[ctx->in_idx]);
//     if(is_error)
//     handle_Eth_reset();
// }


/* ========================================================================= */
/* RESULT-FRAME STREAMING */
/* ========================================================================= */

/**
 * @brief Flush all pending test-result or file-readback data to TX queue.
 *
 * @details
 * Splits the result buffer into ETH_DATALEN_MAX-sized frames, each prefixed
 * with [NestId | rolling-counter]. Pushed to the HIGH TX queue so they
 * are sent ahead of any health packets but after any immediate ACKs.
 *
 * **Frame Format:**
 * ```
 * Byte 0: NestId
 * Byte 1: Frame counter (0x00..0xFF, rolling)
 * Byte 2..N: Data (up to CMD_MAX_BYTES_PER_FRAME bytes)
 * ```
 *
 * **Frame Counter:**
 * - Starts at CMD_FRAME_CTR_START (0x00)
 * - Increments to CMD_FRAME_CTR_END (0xFF)
 * - Wraps back to CMD_FRAME_CTR_START
 *
 * **Data Source:**
 * - Test results: SDCard_GetTestResultBuff()
 * - File readback: SD card file buffer
 *
 * **Side Effects:**
 * - Resets s_data_requested flag
 * - Sets SD card state to SDCARD_WAITTOSTART
 *
 * **Thread Safety:**
 * - Called from worker thread only (single-threaded)
 * - TX queue is thread-safe (internal locking)
 */
static void flush_result_frames(void)
{
    if (!s_data_requested) return;
    s_data_requested = false;

    const uint16_t per_frame = TESTERETH_MAXBUFFSIZEPERFRM - 2u; /* 2 = NestId + ctr */
    uint8_t       *src       = SDCard_GetTestResultBuff();
    uint16_t       total     = s_out_buf_size;
    uint16_t       offset    = 0;
    uint8_t        ctr       = TESTERETH_FRMCTRSTARTVAL;

    while (offset < total) {
        uint16_t chunk = (uint16_t)(total - offset);
        if (chunk > per_frame) chunk = per_frame;

        uint8_t frame[ETH_DATALEN_MAX];
        frame[0] = u8_NestId;
        frame[1] = ctr++;
        memcpy(&frame[2], &src[offset], chunk);
        tx_queue_push(frame, (uint16_t)(chunk + 2u));

        offset += chunk;
        if (ctr > TESTERETH_FRMCTRENDVAL)
            ctr = TESTERETH_FRMCTRSTARTVAL;
    }

    SDCard_SetSDCard_State_Status(SDCARD_WAITTOSTART);
}


/**
 * @brief Dispatch command from HEALTH queue (health worker thread).
 *
 * @details
 * **NEW in v2.5.0:** Separate dispatcher for health commands to avoid race conditions.
 *
 * This function is called ONLY from the health worker thread. It handles:
 * - 0x13: CAN_WAKEUP
 * - 0x15: RELAYCONTROL_RT
 * - 0x17: SET_VOLTAGE
 * - 0x18: RESET_FIRMWARE
 * - 0x60: ETH_HEALTH_PING_RESP
 *
 * **Thread Safety:**
 * - Called from ONLY ONE thread (health worker)
 * - No shared state with data dispatcher
 * - All responses go to health socket (ctx.push_health = true)
 *
 * **Design:**
 * - Identical structure to eth_cmd_dispatch_data()
 * - Forces ctx.push_health = true for all responses
 * - Only handles health commands (rejects others with error)
 *
 * @param slot Pointer to RX slot from health queue (must not be NULL)
 *
 * @pre slot != NULL
 * @pre slot->data contains valid command
 * @post Response sent to health socket
 *
 * @note This function NEVER accesses shared file handles or global state
 * that could conflict with data dispatcher.
 */
static void eth_cmd_dispatch_health(eth_rx_slot_t* slot)
{
    if (!slot) {
        fprintf(stderr, "[cmd_health] ERROR: Null RX slot received\n");
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Initialize command context (health-specific)
     * ═════════════════════════════════════════════════════════════════ */

    cmd_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.in_buf = slot->data;
    ctx.in_len = slot->len;
    ctx.in_idx = 0;
    ctx.from_health = true; /* Always true for health queue */

    /* Force all responses to health socket (non-negotiable for health commands) */
    ctx.push_health = true;

    /* First byte is the Functional Block ID. */
    uint8_t blk_id = ctx.in_buf[ctx.in_idx++];

    /* ═════════════════════════════════════════════════════════════════
     * Special case: ETH_HEALTH_PING_RESP (0x60)
     * ═════════════════════════════════════════════════════════════════ */

    if (blk_id == TESTERETH_HEALTH_ACK) { /* ETH_HEALTH_PING_RESP (0x20 + 0x40) */
        /* Process health ping response and return immediately */
        eth_health_process_ping_response(ctx.in_buf, ctx.in_len);
	    //handle_health_ack(&ctx) ;
        return; /* Exit immediately, no response sent, no index increment */
    }

    /* ═════════════════════════════════════════════════════════════════
     * Dispatch to health-specific handlers
     * ═════════════════════════════════════════════════════════════════ */

    switch ((TesterEth_FunBlockID)blk_id) {

    case TESTERETH_CAN_WAKEUP: /* 0x13 */
        handle_canwakeup(&ctx);
        break;

    case TESTERETH_RELAY_CAN_CONTROL: /* 0x15 */
        handle_can_relay_ctrl(&ctx);
        break;

    case TESTERETH_SET_VOLTAGE: /* 0x17 */
        handle_voltage_can_relay_ctrl(&ctx, blk_id);
        break;

    case TESTERETH_RESET_FIRMWARE: /* 0x18 */
        handle_reset_firmware(&ctx);
        break;

    default:
        /* ─────────────────────────────────────────────────────────────
         * Reject non-health commands with error response
         * ───────────────────────────────────────────────────────────── */
        cmd_write_neg_response(&ctx, blk_id, 0,
            TESTERETH_COMMANDNOTSUPPORTED);
        fprintf(stderr, "[cmd_health] ERROR: Non-health command 0x%02X "
            "received on health queue\n", blk_id);
        break;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Send response (unless handler suppressed auto-send)
     * ═════════════════════════════════════════════════════════════════ */

    if (ctx.suppress_auto_send)
        return; /* handler already pushed / cleared the buffer */

    if (ctx.resp_len > 1) {
        /* Always send to health socket (immediate, bypass queue) */
        TesterEth_PushData_Health(ctx.resp_buf, ctx.resp_len);
    }

    /* Health commands do not use result frames, so no flush needed */
}

/**
 * @brief Dispatch command from DATA queue (data worker thread).
 *
 * @details
 * **MODIFIED in v2.5.0:** Renamed from eth_cmd_dispatch() to eth_cmd_dispatch_data().
 *
 * This function is called ONLY from the data worker thread. It handles:
 * - 0x01-0x12: Standard data commands
 * - 0x14: GIC
 * - 0x16: SANITY_TEST
 * - 0x19: ETH_RESET
 * - 0x4B: RETRY_FF_ACK
 * - 0x4D: RETRY_SEQ_ACK
 *
 * **Thread Safety:**
 * - Called from ONLY ONE thread (data worker)
 * - No shared state with health dispatcher
 * - May access file handles, SD card, UART (safe because single-threaded)
 *
 * **Design:**
 * - Identical structure to original eth_cmd_dispatch()
 * - Rejects health commands (0x13, 0x15, 0x17, 0x18, 0x60) with error
 * - Respects ctx.push_health flag (some data commands may route to health)
 *
 * @param slot Pointer to RX slot from data queue (must not be NULL)
 *
 * @pre slot != NULL
 * @pre slot->data contains valid command
 * @post Response sent to appropriate socket (data or health)
 *
 * @note This function MAY access shared resources (SD card, UART) because
 * it's the ONLY data dispatcher thread.
 */
static void eth_cmd_dispatch_data(eth_rx_slot_t* slot)
{
    if (!slot) {
        fprintf(stderr, "[cmd_data] ERROR: Null RX slot received\n");
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Initialize command context (data-specific)
     * ═════════════════════════════════════════════════════════════════ */

    cmd_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.in_buf = slot->data;
    ctx.in_len = slot->len;
    ctx.in_idx = 0;
    ctx.from_health = slot->from_health;

    /* If the datagram arrived on the health socket every response for this
     * command must go back on the health socket. Set the flag now so
     * handlers do not need to set it individually — they may still set it
     * themselves for data-socket commands that also need health routing. */
    ctx.push_health = ctx.from_health;

    /* First byte is the Functional Block ID. */
    uint8_t blk_id = ctx.in_buf[ctx.in_idx++];

    /* ═════════════════════════════════════════════════════════════════
     * Reject health commands (should never happen due to routing)
     * ═════════════════════════════════════════════════════════════════ */

    if (blk_id == 0x60 || blk_id == 0x13 || blk_id == 0x15 ||
        blk_id == 0x17 || blk_id == 0x18) {
        cmd_write_neg_response(&ctx, blk_id, 0,
            TESTERETH_COMMANDNOTSUPPORTED);
        fprintf(stderr, "[cmd_data] ERROR: Health command 0x%02X "
            "received on data queue (routing bug)\n", blk_id);

        /* Send error response and return early */
        if (!ctx.suppress_auto_send && ctx.resp_len > 1) {
            if (ctx.push_health)
                TesterEth_PushData_Health(ctx.resp_buf, ctx.resp_len);
            else if (ctx.push_immediate)
                TesterEth_PushData(ctx.resp_buf, ctx.resp_len);
            else
                tx_queue_push(ctx.resp_buf, ctx.resp_len);
        }
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Dispatch to data-specific handlers
     * ═════════════════════════════════════════════════════════════════ */

    switch ((TesterEth_FunBlockID)blk_id) {

    case TESTERETH_READFWVERSION: /* 0x01 */
        handle_readfwversion(&ctx);
        break;

    case TESTERETH_RELAYCONTROL: /* 0x02 */
        handle_relaycontrol(&ctx, blk_id);
        break;

    case TESTERETH_MEASUREADC_VI: /* 0x03 */
        handle_measureadc(&ctx);
        break;

    case TESTERETH_DATASTREAMING: /* 0x04 */
        handle_datastreaming(&ctx);
        break;

    case TESTERETH_SET_OEM_MODULETYPE: /* 0x05 */
        handle_set_oem(&ctx);
        break;

    case TESTERETH_GET_OEM_MODULETYPE: /* 0x06 */
        handle_get_oem(&ctx);
        break;

    case TESTERETH_SELECTFILETYPE: /* 0x07 */
        handle_selectfiletype(&ctx);
        break;

    case TESTERETH_DOWNLOADFILETOSDCARD: /* 0x08 */
        handle_download(&ctx);
        break;

    case TESTERETH_ENDOFFILE: /* 0x09 */
        handle_endoffile(&ctx);
        break;

    case TESTERETH_READBACKFILEFROMSDCARD: /* 0x0A */
        handle_readback(&ctx);
        break;

        case TESTERETH_LOADFILETYPE:
            handle_loadff(&ctx,SD_FF);
            break;

    case TESTERETH_OPERATELED: /* 0x0C */
        /* Not implemented in hardware; intentional no-op. */
        break;

        case TESTERETH_TRIGGERSEQ:
            handle_triggerseq(&ctx,SD_SEQ);
            break;

    case TESTERETH_SET_DATE_TIME: /* 0x0E */
        handle_setdatetime(&ctx);
        break;

    case TESTERETH_CHECK_DISK_SIZE: /* 0x0F */
        handle_checkdisksize(&ctx);
        break;

    case TESTERETH_SOFT_RESET: /* 0x10 */
        handle_softreset(&ctx);
        break;

    case TESTERETH_GIC: /* 0x14 */
        handle_seq_variant(&ctx, TESTERETH_GIC,
            SDCARD_LOADGOLDSEQ, "GIC");
        break;

    case TESTERETH_SANITY_TEST: /* 0x16 */
    printf("[cmd] sanity cmd receive");
        handle_seq_variant(&ctx, TESTERETH_SANITY_TEST,
            SDCARD_SANITY_TEST, "SANITY_TEST");
        break;

    case TESTERETH_RETRY_FF_ACK: /* 0x4B */
    case TESTERETH_RETRY_SEQ_ACK: /* 0x4D */
        handle_retry_ack(&ctx, blk_id);
        break;

	/*This need to be remove from here and should be called in health Ack*/
    case TESTERETH_ETH_RESET: /* 0x19 */
        handle_Eth_reset();
        break;

    default:
        cmd_write_neg_response(&ctx, blk_id, 0,
            TESTERETH_COMMANDNOTSUPPORTED);
        fprintf(stderr, "[cmd_data] Unknown FunBlkID 0x%02X\n", blk_id);
        break;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Send response (unless handler suppressed auto-send)
     * ═════════════════════════════════════════════════════════════════ */

    if (ctx.suppress_auto_send)
        return; /* handler already pushed / cleared the buffer */

    if (ctx.resp_len > 1) {
        if (ctx.push_health)
            /* Send immediately on HEALTH socket (bypass queue) */
            TesterEth_PushData_Health(ctx.resp_buf, ctx.resp_len);
        else if (ctx.push_immediate)
            /* Send immediately on DATA socket (bypass queue) */
            TesterEth_PushData(ctx.resp_buf, ctx.resp_len);
        else
            /* Queue for TX thread (DATA socket) */
            tx_queue_push(ctx.resp_buf, ctx.resp_len);
    }

    /* Flush any pending result frames (after the ACK is queued). */
    flush_result_frames();
}

/* ========================================================================= */
/* WORKER THREAD */
/* ========================================================================= */

/**
 * @brief Initialize command handler module.
 *
 * @details
 * Resets all module-private state:
 * - Frame counters (s_frame_ctr, s_exp_frame_ctr, s_frames_rcvd)
 * - Data request flag (s_data_requested)
 * - Timestamp (s_seq_start_ts)
 * - Power supply cache (s_last_applied_mV, s_last_source)
 *
 * Must be called once before spawning eth_cmd_worker_thread().
 *
 * **Thread Safety:** Not thread-safe. Call from main thread only.
 */
void eth_cmd_handler_init(void)
{
    s_frame_ctr      = TESTERETH_FRMCTRSTARTVAL;
    s_exp_frame_ctr  = TESTERETH_FRMCTRSTARTVAL;
    s_frames_rcvd    = 0;
    s_data_requested = false;
    s_seq_start_ts   = 0;
    s_last_applied_mV = 0;
    s_last_source     = 0;
    printf("[cmd] handler initialised\n");
}

/**
 * @brief Data command worker thread entry point.
 *
 * @details
 * **NEW in v2.5.0:** Dedicated worker for data commands.
 *
 * **Processes Commands:**
 * - 0x01-0x12: Standard data commands
 * - 0x14: GIC
 * - 0x16: SANITY_TEST
 * - 0x19: ETH_RESET
 * - 0x4B: RETRY_FF_ACK
 * - 0x4D: RETRY_SEQ_ACK
 *
 * **Thread Lifecycle:**
 * 1. Infinite loop: eth_rx_queue_pop_data() → eth_cmd_dispatch()
 * 2. Blocks on data queue when empty (zero CPU)
 * 3. Wakes when data RX thread pushes command
 * 4. Never returns (infinite loop)
 *
 * **Performance:**
 * -  NEVER blocked by health commands
 * -  Response latency: <1ms (no voltage control delays)
 * -  Zero CPU when idle (blocked on condvar)
 *
 * **Thread Safety:**
 * - This is the ONLY thread that pops from data queue
 * - Multiple instances would race on queue (undefined behavior)
 *
 * @param arg Unused (pass NULL)
 * @return Never returns (infinite loop)
 *
 * @pre eth_rx_queue_init() called
 * @pre eth_cmd_handler_init() called
 *
 * @note Spawn exactly ONE instance of this thread.
 */
void* eth_cmd_worker_data_thread(void* arg)
{
    (void)arg;
    eth_rx_slot_t slot;

    printf("[cmd_data]  Data worker thread started (handles 0x01-0x12, 0x14, 0x16, etc.)\n");

    for (;;) {
        /* ═════════════════════════════════════════════════════════════
         * NEW  Pop from DATA queue only
         * ═════════════════════════════════════════════════════════════ */
        if (!eth_rx_queue_pop_data(&slot, 0 /* wait forever */))
            continue;

        /* Dispatch to handler (same logic as v2.4.26) */
        eth_cmd_dispatch_data(&slot);
    }

    return NULL;
}

/**
 * @brief Health command worker thread entry point.
 *
 * @details
 * **NEW in v2.5.0:** Dedicated worker for health commands.
 *
 * **Processes Commands:**
 * - 0x13: CAN_WAKEUP
 * - 0x15: RELAY_CAN_CONTROL
 * - 0x17: SET_VOLTAGE (may block 5ms)
 * - 0x18: RESET_FIRMWARE
 * - 0x60: ETH_HEALTH_PING_RESP (ping-pong response)
 *
 * **Thread Lifecycle:**
 * 1. Infinite loop: eth_rx_queue_pop_health() → eth_cmd_dispatch()
 * 2. Blocks on health queue when empty (zero CPU)
 * 3. Wakes when health RX thread pushes command
 * 4. Never returns (infinite loop)
 *
 * **Performance:**
 * -  May block 5ms during voltage control (0x17)
 * -  Does NOT affect data commands (isolated queue)
 * -  Zero CPU when idle (blocked on condvar)
 *
 * **Thread Safety:**
 * - This is the ONLY thread that pops from health queue
 * - Multiple instances would race on queue (undefined behavior)
 *
 * @param arg Unused (pass NULL)
 * @return Never returns (infinite loop)
 *
 * @pre eth_rx_queue_init() called
 * @pre eth_cmd_handler_init() called
 *
 * @note Spawn exactly ONE instance of this thread.
 */
void* eth_cmd_worker_health_thread(void* arg)
{
    (void)arg;
    eth_rx_slot_t slot;

    printf("[cmd_health]  Health worker thread started (handles 0x13, 0x15, 0x17, 0x18, 0x60)\n");
    printf("[cmd_health]  May block 5ms during voltage control (0x17) - does NOT affect data commands\n");

    for (;;) {
        /* ═════════════════════════════════════════════════════════════
         * NEW  Pop from HEALTH queue only
         * ═════════════════════════════════════════════════════════════ */
        if (!eth_rx_queue_pop_health(&slot, 0 /* wait forever */))
            continue;

        /* Dispatch to handler (same logic as v2.4.26) */
        eth_cmd_dispatch_health(&slot);
    }

    return NULL;
}



void reset_vol_wrapper(void){
    s_last_applied_mV = 0;
    s_last_source     = 0;
}

/**************************************************************************************/
/* @Function: get_tps_voltagesource                                                   */
/* @brief  : Function to return the voltage source which defines whether               */
/* it is tps or non tps path                                                          */
/* @return :  returns                                                       */
/**************************************************************************************/
uint8_t get_tps_voltagesource(void)
{
    return voltage_source;
}

/**************************************************************************************/
/* @Function: set_tps_voltagesource                                                   */
/* @brief  : This function is used to set the voltage source after stopped the test   */
/* reason is after stopping the the voltage is souce is not resetting it holds the    */
/* last tps source                                                                    */
/* @return :  returns                                                                 */
/**************************************************************************************/
void set_tps_voltagesource(void)
{
    voltage_source = 0x00;
    s_last_voltage_mV = 0xFFFF;
}

uint16_t get_tps_reqvoltage(void)
{
    return req_mV;
}
