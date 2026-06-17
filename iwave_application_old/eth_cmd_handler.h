/**
 * @file  eth_cmd_handler.h
 * @brief Command dispatcher — maps incoming Functional Block IDs to handlers.
 *
 * @details
 * This module implements the command processing layer for the Ethernet-based
 * test automation system. It provides:
 *
 * **Architecture:**
 * ```
 * eth_cmd_worker_thread()
 * └─ eth_rx_queue_pop() (blocks when idle)
 * └─ eth_cmd_dispatch() (selects handler by FunBlkID)
 * └─ handle_<CMD>() (one function per command)
 * └─ tx_queue_push() (queues response for TX thread)
 * ```
 *
 * **Threading Model:**
 * - Worker thread is the SOLE consumer of RX ring buffer (eth_rx_queue.h)
 * - Blocks on eth_rx_queue_pop() when idle (zero CPU usage)
 * - All responses pushed to TX queues (never blocks on network I/O)
 * - Handlers may call slow I/O (SD, UART, ADC, relay, GPIO)
 *
 * **Handler Rules:**
 * 1. NEVER call Eth_Write() or sendto() directly
 * 2. NEVER call recvfrom() — all input arrives via cmd_ctx_t
 * 3. MAY call SD, UART, ADC, relay, GPIO APIs (slow I/O is fine)
 * 4. Write response bytes into ctx->resp_buf / ctx->resp_len
 * 5. Set ctx->push_immediate = true for time-critical ACKs
 * 6. Set ctx->push_health = true to route response to health socket
 *
 * **Adding a New Command:**
 * 1. Add new ID to TesterEth_FunBlockID enum (Eth_testerapp.h)
 * 2. Implement handler function: `static void handle_<name>(cmd_ctx_t *ctx)`
 * 3. Add case to switch statement in eth_cmd_dispatch()
 * 4. Document command format and response in handler Doxygen comment
 *
 * @author [Santosh]
 * @date 2026-03-26
 * @version 2.4.26
 */

#ifndef ETH_CMD_HANDLER_H
#define ETH_CMD_HANDLER_H

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include <stdint.h>
#include <stdbool.h>
#include "eth_transport.h"   /* ETH_DATALEN_MAX */
#include "uart.h"
/* ========================================================================= */
/* CONSTANTS */
/* ========================================================================= */

/* -------------------------------------------------------------------------
 * Command context — passed to every handler function
 * ------------------------------------------------------------------------- */

/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief Command context — encapsulates one received command.
 *
 * @details
 * Passed to every handler function. The handler:
 * - Reads from @p in_buf / @p in_len (input datagram)
 * - Writes response into @p resp_buf, incrementing @p resp_len
 * - Sets flags to control dispatcher behavior
 *
 * The dispatcher sends the response after the handler returns (unless
 * @p suppress_auto_send is set).
 *
 * **Thread Safety:** Each command gets its own context (stack-allocated),
 * so handlers do not need locking for ctx fields.
 */
typedef struct {
    /* ─────────────────────────────────────────────────────────────────── */
    /* Input (read-only for handlers) */
    /* ─────────────────────────────────────────────────────────────────── */

    /** Raw received bytes (entire datagram from RX queue) */
    uint8_t *in_buf;

    /** Number of valid bytes in in_buf */
    uint16_t in_len;

    /** Current parse position in in_buf (incremented by handler) */
    uint16_t in_idx;

    ///** True if datagram arrived on health socket (forces health routing) */
    //bool from_health;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Output (written by handlers) */
    /* ─────────────────────────────────────────────────────────────────── */

    /** Response buffer being built (max ETH_DATALEN_MAX bytes) */
    uint8_t resp_buf[ETH_DATALEN_MAX];

    /** Number of bytes written to resp_buf so far */
    uint16_t resp_len;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Flags (set by handlers to modify dispatcher behavior) */
    /* ─────────────────────────────────────────────────────────────────── */

    /**
     * @brief Send response immediately via TesterEth_PushData().
     *
     * Use for time-critical ACKs (LOADFF, TRIGGERSEQ) that must reach
     * the host before slow I/O begins. Bypasses TX queue.
     */
    bool push_immediate;

    /**
     * @brief Handler manages sending itself; dispatcher skips auto-send.
     *
     * Use when handler already pushed response or cleared buffer
     * (e.g., RESET_FIRMWARE, STOPEXECUTION).
     */
    bool suppress_auto_send;

    /**
     * @brief Route response to health socket instead of data socket.
     *
     * Automatically set if datagram arrived on health socket.
     * Handlers may also set it explicitly (e.g., CAN_WAKEUP).
     */
    bool push_health;

    bool from_health;

} cmd_ctx_t;

/* -------------------------------------------------------------------------
 * Public API
 * ------------------------------------------------------------------------- */

/**
 * @brief Initialize command handler module.
 *
 * @details
 * Resets all module-private state (frame counters, flags, timestamps).
 * Must be called once before spawning eth_cmd_worker_thread().
 *
 * **Thread Safety:** Not thread-safe. Call from main thread only.
 *
 * @pre None
 * @post Module ready for command processing
 */
void eth_cmd_handler_init(void);

/**
 * @brief Command worker thread entry point.
 *
 * @details
 * Infinite loop that:
 * 1. Blocks on eth_rx_queue_pop() (zero CPU when idle)
 * 2. Dispatches command to handler based on Functional Block ID
 * 3. Sends response via TX queue (or immediately if flagged)
 * 4. Flushes any pending result frames
 *
 * **Thread Safety:** This is the ONLY thread that calls eth_rx_queue_pop().
 * Multiple instances would race on the RX queue.
 *
 * @param arg Unused; pass NULL
 * @return Never returns (infinite loop)
 *
 * @note Spawn exactly ONE instance of this thread.
 */
void *eth_cmd_worker_thread(void *arg);

void* eth_cmd_worker_data_thread(void* arg);

void* eth_cmd_worker_health_thread(void* arg);
/**
 * @brief Write positive response header into command context.
 *
 * @details
 * Appends [NestId | (FunBlkID + 0x40)] to ctx->resp_buf.
 * Handler should call this first, then append payload bytes.
 *
 * **Example:**
 * ```c
 * cmd_write_pos_header(ctx, TESTERETH_READFWVERSION);
 * ctx->resp_buf[ctx->resp_len++] = 0x03; // Month
 * ctx->resp_buf[ctx->resp_len++] = 0x17; // Day
 * ```
 *
 * @param ctx Command context (resp_buf/resp_len modified)
 * @param blk_id Functional Block ID of current command
 *
 * @pre ctx != NULL
 * @post ctx->resp_len incremented by 2
 */
void cmd_write_pos_header(cmd_ctx_t *ctx, uint8_t blk_id);

/**
 * @brief Write negative response (NRC) into command context.
 *
 * @details
 * Format: [NestId | 0x7F | FunBlkID | opt_spl_data | error_string]
 *
 * The error string is looked up from k_err_strings[] table.
 * If err_code is out of range, defaults to "Unknown error".
 *
 * **Example:**
 * ```c
 * cmd_write_neg_response(ctx, TESTERETH_LOADFILETYPE,
 * 0, TESTERETH_ALREADYEXECUTING);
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
 */
uint16_t cmd_write_neg_response(cmd_ctx_t *ctx, uint8_t blk_id,
                                uint8_t spl_data, uint8_t err_code);
void handle_Eth_reset(void);
void reset_vol_wrapper(void);
void health_ack_rcv(void);
uint8_t get_tps_voltagesource(void);
void set_tps_voltagesource(void);
uint16_t get_tps_reqvoltage(void);

#endif /* ETH_CMD_HANDLER_H */
