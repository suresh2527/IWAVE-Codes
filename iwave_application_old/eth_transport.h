/**
 * @file eth_transport.h
 * @brief UDP socket layer for dual-channel Ethernet communication.
 *
 * @details
 * This module implements a dual-socket UDP transport layer with separate
 * channels for command/result traffic (DATA) and telemetry/health traffic (HEALTH).
 *
 * **Architecture Overview:**
 * ```
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ Board (10.0.0.<nest_id>) │
 * │ ├─ DATA socket (port 7665 + 2×nest_id) │
 * │ │ ├─ Command/result traffic │
 * │ │ ├─ 8 MB RX buffer (absorbs bursts) │
 * │ │ ├─ 4 MB TX buffer │
 * │ │ └─ Peer: 10.0.0.16:<data_port> │
 * │ └─ HEALTH socket (port data_port + 1) │
 * │ ├─ Telemetry/health traffic │
 * │ ├─ 256 KB RX buffer │
 * │ ├─ 256 KB TX buffer │
 * │ └─ Peer: 10.0.0.16:<health_port> │
 * └─────────────────────────────────────────────────────────────────┘
 * ↕ UDP
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ Host (10.0.0.16) │
 * │ ├─ DATA socket (port 7665 + 2×nest_id) │
 * │ └─ HEALTH socket (port data_port + 1) │
 * └─────────────────────────────────────────────────────────────────┘
 * ```
 *
 * **Port Allocation Formula:**
 * ```
 * DATA_PORT(nest_id) = 7665 + (2 × nest_id)
 * HEALTH_PORT(nest_id) = DATA_PORT(nest_id) + 1
 *
 * Examples:
 * nest_id=1 → DATA=7667, HEALTH=7668
 * nest_id=2 → DATA=7669, HEALTH=7670
 * nest_id=3 → DATA=7671, HEALTH=7672
 * ```
 *
 * **Why Separate Sockets?**
 * - Prevents traffic class interference (health bursts don't drop commands)
 * - Separate kernel receive queues (8 MB data, 256 KB health)
 * - Host-side filtering at socket level (no per-packet inspection)
 * - Independent QoS/DSCP settings per channel
 *
 * **Key Optimizations:**
 * - **OPT-T1:** MSG_CONFIRM removed (saves ~10µs per send)
 * - **OPT-T2:** Spinlock for peer updates (faster than mutex for 16-byte copy)
 * - **OPT-T3:** 8 MB RX buffer (absorbs bursts during slow SD/UART operations)
 * - **OPT-T4:** DSCP Expedited Forwarding (low-latency switch queue)
 *
 * **Thread Safety:**
 * - eth_transport_init(): Call once from main thread before spawning workers
 * - eth_health_transport_init(): Call once after eth_transport_init()
 * - eth_transport_update_peer(): Protected by spinlock (RX thread only)
 * - Eth_Write() / Eth_Write_Health(): Fully re-entrant (any thread)
 *
 * **Usage Example:**
 * ```c
 * // Initialization (main thread)
 * int data_fd = eth_transport_init(nest_id, "eth0");
 * int health_fd = eth_health_transport_init();
 *
 * // Send command response (worker thread)
 * EthHdlr_TransmitMessage_Struct msg;
 * msg.u8_Ethdata[0] = 0x41; // Positive response
 * Eth_Write(&msg, 1);
 *
 * // Send health telemetry (health thread)
 * EthHdlr_TransmitMessage_Struct health_msg;
 * health_msg.u8_Ethdata[0] = 0x01; // Health opcode
 * Eth_Write_Health(&health_msg, 10);
 * ```
 *
 * @author [Santosh]
 * @date 2026-03-26
 * @version 2.4.26
 */

#ifndef ETH_TRANSPORT_H
#define ETH_TRANSPORT_H

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include <stdint.h>
#include <stdbool.h>
#include <sys/socket.h>
#include <netinet/in.h>

/* ========================================================================= */
/* PORT ALLOCATION MACROS */
/* ========================================================================= */

/** @defgroup PORT_MACROS Port Allocation Macros
 * @{
 */

/**
 * @brief Calculate DATA socket port from nest ID.
 *
 * @details
 * Formula: 7665 + (2 × nest_id)
 *
 * **Examples:**
 * - nest_id=1 → 7667
 * - nest_id=2 → 7669
 * - nest_id=3 → 7671
 *
 * **Range:** 7665..7919 (supports nest_id 0..127)
 *
 * @param nest_id Board nest identifier (0..255)
 * @return DATA socket port number
 */
#define ETH_DATA_PORT(nest_id) (7665U + (2U * (uint16_t)(nest_id)))

/**
 * @brief Calculate HEALTH socket port from nest ID.
 *
 * @details
 * Formula: DATA_PORT + 1
 *
 * **Examples:**
 * - nest_id=1 → 7668
 * - nest_id=2 → 7670
 * - nest_id=3 → 7672
 *
 * **Range:** 7666..7920 (supports nest_id 0..127)
 *
 * @param nest_id Board nest identifier (0..255)
 * @return HEALTH socket port number
 */
#define ETH_HEALTH_PORT(nest_id) (ETH_DATA_PORT(nest_id) + 1U)

/** @} */ /* PORT_MACROS */

/* ========================================================================= */
/* SOCKET BUFFER SIZES */
/* ========================================================================= */

/** @defgroup SOCKET_BUFFERS Socket Buffer Sizes
 * @{
 */

/**
 * @brief Kernel receive buffer for DATA socket (bytes).
 *
 * @details
 * **Size:** 8 MB (8,388,608 bytes)
 *
 * **Purpose:**
 * - Absorbs bursts while worker thread processes slow commands
 * - Prevents kernel-side drops during SD card writes (50-200ms)
 * - Prevents kernel-side drops during UART transfers (10-100ms)
 *
 * **Tuning:**
 * - Increase if: Kernel drops observed in netstat -su
 * - Decrease if: RAM constrained (embedded systems)
 *
 * **Kernel Behavior:**
 * - Actual size = 2 × requested (kernel doubles for metadata)
 * - Logged at init for field diagnostics
 *
 * @note OPT-T3: Large buffer is key to zero-drop operation.
 */
#define ETH_SO_RCVBUF_SIZE (8 * 1024 * 1024)

/**
 * @brief Kernel send buffer for DATA socket (bytes).
 *
 * @details
 * **Size:** 4 MB (4,194,304 bytes)
 *
 * **Purpose:**
 * - Buffers TX queue bursts (multi-frame responses)
 * - Prevents sendto() blocking on full NIC TX ring
 *
 * **Tuning:**
 * - Increase if: sendto() returns ENOBUFS frequently
 * - Decrease if: RAM constrained
 */
#define ETH_SO_SNDBUF_SIZE (4 * 1024 * 1024)

/**
 * @brief Kernel receive buffer for HEALTH socket (bytes).
 *
 * @details
 * **Size:** 256 KB (262,144 bytes)
 *
 * **Purpose:**
 * - Health packets are small (10-100 bytes) and infrequent (60s interval)
 * - Smaller buffer sufficient for this traffic class
 *
 * **Tuning:**
 * - Increase if: Health packets dropped (unlikely)
 * - Decrease if: RAM constrained
 */
#define ETH_HEALTH_SO_RCVBUF_SIZE (256 * 1024)

/**
 * @brief Kernel send buffer for HEALTH socket (bytes).
 *
 * @details
 * **Size:** 256 KB (262,144 bytes)
 *
 * **Purpose:**
 * - Buffers health telemetry frames
 * - Smaller buffer sufficient for low-frequency traffic
 */
#define ETH_HEALTH_SO_SNDBUF_SIZE (256 * 1024)

/** @} */ /* SOCKET_BUFFERS */

/* ========================================================================= */
/* RETRY PARAMETERS */
/* ========================================================================= */

/** @defgroup RETRY_PARAMS Retry Parameters for sendto()
 * @{
 */

/**
 * @brief Maximum sendto() retry attempts.
 *
 * @details
 * Retries on transient errors (EAGAIN, EWOULDBLOCK, ENOBUFS).
 * Permanent errors (ENETUNREACH, EHOSTUNREACH) fail immediately.
 *
 * **Total Timeout:** ~210ms (with exponential backoff)
 */
#define ETH_WRITE_MAX_RETRY 10

/**
 * @brief Initial backoff delay (microseconds).
 *
 * @details
 * Doubled on each retry (exponential backoff).
 * First retry: 500µs, second: 1ms, third: 2ms, etc.
 */
#define ETH_WRITE_BACKOFF_US 500U

/**
 * @brief Maximum backoff delay cap (microseconds).
 *
 * @details
 * Prevents exponential backoff from growing unbounded.
 * Caps at 20ms per retry attempt.
 */
#define ETH_WRITE_BACKOFF_CAP_US 20000U

/** @} */ /* RETRY_PARAMS */

/* ========================================================================= */
/* PROTOCOL CONSTANTS */
/* ========================================================================= */

/** @defgroup PROTOCOL_CONSTANTS Protocol Constants
 * @{
 */

/**
 * @brief Maximum payload size (bytes).
 *
 * @details
 * **Size:** 1400 bytes
 *
 * **Rationale:**
 * - Ethernet MTU: 1500 bytes
 * - IP header: 20 bytes
 * - UDP header: 8 bytes
 * - Payload: 1500 - 20 - 8 = 1472 bytes
 * - Safety margin: 1472 - 72 = 1400 bytes (avoids fragmentation)
 *
 * **Fragmentation:**
 * - Payloads > 1400 bytes may fragment (performance penalty)
 * - Fragmented packets more likely to drop (any fragment loss = total loss)
 *
 * @note Keep below 1400 to avoid IP fragmentation.
 */
#define ETH_DATALEN_MAX 1400U

/** @} */ /* PROTOCOL_CONSTANTS */

/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief Transmit message wrapper.
 *
 * @details
 * Encapsulates a UDP payload with optional channel selector.
 *
 * **Size:** 1401 bytes (1 + 1400)
 *
 * **Usage:**
 * ```c
 * EthHdlr_TransmitMessage_Struct msg;
 * msg.u8_ETHChannel = 0; // Reserved
 * msg.u8_Ethdata[0] = 0x41; // Positive response
 * msg.u8_Ethdata[1] = 0x01; // Functional Block ID
 * Eth_Write(&msg, 2);
 * ```
 */
typedef struct {
    /**
     * @brief Reserved / channel selector.
     *
     * Currently unused. Reserved for future multi-channel support.
     */
    uint8_t u8_ETHChannel;

    /**
     * @brief Payload bytes.
     *
     * Raw UDP payload (no framing, no headers).
     * First byte typically: Functional Block ID or response code.
     */
    uint8_t u8_Ethdata[ETH_DATALEN_MAX];

} EthHdlr_TransmitMessage_Struct;

/* ========================================================================= */
/* DATA CHANNEL API */
/* ========================================================================= */

/**
 * @brief Initialize DATA UDP socket.
 *
 * @details
 * Creates a UDP socket, applies socket options, and binds to:
 * - Local: 10.0.0.<nest_id>:ETH_DATA_PORT(nest_id)
 * - Peer: 10.0.0.16:ETH_DATA_PORT(nest_id)
 *
 * **Socket Options Applied:**
 * - SO_REUSEADDR: Allow rapid rebind after restart
 * - IP_TOS: DSCP Expedited Forwarding (0xB8) for low-latency switch queue
 * - SO_PRIORITY: OS TX scheduling priority (6)
 * - SO_RCVBUF: 8 MB receive buffer
 * - SO_SNDBUF: 4 MB send buffer
 * - SO_BINDTODEVICE: Bind to specific NIC (if bind_iface provided)
 *
 * **Initialization Sequence:**
 * 1. Create UDP socket (AF_INET, SOCK_DGRAM)
 * 2. Apply socket options
 * 3. Bind to local address
 * 4. Pre-populate peer address (10.0.0.16)
 * 5. Send hello frame (board IP string)
 * 6. Initialize spinlock for peer updates
 *
 * **Error Handling:**
 * - Socket creation failure: Returns -1
 * - Bind failure: Returns -1
 * - Spinlock init failure: Returns -1
 *
 * **Thread Safety:**
 * - Not thread-safe. Call once from main thread before spawning workers.
 *
 * @param nest_id Board nest identifier (0..255)
 * @param bind_iface Network interface name (e.g., "eth0"); may be NULL
 * @return Open socket fd on success, -1 on error
 *
 * @pre nest_id valid (0..255)
 * @pre bind_iface is NULL or valid interface name
 * @post DATA socket created, bound, and ready for I/O
 * @post Peer address set to 10.0.0.16:ETH_DATA_PORT(nest_id)
 * @post Spinlock initialized for peer updates
 *
 * @note Call exactly once at application startup.
 * @note Save returned fd for recvfrom() in RX thread.
 */
int eth_transport_init(uint8_t nest_id, const char *bind_iface);

/**
 * @brief Atomically update cached remote (host) address for DATA socket.
 *
 * @details
 * Called by RX thread on each received datagram to update peer address.
 * Uses spinlock (OPT-T2) for fast 16-byte struct copy.
 *
 * **Spinlock vs Mutex:**
 * - Critical section: 16-byte memcpy (~10ns on modern CPU)
 * - Spinlock: ~50ns overhead (no kernel scheduler)
 * - Mutex: ~500ns overhead (kernel scheduler, context switch)
 * - Speedup: 10× faster for this use case
 *
 * **Thread Safety:**
 * - Protected by spinlock (s_data_peer_lock)
 * - May be called from RX thread only (single writer)
 * - Read by TX thread via Eth_Write() (multiple readers OK)
 *
 * @param addr Pointer to new peer address (must not be NULL)
 *
 * @pre eth_transport_init() called (spinlock initialized)
 * @pre addr != NULL
 * @post s_data_peer updated atomically
 *
 * @note Called from eth_rx_recv_thread() on every received packet.
 */
void eth_transport_update_peer(const struct sockaddr_in *addr);

/**
 * @brief Send data via DATA socket with exponential backoff retry.
 *
 * @details
 * Sends MsgLen bytes from st_ethMessage->u8_Ethdata via DATA socket.
 * Retries on transient errors (EAGAIN, EWOULDBLOCK, ENOBUFS) with
 * exponential backoff.
 *
 * **Retry Logic:**
 * ```
 * Attempt 1: Send → EAGAIN → sleep 500µs
 * Attempt 2: Send → EAGAIN → sleep 1ms
 * Attempt 3: Send → EAGAIN → sleep 2ms
 * Attempt 4: Send → EAGAIN → sleep 4ms
 * Attempt 5: Send → EAGAIN → sleep 8ms
 * Attempt 6: Send → EAGAIN → sleep 16ms
 * Attempt 7: Send → EAGAIN → sleep 20ms (capped)
 * Attempt 8: Send → EAGAIN → sleep 20ms
 * Attempt 9: Send → EAGAIN → sleep 20ms
 * Attempt 10: Send → EAGAIN → return -EAGAIN
 * ```
 *
 * **Total Timeout:** ~210ms (worst case)
 *
 * **Error Handling:**
 * - EINTR: Retry immediately (signal interruption)
 * - EAGAIN/EWOULDBLOCK/ENOBUFS: Exponential backoff retry
 * - ENETUNREACH/EHOSTUNREACH: Fail immediately (permanent error)
 * - Partial send: Fail immediately (UDP should never do this)
 *
 * **Thread Safety:**
 * - Fully re-entrant (may be called from any thread)
 * - Peer address snapshot taken under spinlock
 * - No shared state modified
 *
 * **Performance:**
 * - Typical latency: ~10µs (no retries)
 * - Worst-case latency: ~210ms (all retries exhausted)
 *
 * @param st_ethMessage Pointer to message structure (must not be NULL)
 * @param MsgLen Number of bytes to send (1..ETH_DATALEN_MAX)
 * @return Bytes sent on success, negative errno on failure
 *
 * @pre eth_transport_init() called
 * @pre st_ethMessage != NULL
 * @pre MsgLen > 0 && MsgLen <= ETH_DATALEN_MAX
 * @post MsgLen bytes sent to peer (or error returned)
 *
 * @retval >0 Bytes sent (should equal MsgLen)
 * @retval -EINVAL Invalid parameters (NULL pointer, MsgLen out of range)
 * @retval -ENOTCONN Peer address not set (should never happen)
 * @retval -EAGAIN All retries exhausted (TX ring full)
 * @retval -ENETUNREACH Network unreachable (cable unplugged?)
 * @retval -EHOSTUNREACH Host unreachable (routing issue?)
 *
 * @note OPT-T1: MSG_CONFIRM not used (saves ~10µs per send).
 */
int Eth_Write(EthHdlr_TransmitMessage_Struct *st_ethMessage, uint16_t MsgLen);

/**
 * @brief Get DATA socket file descriptor.
 *
 * @details
 * Returns the DATA socket fd for use by RX thread (recvfrom).
 *
 * @return DATA socket fd, or -1 if not initialized
 *
 * @pre eth_transport_init() called
 * @post No side effects
 *
 * @note Used by eth_rx_recv_thread() for recvfrom() calls.
 */
int eth_transport_get_sockfd(void);

/**
 * @brief Get const pointer to cached DATA peer address.
 *
 * @details
 * Returns a const pointer to the cached peer address (10.0.0.16:data_port).
 * Updated by eth_transport_update_peer() on each received packet.
 *
 * @return Const pointer to peer address
 *
 * @pre eth_transport_init() called
 * @post No side effects
 *
 * @warning Pointer is valid only while module is initialized.
 * @note For diagnostics/logging only. Do not modify returned struct.
 */
const struct sockaddr_in *eth_transport_get_peer(void);

/* ========================================================================= */
/* HEALTH CHANNEL API */
/* ========================================================================= */

/**
 * @brief Initialize HEALTH UDP socket.
 *
 * @details
 * Creates a separate UDP socket and binds to:
 * - Local: 10.0.0.<nest_id>:ETH_HEALTH_PORT(nest_id)
 * - Peer: 10.0.0.16:ETH_HEALTH_PORT(nest_id)
 *
 * **Socket Options Applied:**
 * - Same as DATA socket (SO_REUSEADDR, IP_TOS, SO_PRIORITY, SO_BINDTODEVICE)
 * - SO_RCVBUF: 256 KB (smaller than DATA socket)
 * - SO_SNDBUF: 256 KB (smaller than DATA socket)
 *
 * **Initialization Sequence:**
 * 1. Verify eth_transport_init() called (reuses nest_id, bind_iface)
 * 2. Create UDP socket (AF_INET, SOCK_DGRAM)
 * 3. Apply socket options
 * 4. Bind to local address
 * 5. Pre-populate peer address (10.0.0.16)
 *
 * **Error Handling:**
 * - eth_transport_init() not called: Returns -1
 * - Socket creation failure: Returns -1
 * - Bind failure: Returns -1
 *
 * **Thread Safety:**
 * - Not thread-safe. Call once from main thread after eth_transport_init().
 *
 * @return Open socket fd on success, -1 on error
 *
 * @pre eth_transport_init() called (nest_id, bind_iface cached)
 * @post HEALTH socket created, bound, and ready for I/O
 * @post Peer address set to 10.0.0.16:ETH_HEALTH_PORT(nest_id)
 *
 * @note Call exactly once after eth_transport_init().
 * @note Save returned fd for recvfrom() in health RX thread.
 */
int eth_health_transport_init(void);

/**
 * @brief Send data via HEALTH socket with exponential backoff retry.
 *
 * @details
 * Identical to Eth_Write() but uses HEALTH socket fd and peer address.
 * See Eth_Write() documentation for retry logic and error handling.
 *
 * **Thread Safety:**
 * - Fully re-entrant (may be called from any thread)
 * - Peer address is fixed after init (no spinlock needed)
 * - No shared state modified
 *
 * @param st_ethMessage Pointer to message structure (must not be NULL)
 * @param MsgLen Number of bytes to send (1..ETH_DATALEN_MAX)
 * @return Bytes sent on success, negative errno on failure
 *
 * @pre eth_health_transport_init() called
 * @pre st_ethMessage != NULL
 * @pre MsgLen > 0 && MsgLen <= ETH_DATALEN_MAX
 * @post MsgLen bytes sent to peer (or error returned)
 *
 * @retval >0 Bytes sent (should equal MsgLen)
 * @retval -EINVAL Invalid parameters
 * @retval -EAGAIN All retries exhausted
 * @retval -ENETUNREACH Network unreachable
 *
 * @note Used by health_monitor() for periodic telemetry.
 */
int Eth_Write_Health(EthHdlr_TransmitMessage_Struct *st_ethMessage,
                     uint16_t MsgLen);

/**
 * @brief Get HEALTH socket file descriptor.
 *
 * @details
 * Returns the HEALTH socket fd for use by health RX thread (recvfrom).
 *
 * @return HEALTH socket fd, or -1 if not initialized
 *
 * @pre eth_health_transport_init() called
 * @post No side effects
 *
 * @note Used by eth_health_recv_thread() for recvfrom() calls.
 */
int eth_health_transport_get_sockfd(void);

/**
 * @brief Send ARP keepalive on DATA socket .
 *
 * Call every 45 seconds to prevent ARP cache expiration.
 */
void eth_transport_send_keepalive(void);

/**
 * @brief Drain DATA socket error queue .
 *
 * Call every 30 seconds to prevent ICMP rate-limit throttling.
 */
void eth_transport_drain_errors(void);

/**
 * @brief Send ARP keepalive on HEALTH socket .
 *
 * Call every 45 seconds to prevent ARP cache expiration.
 */
void eth_health_transport_send_keepalive(void);

/**
 * @brief Drain HEALTH socket error queue ).
 *
 * Call every 60 seconds to prevent ICMP rate-limit throttling.
 */
void eth_health_transport_drain_errors(void);


#endif /* ETH_TRANSPORT_H */
