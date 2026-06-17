/**
 * @file eth_rx_queue.h
 * @brief Thread-safe RX ring buffer for decoupling network I/O from command processing.
 *
 * @details
 * **NEW in v2.5.0:** Dual queue architecture for data/health command isolation.
 *
 * This module implements TWO independent SPSC ring buffers:
 * - **g_rx_queue:** Data commands (0x01-0x12, 0x14, 0x16, 0x19, 0x4B, 0x4D)
 * - **g_rx_queue_health:** Health commands (0x13, 0x15, 0x17, 0x18, 0x60)
 *
 * **Problem Solved:**
 * ```
 * Original Design (Single Queue):
 * ┌─────────────────────────────────────────────────────────────┐
 * │ recvfrom() → process command → SD I/O → UART → recvfrom() │
 * └─────────────────────────────────────────────────────────────┘
 * ↑ ↑
 * └─ 50ms gap (packets dropped) ──────────┘
 *
 * New Design (Dual Queue Pipeline):
 * ┌─────────────────┐ ┌──────────────────────────────┐
 * │ RX Thread │ ──data──→│ Data Worker Thread │
 * │ recvfrom() loop │ queue │ pop → dispatch → SD/UART │
 * │ │ ──health─→│ Health Worker Thread │
 * └─────────────────┘ queue │ pop → dispatch (may block) │
 * └──────────────────────────────┘
 * ↑ ↑
 * └─ 2µs latency └─ No cross-blocking
 * ```
 *
 * **Architecture:**
 * ```
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ eth_rx_recv_thread() (DATA socket, port 5000) │
 * │ ├─ recvfrom() → eth_rx_queue_push() → auto-route │
 * │ └─ Loop latency: ~2µs (no processing, no locks held) │
 * └─────────────────────────────────────────────────────────────────┘
 * ↓ (auto-routing based on command ID)
 * ┌──────────────────────┐ ┌──────────────────────┐
 * │ g_rx_queue │ │ g_rx_queue_health │
 * │ (data commands) │ │ (health commands) │
 * └──────────────────────┘ └──────────────────────┘
 * ↓ ↓
 * ┌──────────────────────┐ ┌──────────────────────┐
 * │ Data Worker Thread │ │ Health Worker Thread │
 * │ eth_rx_queue_pop() │ │ eth_rx_queue_pop_... │
 * │ ✅ NEVER BLOCKED │ │ ⚠️ May block 5ms │
 * └──────────────────────┘ └──────────────────────┘
 * ```
 *
 * **Ring Buffer Design:**
 * - Fixed-size array of ETH_RX_QUEUE_DEPTH slots (64 slots = ~90 KB RAM per queue)
 * - Each slot: ETH_DATALEN_MAX bytes (1400) + metadata (peer address, length)
 * - Head/tail counters: uint32_t modulo DEPTH (wrap-around safe)
 * - Mutex + condvar: coordinates producer (RX) and consumer (WORKER)
 * - Overwrite policy: When full, oldest slot is overwritten (UDP semantics)
 *
 * **Performance:**
 * - RX thread loop latency: ~2µs (recvfrom → push → signal)
 * - Worker thread wake latency: ~50µs (condvar signal → dispatch)
 * - Zero CPU when idle (both threads blocked on syscalls)
 * - Kernel socket buffer (8 MB) absorbs bursts during heavy processing
 *
 * **Thread Safety:**
 * - eth_rx_queue_push(): Called ONLY from RX threads (producer)
 * - eth_rx_queue_pop(): Called ONLY from data worker thread (consumer)
 * - eth_rx_queue_pop_data(): Alias for eth_rx_queue_pop() (backward compat)
 * - eth_rx_queue_pop_health(): Called ONLY from health worker thread (consumer)
 * - SPSC pattern minimizes contention (mutex held for ~1µs per operation)
 *
 * **Usage Example:**
 * ```c
 * // Initialization (main thread)
 * eth_rx_queue_init(); // Initializes BOTH queues
 * pthread_create(&rx_thread, NULL, eth_rx_recv_thread, NULL);
 * pthread_create(&health_thread, NULL, eth_health_recv_thread, NULL);
 * pthread_create(&data_worker, NULL, eth_cmd_worker_data_thread, NULL);
 * pthread_create(&health_worker, NULL, eth_cmd_worker_health_thread, NULL);
 *
 * // Data worker thread (eth_cmd_handler.c)
 * eth_rx_slot_t slot;
 * while (eth_rx_queue_pop_data(&slot, 0)) { // 0 = wait forever
 * dispatch_command(&slot);
 * }
 *
 * // Health worker thread (eth_cmd_handler.c)
 * eth_rx_slot_t slot;
 * while (eth_rx_queue_pop_health(&slot, 0)) { // 0 = wait forever
 * dispatch_command(&slot);
 * }
 * ```
 *
 * **Diagnostics:**
 * - eth_rx_queue_get_drops(): Returns data queue overwrite counter
 * - eth_rx_queue_get_drops_data(): Alias for eth_rx_queue_get_drops()
 * - eth_rx_queue_get_drops_health(): Returns health queue overwrite counter
 * - Logged every 100 drops to avoid console flooding
 * - Typical drop rate: 0 (kernel buffer absorbs bursts)
 *
 * @author [Your Team Name]
 * @date 2025-01-XX
 * @version 2.5.0 (Dual Queue Architecture)
 */

#ifndef ETH_RX_QUEUE_H
#define ETH_RX_QUEUE_H

#include <stdint.h>
#include <stdbool.h>
#include <netinet/in.h>
#include <pthread.h>
#include "eth_transport.h" /* ETH_DATALEN_MAX */

/* ========================================================================= */
/* CONSTANTS */
/* ========================================================================= */

/** @defgroup RX_QUEUE_CONSTANTS RX Queue Constants
 * @{
 */

/**
 * @brief Number of slots in the RX ring buffer.
 *
 * @details
 * Each slot is ~1.4 KB (ETH_DATALEN_MAX + metadata), so:
 * - 64 slots = ~90 KB RAM per queue
 * - 128 slots = ~180 KB RAM per queue
 * - 256 slots = ~360 KB RAM per queue
 *
 * **NEW in v2.5.0:** This depth applies to BOTH queues independently.
 * Total RAM: 2 * 64 * 1.4 KB = ~180 KB for dual queue architecture.
 *
 * **Sizing Guidelines:**
 * - Default (64): Handles bursts of ~64 packets during 50ms SD writes
 * - Increase if: Kernel buffer (8 MB) fills during long operations
 * - Decrease if: RAM is constrained (embedded systems)
 *
 * **Overwrite Policy:**
 * - When full, oldest slot is overwritten (head advances)
 * - Matches UDP semantics: prefer fresh commands over stale ones
 * - Drop counter incremented for diagnostics
 */
#define ETH_RX_QUEUE_DEPTH 64U

/**
 * @brief Drop counter logging interval (packets).
 *
 * Logs drop count every N overwritten slots to avoid console flooding.
 * Set to 1 to log every drop (debug mode).
 */
#define RX_QUEUE_DROP_LOG_INTERVAL 100U

/**
 * @brief Diagnostic logging interval for RX thread (packets).
 *
 * Logs packet count and drop stats every N received packets.
 */
#define RX_QUEUE_DIAG_LOG_INTERVAL 10000U

/**
 * @brief Diagnostic logging interval for health RX thread (packets).
 *
 * Health socket receives fewer packets, so log more frequently.
 */
#define RX_QUEUE_HEALTH_DIAG_LOG_INTERVAL 1000U

/** @} */ /* RX_QUEUE_CONSTANTS */

/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief One received UDP datagram (ring buffer slot).
 *
 * @details
 * Encapsulates a single received packet with metadata for routing and
 * response handling.
 *
 * **Size:** ~1.4 KB (1400 bytes data + 16 bytes metadata + padding)
 *
 * **Lifetime:**
 * 1. RX thread: recvfrom() → memcpy into slot → push to ring
 * 2. Worker thread: pop from ring → dispatch → response sent
 * 3. Slot reused (overwritten by next push at same tail index)
 */
typedef struct {
    /**
     * @brief Raw UDP payload bytes.
     *
     * Contains the complete Ethernet command frame:
     * - Byte 0: Functional Block ID (0x01..0x18, 0x60)
     * - Byte 1+: Command-specific data
     *
     * **Max Size:** ETH_DATALEN_MAX (1400 bytes)
     */
    uint8_t data[ETH_DATALEN_MAX];

    /**
     * @brief Number of valid bytes in @p data.
     *
     * Range: 1..ETH_DATALEN_MAX
     * Typically: 2..100 bytes (most commands are small)
     */
    uint16_t len;

    /**
     * @brief Sender's IP address and port.
     *
     * Captured from recvfrom() for response routing.
     * Used by eth_transport_update_peer() to set TX destination.
     */
    struct sockaddr_in peer;

    /**
     * @brief Socket source flag (routing hint).
     *
     * - false: Arrived on DATA socket (port 5000)
     * → Response sent via TesterEth_PushData() or tx_queue_push()
     * - true: Arrived on HEALTH socket (port 5001)
     * → Response sent via TesterEth_PushData_Health()
     *
     * **Commands Expected on Health Socket:**
     * - 0x13: CAN_WAKEUP
     * - 0x15: RELAYCONTROL_RT
     * - 0x17: SET_VOLTAGE
     * - 0x18: RESET_FIRMWARE
     * - 0x60: ETH_HEALTH_PING_RESP
     */
    bool from_health;

} eth_rx_slot_t;

/**
 * @brief RX ring buffer and synchronization primitives.
 *
 * @details
 * Single-producer/single-consumer (SPSC) ring buffer with mutex + condvar
 * for thread coordination.
 *
 * **NEW in v2.5.0:** TWO instances of this structure exist:
 * - g_rx_queue: Data commands
 * - g_rx_queue_health: Health commands
 *
 * **Producer:** eth_rx_recv_thread() and eth_health_recv_thread()
 * **Consumer:** eth_cmd_worker_data_thread() or eth_cmd_worker_health_thread()
 *
 * **Synchronization:**
 * - Mutex: Protects head/tail/count/drops (held for ~1µs per operation)
 * - Condvar: Signals worker when count goes 0 → 1 (avoids polling)
 * - Clock: CLOCK_MONOTONIC (immune to NTP adjustments)
 *
 * **Overwrite Policy:**
 * - When full (count == DEPTH), oldest slot is overwritten
 * - Head advances (consumer skips one slot)
 * - Drop counter incremented
 * - Logged every 100 drops
 *
 * **Memory Layout:**
 * - slots[]: 64 * 1.4 KB = ~90 KB
 * - head/tail/count/drops: 16 bytes
 * - mutex/condvar: ~48 bytes
 * - Total per queue: ~90 KB
 * - Total for dual queue: ~180 KB
 */
typedef struct {
    /**
     * @brief Ring buffer storage (fixed-size array).
     *
     * Indexed by tail (producer) and head (consumer).
     * Wrap-around: index % ETH_RX_QUEUE_DEPTH
     */
    eth_rx_slot_t slots[ETH_RX_QUEUE_DEPTH];

    /**
     * @brief Consumer read index (worker thread).
     *
     * Points to next slot to pop.
     * Incremented by eth_rx_queue_pop() or eth_rx_queue_pop_health().
     * Wrap-around: head = (head + 1) % RX_QUEUE_DEPTH
     *
     * **Access:** Protected by @p mutex
     */
    uint32_t head;

    /**
     * @brief Producer write index (RX threads).
     *
     * Points to next slot to push.
     * Incremented by eth_rx_queue_push().
     * Wrap-around: tail = (tail + 1) % ETH_RX_QUEUE_DEPTH
     *
     * **Access:** Protected by @p mutex
     */
    uint32_t tail;

    /**
     * @brief Number of slots currently occupied.
     *
     * Range: 0..ETH_RX_QUEUE_DEPTH
     * - 0: Ring empty (worker blocked on condvar)
     * - DEPTH: Ring full (next push overwrites oldest slot)
     *
     * **Access:** Protected by @p mutex
     */
    uint32_t count;

    /**
     * @brief Overwrite counter (diagnostics).
     *
     * Incremented each time a slot is overwritten (ring full).
     * Logged every RX_QUEUE_DROP_LOG_INTERVAL drops.
     * Typical value: 0 (kernel buffer absorbs bursts)
     *
     * **Access:** Protected by @p mutex
     */
    uint32_t drops;

    /**
     * @brief Mutex protecting ring state.
     *
     * Protects: head, tail, count, drops
     * Held for: ~1µs per push/pop operation
     * Contention: Minimal (SPSC pattern)
     */
    pthread_mutex_t mutex;

    /**
     * @brief Condition variable for worker wake-up.
     *
     * Signaled by eth_rx_queue_push() when count goes 0 → 1.
     * Worker thread waits on this condvar when ring is empty.
     *
     * **Clock:** CLOCK_MONOTONIC (set via pthread_condattr_setclock)
     * **Wake Latency:** ~50µs (signal → worker dispatch)
     */
    pthread_cond_t not_empty;

} eth_rx_queue_t;

/* ========================================================================= */
/* GLOBAL INSTANCES */
/* ========================================================================= */

/**
 * @brief Global RX ring buffer instance (DATA commands).
 *
 * @details
 * **UNCHANGED:** Existing variable name preserved for backward compatibility.
 *
 * Handles data commands:
 * - 0x01-0x12: Standard data commands
 * - 0x14: GIC
 * - 0x16: SANITY_TEST
 * - 0x19: ETH_RESET
 * - 0x4B: RETRY_FF_ACK
 * - 0x4D: RETRY_SEQ_ACK
 *
 * **Initialization:**
 * ```c
 * eth_rx_queue_init(); // Initializes BOTH queues
 * pthread_create(&rx_thread, NULL, eth_rx_recv_thread, NULL);
 * pthread_create(&data_worker, NULL, eth_cmd_worker_data_thread, NULL);
 * ```
 *
 * **Thread Safety:** Access via public API only (mutex-protected).
 */
extern eth_rx_queue_t g_rx_queue;

/**
 * @brief Global RX ring buffer instance (HEALTH commands).
 *
 * @details
 * **NEW in v2.5.0:** Separate queue for health commands.
 *
 * Handles health commands:
 * - 0x13: CAN_WAKEUP
 * - 0x15: RELAYCONTROL_RT
 * - 0x17: SET_VOLTAGE (may block 5ms)
 * - 0x18: RESET_FIRMWARE
 * - 0x60: ETH_HEALTH_PING_RESP (ping-pong response)
 *
 * **Initialization:**
 * ```c
 * eth_rx_queue_init(); // Initializes BOTH queues
 * pthread_create(&health_thread, NULL, eth_health_recv_thread, NULL);
 * pthread_create(&health_worker, NULL, eth_cmd_worker_health_thread, NULL);
 * ```
 *
 * **Thread Safety:** Access via public API only (mutex-protected).
 */
extern eth_rx_queue_t g_rx_queue_health;

/* ========================================================================= */
/* PUBLIC API */
/* ========================================================================= */

/**
 * @brief Initialize BOTH RX ring buffers and synchronization primitives.
 *
 * @details
 * **MODIFIED in v2.5.0:** Now initializes TWO queues instead of one.
 *
 * Must be called once before spawning RX or worker threads.
 * Initializes:
 * - g_rx_queue (data commands)
 * - mutex (default attributes)
 * - not_empty (CLOCK_MONOTONIC for NTP immunity)
 * - head = 0, tail = 0, count = 0, drops = 0
 * - g_rx_queue_health (health commands)
 * - mutex (default attributes)
 * - not_empty (CLOCK_MONOTONIC for NTP immunity)
 * - head = 0, tail = 0, count = 0, drops = 0
 *
 * **Condvar Clock:**
 * - Uses CLOCK_MONOTONIC (not CLOCK_REALTIME)
 * - Immune to NTP adjustments and wall-clock steps
 * - Ensures predictable timeout behavior
 *
 * **Thread Safety:** Not thread-safe. Call from main thread only.
 *
 * @pre None
 * @post g_rx_queue and g_rx_queue_health ready for pthread_create()
 *
 * @note Calling twice without eth_rx_queue_destroy() leaks mutex/condvar.
 */
void eth_rx_queue_init(void);

/**
 * @brief Push received datagram into appropriate queue (producer side).
 *
 * @details
 * **MODIFIED in v2.5.0:** Now routes to data or health queue based on command ID.
 *
 * Called exclusively from RX threads (eth_rx_recv_thread and
 * eth_health_recv_thread). If ring is full, oldest slot is overwritten
 * and drop counter incremented.
 *
 * **Routing Logic (NEW in v2.5.0):**
 * - Commands 0x13, 0x15, 0x17, 0x18, 0x60 → g_rx_queue_health
 * - All other commands → g_rx_queue
 * - Routing is AUTOMATIC (transparent to caller)
 *
 * **Overwrite Policy:**
 * - When count == ETH_RX_QUEUE_DEPTH, head advances (consumer skips one slot)
 * - Drop counter incremented
 * - Logged every RX_QUEUE_DROP_LOG_INTERVAL drops
 * - Matches UDP semantics: prefer fresh commands over stale ones
 *
 * **Condvar Signaling:**
 * - Signals not_empty only when count goes 0 → 1
 * - Avoids redundant wakeups when worker is already processing
 *
 * **Performance:**
 * - Mutex held for ~1µs (memcpy + counter updates)
 * - No blocking (always returns immediately)
 * - Zero CPU when ring is empty (worker blocked on condvar)
 *
 * **Thread Safety:**
 * - May be called from multiple RX threads (mutex-protected)
 * - Typical callers: eth_rx_recv_thread, eth_health_recv_thread
 *
 * @param data Pointer to raw received bytes (must not be NULL)
 * @param len Number of valid bytes in @p data (1..ETH_DATALEN_MAX)
 * @param peer Source address from recvfrom() (may be NULL)
 * @param from_health true if datagram arrived on health socket
 *
 * @pre data != NULL
 * @pre len > 0 && len <= ETH_DATALEN_MAX
 * @post Slot pushed to appropriate ring (or oldest slot overwritten if full)
 * @post Worker thread signaled if count was 0
 *
 * @note Silently ignores invalid parameters (data==NULL, len==0, len>MAX).
 */
void eth_rx_queue_push(const uint8_t *data, uint16_t len,
                       const struct sockaddr_in *peer, bool from_health);

/**
 * @brief Block until slot available in DATA queue, then pop (consumer side).
 *
 * @details
 * **UNCHANGED:** Function signature preserved for backward compatibility.
 * Now pops from g_rx_queue only (data commands).
 *
 * Called exclusively from data worker thread (eth_cmd_worker_data_thread).
 * Blocks on condvar when ring is empty, wakes when RX thread pushes.
 *
 * **Blocking Behavior:**
 * - timeout_ms == 0: Wait forever (typical usage)
 * - timeout_ms > 0: Wait up to N milliseconds, return false on timeout
 *
 * **Wake Conditions:**
 * - RX thread calls eth_rx_queue_push() → signals not_empty
 * - Timeout expires (if timeout_ms > 0)
 * - Spurious wakeup (pthread_cond_wait behavior)
 *
 * **Performance:**
 * - Mutex held for ~1µs (memcpy + counter updates)
 * - Wake latency: ~50µs (condvar signal → dispatch)
 * - Zero CPU when idle (blocked on condvar)
 *
 * **Thread Safety:**
 * - Must be called from ONLY ONE thread (single consumer)
 * - Multiple consumers would race on head index (undefined behavior)
 *
 * @param out Destination slot to fill (must not be NULL)
 * @param timeout_ms Maximum wait in milliseconds (0 = wait forever)
 * @return true if slot popped, false on timeout or error
 *
 * @pre out != NULL
 * @pre eth_rx_queue_init() called
 * @post out filled with oldest slot (if return true)
 * @post head advanced, count decremented
 *
 * @note Returns false immediately if out == NULL.
 */
bool eth_rx_queue_pop(eth_rx_slot_t *out, int timeout_ms);

/**
 * @brief Block until slot available in DATA queue, then pop (consumer side).
 *
 * @details
 * **NEW in v2.5.0:** Explicit alias for eth_rx_queue_pop() for clarity.
 *
 * Identical to eth_rx_queue_pop(). Provided for naming consistency with
 * eth_rx_queue_pop_health().
 *
 * @param out Destination slot to fill (must not be NULL)
 * @param timeout_ms Maximum wait in milliseconds (0 = wait forever)
 * @return true if slot popped, false on timeout or error
 *
 * @see eth_rx_queue_pop() for full documentation
 */
bool eth_rx_queue_pop_data(eth_rx_slot_t *out, int timeout_ms);

/**
 * @brief Block until slot available in HEALTH queue, then pop (consumer side).
 *
 * @details
 * **NEW in v2.5.0:** Dedicated pop function for health queue.
 *
 * Called exclusively from health worker thread (eth_cmd_worker_health_thread).
 * Blocks on condvar when ring is empty, wakes when RX thread pushes.
 *
 * **Blocking Behavior:**
 * - timeout_ms == 0: Wait forever (typical usage)
 * - timeout_ms > 0: Wait up to N milliseconds, return false on timeout
 *
 * **Wake Conditions:**
 * - RX thread calls eth_rx_queue_push() → signals not_empty
 * - Timeout expires (if timeout_ms > 0)
 * - Spurious wakeup (pthread_cond_wait behavior)
 *
 * **Performance:**
 * - Mutex held for ~1µs (memcpy + counter updates)
 * - Wake latency: ~50µs (condvar signal → dispatch)
 * - Zero CPU when idle (blocked on condvar)
 *
 * **Thread Safety:**
 * - Must be called from ONLY ONE thread (single consumer)
 * - Multiple consumers would race on head index (undefined behavior)
 *
 * @param out Destination slot to fill (must not be NULL)
 * @param timeout_ms Maximum wait in milliseconds (0 = wait forever)
 * @return true if slot popped, false on timeout or error
 *
 * @pre out != NULL
 * @pre eth_rx_queue_init() called
 * @post out filled with oldest slot (if return true)
 * @post head advanced, count decremented
 *
 * @note Returns false immediately if out == NULL.
 */
bool eth_rx_queue_pop_health(eth_rx_slot_t *out, int timeout_ms);

/**
 * @brief Get number of overwritten slots from DATA queue (diagnostics).
 *
 * @details
 * **UNCHANGED:** Function signature preserved for backward compatibility.
 * Now returns drops from g_rx_queue only (data commands).
 *
 * Returns the drop counter (number of times oldest slot was overwritten
 * due to ring being full). Typical value: 0 (kernel buffer absorbs bursts).
 *
 * **Thread Safety:** May be called from any thread (mutex-protected).
 *
 * @return Drop counter (0 = no drops)
 *
 * @pre eth_rx_queue_init() called
 */
uint32_t eth_rx_queue_get_drops(void);

/**
 * @brief Get number of overwritten slots from DATA queue (diagnostics).
 *
 * @details
 * **NEW in v2.5.0:** Explicit alias for eth_rx_queue_get_drops() for clarity.
 *
 * Identical to eth_rx_queue_get_drops(). Provided for naming consistency with
 * eth_rx_queue_get_drops_health().
 *
 * @return Drop counter (0 = no drops)
 *
 * @see eth_rx_queue_get_drops() for full documentation
 */
uint32_t eth_rx_queue_get_drops_data(void);

/**
 * @brief Get number of overwritten slots from HEALTH queue (diagnostics).
 *
 * @details
 * **NEW in v2.5.0:** Separate drop counter for health queue.
 *
 * Returns the drop counter for g_rx_queue_health (number of times oldest
 * slot was overwritten due to ring being full). Typical value: 0.
 *
 * **Thread Safety:** May be called from any thread (mutex-protected).
 *
 * @return Drop counter (0 = no drops)
 *
 * @pre eth_rx_queue_init() called
 */
uint32_t eth_rx_queue_get_drops_health(void);

/**
 * @brief Data-socket RX thread entry point.
 *
 * @details
 * **UNCHANGED:** eth_rx_queue_push() handles routing internally.
 *
 * Tight recvfrom() loop on the DATA socket (port 5000). Sets from_health=false
 * on every slot it pushes. eth_rx_queue_push() automatically routes to
 * appropriate queue based on command ID.
 *
 * **Thread Lifecycle:**
 * 1. Get DATA socket file descriptor (eth_transport_get_sockfd)
 * 2. Infinite loop:
 * a. recvfrom() → blocks until packet arrives
 * b. Update TX peer address (eth_transport_update_peer)
 * c. Push to ring buffer (eth_rx_queue_push, from_health=false)
 * d. Log diagnostics every RX_QUEUE_DIAG_LOG_INTERVAL packets
 * 3. Never returns (infinite loop)
 *
 * **Performance:**
 * - Loop latency: ~2µs (recvfrom → push → signal)
 * - Zero CPU when idle (blocked on recvfrom)
 * - No processing, no file I/O, no UART access
 *
 * **Error Handling:**
 * - recvfrom() error: Log and continue (transient errors)
 * - EINTR: Silently retry (signal interruption)
 * - Invalid socket: Log and exit thread
 *
 * **Thread Safety:**
 * - This is the ONLY thread that reads from DATA socket
 * - Multiple instances would race on socket (undefined behavior)
 *
 * @param arg Unused (pass NULL)
 * @return Never returns (infinite loop)
 *
 * @pre eth_rx_queue_init() called
 * @pre eth_transport_init() called (socket created)
 *
 * @note Spawn exactly ONE instance of this thread.
 */
void *eth_rx_recv_thread(void *arg);

/**
 * @brief Health-socket RX thread entry point.
 *
 * @details
 * **UNCHANGED:** eth_rx_queue_push() handles routing internally.
 *
 * Tight recvfrom() loop on the HEALTH socket (port 5001). Sets from_health=true
 * on every slot it pushes. eth_rx_queue_push() automatically routes to
 * appropriate queue based on command ID.
 *
 * **Thread Lifecycle:**
 * 1. Get HEALTH socket file descriptor (eth_health_transport_get_sockfd)
 * 2. Infinite loop:
 * a. recvfrom() → blocks until packet arrives
 * b. Push to ring buffer (eth_rx_queue_push, from_health=true)
 * c. Log diagnostics every RX_QUEUE_HEALTH_DIAG_LOG_INTERVAL packets
 * 3. Never returns (infinite loop)
 *
 * **Commands Expected on Health Socket:**
 * - 0x13: CAN_WAKEUP (enable/disable CAN wake-up frames)
 * - 0x15: RELAYCONTROL_RT (real-time relay control)
 * - 0x17: SET_VOLTAGE (may block 5ms)
 * - 0x18: RESET_FIRMWARE (test stuck reset, Xylon stop, logs stop)
 * - 0x60: ETH_HEALTH_PING_RESP (ping-pong response)
 *
 * **Response Routing:**
 * - from_health=true → dispatcher calls TesterEth_PushData_Health()
 * - Response sent to health socket (port 5001)
 * - Bypasses TX queue (immediate transmission)
 *
 * **Performance:**
 * - Loop latency: ~2µs (recvfrom → push → signal)
 * - Zero CPU when idle (blocked on recvfrom)
 * - No processing, no file I/O, no UART access
 *
 * **Error Handling:**
 * - recvfrom() error: Log and continue (transient errors)
 * - EINTR: Silently retry (signal interruption)
 * - Invalid socket: Log and exit thread
 *
 * **Thread Safety:**
 * - This is the ONLY thread that reads from HEALTH socket
 * - Multiple instances would race on socket (undefined behavior)
 *
 * @param arg Unused (pass NULL)
 * @return Never returns (infinite loop)
 *
 * @pre eth_rx_queue_init() called
 * @pre eth_health_transport_init() called (socket created)
 *
 * @note Spawn exactly ONE instance of this thread.
 */
void *eth_health_recv_thread(void *arg);

#endif /* ETH_RX_QUEUE_H */
