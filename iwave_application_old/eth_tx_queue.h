/**
 * @file eth_tx_queue.h
 * @brief Dual-priority TX queue for outbound UDP datagrams.
 *
 * @details
 * This module implements a dual-priority transmission queue system with separate
 * queues for control/result traffic (HIGH) and health/telemetry traffic (LOW).
 *
 * **Architecture Overview:**
 * ```
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ Application Threads │
 * │ ├─ Command worker → tx_queue_push() → HIGH queue │
 * │ └─ Health monitor → tx_queue_push_health() → LOW queue │
 * └─────────────────────────────────────────────────────────────────┘
 * ↓
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ TX Sender Thread (SCHED_FIFO priority 30) │
 * │ ├─ Phase 1: Drain HIGH queue (burst mode) │
 * │ │ └─ TesterEth_PushData() → Eth_Write() → DATA socket │
 * │ └─ Phase 2: Send one LOW item (when HIGH idle) │
 * │ └─ TesterEth_PushData_Health() → Eth_Write_Health() → HEALTH │
 * └─────────────────────────────────────────────────────────────────┘
 * ↓
 * ┌─────────────────────────────────────────────────────────────────┐
 * │ UDP Sockets │
 * │ ├─ DATA socket (10.0.0.<nest_id>:7665+2n) │
 * │ └─ HEALTH socket (10.0.0.<nest_id>:7666+2n) │
 * └─────────────────────────────────────────────────────────────────┘
 * ```
 *
 * **Queue Policies:**
 * - **HIGH queue (control/results):**
 * - Overflow policy: Drop OLDEST (freshest response always preserved)
 * - Rationale: Latest command response more valuable than stale ones
 * - Example: If queue full, drop oldest ACK to make room for newest
 *
 * - **LOW queue (health/telemetry):**
 * - Overflow policy: Drop INCOMING (when ≥50% full)
 * - Rationale: Health never crowds control traffic
 * - Example: If queue ≥64/128 items, reject new health packets
 *
 * **Scheduling Algorithm:**
 * ```
 * loop forever:
 * 1. Wait up to 5ms for HIGH item
 * 2. If HIGH item received:
 * a. Send it immediately
 * b. Burst-drain remaining HIGH items (non-blocking)
 * c. Loop back to step 1 (skip LOW queue)
 * 3. If HIGH timeout (no items):
 * a. Try one LOW item (non-blocking)
 * b. Loop back to step 1
 * ```
 *
 * **Key Optimizations:**
 * - **OPT-TX1:** SCHED_FIFO priority 30 (OS schedules TX thread first)
 * - **OPT-TX2:** Burst-drain HIGH queue (send all pending in one slice)
 * - **OPT-TX3:** CLOCK_MONOTONIC condvars (immune to NTP/DST adjustments)
 * - **OPT-TX4:** Smart overflow policies (HIGH=drop oldest, LOW=drop incoming)
 *
 * **Thread Safety:**
 * - All functions fully re-entrant (protected by per-queue mutexes)
 * - Safe to call from any thread (worker, health monitor, reset handler)
 * - Direct send functions (TesterEth_PushData*) use separate mutexes
 *
 * **Performance Characteristics:**
 * - HIGH latency: <1ms (bounded to single scheduling slice)
 * - LOW latency: <10ms (sent during HIGH idle periods)
 * - Throughput: ~100K packets/sec (limited by UDP socket, not queue)
 * - Memory: 128 items × 1400 bytes × 2 queues = ~350 KB
 *
 * **Usage Example:**
 * ```c
 * // Initialization (main thread)
 * eth_tx_queue_init();
 * pthread_create(&tid, NULL, tx_sender_thread, NULL);
 *
 * // Send command response (worker thread)
 * uint8_t response[10] = {0x41, 0x01, ...};
 * tx_queue_push(response, 10); // Queued, sent by TX thread
 *
 * // Send health telemetry (health monitor thread)
 * uint8_t health[20] = {0x01, ...};
 * tx_queue_push_health(health, 20); // Queued, sent when HIGH idle
 *
 * // Send critical ACK (bypass queue)
 * uint8_t ack[2] = {0x4B, 0x01};
 * TesterEth_PushData(ack, 2); // Sent immediately, no queuing
 * ```
 *
 * @author [Your Team Name]
 * @date 2025-01-XX
 * @version 2.4.26
 */

#ifndef ETH_TX_QUEUE_H
#define ETH_TX_QUEUE_H

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include "eth_transport.h" /* ETH_DATALEN_MAX, Eth_Write, Eth_Write_Health */

/* ========================================================================= */
/* QUEUE CONFIGURATION */
/* ========================================================================= */

/** @defgroup QUEUE_CONFIG Queue Configuration
 * @{
 */

/**
 * @brief Queue depth (number of items per queue).
 *
 * @details
 * **Size:** 128 items
 *
 * **Memory Usage:**
 * - Per queue: 128 items × 1400 bytes = 179,200 bytes (~175 KB)
 * - Total (2 queues): ~350 KB
 *
 * **Tuning:**
 * - Increase if: Drops observed in diagnostics (g_tx_q_high.drops)
 * - Decrease if: RAM constrained (embedded systems)
 *
 * **Overflow Behavior:**
 * - HIGH queue: Drops oldest (freshest response preserved)
 * - LOW queue: Drops incoming (when ≥50% full)
 *
 * @note Must be power of 2 for efficient modulo (% operator).
 */
#define TX_QUEUE_SIZE 128U

/**
 * @brief Maximum frame size (bytes per item).
 *
 * @details
 * **Size:** 1400 bytes (same as ETH_DATALEN_MAX)
 *
 * **Rationale:**
 * - Matches UDP payload limit (avoids fragmentation)
 * - Ethernet MTU: 1500 bytes
 * - IP header: 20 bytes
 * - UDP header: 8 bytes
 * - Payload: 1500 - 20 - 8 = 1472 bytes
 * - Safety margin: 1472 - 72 = 1400 bytes
 *
 * @note Frames > 1400 bytes may fragment (performance penalty).
 */
#define TX_MAX_FRAME ETH_DATALEN_MAX

/** @} */ /* QUEUE_CONFIG */

/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief One pending outbound datagram.
 *
 * @details
 * Encapsulates a single UDP payload waiting to be sent.
 *
 * **Size:** 1402 bytes (1400 + 2)
 *
 * **Lifecycle:**
 * 1. Allocated in queue array (tx_queue_t.queue[])
 * 2. Populated by tx_queue_push() or tx_queue_push_health()
 * 3. Consumed by tx_sender_thread()
 * 4. Sent via TesterEth_PushData() or TesterEth_PushData_Health()
 */
typedef struct {
    /**
     * @brief Payload data (raw UDP datagram).
     *
     * No framing, no headers. First byte typically: Functional Block ID
     * or response code.
     */
    uint8_t data[TX_MAX_FRAME];

    /**
     * @brief Payload length (bytes).
     *
     * Range: 1..TX_MAX_FRAME
     */
    uint16_t len;

} tx_item_t;

/**
 * @brief A single priority-level TX queue.
 *
 * @details
 * Implements a circular buffer with mutex-protected head/tail/count.
 * Condvar signals when items are added (wakes tx_sender_thread).
 *
 * **Size:** ~179 KB (128 items × 1402 bytes + metadata)
 *
 * **Concurrency:**
 * - Writers: Any thread (tx_queue_push, tx_queue_push_health)
 * - Reader: tx_sender_thread only
 * - Protection: mutex + condvar
 *
 * **Overflow Handling:**
 * - HIGH queue: Drop oldest (head++)
 * - LOW queue: Drop incoming (reject push)
 */
typedef struct {
    /**
     * @brief Circular buffer of pending items.
     */
    tx_item_t queue[TX_QUEUE_SIZE];

    /**
     * @brief Head index (next item to pop).
     *
     * Range: 0..TX_QUEUE_SIZE-1
     */
    uint32_t head;

    /**
     * @brief Tail index (next slot to push).
     *
     * Range: 0..TX_QUEUE_SIZE-1
     */
    uint32_t tail;

    /**
     * @brief Number of items currently in queue.
     *
     * Range: 0..TX_QUEUE_SIZE
     * Invariant: count == (tail - head + TX_QUEUE_SIZE) % TX_QUEUE_SIZE
     */
    uint32_t count;

    /**
     * @brief Diagnostic drop counter.
     *
     * Incremented on overflow (HIGH: oldest dropped, LOW: incoming dropped).
     * Never decremented. Wraps at UINT32_MAX.
     */
    uint32_t drops;

    /**
     * @brief Condvar clock type flag.
     *
     * - 0: CLOCK_REALTIME (default, affected by NTP/DST)
     * - 1: CLOCK_MONOTONIC (OPT-TX3, immune to time adjustments)
     */
    int cond_monotonic;

    /**
     * @brief Mutex protecting head/tail/count/drops.
     */
    pthread_mutex_t mutex;

    /**
     * @brief Condvar signaled when items added.
     *
     * Wakes tx_sender_thread() from pthread_cond_timedwait().
     */
    pthread_cond_t cond;

} tx_queue_t;

/* ========================================================================= */
/* GLOBAL QUEUE INSTANCES */
/* ========================================================================= */

/**
 * @defgroup GLOBAL_QUEUES Global Queue Instances
 * @{
 */

/**
 * @brief HIGH priority queue (control/results → DATA socket).
 *
 * @details
 * **Routing:** tx_sender_thread() → TesterEth_PushData() → Eth_Write() → DATA socket
 *
 * **Overflow Policy:** Drop OLDEST (freshest response preserved)
 *
 * **Usage:**
 * - Command responses (0x41, 0x42, ...)
 * - Test results (multi-frame transfers)
 * - Critical ACKs (retry acknowledgments)
 *
 * **Diagnostics:**
 * - g_tx_q_high.count: Current queue depth
 * - g_tx_q_high.drops: Total drops since init
 */
extern tx_queue_t g_tx_q_high;

/**
 * @brief LOW priority queue (health/telemetry → HEALTH socket).
 *
 * @details
 * **Routing:** tx_sender_thread() → TesterEth_PushData_Health() → Eth_Write_Health() → HEALTH socket
 *
 * **Overflow Policy:** Drop INCOMING (when ≥50% full)
 *
 * **Usage:**
 * - Periodic health telemetry (60s interval)
 * - Board status updates
 * - Diagnostic counters
 *
 * **Diagnostics:**
 * - g_tx_q_health.count: Current queue depth
 * - g_tx_q_health.drops: Total drops since init
 */
extern tx_queue_t g_tx_q_health;

/** @} */ /* GLOBAL_QUEUES */

/* ========================================================================= */
/* PUBLIC API */
/* ========================================================================= */

/**
 * @brief Initialize both TX queues with CLOCK_MONOTONIC condvars.
 *
 * @details
 * Resets queue state (head/tail/count/drops) and reinitializes condvars
 * with CLOCK_MONOTONIC (OPT-TX3).
 *
 * **Initialization Sequence:**
 * 1. Lock HIGH queue mutex
 * 2. Reset HIGH queue state (head=0, tail=0, count=0, drops=0)
 * 3. Unlock HIGH queue mutex
 * 4. Lock LOW queue mutex
 * 5. Reset LOW queue state
 * 6. Unlock LOW queue mutex
 * 7. Create condattr with CLOCK_MONOTONIC
 * 8. Destroy old condvars (if any)
 * 9. Reinitialize condvars with CLOCK_MONOTONIC
 * 10. Set cond_monotonic flags
 * 11. Destroy condattr
 *
 * **Why CLOCK_MONOTONIC?**
 * - Immune to NTP adjustments (time jumps)
 * - Immune to DST changes (daylight saving)
 * - Ensures timed waits are accurate (no spurious wakeups)
 *
 * **Thread Safety:**
 * - Not thread-safe. Call once from main thread before spawning workers.
 *
 * @pre No worker threads running (called before pthread_create)
 * @post Both queues reset and ready for use
 * @post Condvars use CLOCK_MONOTONIC
 *
 * @note Call exactly once at application startup.
 */
void eth_tx_queue_init(void);

/**
 * @brief Enqueue control/result datagram (HIGH priority → DATA socket).
 *
 * @details
 * Adds datagram to HIGH queue. If queue full, drops OLDEST item (OPT-TX4).
 * Signals condvar to wake tx_sender_thread().
 *
 * **Overflow Behavior:**
 * ```
 * if (count == TX_QUEUE_SIZE):
 * head++ // Drop oldest
 * count--
 * drops++
 * queue[tail] = new_item
 * tail++
 * count++
 * signal(cond)
 * ```
 *
 * **Thread Safety:**
 * - Fully re-entrant (protected by g_tx_q_high.mutex)
 * - Safe to call from any thread (worker, reset handler, etc.)
 *
 * **Performance:**
 * - Typical latency: <1µs (memcpy + mutex lock/unlock)
 * - Worst-case latency: <10µs (mutex contention)
 *
 * @param buf Pointer to datagram buffer (must not be NULL)
 * @param len Datagram length (1..TX_MAX_FRAME)
 *
 * @pre buf != NULL
 * @pre len > 0 && len <= TX_MAX_FRAME
 * @post Datagram queued (or oldest dropped if full)
 * @post tx_sender_thread() woken (if waiting)
 *
 * @note If queue full, oldest item silently dropped (check g_tx_q_high.drops).
 */
void tx_queue_push(uint8_t *buf, uint16_t len);

/**
 * @brief Enqueue health/telemetry datagram (LOW priority → HEALTH socket).
 *
 * @details
 * Adds datagram to LOW queue. If queue ≥50% full, drops INCOMING (OPT-TX4).
 * Signals condvar to wake tx_sender_thread().
 *
 * **Overflow Behavior:**
 * ```
 * if (count >= TX_QUEUE_SIZE / 2):
 * drops++
 * return // Drop incoming
 * queue[tail] = new_item
 * tail++
 * count++
 * signal(cond)
 * ```
 *
 * **Rationale:**
 * - Health never crowds control traffic
 * - 50% threshold ensures LOW queue never starves HIGH
 * - Dropped health packets are non-critical (next periodic send recovers)
 *
 * **Thread Safety:**
 * - Fully re-entrant (protected by g_tx_q_health.mutex)
 * - Safe to call from any thread (health monitor, etc.)
 *
 * @param buf Pointer to datagram buffer (must not be NULL)
 * @param len Datagram length (1..TX_MAX_FRAME)
 *
 * @pre buf != NULL
 * @pre len > 0 && len <= TX_MAX_FRAME
 * @post Datagram queued (or dropped if ≥50% full)
 * @post tx_sender_thread() woken (if waiting)
 *
 * @note If queue ≥50% full, incoming silently dropped (check g_tx_q_health.drops).
 */
void tx_queue_push_health(uint8_t *buf, uint16_t len);

/**
 * @brief Send datagram immediately on DATA socket (bypass queue).
 *
 * @details
 * Sends datagram directly via Eth_Write() without queuing. Used for
 * time-critical ACKs that must leave before any queued packets.
 *
 * **Use Cases:**
 * - Presence announcement (tEth_AnnouncePresence)
 * - Retry ACKs (RETRY_FF_ACK, RETRY_SEQ_ACK)
 * - Reset acknowledgments (RESET_FIRMWARE)
 *
 * **Thread Safety:**
 * - Fully re-entrant (protected by s_direct_data_mu)
 * - Safe to call from any thread (worker, reset handler, etc.)
 *
 * **Performance:**
 * - Typical latency: <100µs (memcpy + sendto)
 * - Worst-case latency: <1ms (sendto retry with backoff)
 *
 * @param buf Pointer to datagram buffer (must not be NULL)
 * @param len Datagram length (1..ETH_DATALEN_MAX)
 *
 * @pre buf != NULL
 * @pre len > 0 && len <= ETH_DATALEN_MAX
 * @post Datagram sent immediately (or error logged)
 *
 * @note Bypasses queue. Use sparingly (only for critical ACKs).
 */
void TesterEth_PushData(uint8_t *buf, uint16_t len);

/**
 * @brief Send datagram immediately on HEALTH socket (bypass queue).
 *
 * @details
 * Sends datagram directly via Eth_Write_Health() without queuing. Used by
 * health monitor thread for direct low-latency health frames.
 *
 * **Use Cases:**
 * - Immediate health responses (CAN_WAKEUP, RELAYCONTROL_RT, RESET_FIRMWARE)
 * - Critical telemetry (error conditions)
 *
 * **Thread Safety:**
 * - Fully re-entrant (protected by s_direct_health_mu)
 * - Safe to call from any thread (health monitor, etc.)
 *
 * @param buf Pointer to datagram buffer (must not be NULL)
 * @param len Datagram length (1..ETH_DATALEN_MAX)
 *
 * @pre buf != NULL
 * @pre len > 0 && len <= ETH_DATALEN_MAX
 * @post Datagram sent immediately (or error logged)
 *
 * @note Bypasses queue. Use sparingly (only for critical health frames).
 */
void TesterEth_PushData_Health(uint8_t *buf, uint16_t len);

/**
 * @brief TX sender thread (drains queues and sends datagrams).
 *
 * @details
 * Main transmission loop:
 * 1. Wait up to 5ms for HIGH item (pthread_cond_timedwait)
 * 2. If HIGH item received:
 * a. Send it via TesterEth_PushData()
 * b. Burst-drain remaining HIGH items (non-blocking)
 * c. Loop back to step 1 (skip LOW queue)
 * 3. If HIGH timeout (no items):
 * a. Try one LOW item (non-blocking)
 * b. Send it via TesterEth_PushData_Health()
 * c. Loop back to step 1
 *
 * **Scheduling:**
 * - Requests SCHED_FIFO priority 30 (OPT-TX1)
 * - Requires CAP_SYS_NICE or /etc/security/limits.conf entry
 * - Falls back to normal priority on failure (non-fatal)
 *
 * **Performance:**
 * - HIGH latency: <1ms (bounded to single scheduling slice)
 * - LOW latency: <10ms (sent during HIGH idle periods)
 * - Throughput: ~100K packets/sec (limited by UDP socket)
 *
 * **Thread Lifecycle:**
 * - Spawned by tEth_Init() (detached)
 * - Runs forever (infinite loop)
 * - Terminated by process exit
 *
 * @param arg Unused (pass NULL)
 * @return NULL (never returns)
 *
 * @pre eth_tx_queue_init() called
 * @pre eth_transport_init() called (sockets ready)
 * @post Queues drained continuously
 *
 * @note Detached thread. No pthread_join() needed.
 */
void *tx_sender_thread(void *arg);


/**
* @brief TX sender thread for LOW priority queue (HEALTH socket).
*
* @param arg Unused (pass NULL)
* @return NULL (never returns)
*/
void* health_tx_sender_thread(void* arg);
#endif /* ETH_TX_QUEUE_H */
