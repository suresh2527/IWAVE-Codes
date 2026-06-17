/**
 * @file eth_rx_queue.c
 * @brief RX ring buffer implementation for decoupling network I/O from command processing.
 *
 * @details
 * **NEW in v2.5.0:** Dual queue architecture for data/health command isolation.
 *
 * This file implements TWO independent thread-safe SPSC ring buffers:
 * - **g_rx_queue:** Data commands (0x01-0x12, 0x14, 0x16, 0x19, 0x4B, 0x4D)
 * - **g_rx_queue_health:** Health commands (0x13, 0x15, 0x17, 0x18, 0x60)
 *
 * **Design Principles:**
 * - RX threads (producers): Tight recvfrom() loop, no processing
 * - Worker threads (consumers): Block on ring, dispatch commands
 * - Mutex held for ~1µs per operation (minimal contention)
 * - Condvar uses CLOCK_MONOTONIC (immune to NTP adjustments)
 * - Automatic routing based on command ID (transparent to callers)
 *
 * **Performance Characteristics:**
 * - RX thread loop latency: ~2µs (recvfrom → push → signal)
 * - Worker thread wake latency: ~50µs (condvar signal → dispatch)
 * - Zero CPU when idle (both threads blocked on syscalls)
 * - Kernel socket buffer (8 MB) absorbs bursts during heavy processing
 *
 * **Overwrite Policy:**
 * - When ring is full, oldest slot is overwritten (head advances)
 * - Matches UDP semantics: prefer fresh commands over stale ones
 * - Drop counter incremented for diagnostics
 * - Logged every RX_QUEUE_DROP_LOG_INTERVAL drops
 *
 * **Thread Safety:**
 * - eth_rx_queue_push(): Called from RX threads (producers)
 * - eth_rx_queue_pop(): Called from data worker thread (consumer)
 * - eth_rx_queue_pop_health(): Called from health worker thread (consumer)
 * - SPSC pattern minimizes contention (mutex held for ~1µs)
 *
 * @author [Your Team Name]
 * @date 2025-01-XX
 * @version 2.5.0 (Dual Queue Architecture)
 */

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include "eth_rx_queue.h"
#include "eth_transport.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <time.h>
#include <inttypes.h> /* PRIu64 for portable uint64_t printf */

/* ========================================================================= */
/* GLOBAL INSTANCES */
/* ========================================================================= */

/**
 * @brief Global RX ring buffer instance (DATA commands).
 *
 * **UNCHANGED:** Existing variable name preserved for backward compatibility.
 */
eth_rx_queue_t g_rx_queue;

/**
 * @brief Global RX ring buffer instance (HEALTH commands).
 *
 * **NEW in v2.5.0:** Separate queue for health commands.
 */
eth_rx_queue_t g_rx_queue_health;

/* ========================================================================= */
/* INTERNAL HELPERS */
/* ========================================================================= */

/**
 * @brief Initialize a single queue instance (internal helper).
 *
 * @details
 * **NEW in v2.5.0:** Extracted from eth_rx_queue_init() to avoid code duplication.
 *
 * Initializes:
 * - queue->mutex (default attributes)
 * - queue->not_empty (CLOCK_MONOTONIC for NTP immunity)
 * - queue->head = 0
 * - queue->tail = 0
 * - queue->count = 0
 * - queue->drops = 0
 *
 * **Thread Safety:** Not thread-safe. Call from main thread only.
 *
 * @param queue Pointer to queue instance to initialize (must not be NULL)
 *
 * @pre queue != NULL
 * @post queue ready for pthread_create()
 */
static void eth_rx_queue_init_instance(eth_rx_queue_t *queue)
{
    if (!queue)
        return;

    memset(queue, 0, sizeof(*queue));
    pthread_mutex_init(&queue->mutex, NULL);

    /* Use CLOCK_MONOTONIC for the condvar so timed waits are immune to
     * wall-clock adjustments (NTP, DST, manual time changes). All other
     * condvars in this codebase (eth_tx_queue, eth_health) use
     * CLOCK_MONOTONIC for consistency. */
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&queue->not_empty, &attr);
    pthread_condattr_destroy(&attr);
}

/**
 * @brief Determine if command should route to health queue.
 *
 * @details
 * **NEW in v2.5.0:** Centralized routing logic.
 *
 * **Health Commands:**
 * - 0x13: CAN_WAKEUP
 * - 0x15: RELAYCONTROL_RT
 * - 0x17: SET_VOLTAGE (may block 5ms)
 * - 0x18: RESET_FIRMWARE
 * - 0x60: ETH_HEALTH_PING_RESP (ping-pong response)
 *
 * **Data Commands (all others):**
 * - 0x01-0x12: Standard data commands
 * - 0x14: GIC
 * - 0x16: SANITY_TEST
 * - 0x19: ETH_RESET
 * - 0x4B: RETRY_FF_ACK
 * - 0x4D: RETRY_SEQ_ACK
 *
 * @param cmd_id First byte of datagram (Functional Block ID)
 * @return true if command should route to health queue, false otherwise
 */
static inline bool eth_rx_queue_is_health_command(uint8_t cmd_id)
{
    /* Health commands: 0x13, 0x15, 0x17, 0x18, 0x60 */
    return (cmd_id == 0x13 || cmd_id == 0x15 || 
            cmd_id == 0x17 || cmd_id == 0x18 || 
            cmd_id == 0x60);
}

/**
 * @brief Push to a specific queue instance (internal helper).
 *
 * @details
 * **NEW in v2.5.0:** Extracted from eth_rx_queue_push() to avoid code duplication.
 *
 * If ring is full, oldest slot is overwritten and drop counter incremented.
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
 *
 * @param queue Pointer to queue instance (must not be NULL)
 * @param data Pointer to raw received bytes (must not be NULL)
 * @param len Number of valid bytes in @p data (1..ETH_DATALEN_MAX)
 * @param peer Source address from recvfrom() (may be NULL)
 * @param from_health true if datagram arrived on health socket
 *
 * @pre queue != NULL
 * @pre data != NULL
 * @pre len > 0 && len <= ETH_DATALEN_MAX
 * @post Slot pushed to ring (or oldest slot overwritten if full)
 * @post Worker thread signaled if count was 0
 */
static void eth_rx_queue_push_to_instance(eth_rx_queue_t *queue,
                                          const uint8_t *data, uint16_t len,
                                          const struct sockaddr_in *peer,
                                          bool from_health)
{
    if (!queue || !data || len == 0 || len > ETH_DATALEN_MAX)
        return;

    pthread_mutex_lock(&queue->mutex);

    if (queue->count == ETH_RX_QUEUE_DEPTH) {
        /* Ring full: overwrite the oldest slot (advance head).
         * Prefer fresh commands over stale ones — matches UDP semantics. */
        queue->head = (queue->head + 1) % ETH_RX_QUEUE_DEPTH;
        queue->count--;
        queue->drops++;

        if ((queue->drops % RX_QUEUE_DROP_LOG_INTERVAL) == 1) {
            /* Log every 100 drops to avoid flooding the console. */
            fprintf(stderr,
                    "[eth_rx] WARNING: RX ring full, total drops = %u\n",
                    queue->drops);
        }
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Copy datagram into ring slot */
    /* ─────────────────────────────────────────────────────────────────── */

    eth_rx_slot_t *slot = &queue->slots[queue->tail];
    memcpy(slot->data, data, len);
    slot->len = len;
    slot->from_health = from_health;
    if (peer)
        slot->peer = *peer;

    queue->tail = (queue->tail + 1) % ETH_RX_QUEUE_DEPTH;
    queue->count++;

    /* Signal the worker only when transitioning 0 → 1 to avoid redundant
     * wakeups when the worker is already processing. */
    if (queue->count == 1)
        pthread_cond_signal(&queue->not_empty);

    pthread_mutex_unlock(&queue->mutex);
}

/**
 * @brief Pop from a specific queue instance (internal helper).
 *
 * @details
 * **NEW in v2.5.0:** Extracted from eth_rx_queue_pop() to avoid code duplication.
 *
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
 * - Must be called from ONLY ONE thread per queue (single consumer)
 * - Multiple consumers would race on head index (undefined behavior)
 *
 * @param queue Pointer to queue instance (must not be NULL)
 * @param out Destination slot to fill (must not be NULL)
 * @param timeout_ms Maximum wait in milliseconds (0 = wait forever)
 * @return true if slot popped, false on timeout or error
 *
 * @pre queue != NULL
 * @pre out != NULL
 * @post out filled with oldest slot (if return true)
 * @post head advanced, count decremented
 */
static bool eth_rx_queue_pop_from_instance(eth_rx_queue_t *queue,
                                           eth_rx_slot_t *out,
                                           int timeout_ms)
{
    /* Validate parameters */
    if (!queue || !out)
        return false;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Compute deadline for timed wait (CLOCK_MONOTONIC) */
    /* ─────────────────────────────────────────────────────────────────── */

    struct timespec deadline;
    clock_gettime(CLOCK_MONOTONIC, &deadline);
    if (timeout_ms > 0) {
        deadline.tv_sec += timeout_ms / 1000;
        deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
        if (deadline.tv_nsec >= 1000000000L) {
            deadline.tv_sec++;
            deadline.tv_nsec -= 1000000000L;
        }
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Wait for ring to become non-empty */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_mutex_lock(&queue->mutex);

    while (queue->count == 0) {
        int rc;
        if (timeout_ms <= 0) {
            /* Wait forever (typical usage) */
            rc = pthread_cond_wait(&queue->not_empty, &queue->mutex);
        } else {
            /* Wait with timeout */
            rc = pthread_cond_timedwait(&queue->not_empty,
                                        &queue->mutex, &deadline);
        }

        /* Handle timeout */
        if (rc == ETIMEDOUT) {
            pthread_mutex_unlock(&queue->mutex);
            return false;
        }

        /* Handle other errors (should never happen) */
        if (rc != 0) {
            pthread_mutex_unlock(&queue->mutex);
            return false;
        }
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Copy slot and advance head */
    /* ─────────────────────────────────────────────────────────────────── */

    *out = queue->slots[queue->head];
    queue->head = (queue->head + 1) % ETH_RX_QUEUE_DEPTH;
    queue->count--;

    pthread_mutex_unlock(&queue->mutex);
    return true;
}

/**
 * @brief Get drop counter from a specific queue instance (internal helper).
 *
 * @details
 * **NEW in v2.5.0:** Extracted to avoid code duplication.
 *
 * Returns the drop counter (number of times oldest slot was overwritten
 * due to ring being full). Typical value: 0 (kernel buffer absorbs bursts).
 *
 * **Thread Safety:** May be called from any thread (mutex-protected).
 *
 * @param queue Pointer to queue instance (must not be NULL)
 * @return Drop counter (0 = no drops)
 *
 * @pre queue != NULL
 */
static uint32_t eth_rx_queue_get_drops_from_instance(eth_rx_queue_t *queue)
{
    if (!queue)
        return 0;

    pthread_mutex_lock(&queue->mutex);
    uint32_t d = queue->drops;
    pthread_mutex_unlock(&queue->mutex);
    return d;
}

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
 * - g_rx_queue_health (health commands)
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
void eth_rx_queue_init(void)
{
    /* Initialize data queue (existing g_rx_queue) */
    eth_rx_queue_init_instance(&g_rx_queue);

    /* NEW in v2.5.6: Initialize health queue */
    eth_rx_queue_init_instance(&g_rx_queue_health);

    printf("[eth_rx] Dual queue architecture initialized (data + health)\n");
}

/**
 * @brief Push received datagram into appropriate queue (producer side).
 *
 * @details
 * **MODIFIED in v2.5.0:** Routes to data or health queue based on command ID.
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
                       const struct sockaddr_in *peer, bool from_health)
{
    /* Validate parameters (silently ignore invalid calls) */
    if (!data || len == 0 || len > ETH_DATALEN_MAX)
        return;

    /* ═════════════════════════════════════════════════════════════════
     * NEW in v2.5.6: Route to appropriate queue based on command ID
     * ═════════════════════════════════════════════════════════════════ */

    uint8_t cmd_id = data[0];
    bool route_to_health = from_health || eth_rx_queue_is_health_command(cmd_id);

    if (route_to_health) {
        /* Push to HEALTH queue */
        eth_rx_queue_push_to_instance(&g_rx_queue_health, data, len, peer, true);
    } else {
        /* Push to DATA queue (existing g_rx_queue) */
        eth_rx_queue_push_to_instance(&g_rx_queue, data, len, peer, false);
    }
}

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
bool eth_rx_queue_pop(eth_rx_slot_t *out, int timeout_ms)
{
    /* Pop from data queue (existing g_rx_queue) */
    return eth_rx_queue_pop_from_instance(&g_rx_queue, out, timeout_ms);
}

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
bool eth_rx_queue_pop_data(eth_rx_slot_t *out, int timeout_ms)
{
    /* Alias for eth_rx_queue_pop() */
    return eth_rx_queue_pop(out, timeout_ms);
}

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
bool eth_rx_queue_pop_health(eth_rx_slot_t *out, int timeout_ms)
{
    /* Pop from health queue */
    return eth_rx_queue_pop_from_instance(&g_rx_queue_health, out, timeout_ms);
}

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
uint32_t eth_rx_queue_get_drops(void)
{
    /* Get drops from data queue (existing g_rx_queue) */
    return eth_rx_queue_get_drops_from_instance(&g_rx_queue);
}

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
uint32_t eth_rx_queue_get_drops_data(void)
{
    /* Alias for eth_rx_queue_get_drops() */
    return eth_rx_queue_get_drops();
}

/**
 * @brief Get number of overwritten slots from HEALTH queue (diagnostics).
 *
 * @details
 * **NEW in v2.5.6:** Separate drop counter for health queue.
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
uint32_t eth_rx_queue_get_drops_health(void)
{
    /* Get drops from health queue */
    return eth_rx_queue_get_drops_from_instance(&g_rx_queue_health);
}

/* ========================================================================= */
/* RX RECEIVE THREADS (UNCHANGED - ROUTING HANDLED BY eth_rx_queue_push) */
/* ========================================================================= */

/**
 * @brief Data-socket RX thread entry point.
 *
 * @details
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
 * **Design Rules:**
 * - No command processing here
 * - No file I/O, no UART, no SD card access
 * - No printf() in hot path (slows the loop)
 * - Calls eth_transport_update_peer() to keep TX reply address current
 * - Calls eth_rx_queue_push() which acquires mutex for ~1µs
 *
 * **Performance:**
 * - Loop latency: ~2µs (recvfrom → push → signal)
 * - Zero CPU when idle (blocked on recvfrom)
 * - Kernel delivers each datagram within 1-5µs of arrival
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
void *eth_rx_recv_thread(void *arg)
{
    (void)arg;

	/* ─────────────────────────────────────────────────────────────────── */
    /* Get DATA socket file descriptor */
    /* ─────────────────────────────────────────────────────────────────── */

    int sockfd = eth_transport_get_sockfd();
    if (sockfd < 0) {
        fprintf(stderr, "[eth_rx] Invalid socket — thread exiting\n");
        return NULL;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Initialize local state */
    /* ─────────────────────────────────────────────────────────────────── */

    /* Stack allocation (not static) — safe for single-threaded use.
     * If a second RX thread were ever spawned (e.g. in a test harness),
     * static would cause both threads to race on the same buffer. */
    uint8_t rx_buf[ETH_DATALEN_MAX];
    struct sockaddr_in peer_addr;
    socklen_t peer_len;
    uint64_t pkt_count = 0;

    printf("[eth_rx] RX thread started (sockfd=%d)\n", sockfd);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Tight recvfrom() loop (the one and only job of this thread) */
    /* ─────────────────────────────────────────────────────────────────── */

    for (;;) {
        peer_len = sizeof(peer_addr);

        /* ───────────────────────────────────────────────────────────── */
        /* The one and only job of this thread */
        /* ───────────────────────────────────────────────────────────── */
        int n = (int)recvfrom(sockfd,
                              rx_buf,
                              sizeof(rx_buf),
                              0, /* no flags — blocking, no MSG_WAITALL */
                              (struct sockaddr *)&peer_addr,
                              &peer_len);
        /* ───────────────────────────────────────────────────────────── */

        /* Handle errors */
        if (n <= 0) {
            if (n < 0 && errno != EINTR) {
                /* A real socket error — log and continue rather than exit
                 * so the thread can recover if the error is transient. */
                fprintf(stderr, "[eth_rx] recvfrom error: %s\n",
                        strerror(errno));
            }
            continue;
        }

        /* Update the TX thread's reply address atomically. */
        eth_transport_update_peer(&peer_addr);

        /* Push into the ring buffer — from_health=false (data socket).
         * eth_rx_queue_push() will automatically route to appropriate queue
         * based on command ID (NEW ). */
        eth_rx_queue_push(rx_buf, (uint16_t)n, &peer_addr, false);

        /* Periodic diagnostics (every 10 000 packets). */
        if (++pkt_count % RX_QUEUE_DIAG_LOG_INTERVAL == 0) {
            printf("[eth_rx] received %" PRIu64 " packets, "
                   "data_drops = %u, health_drops = %u\n",
                   pkt_count,
                   eth_rx_queue_get_drops_data(),
                   eth_rx_queue_get_drops_health());
        }
    }

    return NULL;
}

/**
 * @brief Health-socket RX thread entry point.
 *
 * @details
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
void *eth_health_recv_thread(void *arg)
{
    (void)arg;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Get HEALTH socket file descriptor */
    /* ─────────────────────────────────────────────────────────────────── */

    int sockfd = eth_health_transport_get_sockfd();
    if (sockfd < 0) {
        fprintf(stderr, "[eth_rx_health] Invalid socket — thread exiting\n");
        return NULL;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Initialize local state */
    /* ─────────────────────────────────────────────────────────────────── */

    uint8_t rx_buf[ETH_DATALEN_MAX];
    struct sockaddr_in peer_addr;
    socklen_t peer_len;
    uint64_t pkt_count = 0;

    printf("[eth_rx_health] health RX thread started (sockfd=%d)\n", sockfd);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Tight recvfrom() loop */
    /* ─────────────────────────────────────────────────────────────────── */

    for (;;) {
        peer_len = sizeof(peer_addr);

        int n = (int)recvfrom(sockfd,
                              rx_buf,
                              sizeof(rx_buf),
                              0,
                              (struct sockaddr *)&peer_addr,
                              &peer_len);

        /* Handle errors */
        if (n <= 0) {
            if (n < 0 && errno != EINTR)
                fprintf(stderr, "[eth_rx_health] recvfrom error: %s\n",
                        strerror(errno));
            continue;
        }

        /* Push with from_health=true so the dispatcher routes the response
         * back via TesterEth_PushData_Health() automatically.
         * eth_rx_queue_push() will route to appropriate queue based on
         * command ID (NEW in v2.5.0). */
        eth_rx_queue_push(rx_buf, (uint16_t)n, &peer_addr, true);

        if (++pkt_count % RX_QUEUE_HEALTH_DIAG_LOG_INTERVAL == 0)
            printf("[eth_rx_health] received %" PRIu64 " packets, "
                   "health_drops = %u\n",
                   pkt_count,
                   eth_rx_queue_get_drops_health());
    }

    return NULL;
}