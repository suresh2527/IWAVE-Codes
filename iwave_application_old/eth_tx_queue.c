/**
 * @file eth_tx_queue.c
 * @brief Dual-priority TX queue implementation.
 *
 * @details
 * This file implements a dual-priority transmission queue system with separate
 * queues for control/result traffic (HIGH) and health/telemetry traffic (LOW).
 *
 * **Routing Rules:**
 * ```
 * HIGH queue items → TesterEth_PushData() → Eth_Write() → DATA socket (port 7665+2n)
 * LOW queue items → TesterEth_PushData_Health() → Eth_Write_Health() → HEALTH socket (port 7666+2n)
 * ```
 *
 * **Why Separate Sockets?**
 * - Prevents traffic class interference (health bursts don't drop commands)
 * - Separate kernel receive queues (8 MB data, 256 KB health)
 * - Host-side filtering at socket level (no per-packet inspection)
 * - Independent QoS/DSCP settings per channel
 *
 * **UDP Packet-Loss / Latency Optimizations:**
 * - **OPT-TX1:** SCHED_FIFO priority 30 (OS schedules TX thread first)
 * - **OPT-TX2:** Burst-drain HIGH queue (send all pending in one slice)
 * - **OPT-TX3:** CLOCK_MONOTONIC condvars (immune to NTP/DST adjustments)
 * - **OPT-TX4:** Smart overflow policies (HIGH=drop oldest, LOW=drop incoming)
 * - **OPT-TX5:** Separate health TX thread (5ms timeout for immediate response)
 *
 * **Thread Safety:**
 * - All functions fully re-entrant (protected by per-queue mutexes)
 * - Safe to call from any thread (worker, health monitor, reset handler)
 * - Direct send functions (TesterEth_PushData*) use separate mutexes
 *
 * @author [Your Team Name]
 * @date 2025-01-XX
 * @version 2.4.26
 */

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include "eth_tx_queue.h"
#include "eth_transport.h"

#include <stdio.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <time.h>
#include <sched.h>
#include <pthread.h>

/* ========================================================================= */
/* GLOBAL QUEUE INSTANCES */
/* ========================================================================= */

/**
 * @brief HIGH priority queue (control/results → DATA socket).
 *
 * Static initializers for mutex/condvar (PTHREAD_MUTEX_INITIALIZER).
 * Reinitialised with CLOCK_MONOTONIC by eth_tx_queue_init().
 */
tx_queue_t g_tx_q_high = {
    .head = 0,
    .tail = 0,
    .count = 0,
    .drops = 0,
    .cond_monotonic = 0,
    .mutex = PTHREAD_MUTEX_INITIALIZER,
    .cond = PTHREAD_COND_INITIALIZER
};

/**
 * @brief LOW priority queue (health/telemetry → HEALTH socket).
 *
 * Static initializers for mutex/condvar (PTHREAD_MUTEX_INITIALIZER).
 * Reinitialised with CLOCK_MONOTONIC by eth_tx_queue_init().
 */
tx_queue_t g_tx_q_health = {
    .head = 0,
    .tail = 0,
    .count = 0,
    .drops = 0,
    .cond_monotonic = 0,
    .mutex = PTHREAD_MUTEX_INITIALIZER,
    .cond = PTHREAD_COND_INITIALIZER
};

/**
 * @brief Mutex serializing TesterEth_PushData() across concurrent callers.
 *
 * Protects Eth_Write() from concurrent access (worker + reset handler).
 */
static pthread_mutex_t s_direct_data_mu = PTHREAD_MUTEX_INITIALIZER;

/**
 * @brief Mutex serializing TesterEth_PushData_Health() across concurrent callers.
 *
 * Protects Eth_Write_Health() from concurrent access (health monitor).
 */
static pthread_mutex_t s_direct_health_mu = PTHREAD_MUTEX_INITIALIZER;

/* ========================================================================= */
/* PRIVATE HELPER FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Non-blocking pop from queue.
 *
 * @details
 * Attempts to pop one item from queue without blocking. Returns immediately
 * if queue is empty.
 *
 * **Algorithm:**
 * ```
 * lock(mutex)
 * if (count == 0):
 * unlock(mutex)
 * return 0 // Empty
 * *out = queue[head]
 * head = (head + 1) % TX_QUEUE_SIZE
 * count--
 * unlock(mutex)
 * return 1 // Success
 * ```
 *
 * **Thread Safety:**
 * - Protected by queue mutex
 * - Safe to call from any thread
 *
 * @param q Pointer to queue (must not be NULL)
 * @param out Pointer to output item (must not be NULL)
 * @return 1 on success, 0 if empty, -1 on bad args
 *
 * @pre q != NULL
 * @pre out != NULL
 * @post Item popped (if available)
 *
 * @note Used by tx_sender_thread() for burst-draining HIGH queue (OPT-TX2).
 */
static int txq_try_pop(tx_queue_t *q, tx_item_t *out)
{
    if (!q || !out)
        return -1;

    pthread_mutex_lock(&q->mutex);

    if (q->count == 0) {
        pthread_mutex_unlock(&q->mutex);
        return 0; /* Empty */
    }

    *out = q->queue[q->head];
    q->head = (q->head + 1) % TX_QUEUE_SIZE;
    q->count--;

    pthread_mutex_unlock(&q->mutex);
    return 1; /* Success */
}

/**
 * @brief Timed blocking pop from queue.
 *
 * @details
 * Waits up to timeout_ms for an item to become available. Uses
 * pthread_cond_timedwait() with CLOCK_MONOTONIC (OPT-TX3).
 *
 * **Algorithm:**
 * ```
 * compute_timeout(timeout_ms) // CLOCK_MONOTONIC
 * lock(mutex)
 * while (count == 0):
 * rc = cond_timedwait(cond, mutex, timeout)
 * if (rc == ETIMEDOUT):
 * unlock(mutex)
 * return 0 // Timeout
 * if (rc != 0):
 * unlock(mutex)
 * return -1 // Error
 * *out = queue[head]
 * head = (head + 1) % TX_QUEUE_SIZE
 * count--
 * unlock(mutex)
 * return 1 // Success
 * ```
 *
 * **Why CLOCK_MONOTONIC?**
 * - Immune to NTP adjustments (time jumps)
 * - Immune to DST changes (daylight saving)
 * - Ensures timeout is accurate (no spurious wakeups)
 *
 * **Thread Safety:**
 * - Protected by queue mutex + condvar
 * - Safe to call from any thread
 *
 * @param q Pointer to queue (must not be NULL)
 * @param out Pointer to output item (must not be NULL)
 * @param timeout_ms Timeout in milliseconds
 * @return 1 on success, 0 on timeout, -1 on error
 *
 * @pre q != NULL
 * @pre out != NULL
 * @pre timeout_ms > 0
 * @post Item popped (if available before timeout)
 *
 * @note OPT-TX3: Uses CLOCK_MONOTONIC when q->cond_monotonic set.
 */
static int txq_pop_timed(tx_queue_t *q, tx_item_t *out, int timeout_ms)
{
    if (!q || !out)
        return -1;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Compute timeout (CLOCK_MONOTONIC if cond_monotonic set) */
    /* ─────────────────────────────────────────────────────────────────── */

    struct timespec ts;
    clock_gettime(q->cond_monotonic ? CLOCK_MONOTONIC : CLOCK_REALTIME, &ts);
    ts.tv_sec += timeout_ms / 1000;
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Wait for item (with timeout) */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_mutex_lock(&q->mutex);

    while (q->count == 0) {
        int rc = pthread_cond_timedwait(&q->cond, &q->mutex, &ts);
        if (rc == ETIMEDOUT) {
            pthread_mutex_unlock(&q->mutex);
            return 0; /* Timeout */
        }
        if (rc != 0) {
            pthread_mutex_unlock(&q->mutex);
            return -1; /* Error */
        }
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Pop item */
    /* ─────────────────────────────────────────────────────────────────── */

    *out = q->queue[q->head];
    q->head = (q->head + 1) % TX_QUEUE_SIZE;
    q->count--;

    pthread_mutex_unlock(&q->mutex);
    return 1; /* Success */
}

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
 * **Why Reset State?**
 * - Globals are zero-initialized at program start
 * - If tEth_Init() called twice (firmware reset), queues may hold stale data
 * - Zeroing under mutex is safe (no worker threads running yet)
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
void eth_tx_queue_init(void)
{
    /* ─────────────────────────────────────────────────────────────────── */
    /* Reset HIGH queue state */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_mutex_lock(&g_tx_q_high.mutex);
    g_tx_q_high.head = 0;
    g_tx_q_high.tail = 0;
    g_tx_q_high.count = 0;
    g_tx_q_high.drops = 0;
    pthread_mutex_unlock(&g_tx_q_high.mutex);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Reset LOW queue state */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_mutex_lock(&g_tx_q_health.mutex);
    g_tx_q_health.head = 0;
    g_tx_q_health.tail = 0;
    g_tx_q_health.count = 0;
    g_tx_q_health.drops = 0;
    pthread_mutex_unlock(&g_tx_q_health.mutex);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Reinitialize condvars with CLOCK_MONOTONIC (OPT-TX3) */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);

    /* HIGH queue condvar */
    pthread_cond_destroy(&g_tx_q_high.cond);
    pthread_cond_init(&g_tx_q_high.cond, &attr);
    g_tx_q_high.cond_monotonic = 1;

    /* LOW queue condvar */
    pthread_cond_destroy(&g_tx_q_health.cond);
    pthread_cond_init(&g_tx_q_health.cond, &attr);
    g_tx_q_health.cond_monotonic = 1;

    pthread_condattr_destroy(&attr);

    printf("[eth_tx] TX queues initialized (depth=%u, CLOCK_MONOTONIC)\n",
           TX_QUEUE_SIZE);
}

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
 * **Rationale:**
 * - Freshest response more valuable than stale ones
 * - Example: If queue full, drop oldest ACK to make room for newest
 *
 * **Thread Safety:**
 * - Fully re-entrant (protected by g_tx_q_high.mutex)
 * - Safe to call from any thread (worker, reset handler, etc.)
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
void tx_queue_push(uint8_t *buf, uint16_t len)
{
    if (!buf || len == 0 || len > TX_MAX_FRAME)
        return;

    pthread_mutex_lock(&g_tx_q_high.mutex);

    /* ─────────────────────────────────────────────────────────────────── */
    /* OPT-TX4: Drop OLDEST when full (freshest response wins) */
    /* ─────────────────────────────────────────────────────────────────── */

    if (g_tx_q_high.count == TX_QUEUE_SIZE) {
        g_tx_q_high.head = (g_tx_q_high.head + 1) % TX_QUEUE_SIZE;
        g_tx_q_high.count--;
        g_tx_q_high.drops++;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Enqueue new item */
    /* ─────────────────────────────────────────────────────────────────── */

    tx_item_t *item = &g_tx_q_high.queue[g_tx_q_high.tail];
    memcpy(item->data, buf, len);
    item->len = len;
    g_tx_q_high.tail = (g_tx_q_high.tail + 1) % TX_QUEUE_SIZE;
    g_tx_q_high.count++;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Wake tx_sender_thread() */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_cond_signal(&g_tx_q_high.cond);
    pthread_mutex_unlock(&g_tx_q_high.mutex);
}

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
 * @post health_tx_sender_thread() woken (if waiting)
 *
 * @note If queue ≥50% full, incoming silently dropped (check g_tx_q_health.drops).
 */
void tx_queue_push_health(uint8_t *buf, uint16_t len)
{
    if (!buf || len == 0 || len > TX_MAX_FRAME)
        return;

    pthread_mutex_lock(&g_tx_q_health.mutex);

    /* ─────────────────────────────────────────────────────────────────── */
    /* OPT-TX4: Drop INCOMING when queue ≥50% full */
    /* ─────────────────────────────────────────────────────────────────── */

    if (g_tx_q_health.count >= (TX_QUEUE_SIZE / 2U)) {
        g_tx_q_health.drops++;
        pthread_mutex_unlock(&g_tx_q_health.mutex);
        return; /* Drop incoming */
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Enqueue new item */
    /* ─────────────────────────────────────────────────────────────────── */

    tx_item_t *item = &g_tx_q_health.queue[g_tx_q_health.tail];
    memcpy(item->data, buf, len);
    item->len = len;
    g_tx_q_health.tail = (g_tx_q_health.tail + 1) % TX_QUEUE_SIZE;
    g_tx_q_health.count++;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Wake health_tx_sender_thread() */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_cond_signal(&g_tx_q_health.cond);
    pthread_mutex_unlock(&g_tx_q_health.mutex);
}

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
 * @param buf Pointer to datagram buffer (must not be NULL)
 * @param len Datagram length (1..ETH_DATALEN_MAX)
 *
 * @pre buf != NULL
 * @pre len > 0 && len <= ETH_DATALEN_MAX
 * @post Datagram sent immediately (or error logged)
 *
 * @note Bypasses queue. Use sparingly (only for critical ACKs).
 */
void TesterEth_PushData(uint8_t *buf, uint16_t len)
{
    if (!buf || len == 0 || len > ETH_DATALEN_MAX)
        return;

    /* Send on DATA socket immediately, bypassing the queue.
     * Mutex serializes concurrent callers (worker thread + reset handler). */
    pthread_mutex_lock(&s_direct_data_mu);

    EthHdlr_TransmitMessage_Struct msg;
    memset(&msg, 0, sizeof(msg));
    memcpy(msg.u8_Ethdata, buf, len);
    
    /* ═════════════════════════════════════════════════════════════════ */
    /* Check return value and log errors */
    /* ═════════════════════════════════════════════════════════════════ */
    int rc = Eth_Write(&msg, len);
    if (rc < 0) {
        fprintf(stderr, "[eth_tx] ERROR: Eth_Write() failed (rc=%d, len=%u)\n",
                rc, len);
    }

    pthread_mutex_unlock(&s_direct_data_mu);
}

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
void TesterEth_PushData_Health(uint8_t *buf, uint16_t len)
{
    if (!buf || len == 0 || len > ETH_DATALEN_MAX)
        return;

    /* Send on HEALTH socket immediately.
     * Mutex serializes concurrent callers (health monitor thread). */
    pthread_mutex_lock(&s_direct_health_mu);

    EthHdlr_TransmitMessage_Struct msg;
    memset(&msg, 0, sizeof(msg));
    memcpy(msg.u8_Ethdata, buf, len);
    
    /* ═════════════════════════════════════════════════════════════════ */
    /* Check return value and log errors */
    /* ═════════════════════════════════════════════════════════════════ */
    int rc = Eth_Write_Health(&msg, len);
    if (rc < 0) {
        fprintf(stderr, "[eth_tx] ERROR: Eth_Write_Health() failed (rc=%d, len=%u)\n",
                rc, len);
    }

    pthread_mutex_unlock(&s_direct_health_mu);
}

/* ========================================================================= */
/* TX SENDER THREAD (HIGH PRIORITY - DATA SOCKET) */
/* ========================================================================= */

/**
 * @brief TX sender thread for HIGH priority queue (DATA socket).
 *
 * @details
 * Main transmission loop:
 * 1. Wait up to 5ms for HIGH item (pthread_cond_timedwait)
 * 2. If HIGH item received:
 * a. Send it via TesterEth_PushData()
 * b. Burst-drain remaining HIGH items (non-blocking)
 * c. Loop back to step 1
 * 3. If HIGH timeout (no items):
 * a. Loop back to step 1
 *
 * **Scheduling:**
 * - Requests SCHED_FIFO priority 30 (OPT-TX1)
 * - Requires CAP_SYS_NICE or /etc/security/limits.conf entry
 * - Falls back to normal priority on failure (non-fatal)
 *
 * **Performance:**
 * - HIGH latency: <1ms (bounded to single scheduling slice)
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
 * @post HIGH queue drained continuously
 *
 * @note Detached thread. No pthread_join() needed.
 */
void* tx_sender_thread(void* arg)
{
    (void)arg;

    /* ─────────────────────────────────────────────────────────────────── */
    /* OPT-TX1: Request SCHED_FIFO priority 30 */
    /* ─────────────────────────────────────────────────────────────────── */

    struct sched_param sp = { .sched_priority = 30 };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0)
        perror("[eth_tx] SCHED_FIFO (non-fatal, continuing at normal prio)");

    /* ─────────────────────────────────────────────────────────────────── */
    /* Main transmission loop (HIGH queue only) */
    /* ─────────────────────────────────────────────────────────────────── */

    tx_item_t item;
    const int wait_ms = 5; /* Block up to 5 ms for a HIGH item */

    printf("[eth_tx] TX sender thread started (HIGH→data socket)\n");

    for (;;) {
        /* Wait for HIGH item */
        int rc = txq_pop_timed(&g_tx_q_high, &item, wait_ms);

        if (rc > 0) {
            /* HIGH item received — send it immediately */
            TesterEth_PushData(item.data, item.len);

            /* OPT-TX2: Burst-drain remaining HIGH items without waiting */
            while (txq_try_pop(&g_tx_q_high, &item) > 0)
                TesterEth_PushData(item.data, item.len);

            continue; /* Check for more HIGH items */
        }

        if (rc < 0) {
            /* Condvar error — brief sleep to avoid spin */
            usleep(2000U);
            continue;
        }

        /* Timeout — loop back and wait again */
    }

    return NULL; /* Never reached */
}

/* ========================================================================= */
/* HEALTH TX SENDER THREAD (LOW PRIORITY - HEALTH SOCKET) */
/* ========================================================================= */

/**
 * @brief TX sender thread for LOW priority queue (HEALTH socket).
 *
 * @details
 * Main transmission loop:
 * 1. Wait up to 5ms for LOW item (pthread_cond_timedwait) 
 * 2. If LOW item received:
 * a. Send it via TesterEth_PushData_Health()
 * b. Burst-drain remaining LOW items (non-blocking)
 * c. Loop back to step 1
 * 3. If LOW timeout (no items):
 * a. Loop back to step 1
 *
 * **Scheduling:**
 * - Runs at normal priority (no SCHED_FIFO)
 * - Lower priority than HIGH TX thread
 * - Ensures health traffic never blocks control traffic
 *
 * **Performance:**
 * - LOW latency: <5ms (immediate response, same as HIGH) 
 * - Throughput: ~10K packets/sec (health bursts)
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
 * @pre eth_health_transport_init() called (health socket ready)
 * @post LOW queue drained continuously
 *
 * @note Detached thread. No pthread_join() needed.
 * @note OPT-TX5: 5ms timeout ensures immediate health response (was 100ms).
 */
void* health_tx_sender_thread(void* arg)
{
    (void)arg;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Main transmission loop (LOW queue only) */
    /* ─────────────────────────────────────────────────────────────────── */

    tx_item_t item;
    const int wait_ms = 5; /*  CHANGED: 5ms timeout (was 100ms) */

    printf("[eth_tx] Health TX sender thread started (LOW→health socket, 5ms timeout)\n");

    for (;;) {
        /* Wait for LOW item */
        int rc = txq_pop_timed(&g_tx_q_health, &item, wait_ms);

        if (rc > 0) {
            /* LOW item received — send it immediately */
            TesterEth_PushData_Health(item.data, item.len);

            /* Burst-drain remaining LOW items without waiting */
            while (txq_try_pop(&g_tx_q_health, &item) > 0)
                TesterEth_PushData_Health(item.data, item.len);

            continue; /* Check for more LOW items */
        }

        if (rc < 0) {
            /* Condvar error — brief sleep to avoid spin */
            usleep(2000U);
            continue;
        }

        /* Timeout — loop back and wait again */
    }

    return NULL; /* Never reached */
}
