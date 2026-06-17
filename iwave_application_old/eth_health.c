/**
 * @file eth_health.c
 * @brief Periodic health telemetry implementation with ping-pong validation.
 *
 * @details
 * **NEW in v2.5.0:** Added ping-pong validation for health frames.
 *
 * This file implements the health monitor thread that periodically samples
 * system metrics and transmits them to the host via a dedicated UDP socket.
 * The host echoes back each frame with command ID 0x60, which is validated
 * for correctness and timing.
 *
 * **Sampling Metrics:**
 * - Supply voltage (ADC line 0, mV)
 * - Supply current (ADC line 0, mA)
 * - Token counter (SD card parser state)
 * - SD card state (SDCARD_WAITTOSTART, SDCARD_LOADFF, etc.)
 * - Iteration number (test execution counter)
 * - Disk usage (percentage remaining on /run/media/sda)
 *
 * **Transmission:**
 * - Bypasses TX queue (no competition with command responses)
 * - Sent to dedicated health UDP port (data_port + 1)
 * - Uses TesterEth_PushData_Health() for immediate transmission
 *
 * **Ping-Pong Validation (NEW in v2.5.0):**
 * - Host echoes back each health frame with command ID 0x60
 * - Firmware validates:
 * - Packet length (must be 2 bytes: 0x60 + sequence)
 * - Sequence number (must match last transmitted)
 * - Arrival time (must be within 10ms of transmission)
 * - Statistics tracked: TX count, RX count, errors, timeouts, RTT
 *
 * **Thread Synchronization:**
 * - Mutex + condvar for wake-up signaling (no polling)
 * - Condvar uses CLOCK_MONOTONIC (immune to NTP adjustments)
 * - Responds to hlth_update() within < 100 µs
 *
 * **Performance:**
 * - Zero CPU when idle (blocked on condvar)
 * - Minimal network overhead (19 bytes / 60s = 0.32 bytes/s)
 * - No impact on command processing latency
 *
 * @author [Santosh]
 * @date 2025-01-XX
 * @version 2.5.0 (Ping-Pong Validation)
 */

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include "eth_health.h"
#include "eth_tx_queue.h"
#include "eth_transport.h"
#include "adc.h"
#include "sd.h"
#include "sdcard.h"
#include "sharedlib.h"
#include "gpio.h"
#include "eth_cmd_handler.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <time.h> /* clock_gettime for interruptible wait */
#include <sys/time.h> /* gettimeofday for microsecond timestamps */
#include <errno.h>


/* ========================================================================= */
/* CONSTANTS */
/* ========================================================================= */

/**
 * @brief Maximum allowed round-trip time for ping-pong (microseconds).
 *
 * Health frames that take longer than this to echo back are considered
 * timed out. Typical RTT: 1-5ms. Timeout: 10ms.
 */
#define HEALTH_PING_TIMEOUT_US 10000U /* 10 milliseconds */

/**
 * @brief Expected length of ping response packet (bytes).
 *
 * Host must echo back exactly 3 bytes: NestId + 0x60 (command ID) + sequence number.
 */
#define HEALTH_PING_RESPONSE_LEN 2U

extern uint8_t u8_NestId;


/** Health frame transmission interval (20 seconds) */
uint8_t ETH_HEALTH_PERIOD_S = 20;

/**
* @brief Maximum acceptable RTT before considering ACK as "delayed"
*
* If ACK arrives after this time, it's logged as delayed.
* Updated in v2.6.1: Changed from 2 seconds to 10 milliseconds
*
* @note This is the NORMAL expected RTT threshold
*/
uint64_t HEALTH_DELAYED_ACK_THRESHOLD_US = 50000ULL; /* 50 milliseconds */

/* ========================================================================= */
/* EXTERNAL SYMBOLS */
/* ========================================================================= */

/**
 * @defgroup HEALTH_EXTERNS External Symbols (TODO: Remove)
 * @{
 *
 * @warning These externs violate encapsulation. Future refactoring should:
 * - Move to proper module APIs (getters/setters)
 * - Pass via function parameters instead of global access
 * - Use dependency injection for testability
 */

/** Token counter (SD card parser state) */
extern uint16_t u16_CountNumberofTokens;

/** @} */ /* HEALTH_EXTERNS */

/* ========================================================================= */
/* EXTERNAL FUNCTIONS */
/* ========================================================================= */

/**
 * @defgroup HEALTH_EXTERN_FUNCS External Functions (TODO: Add headers)
 * @{
 *
 * @warning These functions are declared extern but not included via headers.
 * Future refactoring should:
 * - Add proper header includes (adc.h, sd_card.h, disk_utils.h)
 * - Remove forward declarations
 */


/** @} */ /* HEALTH_EXTERN_FUNCS */

/* ========================================================================= */
/* GLOBAL INSTANCE */
/* ========================================================================= */

/**
 * @brief Global health monitor instance.
 *
 * Single global instance accessed by all threads via hlth_update() and
 * health_monitor().
 */
health_monitor_t g_hlth_check;

/* ========================================================================= */
/* MODULE STATE */
/* ========================================================================= */

/**
 * @brief Rolling packet counter (0x00..0xFF).
 *
 * Incremented for each health frame transmitted. Wraps at 0xFF → 0x00.
 * Used by host to detect dropped packets and by firmware to validate
 * ping responses.
 */
static uint8_t s_health_byte_ctr = 0;

/**
 * @brief Timestamp of last health frame transmission (microseconds).
 *
 * **NEW in v2.5.0:** Used to validate ping-pong round-trip time.
 *
 * Set by health_monitor() when frame is transmitted.
 * Read by eth_health_process_ping_response() to compute RTT.
 */
static uint64_t s_last_tx_timestamp_us = 0;

/**
 * @brief Timestamp of last health frame receive (microseconds).
 *
 * **NEW in v2.5.0:** Used to validate ping-pong round-trip time.
 *
 * Set by eth_health_process_ping_response() when frame is transmitted.
 * Read by eth_health_check_timeout().
 */
static uint64_t s_last_rx_timestamp_us = 0;

/**
 * @brief Sequence number of last transmitted health frame.
 *
 * **NEW in v2.5.0:** Used to validate ping-pong sequence matching.
 *
 * Set by health_monitor() when frame is transmitted.
 * Read by eth_health_process_ping_response() to validate echo.
 */
static uint8_t s_last_tx_sequence = 0;

/**
 * @brief Ping-pong statistics (diagnostics).
 *
 * **NEW in v2.5.0:** Tracks validation results.
 */
static struct {
    uint32_t tx_count; /**< Number of health frames transmitted */
    uint32_t rx_count; /**< Number of valid ping responses received */
    uint32_t err_count; /**< Number of validation errors (length/sequence) */
    uint32_t timeout_count; /**< Number of timeouts (>10ms) */
    uint32_t last_rtt_us; /**< Last round-trip time (microseconds) */
} s_ping_stats = {0};

/* ========================================================================= */
/* INTERNAL HELPERS */
/* ========================================================================= */

/**
 * @brief Get current timestamp in microseconds (monotonic clock).
 *
 * @details
 * **NEW in v2.5.0:** Used for ping-pong RTT measurement.
 *
 * Uses CLOCK_MONOTONIC to avoid NTP adjustments affecting RTT calculations.
 *
 * @return Timestamp in microseconds since arbitrary epoch
 */
static uint64_t get_timestamp_us(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        fprintf(stderr, "[eth_health] ERROR: clock_gettime failed in get_timestamp_us\n");
        return 0; /* Return 0 to indicate error */
    }
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

/* ========================================================================= */
/* PUBLIC API */
/* ========================================================================= */

/**
 * @brief Set optional external semaphore for health frame synchronization.
 *
 * @details
 * If set, the health monitor thread posts to this semaphore after each
 * frame transmission. Used by test harnesses to synchronize with health
 * packet timing.
 *
 * @param p_sem Pointer to semaphore (NULL to disable)
 *
 * @pre None
 * @post g_hlth_check.p_sem = p_sem
 *
 * @note Not thread-safe. Call before spawning health thread.
 */
void eth_health_set_sem(sem_t *p_sem)
{
    g_hlth_check.p_sem = p_sem;
}

/**
 * @brief Initialize health monitor mutex and condition variable.
 *
 * @details
 * Must be called once before spawning the health monitor thread.
 * Initializes:
 * - g_hlth_check.mutex (default attributes)
 * - g_hlth_check.cond (CLOCK_MONOTONIC for NTP immunity)
 * - g_hlth_check.isTestStarted = false
 * - g_hlth_check.p_sem = NULL
 * - Ping-pong statistics (NEW in v2.5.0)
 *
 * **Condvar Clock:**
 * - Uses CLOCK_MONOTONIC (not CLOCK_REALTIME)
 * - Immune to NTP adjustments and wall-clock steps
 * - Ensures predictable 60-second intervals
 *
 * **Thread Safety:** Not thread-safe. Call from main thread only.
 *
 * @pre None
 * @post g_hlth_check ready for pthread_create(&g_hlth_check.thread, ...)
 *
 * @note Calling twice without eth_health_destroy() leaks mutex/condvar.
 */
void eth_health_init(void)
{
    /* Initialize state */
    memset(&g_hlth_check, 0, sizeof(g_hlth_check));
    pthread_mutex_init(&g_hlth_check.mutex, NULL);


    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&g_hlth_check.cond, &attr);
    pthread_condattr_destroy(&attr);

    /* ═════════════════════════════════════════════════════════════════
     * Initialize timeout configuration
     * 2-second timeout, 1 max missed
     * ═════════════════════════════════════════════════════════════════ */
    
    /* Set default timeout configuration:
     * - timeout_ms = 2000ms (2 seconds) - missing ACK threshold
     * - max_missed_count = 1 - alert on first miss
     * - monitoring_enabled = true
     * 
     * Rationale:
     * - Normal RTT should be < 10ms (HEALTH_DELAYED_ACK_THRESHOLD_US)
     * - If no ACK after 2 seconds, link is definitely broken
     * - Alert immediately on first miss (2s is already very long)
     */
    g_hlth_check.timeout_ms = HEALTH_DEFAULT_TIMEOUT_MS;
    g_hlth_check.max_missed_count = HEALTH_DEFAULT_MAX_MISSED;
    g_hlth_check.monitoring_enabled = true;
    
    /* Initialize timeout tracking state */
    g_hlth_check.consecutive_failures = 0;
    g_hlth_check.total_timeouts = 0;
    g_hlth_check.total_recoveries = 0;
    g_hlth_check.last_echo_recv_us = 0;
    g_hlth_check.first_ack_received = false;
    g_hlth_check.isTestStarted = false;

    /* Initialize ping-pong statistics */
    memset(&s_ping_stats, 0, sizeof(s_ping_stats));
    s_health_byte_ctr = 0;
    s_last_tx_timestamp_us = 0;
    s_last_tx_sequence = 0;

    printf("[eth_health] Health monitor initialized with ping-pong validation\n");
}

/**
 * @brief Cleanup health monitoring subsystem
 *
 * @details
 * Destroys mutex and condition variable. Call at shutdown or before
 * reinitializing health module (e.g., firmware reset).
 *
 * **Actions:**
 * - Destroys condition variable
 * - Destroys mutex
 * - Does NOT terminate thread (thread is detached)
 *
 * **Thread Safety:**
 * - NOT thread-safe
 * - Call only when no threads are using health module
 * - Typically called from main thread during shutdown
 *
 * @pre Health thread terminated or blocked on condvar
 * @post Mutex and condvar destroyed
 *
 * @warning Undefined behavior if called while health thread is active
 *
 * @see eth_health_init()
 */
void eth_health_destroy(void)
{
    pthread_cond_destroy(&g_hlth_check.cond);
    pthread_mutex_destroy(&g_hlth_check.mutex);
    printf("[eth_health] Health monitor destroyed\n");
}

/**
 * @brief Signal health monitor to start or stop transmitting.
 *
 * @details
 * Wakes the health monitor thread and updates the test-active flag.
 * The thread responds within one condvar signal latency (typically < 100 µs).
 *
 * **Behavior:**
 * - hlth_update(true): Health thread starts sampling and transmitting
 * - hlth_update(false): Health thread stops and blocks on condvar
 *
 * **Thread Safety:** May be called from any thread (mutex-protected).
 *
 * @param started true = start health monitoring, false = stop
 *
 * @pre eth_health_init() called
 * @post g_hlth_check.isTestStarted = started
 * @post g_hlth_check.cond signaled (wakes health thread)
 */
void hlth_update(bool started)
{
    pthread_mutex_lock(&g_hlth_check.mutex);
    g_hlth_check.isTestStarted = started;
    
    /* Reset timeout tracking when starting */
    if (started) {
        g_hlth_check.consecutive_failures = 0;
        g_hlth_check.first_ack_received = false;
    }
    
    pthread_cond_signal(&g_hlth_check.cond);
    pthread_mutex_unlock(&g_hlth_check.mutex);
}

/* ═════════════════════════════════════════════════════════════════
 * NEW in v2.6.0: Timeout Configuration & Detection
 * ═════════════════════════════════════════════════════════════════ */

/**
 * @brief Configure timeout monitoring thresholds
 * 
 * @details
 * Changes timeout detection parameters at runtime.
 * 
 * **Parameters:**
 * - timeout_ms: Time to wait for ACK before considering it missed
 * - max_missed: Number of consecutive misses before "LINK DEAD" alert
 * 
 * **Special Values:**
 * - timeout_ms = 0: Disable timeout monitoring
 * - max_missed = 0: Disable "LINK DEAD" alert (still count timeouts)
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread
 * - Can be called while monitoring is active
 * 
 * @param timeout_ms Timeout threshold in milliseconds (0 = disable)
 * @param max_missed Maximum consecutive missed ACKs (0 = disable alert)
 * 
 * @return 0 on success, -1 on invalid parameters
 * 
 * @pre eth_health_init() called
 * @post Timeout configuration updated
 * 
 * @note Changes take effect immediately (no restart needed)
 */
int eth_health_configure_timeout(uint32_t timeout_ms, uint32_t max_missed)
{
    /* Validate parameters (allow 0 for disable) */
    if (timeout_ms > 60000) { /* Max 60 seconds */
        fprintf(stderr, "[eth_health] ERROR: Invalid timeout_ms %u (max 60000)\n",
                timeout_ms);
        return -1;
    }
    
    if (max_missed > 1000) { /* Sanity check */
        fprintf(stderr, "[eth_health] ERROR: Invalid max_missed %u (max 1000)\n",
                max_missed);
        return -1;
    }
    
    pthread_mutex_lock(&g_hlth_check.mutex);
    
    g_hlth_check.timeout_ms = timeout_ms;
    g_hlth_check.max_missed_count = max_missed;
    g_hlth_check.monitoring_enabled = (timeout_ms > 0);
    
    /* Reset consecutive failures when configuration changes */
    g_hlth_check.consecutive_failures = 0;
    
    pthread_mutex_unlock(&g_hlth_check.mutex);
    
    printf("[eth_health] Timeout configuration updated: timeout=%u ms, max_missed=%u, enabled=%d\n",
           timeout_ms, max_missed, (timeout_ms > 0));
    
    return 0;
}

/**
 * @brief Check for missing ACK timeout
 * 
 * @details
 * **NEW in v2.6.0:** Detects missing ACKs by checking elapsed time.
 * 
 * Call this periodically (e.g., every 10ms) to detect missing ACKs.
 * 
 * **Detection Logic:**
 * 1. Skip if monitoring disabled or test not started
 * 2. Skip if first ACK not received yet
 * 3. Calculate elapsed time since last transmission
 * 4. If elapsed > timeout_ms, increment consecutive_failures
 * 5. If consecutive_failures >= max_missed, print "LINK DEAD" alert
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread
 * - Non-blocking (returns immediately)
 * 
 * @return Number of consecutive missed ACKs (0 = link healthy)
 * 
 * @pre eth_health_init() called
 * @post consecutive_failures incremented if timeout detected
 * @post "LINK DEAD" alert printed if threshold exceeded
 * 
 * @note Call frequency: 10ms recommended (100 calls/second)
 */
uint32_t eth_health_check_timeout(void)
{
    pthread_mutex_lock(&g_hlth_check.mutex);
    
    /* Skip if monitoring disabled */
    if (!g_hlth_check.monitoring_enabled) {
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return 0;
    }
    
    /* Skip if test not started */
    if (!g_hlth_check.isTestStarted) {
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return 0;
    }
    
    /* Skip if no health frame transmitted yet */
    if (s_last_tx_timestamp_us == 0) {
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return 0;
    }

      /* Skip if no health frame transmitted yet */
    if (s_last_rx_timestamp_us == 0) {
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return 0;
    }
    
    /* Skip if first ACK not received yet (avoid false alarm on startup) */
    if (!g_hlth_check.first_ack_received) {
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return 0;
    }
    
    /* Calculate elapsed time since last transmission */
    uint64_t now_us = get_timestamp_us();
    uint64_t elapsed_us = now_us - s_last_rx_timestamp_us;
    uint32_t elapsed_ms = (uint32_t)(elapsed_us / 1000);
    
    /* Check if timeout threshold exceeded */
    if (elapsed_ms >= g_hlth_check.timeout_ms) {
        /* Timeout detected */
        uint32_t prev_failures = g_hlth_check.consecutive_failures;
        g_hlth_check.consecutive_failures++;
        g_hlth_check.total_timeouts++;
        
        uint32_t current_failures = g_hlth_check.consecutive_failures;
        uint32_t max_missed = g_hlth_check.max_missed_count;
        
        pthread_mutex_unlock(&g_hlth_check.mutex);
        
        /* Print timeout warning */
        fprintf(stderr, "[eth_health]   Health ACK timeout #%u (elapsed: %u ms, threshold: %u ms)\n",
                current_failures, elapsed_ms, g_hlth_check.timeout_ms);
        
        /* Print "LINK DEAD" alert if threshold exceeded */
        if (max_missed > 0 && current_failures >= max_missed && prev_failures < max_missed) {
            fprintf(stderr, "═══════════════════════════════════════════════════════\n");
            fprintf(stderr, "  ALERT: Health response not received for %u times\n", current_failures);
            fprintf(stderr, "  Timeout threshold: %u ms\n", g_hlth_check.timeout_ms);
            fprintf(stderr, "  Max missed threshold: %u\n", max_missed);
            fprintf(stderr, "  Total timeouts: %u\n", g_hlth_check.total_timeouts);
            fprintf(stderr, "  Elapsed since last ACK: %u ms\n", elapsed_ms);
            fprintf(stderr, "═══════════════════════════════════════════════════════\n");
            handle_Eth_reset();
        }
        
        return current_failures;
    }
    
    pthread_mutex_unlock(&g_hlth_check.mutex);
    return 0;
}

/**
 * @brief Process health ping response from host (0x60).
 *
 * @details
 * **NEW in v2.5.0:** Validates ping-pong response from host.
 *
 * Called from health worker thread when 0x60 packet arrives.
 * Validates:
 * - Packet length (must be 3 bytes: NestId + 0x60 + sequence)
 * - Sequence number (must match last transmitted)
 * - Arrival time (must be within 10ms of transmission)
 *
 * **Validation Results:**
 * - Success: Logs round-trip time, increments success counter
 * - Length mismatch: Logs error, increments error counter
 * - Sequence mismatch: Logs error, increments error counter
 * - Timeout: Logs error, increments timeout counter
 *
 * **Thread Safety:**
 * - Called from health worker thread only
 * - Accesses g_hlth_check under mutex protection
 *
 * @param data Pointer to received packet (must not be NULL)
 * @param len Length of received packet (bytes)
 *
 * @pre data != NULL
 * @pre len > 0
 * @post Validation result logged
 * @post Statistics updated
 */
void eth_health_process_ping_response(const uint8_t *data, uint16_t len)
{
    printf("[health] data 0 and data 1 : 0x%X 0x%X \n",data[0], data[1]);
    if (!data || len == 0) {
        fprintf(stderr, "[eth_health] ERROR: Invalid ping response (NULL or zero length)\n");
        pthread_mutex_lock(&g_hlth_check.mutex);
        s_ping_stats.err_count++;
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Validate packet length (must be exactly 3 bytes)
     * ═════════════════════════════════════════════════════════════════ */

    if (len != HEALTH_PING_RESPONSE_LEN) {
        fprintf(stderr, "[eth_health] ERROR: Ping response length mismatch "
                        "(expected %u, got %u)\n",
                HEALTH_PING_RESPONSE_LEN, len);
        pthread_mutex_lock(&g_hlth_check.mutex);
        s_ping_stats.err_count++;
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Validate command ID (must be 0x60 at byte 1, after NestId)
     * ═════════════════════════════════════════════════════════════════ */

    if (data[0] != 0x60) {
        fprintf(stderr, "[eth_health] ERROR: Ping response command ID mismatch "
                        "(expected 0x60 at byte 1, got 0x%02X)\n", data[1]);
        pthread_mutex_lock(&g_hlth_check.mutex);
        s_ping_stats.err_count++;
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Validate sequence number (must match last transmitted)
     * ═════════════════════════════════════════════════════════════════ */

    uint8_t rx_sequence = data[1]; /* sequence is at byte 2 */

    pthread_mutex_lock(&g_hlth_check.mutex);

    if (rx_sequence != s_last_tx_sequence) {
        fprintf(stderr, "[eth_health] ERROR: Ping response sequence mismatch "
                        "(expected 0x%02X, got 0x%02X)\n",
                s_last_tx_sequence, rx_sequence);
        s_ping_stats.err_count++;
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return;
    }

    /*used to store last timestamp when ack received*/
    s_last_rx_timestamp_us = get_timestamp_us();

    /* ═════════════════════════════════════════════════════════════════
     * Validate arrival time (must be within 10ms of transmission)
     * ═════════════════════════════════════════════════════════════════ */
    
    uint64_t now_us = get_timestamp_us();
    uint64_t rtt_us;
    if (now_us >= s_last_tx_timestamp_us) {
        rtt_us = now_us - s_last_tx_timestamp_us; //TODO create new variable for last received ack 
    } else {
        fprintf(stderr, "[eth_health] WARNING: Timestamp went backwards "
                        "(now=%llu, last_tx=%llu)\n",
                (unsigned long long)now_us, (unsigned long long)s_last_tx_timestamp_us);
        s_ping_stats.err_count++;
        pthread_mutex_unlock(&g_hlth_check.mutex);
        return;
    }

    if (rtt_us > HEALTH_DELAYED_ACK_THRESHOLD_US) {
        /* ACK arrived too late - treat as delayed ACK */
        uint32_t rtt_ms = (uint32_t)(rtt_us / 1000);
        uint32_t rtt_sec = rtt_ms / 1000;
        s_ping_stats.timeout_count++;
        pthread_mutex_unlock(&g_hlth_check.mutex);
        
        fprintf(stderr, "  DELAYED ACK RECEIVED F(RTT > 50 Milliseconds)\n");
        /*fprintf(stderr, "  Sequence: 0x%02X\n", rx_sequence);
        fprintf(stderr, "  RTT: %u ms (%u seconds)\n", rtt_ms, rtt_sec);
        fprintf(stderr, "  Threshold: %u ms\n", 
                (uint32_t)(HEALTH_DELAYED_ACK_THRESHOLD_US / 1000));
        fprintf(stderr, "  Total TX: %u\n", s_ping_stats.tx_count);
        fprintf(stderr, "  Total RX: %u\n", s_ping_stats.rx_count);
        fprintf(stderr, "  Errors: %u\n", s_ping_stats.err_count);
        fprintf(stderr, "  Timeouts: %u\n", s_ping_stats.timeout_count);*/
        
        return;
    }

    /* ═════════════════════════════════════════════════════════════════
     * SUCCESS: ACK received within acceptable time
     * ═════════════════════════════════════════════════════════════════ */

    /* Check if we're recovering from timeout state */
    uint32_t prev_missed = g_hlth_check.consecutive_failures;
    
    /* Update statistics */
    s_ping_stats.rx_count++;
    s_ping_stats.last_rtt_us = (uint32_t)rtt_us;
    
    /* Reset timeout tracking */
    g_hlth_check.consecutive_failures = 0;
    g_hlth_check.last_echo_recv_us = now_us;
    
    /* Mark that we've received at least one ACK */
    if (!g_hlth_check.first_ack_received) {
        g_hlth_check.first_ack_received = true;
    }
    
    /* Track recovery */
    if (prev_missed > 0) {
        g_hlth_check.total_recoveries++;
    }

    pthread_mutex_unlock(&g_hlth_check.mutex);

    /* ═════════════════════════════════════════════════════════════════
     * Log success or recovery
     * ═════════════════════════════════════════════════════════════════ */
    
    if (prev_missed > 0) {
        /* Recovery from timeout state */
        printf("═══════════════════════════════════════════════════════\n");
        printf("  ACK RECEIVED - RECOVERED after %u missed\n", prev_missed);
        printf("  Sequence: 0x%02X\n", rx_sequence);
        printf("  RTT: %u us\n", (uint32_t)rtt_us);
        printf("  Total RX: %u\n", s_ping_stats.rx_count);
        printf("  Total recoveries: %u\n", g_hlth_check.total_recoveries);
        printf("═══════════════════════════════════════════════════════\n");
    } else {
        /* Normal success (log every 10th packet to avoid flooding) */
        if (s_ping_stats.rx_count % 10 == 0) {
            printf("[eth_health]   ACK OK (seq=0x%02X, RTT=%u us, "
                   "rx=%u, tx=%u, err=%u, timeout=%u)\n",
                   rx_sequence, (uint32_t)rtt_us,
                   s_ping_stats.rx_count, s_ping_stats.tx_count,
                   s_ping_stats.err_count, s_ping_stats.timeout_count);
        }
    }
}

/**
 * @brief Get health ping statistics (diagnostics).
 *
 * @details
 * **NEW in v2.5.0:** Returns ping-pong validation statistics.
 *
 * **Thread Safety:** May be called from any thread (mutex-protected).
 *
 * @param tx_count Output: number of health frames transmitted
 * @param rx_count Output: number of valid ping responses received
 * @param err_count Output: number of validation errors (length/sequence)
 * @param timeout_count Output: number of timeouts (>10ms)
 * @param last_rtt_us Output: last round-trip time (microseconds)
 *
 * @pre All output pointers != NULL
 * @post Output parameters filled with current statistics
 */
void eth_health_get_stats(uint32_t *tx_count, uint32_t *rx_count,
                          uint32_t *err_count, uint32_t *timeout_count,
                          uint32_t *last_rtt_us)
{
    /* Validate all pointers before accessing any */
    if (!tx_count || !rx_count || !err_count || !timeout_count || !last_rtt_us) {
        fprintf(stderr, "[eth_health] ERROR: NULL pointer passed to eth_health_get_stats\n");
        return;
    }

    pthread_mutex_lock(&g_hlth_check.mutex);
    *tx_count = s_ping_stats.tx_count;
    *rx_count = s_ping_stats.rx_count;
    *err_count = s_ping_stats.err_count;
    *timeout_count = s_ping_stats.timeout_count;
    *last_rtt_us = s_ping_stats.last_rtt_us;
    pthread_mutex_unlock(&g_hlth_check.mutex);
}

/**
 * @brief Print health statistics to stdout
 * 
 * @details
 * **NEW in v2.6.0:** Prints comprehensive health monitoring statistics.
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread
 * 
 * @pre eth_health_init() called
 * @post Statistics printed to stdout
 */
void eth_health_print_stats(void)
{
    uint32_t tx, rx, err, timeout, rtt;
    eth_health_get_stats(&tx, &rx, &err, &timeout, &rtt);
    
    pthread_mutex_lock(&g_hlth_check.mutex);
    uint32_t recoveries = g_hlth_check.total_recoveries;
    uint32_t consecutive = g_hlth_check.consecutive_failures;
    pthread_mutex_unlock(&g_hlth_check.mutex);
    
    printf("═══════════════════════════════════════════════════════\n");
    printf("Health Monitor Statistics\n");
    printf("═══════════════════════════════════════════════════════\n");
    printf("Transmitted: %u\n", tx);
    printf("Received: %u\n", rx);
    printf("Errors: %u\n", err);
    printf("Timeouts: %u\n", timeout);
    printf("Recoveries: %u\n", recoveries);
    printf("Consecutive missed: %u\n", consecutive);
    printf("Last RTT: %u us\n", rtt);
    
    if (tx > 0) {
        float success_rate = (float)rx * 100.0f / (float)tx;
        printf("Success Rate: %.2f%%\n", success_rate);
    }
    
    printf("═══════════════════════════════════════════════════════\n");
}

/* ========================================================================= */
/* HEALTH MONITOR THREAD */
/* ========================================================================= */

/**
 * @brief Health monitor thread entry point.
 *
 * @details
 * **MODIFIED in v2.5.0:** Added ping-pong validation support.
 *
 * Infinite loop that:
 * 1. Waits for hlth_update(true) (blocks on condvar)
 * 2. Samples ADC (voltage, current)
 * 3. Samples disk usage
 * 4. Builds health frame (19 bytes)
 * 5. Records transmission timestamp and sequence (NEW in v2.5.0)
 * 6. Sends via TesterEth_PushData_Health() (bypasses TX queue)
 * 7. Posts to optional semaphore (if set)
 * 8. Sleeps for HEALTH_PERIOD_S (60s) or until signaled
 * 9. Re-checks isTestStarted flag
 * 10. If false, goes back to step 1; else repeats from step 2
 *
 * **Health Frame Format:**
 * ```
 * Byte 0: NestId
 * Byte 1: 0x20 (HEALTH_CMD_BYTE)
 * Byte 2: Rolling counter (0x00..0xFF)
 * Byte 3-6: Voltage (mV, 4 bytes, big-endian, signed)
 * Byte 7-10: Current (mA, 4 bytes, big-endian, signed)
 * Byte 11-12: Token counter (2 bytes, big-endian)
 * Byte 13: SD card state (1 byte)
 * Byte 14-17: Iteration number (4 bytes, big-endian)
 * Byte 18: Disk remaining (%, 1 byte)
 * ```
 *
 * **Ping-Pong Protocol (NEW in v2.5.0):**
 * - Firmware sends health frame (NestId + 0x20 + sequence + data)
 * - Host echoes back: NestId + 0x60 + sequence
 * - Firmware validates: length (3 bytes), sequence match, RTT (<10ms)
 * - Statistics tracked: TX count, RX count, errors, timeouts, RTT
 *
 * **ADC Sampling:**
 * - Voltage: Only sampled if adc_get_ign_on() == true
 * - Current: Only sampled if adc_get_ign_on() && adc_get_wake_up()
 * - Zero returned if conditions not met
 *
 * **Disk Usage:**
 * - Sampled from /run/media/sda
 * - Percentage remaining = (total - used) * 100 / total
 * - Returns 0% if disk unmounted (total == 0)
 *
 * **Network Transmission:**
 * - Sent to dedicated health UDP port (data_port + 1)
 * - Bypasses TX queue (no competition with command responses)
 * - Uses TesterEth_PushData_Health() for immediate transmission
 *
 * **Thread Safety:**
 * - This is the ONLY thread that reads ADC/disk metrics
 * - Multiple instances would race on global state (undefined behavior)
 *
 * @param arg Pointer to health_monitor_t (pass &g_hlth_check)
 * @return Never returns (infinite loop)
 *
 * @pre eth_health_init() called
 * @pre arg != NULL && arg == &g_hlth_check
 *
 * @note Spawn exactly ONE instance of this thread.
 */
void *health_monitor(void *arg)
{
    health_monitor_t *hlth = (health_monitor_t *)arg;
    uint8_t frame[ETH_DATALEN_MAX];
    uint16_t flen;
    //uint8_t u8_NestId = get_nestid();

    char* c_Time_out = getenv("ETH_HEALTH_PERIOD_S");
    if (c_Time_out) {
        ETH_HEALTH_PERIOD_S = (uint8_t)strtoull(c_Time_out, NULL, 10);
    }

    c_Time_out = getenv("HEALTH_DELAYED_ACK_THRESHOLD_US");
    if (c_Time_out) {
        HEALTH_DELAYED_ACK_THRESHOLD_US = (uint8_t)strtoull(c_Time_out, NULL, 10);
    }

    printf("[eth_health] health monitor thread started and periodicity : %u \n", ETH_HEALTH_PERIOD_S);

    while (1) {
        /* ─────────────────────────────────────────────────────────────── */
        /* Wait until a test is active */
        /* ─────────────────────────────────────────────────────────────── */
        pthread_mutex_lock(&hlth->mutex);
        while (!hlth->isTestStarted)
            pthread_cond_wait(&hlth->cond, &hlth->mutex);
        pthread_mutex_unlock(&hlth->mutex);

        /* ─────────────────────────────────────────────────────────────── */
        /* Sample ADC (voltage and current) */
        /* ─────────────────────────────────────────────────────────────── */

        /* Voltage: only sample if ignition is on */
        int32_t voltage = adc_get_ign_on()
                          ? ADC_Measure_Voltage(0) : 0;

        /* Current: only sample if ignition on AND wake-up active */
        int32_t current = (adc_get_ign_on() && adc_get_wake_up())
                          ? ADC_Measure_Current(0) : 0;

        /* ─────────────────────────────────────────────────────────────── */
        /* Sample disk usage */
        /* ─────────────────────────────────────────────────────────────── */

        uint64_t total_space = 0, used_space = 0;
        get_diskUsage("/run/media/sda", &total_space, &used_space);

        /* Guard against divide-by-zero when the disk is unmounted. */
        uint8_t pct_remaining = 0;
        if (total_space > 0) {
            uint64_t rem = total_space - used_space;
            pct_remaining = (uint8_t)((rem * 100u) / total_space);
        }

        /* ─────────────────────────────────────────────────────────────── */
        /* Build health frame (19 bytes) */
        /* ─────────────────────────────────────────────────────────────── */

        flen = 0;

        /* Header: NestId + Command byte + Rolling counter */
        frame[flen++] = u8_NestId;
        frame[flen++] = 0x20; /* HEALTH_CMD_BYTE */
        
        /* Increment counter under mutex protection */
        pthread_mutex_lock(&hlth->mutex);
        uint8_t current_seq = s_health_byte_ctr++;
        pthread_mutex_unlock(&hlth->mutex);

        frame[flen++] = current_seq; /* rolling counter */

        /* Voltage: 4 bytes big-endian signed */
        frame[flen++] = (uint8_t)((voltage >> 24) & 0xFF);
        frame[flen++] = (uint8_t)((voltage >> 16) & 0xFF);
        frame[flen++] = (uint8_t)((voltage >> 8) & 0xFF);
        frame[flen++] = (uint8_t)( voltage & 0xFF);

        /* Current: 4 bytes big-endian signed */
        frame[flen++] = (uint8_t)((current >> 24) & 0xFF);
        frame[flen++] = (uint8_t)((current >> 16) & 0xFF);
        frame[flen++] = (uint8_t)((current >> 8) & 0xFF);
        frame[flen++] = (uint8_t)( current & 0xFF);

        /* Token counter: 2 bytes big-endian */
        frame[flen++] = (uint8_t)(u16_CountNumberofTokens >> 8);
        frame[flen++] = (uint8_t)(u16_CountNumberofTokens & 0xFF);

        /* SD card state: 1 byte */
        frame[flen++] = SDCard_GetSDCard_CurrentState();

        /* Iteration number: 4 bytes */
        flen += SharedLib_CopyVarToBuff(get_itr_no(SD_SEQ), &frame[flen], 4);

        /* Remaining disk %: 1 byte */
        frame[flen++] = pct_remaining;

        /* ═════════════════════════════════════════════════════════════
         * NEW in v2.5.0: Record transmission timestamp and sequence
         * ═════════════════════════════════════════════════════════════ */

        /* Record timestamp and sequence BEFORE transmission */
        pthread_mutex_lock(&hlth->mutex);
        s_last_tx_timestamp_us = get_timestamp_us();
        s_last_tx_sequence = frame[2]; /* sequence is byte 2 (after NestId and 0x20) */
        s_ping_stats.tx_count++;
        pthread_mutex_unlock(&hlth->mutex);

        /* ─────────────────────────────────────────────────────────────── */
        /* Send directly on the HEALTH socket */
        /* ─────────────────────────────────────────────────────────────── */

        /* Using TesterEth_PushData_Health() bypasses the TX queue and
         * writes immediately to the dedicated health UDP socket
         * (port ETH_HEALTH_PORT(nest_id) = data_port + 1). */
        TesterEth_PushData_Health(frame, flen);

        if (hlth->p_sem != NULL)
            sem_post(hlth->p_sem);

        /* ─────────────────────────────────────────────────────────────── */
        /* Wait for the next sample period or an early wake-up */
        /* ─────────────────────────────────────────────────────────────── */

        /* Use a timed condvar wait under hlth->mutex. hlth_update()
         * signals the condvar, so the thread wakes and re-checks the flag
         * immediately — health stops within one condvar signal latency
         * (typically < 100 µs) of hlth_update(false) being called. */

        /* Use CLOCK_MONOTONIC for deadline computation (matches condvar clock) */
        struct timespec wake;
        pthread_mutex_lock(&hlth->mutex);
        if (clock_gettime(CLOCK_MONOTONIC, &wake) != 0) {
            fprintf(stderr, "[eth_health] ERROR: clock_gettime failed, using sleep fallback\n");
            pthread_mutex_unlock(&hlth->mutex);
            sleep(ETH_HEALTH_PERIOD_S);
            pthread_mutex_lock(&hlth->mutex);
        } else {
            wake.tv_sec += ETH_HEALTH_PERIOD_S;
            /* Wait up to PERIOD seconds or until signalled. */
            int ret = pthread_cond_timedwait(&hlth->cond, &hlth->mutex, &wake);
            if (ret != 0 && ret != ETIMEDOUT) {
                fprintf(stderr, "[eth_health] WARNING: pthread_cond_timedwait failed: %d\n", ret);
            }
        }
        /* Re-read the flag while we still hold the mutex. */
        bool still_active = hlth->isTestStarted;
        pthread_mutex_unlock(&hlth->mutex);

        if (!still_active)
            continue; /* loop back → re-enter the "wait until active" block */
    }

    return NULL;
}

/**
 * @brief Reset health sequence counter to zero
 * 
 * @details
 * Resets the rolling sequence counter to 0. Used when starting a new test
 * to ensure sequence numbers start from a known state.
 * 
 * **Thread Safety:**
 * - NOT thread-safe
 * - Call only when health monitoring is stopped
 * 
 * @pre Health monitoring stopped (hlth_update(false) called)
 * @post Sequence counter reset to 0
 */
void reset_s_health_byte_ctr_fun(void)
{
    s_health_byte_ctr = 0;
}
