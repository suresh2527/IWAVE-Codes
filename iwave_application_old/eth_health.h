/**
 * @file eth_health.h
 * @brief Health monitoring module - public interface
 *
 * @details
 * Provides periodic health telemetry with echo-based liveness detection.
 * 
 * **Architecture:**
 * - Single thread samples system metrics every 60 seconds
 * - Health frame sent to host on dedicated UDP socket
 * - Host echoes frame back for liveness validation
 * - Timeout detection if no echo received within 1 second
 * 
 * **Health Metrics:**
 * - Supply voltage (mV)
 * - Supply current (mA)
 * - Token counter (SD card parser state)
 * - SD card state
 * - Test iteration number
 * - Disk usage percentage
 * 
 * **Thread Safety:**
 * - All public APIs are thread-safe (mutex-protected)
 * - Single health monitor thread (no race conditions)
 * 
 * @author [Santosh]
 * @date 2026-03-26
 * @version 3.0.0
 */

#ifndef ETH_HEALTH_H
#define ETH_HEALTH_H

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <semaphore.h>

/* ========================================================================= */
/* CONFIGURATION */
/* ========================================================================= */

/**
 * @defgroup HEALTH_CONFIG Health Monitor Configuration
 * @{
 */

/** Echo response timeout (milliseconds) */
#define HEALTH_ECHO_TIMEOUT_MS 10000

/** Maximum consecutive echo timeouts before link-dead alarm */
#define HEALTH_MAX_FAILURES 3

/** Maximum Ethernet datagram size (bytes) */
#define ETH_DATALEN_MAX 1500

/* ═════════════════════════════════════════════════════════════════
 * NEW in v2.6.0: Missing ACK Detection
 * ═════════════════════════════════════════════════════════════════ */

/**
* @brief Default timeout threshold for missing ACK detection (milliseconds)
*
* If no ACK received within this time after transmission, it's considered
* a timeout. Can be changed at runtime via eth_health_configure_timeout().
*
* Updated in v2.6.1: Changed from 100ms to 60000ms (60 seconds)
*
* @note This is the MISSING ACK threshold (much longer than RTT threshold)
*/
#define HEALTH_DEFAULT_TIMEOUT_MS 60000 /* 60 seconds */

/**
 * @brief Default maximum consecutive missed ACKs before alert
 * 
 * If this many consecutive ACKs are missed, a "LINK DEAD" alert is printed.
 * Can be changed at runtime via eth_health_configure_timeout().
 * Default: 5 consecutive misses
 */
#define HEALTH_DEFAULT_MAX_MISSED 1//5

/** @} */ /* HEALTH_CONFIG */

/* ========================================================================= */
/* PROTOCOL CONSTANTS */
/* ========================================================================= */

/**
 * @defgroup HEALTH_PROTOCOL Health Frame Protocol
 * @{
 */

/** Health frame opcode (byte 1 of frame) */
#define ETH_HEALTH_RESP_BYTE 0xA0

/** @} */ /* HEALTH_PROTOCOL */

/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief Health monitor state structure
 * 
 * @details
 * Contains all state for the health monitoring subsystem:
 * - Thread handle and synchronization primitives
 * - Test active flag
 * - Echo-based liveness tracking
 * - Statistics counters
 * 
 * **Thread Safety:**
 * - All fields protected by mutex (except thread handle)
 * - Access only via public APIs (eth_health_*)
 * 
 * **Lifecycle:**
 * - Initialized by eth_health_init()
 * - Modified by hlth_update() and health_monitor()
 * - Destroyed by eth_health_destroy()
 */
typedef struct {
    /* ─────────────────────────────────────────────────────────────────── */
    /* Thread management */
    /* ─────────────────────────────────────────────────────────────────── */
    
    /** Health monitor thread handle */
    pthread_t thread;
    
    /** Mutex protecting isTestStarted flag */
    pthread_mutex_t mutex;
    
    /** Condition variable for start/stop signaling */
    pthread_cond_t cond;
    
    /** Optional semaphore posted after each health frame transmission */
    sem_t *p_sem;
    
    /* ─────────────────────────────────────────────────────────────────── */
    /* Test state */
    /* ─────────────────────────────────────────────────────────────────── */
    
    /** Test active flag (true = monitoring enabled) */
    volatile bool isTestStarted;
    
    /* ─────────────────────────────────────────────────────────────────── */
    /* Echo-based liveness tracking */
    /* ─────────────────────────────────────────────────────────────────── */
    
    /** Rolling sequence number (0-255, wraps around) */
    uint8_t health_sequence;
    
    /** Timestamp of last health frame sent (microseconds, CLOCK_MONOTONIC) */
    uint64_t last_health_sent_us;
    
    /** Timestamp of last echo received (microseconds, CLOCK_MONOTONIC) */
    uint64_t last_echo_recv_us;
    
    /* ═════════════════════════════════════════════════════════════════
     * NEW in v2.6.0: Missing ACK Detection
     * ═════════════════════════════════════════════════════════════════ */
    
    /** Consecutive echo timeout counter (0 = link healthy) */
    uint32_t consecutive_failures;
    
    /** Timeout threshold in milliseconds (configurable) */
    uint32_t timeout_ms;
    
    /** Maximum consecutive missed ACKs before alert (configurable) */
    uint32_t max_missed_count;
    
    /** Flag: Is timeout monitoring enabled? */
    bool monitoring_enabled;
    
    /** Flag: Has first ACK been received? (used to skip initial timeout) */
    bool first_ack_received;
    
    /* ─────────────────────────────────────────────────────────────────── */
    /* Statistics (diagnostics only) */
    /* ─────────────────────────────────────────────────────────────────── */
    
    /** Total health frames sent since init */
    uint32_t total_health_sent;
    
    /** Total echoes received since init */
    uint32_t total_echoes_recv;
    
    /** Total timeouts detected since init (NEW in v2.6.0) */
    uint32_t total_timeouts;
    
    /** Total recoveries from timeout state (NEW in v2.6.0) */
    uint32_t total_recoveries;
    
} health_monitor_t;

/* ========================================================================= */
/* GLOBAL INSTANCE */
/* ========================================================================= */

/**
 * @brief Global health monitor instance
 * 
 * @details
 * Single global instance accessed by all threads.
 * 
 * **Thread Safety:**
 * - Do NOT access fields directly
 * - Use public APIs (eth_health_*, hlth_update)
 * 
 * **Initialization:**
 * - Call eth_health_init() once at startup
 * - Call eth_health_destroy() at shutdown (optional)
 */
extern health_monitor_t g_hlth_check;

/* ========================================================================= */
/* PUBLIC API */
/* ========================================================================= */

/**
 * @defgroup HEALTH_API Public API Functions
 * @{
 */

/**
 * @brief Initialize health monitoring subsystem
 * 
 * @details
 * Must be called once at system startup before any other health APIs.
 * 
 * **Actions:**
 * - Initializes mutex and condition variable (CLOCK_MONOTONIC)
 * - Spawns health monitor thread (detached)
 * - Resets all state to defaults
 * 
 * **Thread Safety:**
 * - NOT thread-safe
 * - Call only from main thread during initialization
 * 
 * **Error Handling:**
 * - Prints error to stderr if thread creation fails
 * - Does NOT abort (allows graceful degradation)
 * 
 * @pre None
 * @post g_hlth_check initialized and thread running
 * @post Thread blocked on condvar (waiting for hlth_update(true))
 * 
 * @note Calling twice without eth_health_destroy() leaks resources
 * 
 * @see eth_health_destroy()
 * @see hlth_update()
 */
void eth_health_init(void);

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
void eth_health_destroy(void);

/**
 * @brief Start or stop health monitoring
 * 
 * @details
 * Signals health monitor thread to start/stop transmitting health frames.
 * 
 * **Behavior:**
 * - hlth_update(true): Thread starts sampling and transmitting
 * - hlth_update(false): Thread stops and blocks on condvar
 * 
 * **Response Time:**
 * - Thread responds within one condvar signal latency (typically < 100 µs)
 * - If called during 60s sleep, thread wakes immediately
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread
 * 
 * @param started true = start monitoring, false = stop monitoring
 * 
 * @pre eth_health_init() called
 * @post g_hlth_check.isTestStarted = started
 * @post Health thread woken up (condvar signaled)
 * @post If started=true, consecutive_failures reset to 0
 * 
 * @note Multiple calls with same value are safe (idempotent)
 * 
 * @see eth_health_init()
 */
void hlth_update(bool started);

/**
 * @brief Set optional semaphore for health frame synchronization
 * 
 * @details
 * If set, health monitor thread posts to this semaphore after each
 * frame transmission. Used by test harnesses to synchronize with
 * health packet timing.
 * 
 * **Use Cases:**
 * - Unit tests waiting for health frame transmission
 * - Integration tests validating health frame timing
 * - Performance tests measuring health overhead
 * 
 * **Thread Safety:**
 * - NOT thread-safe
 * - Call before spawning health thread (from eth_health_init)
 * 
 * @param p_sem Pointer to semaphore (NULL to disable)
 * 
 * @pre None
 * @post g_hlth_check.p_sem = p_sem
 * 
 * @note Semaphore must remain valid for lifetime of health thread
 * 
 * @see eth_health_init()
 */
void eth_health_set_sem(sem_t *p_sem);

/**
 * @brief Process incoming health echo response
 * 
 * @details
 * Called by command dispatcher when health frame is echoed back by host.
 * Validates sequence number, calculates RTT, and resets timeout counter.
 * 
 * **Expected Frame Format:**
 * ```
 * Byte 0: NestId
 * Byte 1: 0xA0 (ETH_HEALTH_RESP_BYTE)
 * Byte 2: Sequence number (0-255)
 * Byte 3-19: Health data (voltage, current, disk, etc.)
 * ```
 * 
 * **Validation:**
 * - Checks frame length (>= 3 bytes)
 * - Validates opcode (must be 0xA0)
 * - Checks test active flag (ignores if test stopped)
 * - Validates sequence number (warns if mismatch)
 * 
 * **Actions on Valid Echo:**
 * - Records echo timestamp
 * - Calculates and logs RTT
 * - Resets consecutive_failures to 0
 * - Increments total_echoes_recv counter
 * - Wakes health thread (if waiting for echo)
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread (typically RX thread)
 * 
 * @param data Received datagram buffer (echoed health frame)
 * @param len Datagram length (should be 20 bytes)
 * 
 * @pre eth_health_init() called
 * @post If valid echo: consecutive_failures = 0, last_echo_recv_ns updated
 * 
 * @note Out-of-order echoes are accepted (warns but doesn't reject)
 * 
 * @see health_monitor()
 */
void eth_health_process_ping_response(const uint8_t *data, uint16_t len);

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
 * 
 * @see eth_health_check_timeout()
 */
int eth_health_configure_timeout(uint32_t timeout_ms, uint32_t max_missed);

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
 * 
 * @see eth_health_configure_timeout()
 */
uint32_t eth_health_check_timeout(void);

/**
 * @brief Get health ping statistics (diagnostics)
 * 
 * @details
 * Returns comprehensive statistics about health monitoring.
 * 
 * **Statistics:**
 * - tx_count: Total health frames transmitted
 * - rx_count: Total valid ACKs received
 * - err_count: Total validation errors (length/sequence mismatch)
 * - timeout_count: Total timeouts detected
 * - last_rtt_us: Last measured round-trip time (microseconds)
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread
 * 
 * @param tx_count Output: total transmissions (NULL = skip)
 * @param rx_count Output: total receptions (NULL = skip)
 * @param err_count Output: total errors (NULL = skip)
 * @param timeout_count Output: total timeouts (NULL = skip)
 * @param last_rtt_us Output: last RTT in microseconds (NULL = skip)
 * 
 * @pre eth_health_init() called
 * @post Output parameters filled (if not NULL)
 * 
 * @note All parameters are optional (may be NULL)
 * 
 * @see eth_health_print_stats()
 */
void eth_health_get_stats(uint32_t *tx_count, uint32_t *rx_count,
                          uint32_t *err_count, uint32_t *timeout_count,
                          uint32_t *last_rtt_us);

/**
 * @brief Print health statistics to stdout
 * 
 * @details
 * **NEW in v2.6.0:** Prints comprehensive health monitoring statistics.
 * 
 * **Output Format:**
 * ```
 * ═══════════════════════════════════════════════════════
 * Health Monitor Statistics
 * ═══════════════════════════════════════════════════════
 * Transmitted: 100
 * Received: 95
 * Errors: 2
 * Timeouts: 3
 * Last RTT: 1800 us
 * Success Rate: 95.00%
 * ═══════════════════════════════════════════════════════
 * ```
 * 
 * **Thread Safety:**
 * - Thread-safe (mutex-protected)
 * - May be called from any thread
 * 
 * @pre eth_health_init() called
 * @post Statistics printed to stdout
 * 
 * @see eth_health_get_stats()
 */
void eth_health_print_stats(void);

/**
 * @brief Health monitor thread entry point
 * 
 * @details
 * Infinite loop that:
 * 1. Waits for hlth_update(true) (blocks on condvar)
 * 2. Samples ADC (voltage, current)
 * 3. Samples disk usage
 * 4. Builds health frame (20 bytes)
 * 5. Sends via TesterEth_PushData_Health() (bypasses TX queue)
 * 6. Waits for echo response (timeout 1s)
 * 7. Validates echo and calculates RTT
 * 8. Detects timeout if no echo received
 * 9. Posts to optional semaphore (if set)
 * 10. Sleeps for 60s or until signaled
 * 11. Re-checks isTestStarted flag
 * 12. If false, goes back to step 1; else repeats from step 2
 * 
 * **Health Frame Format (20 bytes):**
 * ```
 * Byte 0: NestId
 * Byte 1: 0xA0 (HEALTH_RESP_BYTE)
 * Byte 2: Sequence number (0-255, wraps)
 * Byte 3-6: Voltage (mV, 4 bytes, big-endian, signed)
 * Byte 7-10: Current (mA, 4 bytes, big-endian, signed)
 * Byte 11-12: Token counter (2 bytes, big-endian)
 * Byte 13: SD card state (1 byte)
 * Byte 14-17: Iteration number (4 bytes, big-endian)
 * Byte 18: Disk remaining (%, 1 byte)
 * Byte 19: Reserved (future use)
 * ```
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
 * **Echo Timeout Detection:**
 * - Records deadline BEFORE sending frame (now + 1s)
 * - After 1s wait, checks if last_echo_recv_ns < deadline
 * - Increments consecutive_failures if timeout
 * - Logs "LINK DEAD" if consecutive_failures >= 3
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
 * @warning Spawn exactly ONE instance of this thread
 * 
 * @see eth_health_init()
 * @see hlth_update()
 * @see eth_health_process_ping_response()
 */
void *health_monitor(void *arg);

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
 * 
 * @see health_monitor()
 */
void reset_s_health_byte_ctr_fun(void);
/** @} */ /* HEALTH_API */

#endif /* ETH_HEALTH_H */