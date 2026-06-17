/**
 * @file Eth_testerapp.c
 * @brief Top-level initialization and miscellaneous utility functions.
 *
 * @details
 * This file implements the top-level initialization sequence for the Ethernet
 * tester application. All protocol logic lives in eth_cmd_handler.c; all socket
 * work lives in eth_transport.c.
 *
 * **Initialization Sequence:**
 * 1. Read nest ID from hardware switch
 * 2. Initialize DATA socket (port 5000)
 * 3. Initialize HEALTH socket (port 5001)
 * 4. Initialize RX ring buffer
 * 5. Initialize TX priority queues
 * 6. Initialize command handler state
 * 7. Initialize health monitor state
 * 8. Spawn threads (TX, health TX, RX, health RX, worker, health monitor)
 * 9. Announce presence to host
 *
 * **Thread Spawning Order:**
 * - TX sender (HIGH): Started first for immediate command responses
 * - Health TX sender (LOW): Started second for immediate health responses
 * - RX receiver: Started third to begin receiving commands
 * - Health RX receiver: Started fourth for health socket commands
 * - Command worker: Started fifth to process commands
 * - Health monitor: Started last for periodic telemetry
 *
 * **Global State:**
 * - u8_NestId: Board identifier (read from hardware switch)
 * - u16_CountNumberofTokens: Token counter (sequence execution)
 * - BIND_IFACE: Interface name (e.g., "eth0")
 * - canwakeup: CAN wake-up flag
 * - Reset_flag: Reset flag (stops logging)
 *
 * @author [Santosh]
 * @date 2026-03-26
 * @version 2.4.26
 */

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <time.h>
#include "Eth_testerapp.h"
#include "eth_health.h"

/* ========================================================================= */
/* GLOBAL STATE (TODO: Encapsulate) */
/* ========================================================================= */

/**
 * @defgroup GLOBAL_STATE Global State Variables
 * @{
 *
 * @warning These globals violate encapsulation. Future refactoring should:
 * - Move to proper module APIs (getters/setters)
 * - Pass via function parameters instead of global access
 * - Use dependency injection for testability
 */

/**
 * @brief Board nest identifier (read from hardware switch at startup).
 *
 * Range: 0..255
 * Used for: IP address (10.0.0.<nest_id>), port calculation, frame headers
 */
uint8_t u8_NestId = 0x00;

/**
 * @brief Token counter (incremented by sequence execution engine).
 *
 * Tracks progress through test sequence. Reported in health frames.
 */
extern uint16_t u16_CountNumberofTokens;

/**
 * @brief Interface name to bind UDP socket to (e.g., "eth0").
 *
 * Set by application before calling tEth_Init().
 */
char *BIND_IFACE;

/**
 * @brief CAN wake-up flag (set by CAN_WAKEUP command handler).
 *
 * - 0: CAN wake-up disabled
 * - 1: CAN wake-up enabled
 */
uint8_t canwakeup = 0;


#define MAX_FILE_SIZE_BYTES (500ULL * 1024ULL * 1024ULL) // 500 MB in Bytes
#define BASE_FILE_NAME      "/run/media/sda/magna/maintenance_log.txt"

FILE *log_file = NULL;
uint64_t current_file_size = 0;
unsigned int file_index = 0;
uint8_t debug_enable = 0;
uint8_t log_flag = 0;

/**
 * @brief Mutex protecting log_file, current_file_size, file_index, log_flag
 *
 * CRITICAL: All access to these variables MUST hold this mutex.
 */
static pthread_mutex_t log_mutex = PTHREAD_MUTEX_INITIALIZER;

/**
 * @brief Reset flag (stops vision logging and ADC logger when true).
 *
 * Set by RESET_FIRMWARE command handler (LOGS_XYLON_STOP sub-type).
 */
bool Reset_flag = false;

/**
 * @brief Last reset sub-type received via TESTERETH_RESET_FIRMWARE.
 */
SubType_reset e_SubType_reset;

/**
 * @brief Vision/ADC logger contexts (defined by BSP layer).
 */
extern CurrentMonitor mon;
extern ADCLogger logger;

/**
 * @brief UDS timing context for inter-SoC timestamping.
 */
volcano_ctx uds_ctx;

/**
 * @brief Image counters (periodic and error counts).
 */
Img_count Img_per_err_count = {0, 0};

/** @} */ /* GLOBAL_STATE */

/* ========================================================================= */
/* RETRY ACK FLAGS (OWNED BY eth_cmd_handler.c, EXPOSED FOR sdcard MODULE) */
/* ========================================================================= */

/**
 * @brief FF retry acknowledgment flag.
 *
 * Set by RETRY_FF_ACK command handler, read by SD card module.
 */
static volatile bool s_ff_retry_ack = false;

/**
 * @brief SEQ retry acknowledgment flag.
 *
 * Set by RETRY_SEQ_ACK command handler, read by SD card module.
 */
static volatile bool s_seq_retry_ack = false;

/**
 * @brief Set FF retry acknowledgment flag.
 *
 * @param v true = retry acknowledged, false = clear flag
 */
void tEth_set_ff_retry_ack(bool v)
{
    s_ff_retry_ack = v;
}

/**
 * @brief Set SEQ retry acknowledgment flag.
 *
 * @param v true = retry acknowledged, false = clear flag
 */
void tEth_set_seq_retry_ack(bool v)
{
    s_seq_retry_ack = v;
}

/**
 * @brief Get FF retry acknowledgment flag.
 *
 * @return true if retry acknowledged, false otherwise
 */
bool tEth_get_ff_retry_ack(void)
{
    return s_ff_retry_ack;
}

/**
 * @brief Get SEQ retry acknowledgment flag.
 *
 * @return true if retry acknowledged, false otherwise
 */
bool tEth_get_seq_retry_ack(void)
{
    return s_seq_retry_ack;
}


/**
 * @brief Open or rotate log file (MUST hold log_mutex)
 *
 * - Closes existing log_file if open
 * - Opens new file based on file_index
 * - Updates current_file_size
 * - Sets log_file = NULL on failure
 *
 * @pre Caller holds log_mutex
 * @post log_file is valid or NULL
 */
static void open_or_rotate_log_locked(void)
{
    char dynamic_filename[256];

    /* Close existing file if open */
    if (log_file != NULL) {
        fclose(log_file);
        log_file = NULL; /* CRITICAL: Prevent double-free */
    }

    /* Build filename */
    if (file_index == 0) {
        snprintf(dynamic_filename, sizeof(dynamic_filename), "%s", BASE_FILE_NAME);
    }
    else {
        snprintf(dynamic_filename, sizeof(dynamic_filename),
            "/run/media/sda/magna/maintenance_log_%u.txt", file_index);
    }

    /* Open file in append mode */
    log_file = fopen(dynamic_filename, "a");
    if (log_file != NULL) {
        /* Get current file size */
        if (fseek(log_file, 0, SEEK_END) == 0) {
            long pos = ftell(log_file);
            current_file_size = (pos > 0) ? (uint64_t)pos : 0;
        }
        else {
            current_file_size = 0;
        }
        printf("[Maintenance] Log file opened: %s (size: %lu bytes)\n",
            dynamic_filename, (unsigned long)current_file_size);
    }
    else {
        fprintf(stderr, "[Maintenance] ERROR: Failed to open log file: %s (errno=%d: %s)\n",
            dynamic_filename, errno, strerror(errno));
        current_file_size = 0;
    }
}

/**
 * @brief Initialize logging system (thread-safe)
 *
 * Resets file_index to 0 and opens base log file.
 */
static void init_logging(void)
{
    pthread_mutex_lock(&log_mutex);

    file_index = 0;
    log_file = NULL;
    open_or_rotate_log_locked();

    pthread_mutex_unlock(&log_mutex);

    printf("[Maintenance] Logging initialized\n");
}

/**
 * @brief Stop maintenance logging (PUBLIC API, thread-safe)
 *
 * Closes log file and resets log_flag. Safe to call from any thread.
 * Idempotent (safe to call multiple times).
 */
void stop_log(void)
{
    pthread_mutex_lock(&log_mutex);

    if (log_file != NULL) {
        printf("[Maintenance] Closing log file (ptr=%p)\n", (void*)log_file);
        fclose(log_file);
        log_file = NULL; /* CRITICAL: Prevent double-free */
    }

    log_flag = 0;
    current_file_size = 0;

    pthread_mutex_unlock(&log_mutex);

    printf("[Maintenance] Logging stopped\n");
}

/* ========================================================================= */
/* INITIALIZATION */
/* ========================================================================= */

static void* maintenance_thread(void* arg)
{
    (void)arg;

    struct timespec last_keepalive = { 0 };
    struct timespec last_data_drain = { 0 };
    struct timespec last_health_drain = { 0 };
    struct timespec last_status_check = { 0 };

    const long KEEPALIVE_INTERVAL_NS = 45L * 1000000000L;
    const long DATA_DRAIN_INTERVAL_NS = 30L * 1000000000L;
    const long HEALTH_DRAIN_INTERVAL_NS = 60L * 1000000000L;
    const long STATUS_INTERVAL_NS = 1L * 1000000000L;

    clock_gettime(CLOCK_MONOTONIC, &last_keepalive);
    last_data_drain = last_keepalive;
    last_health_drain = last_keepalive;
    last_status_check = last_keepalive;

    printf("[maintenance] thread started (ARP keepalive + error queue drain)\n");

    char* c_Time_out = getenv("Debug_log_enable");
    if (c_Time_out) {
        debug_enable = (uint8_t)strtoull(c_Time_out, NULL, 10);
    }

    while (1) {
        /* ─────────────────────────────────────────────────────────────
         * Auto-start logging when test starts
         * ───────────────────────────────────────────────────────────── */
        pthread_mutex_lock(&log_mutex);
        int should_init = (!log_flag && g_hlth_check.isTestStarted && debug_enable);
        pthread_mutex_unlock(&log_mutex);

        if (should_init) {
            pthread_mutex_lock(&log_mutex);
            /* Double-check after acquiring lock */
            if (!log_flag && g_hlth_check.isTestStarted && debug_enable) {
                log_flag = 1;
                pthread_mutex_unlock(&log_mutex);
                init_logging();
            }
            else {
                pthread_mutex_unlock(&log_mutex);
            }
        }

        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);

        /* ─────────────────────────────────────────────────────────────
         * ARP keepalive every 45s
         * ───────────────────────────────────────────────────────────── */
        long elapsed_keepalive = (now.tv_sec - last_keepalive.tv_sec) * 1000000000L +
            (now.tv_nsec - last_keepalive.tv_nsec);
        if (elapsed_keepalive >= KEEPALIVE_INTERVAL_NS) {
            last_keepalive = now;
        }

        /* ─────────────────────────────────────────────────────────────
         * Drain DATA socket error queue every 30s
         * ───────────────────────────────────────────────────────────── */
        long elapsed_data = (now.tv_sec - last_data_drain.tv_sec) * 1000000000L +
            (now.tv_nsec - last_data_drain.tv_nsec);
        if (elapsed_data >= DATA_DRAIN_INTERVAL_NS) {
            eth_transport_drain_errors();
            last_data_drain = now;
        }

        /* ─────────────────────────────────────────────────────────────
         * Drain HEALTH socket error queue every 60s
         * ───────────────────────────────────────────────────────────── */
        long elapsed_health = (now.tv_sec - last_health_drain.tv_sec) * 1000000000L +
            (now.tv_nsec - last_health_drain.tv_nsec);
        if (elapsed_health >= HEALTH_DRAIN_INTERVAL_NS) {
            eth_health_transport_drain_errors();
            last_health_drain = now;
        }

        /* ─────────────────────────────────────────────────────────────
         * Write status every 1s
         * ───────────────────────────────────────────────────────────── */
        long elapsed_Check_status = (now.tv_sec - last_status_check.tv_sec) * 1000000000L +
            (now.tv_nsec - last_status_check.tv_nsec);

        if (elapsed_Check_status >= STATUS_INTERVAL_NS) {
            pthread_mutex_lock(&log_mutex);

            /* Check file rotation */
            if (current_file_size >= MAX_FILE_SIZE_BYTES) {
                file_index++;
                printf("[Maintenance] Rotating log file (index: %u)\n", file_index);
                open_or_rotate_log_locked();
            }

            /* Write status line */
            if (log_file != NULL) {
                struct timespec wall_time;
                clock_gettime(CLOCK_REALTIME, &wall_time);

                struct tm result_time;
                localtime_r(&wall_time.tv_sec, &result_time);

                char timestamp_str[32];
                strftime(timestamp_str, sizeof(timestamp_str), "%d:%m:%Y-%H:%M:%S", &result_time);

                int written = fprintf(log_file,
                    "[%s] - [Maintenance] State: %d, Token: %d, Step no: %u, Itr no: %u\n",
                    timestamp_str,
                    SDCard_GetSDCard_CurrentState(),
                    get_TokenDetails(),
                    u16_CountNumberofTokens,
                    get_itr_no(SD_SEQ));

                if (written > 0) {
                    current_file_size += (uint64_t)written;
                }

                fflush(log_file);
            }

            pthread_mutex_unlock(&log_mutex);
            last_status_check = now;
        }

        /* ─────────────────────────────────────────────────────────────
         * Check for missing ACKs
         * ───────────────────────────────────────────────────────────── */
        eth_health_check_timeout();

        /* ─────────────────────────────────────────────────────────────
         * Sleep 100ms
         * ───────────────────────────────────────────────────────────── */
        struct timespec sleep_ts = { 0, 100000000L };
        nanosleep(&sleep_ts, NULL);
    }

    return NULL;
}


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
 * - tx_sender_thread (HIGH queue → DATA socket)
 * - health_tx_sender_thread (LOW queue → HEALTH socket)
 * - eth_rx_recv_thread (DATA recvfrom → RX queue)
 * - eth_health_recv_thread (HEALTH recvfrom → RX queue)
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
void tEth_Init(void)
{
    BIND_IFACE = getenv("INTERFACE");
    /* ─────────────────────────────────────────────────────────────────── */
    /* 1. Read nest ID from hardware switch */
    /* ─────────────────────────────────────────────────────────────────── */

    u8_NestId = gpio_read_nest_id();

    printf("[tEth] ═══════════════════════════════════════════════════════════\n");
    printf("[tEth] Initializing Ethernet tester application v2.5.0\n");
    printf("[tEth] NEW: Dual worker thread architecture (data + health)\n");
    printf("[tEth] ═══════════════════════════════════════════════════════════\n");
    printf("[tEth] Nest ID: %u\n", (unsigned)u8_NestId);
    printf("[tEth] Data port: %u (10.0.0.%u)\n",
           ETH_DATA_PORT(u8_NestId), (unsigned)u8_NestId);
    printf("[tEth] health port = %u (10.0.0.%u)\n",
           ETH_HEALTH_PORT(u8_NestId), (unsigned)u8_NestId);

    /* ─────────────────────────────────────────────────────────────────── */
    /* 2. Open and bind DATA UDP socket (command/result traffic) */
    /* ─────────────────────────────────────────────────────────────────── */

    /* Board IP: 10.0.0.<nest_id>
     * Data port: 5000 */
    int sockfd = eth_transport_init(u8_NestId, BIND_IFACE);
    if (sockfd < 0) {
        fprintf(stderr, "[tEth] FATAL: eth_transport_init failed\n");
        exit(EXIT_FAILURE);
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* 3. Open and bind HEALTH UDP socket (telemetry traffic) */
    /* ─────────────────────────────────────────────────────────────────── */

    /* Same board IP as data socket.
     * Health port: data_port + 1 = 5001
     * eth_health_transport_init() reuses nest_id and bind_iface
     * cached by eth_transport_init() — call after step 2. */
    if (eth_health_transport_init() < 0) {
        fprintf(stderr, "[tEth] FATAL: eth_health_transport_init failed\n");
        exit(EXIT_FAILURE);
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* 4. Prepare RX ring buffer (uses CLOCK_MONOTONIC) */
    /* ─────────────────────────────────────────────────────────────────── */

    eth_rx_queue_init();

    /* ─────────────────────────────────────────────────────────────────── */
    /* 5. Prepare TX priority queues (use CLOCK_MONOTONIC) */
    /* ─────────────────────────────────────────────────────────────────── */

    eth_tx_queue_init();

    /* ─────────────────────────────────────────────────────────────────── */
    /* 6. Reset command-handler state */
    /* ─────────────────────────────────────────────────────────────────── */

    eth_cmd_handler_init();

    /* ─────────────────────────────────────────────────────────────────── */
    /* 7. Initialize health monitor synchronization objects */
    /* ─────────────────────────────────────────────────────────────────── */

    eth_health_init();

    /* ─────────────────────────────────────────────────────────────────── */
    /* 8. Spawn threads */
    /* ─────────────────────────────────────────────────────────────────── */

    pthread_attr_t attr;
    pthread_attr_init(&attr);

    /* Set threads detached so the kernel reclaims their TCB immediately
     * on exit. Without this the TCB leaks until the process calls
     * pthread_join(), which never happens here because the tid handles
     * are discarded after each pthread_create(). All worker threads run
     * forever, but the detached state is still the correct contract to
     * declare since there is no join site anywhere in this codebase. */
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);

    pthread_t tid;

    /* TX sender: runs first so any immediate ACKs generated during startup
     * can be sent without blocking the command worker. */
    if (pthread_create(&tid, &attr, tx_sender_thread, NULL) != 0) {
        perror("[tEth] FATAL: tx_sender_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth] TX sender thread spawned\n");

    /* Health TX sender (LOW priority → HEALTH socket) */
    if (pthread_create(&tid, &attr, health_tx_sender_thread, NULL) != 0) {
        perror("[tEth] FATAL: health_tx_sender_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth] Health TX sender thread spawned (LOW priority)\n");


    /* RX receiver: tight recvfrom() loop — no processing here. */
    if (pthread_create(&tid, &attr, eth_rx_recv_thread, NULL) != 0) {
        perror("[tEth] FATAL: eth_rx_recv_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth] RX receiver thread spawned\n");

    /* Health RX receiver: tight recvfrom() loop on the HEALTH socket.
     * Packets received here (0x13, 0x15, 0x18) are pushed with
     * from_health=true so the dispatcher sends responses back on the
     * health socket automatically. */
    if (pthread_create(&tid, &attr, eth_health_recv_thread, NULL) != 0) {
        perror("[tEth] FATAL: eth_health_recv_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth] health RX receiver thread spawned\n");

    /* ═════════════════════════════════════════════════════════════════
     * NEW in v2.5.0: Dual command worker threads
     * ═════════════════════════════════════════════════════════════════ */

    /* Data command worker (0x01-0x12, 0x14, 0x16, 0x19, 0x4B, 0x4D) */
    if (pthread_create(&tid, &attr, eth_cmd_worker_data_thread, NULL) != 0) {
        perror("[tEth] FATAL: eth_cmd_worker_data_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth]  Data command worker thread spawned (NEVER blocked by health)\n");

    /* Health command worker (0x13, 0x15, 0x17, 0x18, 0x60) */
    if (pthread_create(&tid, &attr, eth_cmd_worker_health_thread, NULL) != 0) {
        perror("[tEth] FATAL: eth_cmd_worker_health_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth]  Health command worker thread spawned (may block 5ms on 0x17)\n");

    /* Health monitor (periodic telemetry) */
    if (pthread_create(&g_hlth_check.thread, &attr,
                       health_monitor, (void *)&g_hlth_check) != 0) {
        perror("[tEth] FATAL: health_monitor");
        exit(EXIT_FAILURE);
    }
    printf("[tEth] health monitor thread spawned\n");

    /* Maintenance thread  */
    if (pthread_create(&tid, &attr, maintenance_thread, NULL) != 0) {
        perror("[tEth] FATAL: maintenance_thread");
        exit(EXIT_FAILURE);
    }
    printf("[tEth] maintenance thread spawned (ARP keepalive + error drain)\n");

    pthread_attr_destroy(&attr);

    /* 7. Announce board presence to the host.
     *    Sent after all threads are live so the TX sender thread can handle
     *    any immediate retransmission if needed. */
    // TODO Already taken care
    //tEth_AnnouncePresence();

    printf("[tEth] initialisation complete\n");
}

/* ========================================================================= */
/* PRESENCE ANNOUNCEMENT */
/* ========================================================================= */

/**
 * @brief Announce board presence to host.
 *
 * @details
 * Sends a structured 14-byte frame on the DATA socket containing:
 * - NestId (1 byte)
 * - Opcode (0x00 = INIT/presence, 1 byte)
 * - NestId (repeated, 1 byte)
 * - Board IPv4 address (10.0.0.<nest_id>, 4 bytes)
 * - DATA port (2 bytes, big-endian)
 * - HEALTH port (2 bytes, big-endian)
 * - Firmware version (major.minor.patch, 3 bytes)
 *
 * **Frame Format:**
 * ```
 * Byte 0: NestId
 * Byte 1: 0x00 (ETH_ANNOUNCE_OPCODE)
 * Byte 2: NestId (repeated)
 * Byte 3-6: IPv4 address (10.0.0.<nest_id>)
 * Byte 7-8: DATA port (big-endian)
 * Byte 9-10: HEALTH port (big-endian)
 * Byte 11: Firmware major version
 * Byte 12: Firmware minor version
 * Byte 13: Firmware patch level
 * ```
 *
 * **Transmission:**
 * - Sent via TesterEth_PushData() (bypasses TX queue)
 * - Immediate transmission (no queuing delay)
 * - Host receives announcement before any other traffic
 *
 * **Usage:**
 * - Called automatically at end of tEth_Init()
 * - May be called manually to re-announce (e.g., after host reconnect)
 *
 * @pre tEth_Init() called (sockets and threads ready)
 * @post Host receives announcement frame
 *
 * @note Thread-safe (may be called from any thread).
 */
void tEth_AnnouncePresence(void)
{
    uint8_t  frame[14];
    uint16_t flen = 0;

    uint16_t data_port   = ETH_DATA_PORT(u8_NestId);
    uint16_t health_port = ETH_HEALTH_PORT(u8_NestId);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Build announcement frame */
    /* ─────────────────────────────────────────────────────────────────── */

    /* Header: NestId + Opcode + NestId (repeated) */
    frame[flen++] = u8_NestId;
    frame[flen++] = ETH_ANNOUNCE_OPCODE;
    frame[flen++] = u8_NestId; /* repeated for host-side filtering */

    /* Board IPv4: 10.0.0.<nest_id> as four individual octets */
    frame[flen++] = 10u;
    frame[flen++] = 0u;
    frame[flen++] = 0u;
    frame[flen++] = u8_NestId;

    /* Data port (16-bit big-endian) */
    frame[flen++] = (uint8_t)(data_port >> 8);
    frame[flen++] = (uint8_t)(data_port & 0xFFu);

    /* Health port (16-bit big-endian) */
    frame[flen++] = (uint8_t)(health_port >> 8);
    frame[flen++] = (uint8_t)(health_port & 0xFFu);

    /* Firmware version (major.minor.patch) */
    frame[flen++] = ETH_FW_MAJOR;
    frame[flen++] = ETH_FW_MINOR;
    frame[flen++] = ETH_FW_PATCH;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Send immediately on DATA socket (bypasses TX queue) */
    /* ─────────────────────────────────────────────────────────────────── */

    TesterEth_PushData(frame, flen);

    printf("[tEth] presence announced to host"
           " (nest=%u data_port=%u health_port=%u"
           " fw=%u.%u.%u)\n",
           (unsigned)u8_NestId,
           (unsigned)data_port,
           (unsigned)health_port,
           (unsigned)ETH_FW_MAJOR,
           (unsigned)ETH_FW_MINOR,
           (unsigned)ETH_FW_PATCH);
}

/* ========================================================================= */
/* UTILITY FUNCTIONS */
/* ========================================================================= */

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
                        uint16_t u16_DataLen)
{
    /* Cast through uintptr_t to suppress pointer-from-int warnings on
     * 64-bit builds where uint32_t is narrower than a pointer. */
    const uint8_t *src = (const uint8_t *)(uintptr_t)Address;
    memcpy(u8_Buffer, src, u16_DataLen);
}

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
void append_hex_data_to_file(const uint8_t *data, size_t dataSize)
{
    char path[100];
    char tr_path[120];
    char fname[160];

    SD_GetFolderPath(path);

    /* Use snprintf instead of strcat on an uninitialized buffer */
    snprintf(tr_path, sizeof(tr_path), "%s/Test_Results", path);
    (void)create_folder(tr_path);

    uint32_t itr_no = get_itr_no(SD_SEQ);
    //uint32_t itr_no = get_itr_no();
    snprintf(fname, sizeof(fname), "%s/TR_%u.txt", tr_path, itr_no);

    FILE *fp = fopen(fname, "a");
    if (!fp) {
        perror("[tEth] append_hex_data_to_file: fopen");
        return;
    }

    for (size_t i = 0; i < dataSize; ++i)
        fprintf(fp, "%02X ", data[i]);
    fprintf(fp, "\n");
    fclose(fp);
}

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
bool is_sda_mounted(void)
{
    FILE *fp = fopen("/proc/mounts", "r");
    if (!fp) {
        perror("[tEth] is_sda_mounted: /proc/mounts");
        return false;
    }

    char line[256];
    while (fgets(line, sizeof(line), fp)) {
        char *tok = strtok(line, " ");
        if (tok && strcmp(tok, "/dev/sda") == 0) {
            fclose(fp);
            return true;
        }
    }

    fclose(fp);
    return false;
}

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
void sleep_millis(long milliseconds)
{
    struct timespec ts;
    ts.tv_sec = milliseconds / 1000;
    ts.tv_nsec = (milliseconds % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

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
void print_current_time_with_millis(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);

    struct tm *tm_info = localtime(&ts.tv_sec);
    char buf[32];
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", tm_info);
    printf("Current time: %s.%03ld\n", buf, ts.tv_nsec / 1000000L);
}



