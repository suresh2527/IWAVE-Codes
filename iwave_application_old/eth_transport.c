/**
 * @file eth_transport.c
 * @brief UDP socket layer implementation for dual-channel Ethernet communication.
 *
 * @details
 * This file implements a dual-socket UDP transport layer with separate channels
 * for command/result traffic (DATA) and telemetry/health traffic (HEALTH).
 *
 * **Socket Allocation:**
 * ```
 * DATA socket:
 * - Bind: 10.0.0.<nest_id>:ETH_DATA_PORT(nest_id)
 * - Peer: 10.0.0.16:ETH_DATA_PORT(nest_id)
 * - RX buffer: 8 MB (absorbs bursts during slow SD/UART operations)
 * - TX buffer: 4 MB
 *
 * HEALTH socket:
 * - Bind: 10.0.0.<nest_id>:ETH_HEALTH_PORT(nest_id)
 * - Peer: 10.0.0.16:ETH_HEALTH_PORT(nest_id)
 * - RX buffer: 256 KB (health packets are small and infrequent)
 * - TX buffer: 256 KB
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
 * - **OPT-T3:** 8 MB RX buffer (absorbs bursts during slow operations)
 * - **OPT-T4:** DSCP Expedited Forwarding (low-latency switch queue)
 *
 * **Thread Safety:**
 * - eth_transport_init(): Call once from main thread
 * - eth_health_transport_init(): Call once after eth_transport_init()
 * - eth_transport_update_peer(): Protected by spinlock (RX thread only)
 * - Eth_Write() / Eth_Write_Health(): Fully re-entrant (any thread)
 *
 * @author [Santosh]
 * @date 2026-03-26
 * @version 2.4.26
 */

/* ========================================================================= */
/* INCLUDES */
/* ========================================================================= */



#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <net/if.h>
#include <pthread.h>
#include "eth_transport.h"

/* ========================================================================= */
/* MODULE-PRIVATE STATE */
/* ========================================================================= */

/**
 * @defgroup PRIVATE_STATE Module-Private State
 * @{
 */

/**
 * @brief DATA socket file descriptor.
 *
 * -1 = not yet opened
 * Set by eth_transport_init(), used by Eth_Write() and eth_rx_recv_thread().
 */
static int s_data_sockfd = -1;

/**
 * @brief HEALTH socket file descriptor.
 *
 * -1 = not yet opened
 * Set by eth_health_transport_init(), used by Eth_Write_Health() and
 * eth_health_recv_thread().
 */
static int s_health_sockfd = -1;

/**
 * @brief Cached remote address for DATA socket.
 *
 * Updated by eth_transport_update_peer() on each received packet.
 * Read by Eth_Write() under spinlock.
 */
static struct sockaddr_in s_data_peer;

/**
 * @brief Cached remote address for HEALTH socket.
 *
 * Fixed after eth_health_transport_init() (no updates needed).
 * Read by Eth_Write_Health() (no spinlock needed).
 */
static struct sockaddr_in s_health_peer;

/**
 * @brief Spinlock protecting s_data_peer.
 *
 * OPT-T2: Spinlock is faster than mutex for 16-byte struct copy.
 * Written by RX thread (eth_transport_update_peer).
 * Read by TX thread (Eth_Write).
 */
static pthread_spinlock_t s_data_peer_lock;

/**
 * @brief Board nest identifier (cached at init).
 *
 * Saved by eth_transport_init() for use by eth_health_transport_init().
 */
static uint8_t s_nest_id = 0;

/**
 * @brief Network interface to bind to (cached at init).
 *
 * Saved by eth_transport_init() for use by eth_health_transport_init().
 */
static char s_bind_iface[IFNAMSIZ] = "";

/**
 * @brief DATA socket initialization guard flag.
 *
 * Prevents double-initialization of DATA socket.
 */
static bool s_data_init_done = false;

/**
 * @brief HEALTH socket initialization guard flag.
 *
 * Prevents double-initialization of HEALTH socket.
 */
static bool s_health_init_done = false;

/* ─── Private helpers ───────────────────────────────────────────────────── */

/* ========================================================================= */
/* PRIVATE HELPER FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Set socket option with error logging.
 *
 * @details
 * Wrapper around setsockopt() that logs warnings on failure (non-fatal).
 * Used to apply socket options during initialization.
 *
 * @param fd Socket file descriptor
 * @param level Protocol level (SOL_SOCKET, IPPROTO_IP, etc.)
 * @param opt Option name (SO_REUSEADDR, IP_TOS, etc.)
 * @param val Pointer to option value
 * @param len Size of option value
 * @param name Option name string (for logging)
 *
 * @pre fd is valid socket
 * @post Socket option set (or warning logged)
 *
 * @note Non-fatal. Logs warning and continues on failure.
 */
static void set_sock_opt(int fd, int level, int opt,
                         const void *val, socklen_t len, const char *name)
{
    if (setsockopt(fd, level, opt, val, len) < 0)
        fprintf(stderr, "[eth_transport] setsockopt(%s): %s\n",
                name, strerror(errno));
}

/**
 * @brief Create UDP socket, apply options, and bind.
 *
 * @details
 * Common socket creation logic for both DATA and HEALTH sockets.
 *
 * **Socket Options Applied:**
 * - SO_REUSEADDR: Allow rapid rebind after restart
 * - IP_TOS: DSCP Expedited Forwarding (0xB8) for low-latency switch queue
 * - SO_PRIORITY: OS TX scheduling priority (6)
 * - SO_RCVBUF: Receive buffer size (rcvbuf parameter)
 * - SO_SNDBUF: Send buffer size (sndbuf parameter)
 * - SO_BINDTODEVICE: Bind to specific NIC (if bind_iface provided)
 *
 * **Bind Address:**
 * - IP: local_ip parameter (e.g., "10.0.0.1")
 * - Port: local_port parameter (e.g., 7667)
 *
 * **Error Handling:**
 * - Socket creation failure: Returns -1
 * - Bind failure: Closes socket, returns -1
 * - setsockopt failure: Logs warning, continues (non-fatal)
 *
 * @param local_ip Local IP string (e.g., "10.0.0.1")
 * @param local_port Local UDP port
 * @param rcvbuf Desired SO_RCVBUF size (bytes)
 * @param sndbuf Desired SO_SNDBUF size (bytes)
 * @param bind_iface Interface name (e.g., "eth0") or NULL/empty
 * @param label Log label for diagnostic messages (e.g., "data", "health")
 * @return Open fd on success, -1 on error
 *
 * @pre local_ip is valid IPv4 address string
 * @pre local_port > 0
 * @pre rcvbuf > 0 && sndbuf > 0
 * @post Socket created, options applied, bound to local address
 *
 * @note Kernel doubles buffer sizes for metadata (logged for diagnostics).
 */
static int create_udp_socket(const char *local_ip, uint16_t local_port,
                              int rcvbuf, int sndbuf,
                              const char *bind_iface, const char *label)
{
    /* ─────────────────────────────────────────────────────────────────── */
    /* 1. Create UDP socket */
    /* ─────────────────────────────────────────────────────────────────── */

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        fprintf(stderr, "[eth_transport:%s] socket(): %s\n",
                label, strerror(errno));
        return -1;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* 2. Apply socket options */
    /* ─────────────────────────────────────────────────────────────────── */

    /* SO_REUSEADDR — allow rapid rebind after a restart */
    const int yes = 1;
    set_sock_opt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes), "SO_REUSEADDR");

    /* DSCP Expedited Forwarding — low-latency path on managed switches
     * OPT-T4: Requests EF queue (low latency, low jitter) */
    const int tos = 0xB8;
    set_sock_opt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos), "IP_TOS");

    /* Socket TX scheduling priority in the OS queue. */
    const int prio = 6;
    set_sock_opt(fd, SOL_SOCKET, SO_PRIORITY, &prio, sizeof(prio), "SO_PRIORITY");

    /* Kernel-side buffer sizes
     * OPT-T3: Large RX buffer (8 MB) absorbs bursts during slow operations */
    set_sock_opt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf), "SO_RCVBUF");
    set_sock_opt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf), "SO_SNDBUF");

    /* Log the negotiated (doubled by kernel) sizes for field diagnostics */
    {
        int actual = 0;
        socklen_t olen = sizeof(actual);
        if (getsockopt(fd, SOL_SOCKET, SO_RCVBUF, &actual, &olen) == 0)
            printf("[eth_transport:%s] SO_RCVBUF negotiated = %d bytes\n",
                   label, actual);
        if (getsockopt(fd, SOL_SOCKET, SO_SNDBUF, &actual, &olen) == 0)
            printf("[eth_transport:%s] SO_SNDBUF negotiated = %d bytes\n",
                   label, actual);
    }

    /* Bind to a specific NIC if requested. */
    if (bind_iface && bind_iface[0] != '\0')
        set_sock_opt(fd, SOL_SOCKET, SO_BINDTODEVICE,
                     bind_iface, (socklen_t)(strlen(bind_iface) + 1),
                     "SO_BINDTODEVICE");

    /* ─────────────────────────────────────────────────────────────────── */
    /* 3. Bind to local address */
    /* ─────────────────────────────────────────────────────────────────── */

    struct sockaddr_in local;
    memset(&local, 0, sizeof(local));
    local.sin_family      = AF_INET;
    local.sin_port        = htons(local_port);
    local.sin_addr.s_addr = inet_addr(local_ip);

    if (bind(fd, (struct sockaddr *)&local, sizeof(local)) < 0) {
        fprintf(stderr, "[eth_transport:%s] bind(%s:%u): %s\n",
                label, local_ip, local_port, strerror(errno));
        close(fd);
        return -1;
    }

    printf("[eth_transport:%s] bound to %s:%u\n", label, local_ip, local_port);
    return fd;
}

/**
 * @brief Core sendto() implementation with exponential backoff retry.
 *
 * @details
 * Sends len bytes from data to peer via fd with retry logic.
 *
 * **Retry Logic:**
 * - EINTR: Retry immediately (signal interruption)
 * - EAGAIN/EWOULDBLOCK/ENOBUFS: Exponential backoff retry
 * - Other errors: Fail immediately (permanent error)
 *
 * **Exponential Backoff:**
 * ```
 * Attempt 1: 500µs
 * Attempt 2: 1ms
 * Attempt 3: 2ms
 * Attempt 4: 4ms
 * Attempt 5: 8ms
 * Attempt 6: 16ms
 * Attempt 7: 20ms (capped)
 * Attempt 8: 20ms
 * Attempt 9: 20ms
 * Attempt 10: 20ms
 * ```
 *
 * **Total Timeout:** ~210ms (worst case)
 *
 * **OPT-T1:** MSG_CONFIRM is NOT used — it triggers an ARP update on every
 * send and adds ~10µs of kernel overhead per datagram.
 *
 * @param fd Socket file descriptor
 * @param data Pointer to data buffer (must not be NULL)
 * @param len Number of bytes to send
 * @param peer Pointer to peer address (must not be NULL)
 * @return Bytes sent on success, negative errno on failure
 *
 * @pre fd is valid socket
 * @pre data != NULL
 * @pre len > 0
 * @pre peer is valid sockaddr_in (family=AF_INET, port!=0, addr!=0)
 * @post len bytes sent to peer (or error returned)
 *
 * @retval >0 Bytes sent (should equal len)
 * @retval -EINVAL Invalid parameters
 * @retval -ENOTCONN Peer address not set
 * @retval -EAGAIN All retries exhausted
 * @retval -ENETUNREACH Network unreachable
 * @retval -EIO Partial send (should never happen for UDP)
 */
static int do_send(int fd, const uint8_t *data, uint16_t len,
                   const struct sockaddr_in *peer)
{
    /* ─────────────────────────────────────────────────────────────────── */
    /* Validate parameters */
    /* ─────────────────────────────────────────────────────────────────── */

    if (fd < 0 || !data || len == 0)
        return -EINVAL;

    if (peer->sin_family != AF_INET ||
        peer->sin_port == 0 ||
        peer->sin_addr.s_addr == 0) {
        fprintf(stderr, "[eth_transport] do_send: no valid peer address\n");
        return -ENOTCONN;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Retry loop with exponential backoff */
    /* ─────────────────────────────────────────────────────────────────── */

    socklen_t slen = sizeof(*peer);
    int last_err = 0;

    for (int attempt = 0; attempt < ETH_WRITE_MAX_RETRY; ++attempt) {
        int rc = (int)sendto(fd,
                             (const char *)data, (size_t)len,
                             MSG_NOSIGNAL, /* OPT-T1: no MSG_CONFIRM */
                             (const struct sockaddr *)peer, slen);

        /* Success: all bytes sent */
        if (rc == (int)len)
            return rc;

        /* Error: check errno */
        if (rc < 0) {
            int err = errno;
            last_err = err;

            /* EINTR: signal interruption — retry immediately */
            if (err == EINTR)
                continue;

            /* Transient errors: exponential backoff retry */
            if (err == EAGAIN || err == EWOULDBLOCK || err == ENOBUFS) {
                /* TX ring momentarily full — exponential back-off. */
                useconds_t backoff = (useconds_t)(ETH_WRITE_BACKOFF_US << attempt);
                if (backoff > ETH_WRITE_BACKOFF_CAP_US)
                    backoff = ETH_WRITE_BACKOFF_CAP_US;
                usleep(backoff);
                continue;
            }

            /* Permanent error: fail immediately */
            return -err;
        }

        /* Partial send: UDP should never do this */
        return -EIO;
    }

    /* All retries exhausted */
    return last_err ? -last_err : -EIO;
}

/* ========================================================================= */
/* ARP KEEPALIVE */
/* ========================================================================= */

/**
 * @brief Send 1-byte keepalive packet to refresh ARP cache.
 */
static void send_keepalive_packet(int sockfd,
    const struct sockaddr_in* peer,
    size_t payload_size)
{
    if (sockfd < 0 || !peer || payload_size == 0)
        return;

    /* Single byte payload (value doesn't matter) */
    const uint8_t keepalive_byte = 0xFF;

    socklen_t slen = sizeof(*peer);
    ssize_t sent = sendto(sockfd, &keepalive_byte, payload_size,
        MSG_NOSIGNAL | MSG_DONTWAIT,
        (const struct sockaddr*)peer, slen);

    if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        /* Log only unexpected errors (not transient buffer full) */
        fprintf(stderr, "[eth_transport] keepalive send failed: %s\n",
            strerror(errno));
    }
}

/**
 * @brief Public API: Send keepalive on DATA socket.
 */
void eth_transport_send_keepalive(void)
{
    if (!s_data_init_done)
        return;

    struct sockaddr_in peer;
    pthread_spin_lock(&s_data_peer_lock);
    peer = s_data_peer;
    pthread_spin_unlock(&s_data_peer_lock);

    send_keepalive_packet(s_data_sockfd, &peer, 1);
}

/**
 * @brief Public API: Send keepalive on HEALTH socket.
 */
void eth_health_transport_send_keepalive(void)
{
    if (!s_health_init_done)
        return;

    send_keepalive_packet(s_health_sockfd, &s_health_peer, 1);
}

/* ========================================================================= */
/* ERROR QUEUE DRAINING  */
/* ========================================================================= */

/**
 * @brief Drain socket error queue to prevent ICMP rate-limit throttling.
 */
static void sock_drain_errors(int sockfd)
{
    if (sockfd < 0)
        return;

    struct msghdr msg;
    struct iovec iov;
    uint8_t ctrl_buf[256]; /* Control message buffer */
    uint8_t data_buf[64]; /* Error data buffer (not used) */

    memset(&msg, 0, sizeof(msg));
    memset(&iov, 0, sizeof(iov));

    iov.iov_base = data_buf;
    iov.iov_len = sizeof(data_buf);

    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = ctrl_buf;
    msg.msg_controllen = sizeof(ctrl_buf);

    int drained = 0;
    while (recvmsg(sockfd, &msg, MSG_ERRQUEUE | MSG_DONTWAIT) > 0) {
        drained++;
        /* Reset control buffer for next iteration */
        msg.msg_controllen = sizeof(ctrl_buf);
    }

    if (drained > 0) {
        printf("[eth_transport] drained %d ICMP errors from socket %d\n",
            drained, sockfd);
    }
}

/**
 * @brief Public API: Drain DATA socket error queue.
 */
void eth_transport_drain_errors(void)
{
    sock_drain_errors(s_data_sockfd);
}

/**
 * @brief Public API: Drain HEALTH socket error queue.
 */
void eth_health_transport_drain_errors(void)
{
    sock_drain_errors(s_health_sockfd);
}

/* ========================================================================= */
/* DATA CHANNEL PUBLIC API */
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
 * 1. Check if already initialized (guard flag)
 * 2. Save nest_id and bind_iface for health socket init
 * 3. Initialize spinlock for peer updates
 * 4. Create UDP socket with options
 * 5. Bind to local address
 * 6. Pre-populate peer address (10.0.0.16)
 * 7. Send hello frame (board IP string)
 *
 * **Error Handling:**
 * - Already initialized: Returns existing fd
 * - Spinlock init failure: Returns -1
 * - Socket creation failure: Destroys spinlock, returns -1
 * - Bind failure: Destroys spinlock, returns -1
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
int eth_transport_init(uint8_t nest_id, const char *bind_iface)
{
    /* ─────────────────────────────────────────────────────────────────── */
    /* Guard against double-initialization */
    /* ─────────────────────────────────────────────────────────────────── */

    if (s_data_init_done) {
        fprintf(stderr, "[eth_transport:data] already initialized\n");
        return s_data_sockfd;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Save parameters for health socket init */
    /* ─────────────────────────────────────────────────────────────────── */

    s_nest_id = nest_id;
    if (bind_iface && bind_iface[0] != '\0')
        strncpy(s_bind_iface, bind_iface, sizeof(s_bind_iface) - 1);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Initialize spinlock for peer-address updates (OPT-T2) */
    /* ─────────────────────────────────────────────────────────────────── */

    if (pthread_spin_init(&s_data_peer_lock, PTHREAD_PROCESS_PRIVATE) != 0) {
        perror("[eth_transport:data] pthread_spin_init");
        return -1;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Compute port and IP */
    /* ─────────────────────────────────────────────────────────────────── */

    /* Data port: 7665 + (2 × nest_id) */
    uint16_t data_port = ETH_DATA_PORT(nest_id);

    /* Board IP: 10.0.0.<nest_id> */
    char local_ip[16];
    snprintf(local_ip, sizeof(local_ip), "10.0.0.%u", (unsigned)nest_id);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Create and bind socket */
    /* ─────────────────────────────────────────────────────────────────── */

    s_data_sockfd = create_udp_socket(local_ip, data_port,
                                      ETH_SO_RCVBUF_SIZE,
                                      ETH_SO_SNDBUF_SIZE,
                                      bind_iface, "data");
    if (s_data_sockfd < 0) {
        /* BUG-4 FIX: destroy the spinlock we already initialized, otherwise
         * it leaks a kernel synchronization object on this failure path. */
        pthread_spin_destroy(&s_data_peer_lock);
        return -1;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Pre-populate peer address: host is always 10.0.0.16, same port */
    /* ─────────────────────────────────────────────────────────────────── */

    memset(&s_data_peer, 0, sizeof(s_data_peer));
    s_data_peer.sin_family = AF_INET;
    s_data_peer.sin_port = htons(data_port);
    s_data_peer.sin_addr.s_addr = inet_addr("10.0.0.16");

    printf("[eth_transport:data] peer = 10.0.0.16:%u\n", data_port);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Send hello frame so host knows board IP */
    /* ─────────────────────────────────────────────────────────────────── */

    /* BUG-3 FIX: was sizeof(hello)=20, always sending trailing zero garbage.
     * Use strlen(local_ip) so only the meaningful IP string is transmitted. */
    socklen_t slen = sizeof(s_data_peer);
    (void)sendto(s_data_sockfd, local_ip, strlen(local_ip), 0,
                 (struct sockaddr *)&s_data_peer, slen);

    s_data_init_done = true;
    return s_data_sockfd;
}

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
void eth_transport_update_peer(const struct sockaddr_in *addr)
{
    /* BUG-5 FIX: If called before eth_transport_init() the spinlock is
     * uninitialized — locking it is undefined behavior. Guard and return. */
    if (!addr || !s_data_init_done)
        return;

    /* OPT-T2: Spinlock for a 16-byte struct copy — faster than a mutex */
    pthread_spin_lock(&s_data_peer_lock);
    s_data_peer = *addr;
    pthread_spin_unlock(&s_data_peer_lock);
}

/**
 * @brief Send data via DATA socket with exponential backoff retry.
 *
 * @details
 * Sends MsgLen bytes from st_ethMessage->u8_Ethdata via DATA socket.
 * Retries on transient errors (EAGAIN, EWOULDBLOCK, ENOBUFS) with
 * exponential backoff.
 *
 * **Retry Logic:** See do_send() documentation.
 *
 * **Thread Safety:**
 * - Fully re-entrant (may be called from any thread)
 * - Peer address snapshot taken under spinlock
 * - No shared state modified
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
 * @retval -EINVAL Invalid parameters
 * @retval -ENOTCONN Peer address not set
 * @retval -EAGAIN All retries exhausted
 *
 * @note OPT-T1: MSG_CONFIRM not used (saves ~10µs per send).
 */
int Eth_Write(EthHdlr_TransmitMessage_Struct *st_ethMessage, uint16_t MsgLen)
{
    /* Validate parameters */
    if (!st_ethMessage || MsgLen > ETH_DATALEN_MAX)
        return -EINVAL;

    /* Snapshot peer address under spinlock. */
    struct sockaddr_in peer;
    pthread_spin_lock(&s_data_peer_lock);
    peer = s_data_peer;
    pthread_spin_unlock(&s_data_peer_lock);

    /* Send with retry */
    return do_send(s_data_sockfd, st_ethMessage->u8_Ethdata, MsgLen, &peer);
}

/**
 * @brief Get DATA socket file descriptor.
 *
 * @return DATA socket fd, or -1 if not initialized
 */
int eth_transport_get_sockfd(void)
{
    return s_data_sockfd;
}

/**
 * @brief Get const pointer to cached DATA peer address.
 *
 * @return Const pointer to peer address
 */
const struct sockaddr_in *eth_transport_get_peer(void)
{
    return &s_data_peer;
}

/* ========================================================================= */
/* HEALTH CHANNEL PUBLIC API */
/* ========================================================================= */

/**
 * @brief Initialize HEALTH UDP socket.
 *
 * @details
 * Creates a separate UDP socket and binds to:
 * - Local: 10.0.0.<nest_id>:ETH_HEALTH_PORT(nest_id)
 * - Peer: 10.0.0.16:ETH_HEALTH_PORT(nest_id)
 *
 * **Socket Options Applied:** Same as DATA socket (see create_udp_socket).
 *
 * **Initialization Sequence:**
 * 1. Check if already initialized (guard flag)
 * 2. Verify eth_transport_init() called (reuses nest_id, bind_iface)
 * 3. Compute health port (data_port + 1)
 * 4. Create UDP socket with options
 * 5. Bind to local address
 * 6. Pre-populate peer address (10.0.0.16)
 *
 * **Error Handling:**
 * - Already initialized: Returns existing fd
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
 */
int eth_health_transport_init(void)
{
    /* ─────────────────────────────────────────────────────────────────── */
    /* Guard against double-initialization */
    /* ─────────────────────────────────────────────────────────────────── */

    if (s_health_init_done) {
        fprintf(stderr, "[eth_transport:health] already initialized\n");
        return s_health_sockfd;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Verify DATA socket initialized (reuses nest_id, bind_iface) */
    /* ─────────────────────────────────────────────────────────────────── */

    if (!s_data_init_done) {
        fprintf(stderr,
                "[eth_transport:health] FATAL: call eth_transport_init() first\n");
        return -1;
    }

    /* ─────────────────────────────────────────────────────────────────── */
    /* Compute port and IP */
    /* ─────────────────────────────────────────────────────────────────── */

    /* Health port = data_port + 1 */
    uint16_t health_port = ETH_HEALTH_PORT(s_nest_id);

    char local_ip[16];
    snprintf(local_ip, sizeof(local_ip), "10.0.0.%u", (unsigned)s_nest_id);

    /* ─────────────────────────────────────────────────────────────────── */
    /* Create and bind socket */
    /* ─────────────────────────────────────────────────────────────────── */

    s_health_sockfd = create_udp_socket(local_ip, health_port,
                                        ETH_HEALTH_SO_RCVBUF_SIZE,
                                        ETH_HEALTH_SO_SNDBUF_SIZE,
                                        s_bind_iface[0] ? s_bind_iface : NULL,
                                        "health");
    if (s_health_sockfd < 0)
        return -1;

    /* ─────────────────────────────────────────────────────────────────── */
    /* Pre-populate peer address: 10.0.0.16 : health_port */
    /* ─────────────────────────────────────────────────────────────────── */

    memset(&s_health_peer, 0, sizeof(s_health_peer));
    s_health_peer.sin_family = AF_INET;
    s_health_peer.sin_port = htons(health_port);
    s_health_peer.sin_addr.s_addr = inet_addr("10.0.0.16");

    printf("[eth_transport:health] peer = 10.0.0.16:%u\n", health_port);

    s_health_init_done = true;
    return s_health_sockfd;
}

/**
 * @brief Send data via HEALTH socket with exponential backoff retry.
 *
 * @details
 * Identical to Eth_Write() but uses HEALTH socket fd and peer address.
 * See Eth_Write() and do_send() documentation for retry logic.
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
 * @note Used by health_monitor() for periodic telemetry.
 */
int Eth_Write_Health(EthHdlr_TransmitMessage_Struct *st_ethMessage,
                     uint16_t MsgLen)
{
    /* Validate parameters */
    if (!st_ethMessage || MsgLen > ETH_DATALEN_MAX)
        return -EINVAL;

    /* Health peer address is fixed after init — no spinlock needed. */
    return do_send(s_health_sockfd, st_ethMessage->u8_Ethdata,
                   MsgLen, &s_health_peer);
}

/**
 * @brief Get HEALTH socket file descriptor.
 *
 * @return HEALTH socket fd, or -1 if not initialized
 */
int eth_health_transport_get_sockfd(void)
{
    return s_health_sockfd;
}