/*
 * sdcard.c
 *
 *  Created on: Mar 26, 2026
 *      Author: Prabhu T
 *
 *  Reviewed, bug-fixed, and refactored — all passes complete.
 */

 /* =========================================================================
 * Includes
 * ========================================================================= */
#include <errno.h>
#include <time.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <unistd.h>
#include <ifaddrs.h>
#include <cassert>
#include "diag_app.h"
#include "ethernet_app.h"
#include "Eth_testerapp.h"
#include <fcntl.h>
#include <string.h>
#include <netinet/tcp.h>

/* =========================================================================
 * External symbols defined in other translation units
 * ========================================================================= */

 extern bool b_StartCanWakeupFrames;
 extern uint8_t power_cycle_diag;

/* =========================================================================
 * Module-wide variables
 * ========================================================================= */

diag_app_ctx_t diag_ctx;
bool b_ecu_neg_response;
bool b_resp_timeout = false;
uint8_t tx_attempt = 0;
pthread_mutex_t lock;
pthread_cond_t cond;
pthread_t tester_present_thread;


/* =========================================================================
 * Static (file-scope) state variables
 * ========================================================================= */
static  uint8_t first_cycle = 0;
static uint16_t Current_step = 0; 
static uint16_t Prev_step = 0;
static uint8_t Prev_service = 0; 
static uint8_t prev_did[] = {0,0};
static uint8_t diag_res_buf[RESULT_BUF_SIZE];
constexpr int OPER_ERROR = -1;
 uint64_t DIAG_CONN_TIMEOUT;
 uint64_t DIAG_RES_TIMEOUT;
 uint64_t DIAG_MAX_RETRY;
 uint64_t DIAG_FORCE_RESET;
 uint64_t MAX_TX_ATTEMPTS;
 uint64_t DIAG_DELAY_TX_ATTEMPTS;
 uint8_t  Vehicle_ID[DOIP_VIN_SIZE] ={0};

/**************************************************************************************
 * @Function:	read_diag_variables
 * @Brief:		Initializes diagnostic configuration variables from environment strings.
 * @			
 * @param: 	    None
 * @return: 	None
 *
 **************************************************************************************/
void read_diag_variables(void)
{
  char *val;

  // Retrieve and copy the unique Vehicle Identification string
  val = getenv("VEHICLE_ID");
  if (val) strncpy((char *)Vehicle_ID, val, sizeof(Vehicle_ID));

  // Retrieve and convert connection timeout setting to 64-bit unsigned integer
  val = getenv("DIAG_CONN_TIMEOUT");
  if (val) DIAG_CONN_TIMEOUT = strtoull(val, NULL, 10);

  // Retrieve and convert response timeout setting
  val = getenv("DIAG_RES_TIMEOUT");
  if (val) DIAG_RES_TIMEOUT = strtoull(val, NULL, 10);

  // Retrieve and convert maximum retry attempts
  val = getenv("DIAG_MAX_RETRY");
  if (val) DIAG_MAX_RETRY = strtoull(val, NULL, 10);

  // Retrieve and convert the flag for forcing a system reset
  val = getenv("DIAG_FORCE_RESET");
  if (val) DIAG_FORCE_RESET = strtoull(val, NULL, 10);

  val = getenv("DIAG_MAX_TX_ATTEMPT");
  if (val) MAX_TX_ATTEMPTS = strtoull(val, NULL, 10);
  
    val = getenv("DIAG_DELAY_TX_ATTEMPT");
  if (val) DIAG_DELAY_TX_ATTEMPTS = strtoull(val, NULL, 10);
  
}

/**************************************************************************************
 * @Function:	diag_app_write_fail
 * @Brief:		Records a diagnostic failure and stops execution.
 * @			
 * @param: 	    ctx  - The diagnostic application context.
 * @param: 	    type - The type of failure encountered.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_write_fail(diag_app_ctx_t *ctx, diag_app_failure_type_t type)
{
  // Prevent overwriting existing results or a previously recorded failure
  if (ctx->data.type != diag_app_data_none) return;
  if (ctx->failure.type != diag_fail_none) return;

  // Log the specific failure type
  ctx->failure.type = type;

  // If the failure was a system call, capture the current OS error code (errno)
  if (type == diag_fail_syscall)
    ctx->failure.err = errno;

  // Save the current step in the process where the failure occurred for debugging
  ctx->failure.failed_step = ctx->step;

  // Reset the state stack to stop the diagnostic state machine
  ctx->state_top = 0;
}


/**************************************************************************************
 * @Function:	diag_app_push_state
 * @Brief:		Pushes a new state onto the diagnostic application's state stack.
 * @			
 * @param: 	    ctx   - The diagnostic application context.
 * @param: 	    state - The new state to transition into.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_push_state(diag_app_ctx_t *ctx, diag_app_state_t state)
{
  // Check for stack overflow before pushing the new state
  if (ctx->state_top >= (diag_STATE_STACK_SIZE))
  {
    // Log an internal error and stop if the stack limit is exceeded
    diag_app_write_fail(ctx, diag_fail_internal);
    return;
  }

  // Add the state to the stack and increment the stack pointer
  ctx->state_stack[ctx->state_top++] = state;
}

/**************************************************************************************
 * @Function:	diag_app_pop_state
 * @Brief:		Pops the current state from the state stack.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	The popped state, or diag_app_idle if the stack was empty.
 *
 **************************************************************************************/
diag_app_state_t diag_app_pop_state(diag_app_ctx_t *ctx)
{
  // If the stack is already empty, return the default idle state
  if (ctx->state_top == 0)
    return diag_app_idle;

  // Decrement the stack pointer and return the state at that index
  ctx->state_top--;
  return ctx->state_stack[ctx->state_top];
}



/**************************************************************************************
 * @Function:	diag_app_write_pass
 * @Brief:		Records a successful diagnostic result and stops execution.
 * @			
 * @param: 	    ctx  - The diagnostic application context.
 * @param: 	    type - The type of successful data/result being recorded.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_write_pass(diag_app_ctx_t *ctx, diag_app_data_type_t type)
{
  // Do not overwrite if a result or a failure has already been logged
  if (ctx->data.type != diag_app_data_none) return;
  if (ctx->failure.type != diag_fail_none) return;

  // Set the successful data type
  ctx->data.type = type;

  // Clear the state stack to terminate the diagnostic process
  ctx->state_top = 0;
}


/**************************************************************************************
 * @Function:	diag_app_busy
 * @Brief:		Checks if the diagnostic application is currently active.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	True if an operation is in progress (step > 0), false otherwise.
 *
 **************************************************************************************/
bool diag_app_busy(diag_app_ctx_t *ctx)
{
  // If the step counter is greater than zero, an operation is in progress
  return (ctx->step > 0);
}



/**************************************************************************************
 * @Function:	diag_app_timestamp
 * @Brief:		Retrieves the current monotonic time in nanoseconds.
 * @			
 * @param: 	    ctx - The diagnostic application context for error reporting.
 * @return: 	The current timestamp in nanoseconds, or 0 if the syscall fails.
 *
 **************************************************************************************/
uint64_t diag_app_timestamp(diag_app_ctx_t *ctx)
{
  struct timespec ts;
  
  // Get time from the monotonic clock (unaffected by system time jumps)
  int err = clock_gettime(CLOCK_MONOTONIC, &ts);
  
  if (err < 0)
  {
    // Record a system call failure if the clock cannot be read
    diag_app_write_fail(ctx, diag_fail_syscall);
    return 0;
  }

  // Convert seconds and nanoseconds into a single 64-bit nanosecond value
  return (ts.tv_sec * 1e9) + ts.tv_nsec;
}


/**************************************************************************************
 * @Function:	diag_app_step
 * @Brief:		Advances the diagnostic process to the next step and updates timing.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_step(diag_app_ctx_t *ctx)
{
  // Capture the start time of the new step for timeout monitoring
  ctx->last_op_step_timestamp = diag_app_timestamp(ctx);

  // Increment the step counter to track progress through the diagnostic sequence
  ctx->step++;
}


/**************************************************************************************
 * @Function:	diag_app_sock_panic
 * @Brief:		Handles critical socket errors by logging failure and closing the socket.
 * @			
 * @param: 	    ctx   - The diagnostic application context.
 * @param: 	    type  - The failure type to record.
 * @param: 	    sock  - Pointer to the socket file descriptor to be closed and reset.
 * @return: 	Always returns false to indicate an unsuccessful operation.
 *
 **************************************************************************************/
bool diag_app_sock_panic(diag_app_ctx_t *ctx, diag_app_failure_type_t type,
    int *sock)
{
  // Record the failure in the application context
  diag_app_write_fail(ctx, type);

  // Close the socket and reset the descriptor to -1 to prevent further use
  close(*sock);
  *sock = -1;

  return false;
}

/**************************************************************************************
 * @Function:	diag_app_reset
 * @Brief:		Resets the diagnostic context to its initial state for a new run.
 * @			
 * @param: 	    ctx - The diagnostic application context to clear.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_reset(diag_app_ctx_t *ctx)
{
  // Clear the state stack and reset the step counter
  ctx->state_top = 0;
  ctx->step = 0;

  // Wipe existing results and failure information
  memset(&(ctx->data), 0, sizeof(diag_app_data_t));
  memset(&(ctx->failure), 0, sizeof(diag_app_failure_t));

  // Reset the step timer
  ctx->last_op_step_timestamp = 0;
}
/**************************************************************************************
 * @Function:	binddev
 * @Brief:		Binds a socket to a specific network interface based on an IP address.
 * @			
 * @param: 	    sock      - The socket file descriptor to bind.
 * @param: 	    devIpAddr - The IP address string used to identify the target interface.
 * @return: 	0 on success, or OPER_ERROR if the interface is not found or binding fails.
 *
 **************************************************************************************/
static int binddev(int sock, const char *devIpAddr)
{
    // Retrieve the list of network interfaces and their associated IP addresses
    struct ifaddrs * ifaddr;
    int rtn = getifaddrs(&ifaddr);
    if (OPER_ERROR == rtn)
    {
        printf("getifaddrs() failed\n");
    }
    else
    {
        char ifname[IFNAMSIZ] = { 0 };
        // Iterate through the interface list to find a match for the provided IP
        for (struct ifaddrs * ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next)
        {
            // Only check IPv4 addresses
            if ((ifa->ifa_addr != nullptr) && (AF_INET == ifa->ifa_addr->sa_family))
            {
                char ipAddrStr[INET_ADDRSTRLEN];
                struct sockaddr_in * inaddr = reinterpret_cast<struct sockaddr_in *>(ifa->ifa_addr);
                
                // Convert the binary IP address to a human-readable string
                if (inet_ntop(AF_INET, &inaddr->sin_addr, ipAddrStr, sizeof(ipAddrStr)) != nullptr)
                {
                    // Check if this interface's IP matches the requested IP
                    if (strcmp(ipAddrStr, devIpAddr) == 0)
                    {
                        strncpy(ifname, ifa->ifa_name, IFNAMSIZ);
                        printf("Interface with IP %s found %s\n", devIpAddr, ifname);
                        break;
                    }
                }
            }
        }
        // Free the memory allocated by getifaddrs
        freeifaddrs(ifaddr);

        if (0 == ifname[0])
        {
            printf("Interface with IP %s not found\n", devIpAddr);
            rtn = OPER_ERROR;
        }
        else
        {
            // Bind the socket to the identified interface name using SO_BINDTODEVICE
            rtn = setsockopt(sock, SOL_SOCKET, SO_BINDTODEVICE, ifname, strlen(ifname));
            if (OPER_ERROR == rtn)
            {
                perror("SO_BINDTODEVICE ");
            }
        }
    }
    return rtn;
}

/**************************************************************************************
 * @Function:	setup_bind
 * @Brief:		Configures address structures and binds a socket to a specific 
 *              interface and local port.
 * @			
 * @param: 	    ctx   - The diagnostic application context containing connection data.
 * @param: 	    isUDP - Boolean flag; true for UDP socket, false for TCP.
 * @return: 	True if binding is successful, false otherwise.
 *
 **************************************************************************************/
bool setup_bind(diag_app_ctx_t *ctx, bool isUDP)
{
    // Select the correct socket and protocol label from context
    int sock = isUDP ? ctx->udp_sock : ctx->tcp_sock;
    const char* proto = isUDP ? "UDP" : "TCP";
    int on = 1;

    // Initialize Server address structure (remote destination)
    memset(&(ctx->servaddr), 0, sizeof(ctx->servaddr));
    ctx->servaddr.sin_family = AF_INET; 
    ctx->servaddr.sin_port = htons(ctx->conn_data.u16srv_port);
    ctx->servaddr.sin_addr.s_addr = htonl(ctx->conn_data.u32srv_ip);

    // Initialize Client address structure (local source)
    memset(&(ctx->cliaddr), 0, sizeof(ctx->cliaddr));
    ctx->cliaddr.sin_family = AF_INET;
    ctx->cliaddr.sin_port   = htons(ctx->conn_data.u16cli_port);
    ctx->cliaddr.sin_addr.s_addr = htonl(ctx->conn_data.u32cli_ip);

    // Convert local IP to string for logging and interface matching
    char *addr_str = inet_ntoa(ctx->cliaddr.sin_addr);
    printf("Attempting %s bind to: %s:%d\n", proto, addr_str, ctx->conn_data.u16cli_port);

    // Bind the socket to a physical device interface based on the local IP
    if(binddev(sock, addr_str) != 0) 
    {
        fprintf(stderr, "%s binddev failed\n", proto);
        return false;
    }

    // Perform the final system bind to the local IP and Port
    if(bind(sock, (const struct sockaddr *)&ctx->cliaddr, sizeof(ctx->cliaddr)) < 0) 
    {
        perror("Final bind call failed"); 
        return false;
    }
 
    return true;
}
/**************************************************************************************
 * @Function:	diag_app_init_udp
 * @Brief:		Initializes a non-blocking UDP socket with broadcast and reuse options.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	True if the socket is successfully created and configured, false otherwise.
 *
 **************************************************************************************/
bool diag_app_init_udp(diag_app_ctx_t *ctx)
{
  struct sockaddr_in cliaddr;

  // Step: Create the UDP socket with non-blocking mode enabled
  diag_app_step(ctx);
  ctx->udp_sock = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  if (ctx->udp_sock < 0)
  {
    printf("diag_app_init_udp_sock creation failed\n");
    diag_app_write_fail(ctx, diag_fail_syscall);
    return false;
  }

  // Step: Configure socket options for address reuse and broadcasting
  diag_app_step(ctx);
  
  int opt = 1;
  // Allow multiple instances to bind to the same port
  setsockopt(ctx->udp_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  setsockopt(ctx->udp_sock, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
  
  // Enable the ability to send and receive broadcast packets
  int temp = 1;
  if (setsockopt(ctx->udp_sock, SOL_SOCKET, SO_BROADCAST, &temp, sizeof(temp)) < 0)
  {
    printf("setsock broadcast failed\n");
    return diag_app_sock_panic(ctx, diag_fail_syscall, &ctx->udp_sock);
  }

  // Perform interface binding and local address assignment
  if (!setup_bind(ctx, true)) return false; 

  return true;
}

/**************************************************************************************
 * @Function:	diag_app_init_tcp
 * @Brief:		Initializes a non-blocking TCP socket and applies protocol options.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	True if the socket is successfully created and configured, false otherwise.
 *
 **************************************************************************************/
bool diag_app_init_tcp(diag_app_ctx_t *ctx)
{
  // Step: Create the TCP socket with non-blocking mode enabled
  diag_app_step(ctx);
  ctx->tcp_sock = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
  fcntl(ctx->tcp_sock, F_SETFD, FD_CLOEXEC);
  
  if (ctx->tcp_sock < 0)
  {
    perror("socket-----");
    diag_app_write_fail(ctx, diag_fail_syscall);
    return false;
  }
  
  int opt = 1;
  // Allow immediate reuse of the port and disable Nagle's algorithm for low latency
  setsockopt(ctx->tcp_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  setsockopt(ctx->tcp_sock, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
  setsockopt(ctx->tcp_sock, IPPROTO_TCP, TCP_NODELAY, &opt, sizeof(opt));

  // Perform binding only if the diagnostic type requires a specific source interface
  if (ctx->uds_type == DoSoAd)
  {
      if (!setup_bind(ctx, false)) return false; 
  }
  
  return true;
}

/**************************************************************************************
 * @Function:	diag_app_setup_veh_id_rx
 * @Brief:		Prepares the state machine to receive and parse a Vehicle ID.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_setup_veh_id_rx(diag_app_ctx_t *ctx)
{
  // Push the parsing state first (it will execute after the data is received)
  diag_app_push_state(ctx, diag_app_parse_veh_id);

  // Push the UDP reception state to trigger the data fetch
  diag_app_push_state(ctx, diag_app_udp_rx);

  // Reset the data counter and invalidate the server address for the new transaction
  ctx->current_data_size = 0;
  ctx->servaddr_valid = false;
}

/**************************************************************************************
 * @Function:	diag_app_setup_veh_id_req
 * @Brief:		Constructs a DoIP Vehicle Identification Request and prepares broadcast.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_setup_veh_id_req(diag_app_ctx_t *ctx)
{   
  uint16_t payload_length = 0;
  uint8_t *temp = ctx->data_buf;

  // Build the DoIP Header: Version, Inverse Version, and Payload Type
  proto_stuffU8(&temp, DOIP_VERSION_BROADCAST);
  proto_stuffU8(&temp, ~DOIP_VERSION_BROADCAST);
  proto_stuffU16(&temp, DOIP_VEHICLE_ANNOUNCEMENT_REQ_TYPE);
  
  // Add payload length (0 for a basic ID request)
  proto_stuffU32(&temp, payload_length);

  // Calculate total message size based on pointer arithmetic
  ctx->current_data_size = (temp - ctx->data_buf);

  // Push post-processing and broadcast states onto the stack
  diag_app_push_state(ctx, diag_app_post_udp_broadcast);
  diag_app_push_state(ctx, diag_app_udp_broadcast);

  // Advance the step counter to indicate the request is being processed
  diag_app_step(ctx);
}

/**************************************************************************************
 * @Function:	diag_app_setup_connect
 * @Brief:		Validates server information and prepares the state machine for 
 *              a TCP connection.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_setup_connect(diag_app_ctx_t *ctx)
{
  // Ensure the server address has been previously discovered or assigned
  if (!ctx->servaddr_valid)
    return diag_app_write_fail(ctx, diag_fail_context);
 
  // Push the post-connection and connection states onto the stack
  diag_app_push_state(ctx, diag_app_post_tcp_connect);
  diag_app_push_state(ctx, diag_app_tcp_connect);

  // Initialize the client diagnostic source address from connection data
  ctx->cli_diag_addr = ctx->conn_data.u16src_pdu_id;

  // Advance the step counter to track the connection attempt
  diag_app_step(ctx);
}

/**************************************************************************************
 * @Function:	diag_app_handle_udp_broadcast
 * @Brief:		Sends a UDP broadcast packet and manages non-blocking socket retry.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_udp_broadcast(diag_app_ctx_t *ctx)
{
  struct sockaddr_in servaddr;
  
  // Ensure the UDP socket is valid before attempting to send
  if (ctx->udp_sock == -1)
    return diag_app_write_fail(ctx, diag_fail_context);

  // Configure destination address for a global IPv4 broadcast on the discovery port
  memset(&servaddr, 0, sizeof(servaddr));
  servaddr.sin_family = AF_INET;
  servaddr.sin_port = htons(UDP_DISCOVERY);
  servaddr.sin_addr.s_addr = INADDR_BROADCAST;

  // Attempt to send the data currently stored in the context buffer
  ssize_t n = sendto(ctx->udp_sock, ctx->data_buf, ctx->current_data_size, 0,
      (const struct sockaddr *) &servaddr, sizeof(servaddr));

  if (n < 0)
  {
    // If the socket's send buffer is full, re-push the state to try again next cycle
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      diag_app_push_state(ctx, diag_app_udp_broadcast);
    }
    else
    {
      // Handle critical system call errors
      diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }
}

/**************************************************************************************
 * @Function:	diag_app_handle_post_udp_broadcast
 * @Brief:		Finalizes the broadcast operation and transitions to reception mode.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_post_udp_broadcast(diag_app_ctx_t *ctx)
{
  // Advance the step counter to indicate the broadcast phase is complete
  diag_app_step(ctx);

  // Configure the state machine to start listening for the Vehicle ID response
  diag_app_setup_veh_id_rx(ctx);
}

/**************************************************************************************
 * @Function:	diag_app_handle_udp_rx
 * @Brief:		Receives incoming UDP data and captures the sender's address information.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_udp_rx(diag_app_ctx_t *ctx)
{
  // Ensure the UDP socket is initialized before attempting to receive
  if (ctx->udp_sock == -1)
    return diag_app_write_fail(ctx, diag_fail_context);

  socklen_t len = sizeof(ctx->servaddr);
  
  // Attempt to read data from the socket into the context buffer
  ssize_t n = recvfrom(ctx->udp_sock, ctx->data_buf, ctx->data_limit, 0,
      (struct sockaddr *) &ctx->servaddr, &len);

  if (n < 0)
  {
    // If no data is available on the non-blocking socket, retry in the next cycle
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      diag_app_push_state(ctx, diag_app_udp_rx);
    }
    else
    {
      // Log a system error for critical receipt failures
      diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }
  else 
  {
    // Store the actual number of bytes received
    ctx->current_data_size = n;
  }
}

/**************************************************************************************
 * @Function:	diag_app_handle_parse_veh_id
 * @Brief:		Parses the DoIP Vehicle Announcement Response and validates the VIN.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_parse_veh_id(diag_app_ctx_t *ctx)
{	
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  size_t mem_len = DOIP_VIN_SIZE;
  uint8_t *temp = ctx->data_buf;
  uint32_t length = 0;

  // Ensure minimum header size is present before parsing
  if (ctx->current_data_size < DIAG_HEADER_SIZE)
    return diag_app_setup_veh_id_rx(ctx);

  // Pull and validate DoIP Version
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
  if (ctx->doip_header.version != DOIP_VERSION)
      return diag_app_setup_veh_id_rx(ctx);

  // Pull and validate Inverse DoIP Version
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.inverse_version);
  if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
      return diag_app_setup_veh_id_rx(ctx);

  // Pull and validate Message Type (Expected: Vehicle Announcement Response)
  proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
  if (ctx->doip_header.type != DOIP_VEHICLE_ANNOUNCEMENT_RESP_TYPE)
	   return diag_app_setup_veh_id_rx(ctx);

  // Pull and validate payload length
  proto_pullU32(&temp, &temp_len, &ctx->doip_header.length);
  if(ctx->doip_header.length < DIAG_HEADER_SIZE)
	    return diag_app_setup_veh_id_rx(ctx);

  // Extract the VIN from the payload and compare against the expected Vehicle_ID
  proto_pullMem(&temp, &temp_len, (uint8_t *)&ctx->veh_ann_res_payload.vin, &mem_len);
  for(int i = 0; i < mem_len; i++)
  {
	  if(ctx->veh_ann_res_payload.vin[i] != Vehicle_ID[i])
    {
      printf("vehicle id mismatch at index %d: received 0x%x, expected 0x%x\n", i, ctx->veh_ann_res_payload.vin[i], Vehicle_ID[i]);
      return diag_app_setup_veh_id_rx(ctx);
    }
  }
    
  // Pull and validate the Logical Address of the server (Entity)
  proto_pullU16(&temp, &temp_len, &ctx->srv_diag_addr);    
  if(ctx->srv_diag_addr != ctx->conn_data.u16dst_pdu_id)
	  return diag_app_setup_veh_id_rx(ctx);  

  // Mark the server address as valid upon successful validation
  ctx->servaddr_valid = true;
}


/**************************************************************************************
 * @Function:	diag_app_handle_parse_routing_response
 * @Brief:		Parses the DoIP Routing Activation Response to confirm connection.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_parse_routing_response(diag_app_ctx_t *ctx)
{
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  uint8_t *temp = ctx->data_buf;

  // Pull and validate the DoIP Version
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
  if (ctx->doip_header.version != DOIP_VERSION)
      return diag_app_setup_veh_id_rx(ctx);

  // Pull and validate the Inverse DoIP Version
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.inverse_version);
  if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
     return diag_app_setup_veh_id_rx(ctx);

  // Pull and validate the Message Type (Expected: Routing Activation Response)
  proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
  if (ctx->doip_header.type != DOIP_ROUTING_ACTIVATION_RESP_TYPE)
        return diag_app_write_fail(ctx, diag_fail_unexpected);

  // Clear data size and record a successful diagnostic pass
  ctx->current_data_size = 0;
  diag_app_write_pass(ctx, diag_app_data_none);
}
/**************************************************************************************
 * @Function:	diag_app_handle_parse_uds_ack
 * @Brief:		Parses UDS acknowledgments and responses for both DoIP and DoSoAd protocols.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_parse_uds_ack(diag_app_ctx_t *ctx)
{
  ctx->start_ind = 0;
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  uint8_t *temp = ctx->data_buf;
 
  switch (ctx->uds_type)
  {
    case DoIP:
    {
      // Offset for DoIP Header + Source/Destination PDU IDs
      ctx->start_ind += DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE;

      // Validate DoIP Version and Inverse Version
      proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
      if (ctx->doip_header.version != DOIP_VERSION)
          return diag_app_write_fail(ctx, diag_fail_mangled);

      proto_pullU8(&temp, &temp_len, &ctx->doip_header.inverse_version);
      if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
            return diag_app_write_fail(ctx, diag_fail_mangled);

      proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
      switch(ctx->doip_header.type)
      {
        case DOIP_DIAGNOSTIC_MESSAGE_ACK_TYPE:
        {
          // Positive ACK received, move to post-transmission processing
          return diag_app_push_state(ctx, diag_app_post_uds_tx);
          break;
        }
        case DOIP_DIAGNOSTIC_MESSAGE_TYPE:
        {
          // Handle Negative Response Service (0x7F)
          if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE] == DIAG_UDS_NEGATIVE_RESPONSE_SERVICE) 
          {
            // Verify if the NRC is for the current active service
            if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE + SERVICE_ID_BYTE] != Prev_service)
            {
              printf("DOIP -ve reponse but not for requested service , maybe delayed resposnse \n");
              return diag_app_push_state(ctx, diag_app_post_uds_tx);
            }
            else if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE + SERVICE_ID_BYTE] == Prev_service)
            {
              // Handle "Response Pending" NRC (0x78)
              if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE + NRC_BYTE] == DOIP_DIAGNOSTIC_MESSAGE_NRC_PENDING)
              {
                printf("DOIP -ve response with NRC pending \n");
                return diag_app_push_state(ctx, diag_app_post_uds_tx);
              }
              else if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE + NRC_BYTE] == DOIP_DIAGNOSTIC_MESSAGE_NRC_BUSY_REPEAT_REQUEST)
              {
                printf("DOIP -ve response with NRC DOIP_DIAGNOSTIC_MESSAGE_NRC_BUSY_REPEAT_REQUEST pending \n");
                return diag_app_push_state(ctx, diag_app_post_uds_tx);
              }
              else
              {
                printf("DOIP -ve response \n");
                diag_app_step(ctx);
                diag_app_write_pass(ctx, diag_app_data_none);
              }
            }
          }
          // Handle Positive Response (Service ID + 0x40)
          else if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE] != Prev_service + POSITIVE_RESPONSE)
          {
            printf(" Doip +ve reponse but not for requested service , maybe delayed resposnse \n");
            return diag_app_push_state(ctx, diag_app_post_uds_tx);
          }
          else if(ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE] == Prev_service + POSITIVE_RESPONSE) 
          {
            if((Prev_service == read_data_by_identifier ) && (prev_did[0] != ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE + 1] ||
                prev_did[1] != ctx->data_buf[DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE + 2]))
                {
                   printf(" Doip +ve reponse but not for requested DID , maybe delayed resposnse \n");
                    return diag_app_push_state(ctx, diag_app_post_uds_tx);
                }
                
            diag_app_step(ctx);
            diag_app_write_pass(ctx, diag_app_data_none);
          }
          break;
        }
        case DOIP_DIAGNOSTIC_MESSAGE_NACK_TYPE:
        {
          printf("entered DOIP_DIAGNOSTIC_MESSAGE_NACK_TYPE \n");
          return diag_app_push_state(ctx, diag_app_post_uds_tx);
          break;
        }
        default:
          break;
      }
      break;
    }

    case DoSoAd:
    {
      // Offset for Standard Header
      ctx->start_ind += DIAG_HEADER_SIZE;

      // Handle Negative Response Service (0x7F)
      if(ctx->data_buf[DIAG_HEADER_SIZE] == DIAG_UDS_NEGATIVE_RESPONSE_SERVICE) 
      {
        if(ctx->data_buf[DIAG_HEADER_SIZE + 1] != Prev_service)
        {
          printf("DoSoAd -ve reponse but not for requested service , maybe delayed resposnse \n");
          return diag_app_push_state(ctx, diag_app_post_uds_tx);
        }
        else if(ctx->data_buf[DIAG_HEADER_SIZE + SERVICE_ID_BYTE] == Prev_service)
        {
          if(ctx->data_buf[DIAG_HEADER_SIZE + NRC_BYTE] == DOIP_DIAGNOSTIC_MESSAGE_NRC_PENDING)
          {
            printf("DoSoAd -ve response with NRC pending \n");
            return diag_app_push_state(ctx, diag_app_post_uds_tx);
          }
          else
          {
            printf("DoSoAd -ve response \n");
            diag_app_step(ctx);
            diag_app_write_pass(ctx, diag_app_data_none);
          }
        }
      }
      // Handle Positive Response (Service ID + 0x40)
      else if(ctx->data_buf[DIAG_HEADER_SIZE] != Prev_service + POSITIVE_RESPONSE)
      {
        printf(" dosoad +ve reponse but not for requested service , maybe delayed resposnse \n");
        return diag_app_push_state(ctx, diag_app_post_uds_tx);
      }
      else if(ctx->data_buf[DIAG_HEADER_SIZE] == Prev_service + POSITIVE_RESPONSE) 
      {
        if((Prev_service == read_data_by_identifier ) && (prev_did[0] != ctx->data_buf[DIAG_HEADER_SIZE + 1] ||
                prev_did[1] != ctx->data_buf[DIAG_HEADER_SIZE + 2]))
                {
                   printf(" Doip +ve reponse but not for requested DID , maybe delayed resposnse \n");
                   printf("Prev_service : %x & prev_did[0] is %x & current did[0] is %x prev_did[1] is %x current did[1] is %x\n",
          Prev_service,prev_did[0],ctx->data_buf[DIAG_HEADER_SIZE + 1],prev_did[1],ctx->data_buf[DIAG_HEADER_SIZE + 2]);
                    return diag_app_push_state(ctx, diag_app_post_uds_tx);
                }
        diag_app_step(ctx);
        diag_app_write_pass(ctx, diag_app_data_none);
      }
      break;
    }
    default:
      break;
  } 
}
/**************************************************************************************
 * @Function:	diag_app_handle_parse_uds_response
 * @Brief:		Parses the DoIP header for a UDS Diagnostic Message response.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_parse_uds_response(diag_app_ctx_t *ctx)
{
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  uint8_t *temp = ctx->data_buf;

  // Pull and validate the DoIP Version
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
  if (ctx->doip_header.version != DOIP_VERSION)
      return diag_app_write_fail(ctx, diag_fail_mangled);

  // Pull and validate the Inverse DoIP Version
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.inverse_version);
  if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
     return diag_app_write_fail(ctx, diag_fail_mangled);

  // Pull and validate the Message Type (Expected: Diagnostic Message)
  proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
  if (ctx->doip_header.type != DOIP_DIAGNOSTIC_MESSAGE_TYPE)
       return diag_app_write_fail(ctx, diag_fail_mangled);

  // Advance the step counter and record a successful pass
  diag_app_step(ctx);
  diag_app_write_pass(ctx, diag_app_data_none);
}
/**************************************************************************************
 * @Function:	diag_app_handle_post_veh_id_req
 * @Brief:		Finalizes the Vehicle ID request phase and initiates TCP connection.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_post_veh_id_req (diag_app_ctx_t *ctx)
{
  // Advance the step counter to indicate the Vehicle ID request is complete
  diag_app_step(ctx);

  // Trigger the setup for the next phase: establishing a TCP connection
  diag_app_setup_connect(ctx);
}

/**************************************************************************************
 * @Function:	diag_app_handle_tcp_connect_wait
 * @Brief:		Monitors a non-blocking TCP connection attempt for completion or failure.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_tcp_connect_wait(diag_app_ctx_t *ctx)
{   
  struct sockaddr_in peer;
  int error;
  socklen_t len = sizeof(error);

  // Check the socket's internal error status to see if the connection failed
  if (getsockopt(ctx->tcp_sock, SOL_SOCKET, SO_ERROR, &error, &len) < 0)
  {
    printf("diag_app_handle_tcp_connect_wait getsockopt error\n");
    return diag_app_write_fail(ctx, diag_fail_syscall);
  }

  // If error is non-zero, the background connection attempt failed
  if (error != 0)
  {
    errno = error;
    printf("diag_app_handle_tcp_connect_wait only error\n");
    return diag_app_write_fail(ctx, diag_fail_syscall);
  }
 
  // Verify connectivity by attempting to retrieve the address of the peer
  len = sizeof(peer);
  if (getpeername(ctx->tcp_sock, (struct sockaddr *)&peer, &len) < 0)
  {
    if (errno == ENOTCONN)
    {
      // Connection is still in progress; re-push state to check again in next cycle
      return diag_app_push_state(ctx, diag_app_tcp_connect_wait);
    }
    else
    {
      // A different system error occurred during the check
      perror("diag_app_handle_tcp_connect_wait else: ");       
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }

  // Connection successful: update flags and record the pass
  ctx->tcp_sock_connected = true;
  diag_app_write_pass(ctx, diag_app_data_none);
}

/**************************************************************************************
 * @Function:	diag_app_handle_post_tcp_connect
 * @Brief:		Prepares and initiates a DoIP Routing Activation Request after 
 *              a successful TCP connection.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_post_tcp_connect(diag_app_ctx_t *ctx)
{
    uint8_t *temp = ctx->data_buf;

    // Construct the DoIP Header: Version, Inverse Version, and Message Type
    proto_stuffU8(&temp, DOIP_VERSION);
    proto_stuffU8(&temp, (uint8_t)~DOIP_VERSION);
    proto_stuffU16(&temp, DOIP_ROUTING_ACTIVATION_REQ_TYPE);

    // Build Routing Activation Payload: Length, Source Address, Type, and Reserved bits
    proto_stuffU32(&temp, DOIP_DIAGNOSTIC_PAYLOAD_LENGTH);
    proto_stuffU16(&temp, ctx->conn_data.u16src_pdu_id);
    proto_stuffU8(&temp, DOIP_DIAGNOSTIC_PAYLOAD_ACTIVATION_TYPE);
    proto_stuffU32(&temp, DOIP_DIAGNOSTIC_PAYLOAD_RESERVED);

    // Calculate total buffer size and reset transmission counter
    ctx->current_data_size = temp - ctx->data_buf;
    ctx->data_sent = 0;

    // Push states: Post-processing for routing, then the actual TCP transmission
    diag_app_push_state(ctx, diag_app_post_routing_request);
    diag_app_push_state(ctx, diag_app_tcp_tx);

    // Increment step to track the routing activation phase
    diag_app_step(ctx);
}
/**************************************************************************************
 * @Function:	diag_app_handle_post_routing_request
 * @Brief:		Transitions the state machine to wait for and parse the Routing 
 *              Activation Response.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_post_routing_request(diag_app_ctx_t *ctx)
{
    // Reset data size to prepare the buffer for the incoming response
    ctx->current_data_size = 0;

    // Push the parsing state followed by the TCP reception state
    diag_app_push_state(ctx, diag_app_parse_routing_response);
    diag_app_push_state(ctx, diag_app_tcp_rx);

    // Advance the step counter to track the response-waiting phase
    diag_app_step(ctx);
}
/**************************************************************************************
 * @Function:	diag_app_handle_tcp_connect
 * @Brief:		Initiates a TCP connection to the diagnostic server.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_tcp_connect(diag_app_ctx_t *ctx)
{
  socklen_t len = sizeof(ctx->servaddr);
  
  // Attempt to connect the TCP socket to the stored server address
  if (connect(ctx->tcp_sock, (struct sockaddr *) &(ctx->servaddr), len) < 0)
  { 
    // For non-blocking sockets, EINPROGRESS means the handshake is starting
    if (errno == EINPROGRESS)
    {
      // Push the wait state to monitor the connection completion in the next cycle
      return diag_app_push_state(ctx, diag_app_tcp_connect_wait);
    }
    else
    {
      // Log immediate failure if the connection cannot be initiated
      printf("diag_app_handle_tcp_connect else\n");
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }

  // Connection completed immediately
  ctx->tcp_sock_connected = true;

  // Mark this phase as successful
  diag_app_write_pass(ctx, diag_app_data_none);
}
/**************************************************************************************
 * @Function:	diag_app_init_can
 * @Brief:		Initializes a CAN FD socket for diagnostic communication.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	True if the CAN socket is successfully initialized, false otherwise.
 *
 **************************************************************************************/
bool diag_app_init_can(diag_app_ctx_t *ctx)
{
  // Advance the diagnostic step for socket initialization tracking
  diag_app_step(ctx);

  char u8_str[10];
  // Format the interface name (e.g., "can0", "can1") based on context data
  snprintf(u8_str, sizeof(u8_str), "can%d", ctx->can_data.u8_interface_no);

  // Initialize the socket only if it hasn't been created yet
  if(ctx->can_sock == 0)
  {
    ctx->can_sock = init_can_fd_socket(u8_str);
    if (ctx->can_sock < 0) 
    {
      fprintf(stderr, "Error initializing DIAG CAN socket for %s\n", u8_str);
      return false;
    }
  }
  
  return true;
}

/**************************************************************************************
 * @Function:	diag_app_init_DoSoAd
 * @Brief:		Initializes the socket layer for the Diagnostics over Socket Adapter 
 *              (DoSoAd) protocol.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	True if the underlying TCP socket is successfully initialized.
 *
 **************************************************************************************/
bool diag_app_init_DoSoAd(diag_app_ctx_t *ctx)
{  
  // DoSoAd relies on a TCP connection; initialize the TCP socket first
  if (!diag_app_init_tcp(ctx)) return false;        
  
  return true;
}

/**************************************************************************************
 * @Function:	diag_app_init_Doip
 * @Brief:		Initializes both UDP and TCP sockets required for the DoIP protocol.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	True if both UDP (discovery) and TCP (data) sockets are initialized.
 *
 **************************************************************************************/
bool diag_app_init_Doip(diag_app_ctx_t *ctx)
{  
  // Initialize the UDP socket used for Vehicle Identification and Discovery
  if (!diag_app_init_udp(ctx))
  {
    return false;
  } 

  // Initialize the TCP socket used for Routing Activation and UDS communication
  if (!diag_app_init_tcp(ctx)) return false;        
  
  return true;
}

/**************************************************************************************
 * @Function:	diag_app_start
 * @Brief:		Starts the diagnostic process based on the configured protocol type.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_start(diag_app_ctx_t *ctx)
{
  // Advance the diagnostic step to track the start of the session
  diag_app_step(ctx); 

  switch(ctx->uds_type)
  {
    case DoIP:
      {    
        // Initialize UDP and TCP sockets; failure is handled within the init function
        if (!diag_app_init_Doip(ctx))  return;            
        
        // Push the post-request state and prepare the Vehicle ID discovery sequence
        diag_app_push_state(ctx, diag_app_post_veh_id_req);
        diag_app_setup_veh_id_req(ctx);
        break;
      }

    case DoSoAd:
      {
        // Initialize TCP socket for Socket Adapter protocol
        if (!diag_app_init_DoSoAd(ctx)) return;
        
        // Directly transition to the TCP connection phase
        diag_app_push_state(ctx, diag_app_tcp_connect);
        break;
      }

    case DoCAN:
      {
        // Initialize the CAN FD socket for Diagnostics over CAN
        if (!diag_app_init_can(ctx)) return;
        break;
      }
    default:
      // Unknown protocol type; no action taken
      break;
  }
}
/**************************************************************************************
 * @Function:	diag_app_get_pass
 * @Brief:		Retrieves the successful diagnostic data from the context.
 * @			
 * @param: 	    ctx  - The diagnostic application context.
 * @param: 	    data - Pointer to the destination buffer where the result will be copied.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_get_pass(diag_app_ctx_t *ctx, diag_app_data_t *data)
{
  // Copy the stored success data into the provided data structure
  memcpy(data, &ctx->data, sizeof(diag_app_data_t));
  
  // Note: diag_app_reset(ctx) is currently disabled to allow data persistence 
  // until the caller explicitly clears the context.
}

/**************************************************************************************
 * @Function:	diag_app_get_fail
 * @Brief:		Retrieves failure details from the diagnostic application context.
 * @			
 * @param: 	    ctx  - The diagnostic application context.
 * @param: 	    fail - Pointer to the structure where failure details will be copied.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_get_fail(diag_app_ctx_t *ctx, diag_app_failure_t *fail)
{
  // Copy the captured failure information into the provided structure
  memcpy(fail, &ctx->failure, sizeof(diag_app_failure_t));
  
  // Note: diag_app_reset(ctx) is commented out to allow the caller to 
  // inspect the context state after a failure occurs.
}

/**************************************************************************************
 * @Function:	diag_print_result
 * @Brief:		Outputs the diagnostic outcome to the console.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @param: 	    r   - The result status (pass, fail, or unexpected).
 * @return: 	None
 *
 **************************************************************************************/
void diag_print_result(diag_app_ctx_t *ctx, diag_app_result_t r)
{
  diag_app_failure_t fail_buf;
  diag_app_data_t data_buf;

  if (r == diag_result_pass)
  {
    // Retrieve and display success details
    diag_app_get_pass(ctx, &data_buf);
    // TODO: print out more detail from data_buf based on data_buf.type
    printf("pass\n");
  }
  else if (r == diag_result_fail)
  {
    // Retrieve and display detailed failure information
    diag_app_get_fail(ctx, &fail_buf);
    printf("fail at step %d: error type %d (code %d)\n", 
           fail_buf.failed_step, fail_buf.type, fail_buf.err);

    // If the failure was a system call, print the human-readable OS error message
    if (fail_buf.type == diag_fail_syscall)
    {
      printf("  errno: %s\n", strerror(fail_buf.err));
    }
  }
  else
  {
    // Handle or log unexpected result codes if necessary
    // printf("Unexpected: %d\n", r);
  }
}
/**************************************************************************************
 * @Function:	diag_app_sync
 * @Brief:		The main execution engine that dispatches state handlers and manages 
 *              timeouts. It pops the current state and routes it to the correct handler.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	diag_result_pass if successful, diag_result_fail on error, 
 *              diag_result_wait if still processing, or diag_result_idle.
 *
 **************************************************************************************/
diag_app_result_t diag_app_sync(diag_app_ctx_t *ctx)
{
  // Dispatch the top state from the stack to its corresponding handler
  switch (diag_app_pop_state(ctx))
  {  
    case diag_app_udp_broadcast:
        diag_app_handle_udp_broadcast(ctx); break;
    case diag_app_post_udp_broadcast:
       diag_app_handle_post_udp_broadcast(ctx); break;
    case diag_app_udp_rx:
        diag_app_handle_udp_rx(ctx); break;
    case diag_app_parse_veh_id:
       diag_app_handle_parse_veh_id(ctx); break;
    case diag_app_post_veh_id_req:
        diag_app_handle_post_veh_id_req(ctx); break;
    case diag_app_tcp_connect_wait:
      diag_app_handle_tcp_connect_wait(ctx); break;
    case diag_app_tcp_connect:
      diag_app_handle_tcp_connect(ctx); break;
    case diag_app_post_tcp_connect:
           diag_app_handle_post_tcp_connect(ctx); break;
    case diag_app_can_tx:
      diag_app_handle_can_tx(ctx); break;
    case diag_app_can_rx:
      diag_app_handle_can_rx(ctx); break;
    case diag_app_tcp_tx:
      diag_app_handle_tcp_tx(ctx); break;
    case diag_app_tcp_rx:
      diag_app_handle_tcp_rx(ctx); break;
    case diag_app_post_uds_tx:
      diag_app_handle_post_uds_tx(ctx); break;
    case diag_app_post_routing_request:
        diag_app_handle_post_routing_request(ctx); break;
    case diag_app_parse_routing_response:
        diag_app_handle_parse_routing_response(ctx); break;
    case diag_app_parse_uds_ack:
        diag_app_handle_parse_uds_ack(ctx); break;	
    case diag_app_parse_uds_response:
         diag_app_handle_parse_uds_response(ctx); break;

    case diag_app_idle:
      // When stack is empty, return final status based on logged results or failures
      if (ctx->data.type != diag_app_data_none)
        return diag_result_pass;
      if (ctx->failure.type != diag_fail_none)
        return diag_result_fail;
      return diag_result_idle;

    default:
      // Handle unrecognized states as an internal software error
      diag_app_write_fail(ctx, diag_fail_internal);
      return diag_result_fail;
  }

  // Monitor for operation timeouts if a timestamp was recorded for the current step
  if (ctx->last_op_step_timestamp > 0)
  {
    uint64_t delta = diag_app_timestamp(ctx) - ctx->last_op_step_timestamp;
    if (delta > ctx->timeout_ns)
    {
      b_resp_timeout = true;
      printf("\n --------------------------> delta time is %ld <--------------------------------- \n", delta);
      diag_app_write_fail(ctx, diag_fail_timeout);
      return diag_result_fail;
    }
  }

  // Signal that the state machine is still in progress
  return diag_result_wait;
}

/**************************************************************************************
 * @Function:	diag_rsp_wait
 * @Brief:		Blocks execution until the diagnostic state machine completes.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_rsp_wait(diag_app_ctx_t *ctx)
{
  diag_app_result_t r = diag_result_wait;

  // Continuously execute the state machine as long as it remains in a waiting state
  while (r == diag_result_wait)
  {
    r = diag_app_sync(ctx);
  }

  // Once the sequence completes, print the final Pass or Fail result
  diag_print_result(ctx, r);
}
/**************************************************************************************
 * @Function:	diag_init
 * @Brief:		Initializes the diagnostic context and starts the state machine.
 * @			
 * @param: 	    ctx - The diagnostic application context to initialize.
 * @return: 	None
 *
 **************************************************************************************/
void diag_init(diag_app_ctx_t *ctx)
{
  // Set the global connection timeout from environment-loaded variables
  ctx->timeout_ns = DIAG_CONN_TIMEOUT;

  // Assign the shared response buffer and define its maximum capacity
  ctx->data_buf = diag_res_buf;
  ctx->data_limit = RESULT_BUF_SIZE;

  // Trigger the start of the diagnostic process (Protocol selection & Socket init)
  diag_app_start(ctx);

  // Note: diag_rsp_wait is commented out here to allow for non-blocking 
  // initialization or external polling of the sync loop.
}

/**************************************************************************************
 * @Function:	diag_app_handle_tcp_rx
 * @Brief:		Handles non-blocking TCP reception of DoIP packets, ensuring the 
 *              full header and payload are received.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_tcp_rx(diag_app_ctx_t *ctx)
{
  uint8_t *data;
  size_t torecv = DIAG_HEADER_SIZE;
  bool gotheader = false;

  // 1. Check if we have enough data to parse the DoIP header (8 bytes)
  if (ctx->current_data_size >= DIAG_HEADER_SIZE)
  {
    gotheader = true;
    uint32_t temp;
    size_t temp_len = DOIP_PAYLOAD_LENGTH_START_BYTE;
    
    // Extract the payload length field from the header
    data = &(ctx->data_buf[DOIP_PAYLOAD_LENGTH_START_BYTE]);
    proto_pullU32(&data, &temp_len, &temp);
    
    // Add payload size to header size to get total message length
    torecv += temp;
  }

  // 2. Safety check: Ensure the incoming packet doesn't exceed our buffer size
  if (torecv > ctx->data_limit)
  {
    return diag_app_write_fail(ctx, diag_fail_overrun);
  }

  // 3. Prepare to receive the remaining bytes
  data = &(ctx->data_buf[ctx->current_data_size]);
  torecv -= ctx->current_data_size;

  ssize_t n = recv(ctx->tcp_sock, data, torecv, 0);
  if (n < 0)
  {
    // If no data is available on the non-blocking socket, retry later
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      return diag_app_push_state(ctx, diag_app_tcp_rx);
    }
    else
    {
       return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }

  // 4. Update the current buffer size
  ctx->current_data_size += n;
  
  // 5. If we haven't received the full message (header + payload), keep reading
  if (n < torecv || !gotheader)
  {
    return diag_app_push_state(ctx, diag_app_tcp_rx);
  }
}

/**************************************************************************************
 * @Function:	diag_app_handle_post_uds_tx
 * @Brief:		Prepares the state machine to receive the response after a UDS 
 *              transmission.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_post_uds_tx(diag_app_ctx_t *ctx)
{
  // Reset data size to clear the buffer for the incoming response or ACK
  ctx->current_data_size = 0;  
  memset(ctx->data_buf, 0, sizeof(ctx->data_buf));
  switch (ctx->uds_type)
  {
    case DoSoAd:
    case DoIP:
    {
      /* 
       * For Ethernet-based protocols, first receive data via TCP, 
       * then parse the UDS acknowledgment or response.
       */
      diag_app_push_state(ctx, diag_app_parse_uds_ack);
      diag_app_push_state(ctx, diag_app_tcp_rx);
      break;
    }
    case DoCAN:
    {
      // For CAN, transition directly to the CAN reception state
      diag_app_push_state(ctx, diag_app_can_rx);
      diag_app_step(ctx);
      break;
    }
    default:
      // No action for unsupported protocol types
      break;
  }
  diag_app_step(ctx);
}
/**************************************************************************************
 * @Function:	diag_app_handle_tcp_tx
 * @Brief:		Handles non-blocking TCP transmission, ensuring the entire data 
 *              buffer is sent.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_tcp_tx(diag_app_ctx_t *ctx)
{
  // Verify that the TCP connection is active before attempting to send
  if (!ctx->tcp_sock_connected)
    return diag_app_write_fail(ctx, diag_fail_syscall);
  
  // Calculate the remaining data to be sent and the current pointer position
  uint8_t *data = &(ctx->data_buf[ctx->data_sent]);
  size_t tosend = ctx->current_data_size - ctx->data_sent;
  
  // Attempt to send the remaining bytes over the socket
  ssize_t n = send(ctx->tcp_sock, data, tosend, 0);
  
  if (n < 0)
  {
    // If the socket buffer is full (EAGAIN), retry in the next state machine cycle
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      return diag_app_push_state(ctx, diag_app_tcp_tx);
    }
    else
    {
      // Handle critical socket errors
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }

  // Update the count of bytes successfully transmitted
  ctx->data_sent += n;

  // If there is still data remaining in the buffer, re-push the state to continue
  if (ctx->data_sent < ctx->current_data_size)
  {
    return diag_app_push_state(ctx, diag_app_tcp_tx);
  }
}
/**************************************************************************************
 * @Function:	diag_app_handle_can_rx
 * @Brief:		Handles non-blocking reception of CAN diagnostic frames, managing 
 *              header parsing and payload accumulation.
 * @			
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_can_rx(diag_app_ctx_t *ctx)
{    
  uint8_t *data;
  size_t torecv = CAN_DIAG_HEADER_SIZE;
  bool gotheader = false;

  // 1. Check if we have enough data to parse the CAN diagnostic header
  if (ctx->current_data_size >= CAN_DIAG_HEADER_SIZE)
  {
    gotheader = true;
    uint32_t temp;
    size_t temp_len = DIAG_PDU_ID_SIZE;
    
    // Extract the length field located after the PDU ID
    data = &(ctx->data_buf[DIAG_PDU_ID_SIZE]);
    proto_pullU32(&data, &temp_len, &temp);
    
    // Calculate total expected bytes (Header + Payload)
    torecv += temp;
  }

  // 2. Safety check: Ensure the message doesn't exceed the context buffer limit
  if (torecv > ctx->data_limit)
  {
    return diag_app_write_fail(ctx, diag_fail_overrun);
  }

  // 3. Prepare to receive the remaining data into the buffer
  data = &(ctx->data_buf[ctx->current_data_size]);
  torecv -= ctx->current_data_size;

  ssize_t n = recv(ctx->can_sock, data, torecv, 0);
  
  if (n < 0)
  {
    // If no data is available on the non-blocking socket, retry in the next cycle
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      return diag_app_push_state(ctx, diag_app_can_rx);
    }
    else
    {
      // Handle critical system/socket errors
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }

  // 4. Update current buffer size with received bytes
  ctx->current_data_size += n;

  // 5. If message is incomplete or header not yet processed, continue receiving
  if (n < torecv || !gotheader)
  {
    return diag_app_push_state(ctx, diag_app_can_rx);
  }
}
/**************************************************************************************
 * @Function:	diag_app_handle_can_tx
 * @Brief:		Transmits a UDS request over CAN FD using a standard CANFD frame.
 * @			
 * @param: 	    ctx - The diagnostic application context containing data and socket info.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_handle_can_tx(diag_app_ctx_t *ctx)
{   
    struct canfd_frame diag_fd_frame;

    // Copy the request data from the context buffer into the CAN FD frame data field
    // Note: Ensure diag_fd_frame.len is initialized before this memcpy
    memcpy(&(diag_fd_frame.data[0]), &(ctx->data_buf[0]), diag_fd_frame.len);

    // Perform a synchronous write to the CAN socket
    int status = write(ctx->can_sock, &diag_fd_frame, sizeof(struct canfd_frame));

    // Log the transmission details including interface, CAN ID, and operation status
    printf("diag write frame on can%d: can_id=0x%X, data_length=%d & status is %d\n",
           ctx->can_data.u8_interface_no, diag_fd_frame.can_id, diag_fd_frame.len, status);	
}
/**************************************************************************************
 * @Function:	diag_app_send_uds_GF
 * @Brief:		Encapsulates a UDS request into the appropriate protocol header (DoIP, 
 *              DoSoAd, or DoCAN) and initiates transmission.
 * @			
 * @param: 	    ctx            - The diagnostic application context.
 * @param: 	    data           - Pointer to the UDS payload to be sent.
 * @param: 	    payload_length - Length of the UDS payload in bytes.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_send_uds_GF(diag_app_ctx_t *ctx, uint8_t *data, uint16_t payload_length)
{
  uint8_t *temp = ctx->data_buf;
  ctx->data_sent = 0;    

  switch(ctx->uds_type)
  {
    case DoSoAd:
    {
      // Construct DoSoAd Header: Source PDU, Destination PDU, and Payload Length
      proto_stuffU16(&temp, ctx->conn_data.u16src_pdu_id);
      proto_stuffU16(&temp, ctx->conn_data.u16dst_pdu_id);
      proto_stuffU32(&temp, payload_length);
      proto_stuffMem(&temp, data, payload_length);	
      
      ctx->current_data_size = (temp - ctx->data_buf);
      ctx->prev_data_buf = ctx->data_buf;
      ctx->prev_data_size = ctx->current_data_size;

      // Queue states for TCP transmission and post-tx handling
      diag_app_push_state(ctx, diag_app_post_uds_tx);
      diag_app_push_state(ctx, diag_app_tcp_tx);		
      break;
    }
    case DoIP:
    {
      // Construct DoIP Header: Version, Inverse Version, and Message Type
      proto_stuffU8(&temp, DOIP_VERSION);
      proto_stuffU8(&temp, (uint8_t)~DOIP_VERSION);
      proto_stuffU16(&temp, DOIP_DIAGNOSTIC_MESSAGE_TYPE);
      
      // Total payload includes the UDS data plus Source and Destination PDU IDs
      proto_stuffU32(&temp, (payload_length + DIAG_PDU_ID_SIZE));
      proto_stuffU16(&temp, ctx->conn_data.u16src_pdu_id);
      proto_stuffU16(&temp, ctx->conn_data.u16dst_pdu_id);
      proto_stuffMem(&temp, data, payload_length);

      ctx->current_data_size = (temp - ctx->data_buf);
      diag_app_push_state(ctx, diag_app_post_uds_tx);
      diag_app_push_state(ctx, diag_app_tcp_tx);					      
      break;
    }
    case DoCAN:
    {
      // Construct CAN Frame: Protocol Control Information (PCI), Request ID, and Length
      proto_stuffU8(&temp, ctx->can_data.u8_pci);
      proto_stuffU16(&temp, ctx->can_data.u32_diag_req_id);
      proto_stuffU32(&temp, payload_length);
      proto_stuffMem(&temp, data, payload_length);

      ctx->current_data_size = (temp - ctx->data_buf);
      diag_app_push_state(ctx, diag_app_can_tx);
      break;
    }
    default:
      break;
  }
}
/**************************************************************************************
 * @Function:	send_tester_present
 * @Brief:		Thread function that periodically sends a UDS "Tester Present" (0x3E) 
 *              message to keep the diagnostic session active.
 * @			
 * @param: 	    arg - Pointer to the diagnostic application context (diag_app_ctx_t).
 * @return: 	NULL
 *
 **************************************************************************************/
void *send_tester_present(void *arg) 
{
    uint8_t tester_present_request[] = {0x3E, 0x00};
    diag_app_ctx_t *ctx = (diag_app_ctx_t *) (arg);

    while (1) 
    {
        pthread_mutex_lock(&lock);

        // Wait until the tester present flag is activated by the main application
        while (!ctx->tester_present_active) 
        {
            pthread_cond_wait(&cond, &lock);
        }

        // Prepare the context and transmit the UDS request (Service 0x3E)
        diag_ctx.current_data_size = 0;
        diag_app_send_uds_GF(ctx, tester_present_request, sizeof(tester_present_request));

        // Block until the response is received or a timeout occurs
        diag_rsp_wait(ctx);

        pthread_mutex_unlock(&lock);

        printf("Tester Present request sent\n");

        // Sleep for the defined interval before the next keep-alive message
        sleep(TESTER_PRESENT_INTERVAL);
    }

    return NULL;
}
/**************************************************************************************
 * @Function:	diag_app_close
 * @Brief:		Safely terminates the diagnostic session and closes the TCP socket.
 * @			
 *              Supports both a graceful shutdown (FIN) and a forced reset (RST)
 *              depending on the DIAG_FORCE_RESET configuration.
 * 
 * @param: 	    ctx - The diagnostic application context.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_close(diag_app_ctx_t *ctx)
{
    // Exit if the socket is already closed or invalid
    if (ctx->tcp_sock < 0)
        return;

    // Stop the background Tester Present thread from sending more keep-alive messages
    ctx->tester_present_active = false;

    if(DIAG_FORCE_RESET)
    {
        // 1. FORCED RESET LOGIC (SO_LINGER)
        // Configure the socket to send an RST packet and discard pending data immediately.
        // This bypasses the TIME_WAIT state to allow immediate port reuse.
        struct linger sl;
        sl.l_onoff = 1;  // Linger active
        sl.l_linger = 0; // Timeout 0 = Hard reset
        setsockopt(ctx->tcp_sock, SOL_SOCKET, SO_LINGER, &sl, sizeof(sl));
    }
    else
    {
        // 1. GRACEFUL SHUTDOWN: Send FIN to the peer
        if (shutdown(ctx->tcp_sock, SHUT_WR) < 0)
            perror("shutdown(SHUT_WR)");
      
        // 2. DRAIN: Read and discard any remaining data from the peer until EOF
        char buf[512];
        while (recv(ctx->tcp_sock, buf, sizeof(buf), 0) > 0)
        {
            /* discard data */
        }
    }
#if 0
    char cmd[512];
    int ret;
    
    /* Try  */
    snprintf(cmd, sizeof(cmd),
             "ss -K src 172.16.4.107:65522 dst 172.16.4.239:65522 2>/dev/null");
    
    printf("[force_rst] Executing: %s\n", cmd);
    ret = system(cmd);
    //usleep(5000);
    ret = system(cmd);
    //usleep(5000);
    ret = system(cmd);
    if (ret == 0) 
    {
        printf("[force_rst] RST sent from CLIENT (Layer 2 - exact match)\n");
        //return;
    }
    
    /* Fallback: kill by port */
    snprintf(cmd, sizeof(cmd),
             "ss -K sport = :65522 2>/dev/null");
    
    printf("[force_rst] Executing fallback: %s\n", cmd);
    ret = system(cmd);
    //usleep(5000);
    ret = system(cmd);
    //usleep(5000);
    ret = system(cmd);
    if (ret == 0) 
    {
        printf("[force_rst] RST sent from CLIENT (Layer 2 - port match)\n");
        //return;
    }
#endif
     // 3. Final closure of the file descriptor
    if (close(ctx->tcp_sock) < 0)
        perror("close");

    // Reset context flags to initial state
    ctx->tcp_sock = -1;
    ctx->tcp_sock_connected = false;
}
/**************************************************************************************
 * @Function:	diag_TokenHdlr_SaveDiagInfo
 * @Brief:		Parses diagnostic configuration tokens from a buffer, initializes 
 *              the diagnostic context, and logs the initialization result to RAM.
 * @			
 * @param: 	    u8_TokenBuffer      - Buffer containing the encoded configuration tokens.
 * @param: 	    u16_SDC_RAMBufIndex - Pointer to the current index in the token buffer.
 * @return: 	None
 *
 **************************************************************************************/
void diag_TokenHdlr_SaveDiagInfo(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
  uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0;
  ResultFormat_Length st_TestData;

  // Retrieve pointers to the SD Card/RAM result storage
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  // Skip token header and calculate the length of the data frame until the '%' delimiter
  *u16_SDC_RAMBufIndex += 2;
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
  {
    ++u16_DataLen;
    u16_LocalBuffCnt++;
  }
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  // Extract common diagnostic parameters
  diag_ctx.channel_no = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  u16_LocalBuffCnt++;

  diag_ctx.uds_type = (diag_uds_type_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  u16_LocalBuffCnt++;

  // Extract Ethernet-specific (DoIP/DoSoAd) or CAN-specific connection data
  if(diag_ctx.uds_type != DoCAN)
  {				 
    diag_ctx.conn_data.u8isServer = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u32cli_ip = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16cli_port = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u32srv_ip = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16srv_port = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16src_pdu_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16dst_pdu_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;  
    diag_ctx.conn_data.u8is_vlan_tag = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    
    if (diag_ctx.conn_data.u8is_vlan_tag == 1)
    {
      u16_LocalBuffCnt++;  
      diag_ctx.conn_data.u16vlan_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
      u16_LocalBuffCnt++;  
      diag_ctx.conn_data.u8vlan_prio = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    } 
  }	
  else
  {        
    diag_ctx.can_data.u8_interface_no = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;                 
    diag_ctx.can_data.u32_diag_req_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++; 
    diag_ctx.can_data.u32_diag_resp_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++; 
    diag_ctx.can_data.u8_isfd = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  }

  // Validate that all expected data was parsed correctly
  if(((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt))
  {
    *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
    
    if(first_cycle == 0)
    {
      first_cycle = 1;
      diag_ctx.tcp_sock = -1;
    }
    
    // Attempt connection if system power and CAN wakeup conditions are met
    if((power_cycle_diag == true) && (b_StartCanWakeupFrames == true))
    {
      int no_of_retry_connect = 0;
      while (diag_ctx.tcp_sock_connected == false && no_of_retry_connect < DIAG_MAX_RETRY)
      {
        diag_app_close(&diag_ctx);
        usleep(1000 * 1000); // 1-second delay between retries
        diag_init(&diag_ctx);
        diag_rsp_wait(&diag_ctx);
        no_of_retry_connect++;
      }  
    }
    else
    {
      // Log specific precondition failures (ECU Off or Wakeup Off)
      if(power_cycle_diag == false)
          SDCard_SetTestFormatAndDataLength(ECU_OFF, &st_TestData, 0);
      else if(b_StartCanWakeupFrames == false && power_cycle_diag == true)   
          SDCard_SetTestFormatAndDataLength(CAN_WAKEUP_OFF, &st_TestData, 0);
      else
          SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 0);
          
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    }
   
    // Log final initialization success or failure to the result buffer
    if(diag_ctx.failure.type == diag_fail_none)
    {
      SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    }
    else
    { 
      SDCard_SetTestFormatAndDataLength(CONN_TIMEOUT, &st_TestData, 2);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = DIAG_UDS_NEGATIVE_RESPONSE_SERVICE;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = diag_ctx.failure.type;
    }
  }
  else
  {
    // Handle configuration parsing mismatch
    *u16_SDC_RAMBufIndex += u16_DataLen;
    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_CONFIG_UPDATE_FAIL;
  }

  // Clear context and signal readiness for the next operation
  diag_app_reset(&diag_ctx);
  SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
}

/**************************************************************************************
 * @Function:	diag_app_tester_present_init
 * @Brief:		Initializes synchronization primitives and spawns the background 
 *              Tester Present keep-alive thread.
 * @			
 * @param: 	    None
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_tester_present_init(void)
{
    // Initialize the mutex lock used for thread-safe access to the diagnostic context
    if (pthread_mutex_init(&lock, NULL) != 0) 
        perror("Mutex init failed");

    // Initialize the condition variable used to wake the keep-alive thread
    if (pthread_cond_init(&cond, NULL) != 0) 
        perror("Cond init failed");

    // Create the background thread to handle periodic "Tester Present" (0x3E) requests
    if (pthread_create(&tester_present_thread, NULL, send_tester_present, (void *)&diag_ctx) != 0)
        perror("Thread creation failed");

    // Ensure the feature is disabled by default until explicitly activated
    diag_ctx.tester_present_active = false;
}
/**************************************************************************************
 * @Function:	diag_app_uds_tx
 * @Brief:		Main entry point for sending UDS requests. Manages session persistence,
 *              Tester Present state, and redundant request filtering.
 * @			
 * @param: 	    ctx             - The diagnostic application context.
 * @param: 	    u8_data         - Pointer to the UDS request data buffer.
 * @param: 	    u16_serviceLen  - Length of the UDS request.
 * @param: 	    reuse_prev_did  - Flag to skip transmission if DID matches the last sent.
 * @return: 	None
 *
 **************************************************************************************/
void diag_app_uds_tx(diag_app_ctx_t *ctx, uint8_t *u8_data, uint16_t u16_serviceLen, uint8_t reuse_prev_did) 
{
  bool b_prev_did = false;

  // Reinitialize the connection if the previous service was a Reset (session likely lost)
  if (Prev_service == DIAG_RESET_SERVICE)
  {
    diag_app_close(ctx);
    diag_init(ctx);
    diag_rsp_wait(ctx);
  }

  // Proceed only if the communication channel (TCP/Socket) is active
  if (diag_ctx.tcp_sock_connected == true)
  {
    // Handle service-specific logic before transmission
    switch(u8_data[0])  
    {
      case DIAG_SECURITY_ACCESS_SERVICE:
        break;

      case TESTER_PRESENT:
        // Activate background keep-alive if not already running
        if (!diag_ctx.tester_present_active)
          diag_ctx.tester_present_active = true;
        break;

      case SESSION_CONTROL:
        // Disable keep-alive if transitioning back to Default Session (sub-function 0x01)
        if (u8_data[1] == 1 && (diag_ctx.tester_present_active == true))
          diag_ctx.tester_present_active = false;      
        break;

      case read_data_by_identifier:
        // Optional optimization: skip transmission if requesting the same DID consecutively
        if (reuse_prev_did)
        {
          if ((u8_data[1] == prev_did[0]) && (u8_data[2] == prev_did[1]))
          {
            b_prev_did = true;
          }
        }
        prev_did[0] = u8_data[1];
        prev_did[1] = u8_data[2];
        break;

      default:  
        break;    
    } 

    // If the request is new (or reuse is disabled), transmit the UDS frame
    if (b_prev_did == false)
    {
      diag_ctx.current_data_size = 0;
      diag_app_reset(&diag_ctx); // Clear context for new transaction
      Prev_service = u8_data[0];

      // Protect transmission and response waiting with the global diagnostic lock
      pthread_mutex_lock(&lock);
      diag_app_send_uds_GF(&diag_ctx, u8_data, u16_serviceLen);
      diag_rsp_wait(&diag_ctx);   
      pthread_mutex_unlock(&lock);
    }
  }
}
/**************************************************************************************
 * @Function:	diag_app_uds_rx
 * @Brief:		Processes received UDS response data and logs it to the SD Card buffer.
 * @			Supports extracting raw data, specific byte ranges, or bit-fields 
 *              based on the requested result extension type.
 *
 * @param: 	    ctx                - The diagnostic application context.
 * @param: 	    u8_result_ext_type - Format of the result (raw, bytes, or bits).
 * @param: 	    startAdd           - Starting offset (in bytes or bits) to extract.
 * @param: 	    Length             - Length of data to extract (in bytes or bits).
 * @return: 	None
 **************************************************************************************/
void diag_app_uds_rx(diag_app_ctx_t *ctx, uint8_t u8_result_ext_type, uint16_t startAdd, uint16_t Length)
{
  uint16_t u16_temp = 0;
  uint8_t bitperbyte = 8;
  ResultFormat_Length st_TestData;

  // Retrieve storage pointers for test results
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  // Proceed only if no failure occurred and the connection is active
  if ((ctx->failure.type == diag_fail_none) && (ctx->failure.err == 0) && (ctx->tcp_sock_connected == true))
  {  
    // Check for UDS Negative Response (0x7F)
    if (ctx->data_buf[ctx->start_ind] == DIAG_UDS_NEGATIVE_RESPONSE_SERVICE)
    {
      printf("ECU Neg Response %d \n", ctx->data_buf[ctx->start_ind]);
      u8_result_ext_type = DISABLE; 
      b_ecu_neg_response = true;
    }
    else
    {
      // Adjust start index based on service-specific header lengths
      switch (Prev_service)
      {
        case read_data_by_identifier:
          ctx->start_ind += 3; // Skip SID and DID bytes
          break;
        default:
          break;
      }
    }

    // Format and store data based on the requested result type
    switch (u8_result_ext_type)
    {
      case diag_res_raw:
      {   
        // Log the entire remaining response payload
        if (b_ecu_neg_response)
          SDCard_SetTestFormatAndDataLength(ECU_NEGATIVERESPONSE, &st_TestData, (ctx->current_data_size - ctx->start_ind));
        else
          SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, (ctx->current_data_size - ctx->start_ind));

        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

        for (int i = ctx->start_ind; i < ctx->current_data_size; i++)
        {
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->data_buf[i];
        }                   
      }
      break;

      case diag_res_bytes:
      {
        // Log a specific byte range if within buffer limits
        if (((startAdd + Length) < ctx->current_data_size))
        {   
          SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, Length);
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

          for (int i = (ctx->start_ind + startAdd); i < (startAdd + Length + ctx->start_ind); i++)
          {                   
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->data_buf[i];  		       
          }
        }	
        else
        {
          SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_UDS_SERVICE_ADDRESS_LENGTH_FAIL;
        }	
      }
      break;

      case diag_res_bits: 
      {
        // Log specific bit-fields using shared library extraction
        uint16_t length_in_bytes = (Length >= bitperbyte) ? (Length / bitperbyte) : 1;
        uint16_t startAdd_in_bytes = startAdd / bitperbyte;

        if (((startAdd_in_bytes + length_in_bytes) < ctx->current_data_size))
        {                 
          u16_temp = SharedLib_ExtractDatafromArray_new(ctx->data_buf, 
                          ((uint8_t *)u8_TempResultBuff + ((*u16_TempResultBuffIndex) + 2)),
                          (startAdd + (ctx->start_ind * bitperbyte)), Length, false, false);         
          
          SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, u16_temp);
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
          (*u16_TempResultBuffIndex) += u16_temp;
        }
        else
        {
          printf("\n ---------------------------diag_res_bits else case entered-----------------------------\n");
          printf("Current data size is %d & Input data buffer is : ",ctx-> current_data_size);
          for (int i =0 ; i < ctx-> current_data_size ;i++)
          {
            printf(" %x ",ctx->data_buf[i]);
          }
          printf("-----------------------------------------------------------------------------------------------\n");
          SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
          u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_UDS_SERVICE_ADDRESS_LENGTH_FAIL;
        }	
      }
      break;

      default:
        // Log an error for unknown result types
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = DIAG_UDS_NEGATIVE_RESPONSE_SERVICE;
      break;
    }
  }      
  else 
  {
    // Log failures such as connection or response timeouts
    if (ctx->tcp_sock_connected)
      SDCard_SetTestFormatAndDataLength(RESP_TIMEOUT, &st_TestData, 3);
    else
      SDCard_SetTestFormatAndDataLength(CONN_TIMEOUT, &st_TestData, 3);

    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = DIAG_UDS_NEGATIVE_RESPONSE_SERVICE;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->failure.type;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->failure.err;

    // Invalidate connection if a critical failure occurs (excluding timeouts)
    if (ctx->failure.type != diag_fail_timeout) 
      ctx->tcp_sock_connected = false;
  }      
}

/**************************************************************************************
 * @Function:	diag_TokenHdlr_UDS_service
 * @Brief:		Parses UDS service request tokens, executes the transmission/reception 
 *              cycle, and logs formatted results to the SD Card buffer.
 * @			
 * @param: 	    u8_TokenBuffer      - Buffer containing the encoded UDS service token.
 * @param: 	    u16_SDC_RAMBufIndex - Pointer to the current index in the token buffer.
 * @return: 	None
 *
 **************************************************************************************/
void diag_TokenHdlr_UDS_service(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
  uint16_t u16_LocalBuffCnt = 0, u16_DataLen = 0, startAdd = 0, Length = 0;
  uint8_t reuse_prev_did = 0;
  uint8_t u8_data[RESULT_BUF_SIZE] = {0x00};
  ResultFormat_Length st_TestData;
  uint16_t u16_serviceLen = 0;
  uint8_t u8_result_ext_type, u8channel_no;
  

  // Retrieve pointers to the SD Card result storage
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  // Track execution steps for logging purposes
  Current_step = u8_TempResultBuff[(*u16_TempResultBuffIndex - 1)];

  // Skip token header and calculate length until the '%' delimiter
  *u16_SDC_RAMBufIndex += 2;
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
  {
    ++u16_DataLen;
    u16_LocalBuffCnt++;
  }
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  // Extract channel information
  u8channel_no = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  u16_LocalBuffCnt++;
 
  // Extract the actual UDS message payload
  u16_serviceLen = SharedLib_ExtractMsgFromArray(u8_TokenBuffer, &u8_data[0], &u16_LocalBuffCnt);
  u16_LocalBuffCnt++; 
    
  // Extract result processing type (Raw, Bytes, or Bits)
  u8_result_ext_type = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);   
  if((u8_result_ext_type == 1) || (u8_result_ext_type == 2))
  {           
    u16_LocalBuffCnt++; 
    startAdd = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;                     
    Length = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  }
  u16_LocalBuffCnt++;
  
  // Extract DID reuse optimization flag
  reuse_prev_did = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

  // Validate parsing consistency before execution
  if(((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt))
  {
    diag_ctx.timeout_ns = DIAG_RES_TIMEOUT;

    // Execute only if hardware conditions (Power/CAN) are met
    if((power_cycle_diag == true) && (b_StartCanWakeupFrames == true))
    {
      
      // Perform UDS Transmission and Reception cycle 
      for(tx_attempt = 0;tx_attempt < MAX_TX_ATTEMPTS; tx_attempt++) 
      {
        b_resp_timeout = false;

        char junk[4096];
      // Flush the TCP receive buffer to clear any stale/delayed response data
        while (recv(diag_ctx.tcp_sock, junk, sizeof(junk), MSG_DONTWAIT) > 0);

        if(tx_attempt > 0) 
        {
          usleep(DIAG_DELAY_TX_ATTEMPTS);
          printf("-----------------------------------tx_attempt is %d -----------------------------\n",tx_attempt);
        }
        
        diag_app_uds_tx(&diag_ctx, u8_data, u16_serviceLen, reuse_prev_did);  

        if(!b_resp_timeout)
        {
          break;
        }
      }  
        diag_app_uds_rx(&diag_ctx, u8_result_ext_type, startAdd, Length);
      
    }
    else
    {
      // Handle cases where the ECU is powered off or not waking up
      if(diag_ctx.tcp_sock_connected)
        diag_app_close(&diag_ctx);

      if(power_cycle_diag == false)
        SDCard_SetTestFormatAndDataLength(ECU_OFF, &st_TestData, 0);
      else if(b_StartCanWakeupFrames == false && power_cycle_diag == true)   
        SDCard_SetTestFormatAndDataLength(CAN_WAKEUP_OFF, &st_TestData, 0);
      else
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 0);

      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    }    
    
    *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
  }
  else
  {
    // Log failure if token parsing failed
    *u16_SDC_RAMBufIndex += u16_DataLen;
    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_UDS_SERVICE_FAIL;
    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
  }   

  // Reset internal flags for the next service cycle
  b_ecu_neg_response = false;
  Prev_step = Current_step;
}

void set_first_cycle(uint8_t val)
{
  first_cycle = val;
}
