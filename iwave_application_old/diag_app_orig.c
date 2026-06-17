#include <errno.h>
#include <time.h>
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <unistd.h>
#include <ifaddrs.h>
#include <cassert>
#include "diag_app.h"
#include "ethernet_app.h"
#include "Eth_testerapp.h"



//global variables - start
extern bool b_StartCanWakeupFrames;
diag_app_ctx_t diag_ctx;
uint8_t diag_res_buf[RESULT_BUF_SIZE];
static  uint8_t first_cycle = 0;
extern uint8_t power_cycle_diag;
uint8_t Current_step = 0, Prev_step = 0, Prev_service = 0; 
uint8_t prev_did[] = {0,0};
//struct canfd_channel *channel[MAX_CAN_CH];
uint8_t isEcuError;
pthread_mutex_t lock;
pthread_cond_t cond;
pthread_t tester_present_thread;
constexpr int OPER_ERROR = -1;


//global variables - end

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_write_fail(diag_app_ctx_t *ctx, diag_app_failure_type_t type)
{
	// don't overwrite existing results
  if (ctx->data.type != diag_app_data_none) return;
  if (ctx->failure.type != diag_fail_none) return;
  ctx->failure.type = type;
  if (type == diag_fail_syscall)
    ctx->failure.err = errno;
  ctx->failure.failed_step = ctx->step;
  ctx->state_top = 0;
}


/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_push_state(diag_app_ctx_t *ctx, diag_app_state_t state)
{
  // printf("diag_app_push_state \n");
  if (ctx->state_top >= (diag_STATE_STACK_SIZE))
  {
    // printf("diag_app_push_state ctx->state_top >= (diag_STATE_STACK_SIZE)\n");
    diag_app_write_fail(ctx, diag_fail_internal);
    return;
  }
  ctx->state_stack[ctx->state_top++] = state;
  //  printf("diag_app_push_state  ctx->state_stack size is %d & state is %d \n", ctx->state_top,state);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
diag_app_state_t diag_app_pop_state(diag_app_ctx_t *ctx)
{
  if (ctx->state_top == 0)
    return diag_app_idle;
  ctx->state_top--;
  // printf("diag_app_pop_state  state is %d \n", ctx->state_top);
  return ctx->state_stack[ctx->state_top];
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_write_pass(diag_app_ctx_t *ctx, diag_app_data_type_t type)
{
  // printf("diag_app_write_pass \n");
  // don't overwrite existing results
  if (ctx->data.type != diag_app_data_none) return;
  if (ctx->failure.type != diag_fail_none) return;
  ctx->data.type = type;
  ctx->state_top = 0;
}



/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
bool diag_app_busy(diag_app_ctx_t *ctx)
{
  // printf("diag_app_busy step no. %d\n",ctx->step);
  return (ctx->step > 0);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
uint64_t diag_app_timestamp(diag_app_ctx_t *ctx)
{
  struct timespec ts;
  int err = clock_gettime(CLOCK_MONOTONIC, &ts);
  if (err < 0)
  {
    diag_app_write_fail(ctx, diag_fail_syscall);
    return 0;
  }
  return (ts.tv_sec * 1e9) + ts.tv_nsec;
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_step(diag_app_ctx_t *ctx)
{
  // printf("diag_app_step \n");
  ctx->last_op_step_timestamp = diag_app_timestamp(ctx);
  ctx->step++;
  // printf("diag_app_step step no. %d\n",ctx->step);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
bool diag_app_sock_panic(diag_app_ctx_t *ctx, diag_app_failure_type_t type,
    int *sock)
{
  diag_app_write_fail(ctx, type);
  close(*sock);
  *sock = -1;
  return false;
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_reset(diag_app_ctx_t *ctx)
{
  // printf("diag_app_reset \n");
  ctx->state_top = 0;
  ctx->step = 0;
  memset(&(ctx->data), 0, sizeof(diag_app_data_t));
  memset(&(ctx->failure), 0, sizeof(diag_app_failure_t));
  ctx->last_op_step_timestamp = 0;
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
static int binddev(int sock, const char *devIpAddr)
{
  // Find interface name associated with IP
    struct ifaddrs * ifaddr;
    int rtn = getifaddrs(&ifaddr);
    if (OPER_ERROR == rtn)
    {
        printf("getifaddrs() failed\n");
    }
    else
    {
        char ifname[IFNAMSIZ] = { 0 };
        for (struct ifaddrs * ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next)
        {
            if ((ifa->ifa_addr != nullptr) && (AF_INET == ifa->ifa_addr->sa_family))
            {
                char ipAddrStr[INET_ADDRSTRLEN];
                struct sockaddr_in * inaddr = reinterpret_cast<struct sockaddr_in *>(ifa->ifa_addr);
                if (inet_ntop(AF_INET, &inaddr->sin_addr, ipAddrStr, sizeof(ipAddrStr)) != nullptr)
                {
                    if (strcmp(ipAddrStr, devIpAddr) == 0)
                    {
                        strncpy(ifname, ifa->ifa_name, IFNAMSIZ);
                        printf("Interface with IP %s found %s\n", devIpAddr,ifname);
                        break;
                    }
                }
            }
        }
        freeifaddrs(ifaddr);
        if (0 == ifname[0])
        {
            printf("Interface with IP %s not found\n", devIpAddr);
            rtn = OPER_ERROR;
        }
        else
        {
            // Bind to device using SO_BINDTODEVICE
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
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
bool setup_bind(diag_app_ctx_t *ctx, bool isUDP)
{
    // Select the correct socket from context
    int sock = isUDP ? ctx->udp_sock : ctx->tcp_sock;
    const char* proto = isUDP ? "UDP" : "TCP";

    // Initialize address structures
    memset(&(ctx->cliaddr), 0, sizeof(ctx->cliaddr));
    ctx->cliaddr.sin_family = AF_INET;
    ctx->cliaddr.sin_port   = htons(ctx->conn_data.u16cli_port);
    ctx->cliaddr.sin_addr.s_addr = htonl(ctx->conn_data.u32cli_ip);

    char *addr_str = inet_ntoa(ctx->cliaddr.sin_addr);
    //printf("Attempting %s bind to: %s:%d\n", proto, addr_str, ctx->conn_data.u16cli_port);

    // 1. Bind to device interface (if required by your system)
    // Note: binddev usually expects an interface NAME (e.g., "eth0"), not an IP string.
    if(binddev(sock, addr_str) != 0) {
        fprintf(stderr, "%s binddev failed\n", proto);
        return false;
    }

    // 2. Bind to local IP and Port
    // FIX: Pass the whole struct (ctx->cliaddr) and its full size
    if(bind(sock, (const struct sockaddr *)&ctx->cliaddr, sizeof(ctx->cliaddr)) < 0) {
        perror("Final bind call failed"); 
        return false;
    }
 
    return true;

}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
bool diag_app_init_udp(diag_app_ctx_t *ctx)
{
  struct sockaddr_in cliaddr;

  diag_app_step(ctx);  // init socket
  //printf("diag_app_init_udp_entered\n");
  ctx->udp_sock = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  if (ctx->udp_sock < 0)
  {
     printf("diag_app_init_udp_sock creation failed\n");
    diag_app_write_fail(ctx, diag_fail_syscall);
    return false;
  }

  diag_app_step(ctx);  // enable broadcasting
   int opt = 1;
   setsockopt(ctx->udp_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  int temp = 1;
  if (setsockopt(ctx->udp_sock, SOL_SOCKET, SO_BROADCAST, &temp, sizeof(temp)) < 0)
  {
    printf("setsock broadcast failed\n");
    return diag_app_sock_panic(ctx, diag_fail_syscall, &ctx->udp_sock);
  }
  //if( ctx->conn_data.u8is_vlan_tag )
    if (!setup_bind(ctx,true)) return false; 

  return true;
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/

bool diag_app_init_tcp(diag_app_ctx_t *ctx)
{

  //printf("diag_app_init_tcp \n");
  diag_app_step(ctx);  // init socket
  ctx->tcp_sock = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
  //ctx->tcp_sock = socket(AF_INET, SOCK_STREAM, 0);
  if (ctx->tcp_sock < 0)
  {
    perror("socket-----");
    diag_app_write_fail(ctx, diag_fail_syscall);
    return false;
  }
  
  int opt = 1;
   setsockopt(ctx->tcp_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

  if (ctx->uds_type == DoSoAd)
  {
      if (!setup_bind(ctx,false)) return false; 
  }
  //printf("diag_app_init_tcp_completed \n");
  return true;
}


/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_setup_veh_id_rx(diag_app_ctx_t *ctx)
{
  //printf("diag_app_setup_veh_id_rx_entered\n");
  diag_app_push_state(ctx, diag_app_parse_veh_id);
  diag_app_push_state(ctx, diag_app_udp_rx);
  ctx->current_data_size = 0;
  ctx->servaddr_valid = false;
}
#if 1
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_setup_veh_id_req(diag_app_ctx_t *ctx)
{   
  //printf("diag_app_setup_veh_id_req_entered\n");
  uint16_t payload_length = 0;
  uint8_t *temp = ctx->data_buf;
  proto_stuffU8(&temp, DOIP_VERSION_BROADCAST);
  proto_stuffU8(&temp, ~DOIP_VERSION_BROADCAST);
  proto_stuffU16(&temp, DOIP_VEHICLE_ANNOUNCEMENT_REQ_TYPE);
  proto_stuffU32(&temp, payload_length);
  //proto_stuffU16(&temp, ctx->conn_data.u16src_pdu_id);
  //proto_stuffU16(&temp, ctx->conn_data.u16dst_pdu_id);
  // proto_stuffMem(&temp,data,payload_length);	
  ctx->current_data_size = (temp - ctx->data_buf);

  diag_app_push_state(ctx, diag_app_post_udp_broadcast);
  diag_app_push_state(ctx, diag_app_udp_broadcast);
  diag_app_step(ctx);
}
#endif
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_setup_connect(diag_app_ctx_t *ctx)
{
  //printf("diag_app_setup_connect\n");
  if (!ctx->servaddr_valid)
    return diag_app_write_fail(ctx, diag_fail_context);
 // if (ctx->tcp_sock_connected)
   // return diag_app_write_fail(ctx, diag_fail_context);
  diag_app_push_state(ctx, diag_app_post_tcp_connect);
  diag_app_push_state(ctx, diag_app_tcp_connect);
  ctx->cli_diag_addr = ctx->conn_data.u16src_pdu_id;
  diag_app_step(ctx);
}

#if 0
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_setup_send_uds(diag_app_ctx_t *ctx, diag_DiagnosticMessage_t *msg)
{
  //printf("diag_app_setup_send_uds\n");
  if (!ctx->tcp_sock_connected)
    return diag_app_write_fail(ctx, diag_fail_context);
#if 0
  diag_Packet_t temp;

  memset(&temp, 0, sizeof(temp));

  diag_DiagnosticMessage_t *pay;

  pay = &(temp.payload.diagnostic_message);
  memcpy(pay, msg, sizeof(diag_DiagnosticMessage_t));
  //printf("service id %d, service len %d \n",pay->serviceId,pay->serviceLen);
  pay->source_address = ctx->cli_diag_addr;
  printf("\n source_address %x \n",pay->source_address);
  pay->target_address = ctx->srv_diag_addr;
  printf("target_address %x\n",pay->source_address);

  ctx->current_data_size = diag_formatPacket(ctx->data_buf, &temp);

  ctx->data_sent = 0;
  diag_app_push_state(ctx, diag_app_post_uds_tx);
  diag_app_push_state(ctx, diag_app_tcp_tx);
  diag_app_step(ctx);
#endif
}

#endif
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_udp_broadcast(diag_app_ctx_t *ctx)
{
  struct sockaddr_in servaddr;
//printf("udp_broadcast_entered\n");
  if (ctx->udp_sock == -1)
    return diag_app_write_fail(ctx, diag_fail_context);

  // Filling server information
  memset(&servaddr, 0, sizeof(servaddr));
  servaddr.sin_family = AF_INET;
  servaddr.sin_port = htons(UDP_DISCOVERY);
  servaddr.sin_addr.s_addr = INADDR_BROADCAST;

  // attempting send
  ssize_t n = sendto(ctx->udp_sock, ctx->data_buf, ctx->current_data_size, 0,
      (const struct sockaddr *) &servaddr, sizeof(servaddr));
  if (n < 0)
  {
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
      // try again if the socket is busy
      diag_app_push_state(ctx, diag_app_udp_broadcast);
    else
      diag_app_write_fail(ctx, diag_fail_syscall);
  }
  // TODO: handle short write?
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_post_udp_broadcast(diag_app_ctx_t *ctx)
{
	//printf("post_udp_broadcast_entered\n");
  diag_app_step(ctx);
  diag_app_setup_veh_id_rx(ctx);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_udp_rx(diag_app_ctx_t *ctx)
{
	//printf("diag_app_handle_udp_rx_enterd\n"); -- don't use any printf in this API --- Prabhu 06Aug 2025
  if (ctx->udp_sock == -1)
    return diag_app_write_fail(ctx, diag_fail_context);

  socklen_t len = sizeof(ctx->servaddr);
  ssize_t n = recvfrom(ctx->udp_sock, ctx->data_buf, ctx->data_limit, 0,
      (struct sockaddr *) &ctx->servaddr, &len);
  if (n < 0)
  {
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
      // try again if the socket is busy
      diag_app_push_state(ctx, diag_app_udp_rx);
    else
      diag_app_write_fail(ctx, diag_fail_syscall);
  }
  else ctx->current_data_size = n;
}

/**************************************************************************************
 * @Function:
 * @Brief:
 * @
 * @return:
 *
 **************************************************************************************/

void diag_app_handle_parse_veh_id(diag_app_ctx_t *ctx)
{
  uint8_t VIN[] =  {0x56,0x45,0x43,0x54,0x30,0x52,0x56,0x45,0x48,0x31,0x43,0x4C,0x45,0x30,0x30,0x30,0x31};
  //uint8_t debug[] =  {0x56,0x45,0x43,0x54,0x30,0x52,0x56,0x45,0x48,0x31,0x43,0x4C,0x45,0x30,0x30,0x30,0x31};
//  uint8_t VIN[DOIP_VIN_SIZE] = {0x0};
	//printf("diag_app_handle_parse_veh_id_enterd\n");
  //printf("received data is \n");
  //for(int i=0; i< ctx->current_data_size;i++)
  {
    //printf("%x ",ctx->data_buf[i]);
  }
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  size_t mem_len = DOIP_VIN_SIZE;
  uint8_t *temp= ctx->data_buf;
  uint32_t length = 0;
 //printf("\n ctx->current_data_size is %d\n",ctx->current_data_size);
 
  if (ctx->current_data_size < DIAG_HEADER_SIZE)
    return diag_app_setup_veh_id_rx(ctx);
   proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
 //printf("ctx->doip_header.version is %x\n",ctx->doip_header.version);
  if (ctx->doip_header.version != DOIP_VERSION)
      return diag_app_setup_veh_id_rx(ctx);
  proto_pullU8(&temp, &temp_len,&ctx->doip_header.inverse_version);
 //printf("ctx->doip_header.inverse_version is %x & invert version is %x\n",ctx->doip_header.inverse_version,((uint8_t)(~DOIP_VERSION)));
  if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
      return diag_app_setup_veh_id_rx(ctx);
  proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
 //printf("ctx->doip_header.type is %x\n",ctx->doip_header.type);
  if (ctx->doip_header.type != DOIP_VEHICLE_ANNOUNCEMENT_RESP_TYPE)
	   return diag_app_setup_veh_id_rx(ctx);
 proto_pullU32(&temp, &temp_len, &ctx->doip_header.length);
 //printf("ctx->doip_header.length .....is %x\n",ctx->doip_header.length);
if(ctx->doip_header.length < DIAG_HEADER_SIZE)
	return diag_app_setup_veh_id_rx(ctx);
  proto_pullMem(&temp, &temp_len,(uint8_t *) &ctx->veh_ann_res_payload.vin, &mem_len);
 //printf("ctx->veh_ann_res_payload.vin is & mem len is %d\n",mem_len);
  for(int i =0; i< mem_len;i++)
 {
	if(ctx->veh_ann_res_payload.vin[i] != VIN[i])
		 return diag_app_setup_veh_id_rx(ctx);
 	   //printf("%x ",ctx->veh_ann_res_payload.vin[i]);
  }
    
  proto_pullU16(&temp, &temp_len,&ctx->srv_diag_addr);    
 //printf("\n ctx->srv_diag_addr is %x &  ctx->conn_data.u16dst_pdu_id is %x\n",ctx->srv_diag_addr, ctx->conn_data.u16dst_pdu_id);   
  if(ctx->srv_diag_addr != ctx->conn_data.u16dst_pdu_id)
	  return diag_app_setup_veh_id_rx(ctx);  
   ctx->servaddr_valid = true;
   //printf("diag_app_handle_parse_veh_id_completed\n");
}


/**************************************************************************************
 * @Function:
 * @Brief:
 * @
 * @return:
 *
 **************************************************************************************/

void diag_app_handle_parse_routing_response(diag_app_ctx_t *ctx)
{
	//printf("diag_app_handle_parse_routing_response_entered\n");
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  uint8_t *temp= ctx->data_buf;
  //printf("ctx->current_data_size is %d\n",ctx->current_data_size);

  proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
  //printf("ctx->doip_header.version is %x\n",ctx->doip_header.version);
  if (ctx->doip_header.version != DOIP_VERSION)
      return diag_app_setup_veh_id_rx(ctx);
  proto_pullU8(&temp, &temp_len,&ctx->doip_header.inverse_version);
  //printf("ctx->doip_header.inverse_version is %x & invert version is %x\n",ctx->doip_header.inverse_version,((uint8_t)(~DOIP_VERSION)));
  if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
     return diag_app_setup_veh_id_rx(ctx);
  proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
  //printf("ctx->doip_header.type is %x\n",ctx->doip_header.type);
  if (ctx->doip_header.type != DOIP_ROUTING_ACTIVATION_RESP_TYPE)
        return diag_app_write_fail(ctx, diag_fail_unexpected);
        ctx->current_data_size = 0;
diag_app_write_pass(ctx, diag_app_data_none);
}
/**************************************************************************************
 * @Function:
 * @Brief:
 * @
 * @return:
 *
 **************************************************************************************/

void diag_app_handle_parse_uds_ack(diag_app_ctx_t *ctx)
{
   ctx->start_ind =0;
	//printf("diag_app_handle_parse_uds_ack_entered\n");
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  uint8_t *temp= ctx->data_buf;
  //printf("ctx->current_data_size is %d\n",ctx->current_data_size);
 #if 0
  printf("diag_app_handle_parse_uds_ack rcv data is ");
  for( int i = 0; i < ctx->current_data_size ;i++)
  {
    printf("%x ", ctx->data_buf[i]);
  }
  #endif
 
  switch (ctx->uds_type)
  {
    case DoIP:
    {
      ctx->start_ind += DIAG_HEADER_SIZE + DIAG_PDU_ID_SIZE ;//src &dst Pdu id
      proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
      //printf("ctx->doip_header.version is %x\n",ctx->doip_header.version);
      if (ctx->doip_header.version != DOIP_VERSION)
          return diag_app_write_fail(ctx, diag_fail_mangled);
      proto_pullU8(&temp, &temp_len,&ctx->doip_header.inverse_version);
      //printf("ctx->doip_header.inverse_version is %x & invert version is %x\n",ctx->doip_header.inverse_version,((uint8_t)(~DOIP_VERSION)));
      if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
            return diag_app_write_fail(ctx, diag_fail_mangled);
      proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
      //printf("ctx->doip_header.type is %x\n",ctx->doip_header.type);
      switch(ctx->doip_header.type)
      {
        case DOIP_DIAGNOSTIC_MESSAGE_ACK_TYPE:
        {
          return diag_app_push_state(ctx, diag_app_post_uds_tx);
          break;
        }
          case DOIP_DIAGNOSTIC_MESSAGE_TYPE:
        {
        //  printf("entered uds_response \n");

          // -ve response
          if(ctx->data_buf[DIAG_HEADER_SIZE+DIAG_PDU_ID_SIZE] == DIAG_UDS_NEGATIVE_RESPONSE_SERVICE) 
          {
            // -ve reponse but not for requested service , maybe delayed resposnse
            if(ctx->data_buf[DIAG_HEADER_SIZE+DIAG_PDU_ID_SIZE+1]!= Prev_service)
            {
			        printf("DOIP -ve reponse but not for requested service , maybe delayed resposnse \n");
              return diag_app_push_state(ctx, diag_app_post_uds_tx);
            }
            // -ve reponse for requested service 
            else if(ctx->data_buf[DIAG_HEADER_SIZE+DIAG_PDU_ID_SIZE+1]== Prev_service)
            {
				      printf(" DOIP -ve reponse for requested service \n");
              //-ve response with NRC pending
              if(ctx->data_buf[DIAG_HEADER_SIZE+DIAG_PDU_ID_SIZE+2]== 0x78)
              {
				        printf("DOIP -ve response with NRC pending \n");
                return diag_app_push_state(ctx, diag_app_post_uds_tx);
              }
              //-ve response 
              else
              {
			          //printf("DOIP -ve response \n");
                diag_app_step(ctx);
                diag_app_write_pass(ctx, diag_app_data_none);
              }
            }
          }
          // +ve reponse but not for requested service , maybe delayed resposnse
          else if(ctx->data_buf[DIAG_HEADER_SIZE+DIAG_PDU_ID_SIZE] !=Prev_service + 0x40 )
          {
            //printf(" Doip +ve reponse but not for requested service , maybe delayed resposnse \n");
            return diag_app_push_state(ctx, diag_app_post_uds_tx);
          }
          /// +ve response
          else if(ctx->data_buf[DIAG_HEADER_SIZE+DIAG_PDU_ID_SIZE] ==Prev_service + 0x40 ) 
          {
		     //printf("DOIP +ve response \n");
             diag_app_step(ctx);
            diag_app_write_pass(ctx, diag_app_data_none);
          }
          else
          {

          }
        break;
        }
        case DOIP_DIAGNOSTIC_MESSAGE_NACK_TYPE:
        {
          //printf("entered DOIP_DIAGNOSTIC_MESSAGE_NACK_TYPE \n");
          //	prev_parse_NACK = true;
            return diag_app_push_state(ctx, diag_app_post_uds_tx);
          #if 0
          ctx->data_buf = ctx->prev_data_buf;
          ctx->current_data_size = ctx->prev_data_size;
          for( int i = 0; i < ctx->current_data_size ;i++)
            {
              printf("%x ", ctx->data_buf[i]);
            }
          diag_app_push_state(ctx, diag_app_post_uds_tx);
          return diag_app_push_state(ctx, diag_app_tcp_tx);
          #endif
          break;
        }
        default:
        break;
      }
      break;
    }
    case DoSoAd:
    {
      ctx->start_ind += DIAG_HEADER_SIZE ;//src &dst Pdu id
           // -ve response
          if(ctx->data_buf[DIAG_HEADER_SIZE] == DIAG_UDS_NEGATIVE_RESPONSE_SERVICE) 
          {
            // -ve reponse but not for requested service , maybe delayed resposnse
            if(ctx->data_buf[DIAG_HEADER_SIZE+1]!= Prev_service)
            {
              printf("DoSoAd -ve reponse but not for requested service , maybe delayed resposnse \n");
              return diag_app_push_state(ctx, diag_app_post_uds_tx);
            }
            // -ve reponse for requested service 
            else if(ctx->data_buf[DIAG_HEADER_SIZE+1]== Prev_service)
            {
              printf(" DoSoAd -ve reponse for requested service \n");
              //-ve response with NRC pending
              if(ctx->data_buf[DIAG_HEADER_SIZE+2]== 0x78)
              {
                printf("DoSoAd -ve response with NRC pending \n");
                return diag_app_push_state(ctx, diag_app_post_uds_tx);
              }
              //-ve response 
              else
              {
                 printf("DoSoAd -ve response \n");
                diag_app_step(ctx);
                diag_app_write_pass(ctx, diag_app_data_none);
              }
            }
          }
          // +ve reponse but not for requested service , maybe delayed resposnse
          else if(ctx->data_buf[DIAG_HEADER_SIZE] !=Prev_service + 0x40 )
          {
            //printf(" dosoad +ve reponse but not for requested service , maybe delayed resposnse \n");
            return diag_app_push_state(ctx, diag_app_post_uds_tx);
          }
          /// +ve response
          else if(ctx->data_buf[DIAG_HEADER_SIZE] ==Prev_service + 0x40 ) 
          {
           // printf("Dosoad +ve response \n");
             diag_app_step(ctx);
            diag_app_write_pass(ctx, diag_app_data_none);
          }
          else
          {

          }
      break;
    }
    default:
    break;
  } 
}

/**************************************************************************************
 * @Function:
 * @Brief:
 * @
 * @return:
 *
 **************************************************************************************/

void diag_app_handle_parse_uds_response(diag_app_ctx_t *ctx)
{
	//printf("diag_app_handle_parse_uds_response_entered\n");
  uint8_t *temp_buf = &(ctx->data_buf[ctx->current_data_size]);
  size_t temp_len = ctx->data_limit - ctx->current_data_size;
  uint8_t *temp= ctx->data_buf;
 // printf("ctx->current_data_size is %d\n",ctx->current_data_size);
#if 0
  printf("diag_app_handle_parse_uds_ack rcv data is ");
  for( int i = 0; i < ctx->current_data_size ;i++)
  {
    printf("%x ", ctx->data_buf[i]);
  }
  #endif
  proto_pullU8(&temp, &temp_len, &ctx->doip_header.version);
 // printf("ctx->doip_header.version is %x\n",ctx->doip_header.version);
  if (ctx->doip_header.version != DOIP_VERSION)
      return diag_app_write_fail(ctx, diag_fail_mangled);
  proto_pullU8(&temp, &temp_len,&ctx->doip_header.inverse_version);
  // printf("ctx->doip_header.inverse_version is %x & invert version is %x\n",ctx->doip_header.inverse_version,((uint8_t)(~DOIP_VERSION)));
  if(ctx->doip_header.inverse_version != ((uint8_t)~DOIP_VERSION))
     return diag_app_write_fail(ctx, diag_fail_mangled);
  proto_pullU16(&temp, &temp_len, &ctx->doip_header.type);
   // printf("ctx->doip_header.type is %x\n",ctx->doip_header.type);
  if (ctx->doip_header.type != DOIP_DIAGNOSTIC_MESSAGE_TYPE)
       return diag_app_write_fail(ctx, diag_fail_mangled);
    diag_app_step(ctx);
    diag_app_write_pass(ctx, diag_app_data_none);
}
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_post_veh_id_req (diag_app_ctx_t *ctx)
{
  //printf("diag_app_handle_post_veh_id_req\n");
  diag_app_step(ctx);
  diag_app_setup_connect(ctx);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_tcp_connect_wait(diag_app_ctx_t *ctx)
{
   
  struct sockaddr_in peer;
  int error ;
  socklen_t len = sizeof(error);

  if (getsockopt(ctx->tcp_sock, SOL_SOCKET, SO_ERROR, &error, &len) < 0)
  {
    printf("diag_app_handle_tcp_connect wait - getsockopt\n");
    return diag_app_write_fail(ctx, diag_fail_syscall);
  }
  if (error != 0)
  {
   // printf("diag_app_handle_tcp_connect_wait error %d\n",error);
    errno = error;
    return diag_app_write_fail(ctx, diag_fail_syscall);
  }
 
  len = sizeof(peer);
  if (getpeername(ctx->tcp_sock,(struct sockaddr *)&peer, &len) < 0)
  {
    //  printf("diag_app_handle_tcp_connect_wait getpeername \n");
   //if (errno == ENOTCONN)
   if(errno > 0)
   {
       // perror("diag_app_handle_tcp_connect_wait ");
      // keep waiting for connection

      return diag_app_push_state(ctx, diag_app_tcp_connect_wait);
    }
    else
    {
      // perror("diag_app_handle_tcp_connect_wait else: ");       
      //return diag_app_write_fail(ctx, diag_fail_syscall);
    }

      
  }
  ctx->tcp_sock_connected = true;

  //printf("diag_app_handle_tcp_connect_wait ctx->tcp_sock_connected = true\n");

}

/**************************************************************************************
 * @Function:
 * @Brief:
 * @
 * @return:
 *
 **************************************************************************************/

void diag_app_handle_post_tcp_connect(diag_app_ctx_t *ctx)
{
	//printf("diag_app_handle_post_tcp_connect_entered\n");
    // setup routing request command
    uint8_t *temp = ctx->data_buf;
    uint32_t payloadlength = 0x00000007;
    uint32_t reserved = 0x00000000;
    uint8_t activation_type =0x00;
    proto_stuffU8(&temp,DOIP_VERSION);
    proto_stuffU8(&temp,(uint8_t)~DOIP_VERSION);
    proto_stuffU16(&temp,DOIP_ROUTING_ACTIVATION_REQ_TYPE);
    proto_stuffU32(&temp,payloadlength);
    proto_stuffU16(&temp,ctx->conn_data.u16src_pdu_id);
    proto_stuffU8(&temp,activation_type);
    proto_stuffU32(&temp,reserved);
    ctx->current_data_size = temp - ctx->data_buf;
    ctx->data_sent = 0;
    diag_app_push_state(ctx, diag_app_post_routing_request);
    diag_app_push_state(ctx, diag_app_tcp_tx);
    diag_app_step(ctx);
}

/**************************************************************************************
 * @Function:
 * @Brief:
 * @
 * @return:
 *
 **************************************************************************************/
void diag_app_handle_post_routing_request(diag_app_ctx_t *ctx)
{
    ctx->current_data_size = 0;
    diag_app_push_state(ctx, diag_app_parse_routing_response);
    diag_app_push_state(ctx, diag_app_tcp_rx);
    diag_app_step(ctx);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_tcp_connect(diag_app_ctx_t *ctx)
{
  //printf("tcp connect entered\n");
  socklen_t len = sizeof(ctx->servaddr);
  //printf("server address is %s & length is %d \n",inet_ntoa(ctx->servaddr.sin_addr),len);
  if (connect(ctx->tcp_sock, (const struct sockaddr *) &(ctx->servaddr), len) < 0)
  { 
    //if (errno == EINPROGRESS)
    if(errno > 0)
    {
      //perror("diag_app_handle_tcp_connect: ");
      // wait for connection
      return diag_app_push_state(ctx, diag_app_tcp_connect_wait);
    }
    //else
    {
      // perror("diag_app_handle_tcp_connect else : ");
      //return diag_app_write_fail(ctx, diag_fail_syscall);
    }
     
  }
  ctx->tcp_sock_connected = true;

  //printf("diag_app_handle_tcp_connect tcp_sock_connected true \n");
  diag_app_write_pass(ctx, diag_app_data_none);

}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
bool diag_app_init_can(diag_app_ctx_t *ctx)
{
  //printf("diag_app_init_can \n");
  diag_app_step(ctx);  // init socket
  char u8_str[10];
  snprintf(u8_str,sizeof(u8_str),"can%d",ctx->can_data.u8_interface_no);
  if(ctx->can_sock == 0)
  {
    ctx->can_sock = init_can_fd_socket(u8_str);
    if ( ctx->can_sock < 0) 
    {
      fprintf(stderr, "Error initializing DIAG CAN socket for %s\n", u8_str);
      return false;
    }
  }
  return true;
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
bool diag_app_init_DoSoAd(diag_app_ctx_t *ctx)
{  
  //printf("diag_app_init_DoSOAD \n");
  if (!diag_app_init_tcp(ctx)) return false;        
  return true;
}

/**************************************************************************************/
bool diag_app_init_Doip(diag_app_ctx_t *ctx)
{  
  //printf("diag_app_init_doip \n");
  if (!diag_app_init_udp(ctx))
  {
    //printf("diag_app_init_udp_completed\n");
    return false;
  } 
  if (!diag_app_init_tcp(ctx)) return false;        
  return true;
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_start(diag_app_ctx_t *ctx)
{
  //printf("diag_app_start \n");  

  diag_app_step(ctx); 
  switch(ctx->uds_type)
  {
    case DoIP:
      {    
        if (!diag_app_init_Doip(ctx))  return; // init will write_fail            
        diag_app_push_state(ctx, diag_app_post_veh_id_req);
        diag_app_setup_veh_id_req(ctx);
        break;
      }

    case DoSoAd:
      {
        if (!diag_app_init_DoSoAd(ctx)) return;
           diag_app_push_state(ctx, diag_app_tcp_connect);
        break;
      }

    case DoCAN:
      {
        if (!diag_app_init_can(ctx)) return;
        break;
      }
    default:
      break;
  }
}


/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_get_pass(diag_app_ctx_t *ctx, diag_app_data_t *data)
{
  memcpy(data, &ctx->data, sizeof(diag_app_data_t));
  //diag_app_reset(ctx);
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_get_fail(diag_app_ctx_t *ctx, diag_app_failure_t *fail)
{
  memcpy(fail, &ctx->failure, sizeof(diag_app_failure_t));
  //diag_app_reset(ctx);
}

/**************************************************************************************
 * @Function:	diag_print_result
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_print_result(diag_app_ctx_t *ctx, diag_app_result_t r)
{
  //printf("diag_print_result \n");
  diag_app_failure_t fail_buf;
  diag_app_data_t data_buf;
  if (r == diag_result_pass)
  {
    diag_app_get_pass(ctx, &data_buf);
    // TODO: print out more detail
    printf("pass\n");
  }
  else if (r == diag_result_fail)
  {
    diag_app_get_fail(ctx, &fail_buf);
    printf("fail at %d: %d (%d)\n",	fail_buf.failed_step, fail_buf.type, fail_buf.err);
    if (fail_buf.type == diag_fail_syscall)
      printf("  errno: %s\n", strerror(fail_buf.err));
  }
  else
  {
    //printf("Unexpected: %d\n", r);
  }
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
diag_app_result_t diag_app_sync(diag_app_ctx_t *ctx)
{
  // printf("diag_app_sync current state is %d \n",ctx->state_stack[ctx->state_top]);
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
      if (ctx->data.type != diag_app_data_none)
        return diag_result_pass;
      if (ctx->failure.type != diag_fail_none)
        return diag_result_fail;
      return diag_result_idle;
    default:
      diag_app_write_fail(ctx, diag_fail_internal);
      return diag_result_fail;
  }

  if (ctx->last_op_step_timestamp > 0)
  {
    uint64_t delta = diag_app_timestamp(ctx) - ctx->last_op_step_timestamp;
    if (delta > ctx->timeout_ns)
    {
      //printf("delta time is %ld \n",delta);
      diag_app_write_fail(ctx, diag_fail_timeout);
      return diag_result_fail;
    }
  }

  return diag_result_wait;
}

/**************************************************************************************
 * @Function:	diag_rsp_wait
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_rsp_wait(diag_app_ctx_t *ctx)
{
  diag_app_result_t r = diag_result_wait;
  while (r == diag_result_wait)
    r = diag_app_sync(ctx);
  diag_print_result(ctx, r);
}

/**************************************************************************************
 * @Function:	diag_init
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_init(diag_app_ctx_t *ctx)
{
  ctx->timeout_ns = DIAG_CONN_TIMEOUT;
  ctx->data_buf = diag_res_buf;
  ctx->data_limit = RESULT_BUF_SIZE;

  diag_app_start(ctx);

  //diag_rsp_wait(&diag_ctx);

}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_tcp_rx(diag_app_ctx_t *ctx)
{
  // printf("diag_app_handle_tcp_rx \n");
  uint8_t *data;
  size_t torecv = DIAG_HEADER_SIZE;
  bool gotheader = false;
  // printf("diag_app_handle_tcp_rx diag_header_size is %d & datalimit is %d & current data size is %d \n",torecv,ctx->data_limit,ctx->current_data_size);
  if (ctx->current_data_size >= DIAG_HEADER_SIZE)
  {
//    printf("diag_app_handle_tcp_rx current_data_size >= diag_HEADER_SIZE \n");
    gotheader = true;
    uint32_t temp;
    size_t temp_len = 4;
    data = &(ctx->data_buf[4]);
    proto_pullU32(&data, &temp_len, &temp);
    torecv += temp;
  }
  if (torecv > ctx->data_limit)
  {
    //printf("diag_app_handle_tcp_rx torecv > ctx->data_limit \n");
    return diag_app_write_fail(ctx, diag_fail_overrun);
  }
  data = &(ctx->data_buf[ctx->current_data_size]);
  torecv -= ctx->current_data_size;
  ssize_t n = recv(ctx->tcp_sock, data, torecv, 0);
  if (n < 0)
  {
  //    printf("diag_app_handle_tcp_rx n < 0 \n");
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
//       printf("diag_app_handle_tcp_rx (errno == EAGAIN) || (errno == EWOULDBLOCK) \n");
      // try again if the socket is busy
      return diag_app_push_state(ctx, diag_app_tcp_rx);
    }
    else
    {
       // printf("diag_app_handle_tcp_rx (errno == EAGAIN) || (errno == EWOULDBLOCK) else \n");
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }
  ctx->current_data_size += n;
  #if 0
  printf("diag_app_handle_tcp_rx rcv data is ");
  for( int i = 0; i < ctx->current_data_size ;i++)
  {
    printf("%x ", ctx->data_buf[i]);
  }
  #endif
  if (n < torecv || !gotheader)
  {
    // printf("diag_app_handle_tcp_rx n < torecv || !gotheader \n");
    return diag_app_push_state(ctx, diag_app_tcp_rx);
  }
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_post_uds_tx(diag_app_ctx_t *ctx)
{
  //printf("diag_app_handle_post_uds_tx \n");
  ctx->current_data_size = 0;  
  switch (ctx->uds_type)
  {
    case DoSoAd:
    case DoIP:
    {
      //diag_app_push_state(ctx, diag_app_parse_uds_response);
      diag_app_push_state(ctx, diag_app_parse_uds_ack);
      diag_app_push_state(ctx, diag_app_tcp_rx);
      break;
    }
    case DoCAN:
    {
      diag_app_push_state(ctx, diag_app_can_rx);
      diag_app_step(ctx);
      break;
    }
    default:
    break;
  }
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_tcp_tx(diag_app_ctx_t *ctx)
{

  if (!ctx->tcp_sock_connected)
    return diag_app_write_fail(ctx, diag_fail_syscall);
  
  uint8_t *data = &(ctx->data_buf[ctx->data_sent]);
  size_t tosend = ctx->current_data_size - ctx->data_sent;
   //printf("data to send is ");
   //for (int i =0; i< tosend ;i++)
   {
	   //printf("%x ",data[i]);
   }
  // printf("\n server address is %s & length is %d \n",inet_ntoa(ctx->servaddr.sin_addr),sizeof(ctx->servaddr) );
  ssize_t n = send(ctx->tcp_sock, data, tosend, 0);
  // printf("diag_app_handle_tcp_tx errno is %s\n",strerror(errno));
  if (n < 0)
  {
    //  printf("\n diag_app_handle_tcp_tx n < 0 \n");
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      // try again if the socket is busy
      //  printf("diag_app_handle_tcp_tx (errno == EAGAIN) || (errno == EWOULDBLOCK) \n");
      return diag_app_push_state(ctx, diag_app_tcp_tx);
    }
    else
    {
       // printf("diag_app_handle_tcp_tx (errno == EAGAIN) || (errno == EWOULDBLOCK) else \n");
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }
 // printf("diag_app_handle_tcp_tx sucesss \n");
  ctx->data_sent += n;
  //printf("current data size is %d & data sent is %d \n",ctx->current_data_size,ctx->data_sent);
  if (ctx->data_sent < ctx->current_data_size)
  {
   // printf("diag_app_handle_tcp_tx (ctx->data_sent < ctx->current_data_size) \n");
    return diag_app_push_state(ctx, diag_app_tcp_tx);
  }
}
#if 0
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_send_uds(diag_app_ctx_t *ctx, diag_DiagnosticMessage_t *msg)
{
  //printf("diag_app_send_uds \n");
  if (diag_app_busy(ctx)) return;
  diag_app_setup_send_uds(ctx, msg);
}
#endif
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_can_rx(diag_app_ctx_t *ctx)
{    
  //printf("diag_app_handle_can_rx \n");
  uint8_t *data;
  size_t torecv = CAN_DIAG_HEADER_SIZE;
  bool gotheader = false;
  // printf("diag_app_handle_can_rx diag_header_size is %d & datalimit is %d & current data size is %d \n",torecv,ctx->data_limit,ctx->current_data_size);
  if (ctx->current_data_size >= CAN_DIAG_HEADER_SIZE)
  {
    printf("diag_app_handle_can_rx current_data_size >= CAN_DIAG_HEADER_SIZE \n");
    gotheader = true;
    uint32_t temp;
    size_t temp_len = DIAG_PDU_ID_SIZE;
    data = &(ctx->data_buf[DIAG_PDU_ID_SIZE]);
    proto_pullU32(&data, &temp_len, &temp);
    torecv += temp;
  }
  if (torecv > ctx->data_limit)
  {
    printf("diag_app_handle_can_rx torecv > ctx->data_limit \n");
    return diag_app_write_fail(ctx, diag_fail_overrun);
  }
  data = &(ctx->data_buf[ctx->current_data_size]);
  torecv -= ctx->current_data_size;
  ssize_t n = recv(ctx->can_sock, data, torecv, 0);
  for(int i =0; i< n;i++)
  {
    printf(" %X",data[i]);
  }
  if (n < 0)
  {
    printf("diag_app_handle_can_rx n < 0 \n");
    if ((errno == EAGAIN) || (errno == EWOULDBLOCK))
    {
      printf("diag_app_handle_tcp_rx (errno == EAGAIN) || (errno == EWOULDBLOCK) \n");
      // try again if the socket is busy
      return diag_app_push_state(ctx, diag_app_can_rx);
    }
    else
    {
      //  printf("diag_app_handle_can_rx (errno == EAGAIN) || (errno == EWOULDBLOCK) else \n");
      return diag_app_write_fail(ctx, diag_fail_syscall);
    }
  }
  ctx->current_data_size += n;
  if (n < torecv || !gotheader)
  {
    // printf("diag_app_handle_can_rx n < torecv || !gotheader \n");
    return diag_app_push_state(ctx, diag_app_can_rx);
  }
}

/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_handle_can_tx(diag_app_ctx_t *ctx)
{   
    struct canfd_frame diag_fd_frame;
    memcpy(&(diag_fd_frame.data[0]), &(ctx->data_buf[0]), diag_fd_frame.len );
    int status = write(ctx->can_sock,&diag_fd_frame, sizeof(struct canfd_frame));
    //printf("diag write frame on %s: can_id=0x%X, data_length=%d & status is %d\n", \
       ctx->can_data.u8_interface_no, diag_fd_frame.can_id, diag_fd_frame.len,status);	
}
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_send_uds_GF(diag_app_ctx_t *ctx,uint8_t *data,uint16_t payload_length)
{
  uint8_t *temp = ctx->data_buf;
  ctx->data_sent = 0;    
//  printf("diag_app_send_uds_GF entered \n");
  switch(ctx->uds_type)
  {
  case DoSoAd:
  {
    //printf("diag_app_send_uds_GF src_pdu_id %d & %d \n",ctx->conn_data.u16src_pdu_id,ctx->conn_data.u16dst_pdu_id);
    proto_stuffU16(&temp, ctx->conn_data.u16src_pdu_id);
    proto_stuffU16(&temp, ctx->conn_data.u16dst_pdu_id);
    proto_stuffU32(&temp,payload_length);
    proto_stuffMem(&temp,data,payload_length);	
    ctx->current_data_size = (temp - ctx->data_buf);
    ctx->prev_data_buf = ctx->data_buf;
    ctx->prev_data_size = ctx->current_data_size;
 //   printf("current buf size is %d \n",ctx->current_data_size);		
    diag_app_push_state(ctx, diag_app_post_uds_tx);
    diag_app_push_state(ctx, diag_app_tcp_tx);		
    break;
  }
  case DoIP:
  {
    proto_stuffU8(&temp,DOIP_VERSION);
    proto_stuffU8(&temp,(uint8_t)~DOIP_VERSION);
    proto_stuffU16(&temp,DOIP_DIAGNOSTIC_MESSAGE_TYPE);
    proto_stuffU32(&temp,(payload_length + DIAG_PDU_ID_SIZE));//adding src pdu and dst pdu in payload length
    proto_stuffU16(&temp, ctx->conn_data.u16src_pdu_id);
    proto_stuffU16(&temp, ctx->conn_data.u16dst_pdu_id);
     proto_stuffMem(&temp,data,payload_length );
     ctx->current_data_size = (temp - ctx->data_buf);
    //printf("current buf size is %d \n",ctx->current_data_size);
    diag_app_push_state(ctx, diag_app_post_uds_tx);
    diag_app_push_state(ctx, diag_app_tcp_tx);					      
    break;
  }
 case DoCAN:
  {
    //update to dut_CAN Struct;
    proto_stuffU8(&temp,ctx->can_data.u8_pci);
    proto_stuffU16(&temp, ctx->can_data.u32_diag_req_id);
    proto_stuffU32(&temp,payload_length);
    proto_stuffMem(&temp,data,payload_length);
    ctx->current_data_size = (temp - ctx->data_buf);
    diag_app_push_state(ctx, diag_app_can_tx);
    break;
  }
  default:
  break;
  }
  diag_app_step(ctx);
}
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void *send_tester_present(void *arg) 
{
    uint8_t tester_present_request[] = {0x3E, 0x00};
    diag_app_ctx_t *ctx = (diag_app_ctx_t *) (arg);
    while (1) 
    {
        pthread_mutex_lock(&lock);
        while (!ctx->tester_present_active) 
        {
            pthread_cond_wait(&cond, &lock);
        }
        diag_ctx.current_data_size = 0;
        diag_app_send_uds_GF(ctx,tester_present_request,2);
        diag_rsp_wait(ctx);

        pthread_mutex_unlock(&lock);

        //printf("Tester Present request sent\n");
        sleep(TESTER_PRESENT_INTERVAL);
    }

    return NULL;
}
/**************************************************************************************
 * @Function:	
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_close(diag_app_ctx_t *ctx)
{
    // takes advantage of the non-overwrite feature of the write result funcs
  // to still perform the close steps while recording only the first failure

  if(ctx->tester_present_active)
    ctx->tester_present_active = false;
  diag_app_step(ctx);  // shutdown tcp socket
  if (ctx->tcp_sock >= 0)
    if (shutdown(ctx->tcp_sock, SHUT_RDWR) < 0)
      diag_app_write_fail(ctx, diag_fail_syscall);

  diag_app_step(ctx);  // close tcp socket
  if (ctx->tcp_sock >= 0)
    if (close(ctx->tcp_sock) < 0)
      diag_app_write_fail(ctx, diag_fail_syscall);
  ctx->tcp_sock = -1;
  ctx->tcp_sock_connected = false;
  
  diag_app_write_pass(ctx, diag_app_data_empty);
}

/**************************************************************************************
 * @Function:	diag_TokenHdlr_SaveDiagInfo Token 9
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_TokenHdlr_SaveDiagInfo(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
  uint16_t u16_LocalBuffCnt = 0, u16_ParcerLen = 0, u16_DataLen = 0,templocalcnt = 0;
  ResultFormat_Length st_TestData;
  uint8_t u8_soc_num, channel_no,uds_type,pro_type;

#if (CURRENT_ZU == ZU_BASE)
  //printf("diag_TokenHdlr_SaveDiagInfo CURRENT_ZU == ZU_BASE \n");
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
#else
  printf("diag_TokenHdlr_SaveDiagInfo CURRENT_ZU == ZU_BASE else case \n");
  //Get Result Buffer
  uint8_t* u8_TempResultBuff = TokenHdlr_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = TokenHdlr_GetTestResultBuff_Index();
#endif

  *u16_SDC_RAMBufIndex += 2;
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
  {
    ++u16_DataLen;
    u16_LocalBuffCnt++;
  }
  //printf("diag_TokenHdlr_SaveDiagInfo that character 1 %c and len %d\n",u8_TokenBuffer[*u16_SDC_RAMBufIndex],u16_DataLen);
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  diag_ctx.channel_no = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  u16_LocalBuffCnt++;
  //printf("diag_TokenHdlr_SaveDiagInfo channel_no is %d \n",diag_ctx.channel_no);
  if(diag_ctx.channel_no <= DIAG_BASE_CHANNEL)
    u8_soc_num = 1;
  else if (diag_ctx.channel_no > DIAG_BASE_CHANNEL && diag_ctx.channel_no <= DIAG_MID_CHANNEL)
    u8_soc_num = 2;
  else
    u8_soc_num = 3;
  //printf("diag_TokenHdlr_SaveDiagInfo u8_soc_num is %d \n",u8_soc_num);

  diag_ctx.uds_type = (diag_uds_type_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  u16_LocalBuffCnt++;
  //printf("diag_TokenHdlr_SaveDiagInfo uds_type is %d \n", diag_ctx.uds_type);

  if( diag_ctx.uds_type != DoCAN)
  {				 
    diag_ctx.conn_data.u8isServer = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u8isServer is %x\n",diag_ctx.conn_data.u8isServer);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u32cli_ip = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u32cli_ip is %x\n",diag_ctx.conn_data.u32cli_ip);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16cli_port = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u16cli_port is %x\n",diag_ctx.conn_data.u16cli_port);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u32srv_ip = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u32srv_ip is %x\n",diag_ctx.conn_data.u32srv_ip);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16srv_port = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u16srv_port is %x\n",diag_ctx.conn_data.u16srv_port);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16src_pdu_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u16src_pdu_id is %x\n",diag_ctx.conn_data.u16src_pdu_id);
    u16_LocalBuffCnt++;
    diag_ctx.conn_data.u16dst_pdu_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u16dst_pdu_id is %x\n",diag_ctx.conn_data.u16dst_pdu_id);
    u16_LocalBuffCnt++;  
    diag_ctx.conn_data.u8is_vlan_tag = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    //printf("u8is_vlan_tag is %x\n",diag_ctx.conn_data.u8is_vlan_tag);
    if ( diag_ctx.conn_data.u8is_vlan_tag == 1)
    {
      u16_LocalBuffCnt++;  
      diag_ctx.conn_data.u16vlan_id = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
      //printf("u16vlan_id is %x\n",diag_ctx.conn_data.u16vlan_id);
      u16_LocalBuffCnt++;  
      diag_ctx.conn_data.u8vlan_prio = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
      //printf("u8vlan_prio is %x\n",diag_ctx.conn_data.u8vlan_prio);
      //u16_LocalBuffCnt++;     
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
    //u16_LocalBuffCnt++;
  }

  // Check for buffer indexes and confirm the data copy
  if(((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt) && ((u8_soc_num >= ZU_BASE) && (u8_soc_num <= ZU_HIGH)))
  {
    // printf("diag_TokenHdlr_SaveDiagInfo (*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt) && ((u8_soc_num >= ZU_BASE) && (u8_soc_num <= ZU_HIGH) \n");
    *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
    //printf("diag_TokenHdlr_SaveDiagInfo power_cycle_diag is %d & CANWAKEUP is %d\n",power_cycle_diag,b_StartCanWakeupFrames);
    //printf("diag_TokenHdlr_SaveDiagInfo tcpsock is %d\n",diag_ctx.tcp_sock_connected);
    
  if((power_cycle_diag == true) && (b_StartCanWakeupFrames == true))
  {
    int no_of_retry_connect = 0;
    while (diag_ctx.tcp_sock_connected == false && no_of_retry_connect < CONNECT_MAX_RETRY)
    {
      diag_app_close(&diag_ctx);
      diag_init(&diag_ctx);
      diag_rsp_wait(&diag_ctx);
      if(first_cycle == 0)
      {
      //  diag_app_tester_present_init();
        first_cycle =1;
      }
      no_of_retry_connect++;
      //printf("Diag_Connect retry no. is %d\n",no_of_retry_connect);      
    }  
   
  }
   
    printf("fail type is %d , fail err is %d, fail step is %d\n",diag_ctx.failure.type,diag_ctx.failure.err,diag_ctx.failure.failed_step); 
    if(diag_ctx.failure.type == diag_fail_none)
    {
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0) )
      //printf("diag_TokenHdlr_SaveDiagInfo CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0) \n");
      SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0);
#else
      printf("diag_TokenHdlr_SaveDiagInfo CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0) else \n");
      TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 0);
#endif
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

#if CURRENT_ZU == ZU_BASE
      //	SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
#else
      //TokenHdlr_UpdateResultsBuffer();
      //	TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif  
    }
    else
    { 
      printf("fail data is %d \n",diag_ctx.failure.err); 
      SDCard_SetTestFormatAndDataLength(ECU_NEGATIVERESPONSE,&st_TestData,2);
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = DIAG_UDS_NEGATIVE_RESPONSE_SERVICE;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = diag_ctx.failure.type;
    }
   

  }
  else
  {
    //printf("entered diag INIT else \n");
    *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
    SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
#else
    TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
#endif
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
    u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_CONFIG_UPDATE_FAIL;

#if CURRENT_ZU == ZU_BASE
    


#else
    //	TokenHdlr_UpdateResultsBuffer();
    //	TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
  }

  diag_app_reset(&diag_ctx);
  SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
  //diag_tcp_con = true;
}
/**************************************************************************************
 * @Function:	diag_app_tester_present_init 
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_tester_present_init(void)
{
   if (pthread_mutex_init(&lock, NULL) != 0) 
            perror("Mutex init failed");
        if (pthread_cond_init(&cond, NULL) != 0) 
            perror("Cond init failed");
        if (pthread_create(&tester_present_thread, NULL, send_tester_present,(void *) &diag_ctx) != 0)
            perror("Thread creation failed");
            diag_ctx.tester_present_active = false;
}
/**************************************************************************************
 * @Function:	diag_app_uds_tx 
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_uds_tx(diag_app_ctx_t *ctx, uint8_t *u8_data,uint16_t u16_serviceLen,uint8_t reuse_prev_did) 
{
	bool b_prev_did = false;
  // diag_app_step(&diag_ctx);
  // printf("diag_app_uds_tx tcp_sock_connected is %d \n",diag_ctx.tcp_sock_connected);
#if 1  // Reinitialize the TCP when sending services has been disabled  --- prabhu 27th Nov -2025
   if((Prev_service == DIAG_RESET_SERVICE))// || (diag_ctx.tcp_sock_connected == false))
   {
      diag_app_close(ctx);
      diag_init(ctx);
      diag_rsp_wait(ctx);
   }
#endif
if(diag_ctx.tcp_sock_connected == true )
{
  switch(u8_data[0])  
  {
    case DIAG_SECURITY_ACCESS_SERVICE:
    {
      break;
    }
    case TESTER_PRESENT:
    {   
      if(!diag_ctx.tester_present_active)
           diag_ctx.tester_present_active = true;
      break;
    }
    case SESSION_CONTROL:
    {    
      if(u8_data[1] == 1 &&  (diag_ctx.tester_present_active == true))
          diag_ctx.tester_present_active = false;      
      break;
    }
    case read_data_by_identifier:
    {
	    if(reuse_prev_did)
	    {
        //printf("Entered 22 service prev_did[0] is %d & prevdid[1] is %d newdid is%d & %d \n", prev_did[0], prev_did[1],u8_data[1],u8_data[2]);
        if((u8_data[1] == prev_did[0]) && (u8_data[2] == prev_did[1]))
        {
          //printf("(u8_data[1] == prev_did[0]) && (u8_data[2] == prev_did[1]\n");
          b_prev_did = true;
        }
        else
        {
        //printf("ELSE(u8_data[1] == prev_did[0]) && (u8_data[2] == prev_did[1]\n");
          prev_did[0]  = u8_data[1];
          prev_did[1]  = u8_data[2];
        }
	    }
      break;
    }
    default:  
      break;    
  } 


  if (b_prev_did == false)
  {
   // printf("diag_TokenHdlr_UDS_service sending %x service \n",u8_data[0]);
      diag_ctx.current_data_size = 0;
    diag_app_reset(&diag_ctx); // Reset all the data in context
    Prev_service = u8_data[0] ;

    pthread_mutex_lock(&lock);
    diag_app_send_uds_GF(&diag_ctx,u8_data,u16_serviceLen);
    diag_rsp_wait(&diag_ctx);   
    pthread_mutex_unlock(&lock);

  }
}
  
  
}

/**************************************************************************************
 * @Function:	diag_app_uds_rx 
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_app_uds_rx(diag_app_ctx_t *ctx,uint8_t u8_result_ext_type, uint16_t startAdd, uint16_t Length)
{
  
  uint8_t u8_temp[65535];
  uint16_t u16_temp = 0 ;
  uint8_t bitperbyte = 8;
  ResultFormat_Length st_TestData;

    uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();
//printf("diag_app_uds_rx entered & current data size is %d \n", diag_ctx.current_data_size);
// printf("diag_app_uds_rx power_cycle_diag is %d & CANWAKEUP is %d & diag_err is %d\n",power_cycle_diag,b_StartCanWakeupFrames,diag_ctx.failure.err);
 if((ctx->failure.type == diag_fail_none)  && (ctx->failure.err == 0)&& \
    (ctx->tcp_sock_connected == true) )
 {  
  //printf("statrtindex is %d \n",ctx->data_buf[ctx->start_ind]);
    if(ctx->data_buf[ctx->start_ind] == DIAG_UDS_NEGATIVE_RESPONSE_SERVICE) //Negative Reponse
    {
      printf("ECU Neg Response %d \n",ctx->data_buf[ctx->start_ind]);
      u8_result_ext_type = DISABLE; 
      isEcuError = true;
	  }
    else
    {
       switch(Prev_service)
       {

          case read_data_by_identifier:
            ctx->start_ind += 3;
            break;

          default:
          break;
       }
    }



	  switch(u8_result_ext_type)
        {
          case diag_res_raw:
            {   
              
              //printf("diag_TokenHdlr_UDS_service ext case 0 \n"); 
              SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, (ctx->current_data_size - ctx->start_ind));
              u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
              u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

              for (int i = ctx->start_ind; i < ctx->current_data_size ; i++)
              {
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->data_buf[i];
                //printf("%2x ", ctx->data_buf[i]);     		       
              }                   

            }
            break;
          case diag_res_bytes:
            {
              if((startAdd + Length) < ctx->current_data_size)
              {   
                //printf("diag_TokenHdlr_UDS_service ext case 1 & startAdd is %d & length is %d \n",startAdd,Length);
                SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, Length);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

                for (int i = (ctx->start_ind + startAdd); i < (startAdd + Length + ctx->start_ind) ; i++)
                {                   
                  u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->data_buf[i];  		       
                }
              }	
              else
              {
	      //printf("else diag_TokenHdlr_UDS_service ext case 1 & startAdd is %d & length is %d \n",startAdd,Length);
                SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_UDS_SERVICE_ADDRESS_LENGTH_FAIL;
              }	
            }
            break;
          case diag_res_bits: 
            {
              //printf("diag_TokenHdlr_UDS_service ext case 2 & u16_TempResultBuffIndex %d \n",*u16_TempResultBuffIndex);
              //printf("diag_TokenHdlr_UDS_service startAdd is %d & length is %d \n",startAdd,Length);
              uint16_t length_in_bytes = 0;
              uint16_t startAdd_in_bytes = startAdd/bitperbyte;

              if(Length >= bitperbyte)
                length_in_bytes = Length/bitperbyte;
               else 
               length_in_bytes = 1 ;
              if((startAdd_in_bytes + length_in_bytes) < ctx->current_data_size)
              {                 
               u16_temp = SharedLib_ExtractDatafromArray(ctx->data_buf, ((uint8_t *)u8_TempResultBuff +((*u16_TempResultBuffIndex) + 2)),\
                               (startAdd + (ctx->start_ind * bitperbyte)), Length, 0,0);         
                SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE,&st_TestData, u16_temp);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                  (*u16_TempResultBuffIndex)+=u16_temp;
              }
              else
              {
                // printf("diag_TokenHdlr_UDS_service ext type in bits else case \n");
              
                SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_UDS_SERVICE_ADDRESS_LENGTH_FAIL;
              }	
            }
            break;
          default:
            SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = DIAG_UDS_NEGATIVE_RESPONSE_SERVICE;
            break;
        }
      }
      
      else 
      {
       if(ctx->failure.type != diag_fail_timeout ) 
         ctx->tcp_sock_connected = false;
        
        SDCard_SetTestFormatAndDataLength(ECU_NEGATIVERESPONSE,&st_TestData, 3);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;          
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = DIAG_UDS_NEGATIVE_RESPONSE_SERVICE;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->failure.type;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ctx->failure.err;
      }      
    }
/**************************************************************************************
 * @Function:	diag_TokenHdlr_UDS_service Token 6
 * @Brief:		
 * @			
 * @return: 	
 *
 **************************************************************************************/
void diag_TokenHdlr_UDS_service(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex)
{
  uint16_t u16_LocalBuffCnt = 0, u16_ParcerLen = 0, u16_DataLen = 0,templocalcnt = 0,startAdd = 0, Length = 0;
uint8_t reuse_prev_did = 0;
  uint8_t u8_data[RESULT_BUF_SIZE]= {0x00};
  uint8_t *u8_dataptr = u8_data, u8_temp[65535];
  ResultFormat_Length st_TestData;
  uint16_t u16_temp = 0,len_bit = 0,u16_serviceLen = 0;
  uint8_t u8_soc_num,u8_uds_service,u8_result_ext_type,u8channel_no ;
//  uint8_t isEcuError = 0; // Negative reponse flag for result to diffreniate the ECU 7F and board 7F 
  


  //Get Result Buffer
  uint8_t* u8_TempResultBuff = SDCard_GetTestResultBuff();
  //Get Result Buffer Index
  uint16_t* u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

  Current_step = u8_TempResultBuff[(*u16_TempResultBuffIndex - 1)] ;
  //printf("Current_step is %d \n",Current_step);
  // Increment the buffer by 2 to reach exact counter.
  *u16_SDC_RAMBufIndex += 2;
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  // Loop to find out complete frame data length
  while(u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE)
  {
    ++u16_DataLen;
    u16_LocalBuffCnt++;
  }
  //printf("diag_TokenHdlr_UDS_service that character 1 %c and len %d\n",u8_TokenBuffer[*u16_SDC_RAMBufIndex],u16_DataLen);
  u16_LocalBuffCnt = *u16_SDC_RAMBufIndex;

  u8channel_no = (uint8_t)SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
  //printf("diag_TokenHdlr_UDS_service channel_no is %d \n",u8channel_no);
  u16_LocalBuffCnt++;

  if(u8channel_no <= DIAG_BASE_CHANNEL)
    u8_soc_num = 1;
  else if (u8channel_no > DIAG_BASE_CHANNEL && u8channel_no <= DIAG_MID_CHANNEL)
    u8_soc_num = 2;
  else
    u8_soc_num = 3;

  if(CURRENT_ZU == u8_soc_num)
  {
    
    u16_serviceLen = SharedLib_ExtractMsgFromArray(u8_TokenBuffer,& u8_data[0],&u16_LocalBuffCnt);
    u16_LocalBuffCnt++; 
    
    u8_result_ext_type = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);   
    //printf("\n diag_TokenHdlr_UDS_service u8_result_ext_type %d  \n",u8_result_ext_type);
    if((u8_result_ext_type == 1) || (u8_result_ext_type == 2) )
    {           
      u16_LocalBuffCnt++; 
      startAdd = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
      //printf("diag_TokenHdlr_UDS_service startAdd %d  \n",startAdd);
      u16_LocalBuffCnt++;                     
      Length = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
      //printf("diag_TokenHdlr_UDS_service startAdd %d  \n",Length);
    }
     u16_LocalBuffCnt++;
     reuse_prev_did = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

    if(((*u16_SDC_RAMBufIndex + u16_DataLen) == u16_LocalBuffCnt))
    {
      // printf("diag_TokenHdlr_UDS_service power_cycle_diag is %d & CANWAKEUP is %d \n",power_cycle_diag,b_StartCanWakeupFrames);
      diag_ctx.timeout_ns = DIAG_RES_TIMEOUT;
      if((power_cycle_diag == true) && (b_StartCanWakeupFrames == true))
      {
        char junk[4096];
        // Read everything currently in the buffer until it's empty
        while (recv(diag_ctx.tcp_sock , junk, sizeof(junk), MSG_DONTWAIT) > 0);
        diag_app_uds_tx(&diag_ctx,u8_data,u16_serviceLen,reuse_prev_did);    
      }
      else
      {
        if(diag_ctx.tcp_sock_connected)
           diag_app_close(&diag_ctx);
      }

      diag_app_uds_rx(&diag_ctx,u8_result_ext_type,startAdd,Length);
      
        *u16_SDC_RAMBufIndex = u16_LocalBuffCnt;
        SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
    }
    else
    {
      *u16_SDC_RAMBufIndex += u16_DataLen; // TODO add in all tokens
#if ((CURRENT_ZU == ZU_BASE) && (CURRENT_CORE == ZU_CORE0))
      SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE,&st_TestData, 1);
#else
      TokenHdlr_SetTestFormatAndDataLength(&st_TestData, 1);
#endif
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
      u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_DIAG_UDS_SERVICE_FAIL;

#if CURRENT_ZU == ZU_BASE
      SDCard_SetSDCard_State_Status(SDCARD_RUNFF);

#else
      //TokenHdlr_UpdateResultsBuffer();
      //	TokenHdlr_SetSDCard_State_Status(TOKENHDLR_RUNFF);
#endif
    }
    isEcuError = false;
    Prev_step = Current_step ;
    //printf("prev step is %d \n",Prev_step);
  }   
}
