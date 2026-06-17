/******************************************************************************/
/* diag Client Application Interface                                          */
/* Author:                                               */
/*         Magna Electronics                                                  */
/* Version: 0.1.0                                                             */
/******************************************************************************/

#if !defined(__diag_APP_H__)
#define __diag_APP_H__


#include <sys/socket.h>
#include <netinet/in.h>
#include <stddef.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "dut_can.h"
#include "protocol_tools.h"


#define ENABLE              1
#define DISABLE             0
#define RESULT_BUF_SIZE		5000
#define DIAG_BASE_CHANNEL   6
#define DIAG_MID_CHANNEL    6
#define DIAG_HIGH_CHANNEL   0
#define DIAG_HEADER_SIZE    8
#define CAN_DIAG_HEADER_SIZE 2
#define DIAG_PDU_ID_SIZE    4
#define DIAG_UDS_NEGATIVE_RESPONSE_SERVICE 0x7F
#define DIAG_RESET_SERVICE 0x11
#define DIAG_SECURITY_ACCESS_SERVICE 0x27
#define TESTER_PRESENT      0x3E
#define SESSION_CONTROL     0x10
#define TESTER_PRESENT_INTERVAL 2 // 2 seconds
#define SERVICE_ID_BYTE 0x01
#define NRC_BYTE 0x02
#define POSITIVE_RESPONSE 0x40

//DOIP 
#define DOIP_VERSION_BROADCAST 0xFF
#define DOIP_VERSION 0x03
#define DOIP_VEHICLE_ANNOUNCEMENT_REQ_TYPE 0x0001
#define DOIP_VEHICLE_ANNOUNCEMENT_RESP_TYPE 0x0004
#define UDP_DISCOVERY 13400
#define DOIP_VIN_SIZE 17
#define DOIP_EID_SIZE 6
#define DOIP_GID_SIZE 6
#define DOIP_DIAGNOSTIC_MESSAGE_TYPE 0x8001
#define DOIP_DIAGNOSTIC_MESSAGE_ACK_TYPE 0x8002
#define DOIP_DIAGNOSTIC_MESSAGE_NACK_TYPE 0x8003
#define DOIP_DIAGNOSTIC_MESSAGE_NRC_PENDING 0x78
#define DOIP_DIAGNOSTIC_PAYLOAD_LENGTH 0x00000007
#define DOIP_DIAGNOSTIC_PAYLOAD_RESERVED 0x00000000
#define DOIP_DIAGNOSTIC_PAYLOAD_ACTIVATION_TYPE 0x00
#define DOIP_ROUTING_ACTIVATION_REQ_TYPE 0x0005
#define DOIP_ROUTING_ACTIVATION_RESP_TYPE 0x0006
#define DOIP_PAYLOAD_LENGTH_START_BYTE 0x04
#define DOIP_DIAGNOSTIC_MESSAGE_NRC_BUSY_REPEAT_REQUEST 0x21


typedef enum services
{
    session_control = 0x10,
    ecu_reset = 0x11,
    security_access = 0x27,
    communication_control = 0x28,
    tester_present = 0x3E,
    control_dtc = 0x85,
    response_on_event = 0x86,
    read_data_by_identifier = 0x22,
    read_memory_by_address = 0x23,

}services_t;

typedef struct DoIP_Header
{
    uint8_t version;
    uint8_t inverse_version;
    uint16_t type;
    uint32_t length;
} DoIP_Header_t;

typedef struct DoIP_VehicleAnnouncementResponsePayload
{
    uint8_t vin[DOIP_VIN_SIZE];
    uint16_t logical_address;
    uint8_t eid[DOIP_EID_SIZE];
    uint8_t gid[DOIP_GID_SIZE];
    uint8_t further_action;
    int16_t vin_gid_sync_status; // optional
} DoIP_VehicleAnnouncementResponsePayload_t;

// When the buffer does not contain at least enough data for the DoIP header
#define DOIP_ERR_HEADER -1
// When inverse version does not agree with the version field
#define DOIP_ERR_VERSION -2
// When the DoIP header type field is not handled
#define DOIP_ERR_TYPE -3
// When the buffer does not contain enough data for the DoIP payload
#define DOIP_ERR_LENGTH -4
// When the payload's expected length is greater than the header's length field
#define DOIP_ERR_PAYLOAD_LENGTH -5
// When the header length and expected payload length do not agree
#define DOIP_ERR_HEADER_MISMATCH -6
// When the data buffer is not big enough to contain the parsed data
#define DOIP_ERR_DATA_OVERRUN -7
// When the inner UDS service type is not handled
#define DOIP_ERR_UDS_SERVICE -8
// When the expected length of the inner UDS service is greater than the header
#define DOIP_ERR_UDS_LENGTH -9
/**
 * @brief Key computation function for UDS 27
 * 
 * Functions implementing this interface should take the seed as an `in_len`
 * byte string starting at `in`, and should compute a key value no longer than
 * `*out_len` bytes. The key value should be stored starting at `out`, and the
 * actual size of the key value in bytes should be stored in `out_len`
 * 
 * Functions implementing this interface should return `0` if the computation
 * was successful.
 * 
 * Functions implementing this interface should return a value less than 0 to
 * indicate failure: for example, if the given seed is of an unexpected size.
 * 
 * Functions implementing this interface should return a value greater than 0 to
 * indicate success without further action: for example, if the given seed
 * indicates the requested security level is already unlocked.
 */
typedef int (*keyFunc)(
    uint8_t *in, size_t in_len, uint8_t *out, size_t *out_len);

typedef enum diag_app_state
{
    diag_app_idle = 0,
    diag_app_tcp_connect_wait,
    diag_app_tcp_connect,
    diag_app_post_tcp_connect,
    diag_app_tcp_tx,
    diag_app_tcp_rx,
    diag_app_can_tx,
    diag_app_post_routing_request,
    diag_app_parse_routing_response,
    diag_app_can_rx,
    diag_app_post_uds_tx,
    diag_app_parse_res_rx,
    diag_app_parse_uds_ack,
    diag_app_parse_uds_response,
    diag_app_parse_uds_GF_response,
    diag_app_rx,
    diag_app_udp_rx,
    diag_app_parse_veh_id,
    diag_app_post_udp_broadcast,
    diag_app_udp_broadcast,
    diag_app_post_veh_id_req,
    diag_app_rawrx,
} diag_app_state_t;

typedef enum diag_res_ext_type
{
    diag_res_raw = 0,
    diag_res_bytes,
    diag_res_bits
}diag_res_ext_type_t;

typedef enum diag_app_result
{
    diag_result_idle = 0,   // not currently doing any operation
    diag_result_wait,       // waiting for I/O
    diag_result_pass,       // operation completed successfully
    diag_result_fail        // operation failed
} diag_app_result_t;

typedef enum diag_app_failure_type
{
    diag_fail_none = 0,     // No failure
    diag_fail_overrun,      // The amount of data returned by the previous operation exceeded the given buffer size
    diag_fail_timeout,      // The application did not receive a message within the expected amount of time
    diag_fail_syscall,      // A system call failed during the previous operation
    diag_fail_mangled,      // A mangled (or non-diag) message was received during the previous operation
    diag_fail_unexpected,   // An unexpected message was received during the previous operation
    diag_fail_context,      // The application context was insufficient to complete the previous operation
    diag_fail_keyFunc,      // The key function for the UDS 27 service returned a failure
    diag_fail_internal      // The application experienced an internal failure
} diag_app_failure_type_t;

typedef struct diag_app_failure
{
    diag_app_failure_type_t type; // the type of failure that occurred
    uint16_t failed_step;         // the step of the operation on which the failure occurred
    int err;                      // the value of errno for failed system calls
} diag_app_failure_t;

typedef enum diag_app_data_type
{
    diag_app_data_none,
    diag_app_data_empty,
    diag_app_data_uds_generic,
    diag_app_data_status,
    diag_app_data_session_ctrl,
} diag_app_data_type_t;

typedef struct diag_app_data
{
    diag_app_data_type_t type;
    union
    {
      //  diag_VehicleAnnouncementResponsePayload_t vehicle_id;
      //  diag_RoutingActivationResponsePayload_t routing_resp;
     //  diag_DiagnosticMessage_t uds_generic;
     //   diag_UDS_DiagnosticSessionControlResponse_t session_ctrl;
     //   diag_UDS_EntityResetResponse_t entity_reset;
        int status;
     //   diag_UDS_ReadDataByIdentifierResponse_t read_by_id;
     //   diag_UDS_19_DTCCountResponse_t dtc_count;
     //   diag_UDS_19_DTCandStatusResponse_t dtc_stat_list;
     //   diag_UDS_RoutineControlMessage_t routine_control;
     //  diag_UDS_GenericFormat_t genericFormat;	
      //  diag_UDS_GenericData_t  uds_genericData;
    };
    
} diag_app_data_t;

typedef enum diag_uds_type
{	
	DoCAN = 0,
	DoIP = 1,
	DoSoAd = 2,
} diag_uds_type_t;

typedef struct diag_can_info
{	
	uint8_t u8_isfd ;
    uint8_t u8_pci;
    uint8_t u8_ch_no;
    uint8_t u8_interface_no;
	uint32_t u32_diag_req_id;
	uint32_t u32_diag_resp_id; 
}diag_can_info_t;
	
typedef struct diag_conn_info
{	
    uint8_t u8isServer;
	uint32_t u32srv_ip;
	uint16_t u16srv_port;
	uint32_t u32cli_ip;
	uint16_t u16cli_port;
    uint16_t u16src_pdu_id;
    uint16_t u16dst_pdu_id;
    uint8_t u8is_vlan_tag;
    uint16_t u16vlan_id;
    uint8_t u8vlan_prio;
}diag_conn_info_t;

#define diag_STATE_STACK_SIZE 10
typedef struct diag_app_ctx
{
    DoIP_VehicleAnnouncementResponsePayload_t veh_ann_res_payload;
    DoIP_Header_t doip_header;
    diag_app_state_t state_stack[diag_STATE_STACK_SIZE];
    size_t state_top;
    size_t step;
	uint8_t channel_no;
	diag_uds_type_t uds_type;
	diag_conn_info_t conn_data;
    diag_can_info_t can_data;
    diag_app_data_t data;
    diag_app_failure_t failure;
    uint64_t last_op_step_timestamp;
    uint64_t timeout_ns;
    uint8_t *data_buf;
    uint8_t *prev_data_buf;
    size_t prev_data_size;
    size_t data_limit;
    size_t current_data_size;
    size_t data_sent;
    int udp_sock;
    int tcp_sock;
    int can_sock;
    uint16_t cli_diag_addr;
    uint16_t srv_diag_addr;
    bool servaddr_valid;
    bool tcp_sock_connected;
    struct sockaddr_in servaddr;
    struct sockaddr_in cliaddr;
    keyFunc keyfunc;
    uint8_t tester_present_active;
    uint8_t reuse_did;
    uint8_t start_ind;
} diag_app_ctx_t;


void read_diag_variables(void);
void diag_app_write_fail(diag_app_ctx_t *ctx, diag_app_failure_type_t type);
void diag_app_push_state(diag_app_ctx_t *ctx, diag_app_state_t state);
diag_app_state_t diag_app_pop_state(diag_app_ctx_t *ctx);
void diag_app_write_pass(diag_app_ctx_t *ctx, diag_app_data_type_t type);
bool diag_app_busy(diag_app_ctx_t *ctx);
uint64_t diag_app_timestamp(diag_app_ctx_t *ctx);
void diag_app_step(diag_app_ctx_t *ctx);
bool diag_app_sock_panic(diag_app_ctx_t *ctx, diag_app_failure_type_t type,int *sock);
void diag_app_reset(diag_app_ctx_t *ctx);
bool setup_bind(diag_app_ctx_t *ctx, bool isUDP);
bool diag_app_init_tcp(diag_app_ctx_t *ctx);
void diag_app_handle_tcp_connect_wait(diag_app_ctx_t *ctx);
void diag_app_handle_tcp_connect(diag_app_ctx_t *ctx);
bool diag_app_init(diag_app_ctx_t *ctx);
void diag_app_start(diag_app_ctx_t *ctx);
void diag_app_get_pass(diag_app_ctx_t *ctx, diag_app_data_t *data);
void diag_app_get_fail(diag_app_ctx_t *ctx, diag_app_failure_t *fail);
void diag_print_result(diag_app_ctx_t *ctx, diag_app_result_t r);
void diag_rsp_wait(diag_app_ctx_t *ctx);
void diag_init(diag_app_ctx_t *ctx);
void diag_app_handle_parse_uds_GF_response(diag_app_ctx_t *ctx);
void diag_app_handle_parse_uds_response(diag_app_ctx_t *ctx);
void diag_app_handle_parse_uds_ack(diag_app_ctx_t *ctx);
void diag_app_handle_tcp_rx(diag_app_ctx_t *ctx);
void diag_app_handle_post_uds_tx(diag_app_ctx_t *ctx);
void diag_app_handle_tcp_tx(diag_app_ctx_t *ctx);
void diag_app_send_uds_GF(diag_app_ctx_t *ctx,uint8_t *data,uint16_t payload_length);
void diag_app_close(diag_app_ctx_t *ctx);
diag_app_result_t diag_app_sync(diag_app_ctx_t *ctx);
void diag_TokenHdlr_SaveDiagInfo(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);
void diag_TokenHdlr_UDS_service(uint8_t* u8_TokenBuffer, uint16_t *u16_SDC_RAMBufIndex);
void diag_app_handle_can_tx(diag_app_ctx_t *ctx);
void diag_app_handle_can_rx(diag_app_ctx_t *ctx);
void diag_app_uds_rx(diag_app_ctx_t *ctx,uint8_t u8_result_ext_type, uint16_t startAdd, uint16_t Length);
void diag_app_uds_tx(diag_app_ctx_t *ctx,uint8_t *u8_data,uint16_t u16_serviceLen,uint8_t reuse_prev_did);
void *send_tester_present(void *arg);
void diag_app_tester_present_init(void);
void set_first_cycle(uint8_t val);


#endif
