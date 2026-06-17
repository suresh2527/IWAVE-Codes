#ifndef POWER_SRC_IPC_H
#define POWER_SRC_IPC_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	bool new_val_rx; // set when new target is received
	bool new_val_updated; // set when target is applied
	uint8_t u8_source; // path/source (e.g., 0/1)
	uint16_t u16_voltage; // desired target in mV
	double d_volt; // convenience: volts
	uint8_t can_wakeup; /**< CAN wakeup state (0=off, 1=on, 2=stop) */ // ← NEW
} power_src_cfg;

// Initialize IPC (call once early in program)
int power_src_ipc_init(void);

// Signal from udp_rx: a new target was received.
// Returns a monotonically increasing request ID.
//uint32_t power_src_signal_new_target(uint8_t source, uint16_t target_mV);
uint32_t power_src_signal_new_target(uint8_t source, uint16_t target_mV, uint8_t can_wakeup);
// Wait in ads_tps (menu thread) for a new target.
// Blocks until a new request id > last_seen_req_id arrives.
// timeout_ms < 0 => wait forever.
// Returns 0 on success; -ETIMEDOUT on timeout.
int power_src_wait_new_target(uint32_t last_seen_req_id,
	power_src_cfg* cfg_out,
	int timeout_ms,
	uint32_t* out_req_id);

// Signal from ads_tps: target was applied successfully.
// Also sets new_val_updated = true and clears new_val_rx = false.
void power_src_signal_applied(uint32_t req_id, uint16_t applied_mV);

// Wait in udp_rx for applied acknowledgment.
// Blocks until applied_id >= req_id or times out.
// Returns 0 on success (applied), -ETIMEDOUT on timeout.
int power_src_wait_applied(uint32_t req_id, uint16_t* out_applied_mV, int timeout_ms);

// Optional: read current cfg snapshot
void power_src_get_cfg(power_src_cfg* out);

#endif