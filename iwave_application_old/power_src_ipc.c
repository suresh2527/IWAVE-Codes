#include <pthread.h>
#include <string.h>
#include <errno.h>
#include <stdio.h>
#include <time.h>
#include "power_src_ipc.h"

static pthread_mutex_t g_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_cv_new_target = PTHREAD_COND_INITIALIZER;
static pthread_cond_t g_cv_applied = PTHREAD_COND_INITIALIZER;

static power_src_cfg g_cfg;
static uint32_t g_req_id = 0; // increments on each new target
static uint32_t g_applied_id = 0; // last applied request id
static uint16_t g_last_applied_mV = 0;
static int g_initialized = 0;

int power_src_ipc_init(void)
{
	pthread_mutex_lock(&g_mutex);
	if (!g_initialized) {
		memset(&g_cfg, 0, sizeof(g_cfg));
		g_req_id = 0;
		g_applied_id = 0;
		g_last_applied_mV = 0;
		g_initialized = 1;
	}
	pthread_mutex_unlock(&g_mutex);
	return 0;
}

uint32_t power_src_signal_new_target(uint8_t source, uint16_t target_mV, uint8_t can_wakeup)
{
	//printf("entered in power_src_signal_new_target fun souce %u and target_mV %u \n",source,target_mV);
	pthread_mutex_lock(&g_mutex);
	g_req_id++;
	g_cfg.new_val_rx = true;
	g_cfg.new_val_updated = false;
	g_cfg.u8_source = source;
	g_cfg.u16_voltage = target_mV;
	g_cfg.d_volt = (double)target_mV / 1000.0;
	g_cfg.can_wakeup = can_wakeup; // ← NEW
	pthread_cond_broadcast(&g_cv_new_target);
	pthread_mutex_unlock(&g_mutex);
	return g_req_id;
}

static int cond_timedwait_ms(pthread_cond_t* cv, pthread_mutex_t* mtx, int timeout_ms)
{
	if (timeout_ms < 0) {
		return pthread_cond_wait(cv, mtx);
	}
	struct timespec ts;
	clock_gettime(CLOCK_REALTIME, &ts);
	ts.tv_sec += timeout_ms / 1000;
	ts.tv_nsec += (timeout_ms % 1000) * 1000000L;
	if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
	return pthread_cond_timedwait(cv, mtx, &ts);
}

int power_src_wait_new_target(uint32_t last_seen_req_id,
	power_src_cfg* cfg_out,
	int timeout_ms,
	uint32_t* out_req_id)
{
	if (!cfg_out || !out_req_id) return -EINVAL;
	pthread_mutex_lock(&g_mutex);
	while (g_req_id <= last_seen_req_id) {
		int rc = cond_timedwait_ms(&g_cv_new_target, &g_mutex, timeout_ms);
		if (rc == ETIMEDOUT) { pthread_mutex_unlock(&g_mutex); return -ETIMEDOUT; }
	}
	*cfg_out = g_cfg;
	*out_req_id = g_req_id;
	pthread_mutex_unlock(&g_mutex);
	return 0;
}

void power_src_signal_applied(uint32_t req_id, uint16_t applied_mV)
{
	pthread_mutex_lock(&g_mutex);
	if (req_id >= g_applied_id) {
		g_applied_id = req_id;
		g_last_applied_mV = applied_mV;
		g_cfg.new_val_updated = true;
		g_cfg.new_val_rx = false; // clear request flag once applied
	}
	pthread_cond_broadcast(&g_cv_applied);
	pthread_mutex_unlock(&g_mutex);
}

int power_src_wait_applied(uint32_t req_id, uint16_t* out_applied_mV, int timeout_ms)
{
	//printf("Entered power_src_wait_applied fun with req_id : %u out_applied_mv : %u timeout_ms : %d g_applied_id : %u \n",req_id,*out_applied_mV,timeout_ms,g_applied_id);
	pthread_mutex_lock(&g_mutex);
	while (g_applied_id < req_id) {
		int rc = cond_timedwait_ms(&g_cv_applied, &g_mutex, timeout_ms);
		if (rc == ETIMEDOUT) { pthread_mutex_unlock(&g_mutex); return -ETIMEDOUT; }
	}
	if (out_applied_mV) *out_applied_mV = g_last_applied_mV;
	pthread_mutex_unlock(&g_mutex);
	return 0;
}

void power_src_get_cfg(power_src_cfg* out)
{
	if (!out) return;
	pthread_mutex_lock(&g_mutex);
	*out = g_cfg;
	pthread_mutex_unlock(&g_mutex);
}
