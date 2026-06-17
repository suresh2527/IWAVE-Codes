
static SDCard_States g_default_state = SDCARD_WAITTOSTART;
static uint32_t g_default_timeout_ms = 180000; // 3 minutes /
static uint32_t g_state_timeout_ms[SDCARD_MAXSTATE]; // 0 => use default */

static SDCard_States g_prev_state = SDCARD_WAITTOSTART;
static uint64_t g_state_entry_ns = 0;
static int g_timeout_inited = 0;

static inline uint64_t mono_ns_now(void) {
 struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
 return (uint64_t)ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static inline uint32_t get_timeout_ms(int s) {
 if (s >= 0 && s < (int)SDCARD_MAXSTATE) {
  return g_state_timeout_ms[s] ? g_state_timeout_ms[s] : g_default_timeout_ms;
 }
 return g_default_timeout_ms;
}

void SDTimeout_SetDefaultState(SDCard_States s) { 
 g_default_state = s; 
}

void SDTimeout_SetDefaultMs(uint32_t ms) {
 if (ms) 
  g_default_timeout_ms = ms; 
}

void SDTimeout_SetStateMs(SDCard_States s, uint32_t ms) {
 if (s >= 0 && s < SDCARD_MAXSTATE) 
  g_state_timeout_ms[s] = ms;
}

void SDTimeout_Init(SDCard_States initial) {
 g_prev_state = initial;
 g_state_entry_ns = mono_ns_now();
 g_timeout_inited = 1;
}


void SDTimeout_Configure(void)
{
 SDTimeout_SetDefaultMs(180000);
 SDTimeout_SetDefaultState(SDCARD_WAITTOSTART);
 SDTimeout_SetStateMs(SDCARD_WAITTOSTART, 600000); // 10 min
 SDTimeout_SetStateMs(SDCARD_LOADFF, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_LOADSEQ, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_LOADGOLDSEQ, 90000); // 1.5 min
 SDTimeout_SetStateMs(SDCARD_SANITY_TEST, 60000); // 1 min

 SDTimeout_SetStateMs(SDCARD_RUNFF, 600000); // 10 min
 SDTimeout_SetStateMs(SDCARD_RUNSEQ, 600000); // 10 min
 SDTimeout_SetStateMs(SDCARD_RUNGOLDSEQ, 600000); // 10 min
 SDTimeout_SetStateMs(SDCARD_RUN_SANITY_TEST, 180000); // 3 min

 SDTimeout_SetStateMs(SDCARD_EXECUTEDELAY, 6000); // 6 sec
 SDTimeout_SetStateMs(SDCARD_WAITFOR_RESPONSE, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_WAITFOR_CAN_RESPONSE, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_PROCESS_PREVIOUSRESPONSE, 30000); // 30 sec
 SDTimeout_SetStateMs(SDCARD_WAITFOR_ETHDATA, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_WAITFOR_SHAREDMEMRESP, 30000); // 30 sec
 SDTimeout_SetStateMs(SDCARD_WAITFOR_IZCRESP, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_WAITFOR_DIAG_CON_RESPONSE, 60000); // 1 min
 SDTimeout_SetStateMs(SDCARD_WAITFOR_DIAG_RESPONSE, 60000); // 1 min

 SDTimeout_SetStateMs(SDCARD_FF_COMPLETED, 30000); // 30 sec
 SDTimeout_SetStateMs(SDCARD_SEQ_COMPLETED, 30000); // 30 sec

 // If set a very large value (e.g., UINT32_MAX)
 // SDTimeout_SetStateMs(SDCARD_RUNFF, UINT32_MAX);
}



 SDTimeout_Init(e_SDCard_CurrentState); 
 SDTimeout_Configure();
 while (1) {
  usleep(WAITTIME); // your 1 ms tick
  

  SDTimeout_OnTick(&e_SDCard_CurrentState);

  switch (e_SDCard_CurrentState) {



