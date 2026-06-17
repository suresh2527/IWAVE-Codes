/**
 * @file adc.c
 * @brief ADC monitoring and logging implementation for INA238 sensors
 * @author srinivasa.santosh, anand.bhavikatti
 * @date July 03, 2024
 *
 * Implementation details:
 * - Uses Linux sysfs interface for INA238 hwmon devices
 * - Thread-safe access to shared ADC file descriptors
 * - High-performance logging with buffering and rotation
 * - State machine for ramp-up/active/ramp-down monitoring
 * - Sleep current measurement with offset calibration
 */

/******************************************************************************
 * INCLUDES
 *****************************************************************************/
#if 0
 #include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <dirent.h>
#include <sys/stat.h>
#include <limits.h>
#include <pthread.h>
#include <time.h>
#include "sharedlib.h"
#include "sdcard.h"
#include "tpscalibration.h"
#include "adc.h"
#include <float.h>
#endif


 #if 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <dirent.h>
#include <sys/stat.h>
#include <limits.h>
#include <pthread.h>
#include <time.h>
#include <float.h>
#include <ctype.h>

/* External dependencies */
#include "adc.h"
#include "sharedlib.h"
#include "sdcard.h"
#include "tpscalibration.h"
#include "Eth_testerapp.h"
#include "i2c.h"
#include "uart.h"
#endif

/******************************************************************************
 * PRIVATE GLOBAL VARIABLES
 *****************************************************************************/

/** @brief Global control flags (set from other modules) */
static volatile int IGN_ON = 0; /**< IGN signal state (0=OFF, 1=ON) */
static volatile int WAKE_UP = 0; /**< Wake-up signal state (0=OFF, 1=ON) */

/** @brief ADC file descriptor locks (per line: 0=IGN, 1=SLEEP) */
static pthread_mutex_t g_volt_lock[2] = {
    PTHREAD_MUTEX_INITIALIZER,
    PTHREAD_MUTEX_INITIALIZER
};
static pthread_mutex_t g_curr_lock[2] = {
    PTHREAD_MUTEX_INITIALIZER,
    PTHREAD_MUTEX_INITIALIZER
};
static pthread_mutex_t g_slpvltg_lock = PTHREAD_MUTEX_INITIALIZER;

/** @brief ADC sysfs file descriptors (opened once, reused) */
static int g_fd_volt[2] = { -1, -1 }; /**< Voltage FDs (IGN, SLEEP) */
static int g_fd_curr[2] = { -1, -1 }; /**< Current FDs (IGN, SLEEP) */
static int g_fd_sleepvltg = -1; /**< Sleep shunt voltage FD */
static int g_initialized = 0; /**< Initialization flag */

/** @brief Global monitor and logger instances */
/*static*/ CurrentMonitor mon; /**< Global current monitor */
/*static*/ ADCLogger logger; /**< Global ADC logger */

/** @brief Global state flags */
static bool g_test_started = false; /**< Monitor test started */
static bool g_logger_started = false; /**< Logger started */
static int g_sleep_flag = 0; /**< Sleep offset measurement flag */

/*environmental variable*/
uint8_t sleep_resiste_val = 30;
uint8_t sleep_current_limit = 200;

/** @brief External flags */
extern bool b_StartCanWakeupFrames; /**< CAN wakeup frames active */
extern bool Reset_flag; /**< System reset flag */

/******************************************************************************
 * SLEEP STATE SYNCHRONIZATION (PRIVATE)
 *****************************************************************************/

/** @brief Sleep state synchronization objects */
static pthread_mutex_t g_sleep_lock; /**< Protects g_sleep_active */
static pthread_cond_t g_sleep_cond; /**< Signals sleep completion */
static bool g_sleep_active = false; /**< Sleep measurement active */

/** @brief Sleep state initialization tracking */
static pthread_mutex_t g_sleep_init_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_sleep_initialized = 0;

/******************************************************************************
 * PRIVATE FUNCTION PROTOTYPES
 *****************************************************************************/

/* ADC sysfs operations */
static int32_t read_sysfs_int(int fd);
static int find_first_ina238(void);
static int validate_of_nodes(void);
static int adc_open_paths(int base_hwmon_idx);
static int ADC_Init(void);
static void ADC_Deinit(void);

/* Utility functions */
static int is_dir_or_link(const char* fullpath, const struct dirent* de);
static void trim_ws(char* s);
static inline void timespec_add_ms(struct timespec* ts, uint32_t ms);
static inline void welford_update(float* mean, uint64_t* n, float x);
static inline void format_ts_yyyymmdd_hhmmss_mmm(char* out_buf, size_t out_sz, TSCache* cache);

/* Monitor thread */
static void* monitor_thread(void* arg);

/* Logger operations */
static int open_new_file(ADCLogger* lg);
static inline void rotate_if_needed(ADCLogger* lg, size_t next_len);
static void* adc_logger_thread(void* arg);

/* Measurement helpers */
static float read_current_line(uint8_t line);
static float read_voltage_line(uint8_t line);

/* Directory management */
static int check_folder_exists(const char* folder_path);
static int adc_create_folder(const char* folder_path);
static int create_adc_drop_dir(char* cre_path);
static int create_adc_dir(char* cre_path);

/******************************************************************************
 * GLOBAL STATE CONTROL FUNCTIONS
 *****************************************************************************/

/**
 * @brief Set IGN_ON global flag
 * @param v Value (0=OFF, 1=ON)
 */
void adc_set_ign_on(int v) {
    IGN_ON = (v ? 1 : 0);
}

/**
 * @brief Set WAKE_UP global flag
 * @param v Value (0=OFF, 1=ON)
 */
void adc_set_wake_up(int v) {
    WAKE_UP = (v ? 1 : 0);
}

/**
 * @brief Get IGN_ON global flag
 * @return Current value (0 or 1)
 */
int adc_get_ign_on(void) {
    return IGN_ON;
}

/**
 * @brief Get WAKE_UP global flag
 * @return Current value (0 or 1)
 */
int adc_get_wake_up(void) {
    return WAKE_UP;
}

/******************************************************************************
 * PRIVATE UTILITY FUNCTIONS
 *****************************************************************************/

/**
 * @brief Read integer value from sysfs file descriptor
 * @param fd File descriptor (must be opened with O_RDONLY)
 * @return Integer value read, -1 on error
 */
static int32_t read_sysfs_int(int fd) {
    if (fd < 0)
        return -1;

    (void)lseek(fd, 0, SEEK_SET);
    char buf[32];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    if (n <= 0)
        return -1;

    buf[n] = '\0';
    errno = 0;
    char* endp = NULL;
    long v = strtol(buf, &endp, 10);

    if (errno != 0 || endp == buf)
        return -1;
    if (v < INT32_MIN || v > INT32_MAX)
        return -1;

    return (int32_t)v;
}

/**
 * @brief Check if directory entry is a directory or symbolic link
 * @param fullpath Full path to entry
 * @param de Directory entry structure
 * @return 1 if directory or link, 0 otherwise
 */
static int is_dir_or_link(const char* fullpath, const struct dirent* de) {
    if (de->d_type == DT_DIR || de->d_type == DT_LNK)
        return 1;

    if (de->d_type == DT_UNKNOWN) {
        struct stat st;
        if (stat(fullpath, &st) == 0) {
            return S_ISDIR(st.st_mode) || S_ISLNK(st.st_mode);
        }
    }
    return 0;
}

/**
 * @brief Trim trailing whitespace from string
 * @param s String to trim (modified in place)
 */
static void trim_ws(char* s) {
    if (!s)
        return;

    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' ||
                     s[n - 1] == ' ' || s[n - 1] == '\t')) {
        s[--n] = '\0';
    }
}

/**
 * @brief Add milliseconds to timespec structure
 * @param ts Timespec to modify
 * @param ms Milliseconds to add
 */
static inline void timespec_add_ms(struct timespec* ts, uint32_t ms) {
    ts->tv_sec += ms / 1000U;
    ts->tv_nsec += (long)(ms % 1000U) * 1000000L;
    if (ts->tv_nsec >= 1000000000L) {
        ts->tv_sec += 1;
        ts->tv_nsec -= 1000000000L;
    }
}

/**
 * @brief Update running mean using Welford's algorithm
 * @param mean Pointer to current mean (updated)
 * @param n Pointer to sample count (incremented)
 * @param x New sample value
 */
static inline void welford_update(float* mean, uint64_t* n, float x) {
    (*n)++;
    float delta = x - *mean;
    *mean += delta / (float)(*n);
}

/**
 * @brief Format timestamp with millisecond precision using cache
 * @param out_buf Output buffer (minimum 24 bytes)
 * @param out_sz Output buffer size
 * @param cache Timestamp cache structure
 * @note Format: YYYYMMDD_HHMMSS_mmm
 * @note Cache avoids repeated strftime calls for same second
 */
static inline void format_ts_yyyymmdd_hhmmss_mmm(char* out_buf, size_t out_sz, TSCache* cache) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    int msec = (int)(ts.tv_nsec / 1000000L);

    if (cache->cached_sec != ts.tv_sec) {
        struct tm tm;
        localtime_r(&ts.tv_sec, &tm);
        snprintf(cache->sec_prefix, sizeof(cache->sec_prefix),
                 "%04d%02d%02d_%02d%02d%02d_",
                 tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                 tm.tm_hour, tm.tm_min, tm.tm_sec);
        cache->cached_sec = ts.tv_sec;
    }

    snprintf(out_buf, out_sz, "%s%03d", cache->sec_prefix, msec);
}

/******************************************************************************
 * ADC SYSFS DISCOVERY AND INITIALIZATION
 *****************************************************************************/

/**
 * @brief Find first INA238 hwmon device
 * @return Hwmon index number, -1 if not found
 * @note Searches /sys/class/hwmon for devices with name containing "ina238"
 */
static int find_first_ina238(void) {
    const char* base = "/sys/class/hwmon";
    DIR* d = opendir(base);
    if (!d)
        return -1;

    int min_idx = INT_MAX;
    struct dirent* de;

    while ((de = readdir(d)) != NULL) {
        if (strncmp(de->d_name, "hwmon", 5) != 0)
            continue;

        char fullpath[PATH_MAX];
        snprintf(fullpath, sizeof(fullpath), "%s/%s", base, de->d_name);
        if (!is_dir_or_link(fullpath, de))
            continue;

        int idx = -1;
        if (sscanf(de->d_name + 5, "%d", &idx) != 1 || idx < 0)
            continue;

        char name_path[PATH_MAX];
        snprintf(name_path, sizeof(name_path), "%s/%s/name", base, de->d_name);
        int fd = open(name_path, O_RDONLY);
        if (fd < 0)
            continue;

        char namebuf[128] = { 0 };
        ssize_t r = read(fd, namebuf, sizeof(namebuf) - 1);
        close(fd);
        if (r <= 0)
            continue;

        namebuf[r] = '\0';
        trim_ws(namebuf);

        if (strstr(namebuf, "ina238") != NULL) {
            if (idx < min_idx)
                min_idx = idx;
        }
    }
    closedir(d);

    return (min_idx == INT_MAX) ? -1 : min_idx;
}

/**
 * @brief Validate OF-node registers for INA238 devices
 * @return 0 on success, -1 on failure
 * @note Checks that IGN device is at 0x40 and SLEEP device is at 0x41
 */
static int validate_of_nodes(void) {
    int fd = open("/sys/bus/i2c/devices/32-0040/of_node/reg", O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "open(%s) failed: %s\n",
                "/sys/bus/i2c/devices/32-0040/of_node/reg", strerror(errno));
        return -1;
    }

    uint8_t d[4] = { 0 };
    ssize_t n = read(fd, d, sizeof(d));
    close(fd);
    if (n <= 0 || d[3] != 0x40)
        return -1;

    fd = open("/sys/bus/i2c/devices/32-0041/of_node/reg", O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "open(%s) failed: %s\n",
                "/sys/bus/i2c/devices/32-0041/of_node/reg", strerror(errno));
        return -1;
    }

    memset(d, 0, sizeof(d));
    n = read(fd, d, sizeof(d));
    close(fd);
    if (n <= 0 || d[3] != 0x41)
        return -1;

    return 0;
}

/**
 * @brief Open sysfs paths for voltage and current measurement
 * @param base_hwmon_idx Base hwmon index (IGN=base, SLEEP=base+1)
 * @return 0 on success, -1 on failure
 * @note Opens file descriptors for in1_input (voltage), curr1_input (current),
 * and in0_input (sleep shunt voltage)
 */
static int adc_open_paths(int base_hwmon_idx) {
    for (int line = 0; line <= 1; ++line) {
        int idx = base_hwmon_idx + line;
        char path_v[PATH_MAX], path_c[PATH_MAX], path_slp_shuntv[PATH_MAX];

        snprintf(path_v, sizeof(path_v), "/sys/class/hwmon/hwmon%d/in1_input", idx);
        snprintf(path_c, sizeof(path_c), "/sys/class/hwmon/hwmon%d/curr1_input", idx);
        if (line == 1)
            snprintf(path_slp_shuntv, sizeof(path_slp_shuntv),
                     "/sys/class/hwmon/hwmon%d/in0_input", idx);

        g_fd_volt[line] = open(path_v, O_RDONLY);
        if (g_fd_volt[line] < 0) {
            fprintf(stderr, "open(%s) failed: %s\n", path_v, strerror(errno));
        }

        g_fd_curr[line] = open(path_c, O_RDONLY);
        if (g_fd_curr[line] < 0) {
            fprintf(stderr, "open(%s) failed: %s\n", path_c, strerror(errno));
        }

        if (line == 1) {
            g_fd_sleepvltg = open(path_slp_shuntv, O_RDONLY);
            if (g_fd_sleepvltg < 0) {
                fprintf(stderr, "open(%s) failed: %s\n", path_slp_shuntv, strerror(errno));
            }
        }
    }
    return (g_fd_volt[0] >= 0) ? 0 : -1;
}

/**
 * @brief Initialize ADC system (internal)
 * @return 0 on success, negative error code on failure
 * @retval 0 Success
 * @retval -1 OF-node validation failed
 * @retval -2 No INA238 device found
 * @retval -3 Failed to open sysfs attributes
 */
static int ADC_Init(void) {
    if (g_initialized)
        return 0;

    int base = find_first_ina238();
    if (base < 0) {
        fprintf(stderr, "ADC_Init: no INA238 hwmon device found\n");
        return -2;
    }

    if (validate_of_nodes() != 0) {
        fprintf(stderr, "ADC_Init: OF-node validation failed\n");
        return -1;
    }

    printf("Base INA238 hwmon index: %d\n", base);

    if (adc_open_paths(base) != 0) {
        fprintf(stderr, "ADC_Init: failed to open sysfs attributes\n");
        return -3;
    }

    /*environmental varibles, taking value from init script*/
    char *resister;
    resister = getenv("SLEEP_RESIST0R");
    if (resister) sleep_resiste_val = strtoull(resister, NULL, 10);    

    resister = getenv("SLEEP_CURRENT_LIMIT");
    if (resister) sleep_current_limit = strtoull(resister, NULL, 10);

    g_initialized = 1;
    return 0;
}

/**
 * @brief Deinitialize ADC system (internal)
 */
static void ADC_Deinit(void) {
    for (int i = 0; i <= 1; ++i) {
        if (g_fd_volt[i] >= 0) {
            close(g_fd_volt[i]);
            g_fd_volt[i] = -1;
        }
        if (g_fd_curr[i] >= 0) {
            close(g_fd_curr[i]);
            g_fd_curr[i] = -1;
        }
    }
    if (g_fd_sleepvltg >= 0) {
        close(g_fd_sleepvltg);
        g_fd_sleepvltg = -1;
    }
    g_initialized = 0;
}

/******************************************************************************
 * PUBLIC ADC SYSTEM FUNCTIONS
 *****************************************************************************/

/**
 * @brief Initialize ADC system (must be called once before any operations)
 * @return 0 on success, negative error code on failure
 */
int adc_system_init(void) {
    return ADC_Init();
}

/**
 * @brief Deinitialize ADC system (call at shutdown)
 */
void adc_system_deinit(void) {
    ADC_Deinit();
}

/******************************************************************************
 * ADC MEASUREMENT FUNCTIONS
 *****************************************************************************/

/**
 * @brief Measure voltage on specified ADC line
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @return Voltage in millivolts (mV), -1 on error
 */
int32_t ADC_Measure_Voltage(uint8_t line) {
    if (!g_initialized || line > 1)
        return -1;

    pthread_mutex_lock(&g_volt_lock[line]);
    int32_t v = read_sysfs_int(g_fd_volt[line]);
    pthread_mutex_unlock(&g_volt_lock[line]);

    return v;
}

/**
 * @brief Measure current on specified ADC line
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @return Current in milliamperes (mA), -1 on error
 */
int32_t ADC_Measure_Current(uint8_t line) {
    if (!g_initialized || line > 1)
        return -1;

    pthread_mutex_lock(&g_curr_lock[line]);
    int32_t c = read_sysfs_int(g_fd_curr[line]);
    pthread_mutex_unlock(&g_curr_lock[line]);

    return c;
}

/**
 * @brief Measure sleep shunt voltage
 * @return Shunt voltage in millivolts (mV), -1 on error
 */
int32_t ADC_Measure_sleepvltg(void) {
    if (!g_initialized)
        return -1;

    pthread_mutex_lock(&g_slpvltg_lock);
    int32_t c = read_sysfs_int(g_fd_sleepvltg);
    pthread_mutex_unlock(&g_slpvltg_lock);

    return c;
}

/**
 * @brief Read current in amperes from specified line
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @return Current in amperes (A), 0.0 on error
 */
static float read_current_line(uint8_t line) {
    int32_t ma = ADC_Measure_Current(line);
    if (ma < 0)
        return 0.0f;
    return (float)ma / 1000.0f;
}

/**
 * @brief Read voltage in volts from specified line
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @return Voltage in volts (V), 0.0 on error
 */
static float read_voltage_line(uint8_t line) {
    int32_t mv = ADC_Measure_Voltage(line);
    if (mv < 0)
        return 0.0f;
    return (float)mv / 1000.0f;
}

/******************************************************************************
 * SLEEP CURRENT MEASUREMENT
 *****************************************************************************/

/**
 * @brief Measure shunt voltage for sleep current calculation
 * @return Sleep current in microamperes (µA)
 * @note Controls GPIO to switch to sleep measurement mode
 * @note Applies offset compensation from calibration file
 */
float measure_shunt_vltg(void) {
    float flt_measuredsleepcurrent = 0.0f;
    float flt_sleepinaoffset = 0.0f;

    Gpio_SetPinValue(OUT_CHIP, 1, e_Gpio_Posn_8); // Sleep
    Gpio_SetPinValue(OUT_CHIP, 0, e_Gpio_Posn_11); // IGN
    printf("INA Current %dmA after sleep switch enable \n",ADC_Measure_Current(0));
    usleep(500000); // 500ms settling time
    printf("INA Current %dmA before sleep mesurement \n",ADC_Measure_Current(0));
    int int_shntvltg = ADC_Measure_sleepvltg();

    if (int_shntvltg != 0x0) {
        if (g_sleep_flag == 0) {
            flt_sleepinaoffset = read_offset();
            printf("[sleep] Sleep offset current from File: %f µA\n", flt_sleepinaoffset);
        }
        flt_measuredsleepcurrent = (float)((int_shntvltg * 1000) / sleep_resiste_val) - flt_sleepinaoffset;
        printf("[sleep] Measured sleep/offset current: %f µA, shunt voltage: %d mV\n",
               flt_measuredsleepcurrent, int_shntvltg);
    }

    printf("INA Current %dmA After sleep mesurement done\n",ADC_Measure_Current(0));
    Gpio_SetPinValue(OUT_CHIP, 1, e_Gpio_Posn_11); // IGN
    printf("INA Current %dmA After IGN switch ON \n",ADC_Measure_Current(0));
    usleep(500000); //TODO not require can remove
    printf("INA Current %dmA Delay to settle the current \n",ADC_Measure_Current(0));
    Gpio_SetPinValue(OUT_CHIP, 0, e_Gpio_Posn_8); // Sleep
    printf("INA Current %dmA after sleep switch OFF \n",ADC_Measure_Current(0));

    return flt_measuredsleepcurrent;
}

/**
 * @brief Measure sleep current with offset compensation
 * @return Sleep current in microamperes (µA)
 * @note Only measures if IGN current is low and CAN wakeup is inactive
 */
float sleep_current_measure(void) {
    int32_t int32_ignoffsetcurrent = 0;
    float flt_sleepcur = 0.0f;

    int32_ignoffsetcurrent = ADC_Measure_Current(0);
    printf("[sleep] Measured IGN current Before sleep Measurement: %d mA\n", int32_ignoffsetcurrent);

    if ((int32_ignoffsetcurrent < sleep_current_limit) && (b_StartCanWakeupFrames == false)) {
        printf("[sleep] Sleep Measurement Started\n");
        flt_sleepcur = measure_shunt_vltg();
    }

    return flt_sleepcur;
}

/**
 * @brief Measure and store sleep current offset
 * @return 1 if measurement performed, 0 if skipped or error
 * @note Reads flag from /run/media/mmcblk0p1/sleep_var.txt
 * @note Writes measured offset to second line of file
 */
int Measure_sleep_offset(void) {
    FILE* fp = fopen("/run/media/mmcblk0p1/sleep_var.txt", "r+");
    char buffer[256];
    float flt_sleep_current = 0.0f;

    if (!fp) {
        perror("[sleep] Failed to open sleep_var.txt, File not Existed \n");
        return 0;
    }

    if (fscanf(fp, "%d", &g_sleep_flag) != 1) {
        printf("[sleep] Failed to read flag value\n");
        fclose(fp);
        return 0;
    }

    if (g_sleep_flag == 1) {
        if (fgets(buffer, sizeof(buffer), fp) == NULL) {
            printf("File missing second line\n");
        } else {
            fseek(fp, ftell(fp), SEEK_SET);
            flt_sleep_current = sleep_current_measure();
            fprintf(fp, "%f\n", flt_sleep_current);
        }
        // Reset flag
        fseek(fp, 0, SEEK_SET);
        fprintf(fp, "0\n");
    } else {
        printf("[ sleep offset ] Sleep flag : 0 ( 1. Already Measured or 2.Not wanted to Measure ) \n");
        fclose(fp);
        return 0;
    }

    fclose(fp);
    return g_sleep_flag;
}

/**
 * @brief Read stored sleep current offset from file
 * @return Offset value in microamperes (µA), -1 on error
 * @note Reads from /run/media/mmcblk0p1/sleep_var.txt (second line)
 */
float read_offset(void) {
    char buffer[256];
    float flt_sleep_offset_value = 0.0f;

    FILE* fp = fopen("/run/media/mmcblk0p1/sleep_var.txt", "r");
    if (!fp) {
        perror("[sleep] Failed to open sleep_var.txt for offset value read\n");
        return -1.0f;
    }

    if (fgets(buffer, sizeof(buffer), fp) == NULL) {
        printf("File is empty or missing first line\n");
        fclose(fp);
        return -1.0f;
    }

    if (fgets(buffer, sizeof(buffer), fp) == NULL) {
        printf("No second line found\n");
        fclose(fp);
        return -1.0f;
    }

    sscanf(buffer, "%f", &flt_sleep_offset_value);
    fclose(fp);

    return flt_sleep_offset_value;
}

/******************************************************************************
 * DIRECTORY MANAGEMENT
 *****************************************************************************/

/**
 * @brief Check if folder exists
 * @param folder_path Path to check
 * @return 1 if exists, 0 otherwise
 */
static int check_folder_exists(const char* folder_path) {
    struct stat stat_info;

    if (stat(folder_path, &stat_info) == 0) {
        if (S_ISDIR(stat_info.st_mode)) {
            printf("Folder exists: %s\n", folder_path);
            return 1;
        }
    }
    return 0;
}

/**
 * @brief Create folder if it doesn't exist
 * @param folder_path Path to create
 * @return 1 on success, -1 on failure
 */
static int adc_create_folder(const char* folder_path) {
    if (check_folder_exists(folder_path) == 0) {
        if (mkdir(folder_path, 0777) == 0) {
            return 1;
        } else {
            perror("Error creating folder");
            return -1;
        }
    }
    return 1;
}

/**
 * @brief Create ADC drop directory
 * @param cre_path Output buffer for created path
 * @return 1 on success, negative on failure
 */
static int create_adc_drop_dir(char* cre_path) {
    const char* folder_name = "adc_info";
    char TempFilePath[FILE_PATH_SIZE] = "";

    SD_GetFolderPath(TempFilePath);
    sprintf(cre_path, "%s/%s", TempFilePath, folder_name);

    return adc_create_folder(cre_path);
}

/**
 * @brief Create ADC log directory
 * @param cre_path Output buffer for created path
 * @return 1 on success, negative on failure
 */
static int create_adc_dir(char* cre_path) {
    const char* folder_name = "adc_log";
    char TempFilePath[FILE_PATH_SIZE] = "";

    SD_GetFolderPath(TempFilePath);
    sprintf(cre_path, "%s/%s", TempFilePath, folder_name);

    return adc_create_folder(cre_path);
}

/**
 * @brief Ensure directory exists (create if needed)
 * @param path Directory path
 * @return 0 on success, negative error code on failure
 */
int ensure_dir_exists(const char* path) {
    if (!path || !*path)
        return -EINVAL;

    struct stat st;
    if (stat(path, &st) == 0) {
        if (S_ISDIR(st.st_mode))
            return 0;
        return -ENOTDIR;
    }

    if (mkdir(path, 0777) == 0)
        return 0;

    return -errno;
}

/**
 * @brief Generate timestamp-based filename
 * @param out Output buffer for filename
 * @param out_sz Output buffer size
 * @note Format: YYYYMMDD_HHMMSS_mmm.csv
 */
void make_timestamp_filename(char* out, size_t out_sz) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    time_t sec = ts.tv_sec;
    struct tm tm;
    localtime_r(&sec, &tm);
    long msec = ts.tv_nsec / 1000000L;

    snprintf(out, out_sz, "%04d%02d%02d_%02d%02d%02d_%03ld.csv",
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec, msec);
}

/******************************************************************************
 * CURRENT MONITOR - LOGGING
 *****************************************************************************/

/**
 * @brief Rotate log file (create new file when size limit reached)
 * @param m Pointer to CurrentMonitor structure
 * @return 0 on success, negative error code on failure
 * @note Caller must hold m->lock
 */
int monitor_log_rotate(CurrentMonitor* m) {
    if (m->log_fp) {
        fflush(m->log_fp);
        fclose(m->log_fp);
        m->log_fp = NULL;
    }

    char fname[LOG_PATH_MAX];
    char fullpath[LOG_PATH_MAX];
    make_timestamp_filename(fname, sizeof(fname));
    snprintf(fullpath, sizeof(fullpath), "%s/%s", m->log_dir, fname);

    m->log_fp = fopen(fullpath, "a");
    if (!m->log_fp) {
        m->log_enabled = 0;
        m->log_path[0] = '\0';
        m->log_bytes = 0;
        return -errno;
    }

    // Write CSV header
    fprintf(m->log_fp, "ts,c_volt,c_cur,min_cur,max_cur,avg_cur,rst_cnt\n");
    fflush(m->log_fp);

    snprintf(m->log_path, sizeof(m->log_path), "%s", fullpath);
    m->log_bytes = ftell(m->log_fp);

    return 0;
}

/**
 * @brief Open log file for current monitor
 * @param m Pointer to CurrentMonitor structure
 * @param dir Log directory path
 * @return 0 on success, negative error code on failure
 */
int monitor_log_open(CurrentMonitor* m, const char* dir) {
    if (!m || !dir || !*dir)
        return -EINVAL;

    pthread_mutex_lock(&m->lock);

    if (m->log_fp) {
        pthread_mutex_unlock(&m->lock);
        return -EBUSY;
    }

    int rc = ensure_dir_exists(dir);
    if (rc != 0) {
        pthread_mutex_unlock(&m->lock);
        return rc;
    }

    snprintf(m->log_dir, sizeof(m->log_dir), "%s", dir);

    rc = monitor_log_rotate(m);
    if (rc != 0) {
        pthread_mutex_unlock(&m->lock);
        return rc;
    }

    m->log_enabled = 1;
    pthread_mutex_unlock(&m->lock);

    return 0;
}

/**
 * @brief Close log file for current monitor
 * @param m Pointer to CurrentMonitor structure
 */
void monitor_log_close(CurrentMonitor* m) {
    if (!m)
        return;

    pthread_mutex_lock(&m->lock);

    if (m->log_fp) {
        fflush(m->log_fp);
        fclose(m->log_fp);
        m->log_fp = NULL;
    }

    m->log_enabled = 0;
    m->log_dir[0] = '\0';
    m->log_path[0] = '\0';
    m->log_bytes = 0;

    pthread_mutex_unlock(&m->lock);
}

/**
 * @brief Close global monitor log (wrapper)
 */
void monitor_log_close_w(void) {
    monitor_log_close(&mon);
}

/**
 * @brief Write data sample to log file
 * @param m Pointer to CurrentMonitor structure
 * @param time_stamp Timestamp string (YYYYMMDD_HHMMSS_mmm)
 * @param voltage_A Voltage in volts (V)
 * @param current_A Current in amperes (A)
 * @param min_cur Minimum current snapshot (A)
 * @param max_cur Maximum current snapshot (A)
 * @param avg_cur Average current snapshot (A)
 * @param rst_cnt Reset count snapshot
 */
void monitor_log_write_drop(CurrentMonitor* m, char* time_stamp,
                            float voltage_A, float current_A,
                            float min_cur, float max_cur,
                            float avg_cur, uint32_t rst_cnt) {
    if (!m)
        return;

    char line[500];
    int want_len = snprintf(line, sizeof(line),
                            "%s,%.6f,%.6f,%.6f,%.6f,%.6f,%u\n",
                            time_stamp, voltage_A, current_A,
                            min_cur, max_cur, avg_cur, (unsigned)rst_cnt);

    if (want_len <= 0)
        return;

    size_t line_len = (size_t)((want_len >= (int)sizeof(line)) ? strlen(line) : want_len);

    pthread_mutex_lock(&m->lock);

    if (!m->log_enabled || !m->log_fp) {
        pthread_mutex_unlock(&m->lock);
        return;
    }

    // Rotate if needed
    if (m->log_bytes + (uint64_t)line_len >= LOG_ROLL_BYTES) {
        if (monitor_log_rotate(m) != 0) {
            // Continue with current file on rotation failure
        }
    }

    // Write header for new file
    if (m->log_bytes == 0) {
        const char* header = "ts,c_volt,c_cur,min_cur,max_cur,avg_cur,rst_cnt\n";
        size_t header_len = strlen(header);
        size_t hw = fwrite(header, 1, header_len, m->log_fp);

        if (hw != header_len) {
            m->log_enabled = 0;
            fflush(m->log_fp);
            fclose(m->log_fp);
            m->log_fp = NULL;
            m->log_bytes = 0;
            pthread_mutex_unlock(&m->lock);
            return;
        }
        m->log_bytes += (uint64_t)hw;
    }

    // Write data line
    size_t written = fwrite(line, 1, line_len, m->log_fp);
    if (written != line_len) {
        int saved = errno;
        if (ferror(m->log_fp))
            clearerr(m->log_fp);

        if (saved == ENOSPC || saved == EIO) {
            m->log_enabled = 0;
            fflush(m->log_fp);
            fclose(m->log_fp);
            m->log_fp = NULL;
            m->log_bytes = 0;
        }
        pthread_mutex_unlock(&m->lock);
        return;
    }

    m->log_bytes += (uint64_t)written;
    pthread_mutex_unlock(&m->lock);
}

/******************************************************************************
 * CURRENT MONITOR - THREAD
 *****************************************************************************/

/**
 * @brief Current monitor thread function
 * @param arg Pointer to CurrentMonitor structure
 * @return NULL
 * @note Implements state machine: IDLE → RAMP_UP → ACTIVE → RAMP_DOWN
 */
static void* monitor_thread(void* arg) {
    CurrentMonitor* m = (CurrentMonitor*)arg;
    bool prev_vbat = false;
    //bool prev_wake = false;
    bool prev_active = false;

    const uint32_t period_ms = SAMPLE_PERIOD_MS;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    timespec_add_ms(&next, period_ms);

    while (1) {
        pthread_mutex_lock(&m->lock);
        if (!m->running) {
            pthread_mutex_unlock(&m->lock);
            break;
        }
        pthread_mutex_unlock(&m->lock);

        // Sleep until absolute deadline
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        timespec_add_ms(&next, period_ms);

        // Sample logic inputs
        bool vbat = (IGN_ON ? true : false);
        //bool wake = (WAKE_UP ? true : false);
        //bool active_now = (vbat && wake);
        bool active_now = (vbat);

        // Rising edge: IDLE → RAMP_UP
        if (!prev_active && active_now) {
            m->state = STATE_RAMP_UP;
            m->ramp_up_active = true;
            m->ramp_up_reset_count = 0;

            for (int i = 0; i < m->ramp_delay_ms; i++) {
                pthread_mutex_lock(&m->lock);
                if (!m->running) {
                    pthread_mutex_unlock(&m->lock);
                    break;
                }
                pthread_mutex_unlock(&m->lock);

                float cur = read_current_line(m->line);
                if (cur < m->threshold)
                    m->ramp_up_reset_count++;
                usleep(1000); // 1 ms
            }

            // Re-evaluate after ramp-up
            vbat = (IGN_ON ? true : false);
            //wake = (WAKE_UP ? true : false);
            //active_now = (vbat && wake);
            active_now = (vbat);
            m->state = active_now ? STATE_ACTIVE : STATE_IDLE;
            m->ramp_up_active = false;
        }

        // Falling edge: ACTIVE → RAMP_DOWN
        if (prev_active && !active_now) {
            m->state = STATE_RAMP_DOWN;
            m->ramp_down_active = true;
            m->ramp_down_reset_count = 0;

            for (int i = 0; i < m->ramp_down_delay_ms; i++) {
                pthread_mutex_lock(&m->lock);
                if (!m->running) {
                    pthread_mutex_unlock(&m->lock);
                    break;
                }
                pthread_mutex_unlock(&m->lock);

                float cur = read_current_line(m->line);
                if (cur < m->threshold)
                    m->ramp_down_reset_count++;
                usleep(1000); // 1 ms
            }

            // Re-evaluate after ramp-down
            vbat = (IGN_ON ? true : false);
            //wake = (WAKE_UP ? true : false);
            //active_now = (vbat && wake);
            active_now = (vbat);
            m->state = active_now ? STATE_ACTIVE : STATE_IDLE;
            m->ramp_down_active = false;
        }

        // ACTIVE state sampling
        if (m->state == STATE_ACTIVE && active_now) {
            float cur = read_current_line(m->line);
            float vol = read_voltage_line(m->line);

            if((get_tps_voltagesource()) == 0x00)
            {
                vol = read_voltage_line(m->line);
            }
            else
            {
                vol = ads_wrapper(); // ads voltage [TPS]
            }
            if(vol > 19000)
            {
                printf("[ADC_Monitor] Voltage : %d mv Exceedes the Limit (19v) So, Turning Off the IGN Switch \n", vol);
                // Control IGN switch GPIO
                Gpio_SetPinValue(OUT_CHIP,0, e_Gpio_Posn_11);
                // Update ADC global flag
                adc_set_ign_on(false);
            }

            pthread_mutex_lock(&m->lock);

            if (cur < m->threshold)
                m->active_reset_count++;

            if (m->current_count == 0) {
                m->current_min = cur;
                m->current_max = cur;
                m->current_avg = cur;
                m->current_count = 1;
            } else {
                if (cur < m->current_min)
                    m->current_min = cur;
                if (cur > m->current_max)
                    m->current_max = cur;

                // Update running average
                uint64_t n = m->current_count + 1;
                m->current_avg += (cur - m->current_avg) / (float)n;
                m->current_count = n;
            }

            // Snapshot for logging
            float min_snap = m->current_min;
            float max_snap = m->current_max;
            float avg_snap = m->current_avg;
            uint32_t rst_cnt_snap = m->active_reset_count;

            pthread_mutex_unlock(&m->lock);

            // Build timestamp
            char ts_str[32];
            format_ts_yyyymmdd_hhmmss_mmm(ts_str, sizeof(ts_str), &m->ts_cache);

            // Write to log
            monitor_log_write_drop(m, ts_str, vol, cur, min_snap, max_snap, avg_snap, rst_cnt_snap);
        }

        // Update previous state
        prev_vbat = vbat;
        //prev_wake = wake;
        prev_active = active_now;
    }

    return NULL;
}

/******************************************************************************
 * CURRENT MONITOR - CONTROL
 *****************************************************************************/

/**
 * @brief Initialize current monitor structure
 * @param m Pointer to CurrentMonitor structure
 * @param line ADC line number (0=IGN, 1=SLEEP)
 * @param threshold Current threshold in amperes (A)
 * @param ramp_delay_ms Ramp-up delay in milliseconds
 */
void monitor_init(CurrentMonitor* m, uint8_t line, float threshold, int ramp_delay_ms) {
    memset(m, 0, sizeof(*m));
    m->threshold = threshold;
    m->ramp_delay_ms = ramp_delay_ms;
    m->ramp_down_delay_ms = ramp_delay_ms; // Same as ramp-up by default
    m->current_min = 1e9f;
    m->current_max = 0.0f;
    m->state = STATE_IDLE;
    m->running = false;
    m->started = false;
    m->line = line;

    m->log_enabled = 0;
    m->log_fp = NULL;
    m->log_dir[0] = '\0';
    m->log_path[0] = '\0';
    m->log_bytes = 0;

    pthread_mutex_init(&m->lock, NULL);
}

/**
 * @brief Start current monitor thread
 * @param m Pointer to CurrentMonitor structure
 * @return 0 on success, -EBUSY if already started, negative error code on failure
 */
int monitor_start(CurrentMonitor* m) {
    if (m->started)
        return -EBUSY;

    m->running = true;
    int rc = pthread_create(&m->thread_id, NULL, monitor_thread, m);
    if (rc != 0) {
        m->running = false;
        return -rc;
    }

    m->started = true;
    return 0;
}

/**
 * @brief Stop current monitor thread
 * @param m Pointer to CurrentMonitor structure
 * @return 0 on success
 */
int monitor_stop(CurrentMonitor* m) {
    if (!m->started)
        return 0;

    pthread_mutex_lock(&m->lock);
    m->running = false;
    pthread_mutex_unlock(&m->lock);

    pthread_join(m->thread_id, NULL);
    m->started = false;
    g_test_started = false;

    return 0;
}

/**
 * @brief Start global monitor system
 * @return 0 on success, negative error code on failure
 */
int monitor_system_start(void) {
    return monitor_start(&mon);
}

/**
 * @brief Stop global monitor system
 * @return 0 on success
 */
int monitor_system_stop(void) {
    return monitor_stop(&mon);
}

/******************************************************************************
 * CURRENT MONITOR - STATISTICS
 *****************************************************************************/

/**
 * @brief Get minimum current observed
 * @return Minimum current in amperes (A), 0.0 if no samples
 */
float monitor_get_cur_min(void) {
    pthread_mutex_lock(&mon.lock);
    float v = (mon.current_count == 0) ? 0.0f : mon.current_min;
    pthread_mutex_unlock(&mon.lock);
    return v;
}

/**
 * @brief Get maximum current observed
 * @return Maximum current in amperes (A), 0.0 if no samples
 */
float monitor_get_cur_max(void) {
    pthread_mutex_lock(&mon.lock);
    float v = (mon.current_count == 0) ? 0.0f : mon.current_max;
    pthread_mutex_unlock(&mon.lock);
    return v;
}

/**
 * @brief Get average current
 * @return Average current in amperes (A), 0.0 if no samples
 */
float monitor_get_cur_avg(void) {
    pthread_mutex_lock(&mon.lock);
    float v = (mon.current_count == 0) ? 0.0f : mon.current_avg;
    pthread_mutex_unlock(&mon.lock);
    return v;
}

/**
 * @brief Get ramp-up reset count
 * @return Number of threshold violations during ramp-up
 */
uint32_t monitor_get_cur_ramp_up_reset(void) {
    return mon.ramp_up_reset_count;
}

/**
 * @brief Get ramp-down reset count
 * @return Number of threshold violations during ramp-down
 */
uint32_t monitor_get_cur_ramp_down_reset(void) {
    return mon.ramp_down_reset_count;
}

/**
 * @brief Get active state reset count
 * @return Number of threshold violations during active monitoring
 */
uint32_t monitor_get_cur_active_reset(void) {
    return mon.active_reset_count;
}

/******************************************************************************
 * ADC LOGGER - FILE OPERATIONS
 *****************************************************************************/

/**
 * @brief Open new log file for ADC logger
 * @param lg Pointer to ADCLogger structure
 * @return 0 on success, -1 on failure
 */
static int open_new_file(ADCLogger* lg) {
    if (!lg)
        return -1;

    // Close current file
    if (lg->fp) {
        fflush(lg->fp);
        int fd = fileno(lg->fp);
        if (fd >= 0)
            fdatasync(fd);
        fclose(lg->fp);
        lg->fp = NULL;
    }

    // Build filename with timestamp + index
    char ts_name[32];
    format_ts_yyyymmdd_hhmmss_mmm(ts_name, sizeof(ts_name), &lg->ts_cache);

    char path[512];
    snprintf(path, sizeof(path), "%s/%s_%u.csv", lg->dir, ts_name, lg->file_index);

    lg->fp = fopen(path, "w");
    if (!lg->fp) {
        fprintf(stderr, "Failed to open log '%s': %s\n", path, strerror(errno));
        return -1;
    }

    setvbuf(lg->fp, NULL, _IOFBF, FILE_BUFFER_BYTES);

    // Write CSV header
    int hdr = fprintf(lg->fp, "timestamp,VBAT_mV,Current_mA\n");
    if (hdr < 0) {
        fprintf(stderr, "Failed to write header\n");
        fclose(lg->fp);
        lg->fp = NULL;
        return -1;
    }

    lg->bytes_written = (uint64_t)hdr;
    lg->lines_since_flush = 0;

    struct timespec rt;
    clock_gettime(CLOCK_REALTIME, &rt);
    lg->last_fsync_ms = (uint64_t)rt.tv_sec * 1000ULL +
                        (uint64_t)(rt.tv_nsec / 1000000ULL);

    return 0;
}

/**
 * @brief Rotate log file if size threshold exceeded
 * @param lg Pointer to ADCLogger structure
 * @param next_len Size of next write
 */
static inline void rotate_if_needed(ADCLogger* lg, size_t next_len) {
    if (!lg || !lg->fp)
        return;

    if (lg->bytes_written + (uint64_t)next_len > LOG_ROLL_BYTES) {
        fflush(lg->fp);
        int fd = fileno(lg->fp);
        if (fd >= 0)
            fdatasync(fd);
        lg->file_index++;
        (void)open_new_file(lg);
    }
}

/******************************************************************************
 * ADC LOGGER - THREAD
 *****************************************************************************/

/**
 * @brief ADC logger thread function
 * @param arg Pointer to ADCLogger structure
 * @return NULL
 * @note Samples at fixed period, logs only when IGN_ON && WAKE_UP
 */
static void* adc_logger_thread(void* arg) {
    ADCLogger* lg = (ADCLogger*)arg;

    // Initialize timestamp cache
    lg->ts_cache.cached_sec = (time_t)-1;
    lg->ts_cache.sec_prefix[0] = '\0';

    // Open first file
    lg->file_index = 0;
    if (open_new_file(lg) != 0) {
        lg->running = 0;
        return NULL;
    }

    // Absolute-time schedule
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    timespec_add_ms(&next, lg->period_ms);

    while (lg->running) {
        bool vbat = (IGN_ON ? true : false);
        //bool wake = (WAKE_UP ? true : false);

        // Sleep to deadline
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        timespec_add_ms(&next, lg->period_ms);

        // Only sample when both signals active
        //if (vbat && wake) {
        if (vbat) {
            char ts_str[32];
            int32_t mv = 0;
            format_ts_yyyymmdd_hhmmss_mmm(ts_str, sizeof(ts_str), &lg->ts_cache);

            //int32_t mv = ADC_Measure_Voltage(lg->adc_line);
            if((get_tps_voltagesource()) == 0x00)
            {
                mv = ADC_Measure_Voltage(lg->adc_line); /* Convert to 0-based */
            }
            else
            {
                mv = ads_wrapper();
            }
            if(mv > 19000)
            {
                printf("[ADC_Logger] Voltage : %d mv Exceedes the Limit (19v) So, Turning Off the IGN Switch \n", mv);
                // Control IGN switch GPIO
                Gpio_SetPinValue(OUT_CHIP,0, e_Gpio_Posn_11);
                // Update ADC global flag
                adc_set_ign_on(false);
            }
            
            int32_t ma = ADC_Measure_Current(lg->adc_line);

            char line[80];
            int len = snprintf(line, sizeof(line), "%s,%d,%d\n", ts_str, mv, ma);

            if (len > 0 && lg->fp) {
                rotate_if_needed(lg, (size_t)len);

                if (fwrite(line, 1, (size_t)len, lg->fp) == (size_t)len) {
                    lg->bytes_written += (uint64_t)len;
                    lg->lines_since_flush++;

                    // Periodic flush
                    if (lg->lines_since_flush >= lg->flush_every_lines) {
                        fflush(lg->fp);
                        lg->lines_since_flush = 0;
                    }

                    // Periodic sync
                    struct timespec rt;
                    clock_gettime(CLOCK_REALTIME, &rt);
                    uint64_t now_ms = (uint64_t)rt.tv_sec * 1000ULL +
                                      (uint64_t)(rt.tv_nsec / 1000000ULL);

                    if (now_ms - lg->last_fsync_ms >= FDATASYNC_INTERVAL_MS) {
                        int fd = fileno(lg->fp);
                        if (fd >= 0)
                            fdatasync(fd);
                        lg->last_fsync_ms = now_ms;
                    }
                } else {
                    fprintf(stderr, "Log write failed: %s; reopening file\n", strerror(errno));
                    (void)open_new_file(lg);
                }
            }
        }
    }

    // Final flush and sync
    if (lg->fp) {
        fflush(lg->fp);
        int fd = fileno(lg->fp);
        if (fd >= 0)
            fdatasync(fd);
        fclose(lg->fp);
        lg->fp = NULL;
    }

    return NULL;
}

/******************************************************************************
 * ADC LOGGER - CONTROL
 *****************************************************************************/

/**
 * @brief Start high-speed ADC logger
 * @param lg Pointer to ADCLogger structure
 * @param dir Log directory path
 * @param adc_line ADC line to log (0=IGN, 1=SLEEP)
 * @param flush_every_lines Flush buffer every N lines (0 = use default 200)
 * @return 0 on success, -1 on failure
 */
int ADCLogger_Start(ADCLogger* lg, const char* dir, uint8_t adc_line,
                    uint32_t flush_every_lines) {
    if (!lg || !dir)
        return -1;

    memset(lg, 0, sizeof(*lg));
    snprintf(lg->dir, sizeof(lg->dir), "%s", dir);
    lg->adc_line = adc_line;
    lg->period_ms = SAMPLE_PERIOD_MS;
    lg->flush_every_lines = (flush_every_lines == 0) ? 200 : flush_every_lines;
    lg->running = 1;

    int rc = pthread_create(&lg->thread, NULL, adc_logger_thread, lg);
    if (rc != 0) {
        fprintf(stderr, "pthread_create failed: %s\n", strerror(rc));
        lg->running = 0;
        return -1;
    }

    return 0;
}

/**
 * @brief Stop ADC logger
 * @param lg Pointer to ADCLogger structure
 */
void ADCLogger_Stop(ADCLogger* lg) {
    if (!lg->running)
        return;

    lg->running = 0;
    g_logger_started = false;
    pthread_join(lg->thread, NULL);
}

/**
 * @brief Stop global ADC logger (wrapper)
 */
void ADC_Logger_stop_E(void) {
    ADCLogger_Stop(&logger);
}

/**
 * @file adc.c (continued)
 * @brief ADC monitoring and logging implementation for INA238 sensors
 */

/******************************************************************************
 * TOKEN PROCESSING (CONTINUED)
 *****************************************************************************/

/**
 * @brief Initialize and configure monitor system from token
 * @param u8_TokenBuffer Token buffer containing configuration
 * @param u16_BufferIndex Pointer to current buffer index (updated)
 * @note Token format: 1C:sub_type,param1,param2,...
 */
void monitor_system_init(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex) {
    uint8_t* u8_TempResultBuff;
    uint16_t* u16_TempResultBuffIndex;
    uint16_t u16_LocalBuffCnt = 0;
    uint16_t u16_DataLen = 0;
    uint16_t u16_Threshold = 0;
    uint16_t u16_Ramp_up_Time = 0;
    uint8_t u8_line;
    int rc;
    SDCard_Token_1C_SubTypes Type_Mesurement_Log_Mon;
    float Threshold;
    int ret = 0;

    ResultFormat_Length st_TestData;

    u8_TempResultBuff = SDCard_GetTestResultBuff();
    u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    *u16_BufferIndex += 2;
    u16_LocalBuffCnt = *u16_BufferIndex;

    // Find data length
    while (u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE) {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }
    u16_LocalBuffCnt = *u16_BufferIndex;

    Type_Mesurement_Log_Mon = (SDCard_Token_1C_SubTypes)
        SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    switch (Type_Mesurement_Log_Mon) {
        case SDCARD_TOKEN_1C_PASSING_THRESHOLD_RAMPDELAY: {
            // Token: 1C:1,threshold_mA,ramp_delay_ms
            u16_Threshold = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
            u16_LocalBuffCnt++;

            u16_Ramp_up_Time = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

            Threshold = (u16_Threshold / 1000.0f); // Convert mA to A

            if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffCnt) {
                if (!g_test_started && (Reset_flag == false)) {
                    char adc_drop_path[FILE_PATH_SIZE] = { "" };
                    ret = create_adc_drop_dir(adc_drop_path);

                    monitor_init(&mon, 0, Threshold, u16_Ramp_up_Time);
                    monitor_log_open(&mon, adc_drop_path);
                    rc = monitor_system_start();
                    if (rc == 0) {
                        g_test_started = true;
                    }
                }

                *u16_BufferIndex = u16_LocalBuffCnt;
                SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            } else {
                *u16_BufferIndex += u16_DataLen;
                SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 0);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            }
            break;
        }

        case SDCARD_TOKEN_1C_ADClOGGER: {
            // Token: 1C:2,adc_line
            u8_line = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

            if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffCnt) {
                if (!g_logger_started && (Reset_flag == false)) {
                    char adc_log_path[FILE_PATH_SIZE] = { "" };
                    ret = create_adc_dir(adc_log_path);
                    if (ret) {
                        ADCLogger_Start(&logger, adc_log_path, u8_line, FLUSH_EVERY_LINES);
                        g_logger_started = true;
                    }
                }

                *u16_BufferIndex = u16_LocalBuffCnt;
                SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 0);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            } else {
                *u16_BufferIndex += u16_DataLen;
                SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 0);
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
                u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
            }
            break;
        }

        default:
            break;
    }
}

/**
 * @brief Common ADC measurement function (unified logic).
 *
 * @details
 * **NEW in v2.5.0:** Single function for all ADC measurements.
 *
 * See adc_common.h for full documentation.
 */
adc_result_t adc_measure_common(uint8_t u8_SocId,
    uint8_t u8_Measureparam,
    uint8_t u8_Line)
{
    adc_result_t result = { 0, ADC_RESULT_SUCCESS };

    /* ═════════════════════════════════════════════════════════════════
     * Validate SOC type
     * ═════════════════════════════════════════════════════════════════ */

    if (u8_SocId != SOC_MASTER_VIP_JUP && u8_SocId != SOC_SLAVE_VOLCANO) {
        result.status = ADC_RESULT_INVALID_SOC;
        fprintf(stderr, "[adc_common] ERROR: Invalid SOC type %u\n", u8_SocId);
        return result;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Validate measurement parameter
     * ═════════════════════════════════════════════════════════════════ */

    if (u8_Measureparam != ADC_VOLTAGE && u8_Measureparam != ADC_CURRENT) {
        result.status = ADC_RESULT_INVALID_PARAM;
        fprintf(stderr, "[adc_common] ERROR: Invalid measurement parameter %u\n",
            u8_Measureparam);
        return result;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Handle Jupiter/VIP measurements
     * ═════════════════════════════════════════════════════════════════ */

    if (u8_SocId == SOC_MASTER_VIP_JUP) {
        /* ─────────────────────────────────────────────────────────────
         * Validate line number (1-2 for Jupiter/VIP)
         * ───────────────────────────────────────────────────────────── */
        if (u8_Line < 1 || u8_Line > 2) {
            result.status = ADC_RESULT_INVALID_LINE;
            fprintf(stderr, "[adc_common] ERROR: Invalid line %u for Jupiter/VIP "
                "(must be 1-2)\n", u8_Line);
            return result;
        }

        /* ─────────────────────────────────────────────────────────────
         * Handle voltage measurement
         * ───────────────────────────────────────────────────────────── */
        if (u8_Measureparam == ADC_VOLTAGE) {
            if (!IGN_ON) {
                result.status = ADC_RESULT_IGN_OFF;
                result.value = 0;
                /* Not an error - just return 0 when IGN is off */
                return result;
            }

            /* Initialize ADS ADC and measure voltage */
            if((get_tps_voltagesource()) == 0x00)
            {
                result.value = ADC_Measure_Voltage(u8_Line - 1); /* Convert to 0-based */
                printf("[ ADC ] IGN voltage %d \n",result.value);
            }
            else
            {
                result.value = ads_wrapper();
                /* Clamp negative values to zero */
                if (result.value < 0 || result.value < 100 || get_tps_reqvoltage() == 0) {
                    result.value = 0;
                }
                printf("[ TPS ] Ads voltage %d\n",result.value);
            }

            return result;
        }

        /* ─────────────────────────────────────────────────────────────
         * Handle current measurement
         * ───────────────────────────────────────────────────────────── */
        if (u8_Measureparam == ADC_CURRENT) {
            /* ═════════════════════════════════════════════════════════
             * Run current measurement (line 1)
             * ═════════════════════════════════════════════════════════ */
            if (u8_Line == ADC_RUN_CURRENT) {
                if (!IGN_ON ) {
                    result.status = ADC_RESULT_WAKE_OFF;
                    result.value = 0;
                    /* Not an error - just return 0 when conditions not met */
                    return result;
                }

                result.value = ADC_Measure_Current(ADC_RUN_CURRENT - 1);
                printf("[ ADC ] IGN Current %d \n",result.value);
                /* Clamp negative values to zero */
                if (result.value < 0) {
                    result.value = 0;
                }

                return result;
            }

            /* ═════════════════════════════════════════════════════════
             * Sleep current measurement (line 2)
             * ═════════════════════════════════════════════════════════ */
            if (u8_Line == ADC_SLEEP_CURRENT) {
                /* Initialize sleep state synchronization */
                if (sleep_state_init() != 0) {
                    result.status = ADC_RESULT_SLEEP_INIT_FAIL;
                    fprintf(stderr, "[adc_common] ERROR: Failed to init sleep_state\n");
                    return result;
                }

                pthread_mutex_t* lock = sleep_state_get_lock();
                pthread_cond_t* cond = sleep_state_get_cond();

                if (!lock || !cond) {
                    result.status = ADC_RESULT_SLEEP_INIT_FAIL;
                    fprintf(stderr, "[adc_common] ERROR: sleep_state not initialized\n");
                    return result;
                }

                /* Begin measurement (set active flag) */
                pthread_mutex_lock(lock);
                printf("[adc_common] Sleep measurement started\n");
                sleep_state_set_active_locked(true);
                pthread_mutex_unlock(lock);

                /* Perform measurement */
                float sleep_current = sleep_current_measure();

                /* Scale to microamperes (as requested by DVLab team) */
                uint32_t sleep_current_ua = (uint32_t)(sleep_current * 1000.0f);
                result.value = (int32_t)sleep_current_ua;

                /* End measurement (set inactive and notify waiters) */
                pthread_mutex_lock(lock);
                sleep_state_set_active_locked(false);
                printf("[adc_common] Sleep measurement completed (value=%d µA)\n",
                    result.value);
                pthread_cond_broadcast(cond);
                pthread_mutex_unlock(lock);

                return result;
            }
        }
    }

    /* ═════════════════════════════════════════════════════════════════
     * Handle Volcano measurements (UART-based)
     * ═════════════════════════════════════════════════════════════════ */

    if (u8_SocId == SOC_SLAVE_VOLCANO) {
        int32_t uart_status = uart_tx_rx(u8_Measureparam, u8_Line, ADC_OP);

        if (uart_status != 0) {
            result.status = ADC_RESULT_UART_FAIL;
            fprintf(stderr, "[adc_common] ERROR: UART communication failed "
                "(status=%d)\n", uart_status);
            return result;
        }

        /* For Volcano, the actual value is stored in a global buffer by
         * uart_tx_rx(). We return 0 here as the caller will read from
         * that buffer. */
        result.value = 0;
        return result;
    }

    /* Should never reach here (all cases handled above) */
    result.status = ADC_RESULT_INVALID_SOC;
    return result;
}

#if 0
/**
 * @brief Process ADC measurement token from SD card
 * @param u8_TokenBuffer Token buffer containing command
 * @param u16_BufferIndex Pointer to current buffer index (updated)
 * @note Token format varies by SoC and measurement type
 */
void ADC_MeasureParameter(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex) {
    ADC_Measurement_St st_Measure;
    ADC_Para_St st_add_para;
    int32_t i32_MeasuredValue = 0;
    int32_t status = 0;
    uint16_t u16_LocalBuffCnt = 0;
    uint16_t u16_DataLen = 0;
    uint8_t* u8_TempResultBuff;
    uint16_t* u16_TempResultBuffIndex;
    ResultFormat_Length st_TestData;
    uint32_t newsleepcurr = 0;

    u8_TempResultBuff = SDCard_GetTestResultBuff();
    u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    *u16_BufferIndex += 2;
    u16_LocalBuffCnt = *u16_BufferIndex;

    // Find data length
    while (u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE) {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }

    u16_LocalBuffCnt = *u16_BufferIndex;

    st_Measure.u8_SocId = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    st_Measure.u8_Measureparam = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    st_Measure.u8_Line = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer, &u16_LocalBuffCnt);

    switch (st_Measure.u8_SocId) {
        case SOC_MASTER_VIP_JUP: {
            if (st_Measure.u8_Line >= 1 && st_Measure.u8_Line < 3) {
                switch (st_Measure.u8_Measureparam) {
                    case ADC_VOLTAGE: {
                        st_add_para.u8_unit = ADC_VOLTAGE;
                        // Send voltage value if IGN is ON
                        if (IGN_ON) {
                            int ads_mV = ads_wrapper();
                            i32_MeasuredValue = ADC_Measure_Voltage(st_Measure.u8_Line - 1);
                            printf("[ ADC ] Ads voltage %d \n",ads_mV);
                            printf("[ ADC ] IGN voltage %d \n",i32_MeasuredValue);
                        } else {
                            i32_MeasuredValue = 0;
                        }
                        break;
                    }

                    case ADC_CURRENT: {
                        st_add_para.u8_unit = ADC_CURRENT;
                        if (st_Measure.u8_Line == ADC_RUN_CURRENT) {
                            if (IGN_ON && WAKE_UP) {
                                i32_MeasuredValue = ADC_Measure_Current(ADC_RUN_CURRENT - 1);
                            } else {
                                i32_MeasuredValue = 0;
                            }
                        } else if (st_Measure.u8_Line == ADC_SLEEP_CURRENT) {
                            // Sleep current measurement with synchronization
                            if (sleep_state_init() != 0) {
                                fprintf(stderr, "Failed to init sleep_state\n");
                                return;
                            }

                            pthread_mutex_t* lock = sleep_state_get_lock();
                            pthread_cond_t* cond = sleep_state_get_cond();

                            if (!lock || !cond) {
                                fprintf(stderr, "sleep_state not initialized\n");
                                return;
                            }

                            // Begin measurement
                            pthread_mutex_lock(lock);
                            printf("Sleep measurement started\n");
                            sleep_state_set_active_locked(true);
                            pthread_mutex_unlock(lock);

                            float sleep_current = sleep_current_measure();
                            // Scale to microamperes as requested by DVLab team
                            newsleepcurr = (uint32_t)(sleep_current * 1000000.0f);

                            // End measurement, set inactive and notify waiters
                            pthread_mutex_lock(lock);
                            sleep_state_set_active_locked(false);
                            printf("Sleep measurement completed\n");
                            pthread_cond_broadcast(cond);
                            pthread_mutex_unlock(lock);
                        }
                        break;
                    }

                    default:
                        break;
                }
            }
            break;
        }

        case SOC_SLAVE_VOLCANO: {
            // Read back from UART Rx buffer from Volcano
            status = uart_tx_rx(st_Measure.u8_Measureparam, st_Measure.u8_Line, ADC_OP);
            break;
        }

        default:
            break;
    }

    if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffCnt) {
        *u16_BufferIndex = u16_LocalBuffCnt;

        if (st_Measure.u8_Line != ADC_SLEEP_CURRENT) {
            SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 4);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

            if (i32_MeasuredValue < 0)
                i32_MeasuredValue = 0;

            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((i32_MeasuredValue & 0xFF000000) >> 24u);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((i32_MeasuredValue & 0xFF0000) >> 16u);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((i32_MeasuredValue & 0xFF00) >> 8u);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)(i32_MeasuredValue & 0xFF);
        } else if (st_Measure.u8_Line == ADC_SLEEP_CURRENT) {
            SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 4);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((newsleepcurr & 0xFF000000) >> 24u);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((newsleepcurr & 0x00FF0000) >> 16u);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((newsleepcurr & 0xFF00) >> 8u);
            u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = (uint8_t)((newsleepcurr & 0xFF));
        }
    } else {
        *u16_BufferIndex += u16_DataLen;
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_MEASURE_TOKENUPDATE_FAIL;
    }

    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
}
#endif

/**
 * @brief Measure ADC parameter from SD card token buffer.
 *
 * @details
 * **MODIFIED in v2.5.0:** Now uses adc_measure_common() for unified logic.
 *
 * Parses measurement parameters from token buffer and delegates to
 * adc_measure_common() for actual measurement.
 *
 * @param u8_TokenBuffer Token buffer from SD card
 * @param u16_BufferIndex Current buffer index (updated on return)
 */
void ADC_MeasureParameter(uint8_t* u8_TokenBuffer, uint16_t* u16_BufferIndex)
{
    ADC_Measurement_St st_Measure;
    uint16_t u16_LocalBuffCnt = 0;
    uint16_t u16_DataLen = 0;
    uint8_t* u8_TempResultBuff;
    uint16_t* u16_TempResultBuffIndex;
    ResultFormat_Length st_TestData;

    u8_TempResultBuff = SDCard_GetTestResultBuff();
    u16_TempResultBuffIndex = SDCard_GetTestResultBuff_Index();

    *u16_BufferIndex += 2;
    u16_LocalBuffCnt = *u16_BufferIndex;

    /* ═════════════════════════════════════════════════════════════════
     * Find data length (scan until PERCENTAGE delimiter)
     * ═════════════════════════════════════════════════════════════════ */

    while (u8_TokenBuffer[u16_LocalBuffCnt] != PERCENTAGE) {
        ++u16_DataLen;
        u16_LocalBuffCnt++;
    }

    u16_LocalBuffCnt = *u16_BufferIndex;

    /* ═════════════════════════════════════════════════════════════════
     * Parse measurement parameters
     * ═════════════════════════════════════════════════════════════════ */

    st_Measure.u8_SocId = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer,
        &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    st_Measure.u8_Measureparam = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer,
        &u16_LocalBuffCnt);
    u16_LocalBuffCnt++;

    st_Measure.u8_Line = SharedLib_ExtractDataFromArrayToVar(u8_TokenBuffer,
        &u16_LocalBuffCnt);

    /* ═════════════════════════════════════════════════════════════════
     * Perform measurement using common function (NEW in v2.5.0)
     * ═════════════════════════════════════════════════════════════════ */

    adc_result_t result = adc_measure_common(st_Measure.u8_SocId,
        st_Measure.u8_Measureparam,
        st_Measure.u8_Line);

    /* ═════════════════════════════════════════════════════════════════
     * Validate buffer index and write result
     * ═════════════════════════════════════════════════════════════════ */

    if ((*u16_BufferIndex + u16_DataLen) == u16_LocalBuffCnt) {
        *u16_BufferIndex = u16_LocalBuffCnt;

        /* Write positive response with measured value */
        SDCard_SetTestFormatAndDataLength(TESTER_POSITIVERESPONSE, &st_TestData, 4);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;

        /* Write 4-byte big-endian value */
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] =
            (uint8_t)((result.value >> 24) & 0xFF);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] =
            (uint8_t)((result.value >> 16) & 0xFF);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] =
            (uint8_t)((result.value >> 8) & 0xFF);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] =
            (uint8_t)(result.value & 0xFF);
    }
    else {
        /* Buffer index mismatch - write negative response */
        *u16_BufferIndex += u16_DataLen;
        SDCard_SetTestFormatAndDataLength(TESTER_NEGATIVERESPONSE, &st_TestData, 1);
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_ResultFormat;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = st_TestData.u8_Length;
        u8_TempResultBuff[(*u16_TempResultBuffIndex)++] = ERR_MEASURE_TOKENUPDATE_FAIL;
    }

    SDCard_SetSDCard_State_Status(SDCARD_RUNFF);
}

/******************************************************************************
 * SLEEP STATE SYNCHRONIZATION
 *****************************************************************************/

/**
 * @brief Initialize sleep state synchronization (thread-safe, idempotent)
 * @return 0 on success, error code on failure
 */
int sleep_state_init(void) {
    int rc = 0;

    pthread_mutex_lock(&g_sleep_init_lock);

    if (g_sleep_initialized) {
        pthread_mutex_unlock(&g_sleep_init_lock);
        return 0; // Already initialized
    }

    rc = pthread_mutex_init(&g_sleep_lock, NULL);
    if (rc != 0) {
        fprintf(stderr, "pthread_mutex_init failed: %d\n", rc);
        pthread_mutex_unlock(&g_sleep_init_lock);
        return rc;
    }

    rc = pthread_cond_init(&g_sleep_cond, NULL);
    if (rc != 0) {
        fprintf(stderr, "pthread_cond_init failed: %d\n", rc);
        pthread_mutex_destroy(&g_sleep_lock);
        pthread_mutex_unlock(&g_sleep_init_lock);
        return rc;
    }

    g_sleep_active = false;
    g_sleep_initialized = 1;

    pthread_mutex_unlock(&g_sleep_init_lock);
    return 0;
}

/**
 * @brief Destroy sleep state synchronization (call at shutdown only)
 */
void sleep_state_destroy(void) {
    pthread_mutex_lock(&g_sleep_init_lock);

    if (g_sleep_initialized) {
        // WARNING: Only safe when no other threads will use these
        pthread_cond_destroy(&g_sleep_cond);
        pthread_mutex_destroy(&g_sleep_lock);
        g_sleep_initialized = 0;
    }

    pthread_mutex_unlock(&g_sleep_init_lock);
}

/**
 * @brief Get sleep state mutex (auto-initializes)
 * @return Pointer to mutex, NULL on init failure
 */
pthread_mutex_t* sleep_state_get_lock(void) {
    if (sleep_state_init() != 0)
        return NULL;
    return &g_sleep_lock;
}

/**
 * @brief Get sleep state condition variable (auto-initializes)
 * @return Pointer to condition variable, NULL on init failure
 */
pthread_cond_t* sleep_state_get_cond(void) {
    if (sleep_state_init() != 0)
        return NULL;
    return &g_sleep_cond;
}

/**
 * @brief Set sleep measurement active flag (caller must hold lock)
 * @param active Active state (true/false)
 */
void sleep_state_set_active_locked(bool active) {
    // Caller must hold g_sleep_lock
    g_sleep_active = active;
}

/**
 * @brief Get sleep measurement active flag (caller must hold lock)
 * @return Active state (true/false)
 */
bool sleep_state_is_active_locked(void) {
    // Caller must hold g_sleep_lock
    return g_sleep_active;
}

/**
 * @brief Mark sleep measurement as active (internal locking)
 */
void sleep_state_mark_active(void) {
    pthread_mutex_t* lock = sleep_state_get_lock();
    if (!lock)
        return; // Init failure

    pthread_mutex_lock(lock);
    g_sleep_active = true;
    pthread_mutex_unlock(lock);
}

/**
 * @brief Mark sleep measurement as inactive and broadcast (internal locking)
 */
void sleep_state_mark_inactive_and_broadcast(void) {
    pthread_mutex_t* lock = sleep_state_get_lock();
    pthread_cond_t* cond = sleep_state_get_cond();
    if (!lock || !cond)
        return; // Init failure

    pthread_mutex_lock(lock);
    g_sleep_active = false;
    pthread_cond_broadcast(cond);
    pthread_mutex_unlock(lock);
}

/******************************************************************************
 * END OF FILE
 *****************************************************************************/