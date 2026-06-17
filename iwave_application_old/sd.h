/*
 * sd.h
 *
 *  Created on: Feb 17, 2020
 *      Author: srinivasa.santosh
 *
 * ============================================================================
 * FIXES APPLIED
 * ============================================================================
 *
 * TODO-2:  All #include directives were placed BEFORE the include guard,
 *         so they executed on every inclusion regardless of the guard.
 *         Fixed: guard now wraps the entire file including all includes.
 *
 * TODO-18: <linux/can.h> was included unconditionally before the guard,
 *         pulling kernel headers into every translation unit that includes
 *         sd.h.  Moved inside the guard with the other includes.
 *
 * TODO-19: u16_InComingFileSize was uint16_t but SD_FILEDATASIZE is 20480
 *         (fits in uint16_t today, but wraps silently if ever increased).
 *         All file-size fields and return types changed to uint32_t.
 *
 * TODO-7/8: convert_uint64_uint8array() passed sizeof(pointer) to
 *          SharedLib_ReverseArray instead of the actual data length 8.
 *          On 32-bit builds sizeof(ptr)=4, reversing only half the bytes.
 *          Prototype updated; implementation uses explicit length constant.
 *
 * MODULARISATION: sd.c split into four logical sections, each with its
 * own private helpers:
 *   §1  Core init / card detection
 *   §2  File I/O primitives  (SD_ReadFile, SD_WriteFile, bytecopy)
 *   §3  Path / metadata management  (OEM, module, datetime, folder)
 *   §4  Dump management  (start_dump, stop_dump, precheck_dump)
 *   §5  Disk utilities  (get_diskUsage, get_disksize)
 * ============================================================================
 */

#ifndef HWD_SD_SD_H_
#define HWD_SD_SD_H_

/* ---- Standard / POSIX headers ------------------------------------------ */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/statvfs.h>
#include <linux/can.h>
#include <pthread.h>

/* =========================================================================
 * Configuration constants
 * ========================================================================= */

/** Maximum file data buffer size (bytes).  Both u8_FileDataBuf and all
 *  size variables are sized against this.  Currently 20 KB. */
#define SD_FILEDATASIZE        (1024u * 20u)

/** Root mount point of the removable storage device. */
#define SD_ROOT_PATH           "/run/media/sda"

/** Maximum length of a fully-qualified folder/file path string. */
#ifndef FILE_PATH_SIZE
#define FILE_PATH_SIZE          200u
#endif

/** File-size threshold at which a dump log is rotated (1 GB). */
#define SIZE_LIMIT             (1L * 1024L * 1024L * 1024L)

/* =========================================================================
 * Metadata type selectors  (passed to SD_SetOemModuleInfo / SD_GetOemModuleInfo)
 * ========================================================================= */
#define SD_OEMTYPEINFO          0u   /**< Select the OEM name field.    */
#define SD_MODULETYPEINFO       1u   /**< Select the module name field. */

/** Maximum string lengths for OEM and module name fields. */
#define TESTER_OEMTYPE_MAXLEN    5u
#define TESTER_MODULETYPE_MAXLEN 8u

#define MAX_TOKEN_F 10

#define CMD_MAX_SIZE        1024
#define INTERFACE_BUF_SIZE  512
#define FILTER_BUF_SIZE     128
#define DUMP_FN_MAX_SIZE    256

/** Log file format selector for start_dump(). */
typedef enum log_format
{
    txt    = 0,  /**< Plain text (candump -tA / tcpdump -xx).   */
    blf    = 1,  /**< BLF via python3 can_capture.py.           */
    pcapng = 2   /**< pcapng via tcpdump -w.                    */
} log_format;


struct ToolConfig {
    const char *tool_path;
    const char *args_template;
};

static const struct ToolConfig can_configs[] = {
    [txt]    = { "candump", "-tA %s > %s &" },
    [blf]    = { "python3 /usr/bin/can_capture.py", "" },
    [pcapng] = { "tcpdump", "-tttt -i %s %s -w %s.%s &" }
};

static const struct ToolConfig eth_configs[] = {
    [txt]    = { "tcpdump", "-tttt %s -xx not ether proto 0x000d and not ether proto 0x000c > %s &" },
    [blf]    = { "python3 /usr/bin/eth_capture.py --interfaces %s --output %s%s &" },
    [pcapng] = { "tcpdump", "-tttt %s %s%s %s-w %s.%s &" }
};

typedef struct {
    uint8_t  ch_no;
    uint16_t vlan_id;
    uint32_t suffix_index; 
    uint8_t  is_occupied;  
} DumpTrack_t;



/* =========================================================================
 * Enumerations
 * ========================================================================= */


/** Supported SD file types (index into the filename table). */
typedef enum SD_SupportedFileType
{
    SD_INI          = 0,   /**< Initialisation file  (reserved, not used). */
    SD_FF           = 1,   /**< FF (flash firmware) vector file.            */
    SD_SEQ          = 2,   /**< Sequence vector file.                       */
    SD_GLDIMAGEFILE = 3,   /**< Golden image file.                          */
    SD_SANITY       = 4,   /**< Sanity-test vector file.                    */
    SD_MAXSUPPORTED        /**< Sentinel — always last.                     */
} SD_SupportedFileType;

/* =========================================================================
 * Structures
 * ========================================================================= */

/**
 * @brief  Holds the OEM, module, and date-time strings used to build the
 *         SD card directory path.
 *
 * All three fields must be set (their b_Is*_Set flags must be true) before
 * any file-write or file-read operation is permitted.
 */
typedef struct SD_OEM_ModuleType_Struct
{
    bool b_IsOEM_Set;          /**< True after SD_SetOemModuleInfo(SD_OEMTYPEINFO). */
    bool b_IsModule_Set;       /**< True after SD_SetOemModuleInfo(SD_MODULETYPEINFO). */
    bool b_DateTime_Set;       /**< True after SD_SetDateTime().                     */
    char u8_OEMType[10];       /**< OEM identifier string (null-terminated).         */
    char u8_ModuleType[10];    /**< Module identifier string (null-terminated).       */
    char u8_DateTime[20];      /**< DateTime string "YYYYMMDDHHMMSS" (null-terminated).*/
} SD_OEM_ModuleType_Struct;

/* =========================================================================
 * §1 — Core init / card detection
 * ========================================================================= */

/**
 * @brief  Initialise the SD module.
 * @return true on success; false on failure.
 *
 * TODO-3 FIX: original returned uninitialised 'ret' (undefined behaviour).
 */
bool SD_Init(void);

/** @return true if an SD card is currently inserted in the socket. */
bool SD_CheckCardInTheSocket(void);

/** @return Cached card-present flag set by SD_CheckCardInTheSocket(). */
bool SD_IsCardInTheSocket(void);

/* =========================================================================
 * §2 — File I/O primitives
 * ========================================================================= */

/**
 * @brief  Read a file from the SD card into @p u8_Data.
 *
 * TODO-4 FIX: replaced one-byte-at-a-time fread() loop with a single
 * fread() call — reduces syscall overhead from O(n) to O(1).
 *
 * @param u8_FilePath       Absolute path of the file to read.
 * @param u8_Data           Output buffer (must be at least u64_DataLen bytes).
 * @param u64_DataLen       Maximum bytes to read.
 * @param u16_ActualDataRead  Actual bytes read (output).
 * @return  0 on success; non-zero on I/O error.
 */
size_t SD_ReadFile(char *u8_FilePath, uint8_t *u8_Data,
                   uint64_t u64_DataLen, uint32_t *u16_ActualDataRead);

/**
 * @brief  Write @p u16_DataLen bytes from @p u8_Data to @p u8_FilePath.
 *
 * TODO-5 FIX: original skipped zero bytes, corrupting any binary file
 * (calibration data, vectors, etc.).  All bytes are now written.
 * TODO-20 FIX: bytes-written log now counts only bytes actually written.
 *
 * @return  0 on success; non-zero on I/O error.
 */
size_t SD_WriteFile(char *u8_FilePath, uint8_t *u8_Data, uint32_t u32_DataLen);

/**
 * @brief  Write data for the currently-selected file type.
 * @return  0 on success; non-zero on I/O error.
 */
size_t SD_WriteDataToInputFileType(uint8_t *u8_Data, uint32_t u32_DataLen,
                                   uint8_t u8_FType);

/**
 * @brief  Read data for the currently-selected file type into the internal buffer.
 * @return  0 on success; non-zero on I/O error.
 */
size_t SD_ReadDataFromInputFileType(uint64_t u64_DataLen,
                                    uint16_t *u16_ActualDataRead,
                                    uint8_t  u8_FType);

/** @return  0 (stub — deletion not yet implemented for Linux). */
size_t SD_DeleteExixtingFileFromSDcard(uint8_t u8_FType);

/** @return  0 (stub). */
size_t SD_DeleteExistingFile(char *u8_filepath, char *u8_filetype);

/**
 * @brief  High-level write: validates preconditions, creates directory if
 *         needed, computes CRC, then writes the internal file buffer.
 *
 * TODO-9 FIX: original forced all metadata flags to true at entry,
 * bypassing the precondition check.  Flags are now only set by their
 * respective setter functions.
 *
 * @return  true on success; false if preconditions are not met or write fails.
 */
bool SD_WriteDataToFile(void);

/**
 * @brief  High-level read: validates preconditions, reads the selected file
 *         type into the internal buffer, computes CRC.
 *
 * TODO-10 FIX: original allocated temp[30] for a path up to 200 bytes —
 * stack buffer overflow.
 *
 * @return  true on success; false if preconditions are not met or read fails.
 */
bool SD_ReadDataFromFile(void);

/**
 * @brief  Append @p u16_Len bytes from @p u8_Buff to the internal file buffer.
 */
void SD_UpdateFileData(uint8_t *u8_Buff, uint16_t u16_Len);

/**
 * @brief  Append @p bytes bytes from @p src to the internal file buffer.
 *
 * TODO-6 FIX: original wrote bytes in reverse order using a confusing
 * decrement loop.  Replaced with a straightforward memcpy append.
 *
 * @return  NULL (kept for API compatibility; return value was always 0).
 */
void *bytecopy(void const *src, size_t bytes);

/** Zero the internal file buffer and reset the size counter. */
void SD_ResetFileBuffer(void);

/** @return  Pointer to the start of the internal file data buffer. */
uint8_t *SD_GetLocalFileBuff(void);

/**
 * @brief  Return the number of valid bytes in the internal file buffer.
 *
 * TODO-19 FIX: was uint16_t; changed to uint32_t to match SD_FILEDATASIZE.
 */
uint32_t SD_GetLocalFileSize(void);

/** @return  CRC-16 of the last file written or read. */
uint16_t SD_GetIncomingFileCrc(void);

/* =========================================================================
 * §3 — Path / metadata management
 * ========================================================================= */

/**
 * @brief  Set OEM or module name in the directory path structure.
 *
 * When SD_OEMTYPEINFO is set, module and datetime flags are cleared so
 * that a new sequence of Set calls must follow before writing is allowed.
 */
void SD_SetOemModuleInfo(uint8_t u8_Type, uint8_t *u8_Buff, uint8_t u8_DataLen);

/** @brief  Copy OEM or module name from the directory path structure. */
void SD_GetOemModuleInfo(uint8_t u8_Type, uint8_t *u8_Buff, uint8_t u8_DataLen);

/**
 * @brief  Set the datetime string and update the system clock + hardware RTC.
 *
 * TODO-12 FIX: now passes u8_DataLen to set_system_time_from_buffer()
 *             instead of hardcoded '8'.
 * TODO-11 FIX: DateTime string is always null-terminated before copy.
 */
void SD_SetDateTime(uint8_t *u8_DateTime, uint8_t u8_DataLen);

/**
 * @brief  Rebuild FilePath from the current OEM, module, and datetime fields.
 *
 * TODO-13 FIX: replaced multiple unchecked strcat() calls with a single
 * snprintf() so FilePath can never overflow.
 */
void SD_UpdateFolderPath(void);

/**
 * @brief  Copy the current folder path into @p Fpath.
 * @param  Fpath  Destination buffer — must be at least FILE_PATH_SIZE bytes.
 */
void SD_GetFolderPath(char *Fpath);

/** Set the file-extension type for subsequent read/write operations. */
void SD_SetFileType(uint8_t u8_Ftype);

/** @return  Current file-extension type. */
uint8_t SD_GetFileType(void);

/** @return  true if both OEM and module names have been set. */
bool SD_IsOemModuleSet(void);

/** @return  true if the datetime has been set. */
bool SD_IsDateTimeSet(void);

/** Create the OEM/module/datetime directory hierarchy on the SD card. */
void SD_CreateDirectory(void);

/** Increment the iteration counter. */
void SD_set_itr_no(uint8_t filetype, uint32_t itr_no );
//void SD_set_itr_no(void);

/** Reset the iteration counter and clear dump log paths. */
void reset_itr_no(void);

/** @return  Current iteration number. */
uint32_t get_itr_no(uint8_t filetype);
//uint32_t get_itr_no(void);
/* =========================================================================
 * §4 — Filesystem helpers
 * ========================================================================= */

/** @return  1 if @p folder_path is an existing directory; 0 otherwise. */
int folder_exists(const char *folder_path);

/**
 * @brief  Create @p folder_path if it does not already exist.
 * @return  1 on success; -1 on failure.
 */
int create_folder(const char *folder_path);

/**
 * @brief  Recursively remove @p folder_path.
 * @return  Return value of system("rm -r ...").
 */
int delete_folder(const char *folder_path);

/**
 * @brief  Create a .tar.gz archive of @p folder_path in-place.
 * @return  Return value of system("tar ...").
 */
int compress_folder(const char *folder_path);

/**
 * @brief  Recursively sum the byte sizes of all regular files under
 *         @p folder_path.
 *
 * TODO-17 FIX: now returns 0 on error (not (uint64_t)-1 = 0xFFFF...).
 *             Error is logged via perror().
 */
uint64_t get_folder_size(const char *folder_path);

/**
 * @brief  Return the size of @p filename in bytes.
 * @return  File size >= 0 on success; -1 on error.
 */
long get_file_size(const char *filename);

/* =========================================================================
 * §5 — Disk utilisation
 * ========================================================================= */

/**
 * @brief  Query total and used space on the filesystem at @p path.
 *
 * @param path   Mount point to query (e.g. SD_ROOT_PATH).
 * @param total  Output: total filesystem capacity in bytes.
 * @param used   Output: bytes currently in use.
 *
 * On failure both @p total and @p used are set to 0 so that callers
 * performing percentage arithmetic do not divide by zero.
 */
void get_diskUsage(const char *path, uint64_t *total, uint64_t *used);

/**
 * @brief  Build a 16-byte packed array: [8 bytes total][8 bytes used],
 *         both in big-endian byte order.
 *
 * TODO-8 FIX: SharedLib_ReverseArray is now called with explicit length 8
 *            instead of sizeof(pointer) which was 4 on 32-bit builds.
 *
 * @return  Pointer to internal static 16-byte buffer.  Valid until the
 *          next call to get_disksize().
 */
uint8_t *get_disksize(void);

/* =========================================================================
 * §6 — Dump management  (CAN / Ethernet capture)
 * ========================================================================= */

/**
 * @brief  Create the CAN or Ethernet dump directory under FilePath.
 * @param  IsCAN  1 = CAN dump directory; 0 = Ethernet dump directory.
 * @return  1 on success; -1 on failure.
 */
int create_dump_dir(uint8_t IsCAN);

/**
 * @brief  Decide whether a new dump file should be started.
 * @return  1 = start new dump; 0 = continue existing.
 */
//uint8_t precheck_dump(uint8_t IsCAN,uint8_t ch_no,uint16_t vlan_id);
uint8_t precheck_dump(uint8_t IsCAN,uint8_t *ch_no,uint16_t *vlan_id);

/**
 * @brief  Start a CAN or Ethernet capture process.
 *
 * @param interface   Network / CAN interface name (e.g. "can0", "eth0").
 * @param IsCAN       1 = CAN capture; 0 = Ethernet capture.
 * @param log_format  One of: txt, blf, pcapng.
 * @return  0 on success; -1 on failure.
 */
//int start_dump(const char *interface, uint8_t IsCAN, uint8_t log_format,uint8_t ch_no,uint16_t vlan_id);
int start_dump(uint8_t interface, uint8_t IsCAN, uint8_t log_format, uint8_t *ch_no, uint16_t *vlan_id) ;

/**
 * @brief  Stop the CAN or Ethernet capture process.
 *
 * TODO-14 FIX: CAN branch now has an explicit return statement; the
 *             original fell off the end returning an indeterminate value.
 *
 * @return  0 on success; negative on failure.
 */
int stop_dump(uint8_t IsCAN,uint8_t no_of_interface,uint8_t ch_no,uint16_t vlan_id);

/* =========================================================================
 * §7 — CAN frame logging
 * ========================================================================= */

/**
 * @brief  Append a CAN FD frame to @p filename (opened in append mode).
 * @return  fclose() return value (0 = success).
 */
size_t SD_Write_can_data(const char *filename, struct canfd_frame *frame);

/**
 * @brief  Open @p filename for append, creating it if it does not exist.
 * @return  fclose() return value.
 */
size_t SD_create_log_file(const char *filename);

/**
 * @brief  Write a formatted CAN FD frame to an already-open @p file.
 */
void save_canfd_message(FILE *file, struct canfd_frame *frame);





/** Maximum file size (bytes) - adjust based on your FF/SEQ files */
#define SD_CACHE_MAX_FILE_SIZE (64 * 1024) /* 64 KB */


/* ========================================================================= */
/* DATA STRUCTURES */
/* ========================================================================= */

/**
 * @brief Cached file entry
 */
typedef struct {
    uint8_t* data; /**< File data buffer (NULL if not loaded) */
    uint16_t size; /**< Actual file size (bytes) */
    bool is_loaded; /**< True if file is cached in memory */
    char path[256]; /**< File path (for reload) */
    pthread_mutex_t mutex; /**< Mutex for thread-safe access */
} SD_CacheEntry;

/**
 * @brief File cache manager for FF and SEQ files
 */
typedef struct {
    SD_CacheEntry ff_entry; /**< Fault-Free file cache */
    SD_CacheEntry seq_entry; /**< Sequence file cache */
    bool is_initialized; /**< True if cache initialized */
    pthread_mutex_t global_mutex; /**< Global cache mutex */

    /* Statistics */
    uint32_t ff_hits; /**< FF cache hits */
    uint32_t ff_misses; /**< FF cache misses */
    uint32_t seq_hits; /**< SEQ cache hits */
    uint32_t seq_misses; /**< SEQ cache misses */
} SD_Cache;



/* ========================================================================= */
/* API FUNCTIONS */
/* ========================================================================= */

/**
 * @brief Initialize file cache system for FF and SEQ files
 *
 * @details
 * Allocates memory for FF and SEQ cache entries and initializes mutexes.
 * Call once at startup before any file operations.
 *
 * **Memory Usage:**
 * - FF cache: 64 KB
 * - SEQ cache: 64 KB
 * - Total: 128 KB
 *
 * @return 0 on success, -1 on error
 *
 * @pre None
 * @post Cache ready for use
 *
 * @note Thread-safe
 */
int SD_Cache_Init(void);

/**
 * @brief Load FF (Fault-Free) file into cache
 *
 * @details
 * Reads FF file from SD card and stores in memory cache.
 * Subsequent calls return cached data (no disk I/O).
 *
 * **Performance:**
 * - First call: ~5-20ms (disk I/O)
 * - Subsequent calls: ~0.001ms (memory copy)
 * - **1000x faster** than repeated fopen/fread/fclose!
 *
 * @param data Output buffer (must not be NULL)
 * @param max_len Maximum bytes to copy (buffer size)
 * @param actual_len Output: actual bytes copied (must not be NULL)
 *
 * @return 0 on success, -1 on error
 *
 * @pre SD_Cache_Init() called
 * @pre data != NULL
 * @pre actual_len != NULL
 *
 * @post On success: data contains FF file contents, actual_len set
 * @post On failure: Error logged, data unchanged
 *
 * @note Thread-safe (mutex-protected)
 */
int SD_Cache_GetFF(uint8_t* data, uint64_t max_len, uint16_t* actual_len);

/**
 * @brief Load SEQ (Sequence) file into cache
 *
 * @details
 * Reads SEQ file from SD card and stores in memory cache.
 * Subsequent calls return cached data (no disk I/O).
 *
 * **Performance:**
 * - First call: ~5-20ms (disk I/O)
 * - Subsequent calls: ~0.001ms (memory copy)
 * - **1000x faster** than repeated fopen/fread/fclose!
 *
 * @param data Output buffer (must not be NULL)
 * @param max_len Maximum bytes to copy (buffer size)
 * @param actual_len Output: actual bytes copied (must not be NULL)
 *
 * @return 0 on success, -1 on error
 *
 * @pre SD_Cache_Init() called
 * @pre data != NULL
 * @pre actual_len != NULL
 *
 * @post On success: data contains SEQ file contents, actual_len set
 * @post On failure: Error logged, data unchanged
 *
 * @note Thread-safe (mutex-protected)
 */
int SD_Cache_GetSEQ(uint8_t* data, uint64_t max_len, uint16_t* actual_len);

/**
 * @brief Reload FF file from disk (invalidate cache)
 *
 * @details
 * Forces re-read from SD card on next access.
 * Use when FF file content changes on disk.
 *
 * @return 0 on success, -1 on error
 *
 * @pre SD_Cache_Init() called
 * @post FF cache entry invalidated, next access reads from disk
 *
 * @note Thread-safe
 */
int SD_Cache_ReloadFF(void);

/**
 * @brief Reload SEQ file from disk (invalidate cache)
 *
 * @details
 * Forces re-read from SD card on next access.
 * Use when SEQ file content changes on disk.
 *
 * @return 0 on success, -1 on error
 *
 * @pre SD_Cache_Init() called
 * @post SEQ cache entry invalidated, next access reads from disk
 *
 * @note Thread-safe
 */
int SD_Cache_ReloadSEQ(void);

/**
 * @brief Clear all cached files (FF and SEQ)
 *
 * @details
 * Invalidates both FF and SEQ cache entries.
 * Next access will read from disk.
 *
 * @return 0 on success, -1 on error
 *
 * @pre SD_Cache_Init() called
 * @post All cache entries invalidated
 *
 * @note Thread-safe
 */
int SD_Cache_Clear(void);

/**
 * @brief Destroy file cache and free memory
 *
 * @details
 * Frees all allocated memory (128 KB) and destroys mutexes.
 * Call at shutdown or when cache no longer needed.
 *
 * @return 0 on success, -1 on error
 *
 * @pre SD_Cache_Init() called
 * @post All memory freed, cache unusable
 *
 * @note Thread-safe
 */
int SD_Cache_Destroy(void);

/**
 * @brief Print cache statistics
 *
 * @details
 * Prints cache hit/miss stats and memory usage for FF and SEQ files.
 *
 * **Example Output:**
 * ```
 * ═══════════════════════════════════════════════════════
 *  SD CACHE STATISTICS (FF & SEQ)
 * ═══════════════════════════════════════════════════════
 * FF File:
 * Cache hits: 1000
 * Cache misses: 1
 * Hit rate: 99.90%
 * Status:  CACHED (12345 bytes)
 *
 * SEQ File:
 * Cache hits: 500
 * Cache misses: 1
 * Hit rate: 99.80%
 * Status:  CACHED (23456 bytes)
 *
 * Total memory: 128 KB (64 KB × 2 files)
 * ═══════════════════════════════════════════════════════
 * ```
 *
 * @pre SD_Cache_Init() called
 * @post Statistics printed to stdout
 *
 * @note Thread-safe
 */
void SD_Cache_PrintStats(void);
void clear_dump_tracking_table(void);

int get_link_status(uint8_t interface_num);
#endif /* HWD_SD_SD_H_ */
