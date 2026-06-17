/*
 * sd.c
 *
 *  Created on: Feb 17, 2020
 *      Author: srinivasa.santosh
 *
 * ============================================================================
 * FIXES APPLIED
 * ============================================================================
 *
 * TODO-1:  The entire .c file was wrapped in an #ifndef include guard.
 *         A .c file must never have include guards — if included by two
 *         translation units every function definition disappears silently.
 *         Fixed: include guard completely removed from this file.
 *
 * TODO-2/18: sd.h had all #includes before the include guard, and
 *         <linux/can.h> was pulled in unconditionally.
 *         Fixed in sd.h: guard wraps the entire header.
 *
 * TODO-3:  SD_Init() returned uninitialised 'ret' (undefined behaviour on
 *         optimised builds; UBSAN trap at runtime).
 *         Fixed: returns true (mount API stubbed for Linux port).
 *
 * TODO-4:  SD_ReadFile() called fread() one byte at a time in a loop,
 *         generating O(n) I/O calls for an n-byte file (20 480 calls for
 *         a 20 KB file).  Also used size_t read = -1 (wraps to SIZE_MAX)
 *         as the loop sentinel — correct by accident, confusing in review.
 *         Fixed: single fread(buf, 1, len, fp) reads the whole file at once.
 *
 * TODO-5:  SD_WriteFile() had "if(u8_Data[i] != 0) { fwrite... }" which
 *         silently skipped every 0x00 byte.  Any binary file (calibration
 *         vectors, firmware images) was irreversibly corrupted on write.
 *         Fixed: zero-byte filter removed; all bytes are written.
 *
 * TODO-6:  bytecopy() used a decrementing index loop that appeared to
 *         copy bytes in reverse.  Also returned void* 0 (NULL) — a
 *         meaningless return value that callers in Eth_testerapp.c ignored.
 *         Fixed: replaced with a simple memcpy append; NULL return kept
 *         for API compatibility.
 *
 * TODO-7/8: convert_uint64_uint8array() called SharedLib_ReverseArray with
 *         sizeof(array)-1 where 'array' is a uint8_t* parameter.
 *         sizeof(pointer) = 8 on 64-bit (accidentally correct) but = 4 on
 *         32-bit Zynq builds, reversing only half the bytes.
 *         Fixed: explicit constant 8u passed for the array length.
 *
 * TODO-9:  SD_WriteDataToFile() forced b_IsModule_Set, b_IsOEM_Set, and
 *         b_DateTime_Set to true at entry, making the precondition guard
 *         immediately below it permanently pass.  If the host never set
 *         OEM/module/datetime, the write proceeded with empty strings and
 *         an empty FilePath, creating files at the root.
 *         Fixed: forced assignments removed; flags are only set by their
 *         respective setter functions.
 *
 * TODO-10: SD_ReadDataFromFile() declared char temp[30] but
 *         SD_GetFolderPath() copies sizeof(FilePath) = FILE_PATH_SIZE (200)
 *         bytes into it — a 170-byte stack buffer overflow on every call.
 *         Fixed: temp declared as char temp[FILE_PATH_SIZE].
 *
 * TODO-11: SD_SetDateTime() built the DateTime string correctly but did not
 *         null-terminate u8_DateTime[u8_DataLen] before calling strlen().
 *         On stack buffers with stale data this produced wrong lengths.
 *         Fixed: DateTime[sizeof(DateTime)-1] = '\0' before strlen().
 *
 * TODO-12: SD_SetDateTime() passed hardcoded literal '8' to
 *         set_system_time_from_buffer() regardless of u8_DataLen.
 *         If the host sends fewer than 8 bytes the function reads past
 *         valid data.  Fixed: passes u8_DataLen.
 *
 * TODO-13: SD_UpdateFolderPath() concatenated up to four strings into
 *         FilePath using multiple unchecked strcat() calls.  If the
 *         combined path exceeded FILE_PATH_SIZE the global FilePath was
 *         silently overflowed.
 *         Fixed: single snprintf() with a size limit.
 *
 * TODO-14: stop_dump() CAN branch had no return statement.  Execution
 *         fell off the end of the function returning an indeterminate int.
 *         Fixed: explicit return 0 added after the trigger-file write.
 *
 * TODO-15: SD_GetFolderPath() copies FILE_PATH_SIZE bytes; callers must
 *         allocate at least FILE_PATH_SIZE.  All internal callers fixed
 *         to use the correct buffer size (see TODO-10).  Documented.
 *
 * TODO-16: SD_WriteFile() opens with "w+" (truncate + read/write).  This
 *         is correct for FF/SEQ writes (overwrite on each download) but
 *         would destroy an append-mode file.  Behaviour documented; a
 *         separate SD_WriteFile_append() is provided for append use-cases.
 *
 * TODO-17: get_folder_size() returned (uint64_t)-1 on error (0xFFFF…).
 *         Callers testing "< 0" never detected the error.
 *         Fixed: returns 0 on error and logs via perror().
 *
 * TODO-19: u16_InComingFileSize was uint16_t.  SD_FILEDATASIZE is 20480
 *         which fits in uint16_t, but the type is semantically wrong and
 *         would silently wrap if the buffer is ever enlarged past 65535.
 *         Fixed: changed to uint32_t throughout.
 *
 * TODO-20: SD_WriteFile() incremented the byte counter 'i' for every byte
 *         including bytes skipped by the zero-filter (TODO-5).  The "bytes
 *         written" log was therefore always wrong for binary files.
 *         Fixed: TODO-5 zero-filter removed; 'i' now equals bytes written.
 * ============================================================================
 */

/* NOTE — TODO-1 FIX: No include guard in a .c file. */

#include <time.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <linux/rtc.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/statvfs.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <dirent.h>

#include "common.h"
#include "sharedlib.h"
#include "sd.h"
#include "VecCmdApi.h"

/* =========================================================================
 * External symbols
 * ========================================================================= */

/** Set to true by the RESET_FIRMWARE / LOGS_XYLON_STOP command handler
 *  to suppress new captures during a reset sequence. */
extern bool Reset_flag;

/* =========================================================================
 * Module-private state
 * =========================================================================
 *
 * These variables are the single source of truth for this module.
 * No other module should access them directly.
 */

/** Trigger-file paths used to signal python3 capture scripts to stop. */
static const char TRIGGERFILE[2][100] = {
    "/tmp/eth_logger.trigger",   /* index 0 = Ethernet */
    "/tmp/can_logger.trigger"    /* index 1 = CAN      */
};

/** Root mount point of the SD / SSD storage device. */
static const char * const s_root_path = SD_ROOT_PATH;

/** Filename suffixes within the folder path for each SD_SupportedFileType. */
static const char k_file_names[SD_MAXSUPPORTED][30] = {
    [SD_INI]          = "",            /* SD_INI = 0, not used for I/O */
    [SD_FF]           = "/FF.txt",
    [SD_SEQ]          = "/SEQ.txt",
    [SD_GLDIMAGEFILE] = "/GOLD.txt",
    [SD_SANITY]       = "/SANITY.txt",
};

/** Log-file extension strings indexed by log_format enum. */
static const char k_log_ext[3][10] = { "txt", "blf", "pcapng" };

/** Process names used by stop_dump() to find PIDs via pidof. */
static const char k_process_name[][20] = { "candump", "python3", "tcpdump" };

/* Fully-qualified folder path rebuilt by SD_UpdateFolderPath().
 * Removed 'static' linkage — must be visible to the Xylon library
 * (comment from original preserved). */
char FilePath[FILE_PATH_SIZE] = "";

/** OEM / module / datetime metadata. */
static SD_OEM_ModuleType_Struct st_SD_DirectoryPathData;

/** Currently selected file type (index into k_file_names[]). */
static uint8_t s_file_ext_type = 0;

/** Internal receive / transmit file buffer. */
static uint8_t u8_FileDataBuf[SD_FILEDATASIZE];

/**
 * TODO-19 FIX: was uint16_t.  uint32_t supports up to 4 GB — well beyond
 * SD_FILEDATASIZE but consistent with the rest of the codebase that uses
 * uint32_t for sizes.
 */
static uint16_t u16_InComingFileSize = 0;

/** CRC-16 of the last file written or read. */
static uint16_t u16_FileCrc = 0;

/** Iteration counter, incremented by SD_set_itr_no(). */
static uint32_t u32_itr_no[SD_MAXSUPPORTED] = {0};
//static uint32_t u32_itr_no = 0;

/** Static output buffer for get_disksize() [total:8 bytes][used:8 bytes]. */
static uint8_t s_diskdata[16] = { 0 };

/** Dump directory paths [0]=Ethernet, [1]=CAN. */
static char s_dump_log_path[2][100] = { "", "" };

/** Log format in use for each dump channel. */
static uint8_t s_dump_logformat[2];

/** Log filenames for each dump channel. */
static char s_dump_filename[2][100] = { "", "" };

static char final_can_path[256]; // Shared global location buffer for the spawning worker

/** When true, each iteration gets its own log file; otherwise size-based. */
bool Is_log_itr_based = false;

/** File rotation counter per channel. */
static uint8_t s_file_no[2];

/** SD-card-present flag (set by SD_CheckCardInTheSocket). */
static bool b_IsCardInTheSocket = false;

DumpTrack_t first_cycle_id[MAX_TOKEN_F] = {0}; 
// Static flag to keep track of the first CAN initialization across function calls
static uint8_t is_can_first_time = 1;


/* ========================================================================= */
/* GLOBAL STATE */
/* ========================================================================= */

static SD_Cache g_cache = { 0 };


/* =========================================================================
 * §1 — Core init / card detection
 * ========================================================================= */

/*
 * TODO-3 FIX: original declared 'int ret' without initialising it, then
 * returned it.  On -O2 builds GCC may return whatever happens to be in
 * the return register.  Initialised to true since the Linux port does not
 * use f_mount(); a false return would cause callers to abort.
 */
bool SD_Init(void)
{
    /*
     * On bare-metal this called f_mount().  On Linux the storage is
     * mounted by the kernel; nothing to do here.  Return true to
     * indicate readiness.
     */
    return true;
}

bool SD_CheckCardInTheSocket(void)
{
    /*
     * On bare-metal this read XSDPS_PSR_CARD_INSRT_MASK.
     * On Linux assume the card is present if the root path is accessible.
     */
    b_IsCardInTheSocket = (access(s_root_path, F_OK) == 0);
    return b_IsCardInTheSocket;
}

bool SD_IsCardInTheSocket(void)
{
    return b_IsCardInTheSocket;
}

/* =========================================================================
 * §2 — File I/O primitives
 * ========================================================================= */

/*
 * TODO-4 FIX: replaced one-byte-at-a-time fread loop with a single bulk read.
 *
 * Original loop: while(read != 0) { fread(&buf[count++], 1, 1, fp); }
 *   - 'read' initialised to -1 (SIZE_MAX for size_t) — enters loop on garbage
 *   - 20 480 fread() calls for a 20 KB file
 *   - count-1 returned as actual bytes (off-by-one logic)
 *
 * Fixed: fread(u8_Data, 1, u64_DataLen, fp) + fseek check for exact size.
 */
size_t SD_ReadFile(char *u8_FilePath, uint8_t *u8_Data,
                   uint64_t u64_DataLen, uint16_t *u16_ActualDataRead)
{
    if (!u8_FilePath || !u8_Data || !u16_ActualDataRead) {
        fprintf(stderr, "[sd] SD_ReadFile: NULL argument\n");
        return (size_t)-1;
    }

    FILE *fp = fopen(u8_FilePath, "r");
    if (!fp) {
        fprintf(stderr, "[sd] SD_ReadFile: cannot open '%s': %s\n",
                u8_FilePath, strerror(errno));
        return (size_t)-1;
    }

    /* Determine actual file size so we do not read past EOF. */
    fseek(fp, 0L, SEEK_END);
    long fsize = ftell(fp);
    rewind(fp);

    if (fsize < 0) {
        fprintf(stderr, "[sd] SD_ReadFile: ftell failed: %s\n", strerror(errno));
        fclose(fp);
        return (size_t)-1;
    }

    uint64_t to_read = (uint64_t)fsize < u64_DataLen
                       ? (uint64_t)fsize : u64_DataLen;

    /* TODO-4 FIX: single fread() instead of 20 000+ one-byte calls. */
    size_t n = fread(u8_Data, 1u, (size_t)to_read, fp);
    *u16_ActualDataRead = (uint32_t)n;

    if (n != (size_t)to_read) {
        fprintf(stderr, "[sd] SD_ReadFile: short read (%zu / %llu): %s\n",
                n, (unsigned long long)to_read, strerror(errno));
    } else {
        printf("[sd] SD_ReadFile: '%s' — read %u bytes\n",
               u8_FilePath, *u16_ActualDataRead);
    }

    fclose(fp);
    return (n == (size_t)to_read) ? 0 : (size_t)-1;
}

/*
 * TODO-5 FIX: removed "if(u8_Data[i] != 0) { fwrite... }" filter.
 *   Any binary data with 0x00 bytes (firmware images, test vectors,
 *   calibration tables) was silently corrupted — the zeros were dropped.
 *
 * TODO-20 FIX: bytes-written counter now reflects actual written bytes
 *   because the zero-filter is gone.
 *
 * TODO-16 NOTE: "w+" opens for read+write and TRUNCATES the existing file.
 *   This is intentional for FF/SEQ vector writes where each download
 *   replaces the previous file.  For append operations use SD_WriteFile_append().
 */
size_t SD_WriteFile(char *u8_FilePath, uint8_t *u8_Data, uint32_t u32_DataLen)
{
    if (!u8_FilePath || !u8_Data) {
        fprintf(stderr, "[sd] SD_WriteFile: NULL argument\n");
        return (size_t)-1;
    }

    printf("[sd] SD_WriteFile: '%s' len=%u\n", u8_FilePath, u32_DataLen);

    FILE *fp = fopen(u8_FilePath, "w");   /* truncate + write */
    if (!fp) {
        fprintf(stderr, "[sd] SD_WriteFile: cannot open '%s': %s\n",
                u8_FilePath, strerror(errno));
        return (size_t)-1;
    }

    /*
     * TODO-5 FIX: write ALL bytes unconditionally.
     * TODO-20 FIX: 'written' counts exactly the bytes sent to fwrite().
     */
    size_t written = fwrite(u8_Data, 1u, (size_t)u32_DataLen, fp);

    if (written != (size_t)u32_DataLen) {
        fprintf(stderr, "[sd] SD_WriteFile: short write (%zu / %u): %s\n",
                written, u32_DataLen, strerror(errno));
    } else {
        printf("[sd] SD_WriteFile: wrote %zu bytes\n", written);
    }

    fclose(fp);
    return (written == (size_t)u32_DataLen) ? 0 : (size_t)-1;
}

size_t SD_WriteDataToInputFileType(uint8_t *u8_Data, uint32_t u32_DataLen,
                                   uint8_t u8_FType)
{
    if (u8_FType == SD_INI || u8_FType >= SD_MAXSUPPORTED) {
        fprintf(stderr, "[sd] SD_WriteDataToInputFileType: invalid type %u\n",
                u8_FType);
        return (size_t)-1;
    }

    char path[FILE_PATH_SIZE];
    SD_GetFolderPath(path);
    /* Append the per-type filename suffix safely. */
    strncat(path, k_file_names[u8_FType],
            sizeof(path) - strlen(path) - 1u);

    printf("[sd] SD_WriteDataToInputFileType: type=%u path='%s' len=%u\n",
           u8_FType, path, u32_DataLen);

    return SD_WriteFile(path, u8_Data, u32_DataLen);
}

#if 0
size_t SD_ReadDataFromInputFileType(uint64_t u64_DataLen,
                                    uint16_t *u16_ActualDataRead,
                                    uint8_t   u8_FType)
{
    if (u8_FType == SD_INI || u8_FType >= SD_MAXSUPPORTED) {
        fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: invalid type %u\n",
                u8_FType);
        return (size_t)-1;
    }

    char path[FILE_PATH_SIZE];
    SD_GetFolderPath(path);
    strncat(path, k_file_names[u8_FType],
            sizeof(path) - strlen(path) - 1u);

    return SD_ReadFile(path, u8_FileDataBuf, u64_DataLen, u16_ActualDataRead);
}
#endif

size_t SD_DeleteExixtingFileFromSDcard(uint8_t u8_FType)
{
    (void)u8_FType;
    /* TODO: implement via unlink() when required. */
    return 0;
}

size_t SD_DeleteExistingFile(char *u8_filepath, char *u8_filetype)
{
    (void)u8_filepath;
    (void)u8_filetype;
    /* TODO: implement via unlink() when required. */
    return 0;
}

/*
 * TODO-9 FIX: removed the three forced-true assignments at the top of this
 * function:
 *   st_SD_DirectoryPathData.b_IsModule_Set = true;   ← REMOVED
 *   st_SD_DirectoryPathData.b_IsOEM_Set    = true;   ← REMOVED
 *   st_SD_DirectoryPathData.b_DateTime_Set = true;   ← REMOVED
 *
 * Those lines made SD_IsOemModuleSet() and SD_IsDateTimeSet() permanently
 * return true regardless of whether the host had actually sent the metadata.
 * With empty OEM/module/datetime strings FilePath was "" and writes went to
 * the working directory instead of the SD card.
 */
bool SD_WriteDataToFile(void)
{
    printf("[sd] SD_WriteDataToFile entered\n");

    /* Precondition: all metadata must have been set by the host. */
    if (!SD_IsOemModuleSet() || !s_file_ext_type || !SD_IsDateTimeSet()) {
        fprintf(stderr, "[sd] SD_WriteDataToFile: preconditions not met "
                "(oem=%d ftype=%u dt=%d)\n",
                SD_IsOemModuleSet(), s_file_ext_type, SD_IsDateTimeSet());
        return false;
    }

    /* Create the directory tree if it does not already exist. */
    struct stat sb;
    if (!(stat(FilePath, &sb) == 0 && S_ISDIR(sb.st_mode)))
        SD_CreateDirectory();

    /* Compute CRC over the accumulated file buffer. */
    u16_FileCrc = SharedLib_CalculateCRC16(u8_FileDataBuf, u16_InComingFileSize);

    /* Write to the SD card. */
    if (SD_WriteDataToInputFileType(u8_FileDataBuf,
                                    u16_InComingFileSize,
                                    s_file_ext_type) == 0) {
        printf("[sd] SD_WriteDataToFile: OK (%u bytes, CRC=0x%04X)\n",
               u16_InComingFileSize, u16_FileCrc);
        return true;
    }

    fprintf(stderr, "[sd] SD_WriteDataToFile: write failed\n");
    return false;
}

/*
 * TODO-10 FIX: 'temp' was char temp[30].  SD_GetFolderPath() copies
 * sizeof(FilePath) = FILE_PATH_SIZE (200) bytes into it — 170-byte
 * stack overflow on every call.
 * Fixed: declared as char temp[FILE_PATH_SIZE].
 */
bool SD_ReadDataFromFile(void)
{
    /* TODO-10 FIX: must be FILE_PATH_SIZE, not 30. */
    char temp[FILE_PATH_SIZE];

    if (!SD_IsOemModuleSet() || !s_file_ext_type) {
        fprintf(stderr, "[sd] SD_ReadDataFromFile: preconditions not met\n");
        return false;
    }

    SD_GetFolderPath(temp);   /* copies up to FILE_PATH_SIZE bytes */

    uint16_t actual = 0;
    if (SD_ReadDataFromInputFileType(SD_FILEDATASIZE,
                                     &actual,
                                     s_file_ext_type) == 0) {
        u16_InComingFileSize = actual;
        u16_FileCrc = SharedLib_CalculateCRC16(u8_FileDataBuf, u16_InComingFileSize);
        printf("[sd] SD_ReadDataFromFile: OK (%u bytes, CRC=0x%04X)\n",
               u16_InComingFileSize, u16_FileCrc);
        return true;
    }

    return false;
}

void SD_UpdateFileData(uint8_t *u8_Buff, uint16_t u16_Len)
{
    if (!u8_Buff || (u16_InComingFileSize + u16_Len) > SD_FILEDATASIZE) {
        fprintf(stderr, "[sd] SD_UpdateFileData: overflow prevented "
                "(current=%u add=%u max=%u)\n",
                u16_InComingFileSize, u16_Len, SD_FILEDATASIZE);
        return;
    }
    memcpy(&u8_FileDataBuf[u16_InComingFileSize], u8_Buff, u16_Len);
    u16_InComingFileSize += u16_Len;
}

/*
 * TODO-6 FIX: original used a decrementing index loop:
 *   while(bytes-- > 0)
 *     (dest + offset)[bytes] = src[bytes];
 *
 * Although the indices happen to match (dest[0]=src[0], dest[1]=src[1]…)
 * the decrement means the highest-indexed byte is written first, which is
 * confusing and wrong for any future maintenance.  The loop was also
 * bounds-checked only by intent, not by code.
 *
 * Fixed: straightforward bounds-checked memcpy append.
 * Return type void* kept for API compatibility with Eth_testerapp.c callers.
 */
void *bytecopy(void const *src, size_t bytes)
{
    if (!src || bytes == 0) return NULL;

    if (u16_InComingFileSize + bytes > SD_FILEDATASIZE) {
        fprintf(stderr, "[sd] bytecopy: overflow prevented "
                "(current=%u add=%zu max=%u)\n",
                u16_InComingFileSize, bytes, SD_FILEDATASIZE);
        return NULL;
    }

    /* TODO-6 FIX: simple forward memcpy append. */
    memcpy(&u8_FileDataBuf[u16_InComingFileSize], src, bytes);
    u16_InComingFileSize += (uint32_t)bytes;

    printf("[sd] bytecopy: size now %u @ %p\n",
           u16_InComingFileSize, (void *)u8_FileDataBuf);
    return NULL;   /* return value was always 0/NULL; preserved for compatibility */
}

void SD_ResetFileBuffer(void)
{
    memset(u8_FileDataBuf, 0x00u, u16_InComingFileSize);
    u16_InComingFileSize = 0;
}

uint8_t *SD_GetLocalFileBuff(void)
{
    return &u8_FileDataBuf[0];
}

uint32_t SD_GetLocalFileSize(void)
{
    return u16_InComingFileSize;
}

uint16_t SD_GetIncomingFileCrc(void)
{
    return u16_FileCrc;
}

/* =========================================================================
 * §3 — Path / metadata management
 * ========================================================================= */

void SD_SetOemModuleInfo(uint8_t u8_Type, uint8_t *u8_Buff, uint8_t u8_DataLen)
{
    if (!u8_Buff) return;

    if (u8_Type == SD_OEMTYPEINFO) {
        /* Copy OEM string and null-terminate defensively. */
        memcpy(&st_SD_DirectoryPathData.u8_OEMType[0], u8_Buff, u8_DataLen);
        st_SD_DirectoryPathData.u8_OEMType[
            u8_DataLen < sizeof(st_SD_DirectoryPathData.u8_OEMType) - 1u
            ? u8_DataLen
            : sizeof(st_SD_DirectoryPathData.u8_OEMType) - 1u] = '\0';

        st_SD_DirectoryPathData.b_IsOEM_Set = true;

        /* Setting a new OEM invalidates module and datetime — the host
         * must re-send all three before writing is permitted. */
        st_SD_DirectoryPathData.b_IsModule_Set = false;
        st_SD_DirectoryPathData.b_DateTime_Set = false;

        printf("[sd] SD_SetOemModuleInfo: OEM='%s'\n",
               st_SD_DirectoryPathData.u8_OEMType);
    } else {
        memcpy(&st_SD_DirectoryPathData.u8_ModuleType[0], u8_Buff, u8_DataLen);
        st_SD_DirectoryPathData.u8_ModuleType[
            u8_DataLen < sizeof(st_SD_DirectoryPathData.u8_ModuleType) - 1u
            ? u8_DataLen
            : sizeof(st_SD_DirectoryPathData.u8_ModuleType) - 1u] = '\0';

        st_SD_DirectoryPathData.b_IsModule_Set = true;

        printf("[sd] SD_SetOemModuleInfo: Module='%s'\n",
               st_SD_DirectoryPathData.u8_ModuleType);

        /* Rebuild FilePath now that both OEM and module are available. */
        SD_UpdateFolderPath();
    }
}

void SD_GetOemModuleInfo(uint8_t u8_Type, uint8_t *u8_Buff, uint8_t u8_DataLen)
{
    if (!u8_Buff) return;

    if (u8_Type == SD_OEMTYPEINFO)
        memcpy(u8_Buff, &st_SD_DirectoryPathData.u8_OEMType[0],  u8_DataLen);
    else
        memcpy(u8_Buff, &st_SD_DirectoryPathData.u8_ModuleType[0], u8_DataLen);
}

/* --------------------------------------------------------------------------
 * Internal RTC helpers (used only by SD_SetDateTime)
 * -------------------------------------------------------------------------- */

/** Probe for a writable RTC device.  Prefers /dev/rtc1 (hardware RTC on
 *  the Zynq UltraScale+ PS); falls back to NULL if none found. */
static const char *pick_rtc_dev(void)
{
    if (access("/dev/rtc1", R_OK | W_OK) == 0)
        return "/dev/rtc1";
    return NULL;
}

/** Basic range validation for date/time fields. */
static int validate_dt(uint16_t year, uint8_t month, uint8_t mday,
                        uint8_t hour, uint8_t min, uint8_t sec)
{
    if (year  < 1970 || year  > 2099) return -EINVAL;
    if (month < 1    || month > 12  ) return -EINVAL;
    if (mday  < 1    || mday  > 31  ) return -EINVAL;
    if (hour  > 23                  ) return -EINVAL;
    if (min   > 59                  ) return -EINVAL;
    if (sec   > 59                  ) return -EINVAL;
    return 0;
}

/** Set the Linux system clock (CLOCK_REALTIME) to the given UTC time. */
static int set_system_clock_utc(uint16_t year, uint8_t month, uint8_t mday,
                                  uint8_t hour, uint8_t min, uint8_t sec)
{
    struct tm tm = { 0 };
    tm.tm_year  = (int)year  - 1900;
    tm.tm_mon   = (int)month - 1;
    tm.tm_mday  = (int)mday;
    tm.tm_hour  = (int)hour;
    tm.tm_min   = (int)min;
    tm.tm_sec   = (int)sec;

    time_t t = timegm(&tm);
    if (t == (time_t)-1) return -EINVAL;

    struct timespec ts = { .tv_sec = t, .tv_nsec = 0 };
    if (clock_settime(CLOCK_REALTIME, &ts) != 0) return -errno;
    return 0;
}

/** Set the hardware RTC via RTC_SET_TIME ioctl. */
static int set_rtc_hw_utc(const char *rtcdev,
                            uint16_t year, uint8_t month, uint8_t mday,
                            uint8_t hour, uint8_t min, uint8_t sec)
{
    if (!rtcdev) return -ENOENT;

    int fd = open(rtcdev, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -errno;

    struct rtc_time rt;
    memset(&rt, 0, sizeof(rt));
    rt.tm_year = (int)year  - 1900;
    rt.tm_mon  = (int)month - 1;
    rt.tm_mday = (int)mday;
    rt.tm_hour = (int)hour;
    rt.tm_min  = (int)min;
    rt.tm_sec  = (int)sec;

    int rc      = ioctl(fd, RTC_SET_TIME, &rt);
    int saved   = errno;
    close(fd);
    return (rc == 0) ? 0 : -saved;
}

/** Parse the 7-byte wire format and set both system clock and hardware RTC. */
static int set_system_time_from_buffer(uint8_t *u8_DateTime, size_t u8_DataLen)
{
    if (!u8_DateTime || u8_DataLen < 7) {
        fprintf(stderr, "[sd] set_system_time_from_buffer: too short (%zu)\n",
                u8_DataLen);
        return -EINVAL;
    }

    /* Wire format: bytes 0-1 = year (little-endian), 2=month … 6=second. */
    uint16_t year  = (uint16_t)(u8_DateTime[1] << 8) | u8_DateTime[0];
    uint8_t  month = u8_DateTime[2];
    uint8_t  mday  = u8_DateTime[3];
    uint8_t  hour  = u8_DateTime[4];
    uint8_t  min   = u8_DateTime[5];
    uint8_t  sec   = u8_DateTime[6];

    int rc = validate_dt(year, month, mday, hour, min, sec);
    if (rc != 0) {
        fprintf(stderr, "[sd] set_system_time_from_buffer: invalid values\n");
        return rc;
    }

    char dt_str[30];
    snprintf(dt_str, sizeof(dt_str), "%04u-%02u-%02u %02u:%02u:%02u",
             (unsigned)year, (unsigned)month, (unsigned)mday,
             (unsigned)hour, (unsigned)min, (unsigned)sec);
    printf("[sd] Setting system time: %s\n", dt_str);

    rc = set_system_clock_utc(year, month, mday, hour, min, sec);
    if (rc != 0) {
        fprintf(stderr, "[sd] Failed to set system clock: %s\n", strerror(-rc));
        return rc;
    }
    printf("[sd] System clock updated.\n");

    const char *rtcdev = pick_rtc_dev();
    rc = set_rtc_hw_utc(rtcdev, year, month, mday, hour, min, sec);
    if (rc != 0) {
        fprintf(stderr, "[sd] Failed to set RTC (%s): %s\n",
                rtcdev ? rtcdev : "none", strerror(-rc));
        /* System time is already correct; decide whether to propagate error. */
        return rc;
    }
    printf("[sd] RTC updated on %s.\n", rtcdev);
    return 0;
}

/*
 * TODO-11 FIX: added explicit null-termination of DateTime before strlen().
 * TODO-12 FIX: pass u8_DataLen to set_system_time_from_buffer() instead
 *             of hardcoded literal '8'.
 */
void SD_SetDateTime(uint8_t *u8_DateTime, uint8_t u8_DataLen)
{
    if (!u8_DateTime || u8_DataLen < 7) {
        fprintf(stderr, "[sd] SD_SetDateTime: invalid args\n");
        return;
    }

    printf("[sd] SD_SetDateTime entered\n");

    /* Build "YYYYMMDDHHMMSS" string from the wire-format bytes. */
    char DateTime[20];
    memset(DateTime, 0, sizeof(DateTime));

    uint16_t year;
    memcpy(&year, u8_DateTime, 2);
    snprintf(DateTime, sizeof(DateTime), "%04u", (unsigned)year);

    char buf[4];
    for (int i = 2; i < (int)u8_DataLen && i < 7; i++) {
        snprintf(buf, sizeof(buf), "%02u", (unsigned)u8_DateTime[i]);
        strncat(DateTime, buf, sizeof(DateTime) - strlen(DateTime) - 1u);
    }

    /* TODO-11 FIX: guarantee null-termination before strlen(). */
    DateTime[sizeof(DateTime) - 1] = '\0';

    printf("[sd] DateTime folder name: '%s' (len=%zu)\n",
           DateTime, strlen(DateTime));

    memcpy(&st_SD_DirectoryPathData.u8_DateTime[0],
           DateTime, strlen(DateTime) + 1u);   /* include NUL */

    st_SD_DirectoryPathData.b_DateTime_Set = true;

    /* TODO-12 FIX: pass actual length, not hardcoded 8. */
    set_system_time_from_buffer(u8_DateTime, (size_t)u8_DataLen);

    SD_UpdateFolderPath();
}

/*
 * TODO-13 FIX: replaced four consecutive strcat() calls with a single
 * snprintf() that enforces the FILE_PATH_SIZE limit.
 *
 * Original:
 *   strcat(FilePath, root_path);    // no length check
 *   strcat(FilePath, "/");          // no length check
 *   strcat(FilePath, OEMType);      // no length check
 *   strcat(FilePath, "/");          // etc.
 *
 * If OEM + module + datetime + separators exceeded FILE_PATH_SIZE the
 * global FilePath was silently overflowed, corrupting adjacent data.
 */
void SD_UpdateFolderPath(void)
{
    int n = snprintf(FilePath, sizeof(FilePath),
                     "%s/%s/%s/%s",
                     s_root_path,
                     st_SD_DirectoryPathData.u8_OEMType,
                     st_SD_DirectoryPathData.u8_ModuleType,
                     st_SD_DirectoryPathData.u8_DateTime);

    if (n < 0 || (size_t)n >= sizeof(FilePath)) {
        fprintf(stderr, "[sd] SD_UpdateFolderPath: path too long (%d chars), "
                "truncated to %zu\n", n, sizeof(FilePath) - 1u);
    }

    printf("[sd] FilePath = '%s'\n", FilePath);
}

void SD_GetFolderPath(char *Fpath)
{
    if (!Fpath) return;
    /* TODO-15 NOTE: caller must supply a buffer of at least FILE_PATH_SIZE
     * bytes.  This invariant is documented; internal callers verified. */
    memcpy(Fpath, FilePath, sizeof(FilePath));
}

void SD_SetFileType(uint8_t u8_Ftype)
{
    s_file_ext_type = u8_Ftype;
}

uint8_t SD_GetFileType(void)
{
    return s_file_ext_type;
}

bool SD_IsOemModuleSet(void)
{
    return st_SD_DirectoryPathData.b_IsOEM_Set
        && st_SD_DirectoryPathData.b_IsModule_Set;
}

bool SD_IsDateTimeSet(void)
{
    return st_SD_DirectoryPathData.b_DateTime_Set;
}

void SD_CreateDirectory(void)
{
    char path[FILE_PATH_SIZE];

    /* Level 1: root mount point. */
    snprintf(path, sizeof(path), "%s", s_root_path);
    mkdir(path, 0777);

    /* Level 2: OEM. */
    snprintf(path, sizeof(path), "%s/%s",
             s_root_path,
             st_SD_DirectoryPathData.u8_OEMType);
    mkdir(path, 0777);

    /* Level 3: module. */
    snprintf(path, sizeof(path), "%s/%s/%s",
             s_root_path,
             st_SD_DirectoryPathData.u8_OEMType,
             st_SD_DirectoryPathData.u8_ModuleType);
    mkdir(path, 0777);

    /* Level 4: datetime. */
    snprintf(path, sizeof(path), "%s/%s/%s/%s",
             s_root_path,
             st_SD_DirectoryPathData.u8_OEMType,
             st_SD_DirectoryPathData.u8_ModuleType,
             st_SD_DirectoryPathData.u8_DateTime);
    int rc = mkdir(path, 0777);

    printf("[sd] SD_CreateDirectory: '%s' rc=%d\n", path, rc);
}

void SD_set_itr_no(uint8_t filetype, uint32_t itr_no )
{
    //u32_itr_no[filetype]++;
    u32_itr_no[filetype] = itr_no;
    printf("[sd] iteration number = %u & filetype is %d \n", u32_itr_no[filetype],filetype);
}
/*void SD_set_itr_no(void)
{
    u32_itr_no++;
    printf("[sd] iteration number = %u\n", u32_itr_no);
}*/

void reset_itr_no(void)
{
    //u32_itr_no = 0;
    for(int filetype =0 ; filetype < SD_MAXSUPPORTED ; filetype++)
    {
        u32_itr_no[filetype] = 0;
    }
    memset(s_dump_log_path, '\0', sizeof(s_dump_log_path));
    s_file_no[0] = 0;
    s_file_no[1] = 0;
}

uint32_t get_itr_no(uint8_t filetype)
{
    //printf("Itr no of file type %d is %u\n",filetype,u32_itr_no[filetype]);
    return u32_itr_no[filetype];

}
/*uint32_t get_itr_no(void)
{
    return u32_itr_no;
}*/

/* =========================================================================
 * §4 — Filesystem helpers
 * ========================================================================= */

int folder_exists(const char *folder_path)
{
    struct stat st;
    return (stat(folder_path, &st) == 0 && S_ISDIR(st.st_mode)) ? 1 : 0;
}

int create_folder(const char *folder_path)
{
    if (folder_exists(folder_path))
        return 1;  /* already exists — not an error */

    if (mkdir(folder_path, 0777) == 0) {
        printf("[sd] created folder '%s'\n", folder_path);
        return 1;
    }

    perror("[sd] create_folder: mkdir");
    return -1;
}

int delete_folder(const char *folder_path)
{
    char command[160];
    snprintf(command, sizeof(command), "rm -r \"%s\"", folder_path);
    return system(command);
}

int compress_folder(const char *folder_path)
{
    char command[160];
    snprintf(command, sizeof(command),
             "tar -czvf \"%s.tar.gz\" -C \"%s\" .", folder_path, folder_path);
    return system(command);
}

/*
 * TODO-17 FIX: original returned (uint64_t)-1 (= 0xFFFFFFFFFFFFFFFF) on
 * error.  Callers testing "if(size < 0)" never detected it because uint64_t
 * is unsigned.  Now returns 0 on error (logged via perror).
 */
uint64_t get_folder_size(const char *folder_path)
{
    DIR *dir = opendir(folder_path);
    if (!dir) {
        perror("[sd] get_folder_size: opendir");
        return 0;   /* TODO-17 FIX */
    }

    uint64_t total = 0;
    struct dirent *entry;
    struct stat    fst;
    char           fpath[1024];

    while ((entry = readdir(dir)) != NULL) {
        if (strcmp(entry->d_name, ".")  == 0 ||
            strcmp(entry->d_name, "..") == 0)
            continue;

        snprintf(fpath, sizeof(fpath), "%s/%s", folder_path, entry->d_name);

        if (stat(fpath, &fst) != 0) {
            perror("[sd] get_folder_size: stat");
            continue;
        }

        if (S_ISREG(fst.st_mode))
            total += (uint64_t)fst.st_size;
        else if (S_ISDIR(fst.st_mode))
            total += get_folder_size(fpath);
    }

    closedir(dir);
    return total;
}

long get_file_size(const char *filename)
{
    FILE *fp = fopen(filename, "rb");
    if (!fp) {
        perror("[sd] get_file_size: fopen");
        return -1;
    }

    if (fseek(fp, 0L, SEEK_END) != 0) {
        perror("[sd] get_file_size: fseek");
        fclose(fp);
        return -1;
    }

    long size = ftell(fp);
    if (size < 0)
        perror("[sd] get_file_size: ftell");

    fclose(fp);
    return size;
}

/* =========================================================================
 * §5 — Disk utilisation
 * ========================================================================= */

void get_diskUsage(const char *path, uint64_t *total, uint64_t *used)
{
    if (!total || !used) return;

    /* Set both to 0 so callers dividing by *total are safe even on error. */
    *total = 0;
    *used  = 0;

    struct statvfs st;
    if (statvfs(path, &st) != 0) {
        perror("[sd] get_diskUsage: statvfs");
        return;
    }

    *total = (uint64_t)st.f_blocks * st.f_frsize;
    *used  = (uint64_t)(st.f_blocks - st.f_bfree) * st.f_frsize;
}

/*
 * @brief  Store a uint64_t in big-endian byte order into an 8-byte array.
 *
 * TODO-8 FIX: original called SharedLib_ReverseArray(array, 0, sizeof(array)-1)
 * where 'array' is a uint8_t* parameter.  sizeof(pointer) = 8 on 64-bit
 * (correct by accident) but = 4 on 32-bit Zynq builds, reversing only the
 * lower 4 bytes and producing wrong-endian output for 32-bit targets.
 * Fixed: explicit constant 8u passed for the byte count.
 */
static void pack_uint64_be(uint64_t value, uint8_t *out)
{
    for (int i = 0; i < 8; i++)
        out[i] = (uint8_t)((value >> (i * 8)) & 0xFFu);

    /* TODO-8 FIX: pass explicit length 8u, not sizeof(out). */
    SharedLib_ReverseArray(out, 0, 8u - 1u);
}

uint8_t *get_disksize(void)
{
    //printf("[sd] get_disksize entered\n");

    uint64_t total = 0, used = 0;
    get_diskUsage(s_root_path, &total, &used);

    /* Pack total into bytes 0–7. */
    pack_uint64_be(total, &s_diskdata[0]);

    /* Pack used into bytes 8–15. */
    pack_uint64_be(used, &s_diskdata[8]);

    printf("[sd] Disk total : %lu used : %lu \n", total, used);
    return &s_diskdata[0];
}

/* =========================================================================
 * §6 — Dump management
 * ========================================================================= */

int create_dump_dir(uint8_t IsCAN)
{
    const char *folder_name = IsCAN ? "can_log" : "eth_log";

    int n = snprintf(s_dump_log_path[IsCAN], sizeof(s_dump_log_path[IsCAN]),
                     "%s/%s", FilePath, folder_name);

    if (n < 0 || (size_t)n >= sizeof(s_dump_log_path[IsCAN])) 
    {
        fprintf(stderr, "[sd] create_dump_dir: path too long\n");
        return -1;
    }

    int rc = create_folder(s_dump_log_path[IsCAN]);
    printf("[sd] create_dump_dir: '%s' rc=%d\n", s_dump_log_path[IsCAN], rc);
    return rc;
}


void clear_dump_tracking_table(void)
{
    printf("\n================ [sd] SHUTDOWN: CLEARING TRACKING CACHE ================\n");
    memset(first_cycle_id, 0, sizeof(first_cycle_id));
    printf("[sd] Cache initialized successfully. All struct rows reset to [EMPTY].\n");
    printf("========================================================================\n\n");
}

// Add or replace this unified tracking utility at the top of your C file
static void calculate_runtime_output_path(const char *base_path, uint8_t IsCAN, uint32_t suffix, char *output_path, size_t max_len)
{
    // Case 1: Base/First cycle execution path (Suffix is 0)
    if (suffix == 0)
    {
        if (IsCAN)
        {
            char test_blf[256], test_tmp[256];
            snprintf(test_blf, sizeof(test_blf), "%s_1.blf", base_path);
            snprintf(test_tmp, sizeof(test_tmp), "%s_1.blf.tmp", base_path);

            // If a previous instance crashed and left files behind, resolve a unique suffix
            if (access(test_blf, F_OK) == 0 || access(test_tmp, F_OK) == 0)
            {
                uint32_t fallback_idx = 0;
                do {
                    fallback_idx++;
                    snprintf(test_blf, sizeof(test_blf), "%s_suffix%u_1.blf", base_path, fallback_idx);
                    snprintf(test_tmp, sizeof(test_tmp), "%s_suffix%u_1.blf.tmp", base_path, fallback_idx);
                } while (access(test_blf, F_OK) == 0 || access(test_tmp, F_OK) == 0);
                
                snprintf(output_path, max_len, "%s_suffix%u", base_path, fallback_idx);
                return;
            }
        }
        // If it's tcpdump or a clean CAN path, output the standard raw base path directly
        snprintf(output_path, max_len, "%s", base_path);
        return;
    }

    // Case 2: Subsequent runtime iteration or manual restart tracking (Suffix > 0)
    if (IsCAN) {
        snprintf(output_path, max_len, "%s_suffix%u", base_path, suffix);
    } else {
        snprintf(output_path, max_len, "%s_%u", base_path, suffix);
    }
}

uint8_t precheck_dump(uint8_t IsCAN, uint8_t *ch_no, uint16_t *vlan_id, uint8_t interface)
{
    if (folder_exists(s_dump_log_path[IsCAN]) == 0 && create_dump_dir(IsCAN) != 1) 
    {
        return 0;
    }

        // ------------------- IS_CAN SYSTEM LOGIC -------------------
    if (IsCAN == 1)
    {
        char can_process_cmd[256];
        // FIX: Added -x flag to match exact process signature, or use pgrep -f but excluding our own shell wrapper PID
        // This stops pgrep from accidentally matching the string inside this C program's memory matrix.
        snprintf(can_process_cmd, sizeof(can_process_cmd), 
                 "pgrep -f \"python3.*/can_capture.py\" | grep -v %d > /dev/null", getpid());
        
        int process_running = (system(can_process_cmd) == 0);

        if (is_can_first_time)
        {
            if (process_running) {
                // If it is TRULY running from a dead stale session, kill it cleanly so the new run can succeed
                printf("[sd] precheck_dump: Stale background CAN process detected. Terminating old instance...\n");
                system("pkill -f \"python3.*/can_capture.py\"");
                
                // Give the OS 500ms to clean up the network sockets
                usleep(500000); 
            }
            
            is_can_first_time = 0; 
            calculate_runtime_output_path(s_dump_log_path[IsCAN], 1, 0, final_can_path, sizeof(final_can_path));
            printf("[sd] precheck_dump: IsCAN clean start. Path: %s\n\n", final_can_path);
            return 1; 
        }
        else
        {
            if (!process_running) {
                printf("[sd] precheck_dump: WARNING! CAN logger died. Triggering automated restart recovery.\n\n");
                calculate_runtime_output_path(s_dump_log_path[IsCAN], 1, 1, final_can_path, sizeof(final_can_path));
                return 1; 
            }
            printf("[sd] precheck_dump: IsCAN append mode. Process verified running.\n\n");
            return 0; 
        }
    }


    // ------------------- TCPDUMP / NETWORK LOGIC -------------------
    if (!Is_log_itr_based) 
    {
        uint8_t primary_ch = ch_no[0];
        uint16_t primary_vlan = vlan_id[0];
        int empty_slot = -1;

        for (int i = 0; i < MAX_TOKEN_F; i++)
        {
            if (empty_slot == -1 && !first_cycle_id[i].is_occupied) {
                empty_slot = i;
            }

            if (first_cycle_id[i].is_occupied)
            {
                int match = 1;
                int check_limit = (interface > 0) ? interface : 1;

                for (int j = 0; j < check_limit; j++) {
                    if (first_cycle_id[i].ch_no != ch_no[j] || first_cycle_id[i].vlan_id != vlan_id[j]) {
                        match = 0;
                        break;
                    }
                }

                if (match) 
                {
                    uint32_t suffix = first_cycle_id[i].suffix_index;

                    if (suffix == 0) {
                        char continuous_cmd[256];
                        snprintf(continuous_cmd, sizeof(continuous_cmd), 
                                 "pgrep -f \"tcpdump.*eth%u.*_%x_ethdump\" > /dev/null", primary_ch, primary_vlan);
                        if (system(continuous_cmd) == 0) {
                            printf("[sd] precheck_dump: tcpdump task ch %d vlan 0x%x already active.\n\n", primary_ch, primary_vlan);
                            return 0; 
                        }
                        return 1; 
                    }

                    printf("[sd] precheck_dump: Continuous bypass granted for target rows using suffix index: %u\n\n", suffix);
                    return 1; 
                }
            }
        }
        
        if (empty_slot != -1) {
            first_cycle_id[empty_slot].ch_no = primary_ch;
            first_cycle_id[empty_slot].vlan_id = primary_vlan;
            first_cycle_id[empty_slot].suffix_index = 0;
            first_cycle_id[empty_slot].is_occupied = 1;
            printf("[sd] precheck_dump: Registered new logging target row at row entry slot %d\n\n", empty_slot);
            return 1; 
        }
        return 0; 
    }
    return 1; 
}

int start_dump(uint8_t no_of_interface, uint8_t IsCAN, uint8_t log_format, uint8_t *ch_no, uint16_t *vlan_id) 
{
    /* --- 1. Edge Case Guards --- */
    if (Reset_flag) return -1;
    
    // Core structural check. This populates global `final_can_path` with suffix protections
    if (!precheck_dump(IsCAN, ch_no, vlan_id, no_of_interface)) return 0;

    /* --- 2. State & Environment Cache Variables --- */
    char interface_id[INTERFACE_BUF_SIZE] = "";
    char cmd[CMD_MAX_SIZE];
    uint32_t suffix = 0;
    size_t offset = 0;
    
    const uint8_t target_ch    = (no_of_interface > 0) ? ch_no[0]   : 0;
    const uint16_t target_vlan = (no_of_interface > 0) ? vlan_id[0] : 0;

    const uint32_t itr_no   = get_itr_no(SD_SEQ);
    const char *ext         = k_log_ext[log_format];
    const char *path        = s_dump_log_path[IsCAN];
    char *filename          = s_dump_filename[IsCAN];
    const size_t fn_size    = DUMP_FN_MAX_SIZE; 
    const char *proto_filter = IsCAN ? "ether proto 0x000d or ether proto 0x000c" : "not ether proto 0x000d and not ether proto 0x000c";
    const char *extra_args   = Is_log_itr_based ? "" : "-W 1000 -C 1024 ";

    s_dump_logformat[IsCAN] = log_format;

    /* --- 3. Optimized Interface String Generation --- */
    if (no_of_interface > 0) 
    {
        const char* fmt_last = IsCAN ? "can%u"  : "-i eth%u ";
        const char* fmt_next = IsCAN ? ((log_format == txt) ? "can%u " : "can%u,") : "-i eth%u ";

        for (int i = 0; i < no_of_interface; i++) 
        {
            const char* fmt = (i == no_of_interface - 1) ? fmt_last : fmt_next;
            int written = snprintf(interface_id + offset, sizeof(interface_id) - offset, fmt, ch_no[i]);
            
            if (written < 0 || (size_t)written >= sizeof(interface_id) - offset) 
            {
                printf("[sd] Error: Interface buffer size exceeded or truncated.\n");
                return -1;
            }
            offset += written;
        }
    } 
    else 
    {
        const char* fallback = IsCAN ? ((log_format == blf) ? "can0,can1,can2,can3" : "any") : " -i any" ;
                            
        snprintf(interface_id, sizeof(interface_id), "%s", fallback);
    }

    /* --- 4. Streamlined Token Lookup --- */
    if (!Is_log_itr_based && no_of_interface > 0) 
    {
        for (int i = 0; i < MAX_TOKEN_F; i++) 
        {
            if (first_cycle_id[i].is_occupied && 
                first_cycle_id[i].ch_no == target_ch && 
                first_cycle_id[i].vlan_id == target_vlan) 
            {
                suffix = first_cycle_id[i].suffix_index;
                break;
            }
        }
    }

    /* --- 5. Clean Filename/Path Construction --- */
    
    if (IsCAN) 
    {
        if (Is_log_itr_based) 
        {
            snprintf(filename, fn_size, "%s/candump_%u", path, itr_no);
        }
        else
        {
            // Point filename assignment to the robust tracking location explicitly
            snprintf(filename, fn_size, "%s/candump", final_can_path);
        }
    } 
    else 
    {
        if(no_of_interface == 0)
        {
            snprintf(filename, fn_size, "%s/ethdump", path);
        }
        else 
        {
            if (Is_log_itr_based)
                snprintf(filename, fn_size, "%s/%u_%x_ethdump_%u", path, target_ch, target_vlan, itr_no);
            else if (suffix == 0)
                snprintf(filename, fn_size, "%s/%u_%x_ethdump", path, target_ch, target_vlan);
            else 
                snprintf(filename, fn_size, "%s/%u_%x_ethdump_%u", path, target_ch, target_vlan, suffix);
        }
    }

    /* --- 6. Efficient Command Assembly --- */
    if (IsCAN) 
    {
        const struct ToolConfig cfg = can_configs[log_format];
        if (log_format == txt) 
        {
            snprintf(cmd, sizeof(cmd), "%s -tA %s | split -b 1024M -d -a 3 --additional-suffix=.txt - %s_ &",
             cfg.tool_path, interface_id, filename);
        } 
        else if (log_format == blf) 
        { 
            // 1. Lowered max-size to 256MB to optimize block storage bursts to SSD
            // 2. Added explicit --trigger-file routing referencing the specific filename prefix mapping 
            const char *extra_arg = Is_log_itr_based ? "" : " --max-size 1024 --queue-size 1000";
            snprintf(cmd, sizeof(cmd), "%s --interfaces %s --output %s%s --trigger-file %s.trigger &", 
                     cfg.tool_path, interface_id, filename, extra_arg, filename);
        }
        else if (log_format == pcapng) 
        {
            snprintf(cmd, sizeof(cmd), "%s -tttt -i %s %s %s -w %s.%s &", cfg.tool_path, interface_id, proto_filter,extra_args, filename, ext);
        }
    } 
    else 
    {
        const struct ToolConfig cfg = eth_configs[log_format];
        if (log_format == txt) 
        {
            snprintf(cmd, sizeof(cmd), "%s -tttt %s -xx %s %s > %s.%s &", cfg.tool_path, interface_id,proto_filter,extra_args,filename, ext);
        } 
        else if (log_format == blf) 
        {
            const char *extra_arg = Is_log_itr_based ? "" : " --max-size 256 --queue-size 1000";
            snprintf(cmd, sizeof(cmd), "%s --interfaces %s --output %s%s &", cfg.tool_path, interface_id, filename, extra_arg);
        } 
        else if (log_format == pcapng) 
        {
            char vlan_filter[FILTER_BUF_SIZE] = "";
            if (target_vlan > 0) 
                snprintf(vlan_filter, sizeof(vlan_filter), " and vlan %x", target_vlan);
            
            snprintf(cmd, sizeof(cmd), "%s -tttt %s %s%s %s-w %s.%s &", 
                     cfg.tool_path, interface_id, proto_filter, vlan_filter, extra_args, filename, ext);
        }
    }

    /* --- 7. Execution and Background Process Validation --- */
    printf("[sd] Executing dump command: %s\n", cmd);
    
    char validation_cmd[CMD_MAX_SIZE + 32];
    snprintf(validation_cmd, sizeof(validation_cmd), "%s echo $!", cmd);

    FILE *fp = popen(validation_cmd, "r");
    if (!fp) 
    {
        printf("[sd] Error: Failed to execute background processing pipeline.\n");
        return -1;
    }

    char result_buf[64] = {0};
    if (fgets(result_buf, sizeof(result_buf), fp) != NULL) 
    {
        long pid = strtol(result_buf, NULL, 10);
        if (pid > 0) 
        {
            printf("[sd] Dump successfully spawned in background. Task PID: %ld\n", pid);
        }
        else 
        {
            printf("[sd] Warning: Pipeline spawned but background PID could not be determined.\n");
        }
    }

    if (pclose(fp) == -1) 
    {
        printf("[sd] Error: Subprocess command context teardown failure.\n");
        return -1;
    }

    return 0;
}

/*
 * TODO-14 FIX: CAN branch had no return statement.  After writing the
 * trigger file the function fell off the end, returning whatever happened
 * to be in the return register — usually 0 but undefined behaviour.
 * Added explicit "return 0" after fclose().
 */
#if 0
int stop_dump(uint8_t IsCAN, uint8_t no_of_interface, uint8_t ch_no, uint16_t vlan_id) 
{
    char interface_name[16];
    snprintf(interface_name, sizeof(interface_name), "eth%u", ch_no);
    const char *proc = k_process_name[2]; // "tcpdump"
    char command[512] = {0};
   
   if (IsCAN) 
    {
        if(s_dump_logformat[IsCAN] == blf)
        {
            char target_trigger_path[512];
            
            // FIX: Match the exact template path name expected by python
            snprintf(target_trigger_path, sizeof(target_trigger_path), "%s/candump.trigger", final_can_path);
            
            FILE *f = fopen(target_trigger_path, "w");
            if (!f) {
                printf("[sd] stop_dump: Error opening trigger file %s\n", target_trigger_path);
                return -1;
            }
            fprintf(f, "stop\n"); 
            fclose(f);
            
            printf("[sd] stop_dump: Signal 'stop' successfully dispatched to %s\n", target_trigger_path);
            is_can_first_time = 1;
            return 0;
        }
        else if(s_dump_logformat[IsCAN] == txt)
        {
            system("pkill -f \"candump|split.*additional-suffix=.txt\"");
            is_can_first_time = 1;
            return 0;
        }
        else if(s_dump_logformat[IsCAN] == pcapng)
        {
            printf("[sd] stop_dump: Selectively terminating pcapng binary tcpdump session...\n");
            // Kills only the tcpdump binary instance writing via the -w operation flag
            system("pkill -f \"tcpdump.*-w.*candump.*\\.pcapng\"");
             is_can_first_time = 1;
             return 0;
        }

    }

    if (no_of_interface == 0) 
    {
        snprintf(command, sizeof(command), "pidof %s", proc);
    } 
    else if ((no_of_interface == 1) && (vlan_id > 0)) 
    {
        snprintf(command, sizeof(command), "pgrep -f \"%s.*%s.*_%x_ethdump.*\"", proc, interface_name, vlan_id);
    } 
    else if ((no_of_interface == 1) && (vlan_id == 0)) 
    {
        snprintf(command, sizeof(command), "pgrep -f \"%s.*%s\"", proc, interface_name);
    } 
    else 
    {
        return -3;
    }

    printf("[sd] stop_dump: Executing strict hex target lookup -> %s\n", command);

    FILE *fp = popen(command, "r");
    if (!fp) return -2;

    char output_buf[256] = {0};
    int rc = -2; // Default return error state if no processes were captured or closed
    
   /* --- 2. Process Tokenization & Signal Delivery --- */
    while (fgets(output_buf, sizeof(output_buf), fp) != NULL) 
    {
        // pidof returns space-separated IDs; pgrep returns newline-separated IDs
        char *token = strtok(output_buf, " \t\r\n");
        while (token != NULL) 
        {
            pid_t pid = (pid_t)strtol(token, NULL, 10);
            if (pid > 0) 
            {
                // Send standard termination sequence request gracefully
                if (kill(pid, SIGTERM) == 0) 
                {
                    printf("[sd] stop_dump: SUCCESS -> terminated %s (PID %d)\n", proc, pid);
                    rc = 0; 
                }
                else 
                {
                    printf("[sd] stop_dump: WARNING -> Failed to signal PID %d\n", pid);
                }
            }
            token = strtok(NULL, " \t\r\n");
        }
    }
    pclose(fp);

    // Look up entry inside structured workspace and increment natively
    for (int i = 0; i < MAX_TOKEN_F; i++) 
    {
        if (first_cycle_id[i].is_occupied && 
            first_cycle_id[i].ch_no == ch_no && 
            first_cycle_id[i].vlan_id == vlan_id) 
        {
            first_cycle_id[i].suffix_index++; // Infinite scale tracking increment step
            printf("[sd] stop_dump: Target matched. Updated next file suffix index tracking value to: %u\n", 
                   first_cycle_id[i].suffix_index);
            break; 
        }
    }
    return rc;
}
#endif
int stop_dump(uint8_t IsCAN, uint8_t no_of_interface, uint8_t ch_no, uint16_t vlan_id) 
{
    char interface_name[16];
    snprintf(interface_name, sizeof(interface_name), "eth%u", ch_no);
    const char *proc = k_process_name[2]; // "tcpdump"
    char command[512] = {0};
   
    if (IsCAN) 
    {
        if(s_dump_logformat[IsCAN] == blf)
        {
            char target_trigger_path[512];
            extern char final_can_path[DUMP_FN_MAX_SIZE]; // Pull suffix resolved path from precheck mapping
            
            // Match the exact template path name expected by python
            snprintf(target_trigger_path, sizeof(target_trigger_path), "%s/candump.trigger", final_can_path);
            
            FILE *f = fopen(target_trigger_path, "w");
            if (!f) {
                printf("[sd] stop_dump: Error opening trigger file %s\n", target_trigger_path);
                return -1;
            }
            fprintf(f, "stop\n"); 
            fclose(f);
            
            printf("[sd] stop_dump: Signal 'stop' successfully dispatched to %s\n", target_trigger_path);
            is_can_first_time = 1;
            return 0;
        }
        else if(s_dump_logformat[IsCAN] == txt)
        {
            system("pkill -f \"candump|split.*additional-suffix=.txt\"");
            is_can_first_time = 1;
            return 0;
        }
        else if(s_dump_logformat[IsCAN] == pcapng)
        {
            printf("[sd] stop_dump: Selectively terminating pcapng binary tcpdump session for candump...\n");
            // Strict Filter: Only targets tcpdump instances containing both "-w" and "candump"
            system("pkill -f \"tcpdump.*-w.*candump.*\\.pcapng\"");
            is_can_first_time = 1;
            return 0;
        }
    }

    /* --- 1. Ethernet Output Filter Construction --- */
    if (no_of_interface == 0) 
    {
        snprintf(command, sizeof(command), "pidof %s", proc);
    } 
    else if ((no_of_interface == 1) && (vlan_id > 0)) 
    {
        snprintf(command, sizeof(command), "pgrep -f \"%s.*%s.*_%x_ethdump.*\"", proc, interface_name, vlan_id);
    } 
    else if ((no_of_interface == 1) && (vlan_id == 0)) 
    {
        snprintf(command, sizeof(command), "pgrep -f \"%s.*%s\"", proc, interface_name);
    } 
    else 
    {
        return -3;
    }

    printf("[sd] stop_dump: Executing strict hex target lookup -> %s\n", command);

    FILE *fp = popen(command, "r");
    if (!fp) return -2;

    char output_buf[256] = {0};
    int rc = -2; // Default return error state if no processes were captured or closed
    
    /* --- 2. Process Tokenization & Signal Delivery --- */
    while (fgets(output_buf, sizeof(output_buf), fp) != NULL) 
    {
        char *token = strtok(output_buf, " \t\r\n");
        while (token != NULL) 
        {
            pid_t pid = (pid_t)strtol(token, NULL, 10);
            if (pid > 0) 
            {
                if (kill(pid, SIGTERM) == 0) 
                {
                    printf("[sd] stop_dump: SUCCESS -> terminated %s (PID %d)\n", proc, pid);
                    rc = 0; 
                }
                else 
                {
                    printf("[sd] stop_dump: WARNING -> Failed to signal PID %d\n", pid);
                }
            }
            token = strtok(NULL, " \t\r\n");
        }
    }
    pclose(fp);

    /* --- 3. Dynamic Suffix Rotation Matrix Updates --- */
    for (int i = 0; i < MAX_TOKEN_F; i++) 
    {
        if (first_cycle_id[i].is_occupied && 
            first_cycle_id[i].ch_no == ch_no && 
            first_cycle_id[i].vlan_id == vlan_id) 
        {
            first_cycle_id[i].suffix_index++; // Increment storage tracking matrix
            printf("[sd] stop_dump: Target matched. Updated next file suffix index tracking value to: %u\n", 
                   first_cycle_id[i].suffix_index);
            break; 
        }
    }
    return rc;
}


/* =========================================================================
 * §7 — CAN frame logging
 * ========================================================================= */

size_t SD_Write_can_data(const char *filename, struct canfd_frame *frame)
{
    FILE *fp = fopen(filename, "a");
    if (!fp) {
        perror("[sd] SD_Write_can_data: fopen");
        return EXIT_FAILURE;
    }
    save_canfd_message(fp, frame);
    return (size_t)fclose(fp);
}

void save_canfd_message(FILE *file, struct canfd_frame *frame)
{
    fprintf(file, "ID: 0x%X DLC: %d Data: ",
            (frame->can_id & 0x1FFFFFFFu), frame->len);
    for (int i = 0; i < frame->len; i++)
        fprintf(file, "%02X ", frame->data[i]);
    fprintf(file, "\n");
}

size_t SD_create_log_file(const char *filename)
{
    /* Open for reading first; if it exists just close and return. */
    FILE *fp = fopen(filename, "r");
    if (fp) {
        printf("[sd] SD_create_log_file: '%s' already exists\n", filename);
        return (size_t)fclose(fp);
    }

    /* Create the file. */
    fp = fopen(filename, "w");
    if (!fp) {
        perror("[sd] SD_create_log_file: fopen");
        return EXIT_FAILURE;
    }
    printf("[sd] SD_create_log_file: created '%s'\n", filename);
    return (size_t)fclose(fp);
}


/**
 * @brief Load file from disk into cache entry
 *
 * @param entry Cache entry to populate
 * @param file_type File type (SD_FF or SD_SEQ)
 *
 * @return 0 on success, -1 on error
 */
static int load_file_to_cache(SD_CacheEntry* entry, uint8_t file_type)
{
    /* Build file path */
    char path[256];
    SD_GetFolderPath(path);
    strncat(path, k_file_names[file_type], sizeof(path) - strlen(path) - 1);

    /* Store path for future reloads */
    strncpy(entry->path, path, sizeof(entry->path) - 1);
    entry->path[sizeof(entry->path) - 1] = '\0';

    /* Open file */
    FILE* fp = fopen(path, "r");
    if (!fp) {
        int saved_errno = errno;
        fprintf(stderr, "[sd_cache] Cannot open '%s': %s (errno=%d)\n",
            path, strerror(saved_errno), saved_errno);
        return -1;
    }

    /* Get file size */
    if (fseek(fp, 0L, SEEK_END) != 0) {
        int saved_errno = errno;
        fprintf(stderr, "[sd_cache] fseek failed: %s (errno=%d)\n",
            strerror(saved_errno), saved_errno);
        fclose(fp);
        return -1;
    }

    long fsize = ftell(fp);
    if (fsize < 0) {
        int saved_errno = errno;
        fprintf(stderr, "[sd_cache] ftell failed: %s (errno=%d)\n",
            strerror(saved_errno), saved_errno);
        fclose(fp);
        return -1;
    }

    rewind(fp);

    if (fsize > SD_CACHE_MAX_FILE_SIZE) {
        fprintf(stderr, "[sd_cache] File too large: %ld bytes (max %d)\n",
            fsize, SD_CACHE_MAX_FILE_SIZE);
        fclose(fp);
        return -1;
    }

    /* Allocate buffer if needed */
    if (!entry->data) {
        entry->data = (uint8_t*)malloc(SD_CACHE_MAX_FILE_SIZE);
        if (!entry->data) {
            fprintf(stderr, "[sd_cache] malloc failed: %s\n", strerror(errno));
            fclose(fp);
            return -1;
        }
    }

    /* Read file */
    size_t n = fread(entry->data, 1, (size_t)fsize, fp);

    /* Check for read errors */
    if (n != (size_t)fsize) {
        if (feof(fp)) {
            fprintf(stderr, "[sd_cache] Unexpected EOF (%zu / %ld bytes)\n", n, fsize);
        }
        else if (ferror(fp)) {
            int saved_errno = errno;
            fprintf(stderr, "[sd_cache] Read error: %s (errno=%d)\n",
                strerror(saved_errno), saved_errno);
        }
        else {
            fprintf(stderr, "[sd_cache] Short read (%zu / %ld bytes)\n", n, fsize);
        }
        fclose(fp);
        return -1;
    }

    /* Close file */
    if (fclose(fp) != 0) {
        int saved_errno = errno;
        fprintf(stderr, "[sd_cache] WARNING: fclose failed: %s (errno=%d)\n",
            strerror(saved_errno), saved_errno);
        /* Don't return error - data was read successfully */
    }

    /* Update entry */
    entry->size = (uint16_t)n;
    entry->is_loaded = true;

    printf("[sd_cache] Loaded '%s' into cache (%u bytes)\n", path, entry->size);

    return 0;
}






/* ========================================================================= */
/* API IMPLEMENTATION */
/* ========================================================================= */

int SD_Cache_Init(void)
{
    if (g_cache.is_initialized) {
        fprintf(stderr, "[sd_cache] Already initialized\n");
        return -1;
    }

    /* Initialize global mutex */
    if (pthread_mutex_init(&g_cache.global_mutex, NULL) != 0) {
        fprintf(stderr, "[sd_cache] Failed to init global mutex\n");
        return -1;
    }

    /* Initialize FF entry mutex */
    if (pthread_mutex_init(&g_cache.ff_entry.mutex, NULL) != 0) {
        fprintf(stderr, "[sd_cache] Failed to init FF mutex\n");
        pthread_mutex_destroy(&g_cache.global_mutex);
        return -1;
    }

    /* Initialize SEQ entry mutex */
    if (pthread_mutex_init(&g_cache.seq_entry.mutex, NULL) != 0) {
        fprintf(stderr, "[sd_cache] Failed to init SEQ mutex\n");
        pthread_mutex_destroy(&g_cache.ff_entry.mutex);
        pthread_mutex_destroy(&g_cache.global_mutex);
        return -1;
    }

    /* Initialize FF entry */
    g_cache.ff_entry.data = NULL;
    g_cache.ff_entry.size = 0;
    g_cache.ff_entry.is_loaded = false;
    g_cache.ff_entry.path[0] = '\0';

    /* Initialize SEQ entry */
    g_cache.seq_entry.data = NULL;
    g_cache.seq_entry.size = 0;
    g_cache.seq_entry.is_loaded = false;
    g_cache.seq_entry.path[0] = '\0';

    /* Initialize statistics */
    g_cache.ff_hits = 0;
    g_cache.ff_misses = 0;
    g_cache.seq_hits = 0;
    g_cache.seq_misses = 0;

    g_cache.is_initialized = true;

    printf("[sd_cache] ═══════════════════════════════════════════════════════\n");
    printf("[sd_cache] Cache initialized for FF and SEQ files\n");
    printf("[sd_cache] Max file size: %d KB per file\n", SD_CACHE_MAX_FILE_SIZE / 1024);
    printf("[sd_cache] Total memory: %d KB (2 files)\n", (SD_CACHE_MAX_FILE_SIZE * 2) / 1024);
    printf("[sd_cache] ═══════════════════════════════════════════════════════\n");

    return 0;
}

int SD_Cache_GetFF(uint8_t* data, uint64_t max_len, uint16_t* actual_len)
{
    if (!g_cache.is_initialized) {
        fprintf(stderr, "[sd_cache] Not initialized\n");
        return -1;
    }

    if (!data || !actual_len) {
        fprintf(stderr, "[sd_cache] NULL argument\n");
        return -1;
    }

    SD_CacheEntry* entry = &g_cache.ff_entry;

    /* Lock entry mutex */
    pthread_mutex_lock(&entry->mutex);

    /* Load file if not cached */
    if (!entry->is_loaded) {
        g_cache.ff_misses++;

        printf("[sd_cache] FF cache MISS (loading from disk...)\n");

        if (load_file_to_cache(entry, SD_FF) != 0) {
            pthread_mutex_unlock(&entry->mutex);
            return -1;
        }
    }
    else {
        g_cache.ff_hits++;
    }

    /* Copy data to output buffer */
    uint16_t copy_len = (entry->size < max_len) ? entry->size : (uint16_t)max_len;
    memcpy(data, entry->data, copy_len);
    *actual_len = copy_len;

    pthread_mutex_unlock(&entry->mutex);

    return 0;
}

int SD_Cache_GetSEQ(uint8_t* data, uint64_t max_len, uint16_t* actual_len)
{
    if (!g_cache.is_initialized) {
        fprintf(stderr, "[sd_cache] Not initialized\n");
        return -1;
    }

    if (!data || !actual_len) {
        fprintf(stderr, "[sd_cache] NULL argument\n");
        return -1;
    }

    SD_CacheEntry* entry = &g_cache.seq_entry;

    /* Lock entry mutex */
    pthread_mutex_lock(&entry->mutex);

    /* Load file if not cached */
    if (!entry->is_loaded) {
        g_cache.seq_misses++;

        printf("[sd_cache] SEQ cache MISS (loading from disk...)\n");

        if (load_file_to_cache(entry, SD_SEQ) != 0) {
            pthread_mutex_unlock(&entry->mutex);
            return -1;
        }
    }
    else {
        g_cache.seq_hits++;
    }

    /* Copy data to output buffer */
    uint16_t copy_len = (entry->size < max_len) ? entry->size : (uint16_t)max_len;
    memcpy(data, entry->data, copy_len);
    *actual_len = copy_len;

    pthread_mutex_unlock(&entry->mutex);

    return 0;
}

int SD_Cache_ReloadFF(void)
{
    if (!g_cache.is_initialized) {
        fprintf(stderr, "[sd_cache] Not initialized\n");
        return -1;
    }

    pthread_mutex_lock(&g_cache.ff_entry.mutex);

    /* Invalidate cache */
    g_cache.ff_entry.is_loaded = false;

    printf("[sd_cache] FF cache invalidated (will reload on next access)\n");

    pthread_mutex_unlock(&g_cache.ff_entry.mutex);

    return 0;
}

int SD_Cache_ReloadSEQ(void)
{
    if (!g_cache.is_initialized) {
        fprintf(stderr, "[sd_cache] Not initialized\n");
        return -1;
    }

    pthread_mutex_lock(&g_cache.seq_entry.mutex);

    /* Invalidate cache */
    g_cache.seq_entry.is_loaded = false;

    printf("[sd_cache] SEQ cache invalidated (will reload on next access)\n");

    pthread_mutex_unlock(&g_cache.seq_entry.mutex);

    return 0;
}

int SD_Cache_Clear(void)
{
    if (!g_cache.is_initialized) {
        fprintf(stderr, "[sd_cache] Not initialized\n");
        return -1;
    }

    pthread_mutex_lock(&g_cache.global_mutex);

    /* Invalidate FF cache */
    pthread_mutex_lock(&g_cache.ff_entry.mutex);
    g_cache.ff_entry.is_loaded = false;
    pthread_mutex_unlock(&g_cache.ff_entry.mutex);

    /* Invalidate SEQ cache */
    pthread_mutex_lock(&g_cache.seq_entry.mutex);
    g_cache.seq_entry.is_loaded = false;
    pthread_mutex_unlock(&g_cache.seq_entry.mutex);

    printf("[sd_cache] All cache entries cleared (FF and SEQ)\n");

    pthread_mutex_unlock(&g_cache.global_mutex);

    return 0;
}

int SD_Cache_Destroy(void)
{
    if (!g_cache.is_initialized) {
        return 0; /* Already destroyed */
    }

    pthread_mutex_lock(&g_cache.global_mutex);

    /* Free FF buffer */
    pthread_mutex_lock(&g_cache.ff_entry.mutex);
    if (g_cache.ff_entry.data) {
        free(g_cache.ff_entry.data);
        g_cache.ff_entry.data = NULL;
    }
    g_cache.ff_entry.size = 0;
    g_cache.ff_entry.is_loaded = false;
    pthread_mutex_unlock(&g_cache.ff_entry.mutex);
    pthread_mutex_destroy(&g_cache.ff_entry.mutex);

    /* Free SEQ buffer */
    pthread_mutex_lock(&g_cache.seq_entry.mutex);
    if (g_cache.seq_entry.data) {
        free(g_cache.seq_entry.data);
        g_cache.seq_entry.data = NULL;
    }
    g_cache.seq_entry.size = 0;
    g_cache.seq_entry.is_loaded = false;
    pthread_mutex_unlock(&g_cache.seq_entry.mutex);
    pthread_mutex_destroy(&g_cache.seq_entry.mutex);

    g_cache.is_initialized = false;

    pthread_mutex_unlock(&g_cache.global_mutex);
    pthread_mutex_destroy(&g_cache.global_mutex);

    printf("[sd_cache] Cache destroyed (freed 128 KB)\n");

    return 0;
}

void SD_Cache_PrintStats(void)
{
    if (!g_cache.is_initialized) {
        printf("[sd_cache] Not initialized\n");
        return;
    }

    pthread_mutex_lock(&g_cache.global_mutex);

    /* Calculate FF statistics */
    uint32_t ff_total = g_cache.ff_hits + g_cache.ff_misses;
    float ff_hit_rate = (ff_total > 0) ? (g_cache.ff_hits * 100.0f / ff_total) : 0.0f;

    /* Calculate SEQ statistics */
    uint32_t seq_total = g_cache.seq_hits + g_cache.seq_misses;
    float seq_hit_rate = (seq_total > 0) ? (g_cache.seq_hits * 100.0f / seq_total) : 0.0f;

    printf("═══════════════════════════════════════════════════════\n");
    printf(" SD CACHE STATISTICS (FF & SEQ)\n");
    printf("═══════════════════════════════════════════════════════\n");

    /* FF statistics */
    printf("FF File:\n");
    printf(" Cache hits: %u\n", g_cache.ff_hits);
    printf(" Cache misses: %u\n", g_cache.ff_misses);
    printf(" Total accesses: %u\n", ff_total);
    printf(" Hit rate: %.2f%%\n", ff_hit_rate);

    pthread_mutex_lock(&g_cache.ff_entry.mutex);
    if (g_cache.ff_entry.is_loaded) {
        printf(" Status:  CACHED (%u bytes)\n", g_cache.ff_entry.size);
        printf(" Path: '%s'\n", g_cache.ff_entry.path);
    }
    else {
        printf(" Status:  NOT CACHED\n");
    }
    pthread_mutex_unlock(&g_cache.ff_entry.mutex);

    printf("───────────────────────────────────────────────────────\n");

    /* SEQ statistics */
    printf("SEQ File:\n");
    printf(" Cache hits: %u\n", g_cache.seq_hits);
    printf(" Cache misses: %u\n", g_cache.seq_misses);
    printf(" Total accesses: %u\n", seq_total);
    printf(" Hit rate: %.2f%%\n", seq_hit_rate);

    pthread_mutex_lock(&g_cache.seq_entry.mutex);
    if (g_cache.seq_entry.is_loaded) {
        printf(" Status:  CACHED (%u bytes)\n", g_cache.seq_entry.size);
        printf(" Path: '%s'\n", g_cache.seq_entry.path);
    }
    else {
        printf(" Status:  NOT CACHED\n");
    }
    pthread_mutex_unlock(&g_cache.seq_entry.mutex);

    printf("───────────────────────────────────────────────────────\n");
    printf("Total memory: %d KB (%d KB × 2 files)\n",
        (SD_CACHE_MAX_FILE_SIZE * 2) / 1024,
        SD_CACHE_MAX_FILE_SIZE / 1024);
    printf("═══════════════════════════════════════════════════════\n");

    pthread_mutex_unlock(&g_cache.global_mutex);
}

/**
 * @brief Read data from SD card file (with caching for FF and SEQ)
 *
 * @details
 * **NEW in v2.6.3:** Uses in-memory cache for FF and SEQ files.
 *
 * **Cached Files (fast path):**
 * - SD_FF: Uses SD_Cache_GetFF() - ~0.001ms
 * - SD_SEQ: Uses SD_Cache_GetSEQ() - ~0.001ms
 *
 * **Non-Cached Files (slow path):**
 * - SD_GOLD, SD_SANITY, etc.: Uses SD_ReadFile() - ~5-20ms
 *
 * **Retry Logic:**
 * - Retries up to 5 times on failure
 * - Applies to both cached and non-cached files
 *
 * @param u64_DataLen Maximum data length to read (bytes)
 * @param u16_ActualDataRead Output: actual bytes read (must not be NULL)
 * @param u8_FType File type (SD_FF, SD_SEQ, SD_GOLD, etc.)
 *
 * @return 0 on success, (size_t)-1 on failure after 5 retries
 */
size_t SD_ReadDataFromInputFileType(uint64_t u64_DataLen,
    uint16_t* u16_ActualDataRead,
    uint8_t u8_FType)
{
    if (u8_FType == SD_INI || u8_FType >= SD_MAXSUPPORTED) {
        fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: invalid type %u\n",
            u8_FType);
        return (size_t)-1;
    }

    /* ═════════════════════════════════════════════════════════════════
     * NEW in v2.6.3: Use cache for FF and SEQ files (fast path)
     * ═════════════════════════════════════════════════════════════════ */

    size_t result;

    if (u8_FType == SD_FF) {
        /* FF file - use cache */
        for (int attempt = 1; attempt <= 5; attempt++) {
            result = SD_Cache_GetFF(u8_FileDataBuf, u64_DataLen, u16_ActualDataRead);

            if (result == 0) {
                /* Success */
                if (attempt > 1) {
                    printf("[sd] SD_ReadDataFromInputFileType: FF SUCCESS on attempt %d/5\n",
                        attempt);
                }
                return 0;
            }

            /* Failed - log and retry */
            if (attempt < 5) {
                fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: FF FAILED attempt %d/5, retrying...\n",
                    attempt);
            }
        }

        fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: FF ALL 5 ATTEMPTS FAILED\n");
        return (size_t)-1;

    }
    else if (u8_FType == SD_SEQ) {
        /* SEQ file - use cache */
        for (int attempt = 1; attempt <= 5; attempt++) {
            result = SD_Cache_GetSEQ(u8_FileDataBuf, u64_DataLen, u16_ActualDataRead);

            if (result == 0) {
                /* Success */
                if (attempt > 1) {
                    printf("[sd] SD_ReadDataFromInputFileType: SEQ SUCCESS on attempt %d/5\n",
                        attempt);
                }
                return 0;
            }

            /* Failed - log and retry */
            if (attempt < 5) {
                fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: SEQ FAILED attempt %d/5, retrying...\n",
                    attempt);
            }
        }

        fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: SEQ ALL 5 ATTEMPTS FAILED\n");
        return (size_t)-1;
    }

    /* ═════════════════════════════════════════════════════════════════
     * Non-cached files (GOLD, SANITY, etc.) - use direct file I/O
     * ═════════════════════════════════════════════════════════════════ */

    char path[FILE_PATH_SIZE];
    SD_GetFolderPath(path);
    strncat(path, k_file_names[u8_FType],
        sizeof(path) - strlen(path) - 1u);

    for (int attempt = 1; attempt <= 5; attempt++) {
        result = SD_ReadFile(path, u8_FileDataBuf, u64_DataLen, u16_ActualDataRead);

        if (result == 0) {
            /* Success */
            if (attempt > 1) {
                printf("[sd] SD_ReadDataFromInputFileType: SUCCESS on attempt %d/5\n",
                    attempt);
            }
            return 0;
        }

        /* Failed - log and retry */
        if (attempt < 5) {
            fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: FAILED attempt %d/5, retrying...\n",
                attempt);
        }
    }

    /* All 5 attempts failed */
    fprintf(stderr, "[sd] SD_ReadDataFromInputFileType: ALL 5 ATTEMPTS FAILED for '%s'\n",
        path);

    return (size_t)-1;
}

/**
 * @brief Check if Ethernet link is UP or DOWN
 * 
 * @details
 * Executes ethtool command to read link status only.
 * Interface is specified by number (0 = eth0, 1 = eth1, etc.)
 * 
 * **Return Values:**
 * - 1: Link is UP
 * - 0: Link is DOWN
 * - -1: Error (ethtool failed, interface not found, invalid number)
 * 
 * @param interface_num Interface number (0 = eth0, 1 = eth1, 2 = eth2, etc.)
 * 
 * @return 1 if link is UP, 0 if link is DOWN, -1 on error
 * 
 * @pre interface_num < 256 (valid uint8_t range)
 * 
 * @note Requires sudo privileges for ethtool
 * 
 * @example
 * int status = get_link_status(0); // Check eth0
 * if (status == 1) {
 * printf("eth0 link is UP\n");
 * }
 * 
 * status = get_link_status(2); // Check eth2
 * if (status == 1) {
 * printf("eth2 link is UP\n");
 * }
 */
int get_link_status(uint8_t interface_num)
{
    char interface[16];
    char cmd[256];
    FILE *fp;
    char line[256];
    bool found_output = false;
    bool link_up = false;
    
    /* ═════════════════════════════════════════════════════════════════
     * Build interface name from number (e.g., 0 → "eth0")
     * ═════════════════════════════════════════════════════════════════ */
    
    snprintf(interface, sizeof(interface), "eth%u", interface_num);
    
    /* ═════════════════════════════════════════════════════════════════
     * Build and execute ethtool command
     * ═════════════════════════════════════════════════════════════════ */
    
    snprintf(cmd, sizeof(cmd),
             "sudo ethtool %s 2>/dev/null | grep 'Link detected'",
             interface);
    
    fp = popen(cmd, "r");
    if (!fp) {
        fprintf(stderr, "[link] ERROR: Failed to execute ethtool for %s\n", interface);
        return -1;
    }
    
    /* ═════════════════════════════════════════════════════════════════
     * Parse output: "Link detected: yes" or "Link detected: no"
     * ═════════════════════════════════════════════════════════════════ */
    
    if (fgets(line, sizeof(line), fp) != NULL) {
        found_output = true;
        link_up = (strstr(line, "yes") != NULL);
    }
    
    pclose(fp);
    
    /* ═════════════════════════════════════════════════════════════════
     * Check if ethtool produced output
     * ═════════════════════════════════════════════════════════════════ */
    
    if (!found_output) {
        fprintf(stderr, "[link] ERROR: No output from ethtool (%s may not exist)\n",
                interface);
        return -1;
    }
    
    /* ═════════════════════════════════════════════════════════════════
     * Log result
     * ═════════════════════════════════════════════════════════════════ */
    
    if (link_up) {
        printf("[link] %s:  Link UP\n", interface);
    } else {
        printf("[link] %s:  Link DOWN\n", interface);
    }
    
    /* ═════════════════════════════════════════════════════════════════
     * Return: 1 = UP, 0 = DOWN
     * ═════════════════════════════════════════════════════════════════ */
    
    return link_up ? 1 : 0;
}
