/******************************************************************************/
/* DoIP Protocol Tools Library                                                */
/* Author: Zachary Polikarpus                                                 */
/*         Magna Electronics                                                  */
/* Version: 0.2.0                                                             */
/******************************************************************************/

#if !defined(__DOIP_PROTO_H__)
#define __DOIP_PROTO_H__

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// for 3-byte quantities
typedef uint32_t uint24_t;

/**
 * @brief Stuff a U8 into the given buffer
 * 
 * @param[in] out A pointer to the buffer to stuff the u8 into
 * @param[out] out A pointer to the buffer after the stuffed u8
 * @param val The u8 to stuff
 */
void proto_stuffU8(uint8_t **out, uint8_t val);

/**
 * @brief Stuff a big-endian U16 into the given buffer
 * 
 * @param[in] out A pointer to the buffer to stuff the u16 into
 * @param[out] out A pointer to the buffer after the stuffed u16
 * @param val The u16 to stuff
 */
void proto_stuffU16(uint8_t **out, uint16_t val);

/**
 * @brief Stuff a big-endian U24 into the given buffer
 * 
 * @param[in] out A pointer to the buffer to stuff the u24 into
 * @param[out] out A pointer to the buffer after the stuffed u24
 * @param val The u24 to stuff
 */
void proto_stuffU24(uint8_t **out, uint24_t val);

/**
 * @brief Stuff a big-endian U32 into the given buffer
 * 
 * @param[in] out A pointer to the buffer to stuff the u32 into
 * @param[out] out A pointer to the buffer after the stuffed u32
 * @param val The u32 to stuff
 */
void proto_stuffU32(uint8_t **out, uint32_t val);

/**
 * @brief Stuff a sequence of bytes into the given buffer
 * 
 * @param[in] out A pointer to the buffer to stuff the bytes into
 * @param[out] out A pointer to the buffer after the stuffed bytes
 * @param in A buffer containing the bytes to be stuffed
 * @param len The number of bytes to stuff
 */
void proto_stuffMem(uint8_t **out, uint8_t *in, size_t len);

/**
 * @brief Pull a U8 from the given buffer
 * 
 * @param[in] in A pointer to the buffer to pull from
 * @param[out] in A pointer to the buffer after the pulled U8
 * @param[in] length A pointer to the size of the buffer in bytes
 * @param[out] length A pointer to the remaining size of the buffer in bytes
 * @param out A pointer to the pulled U8
 * @return true if the buffer contains enough data to pull a U8
 * @return false if there isn't enough data in the buffer
 */
bool proto_pullU8(uint8_t **in, size_t *length, uint8_t *out);

/**
 * @brief Pull a U16 from the given buffer
 * 
 * @param[in] in A pointer to the buffer to pull from
 * @param[out] in A pointer to the buffer after the pulled U16
 * @param[in] length A pointer to the size of the buffer in bytes
 * @param[out] length A pointer to the remaining size of the buffer in bytes
 * @param out A pointer to the pulled U16
 * @return true if the buffer contains enough data to pull a U16
 * @return false if there isn't enough data in the buffer
 */
bool proto_pullU16(uint8_t **in, size_t *length, uint16_t *out);

/**
 * @brief Pull a U24 from the given buffer
 * 
 * @param[in] in A pointer to the buffer to pull from
 * @param[out] in A pointer to the buffer after the pulled U24
 * @param[in] length A pointer to the size of the buffer in bytes
 * @param[out] length A pointer to the remaining size of the buffer in bytes
 * @param out A pointer to the pulled U24
 * @return true if the buffer contains enough data to pull a U24
 * @return false if there isn't enough data in the buffer
 */
bool proto_pullU24(uint8_t **in, size_t *length, uint24_t *out);

/**
 * @brief Pull a U32 from the given buffer
 * 
 * @param[in] in A pointer to the buffer to pull from
 * @param[out] in A pointer to the buffer after the pulled U32
 * @param[in] length A pointer to the size of the buffer in bytes
 * @param[out] length A pointer to the remaining size of the buffer in bytes
 * @param out A pointer to the pulled U32
 * @return true if the buffer contains enough data to pull a U32
 * @return false if there isn't enough data in the buffer
 */
bool proto_pullU32(uint8_t **in, size_t *length, uint32_t *out);

/**
 * @brief Pull a sequence of bytes from the given buffer
 * 
 * @param[in] in A pointer to the buffer to pull from
 * @param[out] in A pointer to the buffer after the pulled data
 * @param[in] in_len A pointer to the size of the input buffer in bytes
 * @param[out] in_len A pointer to the remaining size of the input buffer
 * @param out A pointer to the buffer to pull data into
 * @param[in] out_len A pointer to the size of the output buffer. Set the
 *                    initial value to 0 to pull all remaining data without
 *                    ever failing
 * @param[out] out_len A pointer to the total number of bytes pulled
 * @return true if out_len bytes were successfully pulled
 * @return false if out_len bytes could not be pulled
 */
bool proto_pullMem(uint8_t **in, size_t *in_len, uint8_t *out, size_t *out_len);

#endif // __DOIP_PROTO_H__
