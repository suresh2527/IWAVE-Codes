/******************************************************************************/
/* DoIP Protocol Tools Library                                                */
/* Author: Zachary Polikarpus                                                 */
/*         Magna Electronics                                                  */
/* Version: 0.2.0                                                             */
/******************************************************************************/

#include "protocol_tools.h"
#include <string.h>

// Formatting Utilities

void proto_stuffU8(uint8_t **out, uint8_t val)
{
  (*out)[0] = val;
  *out = &((*out)[sizeof(val)]);
}

void proto_stuffU16(uint8_t **out, uint16_t val)
{
  (*out)[0] = (val >> 8) & 0xFF;
  (*out)[1] = (val >> 0) & 0xFF;
  *out = &((*out)[sizeof(val)]);
}

void proto_stuffU24(uint8_t **out, uint24_t val)
{
  (*out)[0] = (val >> 16) & 0xFF;
  (*out)[1] = (val >> 8) & 0xFF;
  (*out)[2] = (val >> 0) & 0xFF;
  *out = &((*out)[3]);
}

void proto_stuffU32(uint8_t **out, uint32_t val)
{
  (*out)[0] = (val >> 24) & 0xFF;
  (*out)[1] = (val >> 16) & 0xFF;
  (*out)[2] = (val >> 8) & 0xFF;
  (*out)[3] = (val >> 0) & 0xFF;
  *out = &((*out)[sizeof(val)]);
}

void proto_stuffMem(uint8_t **out, uint8_t *in, size_t len)
{
  memcpy(*out, in, len);
  *out = &((*out)[len]);
}

// End Formatting Utilities
// Parsing Utilities

bool proto_pullU8(uint8_t **in, size_t *length, uint8_t *out)
{
  if (*length < sizeof(uint8_t)) return false;
  *out = (*in)[0];
  *in = &((*in)[sizeof(uint8_t)]);
  *length -= sizeof(uint8_t);
  return true;
}

bool proto_pullU16(uint8_t **in, size_t *length, uint16_t *out)
{
  if (*length < sizeof(uint16_t)) return false;
  *out = (*in)[0];
  *out = (*out << 8) + (*in)[1];
  *in = &((*in)[sizeof(uint16_t)]);
  *length -= sizeof(uint16_t);
  return true;
}

bool proto_pullU24(uint8_t **in, size_t *length, uint24_t *out)
{
  if (*length < 3) return false;
  *out = (*in)[0];
  *out = (*out << 8) + (*in)[1];
  *out = (*out << 8) + (*in)[2];
  *in = &((*in)[3]);
  *length -= 3;
  return true;
}

bool proto_pullU32(uint8_t **in, size_t *length, uint32_t *out)
{
  if (*length < sizeof(uint32_t)) return false;
  *out = (*in)[0];
  *out = (*out << 8) + (*in)[1];
  *out = (*out << 8) + (*in)[2];
  *out = (*out << 8) + (*in)[3];
  *in = &((*in)[sizeof(uint32_t)]);
  *length -= sizeof(uint32_t);
  return true;
}

bool proto_pullMem(uint8_t **in, size_t *in_len, uint8_t *out, size_t *out_len)
{
  if (*out_len == 0) *out_len = *in_len;
  if (*in_len < *out_len) return false;
  memcpy(out, *in, *out_len);
  *in = &((*in)[*out_len]);
  *in_len -= *out_len;
  return true;
}

// End Parsing Utilities
