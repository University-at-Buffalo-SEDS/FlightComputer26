/* Core/Src/cold_ref_record.c: the launch record's format (cold_ref.h). */

#include "cold_ref.h"
#include <string.h>

static uint32_t crc32_ieee(const uint8_t *p, size_t n)
{
  uint32_t crc = ~0U;
  while (n--) {
    crc ^= *p++;
    for (unsigned bit = 0; bit < 8U; ++bit)
      crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
  }
  return ~crc;
}

static bool finite_f(float v)
{
  union { float f; uint32_t u; } c = { .f = v };
  return (c.u & 0x7f800000u) != 0x7f800000u;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
  for (unsigned i = 0; i < 4U; ++i) p[i] = (uint8_t)(v >> (8U * i));
}
static void put64(uint8_t *p, uint64_t v)
{
  for (unsigned i = 0; i < 8U; ++i) p[i] = (uint8_t)(v >> (8U * i));
}
static void putf(uint8_t *p, float v) { uint32_t u; memcpy(&u, &v, 4); put32(p, u); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t get64(const uint8_t *p) { return (uint64_t)get32(p) | ((uint64_t)get32(p + 4) << 32); }
static float getf(const uint8_t *p) { const uint32_t u = get32(p); float v; memcpy(&v, &u, 4); return v; }

void cold_ref_encode(const cold_ref_record *r, uint8_t out[COLD_REF_SIZE])
{
  memset(out, 0, COLD_REF_SIZE);
  put16(out, COLD_REF_VERSION);
  put16(out + 2, COLD_REF_SIZE);
  out[4] = r->state;
  out[5] = r->flags;
  put32(out + 8, r->seq);
  put32(out + 12, r->epoch);
  put64(out + 16, r->unix_ms);
  putf(out + 24, r->p0_pa);
  putf(out + 28, r->p0_alt_m);
  putf(out + 32, r->gps_ground_m);
  putf(out + 36, r->pad_lat);
  putf(out + 40, r->pad_lon);
  put32(out + 44, crc32_ieee(out, 44U));
}

bool cold_ref_decode(const uint8_t *in, size_t size, cold_ref_record *r)
{
  memset(r, 0, sizeof *r);
  if (size != COLD_REF_SIZE || get16(in) != COLD_REF_VERSION || get16(in + 2) != COLD_REF_SIZE ||
      get32(in + 44) != crc32_ieee(in, 44U) || get16(in + 6) != 0U)
    return false;
  if (in[4] != COLD_REF_LAUNCHED && in[4] != COLD_REF_ENDED) return false;
  r->state = in[4];
  r->flags = in[5] & (COLD_REF_F_TIME | COLD_REF_F_GPS | COLD_REF_F_PAD | COLD_REF_F_BARO);
  r->seq = get32(in + 8);
  r->epoch = get32(in + 12);
  r->unix_ms = get64(in + 16);
  r->p0_pa = getf(in + 24);
  r->p0_alt_m = getf(in + 28);
  r->gps_ground_m = getf(in + 32);
  r->pad_lat = getf(in + 36);
  r->pad_lon = getf(in + 40);
  if (r->unix_ms == 0ULL) r->flags &= (uint8_t)~COLD_REF_F_TIME;
  if (!finite_f(r->p0_pa) || !(r->p0_pa >= COLD_REF_P_MIN_PA && r->p0_pa <= COLD_REF_P_MAX_PA))
    r->flags &= (uint8_t)~COLD_REF_F_BARO;
  if (!finite_f(r->gps_ground_m) || !(r->gps_ground_m > -1000.0f && r->gps_ground_m < 9000.0f))
    r->flags &= (uint8_t)~COLD_REF_F_GPS;
  if (!finite_f(r->pad_lat) || !finite_f(r->pad_lon) ||
      !(r->pad_lat >= -90.0f && r->pad_lat <= 90.0f) ||
      !(r->pad_lon >= -180.0f && r->pad_lon <= 180.0f))
    r->flags &= (uint8_t)~COLD_REF_F_PAD;
  return true;
}

bool cold_ref_enabling(const cold_ref_record *r)
{
  return r->state == COLD_REF_LAUNCHED && (r->flags & COLD_REF_F_BARO);
}

bool cold_ref_recent(const cold_ref_record *r, uint64_t now_unix_ms)
{
  if (!(r->flags & COLD_REF_F_TIME) || r->unix_ms == 0ULL || now_unix_ms == 0ULL) return false;
  if (now_unix_ms < r->unix_ms) return r->unix_ms - now_unix_ms <= COLD_REF_FUTURE_MS;
  return now_unix_ms - r->unix_ms <= COLD_REF_RECENT_MS;
}
