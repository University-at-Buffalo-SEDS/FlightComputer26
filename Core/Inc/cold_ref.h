/*
 * The launch record: the pad reference a cold boot in the air needs
 * (cold_boot_rule.h, docs/watchdog.md "Cold boot in the air").
 *
 * One persistent-store key, COLD_REF_KEY, 48 bytes, little-endian:
 *   0  u16 version (1), u16 size (48)
 *   4  u8 state (LAUNCHED 1, ENDED 2), u8 flags (COLD_REF_F_*), u16 0
 *   8  u32 launch sequence (the previous record's + 1)
 *  12  u32 recovery-owner epoch at the admission (diagnostic)
 *  16  u64 network Unix ms of the admission (COLD_REF_F_TIME)
 *  24  f32 pad pressure, Pa (COLD_REF_F_BARO: 30..110 kPa)
 *  28  f32 pad pressure altitude, m MSL (ISA; informational)
 *  32  f32 pad GPS altitude, m MSL (COLD_REF_F_GPS: the locked pad anchor)
 *  36  f32 pad latitude, f32 pad longitude (COLD_REF_F_PAD)
 *  44  u32 CRC-32 (IEEE) of bytes 0..43
 *
 * Written LAUNCHED once per flight the station's Launch admitted (a HITL
 * Launch too; never an operator Kalman start, FAKESTATION or other internal
 * Launch), from the lowest-priority task, about 0.1 s after the admission:
 * the Launch path itself is not changed. Rewritten ENDED when the FC
 * reaches Landed, when a Postinit is requested, when the operator's Stop or
 * a reset leaves the flight needing a new Launch, when a cold boot finds the
 * operator's ABORT latch covering it, and when a cold boot's check gives up:
 * each only ever removes an enable. A torn write reads back as the
 * previous record (the store's boot repair) or as damage: no enable.
 */
#ifndef COLD_REF_H
#define COLD_REF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define COLD_REF_KEY      UINT32_C(0x46435246) /* 'FCRF' */
#define COLD_REF_VERSION  1U
#define COLD_REF_SIZE     48U
#define COLD_REF_RECENT_MS   (24ULL * 3600ULL * 1000ULL)
#define COLD_REF_FUTURE_MS   60000ULL   /* clock slack for a record "ahead" */
#define COLD_REF_P_MIN_PA    30000.0f
#define COLD_REF_P_MAX_PA    110000.0f
#define COLD_REF_TIME_ERR_US 10000000U  /* network time error bound accepted */

enum { COLD_REF_NONE = 0, COLD_REF_LAUNCHED = 1, COLD_REF_ENDED = 2 };
enum { COLD_REF_F_TIME = 1U, COLD_REF_F_GPS = 2U, COLD_REF_F_PAD = 4U,
       COLD_REF_F_BARO = 8U };

typedef struct {
  uint8_t state, flags;
  uint32_t seq, epoch;
  uint64_t unix_ms;
  float p0_pa, p0_alt_m, gps_ground_m, pad_lat, pad_lon;
} cold_ref_record;

/* Pure (host-tested). */
void cold_ref_encode(const cold_ref_record *r, uint8_t out[COLD_REF_SIZE]);
/* False for a wrong size, version, state or CRC; flags whose values are not
 * plausible are cleared. */
bool cold_ref_decode(const uint8_t *in, size_t size, cold_ref_record *r);
/* LAUNCHED with a pad pressure. */
bool cold_ref_enabling(const cold_ref_record *r);
/* From the last 24 h by the network clock (now_unix_ms 0: no time): never
 * more than COLD_REF_FUTURE_MS ahead of it. */
bool cold_ref_recent(const cold_ref_record *r, uint64_t now_unix_ms);

/* FC glue (cold_ref.c). */
extern volatile uint32_t g_cold_ref_state;    /* stored state, COLD_REF_* */
extern volatile uint32_t g_cold_ref_check;    /* COLD_BOOT_* of this boot */
extern volatile uint32_t g_cold_ref_why;      /* COLD_WHY_* of the last pair */
extern volatile uint32_t g_cold_ref_writes;
extern volatile uint32_t g_cold_ref_errors;
extern volatile uint32_t g_cold_ref_stop_end_ms; /* Stop -> ENDED in flash, ms */
extern volatile uint32_t g_fc_cold_resumed;   /* deployment re-enabled */
/* Set with the enable when falling at or below REEF_TARGET_ALT: the
 * evaluator's next cycle fires the drogue, then the main. */
extern volatile uint32_t g_fc_cold_main_now;

/* The operator's ABORT latch (TAMP backup registers 30-31, docs/watchdog.md).
 * fc_recovery_manual_stop_original_utc() sets it under the IRQ mask, first,
 * for every newly admitted Stop; only a new admitted flight's LAUNCHED write
 * clears it (cold_ref_service). While it covers the stored record, no cold
 * boot arms or enables. */
void cold_ref_stop_latch_locked(void);
/* The same setter, after it released the IRQ mask: wake the store task so
 * the Stop's ENDED write is tried at once (no flash work in the caller). */
void cold_ref_stop_wake(void);
/* flight_state_cache.c's FLIGHT_STATE callback (telemetry task), before the
 * frozen persist_update: a station write of Aborted (15) from the GS or the
 * RRLS (the manual Stop's sender check, no 15 s freshness gate), with its
 * original station stamp (a reply to the FC's own post-boot GET keeps it). While a
 * cold boot's check is pending and the stamp is after this record's Launch
 * by the network clock, the enable refuses. Never revokes an enable. */
void cold_ref_station_aborted(uint16_t time_epoch, uint64_t stamp_ms);
/* pad_compact.c: true while the vehicle may be in the air by this record (a
 * LAUNCHED record not yet ended, a cold boot's check pending, a cold-resumed
 * flight, or this boot's check refused it, until the operator's Postinit or
 * a landing): no pad reserve then. */
bool cold_ref_flight_open(void);
#define COLD_REF_ABORT_SLACK_MS 2000ULL /* the record's time trails the admission */

/* MAIN, store boot phase, before any task: read the record. */
void cold_ref_boot_read(void);
/* MAIN, after fc_watchdog_recovery_boot(): start the check on a cold boot
 * (not a watchdog reset) with an enabling record. */
void cold_ref_boot_arm(uint32_t reset_flags);
/* Acquisition (data_streaming_mode), every pass while the check is pending:
 * the fresh samples (NULL / NaN: none) and the newest GPS fix. */
bool cold_ref_check_pending(void);
void cold_ref_check_step(const float *accel, float pressure_pa);
void cold_ref_check_gps(uint32_t fix_ms, float alt_m, float lat, float lon);
/* The lowest-priority store task, and one pass of it (every 100 ms; at once
 * after cold_ref_stop_wake()). */
unsigned int create_cold_ref_thread(void *byte_pool);
void cold_ref_service(void);
/* Telemetry task, every loop: the record's notes to the station (boot
 * state, written with its flags, ended with the reason, write refused). */
void cold_ref_report(void);

/* sensor_thread.c: the newest GPS position (the pad, before Launch). */
bool fc_gps_rail(float *lat, float *lon);

#endif
