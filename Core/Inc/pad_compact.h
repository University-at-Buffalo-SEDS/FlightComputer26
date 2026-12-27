#ifndef PAD_COMPACT_H
#define PAD_COMPACT_H
/*
 * Persistent-store compaction on the pad (LaunchCore
 * launchcore_persist_reserve_strict). A store write that finds its bank full
 * compacts first, and that erase stalls code fetches from the flash bank. On
 * the first telemetry-loop pass that sees the FC enter Postinit, or the
 * network FLIGHT_STATE enter Fill or Armed (a scrub back to Fill or Idle and
 * a new Armed included), the telemetry thread (the runtime store user) makes
 * room for every store write the flight can make, so none of them compacts
 * in flight. Never once the FC has been past Armed, until it is back in
 * Startup (a reset, or the operator's Startup reset after a Stop, which lets
 * a new Launch be admitted): an operator Kalman stop that returns the FC to
 * Postinit in flight does not run it. Never while the vehicle may be in the
 * air by the launch record (cold_ref_flight_open(): a LAUNCHED record not
 * yet ended, a cold boot's check, a cold-resumed flight, a refused cold boot
 * until the operator's Postinit or a landing), whatever the
 * restored network state says after a reset. The control thread never calls
 * it: it only changes the flight state, which the telemetry thread observes.
 *
 * A failure is counted and logged, nothing else: Postinit, Armed and Launch
 * are neither blocked nor delayed, and the result does not change store
 * readiness (persistent_store_reserve does not go through result()).
 */
#include <stdbool.h>
#include <stdint.h>
#include "board_config.h"
#include "launchcore/persist.h"

#define PAD_COMPACT_SPAN(size) LAUNCHCORE_PERSIST_RECORD_SPAN((size), BOARD_FLASH_WRITE_ALIGNMENT)
/* Store writes possible from Postinit on, twice over:
 * - the flight state (1 byte), once per state after Postinit: Armed, Launch,
 *   Ascent, Coast, Apogee, Descent, Reefing, Landed, Recovery (9);
 * - the buzzer setting (9 bytes) and the underglow setting (1 byte, twice);
 * - the recovery floor (16 bytes) and the recovery boot generation (8 bytes);
 * - the launch record (cold_ref.h FCRF, 48 bytes): LAUNCHED and ENDED.
 * Once over: 9 x 32 + 48 + 2 x 32 + 48 + 32 + 2 x 80 = 640 B; twice: 1280 B. */
#define PAD_COMPACT_FLIGHT_STATES 9u
#define PAD_COMPACT_LAUNCH_RECORD 48u /* COLD_REF_SIZE */
#define PAD_COMPACT_BUDGET_BYTES (2u * (PAD_COMPACT_FLIGHT_STATES * PAD_COMPACT_SPAN(1u) + \
    PAD_COMPACT_SPAN(9u) + 2u * PAD_COMPACT_SPAN(1u) + PAD_COMPACT_SPAN(16u) + PAD_COMPACT_SPAN(8u) + \
    2u * PAD_COMPACT_SPAN(PAD_COMPACT_LAUNCH_RECORD)))

/* fcstructs.h flight_state and the network FLIGHT_STATE set (a)
 * (flight_state_contract.h); telemetry.c checks the first two. */
#define PAD_COMPACT_LOCAL_STARTUP 0u
#define PAD_COMPACT_LOCAL_POSTINIT 1u
#define PAD_COMPACT_LOCAL_ARMED 2u
#define PAD_COMPACT_NET_FILL 2u
#define PAD_COMPACT_NET_ARMED 6u

/* Telemetry thread only, once per loop pass, with current() and
 * flight_state_cache_value(). Runs the reserve once per entry of the local
 * state into Postinit and once per entry of the network state into Fill or
 * Armed, while the local state is at most Armed and has never been past it. */
void pad_compact_on_state(uint8_t local_state, uint8_t network_state);

/* Provided by telemetry.c (host tests provide their own). */
bool pad_compact_on_telemetry_thread(void);
void pad_compact_report_failure(uint32_t status);

extern volatile uint32_t g_pad_compact_runs;        /* reserves run */
extern volatile uint32_t g_pad_compact_compactions; /* of which compacted */
extern volatile uint32_t g_pad_compact_failures;    /* of which failed */
extern volatile uint32_t g_pad_compact_status;      /* last launchcore_persist_status_t */
extern volatile uint32_t g_pad_compact_free;        /* free bytes after the last run */
extern volatile uint32_t g_pad_compact_wrong_thread;/* calls refused off the telemetry thread */
#endif
