#ifndef PAD_COMPACT_H
#define PAD_COMPACT_H
/*
 * Persistent-store compaction on the pad (LaunchCore
 * launchcore_persist_reserve_strict). A store write that finds its bank full
 * compacts first, and that erase stalls code fetches from the flash bank. On
 * the first telemetry-loop pass that sees Postinit, the telemetry thread (the
 * runtime store user) makes room for every store write the flight can make,
 * so none of them compacts in flight. The control thread never calls it: it
 * only changes the flight state, which the telemetry thread observes.
 *
 * A failure is counted and logged, nothing else: Postinit, Armed and Launch
 * are neither blocked nor delayed, and store readiness is not touched.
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
 * - the recovery floor (16 bytes) and the recovery boot generation (8 bytes). */
#define PAD_COMPACT_FLIGHT_STATES 9u
#define PAD_COMPACT_BUDGET_BYTES (2u * (PAD_COMPACT_FLIGHT_STATES * PAD_COMPACT_SPAN(1u) + \
    PAD_COMPACT_SPAN(9u) + 2u * PAD_COMPACT_SPAN(1u) + PAD_COMPACT_SPAN(16u) + PAD_COMPACT_SPAN(8u)))

/* Telemetry thread only, once per loop pass: in_postinit is current() == Postinit.
 * Runs the reserve once per entry into Postinit. */
void pad_compact_on_state(bool in_postinit);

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
