"""Persistent-store compaction on the pad (Core/Src/pad_compact.c).

A store write that finds its bank full compacts first, and that erase stalls
code fetches. On entering Postinit, and on each network entry into Fill or
Armed while the FC has not been past Armed, the telemetry thread reserves room
for every store write the flight can make. Checked here with the real
pad_compact.c and the pinned LaunchCore persistent store on the FC's store
geometry (16 KiB, two 8 KiB banks, 16-byte writes):
- on a nearly full store, the flight's writes from Armed to Recovery erase
  without the reserve (the behaviour before this change) and erase nothing
  after it;
- pad scrubs after Postinit (Armed -> Fill -> Armed, underglow toggles) push
  the next compaction into flight with the Postinit trigger alone, and not
  with the Fill/Armed triggers;
- never after Launch, even when an operator Kalman stop returns the FC to
  Postinit in flight;
- one reserve per entry, never off the telemetry thread; the control thread
  does not call it;
- a failure is counted and reported, and touches no launch gate.
"""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

from native_sdk import configured_dependency_source

ROOT = Path(__file__).resolve().parents[1]

STORE_H = r'''
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "launchcore/persist.h"
launchcore_persist_status_t persistent_store_reserve(uint32_t min_free, bool *compacted, uint32_t *free_after);
'''

MAIN = r'''
#include "pad_compact.h"
#include "persistent_store.h"
#include "launchcore/storage.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define STORE_SIZE 0x4000u
#define ERASE_SIZE 0x2000u
static uint8_t flash[STORE_SIZE];
static unsigned erases, reports, on_telemetry = 1;
static launchcore_storage_status_t f_init(void) { return LAUNCHCORE_STORAGE_OK; }
static launchcore_storage_status_t f_read(uint32_t a, void *p, uint32_t n) { memcpy(p, flash + a, n); return LAUNCHCORE_STORAGE_OK; }
static launchcore_storage_status_t f_write(uint32_t a, const void *p, uint32_t n) {
    assert(a % 16u == 0u);
    for (uint32_t i = 0; i < n; ++i) { assert((flash[a + i] & ((const uint8_t *)p)[i]) == ((const uint8_t *)p)[i]); flash[a + i] = ((const uint8_t *)p)[i]; }
    return LAUNCHCORE_STORAGE_OK;
}
static launchcore_storage_status_t f_erase(uint32_t a, uint32_t n) {
    assert(a % ERASE_SIZE == 0u && n % ERASE_SIZE == 0u); ++erases; memset(flash + a, 0xFF, n); return LAUNCHCORE_STORAGE_OK;
}
static launchcore_storage_layout_t geometry;
static const launchcore_storage_layout_t *f_layout(void) { return &geometry; }
static const launchcore_storage_driver_t fake = {.init = f_init, .read = f_read, .write = f_write, .erase = f_erase, .layout = f_layout};

/* persistent_store.c's reserve without ThreadX: the same LaunchCore calls. */
launchcore_persist_status_t persistent_store_reserve(uint32_t min_free, bool *compacted, uint32_t *free_after) {
    launchcore_persist_strict_info_t info; launchcore_persist_space_t space;
    if (compacted) *compacted = false;
    if (free_after) *free_after = 0u;
    launchcore_persist_status_t s = launchcore_persist_reserve_strict(min_free, compacted, &info);
    if (free_after && launchcore_persist_space_strict(&space, &info) == LAUNCHCORE_PERSIST_OK) *free_after = space.free;
    return s;
}
bool pad_compact_on_telemetry_thread(void) { return on_telemetry != 0u; }
/* cold_ref.c: the vehicle may be in the air by the launch record. */
static bool flight_open;
bool cold_ref_flight_open(void) { return flight_open; }
void pad_compact_report_failure(uint32_t status) { (void)status; ++reports; }

static void set(uint32_t key, const void *v, size_t n) {
    launchcore_persist_strict_info_t info;
    assert(launchcore_persist_set_strict(key, v, n, &info) == LAUNCHCORE_PERSIST_OK);
}
#define FLIGHT_STATE 0x46535441u
#define BUZZER 0x425A5A52u
#define UNDERGLOW 0x55474C57u
#define FLOOR 0x4252464Cu
#define BOOT 0x42524745u
#define LAUNCH_RECORD 0x46435246u /* cold_ref.h FCRF */
static uint8_t image[STORE_SIZE];

/* A commissioned store, then flight-state and underglow writes until less
 * than half the budget is free: the next flight would compact. */
static void fill_until(uint32_t free_below);
static void nearly_full(void) { fill_until(PAD_COMPACT_BUDGET_BYTES / 2u); }
static void fill_until(uint32_t free_below) {
    memset(flash, 0xFF, sizeof flash); erases = 0;
    launchcore_persist_strict_info_t info; uint8_t id[8] = {1}, floor[16] = {2}, marker[40] = {3}, buzz[9] = {1};
    assert(launchcore_persist_provision_virgin_strict(BOOT, id, sizeof id, &info) == LAUNCHCORE_PERSIST_OK);
    set(FLOOR, floor, sizeof floor); set(0x434D4D53u, marker, sizeof marker); set(BUZZER, buzz, sizeof buzz);
    launchcore_persist_space_t space; uint8_t v = 0;
    for (;;) {
        assert(launchcore_persist_space_strict(&space, &info) == LAUNCHCORE_PERSIST_OK);
        if (space.free < free_below) break;
        v = (uint8_t)((v + 1u) % 3u); set(v == 2u ? UNDERGLOW : FLIGHT_STATE, &v, 1);
    }
    erases = 0;
}
/* Every store write from Postinit on: flight states Armed..Recovery, buzzer,
 * underglow twice, recovery floor, boot generation and the launch record
 * (LAUNCHED, then ENDED). Returns the erases. */
static unsigned flight(void) {
    const unsigned before = erases; uint8_t buzz[9] = {0}, floor[16] = {9}, id[8] = {7}, rec[48] = {1};
    set(LAUNCH_RECORD, rec, sizeof rec);
    for (uint8_t state = 2; state <= 10; ++state) set(FLIGHT_STATE, &state, 1);
    set(BUZZER, buzz, sizeof buzz); uint8_t u = 1; set(UNDERGLOW, &u, 1); u = 0; set(UNDERGLOW, &u, 1);
    set(FLOOR, floor, sizeof floor); set(BOOT, id, sizeof id);
    rec[0] = 2; set(LAUNCH_RECORD, rec, sizeof rec);
    return erases - before;
}
static void check_values(void) {
    launchcore_persist_strict_info_t info; uint8_t v = 0; size_t n = 1;
    assert(launchcore_persist_get_strict(FLIGHT_STATE, &v, &n, &info) == LAUNCHCORE_PERSIST_OK && v == 10);
    uint8_t m[40]; n = sizeof m; assert(launchcore_persist_get_strict(0x434D4D53u, m, &n, &info) == LAUNCHCORE_PERSIST_OK && m[0] == 3);
}

enum { STARTUP, POSTINIT, ARMED, LAUNCH, ASCENT };            /* fcstructs.h */
enum { N_IDLE = 1, N_FILL = 2, N_ARMED = 6, N_LAUNCH = 7, N_IN_FLIGHT = 16 }; /* network */
static uint32_t free_now(void) {
    launchcore_persist_strict_info_t info; launchcore_persist_space_t space;
    assert(launchcore_persist_space_strict(&space, &info) == LAUNCHCORE_PERSIST_OK);
    return space.free;
}
/* Pad scrubs after Postinit: the station goes Fill -> Armed and the underglow
 * is toggled each time (FLIGHT_STATE persisted by the FC); the FC itself stays
 * in Postinit. With retrigger the telemetry loop sees the network state;
 * without, only the Postinit trigger (which a scrub never re-enters). */
static void scrubs(unsigned cycles, int retrigger) {
    for (unsigned i = 0; i < cycles; ++i) {
        uint8_t n = N_FILL, u = (uint8_t)(i & 1u);
        set(FLIGHT_STATE, &n, 1); set(UNDERGLOW, &u, 1);
        pad_compact_on_state(POSTINIT, retrigger ? N_FILL : N_IDLE);
        n = N_ARMED; set(FLIGHT_STATE, &n, 1); set(UNDERGLOW, &u, 1);
        pad_compact_on_state(POSTINIT, retrigger ? N_ARMED : N_IDLE);
    }
}

int main(int argc, char **argv) {
    assert(argc == 2);
    geometry = (launchcore_storage_layout_t){0};
    geometry.persistent_data_base = 0; geometry.persistent_data_size = STORE_SIZE;
    geometry.persistent_data_erase_size = ERASE_SIZE; geometry.persistent_data_write_size = 16;
    launchcore_storage_set_driver(&fake);
    assert(launchcore_storage_init() == LAUNCHCORE_STORAGE_OK);
    if (!strcmp(argv[1], "flight")) {
        nearly_full(); memcpy(image, flash, sizeof image);
        const unsigned without = flight();
        assert(without > 0u); /* before this change: the flight compacts */
        memcpy(flash, image, sizeof flash); erases = 0;
        pad_compact_on_state(STARTUP, N_IDLE);       /* Startup */
        assert(g_pad_compact_runs == 0u && erases == 0u);
        pad_compact_on_state(POSTINIT, N_IDLE);      /* Postinit: one reserve, on the pad */
        assert(g_pad_compact_runs == 1u && g_pad_compact_compactions == 1u && erases == 1u);
        assert(g_pad_compact_failures == 0u && g_pad_compact_free >= PAD_COMPACT_BUDGET_BYTES);
        pad_compact_on_state(POSTINIT, N_IDLE);      /* still Postinit: not again */
        assert(g_pad_compact_runs == 1u);
        assert(flight() == 0u);                      /* Armed..Recovery: no erase in flight */
        check_values();
        printf("budget %u B: %u erase(s) in flight without the reserve, 0 after it\n",
               (unsigned)PAD_COMPACT_BUDGET_BYTES, without);
        return 0;
    }
    if (!strcmp(argv[1], "reentry")) {
        nearly_full();
        pad_compact_on_state(POSTINIT, N_IDLE); assert(g_pad_compact_runs == 1u && erases == 1u);
        pad_compact_on_state(STARTUP, N_IDLE); pad_compact_on_state(POSTINIT, N_IDLE); /* Postinit again after a reset to Startup */
        assert(g_pad_compact_runs == 2u && g_pad_compact_compactions == 1u && erases == 1u); /* room left: no write */
        return 0;
    }
    if (!strcmp(argv[1], "scrubs")) {
        /* Just over the budget free at Postinit: the reserve has nothing to do. */
        fill_until(PAD_COMPACT_BUDGET_BYTES + 32u); assert(free_now() >= PAD_COMPACT_BUDGET_BYTES);
        memcpy(image, flash, sizeof image);
        pad_compact_on_state(STARTUP, N_IDLE); pad_compact_on_state(POSTINIT, N_IDLE);
        assert(g_pad_compact_runs == 1u && erases == 0u);
        scrubs(10u, 0);                                  /* 40 pad writes, Postinit trigger only */
        const unsigned without = flight();
        assert(without > 0u);                            /* the next compaction lands in flight */
        memcpy(flash, image, sizeof flash); erases = 0; g_pad_compact_runs = 0u; g_pad_compact_compactions = 0u;
        pad_compact_on_state(STARTUP, N_IDLE); pad_compact_on_state(POSTINIT, N_IDLE);
        scrubs(10u, 1);                                  /* every Fill and Armed entry checks */
        assert(g_pad_compact_runs == 21u && g_pad_compact_compactions >= 1u);
        assert(free_now() >= PAD_COMPACT_BUDGET_BYTES);
        const unsigned on_pad = erases;
        pad_compact_on_state(LAUNCH, N_LAUNCH);
        assert(flight() == 0u && erases == on_pad);       /* compacted on the pad, not in flight */
        printf("scrubs: %u erase(s) in flight with the Postinit trigger only, 0 with Fill/Armed\n", without);
        return 0;
    }
    if (!strcmp(argv[1], "after_launch")) {
        nearly_full();
        pad_compact_on_state(POSTINIT, N_ARMED); assert(g_pad_compact_runs == 1u);
        pad_compact_on_state(ARMED, N_ARMED);
        pad_compact_on_state(LAUNCH, N_LAUNCH);
        pad_compact_on_state(ASCENT, N_IN_FLIGHT);
        nearly_full();                                   /* store as full as before */
        erases = 0;
        pad_compact_on_state(POSTINIT, N_IN_FLIGHT);     /* operator Kalman stop in flight */
        pad_compact_on_state(POSTINIT, N_FILL);          /* and a stray network Fill */
        pad_compact_on_state(ARMED, N_ARMED);
        assert(g_pad_compact_runs == 1u && erases == 0u); /* never after Launch */
        return 0;
    }
    if (!strcmp(argv[1], "relaunch")) {
        /* Stop, a Startup reset (the FC back in Startup: a new Launch may be
         * admitted) and a new flight in the same boot: the reserve runs again
         * before it. A Kalman stop (Postinit/Armed) never re-arms it. */
        nearly_full();
        pad_compact_on_state(POSTINIT, N_ARMED); pad_compact_on_state(ARMED, N_ARMED);
        pad_compact_on_state(LAUNCH, N_LAUNCH); pad_compact_on_state(ASCENT, N_IN_FLIGHT);
        assert(g_pad_compact_runs == 1u);
        pad_compact_on_state(POSTINIT, N_IN_FLIGHT);     /* Kalman stop: still off */
        assert(g_pad_compact_runs == 1u);
        pad_compact_on_state(STARTUP, N_IDLE);           /* the Startup reset */
        nearly_full(); erases = 0;
        pad_compact_on_state(POSTINIT, N_IDLE);          /* the next flight's Postinit */
        assert(g_pad_compact_runs == 2u && erases == 1u);
        assert(flight() == 0u);                          /* its writes, LAUNCHED/ENDED too: no erase */
        return 0;
    }
    if (!strcmp(argv[1], "cold_boot")) {
        /* A reset in flight: Startup, the network FLIGHT_STATE restored from
         * flash still Armed, a LAUNCHED record (its cold check pending). The
         * first pass sees "entered" Armed: no reserve in the air. */
        nearly_full(); flight_open = true;
        pad_compact_on_state(STARTUP, N_ARMED);
        pad_compact_on_state(STARTUP, N_ARMED);
        assert(g_pad_compact_runs == 0u && erases == 0u);
        /* Landed and the record ended: the kept entry runs on the ground. */
        flight_open = false;
        pad_compact_on_state(STARTUP, N_ARMED);
        assert(g_pad_compact_runs == 1u);
        return 0;
    }
    if (!strcmp(argv[1], "stop_reset_airborne")) {
        /* Launch, the operator's Stop and a Startup reset in the air, the
         * Stop's ENDED not yet in flash: a network Fill or Armed or a
         * Postinit then must not reserve. */
        nearly_full();
        pad_compact_on_state(POSTINIT, N_ARMED); pad_compact_on_state(ARMED, N_ARMED);
        flight_open = true;                               /* LAUNCHED written */
        pad_compact_on_state(LAUNCH, N_LAUNCH); pad_compact_on_state(ASCENT, N_IN_FLIGHT);
        assert(g_pad_compact_runs == 1u);
        erases = 0;
        pad_compact_on_state(STARTUP, N_IDLE);            /* the Startup reset */
        pad_compact_on_state(STARTUP, N_FILL);
        pad_compact_on_state(POSTINIT, N_ARMED);
        assert(g_pad_compact_runs == 1u && erases == 0u);
        return 0;
    }
    if (!strcmp(argv[1], "wrong_thread")) {
        nearly_full(); on_telemetry = 0u;
        pad_compact_on_state(POSTINIT, N_IDLE);
        assert(g_pad_compact_runs == 0u && g_pad_compact_wrong_thread == 1u && erases == 0u);
        return 0;
    }
    if (!strcmp(argv[1], "failure")) {
        nearly_full();
        flash[0] ^= 0x01u;                           /* bank header damaged: CORRUPT */
        pad_compact_on_state(POSTINIT, N_IDLE);
        assert(g_pad_compact_runs == 1u && g_pad_compact_failures == 1u && reports == 1u);
        assert(g_pad_compact_status != LAUNCHCORE_PERSIST_OK && erases == 0u);
        return 0;                                    /* returned: nothing waits on it */
    }
    return 1;
}
'''


def function_body(text, name):
    start = text.index(name)
    start = text.index('{', start)
    depth = 0
    for i in range(start, len(text)):
        depth += text[i] == '{'
        depth -= text[i] == '}'
        if depth == 0:
            return text[start:i + 1]
    raise AssertionError(name)


class PadCompactTests(unittest.TestCase):
    def test_reserve_on_postinit_then_no_erase_in_flight(self):
        lc = configured_dependency_source(ROOT, 'sedslaunchcore', 'SDK_FREE_LAUNCHCORE_SOURCE')
        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory)
            (d / 'persistent_store.h').write_text(STORE_H)
            (d / 'main.c').write_text(MAIN)
            exe = d / 'pad'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-I', str(d), '-I', str(ROOT / 'Core/Inc'), '-I', str(ROOT / 'Bootloader'),
                            '-I', str(lc / 'bootloader/include'),
                            str(ROOT / 'Core/Src/pad_compact.c'), str(d / 'main.c'),
                            str(lc / 'bootloader/src/persist.c'), str(lc / 'bootloader/src/storage.c'),
                            str(lc / 'bootloader/src/crc32.c'), '-o', str(exe)], check=True)
            for case in ('flight', 'reentry', 'scrubs', 'after_launch', 'relaunch', 'cold_boot',
                         'stop_reset_airborne', 'wrong_thread', 'failure'):
                with self.subTest(case=case):
                    subprocess.run([str(exe), case], check=True)

    def test_only_the_telemetry_thread_calls_it(self):
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        loop = function_body(telemetry, 'void telemetry_thread_entry(ULONG _)')
        self.assertIn('pad_compact_on_state((uint8_t)current(), flight_state_cache_value())', loop)
        self.assertIn('tx_thread_identify() == &telemetry_thread',
                      function_body(telemetry, 'bool pad_compact_on_telemetry_thread(void)'))
        for name in ('control_thread.c', 'estimator_thread.c', 'sensor_thread.c', 'kalman.c'):
            source = (ROOT / 'Core/Src' / name).read_text()
            self.assertNotIn('pad_compact', source, name)
            self.assertNotIn('persistent_store_reserve', source, name)
            self.assertNotIn('launchcore_persist_reserve', source, name)

    def test_failure_touches_no_gate(self):
        pad = (ROOT / 'Core/Src/pad_compact.c').read_text()
        store = function_body((ROOT / 'Core/Src/persistent_store.c').read_text(),
                              'launchcore_persist_status_t persistent_store_reserve(')
        for word in ('controls_ready', 'commissioning', 'ownership_faulted', 'result(', 'g_conf', 'Launch', 'Armed'):
            self.assertNotIn(word, re.sub(r'/\*.*?\*/', '', store, flags=re.S), word)
            self.assertNotIn(word, re.sub(r'/\*.*?\*/', '', pad, flags=re.S), word)
        report = function_body((ROOT / 'Core/Src/telemetry.c').read_text(), 'void pad_compact_report_failure(')
        self.assertIn('log_error_asynchronous', report)

    def test_firmware_links_it(self):
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        block = cmake[cmake.index('Core/Src/telemetry.c'):]
        block = block[:block.index(')')]
        self.assertIn('Core/Src/pad_compact.c', block)


if __name__ == '__main__':
    unittest.main()
