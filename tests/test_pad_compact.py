"""Persistent-store compaction on the pad (Core/Src/pad_compact.c).

A store write that finds its bank full compacts first, and that erase stalls
code fetches. On entering Postinit the telemetry thread reserves room for every
store write the flight can make. Checked here with the real pad_compact.c and
the pinned LaunchCore persistent store on the FC's store geometry (16 KiB, two
8 KiB banks, 16-byte writes):
- on a nearly full store, the flight's writes from Armed to Recovery erase
  without the reserve (the behaviour before this change) and erase nothing
  after it;
- one reserve per entry into Postinit, never off the telemetry thread; the
  control thread does not call it;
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
static uint8_t image[STORE_SIZE];

/* A commissioned store, then flight-state and underglow writes until less
 * than half the budget is free: the next flight would compact. */
static void nearly_full(void) {
    memset(flash, 0xFF, sizeof flash); erases = 0;
    launchcore_persist_strict_info_t info; uint8_t id[8] = {1}, floor[16] = {2}, marker[40] = {3}, buzz[9] = {1};
    assert(launchcore_persist_provision_virgin_strict(BOOT, id, sizeof id, &info) == LAUNCHCORE_PERSIST_OK);
    set(FLOOR, floor, sizeof floor); set(0x434D4D53u, marker, sizeof marker); set(BUZZER, buzz, sizeof buzz);
    launchcore_persist_space_t space; uint8_t v = 0;
    for (;;) {
        assert(launchcore_persist_space_strict(&space, &info) == LAUNCHCORE_PERSIST_OK);
        if (space.free < PAD_COMPACT_BUDGET_BYTES / 2u) break;
        v = (uint8_t)((v + 1u) % 3u); set(v == 2u ? UNDERGLOW : FLIGHT_STATE, &v, 1);
    }
    erases = 0;
}
/* Every store write from Postinit on: flight states Armed..Recovery, buzzer,
 * underglow twice, recovery floor and boot generation. Returns the erases. */
static unsigned flight(void) {
    const unsigned before = erases; uint8_t buzz[9] = {0}, floor[16] = {9}, id[8] = {7};
    for (uint8_t state = 2; state <= 10; ++state) set(FLIGHT_STATE, &state, 1);
    set(BUZZER, buzz, sizeof buzz); uint8_t u = 1; set(UNDERGLOW, &u, 1); u = 0; set(UNDERGLOW, &u, 1);
    set(FLOOR, floor, sizeof floor); set(BOOT, id, sizeof id);
    return erases - before;
}
static void check_values(void) {
    launchcore_persist_strict_info_t info; uint8_t v = 0; size_t n = 1;
    assert(launchcore_persist_get_strict(FLIGHT_STATE, &v, &n, &info) == LAUNCHCORE_PERSIST_OK && v == 10);
    uint8_t m[40]; n = sizeof m; assert(launchcore_persist_get_strict(0x434D4D53u, m, &n, &info) == LAUNCHCORE_PERSIST_OK && m[0] == 3);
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
        pad_compact_on_state(false);                 /* Startup */
        assert(g_pad_compact_runs == 0u && erases == 0u);
        pad_compact_on_state(true);                  /* Postinit: one reserve, on the pad */
        assert(g_pad_compact_runs == 1u && g_pad_compact_compactions == 1u && erases == 1u);
        assert(g_pad_compact_failures == 0u && g_pad_compact_free >= PAD_COMPACT_BUDGET_BYTES);
        pad_compact_on_state(true);                  /* still Postinit: not again */
        assert(g_pad_compact_runs == 1u);
        assert(flight() == 0u);                      /* Armed..Recovery: no erase in flight */
        check_values();
        printf("budget %u B: %u erase(s) in flight without the reserve, 0 after it\n",
               (unsigned)PAD_COMPACT_BUDGET_BYTES, without);
        return 0;
    }
    if (!strcmp(argv[1], "reentry")) {
        nearly_full();
        pad_compact_on_state(true); assert(g_pad_compact_runs == 1u && erases == 1u);
        pad_compact_on_state(false); pad_compact_on_state(true); /* Postinit again after a reset to Startup */
        assert(g_pad_compact_runs == 2u && g_pad_compact_compactions == 1u && erases == 1u); /* room left: no write */
        return 0;
    }
    if (!strcmp(argv[1], "wrong_thread")) {
        nearly_full(); on_telemetry = 0u;
        pad_compact_on_state(true);
        assert(g_pad_compact_runs == 0u && g_pad_compact_wrong_thread == 1u && erases == 0u);
        return 0;
    }
    if (!strcmp(argv[1], "failure")) {
        nearly_full();
        flash[0] ^= 0x01u;                           /* bank header damaged: CORRUPT */
        pad_compact_on_state(true);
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
            for case in ('flight', 'reentry', 'wrong_thread', 'failure'):
                with self.subTest(case=case):
                    subprocess.run([str(exe), case], check=True)

    def test_only_the_telemetry_thread_calls_it(self):
        telemetry = (ROOT / 'Core/Src/telemetry.c').read_text()
        loop = function_body(telemetry, 'void telemetry_thread_entry(ULONG _)')
        self.assertIn('pad_compact_on_state(current() == Postinit)', loop)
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
