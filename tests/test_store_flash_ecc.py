"""A store quadword that fails the flash ECC check does not stop the FC.

A power loss while the H5 programs a 16-byte flash word can leave one whose
ECC no longer matches. Reading it sets FLASH_ECCDETR.ECCD and raises NMI; an
erased word with one programmed bit reads as erased with FLASH_ECCCORR.ECCC
set, but cannot be programmed. Before this was handled the NMI handler
blinked forever, and before the watchdog runs nothing ends that: the FC was
dead after an interrupted write.

This compiles the production Bootloader/storage_internal_flash.c (application
build), the production NMI_Handler from Core/Src/stm32h5xx_it.c and the
production persistent_store.c boot over the real LaunchCore journal, on a model
of the H5 flash: ECC flags that record a new error only while clear, a read
buffer of one quadword, an NMI taken at once, at the next barrier, a few
register reads later or never, and interrupts that set ECCC when they run.
The real flash and NMI timing still need the bench check in docs/watchdog.md.
"""
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from native_sdk import configured_dependency_source
from test_controller_station_authority import function
from test_store_power_loss import BANK, store_image

ROOT = Path(__file__).resolve().parents[1]
DOUBLE, CORRECTED = 1, 2

HAL = r'''
#pragma once
#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define HAL_OK 0
#define HAL_ERROR 1
#define FLASH_BASE 0x08000000u
#define FLASH_BANK_SIZE 0x00040000u
#define FLASH_SECTOR_SIZE 0x00002000u
#define FLASH_BANK_1 1u
#define FLASH_BANK_2 2u
#define FLASH_TYPEERASE_SECTORS 1u
#define FLASH_TYPEPROGRAM_QUADWORD 2u
#define FLASH_ECCR_ADDR_ECC 0xFFFFUL
#define FLASH_ECCR_OBK_ECC (1UL << 20)
#define FLASH_ECCR_DATA_ECC (1UL << 21)
#define FLASH_ECCR_BK_ECC (1UL << 22)
#define FLASH_ECCR_SYSF_ECC (1UL << 23)
#define FLASH_ECCR_OTP_ECC (1UL << 24)
#define FLASH_ECCR_ECCIE (1UL << 25)
#define FLASH_ECCR_ECCC (1UL << 30)
#define FLASH_ECCR_ECCD (1UL << 31)
typedef struct { uint32_t TypeErase, Banks, Sector, NbSectors; } FLASH_EraseInitTypeDef;
typedef struct { uint32_t SR; } IWDG_TypeDef;
extern IWDG_TypeDef model_iwdg;
#define IWDG (&model_iwdg)
#define IWDG_SR_ONF (1UL << 8)
int HAL_ICACHE_IsEnabled(void); int HAL_ICACHE_Disable(void); int HAL_ICACHE_Enable(void);
int HAL_FLASH_Unlock(void); int HAL_FLASH_Lock(void);
int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *error);
int model_program(uint32_t a, const uint32_t words[4]);
uint32_t model_load32(uint32_t a);
void model_copy(void *out, uint32_t a, uint32_t n);
int model_cmp(uint32_t a, const void *data, uint32_t n);
uint32_t model_read_ECCDETR(void); uint32_t model_read_ECCCORR(void);
void model_write_ECCDETR(uint32_t v); void model_write_ECCCORR(uint32_t v);
uint32_t __get_PRIMASK(void); void __disable_irq(void); void __set_PRIMASK(uint32_t m);
void __DSB(void);
#define __ISB() ((void)0)
#define __NOP() ((void)0)
'''

MODEL = r'''
#include "stm32h5xx_hal.h"
#include <stdio.h>
#include <stdlib.h>
#define STORE_BASE 0x0807C000u
#define STORE_SIZE 0x4000u
static struct { uint32_t corr, detr; } regs;
uint8_t model_cells[STORE_SIZE], model_kind[STORE_SIZE / 16u];
int model_nmi_mode; /* 0 at the load, 1 at the next barrier or load, 2 three register reads or loads later, 3 never,
                      4 seventy accesses later (after the reader stopped waiting, before its next store read) */
int model_foreign;  /* 1: a system-flash read fails (ECCD) during a store read; 2: a code word is corrected (ECCC);
                       3: the flash reports store double errors at an address in another format */
IWDG_TypeDef model_iwdg;
unsigned model_nmis, model_irq_runs;
jmp_buf model_end; /* longjmp value 3: blinks forever, 4: NVIC_SystemReset */
static uint32_t buffered = UINT32_MAX, irq_off; static int pending, delay;
void NMI_Handler(void);
static void take_nmi(void) { pending = 0; ++model_nmis; NMI_Handler(); }
static void raise_nmi(void) { if (model_nmi_mode == 0) take_nmi(); else if (model_nmi_mode != 3) { pending = 1; delay = model_nmi_mode == 4 ? 70 : 3; } }
/* RM0481 / HAL_FLASHEx_GetEccInfo: area bits plus the 128-bit word index in its bank. */
static uint32_t ecc_where(uint32_t a)
{
    return a >= FLASH_BASE + FLASH_BANK_SIZE ? FLASH_ECCR_BK_ECC | ((a - FLASH_BASE - FLASH_BANK_SIZE) >> 4) : (a - FLASH_BASE) >> 4;
}
#define CODE_WORD 0x08010000u /* a program word in bank 1 */
static unsigned loads;
void model_reset(int mode) { regs.corr = regs.detr = 0; buffered = UINT32_MAX; pending = 0; model_nmi_mode = mode; model_nmis = 0; loads = 0; }
void __DSB(void) { if (pending && model_nmi_mode == 1) take_nmi(); }
static void tick(void) { if (pending && (model_nmi_mode == 2 || model_nmi_mode == 4) && --delay == 0) take_nmi(); }
uint32_t model_read_ECCDETR(void) { tick(); return regs.detr; }
uint32_t model_read_ECCCORR(void) { tick(); return regs.corr; }
void model_write_ECCDETR(uint32_t v) { tick(); regs.detr &= ~(v & FLASH_ECCR_ECCD); if (!(regs.detr & FLASH_ECCR_ECCD)) regs.detr = 0; }
void model_write_ECCCORR(uint32_t v)
{
    tick(); regs.corr = (regs.corr & ~(v & FLASH_ECCR_ECCC) & ~FLASH_ECCR_ECCIE) | (v & FLASH_ECCR_ECCIE);
    if (!(regs.corr & FLASH_ECCR_ECCC)) regs.corr &= FLASH_ECCR_ECCIE; /* address kept only with the flag */
}
/* RM0481 flash word: ECC checked per 16-byte word when it enters the read
 * buffer; a new error is recorded (and NMI raised) only while both flags are clear. */
uint32_t model_load32(uint32_t a)
{
    assert(a >= STORE_BASE && a - STORE_BASE <= STORE_SIZE - 4u);
    if (pending) { if (model_nmi_mode == 1) take_nmi(); else tick(); } /* later instructions */
    const uint32_t q = (a - STORE_BASE) / 16u;
    ++loads;
    if (model_foreign == 1 && loads == 10 && !(regs.corr & FLASH_ECCR_ECCC) && !(regs.detr & FLASH_ECCR_ECCD)) {
        regs.detr |= FLASH_ECCR_ECCD | FLASH_ECCR_SYSF_ECC | 0x10u; raise_nmi();
    }
    if (model_foreign == 2 && !(regs.corr & FLASH_ECCR_ECCC) && !(regs.detr & FLASH_ECCR_ECCD))
        regs.corr |= FLASH_ECCR_ECCC | ecc_where(CODE_WORD);
    if (q != buffered) {
        buffered = q;
        const uint8_t k = model_kind[q];
        if (k && !(regs.corr & FLASH_ECCR_ECCC) && !(regs.detr & FLASH_ECCR_ECCD)) {
            if (k == 1) {
                const uint32_t at = STORE_BASE + q * 16u; /* format 3: byte offset in the bank, not word index */
                regs.detr |= FLASH_ECCR_ECCD | (model_foreign == 3 ? FLASH_ECCR_BK_ECC | ((at - FLASH_BASE - FLASH_BANK_SIZE) & 0xFFFFu) : ecc_where(at));
                raise_nmi();
            }
            else regs.corr |= FLASH_ECCR_ECCC | ecc_where(STORE_BASE + q * 16u);
        }
    }
    uint32_t v; memcpy(&v, model_cells + (a - STORE_BASE), 4); return v;
}
void model_copy(void *out, uint32_t a, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) { const uint32_t w = model_load32((a + i) & ~3u); ((uint8_t *)out)[i] = (uint8_t)(w >> (8u * ((a + i) & 3u))); }
}
int model_cmp(uint32_t a, const void *data, uint32_t n)
{
    for (uint32_t done = 0; done < n; done += 16) { uint8_t got[16]; const uint32_t take = n - done < 16 ? n - done : 16;
        model_copy(got, a + done, take); if (memcmp(got, (const uint8_t *)data + done, take)) return 1; }
    return 0;
}
uint32_t __get_PRIMASK(void) { return irq_off; }
void __disable_irq(void) { irq_off = 1; }
/* Any interrupt may fetch a program word the ECC corrects. */
void __set_PRIMASK(uint32_t m)
{
    if (pending) take_nmi(); /* an NMI of the read is taken before the reader goes on */
    irq_off = m;
    if (!m) { if (!(regs.corr & FLASH_ECCR_ECCC)) regs.corr |= FLASH_ECCR_ECCC | ecc_where(CODE_WORD); ++model_irq_runs; }
}
int HAL_ICACHE_IsEnabled(void) { return 1; }
int HAL_ICACHE_Disable(void) { return HAL_OK; }
int HAL_ICACHE_Enable(void) { return HAL_OK; }
int HAL_FLASH_Unlock(void) { return HAL_OK; }
int HAL_FLASH_Lock(void) { return HAL_OK; }
int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *e, uint32_t *error)
{
    const uint32_t a = FLASH_BASE + (e->Banks == FLASH_BANK_2 ? FLASH_BANK_SIZE : 0u) + e->Sector * FLASH_SECTOR_SIZE;
    *error = 0; assert(e->NbSectors == 1 && a >= STORE_BASE && a - STORE_BASE < STORE_SIZE);
    memset(model_cells + (a - STORE_BASE), 0xFF, FLASH_SECTOR_SIZE);
    memset(model_kind + (a - STORE_BASE) / 16u, 0, FLASH_SECTOR_SIZE / 16u);
    buffered = UINT32_MAX; return HAL_OK;
}
/* A word that is not erased (also one that only reads erased) cannot be programmed. */
int model_program(uint32_t a, const uint32_t words[4])
{
    assert(a % 16u == 0 && a >= STORE_BASE && a - STORE_BASE < STORE_SIZE);
    const uint32_t q = (a - STORE_BASE) / 16u;
    for (unsigned i = 0; i < 16; ++i) if (model_cells[q * 16u + i] != 0xFF) return HAL_ERROR;
    if (model_kind[q]) return HAL_ERROR;
    memcpy(model_cells + q * 16u, words, 16); if (buffered == q) buffered = UINT32_MAX; return HAL_OK;
}
volatile uint32_t g_watchdog_started;
typedef enum { Green, Blue } led;
static void blink(led kind, bool slow, int count) { (void)kind; (void)slow; (void)count; longjmp(model_end, 3); }
static void NVIC_SystemReset(void) { longjmp(model_end, 4); }
'''

STORE = r'''
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "persistent_store.c"
extern uint8_t model_cells[0x4000], model_kind[0x400];
extern jmp_buf model_end; extern unsigned model_nmis, model_irq_runs; extern int model_foreign;
/* Weak stand-ins so the same harness also links against a driver without ECC reads. */
__attribute__((weak)) volatile uint32_t g_store_ecc_faults;
__attribute__((weak)) volatile uint32_t g_store_ecc_addr_mismatch;
void model_reset(int mode); void NMI_Handler(void);
struct RccFake test_rcc; struct PwrFake test_pwr; struct TampFake test_tamp;
void test_dsb(void) {}
uint32_t HAL_GetTick(void) { return 0; }
void *tx_thread_identify(void) { return TX_NULL; }
UINT tx_mutex_create(TX_MUTEX *m, const char *n, UINT i) { (void)m; (void)n; (void)i; return TX_SUCCESS; }
UINT tx_mutex_get(TX_MUTEX *m, ULONG w) { (void)m; (void)w; return TX_SUCCESS; }
UINT tx_mutex_put(TX_MUTEX *m) { (void)m; return TX_SUCCESS; }
static launchcore_persist_status_t boot(void)
{
    phase = 0; controls_ready = false; commissioning_hold = false; ownership_faulted = false;
    commissioning_complete = 0; g_persistent_store_errors = 0; g_persistent_store_boot_health = 0; g_persistent_store_repairs = 0;
    return persistent_store_boot_begin();
}
static uint64_t get64(uint32_t key) { uint8_t v[8]; size_t n = 8; return persistent_store_get(key, v, &n) == LAUNCHCORE_PERSIST_OK && n == 8 ? decode(v) : 0; }
static int get8(uint32_t key) { uint8_t v[1]; size_t n = 1; return persistent_store_get(key, v, &n) == LAUNCHCORE_PERSIST_OK && n == 1 ? v[0] : -1; }
static void load(const char *image, const char *kinds)
{
    FILE *f = fopen(image, "rb"); assert(f && fread(model_cells, 1, sizeof model_cells, f) == sizeof model_cells); fclose(f);
    f = fopen(kinds, "rb"); assert(f && fread(model_kind, 1, sizeof model_kind, f) == sizeof model_kind); fclose(f);
}
int main(int argc, char **argv)
{
    assert(argc == 5 || argc == 6);
    const char *expect = argv[1]; const int mode = atoi(argv[4]);
    load(argv[2], argv[3]); model_reset(mode); model_foreign = argc == 6 ? atoi(argv[5]) : 0;
    static uint8_t before[0x4000]; memcpy(before, model_cells, sizeof before);
    switch (setjmp(model_end)) {
    case 0: break;
    case 3: printf("NMI handler blinks forever (FC dead before the watchdog), %u NMIs\n", model_nmis); return 3;
    default: printf("NMI handler reset the board, %u NMIs\n", model_nmis); return 4;
    }
    const launchcore_persist_status_t status = boot();
    const int ready = persistent_store_controls_ready();
    printf("boot %d ready %d health %u repairs %u ecc_faults %u addr_mismatch %u nmis %u irq runs %u: ", (int)status, ready,
        (unsigned)g_persistent_store_boot_health, (unsigned)g_persistent_store_repairs, (unsigned)g_store_ecc_faults,
        (unsigned)g_store_ecc_addr_mismatch, model_nmis, model_irq_runs);
    if (!strcmp(expect, "refuse")) {
        assert(status == LAUNCHCORE_PERSIST_CORRUPT && !ready && g_persistent_store_boot_health == LAUNCHCORE_PERSIST_HEALTH_CORRUPT);
        assert(!memcmp(before, model_cells, sizeof before)); /* never changed */
        puts("refused, unchanged, no hang PASS"); return 0;
    }
    if (status != LAUNCHCORE_PERSIST_OK || !ready) { puts("store refused"); return 1; }
    const uint64_t identity = get64(UINT32_C(0x42524745));
    if (!strcmp(expect, "virgin")) assert(identity == 1);
    else { assert(identity == 5); assert(get8(UINT32_C(0x55474C57)) == 1); }
    assert(get8(UINT32_C(0x42555A5A)) == -1);
    const uint8_t on = 1;
    if (persistent_store_set(UINT32_C(0x42555A5A), &on, 1) != LAUNCHCORE_PERSIST_OK) { puts("next write failed"); return 1; }
    assert(get8(UINT32_C(0x42555A5A)) == 1 && persistent_store_controls_ready());
    puts("boot continued, committed values kept, writable PASS");
    return 0;
}
'''

# NMI handler on its own: store faults are taken only inside a store read.
HANDLER = r'''
#include <stdio.h>
int handler_main(void);
int handler_main(void)
{
    int r;
    model_reset(0);
    /* Not a store ECC fault, IWDG not running (cold start, before board_watchdog_start): reset. */
    model_iwdg.SR = 0U; g_watchdog_started = 0U;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 10; }
    if (r != 4) return 11;
    /* IWDG running but its setup timed out (g_watchdog_started stays 0, RSR already read and
     * cleared): blink until the IWDG resets, so the resume sees an IWDG reset. */
    model_iwdg.SR = IWDG_SR_ONF; g_watchdog_started = 0U;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 12; }
    if (r != 3) { printf("watchdog setup timed out: an unrelated NMI reset the board (resume lost)\n"); return 13; }
    model_iwdg.SR = IWDG_SR_ONF; g_watchdog_started = 1U;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 14; }
    if (r != 3) return 15;
    puts("NMI that is not a store ECC fault: reset while the IWDG is off, IWDG reset while it runs PASS");
#ifdef HANDLER_ADDR
    /* During a store read, a double error outside user flash (system flash) is foreign. */
    model_iwdg.SR = 0U;
    store_read = 1U; store_addr = 0x0807C100u;
    regs.detr = FLASH_ECCR_ECCD | FLASH_ECCR_SYSF_ECC | 0x10u;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 16; }
    if (r != 4) { printf("system-flash double error taken as store damage\n"); return 17; }
    regs.detr = FLASH_ECCR_ECCD | ecc_where(0x0807C100u);
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); if (regs.detr & FLASH_ECCR_ECCD) return 20; } else return 21;
#ifdef HANDLER_MISMATCH
    /* A user-flash double error at another address: still store damage (the address
     * format may differ on silicon), counted as a mismatch and recorded. */
    const uint32_t before = g_store_ecc_addr_mismatch;
    regs.detr = FLASH_ECCR_ECCD | ecc_where(CODE_WORD);
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); if (regs.detr & FLASH_ECCR_ECCD) return 18; } else return 19;
    if (g_store_ecc_addr_mismatch != before + 1U || g_store_ecc_detection != (FLASH_ECCR_ECCD | ecc_where(CODE_WORD))) return 26;
#endif
    store_read = 0U;
    puts("store read: user-flash double errors are store damage, others foreign PASS");
#endif
#ifdef HANDLER_LATE
    /* The NMI of a store double error the reader already counted (bounded wait ran out). */
    store_read = 0U; store_late = 1U; regs.detr = 0U;
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); if (store_late) return 22; } else { printf("late NMI of a counted store error reset the board\n"); return 23; }
    if ((r = setjmp(model_end)) == 0) { NMI_Handler(); return 24; }
    if (r != 4) return 25;
    puts("late NMI of a counted store error recognised once PASS");
    /* store_late expires: a late NMI that never came does not swallow a foreign NMI after the next store read. */
    {
        uint32_t w[4];
        store_late = 1U; regs.detr = 0U; regs.corr = 0U;
        store_quad(0x0807C000u, w);
        if ((r = setjmp(model_end)) == 0) { NMI_Handler(); printf("foreign NMI swallowed by a stale late flag\n"); return 27; }
        if (r != 4) return 28;
    }
    puts("a stale late flag expires at the next store read PASS");
    /* The last store read before flight: its double error is counted, its NMI never comes.
     * A later foreign NMI with ECCD clear must not be swallowed. */
    {
        uint32_t w[4];
        model_reset(3); regs.detr = 0U; regs.corr = 0U;
        model_kind[0x40u] = 1u;
        store_quad(0x0807C400u, w);
        model_kind[0x40u] = 0u;
        if (w[0] | w[1] | w[2] | w[3]) return 29;
        if ((r = setjmp(model_end)) == 0) { NMI_Handler(); printf("foreign NMI after the last store read swallowed\n"); return 30; }
        if (r != 4) return 31;
    }
    puts("no late flag survives a store read PASS");
#endif
    return 0;
}
int main(void) { return handler_main(); }
'''


def driver_source():
    text = (ROOT / 'Bootloader/storage_internal_flash.c').read_text()
    text = text.replace('return *(const volatile uint32_t *)(uintptr_t)a;', 'return model_load32(a);')
    text = text.replace('memcpy(data,(const void *)(uintptr_t)a,n)', 'model_copy(data,a,n)')
    text = text.replace('memcmp((const void *)(uintptr_t)a, data, n)', 'model_cmp(a, data, n)')
    text = re.sub(r'HAL_FLASH_Program\(FLASH_TYPEPROGRAM_QUADWORD,\s*a \+ o,\s*\(uint32_t\)\(uintptr_t\)words\)',
                  'model_program(a + o, words)', text)
    text = re.sub(r'FLASH->(ECCDETR|ECCCORR) = ([^;]*);', r'model_write_\1(\2);', text)
    text = re.sub(r'FLASH->(ECCDETR|ECCCORR)', r'model_read_\1()', text)
    if 'store_late' in text:
        text = '#define HANDLER_LATE 1\n' + text
    if 'g_store_ecc_addr_mismatch' in text:
        text = '#define HANDLER_MISMATCH 1\n' + text
    if 'store_addr' in text:
        text = '#define HANDLER_ADDR 1\n' + text
    handler = (ROOT / 'Core/Src/stm32h5xx_it.c').read_text()
    nmi = function(handler, 'void NMI_Handler')
    if 'storage_ecc_fault' in nmi and 'bool storage_ecc_fault(void)' not in text:
        raise AssertionError('NMI handler calls storage_ecc_fault but the driver has none')
    return text, nmi


class StoreFlashEccTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        lc = configured_dependency_source(ROOT, 'sedslaunchcore', 'SDK_FREE_LAUNCHCORE_SOURCE')
        cls.tmp = tempfile.TemporaryDirectory()
        d = Path(cls.tmp.name)
        (d / 'hal').mkdir()
        (d / 'hal/stm32h5xx_hal.h').write_text(HAL)
        driver, nmi = driver_source()
        (d / 'driver.c').write_text(MODEL + driver + '\n' + nmi + '\n')
        (d / 'store.c').write_text(STORE)
        (d / 'handler.c').write_text(MODEL + driver + '\n' + nmi + '\n' + HANDLER)
        flags = ['cc', '-std=c17', '-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function',
                 '-Wno-unused-variable', '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                 '-DBOARD_STORE_ECC_READS=1', '-I' + str(lc / 'bootloader/include')]
        cls.exe = d / 'store'
        subprocess.run(flags + ['-I' + str(d / 'hal'), '-I' + str(ROOT / 'Bootloader'), '-c', str(d / 'driver.c'),
                                '-o', str(d / 'driver.o')], check=True)
        subprocess.run(flags + ['-I' + str(ROOT / 'tests/fixtures/recovery_wire'), '-I' + str(ROOT / 'Core/Inc'),
                                '-I' + str(ROOT / 'Core/Src'), str(d / 'store.c'), str(d / 'driver.o'),
                                str(lc / 'bootloader/src/storage.c'), str(lc / 'bootloader/src/persist.c'),
                                str(lc / 'bootloader/src/crc32.c'), '-o', str(cls.exe)], check=True)
        cls.handler = d / 'handler'
        subprocess.run(flags + ['-I' + str(d / 'hal'), '-I' + str(ROOT / 'Bootloader'), str(d / 'handler.c'),
                                '-o', str(cls.handler)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, name, mode, damage, expect, foreign=0):
        if mode == 'healthy':  # bank 0 with BRGE=5 and UGLW=1, nothing torn
            image = bytearray(store_image('torn_append'))
            image[96:112] = b'\xff' * 16
        else:
            image = bytearray(store_image(mode))
        kinds = bytearray(len(image) // 16)
        for offset, kind in damage:
            kinds[offset // 16] = kind
            if kind == CORRECTED:
                image[offset:offset + 16] = b'\xff' * 16
            elif image[offset:offset + 16] == b'\xff' * 16:
                image[offset:offset + 16] = bytes(range(16))  # half-programmed junk
        d = Path(self.tmp.name)
        (d / 'image.bin').write_bytes(image)
        (d / 'kinds.bin').write_bytes(kinds)
        out = {}
        for nmi in (0, 1, 2, 3, 4):
            with self.subTest(case=name, nmi_timing=nmi):
                result = subprocess.run([str(self.exe), expect, str(d / 'image.bin'), str(d / 'kinds.bin'), str(nmi),
                                         str(foreign)], capture_output=True, text=True, timeout=120)
                print(f'{name} (NMI timing {nmi}): {result.stdout.strip()}')
                out[nmi] = result.stdout
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return out

    def test_torn_record_with_ecc_double_error(self):
        # The quadword of the next record that the power loss cut off fails the ECC check.
        self.run_case('torn append, ECC double error', 'torn_append', [(96, DOUBLE)], 'keep')

    def test_interrupted_provisioning_header_ecc_double_error(self):
        self.run_case('interrupted provisioning, ECC double error', 'interrupted_provisioning', [(0, DOUBLE)], 'virgin')

    def test_interrupted_compaction_header_ecc_double_error(self):
        self.run_case('interrupted compaction, ECC double error', 'interrupted_compaction', [(BANK, DOUBLE)], 'keep')

    def test_corrected_erased_word_is_damage(self):
        # One programmed bit after the last record: reads erased, cannot be programmed.
        self.run_case('ECC-corrected erased word after the last record', 'healthy', [(96, CORRECTED)], 'keep')

    def test_committed_record_ecc_double_error_is_refused_without_hang(self):
        # Damage inside committed data with records after it is not an interrupted write.
        self.run_case('ECC double error in committed data', 'healthy', [(32, DOUBLE)], 'refuse')

    def test_foreign_ecc_during_a_store_read(self):
        image = bytearray(store_image('torn_append'))
        image[96:112] = b'\xff' * 16
        d = Path(self.tmp.name)
        (d / 'healthy.bin').write_bytes(image)
        (d / 'clean.bin').write_bytes(bytes(len(image) // 16))
        # System flash fails during a store read: the foreign NMI path (reset, IWDG off), never store damage.
        result = subprocess.run([str(self.exe), 'keep', str(d / 'healthy.bin'), str(d / 'clean.bin'), '0', '1'],
                                capture_output=True, text=True, timeout=120)
        print('foreign double error during a store read:', result.stdout.strip())
        self.assertEqual(result.returncode, 4, result.stdout + result.stderr)
        # Corrections of code words during store reads: erased store words stay erased.
        result = subprocess.run([str(self.exe), 'keep', str(d / 'healthy.bin'), str(d / 'clean.bin'), '0', '2'],
                                capture_output=True, text=True, timeout=120)
        print('foreign corrections during store reads:', result.stdout.strip())
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('ecc_faults 0 ', result.stdout)

    def test_store_double_error_reported_at_another_address(self):
        # If the silicon reports ADDR_ECC in another format, a store double error still
        # reads as damage (no reset loop), and the mismatch is counted.
        for name, mode, damage, expect in (('torn append', 'torn_append', [(96, DOUBLE)], 'keep'),
                                           ('interrupted provisioning', 'interrupted_provisioning', [(0, DOUBLE)], 'virgin'),
                                           ('interrupted compaction', 'interrupted_compaction', [(BANK, DOUBLE)], 'keep'),
                                           ('committed data', 'healthy', [(32, DOUBLE)], 'refuse')):
            out = self.run_case(f'{name}, ECC double error at an unexpected ADDR_ECC', mode, damage, expect, foreign=3)
            for timing, text in out.items():
                self.assertNotIn('addr_mismatch 0 ', text, (name, timing))

    def test_other_nmi_resets_before_the_watchdog(self):
        result = subprocess.run([str(self.handler)], capture_output=True, text=True, timeout=60)
        print(result.stdout.strip())
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_store_is_non_cacheable_and_ecc_reads_are_application_only(self):
        main = (ROOT / 'Core/Src/main.c').read_text()
        mpu = main[main.index('void MPU_Config(void)'):]
        self.assertIn('MPU_InitStruct.BaseAddress = BOARD_PERSIST_BASE;', mpu[:mpu.index('HAL_MPU_Enable')])
        cmake = (ROOT / 'cmake/launchcore_stm32.cmake').read_text()
        app = cmake[cmake.index('target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE'):]
        self.assertIn('BOARD_STORE_ECC_READS=1', app[:app.index('\n)')])
        boot = cmake[cmake.index('target_compile_definitions(${LAUNCHCORE_BOOTLOADER_TARGET} PRIVATE'):]
        self.assertNotIn('BOARD_STORE_ECC_READS', boot[:boot.index('\n)')])


if __name__ == '__main__':
    unittest.main()
