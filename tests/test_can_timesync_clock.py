"""The network clock behind the Launch and Deploy stamp checks, with the CAN
time-sync transmit-stamp watch in the loop.

Two real SEDSnet routers: a station time source and this board, a consumer.
The board's frames go through the production Core/Src/can_tx_queue.c into a
modelled FDCAN with three TX buffers and a serial bus; the TX-complete
interrupt stamps the watched frame and the telemetry poll passes it to
seds_router_note_frame_sent, as telemetry.c does. Station frames arrive with
receive stamps. Data bursts load the bus so a time sync frame can wait in the
queue.

The board's network time (seds_router_get_network_time_ms, the observed UTC
behind the Launch deadline) and the age of a station stamp taken at the same
instant (seds_router_network_stamp_age_ms, the Launch and Deploy age checks)
are sampled every 100 ms. Both must stay within 1 ms of the station before and
after a bus-off reset of a queued watched frame, a bus-off reset of a watched
frame in a hardware buffer, and the expiry of a watched frame; transmit stamps
must resume after each. The decision functions themselves are not linked;
they read these two router calls."""
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

from native_sdk import prepare_native_sdk

ROOT = Path(__file__).resolve().parents[1]

HEADERS = {
    'can_bus.h': '''#pragma once
#include <stdint.h>
#include <stddef.h>
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
HAL_StatusTypeDef can_bus_send_bytes(const uint8_t*,size_t,uint32_t);
''',
    'board_clock_us.h': '''#pragma once
#include <stdint.h>
extern uint64_t now_us;
static inline uint64_t board_now_us(void){return now_us;}
''',
    'main.h': '''#pragma once
#include <stdint.h>
extern uint32_t irq;
static inline uint32_t __get_PRIMASK(void){return irq;}
static inline void __disable_irq(void){irq=1;}
static inline void __set_PRIMASK(uint32_t n){irq=n;}
uint32_t HAL_GetTick(void);
''',
}

HARNESS = r'''
#include "sedsnet.h"
#include "sedsnet_config.h"
#include "can_tx_queue.h"
#include "can_link.h"
#include "board_can_priority.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FRAME_US 250U            /* one CAN FD frame on the bus */
#define STATION_DELAY_US 300U    /* station -> board, stamped on receipt */
#define BURST 24U                /* data packets every 50 ms */
#ifndef CONTROL_ID
#error CONTROL_ID
#endif

uint32_t irq;
uint64_t now_us;
uint32_t HAL_GetTick(void) { return (uint32_t)(now_us / 1000U); }
void *telemetry_can_tx_allocate_priority(size_t n, uint8_t protected_control) {
  (void)protected_control; assert(!irq); return malloc(n);
}
void telemetryFree(void *p) { assert(!irq); free(p); }

typedef struct { int busy; uint64_t done; uint32_t id; uint8_t data[64]; size_t n; } Buffer;
static Buffer hw[3];
static uint64_t bus_free_at;
static uint32_t latest = 1U;
static int bus_blocked;
uint32_t can_bus_latest_tx_buffer(void) { assert(irq); return latest; }
HAL_StatusTypeDef can_bus_send_bytes(const uint8_t *p, size_t n, uint32_t id) {
  assert(irq && n <= 64);
  if (bus_blocked) return HAL_BUSY;
  for (unsigned i = 0; i < 3; i++) if (!hw[i].busy) {
    const uint64_t start = bus_free_at > now_us ? bus_free_at : now_us;
    hw[i] = (Buffer){1, start + FRAME_US, id, {0}, n};
    memcpy(hw[i].data, p, n);
    bus_free_at = start + FRAME_US;
    latest = 1U << i;
    return HAL_OK;
  }
  return HAL_BUSY;
}

static SedsRouter *gs, *board;
static int32_t gs_side, board_side;
static uint64_t clock_ms(void *user) { (void)user; return now_us / 1000U; }
static can_link_slot_t rx_slots[4];

typedef struct Frame { struct Frame *next; uint64_t at; size_t len; uint8_t bytes[]; } Frame;
static Frame *to_board;
static SedsResult station_tx(const uint8_t *bytes, size_t len, void *user) {
  (void)user;
  Frame *f = malloc(sizeof *f + len), **p = &to_board;
  assert(f);
  f->at = now_us + STATION_DELAY_US; f->len = len; memcpy(f->bytes, bytes, len);
  while (*p) p = &(*p)->next;
  f->next = NULL; *p = f;
  return SEDS_OK;
}

static unsigned watched_sends, stamps;
/* tx_send_with_priority's queue path in telemetry.c. */
static SedsResult board_tx(const uint8_t *bytes, size_t len, uint8_t priority, void *user) {
  (void)user;
  const uint32_t id = board_can_arbitration_id(bytes, len, priority, 0U, 0xFFFFU, CONTROL_ID);
  if (priority == 254U) { can_tx_queue_watch_next(); watched_sends++; }
  const HAL_StatusTypeDef status = can_tx_queue_submit(bytes, len, id);
  if (priority == 254U) can_tx_queue_watch_disarm();
  return status == HAL_OK ? SEDS_OK : SEDS_IO;
}
static SedsResult ignore(const SedsPacketView *p, void *user) { (void)p; (void)user; return SEDS_OK; }

static void bus_off(void) {
  for (unsigned i = 0; i < 3; i++) hw[i].busy = 0;   /* HAL_FDCAN_AbortTxRequest */
  bus_free_at = now_us;
  irq = 0; can_tx_queue_reset();
  memset(rx_slots, 0, sizeof rx_slots);
}

static void complete_until(uint64_t t) {
  for (;;) {
    int next = -1;
    for (int i = 0; i < 3; i++) if (hw[i].busy && hw[i].done <= t && (next < 0 || hw[i].done < hw[next].done)) next = i;
    if (next < 0 || bus_blocked) break;
    now_us = hw[next].done;
    Buffer b = hw[next]; hw[next].busy = 0;
    irq = 1; can_tx_queue_note_complete(1U << next); can_tx_queue_pump(); irq = 0;
    const uint8_t *pkt = NULL; size_t n = 0;
    if (can_link_rx(rx_slots, 4, b.id, b.data, b.n, 0, &pkt, &n) == CAN_LINK_RX_COMPLETE)
      (void)seds_router_receive_packed_from_side_at(gs, (uint32_t)gs_side, pkt, n, now_us);
  }
  now_us = t;
}

static void step(uint64_t t) {
  complete_until(t);
  while (to_board && to_board->at <= t) {
    Frame *f = to_board; to_board = f->next;
    (void)seds_router_receive_packed_from_side_at(board, (uint32_t)board_side, f->bytes, f->len, f->at);
    free(f);
  }
  const uint8_t *sent; size_t sent_len; uint64_t sent_us;
  if (can_tx_queue_take_watched_sent(&sent, &sent_len, &sent_us)) {
    (void)seds_router_note_frame_sent(board, (uint32_t)board_side, sent, sent_len, sent_us);
    stamps++;
  }
  (void)seds_router_poll_timesync(board, NULL);
  (void)seds_router_periodic(board, 0); (void)seds_router_process_all_queues(board);
  (void)seds_router_periodic(gs, 0); (void)seds_router_process_all_queues(gs);
  can_tx_queue_service();
  irq = 1; can_tx_queue_pump(); irq = 0;
}

static uint8_t load[60];
static long worst_err, worst_age;
static void sample(const char *phase, int check) {
  uint64_t g, b; uint16_t ge;
  if (seds_router_get_network_time_ms_with_epoch(gs, &g, &ge) != SEDS_OK) return;
  if (seds_router_get_network_time_ms(board, &b) != SEDS_OK) { assert(!check); return; }
  uint8_t kind = 9; int64_t age = 0;
  const SedsResult r = seds_router_network_stamp_age_ms(board, ge, g, &kind, &age);
  const long err = (long)((int64_t)b - (int64_t)g);
  printf("%s t=%llu err=%ld age=%lld kind=%u stamps=%u\n", phase, (unsigned long long)now_us / 1000U, err,
         (long long)age, kind, stamps);
  if (check) {
    assert(r == SEDS_OK && kind == 0U);
    if (labs(err) > worst_err) worst_err = labs(err);
    if (llabs(age) > worst_age) worst_age = (long)llabs(age);
    assert(labs(err) <= 1 && llabs(age) <= 1);
  }
}

/* Run until `end` ms. A burst of data every 50 ms keeps the bus loaded. */
static void run(uint64_t end, const char *phase, int check) {
  while (now_us / 1000U < end) {
    const uint64_t t = now_us + 1000U;
    if ((t / 1000U) % 50U == 0U && !bus_blocked)
      for (unsigned i = 0; i < BURST; i++) (void)can_tx_queue_submit(load, sizeof load, CONTROL_ID | 0x100U);
    step(t);
    if ((now_us / 1000U) % 100U == 0U) sample(phase, check);
  }
}

/* Waits for the next watched send; then applies `event`. */
static void wait_watched(void) {
  const unsigned before = watched_sends;
  while (watched_sends == before) { step(now_us + 1000U); assert(now_us < 400000000ULL); }
}

int main(int argc, char **argv) {
  assert(argc == 3);
  const int stuck_ok = argv[2][0] == '1';   /* 1: only print after the events (old queue) */
  assert(seds_schema_register_json_file(argv[1], strlen(argv[1])) == SEDS_OK);
  static const SedsLocalEndpointDesc station[] = {{.endpoint = SEDS_EP_GROUND_STATION, .packet_handler = ignore}};
  gs = seds_router_new(clock_ms, NULL, station, 1);
  board = seds_router_new(clock_ms, NULL, NULL, 0);
  assert(gs && board && seds_router_set_sender_id(gs, "GS", 2) == SEDS_OK && seds_router_set_sender_id(board, "BD", 2) == SEDS_OK);
  (void)seds_dtype_set_scheduling_class((uint32_t)SEDS_DT_ABORT, -1);
  assert((gs_side = seds_router_add_side_packed(gs, "can", 3, station_tx, NULL, false)) >= 0);
  assert((board_side = seds_router_add_side_packed_profile_with_priority(board, "can", 3, board_tx, NULL, false,
      SEDS_SIDE_TRANSPORT_PROFILE_IPV6_LIKE, CAN_TX_ALIGNED_FRAME_BYTES, 0U, 4U)) >= 0);
  assert(seds_router_configure_timesync(gs, true, 1, 50, 5000, 2000, 2000) == SEDS_OK);
  assert(seds_router_configure_timesync(board, true, 0, 100, 5000, 2000, 2000) == SEDS_OK);
  assert(seds_router_set_local_network_datetime_millis(gs, 2026, 12, 29, 12, 0, 0, 0) == SEDS_OK);
  for (unsigned i = 0; i < sizeof load; i++) load[i] = (uint8_t)i;

  run(20000, "warmup", 0);
  run(60000, "normal", 1);
  const unsigned normal_stamps = stamps;
  assert(normal_stamps >= 10);
  printf("normal worst err=%ld age=%ld stamps=%u\n", worst_err, worst_age, normal_stamps);

  /* 1. Bus-off while a watched frame waits in the queue. */
  bus_blocked = 1; wait_watched(); bus_off(); bus_blocked = 0;
  unsigned mark = stamps;
  run(now_us / 1000U + 30000U, "after-queued-bus-off", !stuck_ok);
  printf("after-queued-bus-off stamps +%u\n", stamps - mark);
  if (!stuck_ok) assert(stamps - mark >= 5);

  /* 2. Bus-off while the watched frame sits in a hardware buffer. */
  for (;;) {
    wait_watched();
    int in_hw = 0;
    for (unsigned i = 0; i < 3; i++) in_hw |= hw[i].busy && (latest == 1U << i);
    if (in_hw) break;
  }
  bus_off();
  mark = stamps;
  run(now_us / 1000U + 30000U, "after-hw-bus-off", !stuck_ok);
  printf("after-hw-bus-off stamps +%u\n", stamps - mark);
  if (!stuck_ok) assert(stamps - mark >= 5);

  /* 3. The watched frame expires in the queue (bus stuck 1.2 s). */
  bus_blocked = 1; wait_watched();
  const uint64_t until = now_us + 1200000U;
  while (now_us < until) step(now_us + 1000U);
  bus_blocked = 0;
  mark = stamps;
  run(now_us / 1000U + 30000U, "after-expiry", !stuck_ok);
  printf("after-expiry stamps +%u\n", stamps - mark);
  if (!stuck_ok) assert(stamps - mark >= 5);
  printf("worst err=%ld age=%ld\n", worst_err, worst_age);
  seds_router_free(gs); seds_router_free(board);
  return 0;
}
'''


def build(directory, queue_source, sdk):
    d = Path(directory)
    for name, text in HEADERS.items():
        (d / name).write_text(text)
    for name in ('can_tx_queue.h', 'can_link.h', 'board_can_priority.h', 'sedsnet_config.h'):
        (d / name).write_text((ROOT / 'Core/Inc' / name).read_text())
    (d / 'harness.c').write_text(HARNESS)
    include = Path(sdk['header']).parent
    exe = d / 'clock'
    # The board's own CAN source bits, as tx_send_with_priority passes them.
    control = re.search(r'\(uint32_t\)SEDS_DT_HEARTBEAT, (0x[0-9A-Fa-f]+)U\)',
                        (ROOT / 'Core/Src/telemetry.c').read_text()).group(1)
    subprocess.run([os.environ.get('CC', 'cc'), '-std=c11', '-Wall', '-Wextra', '-Werror', '-g',
                    '-fsanitize=address,undefined', '-DTELEMETRY_ENABLED', '-DCONTROL_ID=' + control + 'U', '-I', str(d), '-idirafter', str(include),
                    str(d / 'harness.c'), str(queue_source), sdk['archive'], '-lpthread', '-lm', '-ldl',
                    '-o', str(exe)], check=True)
    return exe


class CanTimesyncClockTests(unittest.TestCase):
    def test_network_clock_holds_across_bus_off_and_expiry(self):
        sdk = prepare_native_sdk(ROOT)
        with tempfile.TemporaryDirectory() as d:
            exe = build(d, ROOT / 'Core/Src/can_tx_queue.c', sdk)
            r = subprocess.run([str(exe), str(ROOT / 'config/sedsnet.json'), '0'],
                               capture_output=True, text=True, timeout=300)
            self.assertEqual(r.returncode, 0, r.stdout[-4000:] + r.stderr[-4000:])
            print('\n'.join(l for l in r.stdout.splitlines() if 'worst' in l or 'stamps +' in l))


if __name__ == '__main__':
    unittest.main()
