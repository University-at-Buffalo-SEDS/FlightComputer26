"""Integrated ground test, thrust source (Core/Src/ground_test_thrust.c with
Core/Src/ground_test.c; GroundStation26 docs/integrated-ground-test.md
section 13).

Compiles the actual ground_test.c and ground_test_thrust.c for the host and
drives them like the board's tasks: GT_THRUST payloads (config, predicted
curve, live batches) as the telemetry task, IgtThrust/Launch/Stop as the
recovery task, and real sensor samples through the replay hooks as the
distribution task. Covers the upload and its gates, the point-mass flight
(checked against the closed-form vacuum flight), the 1 s playback delay, the
fallback to the predicted curve when the live stream is late, the real-motion
drop (pyros live), vibration that must not drop it, the end of a hang fire,
GT_THRUST_STATUS, and that a flight image has none of it.
"""
from pathlib import Path
import math
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
CC = ['cc', '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
      '-Wno-unused-function', '-Wno-unused-parameter',
      '-fsanitize=address,undefined', '-fno-sanitize-recover=all']

GT_PORT = r'''
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include "fcconfig.h"
#define IGT_PUB_PERIOD_MS 200U
#define IGT_SD_PERIOD_MS 50U
float g_launch_site[3] = {LAUNCH_SITE_LAT_DEFAULT, LAUNCH_SITE_LON_DEFAULT, LAUNCH_SITE_SEA_DEFAULT};
char host_log[128][96];
unsigned host_logs;
void host_message(const char *text)
{
  if (host_logs < 128) snprintf(host_log[host_logs++], 96, "%s", text);
}
char igt_root[512]; /* empty: a card without /IGT */
static FILE *igt_fp;
static bool igt_port_sd_ready(void) { return true; }
static int igt_port_open(const char *path)
{
  if (!igt_root[0]) return -1;
  char full[640];
  snprintf(full, sizeof full, "%s%s", igt_root, path);
  igt_fp = fopen(full, "rb");
  return igt_fp ? 0 : -1;
}
static long igt_port_read(uint32_t off, char *buf, uint32_t cap)
{
  if (fseek(igt_fp, (long)off, SEEK_SET) != 0) return -1;
  return (long)fread(buf, 1, cap, igt_fp);
}
static void igt_port_close(void) { fclose(igt_fp); igt_fp = NULL; }
static void igt_port_message(const char *text) { host_message(text); }
static void igt_port_sample(const float v[8], bool radio, bool sd) { (void)v; (void)radio; (void)sd; }
'''

THRUST_PORT = r'''
#include "fcconfig.h"
extern unsigned host_chutes;
void host_message(const char *text);
static unsigned gtt_port_chutes(void) { return host_chutes; }
static void gtt_port_message(const char *text) { host_message(text); }
'''

DRIVER = r'''
#include <assert.h>
#include <math.h>
#include <stdlib.h>
#include "ground_test.c"

unsigned host_chutes;
static unsigned mode_now(void) { return (igt_health_bits() >> 4) & 7U; }
static unsigned reason_now(void) { return (igt_health_bits() >> 12) & 15U; }
static bool logged(const char *needle)
{
  for (unsigned i = 0; i < host_logs; ++i) if (strstr(host_log[i], needle)) return true;
  return false;
}
static void put16(uint8_t *p, unsigned x) { p[0] = (uint8_t)x; p[1] = (uint8_t)(x >> 8); }
static void put32(uint8_t *p, uint32_t x) { put16(p, x & 0xFFFF); put16(p + 2, x >> 16); }
static void putf(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); put32(p, u); }

/* The test's thrust (N) at ms after its own t = 0 */
static int curve = 0;
static float pred_gain = 1.0f; /* the predicted curve's level against the live one */
static float thrust_fn(float t_ms)
{
  const float t = t_ms / 1000.0f;
  if (curve == 1) return t >= 0.0f && t < 4.0f ? 2500.0f : 0.0f;      /* square */
  if (curve == 2) return 0.0f;                                            /* hang fire */
  if (curve == 3) {                                                       /* a hybrid's 1 s ramp */
    if (t < 0.0f || t > 5.0f) return 0.0f;
    return t < 1.0f ? 3300.0f * t : 3300.0f - 330.0f * (t - 1.0f);
  }
  if (t < 0.0f || t > 5.0f) return 0.0f;                                 /* measured-like */
  return t < 0.3f ? 3300.0f * t / 0.3f : 3300.0f - 330.0f * (t - 0.3f);
}

static uint8_t session = 7;
static float dry = 40.0f, prop = 6.0f, cda = 0.01f, drogue = 0.0f, mainc = 0.0f;
static uint32_t stream_start = 8000, pred_ign = 10000;
static unsigned n_pred = 30;

static bool send_config(void)
{
  uint8_t p[46] = {0};
  p[0] = GTT_KIND_CONFIG; p[1] = session;
  put16(p + 2, n_pred); put16(p + 4, 1000);
  put32(p + 8, stream_start); put32(p + 12, pred_ign);
  putf(p + 16, dry); putf(p + 20, prop); putf(p + 24, cda);
  putf(p + 28, drogue); putf(p + 32, mainc); putf(p + 36, 1.0f);
  return igt_thrust_packet(p, sizeof p);
}

static bool send_batches(unsigned kind, unsigned a, int b, float base_ms, bool end_a)
{
  uint8_t p[46] = {0};
  p[0] = (uint8_t)(kind | (end_a ? GTT_F_END_A : 0U) | (b >= 0 ? GTT_F_HAS_B : 0U));
  p[1] = session;
  put16(p + 2, a); put16(p + 4, b >= 0 ? (unsigned)b : 0xFFFFU);
  for (unsigned i = 0; i < 10; ++i) {
    const float g = kind == GTT_KIND_PRED ? pred_gain : 1.0f;
    put16(p + 6 + 2 * i, (unsigned)(int16_t)lrintf(g * thrust_fn(base_ms + (a * 10 + i) * 20.0f)));
    if (b >= 0) put16(p + 26 + 2 * i, (unsigned)(int16_t)lrintf(g * thrust_fn(base_ms + (b * 10 + i) * 20.0f)));
  }
  return igt_thrust_packet(p, sizeof p);
}

static void upload(void)
{
  assert(igt_command(IGT_CMD_THRUST, true, false));
  assert(mode_now() == IGT_VALIDATING && logged("awaiting upload"));
  igt_sd_service(); /* the CSVs, or none */
  assert(send_config());
  for (unsigned s = 0; s < n_pred; s += 2)
    send_batches(GTT_KIND_PRED, s, s + 1 < n_pred ? (int)s + 1 : -1, 0.0f, false);
  assert(mode_now() == IGT_READY && logged("IGT ready"));
}

static const float rest_a[3] = {9.80665f, 0.0f, 0.0f};   /* the bay lies horizontal */
static const float rest_g[3] = {0.1f, -0.2f, 0.05f};
static float max_h, max_az, t_apogee, h_at[400];
static unsigned fixes;
static float last_fix_sea;

static int gap2_from = -1, gap2_to = -1; /* a second run of lost batches */

/* One flight. loss: live batches lost after ignition from this seq on, or -1 */
static int run_flight(int lose_from, int lose_to, int late_ms, int vib, int motion_acc, int motion_alt)
{
  float seed[3];
  const uint32_t t0 = 5000;
  assert(igt_launch(t0, rest_a, rest_g, 0.2f, seed));
  assert(fabsf(seed[2] - 9.80665f) < 1e-4f && mode_now() == IGT_SIM && igt_gps_simulated());
  /* the live batches arrive 200 ms after their last sample + late_ms; the
   * station's t = 0 is the FC's Launch (no uplink latency here) */
  const unsigned n_live = 100; /* 20 s */
  unsigned sent = 0;
  max_h = max_az = t_apogee = 0.0f; fixes = 0;
  srand(1);
  for (uint32_t t = 0; t <= 300000; t += 2) {
    const uint32_t now = t0 + t;
    while (sent < n_live && t >= stream_start + 200U * (sent + 1U) + (unsigned)late_ms) {
      const bool lost = (lose_from >= 0 && (int)sent >= lose_from && (int)sent <= lose_to) ||
                        ((int)sent >= gap2_from && (int)sent <= gap2_to);
      if (!lost) send_batches(GTT_KIND_LIVE, sent, -1, (float)stream_start - (float)pred_ign, sent + 1 == n_live);
      ++sent;
    }
    float a[3], g[3];
    memcpy(a, rest_a, sizeof a); memcpy(g, rest_g, sizeof g);
    if (vib) { for (int i = 0; i < 3; ++i) a[i] += (float)(rand() % 1001 - 500) * 0.1f; }
    if (motion_acc && t >= 14000) a[0] = 45.0f;
    igt_override_accl(a, now);
    igt_override_gyro(g, now);
    if (!igt_sim_running()) return (int)t;
    assert(g[0] == 0.0f && g[1] == 0.0f && g[2] == 0.0f);
    if (a[2] > max_az) max_az = a[2];
    if (t % 40 == 0) {
      float b[3] = {motion_alt && t >= 14000 ? 150.0f : 0.2f, 90000.0f, 20.0f};
      igt_override_baro(b, now);
      if (!igt_sim_running()) return (int)t;
      if (b[0] > max_h) { max_h = b[0]; t_apogee = t / 1000.0f; }
      if (t % 1000 == 0 && t / 1000 < 400) h_at[t / 1000] = b[0];
      if (b[0] > 1.0f) assert(b[1] < 90000.0f);
      /* drogue at apogee, main below 450 m (the FC's own logic does this) */
      if (max_h > 100.0f && b[0] < max_h - 5.0f) host_chutes |= 1U;
      if ((host_chutes & 1U) && b[0] < 450.0f) host_chutes |= 2U;
      if ((host_chutes & 2U) && b[0] <= 0.0f && t > 60000) { igt_landed(); return (int)t; }
    }
    float fix[3];
    if (igt_gps_fix(fix, now)) { ++fixes; last_fix_sea = fix[0]; }
  }
  return -1;
}

static void status_line(void)
{
  uint8_t s[14];
  memset(s, 0, sizeof s);
  static uint32_t clock = 100000;
  clock += 5000;
  const bool due = igt_thrust_status(s, clock);
  printf("status due=%d session=%u state=%u cfg=%u pred=%u ign=%u live_next=%u live_high=%u pred_next=%u play=%u thrust=%d patched=%u\n",
         due, s[0], s[1] & 7, (s[1] >> 3) & 1, (s[1] >> 4) & 1, (s[1] >> 5) & 1,
         s[2] | s[3] << 8, s[4] | s[5] << 8, s[6] | s[7] << 8, s[8] | s[9] << 8, (int16_t)(s[10] | s[11] << 8), s[12] | s[13] << 8);
}

static void report(int end)
{
  printf("end=%d mode=%u reason=%u live=%u apogee=%.3f t_apogee=%.2f max_az=%.3f fixes=%u sea=%.2f h20=%.2f h30=%.2f\n",
         end, mode_now(), reason_now(), (igt_health_bits() & IGT_HEALTH_LIVE) ? 1U : 0U,
         max_h, t_apogee, max_az, fixes, last_fix_sea, h_at[20], h_at[30]);
  status_line();
  for (unsigned i = 0; i < host_logs; ++i) printf("log: %s\n", host_log[i]);
}

int main(int argc, char **argv)
{
  const char *s = argv[1];
  if (!strcmp(s, "gates")) {
    /* IgtThrust only on the pad, before Launch; data only for the source */
    assert(!igt_command(IGT_CMD_THRUST, false, false) && mode_now() == IGT_OFF);
    assert(!igt_command(IGT_CMD_THRUST, true, true) && mode_now() == IGT_OFF);
    assert(!send_config());                    /* not selected: refused */
    assert(igt_command(IGT_CMD_THRUST, true, false));
    igt_sd_service();
    assert(igt_health_bits() & IGT_HEALTH_LIVE); /* the pyros are live */
    assert(logged("pyros live"));
    uint8_t junk[45] = {0};
    assert(!igt_thrust_packet(junk, sizeof junk));
    assert(!send_batches(GTT_KIND_PRED, 0, 1, 0.0f, false)); /* no config yet */
    float seed[3];
    assert(!igt_launch(100, rest_a, rest_g, 0.0f, seed));  /* Launch before Ready */
    assert(mode_now() == IGT_FAULT && reason_now() == IGT_E_REFUSED);
    assert(!igt_sim_running());
    /* bad config faults with "out of range" */
    assert(igt_command(IGT_CMD_THRUST, true, false));
    dry = -1.0f;
    assert(!send_config() && mode_now() == IGT_FAULT && reason_now() == IGT_E_RANGE);
    dry = 40.0f;
    /* a new upload in Ready goes back to Validating until its curve completes */
    upload();
    session = 8;
    assert(send_config() && mode_now() == IGT_VALIDATING);
    for (unsigned q = 0; q < n_pred; ++q) send_batches(GTT_KIND_PRED, q, -1, 0.0f, false);
    assert(mode_now() == IGT_READY);
    /* Stop/Abort: Off, the source stops, its data is refused */
    igt_stop();
    assert(mode_now() == IGT_OFF && !(igt_health_bits() & IGT_HEALTH_LIVE) && !send_config());
    /* the CSV replay in the same image: Enter validates the card (none here:
     * a fault) and the stream stays off */
    assert(igt_command(IGT_CMD_ENTER, true, false));
    igt_sd_service();
    assert(mode_now() == IGT_FAULT && reason_now() == IGT_E_MISSING && !send_config());
    assert(igt_command(IGT_CMD_EXIT, true, false) && mode_now() == IGT_OFF);
    printf("gates ok\n");
    return 0;
  }
  if (argc > 2) snprintf(igt_root, sizeof igt_root, "%s", argv[2]);
  if (!strcmp(s, "texture")) {
    /* The thrust flies the burn; the card's CSVs give the rest. */
    drogue = 1.2f; mainc = 10.0f; cda = 0.0105f; n_pred = 30;
    upload();
    assert(logged("thrust + CSV"));
    float seed[3], a[3], g[3], b[3], fix[3];
    const uint32_t t0 = 5000;
    assert(igt_launch(t0, rest_a, rest_g, 0.2f, seed));
    for (uint32_t t = 0; t <= 4000; t += 2) {
      memcpy(a, rest_a, sizeof a); memcpy(g, rest_g, sizeof g);
      igt_override_accl(a, t0 + t);
      igt_override_gyro(g, t0 + t);
      if (t % 40 == 0) {
        float bb[3] = {0.2f, 90000.0f, 20.0f};
        igt_override_baro(bb, t0 + t);
        memcpy(b, bb, sizeof b);
      }
      if (t % 20 == 0) igt_sd_service();
    }
    /* on the pad (no thrust yet): x/y and the gyro from the CSV, z from the
     * thrust flight (1 g), the height from the thrust flight */
    assert(fabsf(a[0] - 1.5f) < 1e-3f && fabsf(a[1] + 0.5f) < 1e-3f);
    assert(fabsf(a[2] - 9.80665f) < 1e-3f);
    assert(fabsf(g[0] - 2.0f) < 1e-3f && g[1] == 0.0f);
    assert(fabsf(b[0]) < 1e-3f);
    assert(igt_gps_fix(fix, t0 + 4001));
    /* GPS: the CSV's ground track on the delayed timeline (t = 3 s), the
     * thrust flight's height */
    assert(fabsf(fix[2] - (31.758f + 3000.0f * 1e-7f)) < 2e-5f);
    assert(fabsf(fix[0] - LAUNCH_SITE_SEA) < 1e-3f);
    printf("texture ok\n");
    return 0;
  }
  if (!strcmp(s, "vacuum")) {
    curve = 1; prop = 0.0f; cda = 1e-9f; n_pred = 25; pred_ign = 10000; stream_start = 10000;
  } else if (!strcmp(s, "loss2x") || !strcmp(s, "stop2x") || !strcmp(s, "nominal2x")) {
    drogue = 1.2f; mainc = 10.0f; cda = 0.0105f; n_pred = 30; pred_gain = 1.6f;
  } else if (!strcmp(s, "hang")) {
    curve = 2;
  } else if (!strcmp(s, "nominal_ramp") || !strcmp(s, "ignloss_ramp")) {
    curve = 3; drogue = 1.2f; mainc = 10.0f; cda = 0.0105f; n_pred = 30;
  } else {
    drogue = 1.2f; mainc = 10.0f; cda = 0.0105f; n_pred = 30;
  }
  upload();
  int end;
  if (!strcmp(s, "late")) end = run_flight(-1, -1, 1400, 0, 0, 0);       /* every batch 1.4 s late */
  else if (!strcmp(s, "loss")) end = run_flight(12, 14, 0, 0, 0, 0);    /* lost during the burn */
  else if (!strcmp(s, "stop")) end = run_flight(12, 1000, 0, 0, 0, 0);  /* the stream stops mid-burn */
  else if (!strcmp(s, "loss2x")) end = run_flight(12, 14, 0, 0, 0, 0);
  else if (!strcmp(s, "stop2x")) end = run_flight(12, 1000, 0, 0, 0, 0);
  else if (!strcmp(s, "nominal_ramp")) end = run_flight(-1, -1, 0, 0, 0, 0);
  else if (!strcmp(s, "ignloss_ramp")) {
    /* the ignition batches lost (the stream comes back 0.4 s up the ramp),
     * then a gap on the ramp: batches 10, 11 and 13..15 */
    gap2_from = 13; gap2_to = 15;
    end = run_flight(10, 11, 0, 0, 0, 0);
  }
  else if (!strcmp(s, "preloss")) end = run_flight(0, 8, 0, 0, 0, 0);   /* lost before ignition */
  else if (!strcmp(s, "nolive")) end = run_flight(0, 1000, 0, 0, 0, 0); /* no live stream at all */
  else if (!strcmp(s, "vibration")) end = run_flight(-1, -1, 0, 1, 0, 0);
  else if (!strcmp(s, "motion_acc")) end = run_flight(-1, -1, 0, 0, 1, 0);
  else if (!strcmp(s, "motion_alt")) end = run_flight(-1, -1, 0, 0, 0, 1);
  else end = run_flight(-1, -1, 0, 0, 0, 0);
  report(end);
  return 0;
}
'''


def parse(out):
    values = {}
    for line in out.splitlines():
        if line.startswith(('end=', 'status ')):
            for token in line.split():
                if '=' in token:
                    k, v = token.split('=', 1)
                    values[k] = float(v)
    values['log'] = [line[5:] for line in out.splitlines() if line.startswith('log: ')]
    return values


class ThrustSource(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        work = Path(cls.tmp.name)
        (work / 'ground_test_host_port.h').write_text(GT_PORT)
        (work / 'ground_test_thrust_host_port.h').write_text(THRUST_PORT)
        (work / 'driver.c').write_text(DRIVER)
        cls.exe = work / 'gtt'
        subprocess.run(CC + ['-DIGT_HOST_TEST', '-DFC_GROUND_TEST=1',
                             '-I', str(work), '-I', str(ROOT / 'Core/Inc'), '-I', str(ROOT / 'Core/Src'),
                             str(work / 'driver.c'), str(ROOT / 'Core/Src/ground_test_thrust.c'),
                             '-lm', '-o', str(cls.exe)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_case(self, case, card=None):
        args = [str(self.exe), case] + ([card] if card else [])
        result = subprocess.run(args, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return parse(result.stdout)

    def test_gates_upload_stop_and_source_switch(self):
        self.run_case('gates')

    def test_the_csvs_give_the_rest_of_the_flight(self):
        card = Path(self.tmp.name) / 'card'
        (card / 'IGT').mkdir(parents=True, exist_ok=True)
        imu = ['t_ms,ax_mps2,ay_mps2,az_mps2,gx_dps,gy_dps,gz_dps'] + \
              [f'{t},1.5,-0.5,9.80665,2,0,0' for t in range(0, 40001, 10)]
        baro = ['t_ms,alt_m,pressure_pa,temp_c'] + [f'{t},{t / 100:.2f},101000,20' for t in range(0, 40001, 20)]
        gps = ['t_ms,lat_deg,lon_deg,alt_msl_m'] + \
              [f'{t},{31.758 + t * 1e-7:.7f},-102.046,{900 + t / 100:.2f}' for t in range(0, 40001, 100)]
        for name, rows in (('IMU0.CSV', imu), ('BARO0.CSV', baro), ('GPS0.CSV', gps)):
            (card / 'IGT' / name).write_text('\n'.join(rows) + '\n')
        self.run_case('texture', str(card))

    def test_vacuum_flight_matches_closed_form(self):
        r = self.run_case('vacuum')
        m, thrust, burn, g = 40.0, 2500.0, 4.0, 9.80665
        a = thrust / m - g
        apogee = 0.5 * a * burn ** 2 + (a * burn) ** 2 / (2 * g)
        self.assertAlmostEqual(r['apogee'], apogee, delta=apogee * 0.01)
        # specific force on the body axis during the burn is T/m
        self.assertAlmostEqual(r['max_az'], thrust / m, delta=0.05)
        # the playback runs 1.0 s behind the FC's Launch (ignition at 10 s)
        t_apogee = 10.0 + 1.0 + burn + a * burn / g
        self.assertAlmostEqual(r['t_apogee'], t_apogee, delta=0.1)

    def test_nominal_flight_lands_under_chutes(self):
        self.nominal()

    def nominal(self):
        r = self.run_case('nominal')
        self.assertGreater(r['apogee'], 500)
        self.assertEqual(r['mode'], 4)            # Done (landed)
        self.assertEqual(r['state'], 5)           # stream ended (END batch played)
        self.assertEqual(r['ign'], 1)
        self.assertEqual(r['live_next'], 100)
        self.assertGreater(r['fixes'], 100)
        self.assertTrue(any('GPS: real' in line for line in r['log']))
        self.assertFalse(any('predicted curve' in line for line in r['log']))
        return r

    def test_late_stream_falls_back_to_the_prediction(self):
        nominal = self.nominal()
        r = self.run_case('late')
        self.assertEqual(r['state'], 4)           # fallback
        self.assertTrue(any('stream stopped' in line for line in r['log']))
        # the predicted curve is the same motor here: the flight barely changes
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=nominal['apogee'] * 0.02)

    def test_loss_during_burn_fills_from_the_prediction_aligned_on_live_ignition(self):
        nominal = self.run_case('nominal')
        r = self.run_case('loss')
        # three batches lost: filled from the prediction, the stream stays live
        self.assertEqual(r['state'], 5)
        self.assertEqual(r['patched'], 3)
        self.assertFalse(any('stream stopped' in line for line in r['log']))
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=nominal['apogee'] * 0.02)

    def test_a_prediction_at_another_level_is_scaled_to_the_live_thrust(self):
        # the predicted curve 1.6x the motor's (a curve scaled for another
        # fill): gaps and the fallback follow the live level, not the curve's.
        # (The propellant burns by the predicted impulse either way.)
        nominal = self.run_case('nominal2x')
        for case in ('loss2x', 'stop2x'):
            with self.subTest(case=case):
                r = self.run_case(case)
                self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=nominal['apogee'] * 0.02)

    def test_lost_ignition_batches_place_the_ignition_on_the_predicted_curve(self):
        # A hybrid's 1 s ramp: the ignition batches are lost, the stream comes
        # back 0.4 s up the ramp, then a gap on the ramp. The ignition must
        # come from the level's place on the predicted curve: taken at the
        # first sample back, a 0.4 s late reference made the next gap fill
        # at twice the motor's thrust (FirmwareSimulator, 50 % radio loss).
        nominal = self.run_case('nominal_ramp')
        r = self.run_case('ignloss_ramp')
        self.assertEqual(r['state'], 5)
        self.assertEqual(r['patched'], 5)
        self.assertEqual(r['ign'], 1)
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=nominal['apogee'] * 0.01)

    def test_five_missing_batches_in_a_row_fall_back_for_good(self):
        nominal = self.run_case('nominal')
        r = self.run_case('stop')
        self.assertEqual(r['state'], 4)
        self.assertTrue(any('stream stopped' in line for line in r['log']))
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=nominal['apogee'] * 0.02)

    def test_loss_before_ignition_does_not_fall_back(self):
        nominal = self.run_case('nominal')
        r = self.run_case('preloss')
        self.assertFalse(any('predicted curve' in line for line in r['log']))
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=0.5)

    def test_no_live_stream_flies_the_prediction_from_its_ignition(self):
        nominal = self.run_case('nominal')
        r = self.run_case('nolive')
        self.assertEqual(r['state'], 4)
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=nominal['apogee'] * 0.03)

    def test_vibration_on_the_stand_does_not_drop(self):
        nominal = self.run_case('nominal')
        r = self.run_case('vibration')
        self.assertEqual(r['mode'], 4)
        self.assertEqual(r['reason'], 0)
        self.assertAlmostEqual(r['apogee'], nominal['apogee'], delta=0.5)

    def test_real_acceleration_drops_with_pyros_live(self):
        for case in ('motion_acc', 'motion_alt'):
            with self.subTest(case=case):
                r = self.run_case(case)
                self.assertEqual(r['mode'], 5)    # Fault
                self.assertEqual(r['reason'], 9)  # real motion
                self.assertEqual(r['live'], 1)    # the real pyro outputs
                self.assertEqual(r['state'], 6)   # dropped
                self.assertLess(r['end'], 15000)
                self.assertTrue(any('real motion' in line for line in r['log']))

    def test_hang_fire_ends_after_the_hold(self):
        r = self.run_case('hang')
        self.assertEqual(r['apogee'], 0)
        self.assertEqual(r['mode'], 4)
        self.assertEqual(r['reason'], 12)
        self.assertTrue(any('thrust ended' in line for line in r['log']))


class ThrustSourceWiring(unittest.TestCase):
    def test_flash_room_keeps_flight_behaviour(self):
        # FileX's journal (never enabled) is not built, its write-through stays.
        fx = (ROOT / 'FileX/App/fx_user.h').read_text()
        self.assertRegex(fx, r'\n/\* #define FX_ENABLE_FAULT_TOLERANT \*/')
        self.assertRegex(fx, r'\n#define FX_FAULT_TOLERANT\n')
        self.assertRegex(fx, r'\n#define FX_FAULT_TOLERANT_DATA\n')
        for path in sorted((ROOT / 'Core').rglob('*.[ch]')) + sorted((ROOT / 'FileX').rglob('*.[ch]')):
            if path.name != 'fx_user.h':
                self.assertNotIn('fx_fault_tolerant_enable', path.read_text(), path)
        # The RTOS/FS API checks are off in every image (matching behaviour),
        # set in the shared headers so every target sees the same mapping.
        self.assertRegex((ROOT / 'Core/Inc/tx_user.h').read_text(), r'\n#define TX_DISABLE_ERROR_CHECKING\n')
        self.assertRegex(fx, r'\n#define FX_DISABLE_ERROR_CHECKING\n')
        self.assertNotIn('DISABLE_ERROR_CHECKING', (ROOT / 'CMakeLists.txt').read_text())

    def test_flight_image_has_no_thrust_source(self):
        for path in sorted((ROOT / 'Core').rglob('*.[ch]')):
            if path.name.startswith('ground_test'):
                continue
            text = path.read_text()
            for match in re.finditer(r'\b(igt_thrust_\w+|gtt_\w+)\s*\(', text):
                before = text[:match.start()]
                self.assertGreater(before.count('#if FC_GROUND_TEST'), 0, (path.name, match.group(0)))
        source = (ROOT / 'Core/Src/ground_test_thrust.c').read_text()
        self.assertTrue(source.split('#include "ground_test.h"', 1)[1].lstrip().startswith('#if FC_GROUND_TEST'))
        handler = (ROOT / 'Core/Src/sensor_thread.c').read_text()
        wrapper = handler[handler.index('SedsResult on_fc_packet(const SedsPacketView'):]
        self.assertLess(wrapper.index('#if FC_GROUND_TEST'), wrapper.index('SEDS_DT_GT_THRUST'))
        self.assertIn('board_recovery_controller_update_allowed(pkt)', wrapper[:wrapper.index('on_fc_packet_impl(')])
        # the flight header's stubs are inert
        header = (ROOT / 'Core/Inc/ground_test.h').read_text().split('#else', 1)[1]
        self.assertIn('static inline bool igt_thrust_packet(const uint8_t *p, size_t n) { (void)p; (void)n; return false; }', header)
        self.assertIn('static inline bool igt_thrust_status(uint8_t *o, uint32_t n) { (void)o; (void)n; return false; }', header)

    def test_command_and_schema(self):
        types = (ROOT / 'Core/Inc/fcstructs.h').read_text()
        self.assertIn('IGT_Thrust       = Actionable_Decrees + 26,', types)
        self.assertIn('Compat_IGT_Thrust,   /* 37 */', types)
        import json
        schema = {t['name']: t for t in json.loads((ROOT / 'config/sedsnet.json').read_text())['types']}
        self.assertEqual(schema['GT_THRUST']['element']['count'], 46)
        self.assertEqual(schema['GT_THRUST']['priority'], 0)      # below every command
        self.assertEqual(schema['GT_THRUST']['reliable'], 'Off')  # the station resends from the status
        self.assertEqual(schema['GT_THRUST_STATUS']['element']['count'], 14)
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        self.assertIn('Core/Src/ground_test_thrust.c', cmake)
        # one ground-test image: --ground-test-thrust is only an alias
        self.assertNotIn('IGT_THRUST', cmake)
        build = (ROOT / 'build.py').read_text()
        self.assertIn('options.get("groundtest") or options.get("groundthrust")', build)


if __name__ == '__main__':
    unittest.main()
