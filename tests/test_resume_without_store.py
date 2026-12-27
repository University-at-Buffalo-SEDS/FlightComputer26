"""A watchdog resume does not depend on persistent-store readiness.

A valid retained checkpoint (fc_watchdog_recovery_boot accepted it) resumes
the flight and keeps automatic deployment even when the persistent store is
rejected or not ready. Only the explicit holds refuse it: a wired monitor
session, a commissioning marker, a manual Stop and a reset inhibit.

The first test runs the actual owner and pulse code. The second runs the
actual evaluator FSM, release/expand gates, owner and pulse code over a
flight whose FC resets in Coast and comes back after apogee, falling.
"""
from pathlib import Path
import importlib.util
import os
import subprocess
import tempfile
import unittest

ROOT = Path(os.environ.get('FC_OWNER_SOURCE_DIR', str(Path(__file__).resolve().parents[1])))


def load(name):
    spec = importlib.util.spec_from_file_location(name + '_fixture', ROOT / 'tests' / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


owner_fixture = load('test_fc_recovery_owner')
vigilant_fixture = load('test_vigilant_deployment')


def actual(*names, drop=()):
    lines = []
    for name in names:
        for line in (ROOT / 'Core/Src' / name).read_text().splitlines():
            if line.startswith('#include') or line in drop:
                continue
            lines.append(line)
    return '\n'.join(lines)


OWNER_CASES = r'''
 if(!strcmp(argv[1],"resume_store_ready")||!strcmp(argv[1],"resume_store_unready")){
  store_ready=!strcmp(argv[1],"resume_store_ready");
  assert(fc_recovery_restore_admitted_flight());
  assert(fc_recovery_flight_is_admitted()&&!fc_recovery_holds_sequence()&&!fc_recovery_inhibits_pyro());
  deployment_pulse_start(false,false);assert(highs==1&&gpio.ODR==1&&historical==1);
  deployment_pulse_start(false,false);assert(highs==1); /* a running pulse is not restarted */
  deployment_pulse_start(true,false);assert(highs==2&&gpio.ODR==3&&historical==3);
  /* A manual Stop still ends it at once. */
  fc_recovery_manual_stop();assert(!gpio.ODR&&seal&&fc_recovery_inhibits_pyro()&&!fc_recovery_flight_is_admitted());
 }else if(!strncmp(argv[1],"hold_",5)){
  /* hold_<which>_<ready|unready>: each explicit hold refuses the resume,
   * whatever the store says. "flag_" sets only that owner flag. */
  const char*which=argv[1]+5;
  store_ready=strstr(which,"_unready")==NULL;
  if(!strncmp(which,"monitor_",8)){actual=0;assert(fc_recovery_monitor_enter());}
  else if(!strncmp(which,"commissioning_",14))fc_recovery_restore_commissioning_hold();
  else if(!strncmp(which,"stop_",5))fc_recovery_manual_stop();
  else if(!strncmp(which,"reset_",6))assert(fc_recovery_request_startup(1)==-14);
  else if(!strncmp(which,"flag_monitor_",13))owner.monitor_mode=true;
  else if(!strncmp(which,"flag_commissioning_",19))owner.commissioning_hold=true;
  else if(!strncmp(which,"flag_stop_",10))owner.manual_stop=true;
  else if(!strncmp(which,"flag_reset_inhibit_",19))owner.reset_inhibit=true;
  else assert(!"unknown hold");
  assert(!fc_recovery_restore_admitted_flight()&&!fc_recovery_flight_is_admitted());
  assert(fc_recovery_holds_sequence()&&fc_recovery_inhibits_pyro());
  deployment_pulse_start(false,false);deployment_pulse_start(true,false);assert(highs==0&&!gpio.ODR);
 }else
'''

# The default (FC_COMMISSIONING_MARKER_BLOCKS_RESUME 0, decided 2026-12-24):
# a marker read from a damaged store no longer refuses; with =1 it does.
FLIP_STUB = ''  # store_damaged is in the owner fixture's stub
FLIP_CASES = r'''
 if(!strcmp(argv[1],"flip_marker_damaged")){
  store_ready=false;store_damaged=true;fc_recovery_restore_commissioning_hold();
  assert(fc_recovery_restore_admitted_flight()&&fc_recovery_flight_is_admitted());
  assert(!fc_recovery_holds_sequence()&&!fc_recovery_inhibits_pyro()&&!fc_recovery_abort_latched());
  deployment_pulse_start(false,false);assert(highs==1&&gpio.ODR==1);
  fc_recovery_control_service();assert(!seal&&gpio.ODR==1); /* no deferred Stop seal */
 }else if(!strcmp(argv[1],"old_marker_damaged")){
  /* -DFC_COMMISSIONING_MARKER_BLOCKS_RESUME=1: any restored marker refuses. */
  store_ready=false;store_damaged=true;fc_recovery_restore_commissioning_hold();
  assert(!fc_recovery_restore_admitted_flight()&&!fc_recovery_flight_is_admitted());
  deployment_pulse_start(false,false);assert(highs==0&&!gpio.ODR);
 }else if(!strcmp(argv[1],"flip_marker_healthy")){
  store_ready=false;fc_recovery_restore_commissioning_hold();
  assert(!fc_recovery_restore_admitted_flight()&&!fc_recovery_flight_is_admitted());
  deployment_pulse_start(false,false);assert(highs==0&&!gpio.ODR);
 }else if(!strcmp(argv[1],"flip_stop_damaged")){
  store_ready=false;store_damaged=true;fc_recovery_manual_stop();
  assert(!fc_recovery_restore_admitted_flight()&&!fc_recovery_flight_is_admitted());
  deployment_pulse_start(false,false);assert(highs==0&&!gpio.ODR);
 }else if(!strcmp(argv[1],"flip_marker_after_runtime")){
  /* A marker set after boot (commission_epoch moved on) is never dropped. */
  store_ready=false;store_damaged=true;fc_recovery_restore_commissioning_hold();fc_recovery_manual_stop();
  assert(!fc_recovery_restore_admitted_flight()&&!fc_recovery_flight_is_admitted());
  deployment_pulse_start(false,false);assert(highs==0&&!gpio.ODR);
 }else
'''

HOLDS = ['monitor', 'commissioning', 'stop', 'reset', 'flag_monitor', 'flag_commissioning',
         'flag_stop', 'flag_reset_inhibit']


FSM_STUB_DROP = [
    '#define fc_sd_capture_event(e, r) ((void)0)',
    'static uint32_t __get_PRIMASK(void) { return 0; }',
    'static void __disable_irq(void) {}',
    'static void __set_PRIMASK(uint32_t m) { (void)m; }',
    'static void fc_recovery_ota_reset_retire_locked(void) {}',
    'static bool fc_watchdog_can_actuate(void) { return true; }',
    'static bool fc_watchdog_can_actuate_manual(void) { return true; }',
    'static void sd_launch_landed(uint32_t t) { (void)t; }',
    'static unsigned drogue, mains; static float drogue_alt, main_alt;',
]

FSM_OWNER_STUB = r'''
#include "fc_recovery_owner.h"
#include "fc_sd_events.h"
#define FC_GROUND_TEST 0
#define TX_TIMER_TICKS_PER_SECOND 1000
#undef CO2_PIN
#undef REEF_PIN
#undef PYRO_PORT
#define CO2_PIN 1U
#define REEF_PIN 2U
static struct { uint32_t ODR; } gpio;
#define PYRO_PORT (&gpio)
void sd_launch_landed(uint32_t t) { (void)t; }
static unsigned irq, co2_highs, reef_highs, journal;
static uint32_t seal, tick;
static bool store_ready = true;
static uint8_t board_recovery_manual_time_retired(uint64_t s) { (void)s; return 0; }
static bool persistent_store_controls_ready(void) { return store_ready; }
static __attribute__((unused)) bool persistent_store_recovery_ready(void){return true;} /* a valid store */
static bool persistent_store_publish_commission_complete(void) { return store_ready; }
static uint32_t __get_PRIMASK(void) { return irq; }
static void __disable_irq(void) { irq = 1; }
static void __set_PRIMASK(uint32_t m) { irq = m; }
static void co2_high(void) { assert(irq); gpio.ODR |= 1U; ++co2_highs; }
static void reef_high(void) { assert(irq); gpio.ODR |= 2U; ++reef_highs; }
static void co2_low(void) { gpio.ODR &= ~1U; }
static void reef_low(void) { gpio.ODR &= ~2U; }
static void HAL_SuspendTick(void) {}
static void HAL_IncTick(void) { ++tick; }
static uint32_t HAL_GetTick(void) { return tick; }
static bool fc_watchdog_can_actuate(void) { return seal == 0U; }
__attribute__((unused)) static bool fc_watchdog_can_actuate_manual(void) { return seal == 0U; }
static bool fc_watchdog_record_deployment(bool reef, bool manual) {
  if (!manual && seal) return false;
  journal |= reef ? 2U : 1U; return true;
}
static bool fc_watchdog_hold_for_operator_reset(void) { assert(irq); seal = 1U; return true; }
static void cold_ref_stop_latch_locked(void) { assert(irq); } /* backup-domain latch */
static void cold_ref_stop_wake(void) {} /* store task wake (an event set) */
static bool fc_watchdog_begin_new_flight(void) { assert(irq); seal = 0U; return true; }
bool fc_recovery_control_ready(void) { return true; }
bool fc_recovery_control_is_startup(void) { return false; }
bool fc_recovery_control_monitor_preflight(void) { return false; }
void fc_recovery_control_wake(void) {}
bool fc_recovery_control_quiesce(void) { return false; }
void fc_recovery_control_mark_eval_stopped(void) {}
void fc_recovery_control_kf_stopped(void) {}
bool fc_recovery_control_finalize_startup(void) { return false; }
bool fc_recovery_control_new_flight_ready(void) { return false; }
void fc_recovery_control_new_flight(void) {}
int32_t flight_state_cache_reset_startup(void) { return -9; }
'''

FSM_MAIN = r'''
static void fc_watchdog_checkpoint(void) {}
static void board_watchdog_progress(unsigned m) { (void)m; }
static void propel_kalman_state(fu32 c) { (void)c; sm.idx = (sm.idx + 1) & STATE_HISTORY_MASK; }
#define BOARD_WATCHDOG_SAFETY 0
/* The resume's live-sensor check, end to end: the actual glue from
 * fc_watchdog_recovery.c (arm, decide, baro, poll) and resume_check.c, and
 * evaluate_rocket_state with its watchdog gate compiled in. The header's
 * disabled-build stubs keep their names; the actual functions are renamed. */
#undef g_fc_watchdog_resumed
#undef g_fc_watchdog_resume_rejected
static uint32_t g_fc_watchdog_resumed, g_fc_watchdog_resume_rejected, g_fc_watchdog_resume_check;
static volatile uint32_t g_fc_cold_resumed, g_fc_cold_main_now;
static resume_check resume;
static unsigned discards;
static void fc_watchdog_discard_flight(void) { ++discards; }
#define fc_watchdog_resume_unverified actual_resume_unverified
#define fc_watchdog_resume_baro actual_resume_baro
#define fc_watchdog_resume_poll actual_resume_poll
/*ACTUAL_RESUME_GLUE*/
/*ACTUAL_EVALUATE*/
/* An IWDG reset: RAM owner/pulse state starts over; the retained checkpoint
 * (sm, sv, g_conf less the asserted/GPS bits) survives, as in
 * fc_watchdog_recovery_boot, which replays the deployment journal with its
 * actual lines and then seeds admission. */
static bool watchdog_reset_and_resume(void) {
  memset((void *)&owner, 0, sizeof owner); owner.epoch = 1U;
  reset_any = false; kf_stop = false; latched_stop_source = 0U;
  co2_ticks = reef_ticks = 0U; gpio.ODR = 0U; irq = 0U;
  g_conf &= ~option(CO2_Asserted | REEF_Asserted | GPS_Available);
  sm.confidence = 0;
  const unsigned actions = journal;
/*ACTUAL_JOURNAL_REPLAY*/
  return fc_recovery_restore_admitted_flight();
}
/* The checked resume: as fc_watchdog_recovery_boot's success path. */
static void watchdog_resume_checked(uint32_t gap_ms) {
  g_fc_watchdog_resumed = 1U;
  resume_check_arm(gap_ms);
}
int main(int argc, char **argv) {
  assert(argc == 2);
  /* journaled: the drogue fired and was journaled, then the FC reset before
   * the next checkpoint (the checkpoint still says Coast, not deployed). */
  const bool journaled = !strcmp(argv[1], "store_unready_journaled");
  /* checked: the resume goes through the live-sensor check (fresh baro and
   * the accelerometer's specific force, the barometer at 25 Hz);
   * checked_bench: the FC sits still instead, its barometer flat at the
   * altitude of the reset (so only the accelerometer can tell), 1 g. */
  const bool bench = !strcmp(argv[1], "checked_bench");
  const bool checked = bench || !strcmp(argv[1], "checked");
  const bool unready = journaled || checked || !strcmp(argv[1], "store_unready");
  g_conf = USER_OPTIONS;
  assert(g_conf & option(Vigilant_Mode));
  store(&sm.flight, Armed, Rel);
  assert(fc_recovery_admit_new_flight(false) && fc_recovery_flight_is_admitted());
  g_conf |= option(Launch_Requested);
  const float dt = 0.02f, g = 9.80665f;
  const float reset_t = journaled ? 23.0f : 18.0f, resume_t = journaled ? 26.0f : 25.0f;
  float alt = 0.0f, vel = 0.0f, apogee = 0.0f, landed_alt = NAN, touchdown_t = -1.0f;
  float drogue_t = -1.0f, resume_vel = 0.0f, reset_alt = 0.0f;
  bool down = false, admitted = false;
  unsigned highs_at_resume = 0U;
  state reached = Armed;
  for (unsigned step = 0; step < 200000; ++step) {
    const float t = step * dt;
    if (touchdown_t >= 0.0f) {
      if (t - touchdown_t > 60.0f) break;
      alt = 0.0f; vel = 0.0f;
    } else {
      float acc = t < 3.5f ? 50.0f : -g;
      vel += acc * dt;
      if (t >= 3.5f && (g_conf & option(Parachute_Expanded))) vel = fmaxf(vel, -6.0f);
      else if (t >= 3.5f && (g_conf & option(Parachute_Deployed))) vel = fmaxf(vel, -25.0f);
      alt += vel * dt;
      if (alt <= 0.0f && t > 5.0f) { touchdown_t = t; alt = 0.0f; vel = 0.0f; }
    }
    apogee = fmaxf(apogee, alt);
    sim_ms = (uint32_t)(t * 1000.0f);
    if (!down && t >= reset_t && t < resume_t) {
      if (journaled) {
        assert(co2_highs == 1U && journal == 1U && drogue_t < reset_t && vel < 0.0f);
        store(&sm.flight, Coast, Rel); g_conf &= ~option(Parachute_Deployed); /* older checkpoint */
      } else assert(current() == Coast && vel > 0.0f && !co2_highs); /* reset while still climbing */
      down = true; store_ready = !unready; reset_alt = alt;
    }
    if (down) {
      if (t < resume_t) continue; /* FC is down: no samples, no pulses */
      down = false; resume_vel = vel;
      assert(current() == Coast && vel < 0.0f && alt < apogee); /* apogee passed while down */
      admitted = watchdog_reset_and_resume();
      if (checked) watchdog_resume_checked((uint32_t)((resume_t - reset_t) * 1000.0f));
      if (journaled) assert(current() == Descent && (g_conf & option(Parachute_Deployed)));
      highs_at_resume = co2_highs;
    }
    for (unsigned i = 0; i < 20U; ++i) fc_runtime_tick();
    sv[sm.idx].alt = alt; sv[sm.idx].vel = vel; meas.baro.alt = alt;
    if (checked && actual_resume_unverified() && !(step & 1U)) {
      /* Specific force: thrust, or a chute's drag holding the descent rate,
       * else free fall (no drag in this model). */
      const bool held = (g_conf & option(Parachute_Deployed)) && vel <= -25.0f;
      const float f[3] = { 0.0f, 0.0f, bench ? g : (t < 3.5f ? 50.0f + g : held ? g : 0.0f) };
      actual_resume_baro(sim_ms, bench ? reset_alt : alt, f);
    }
    if (skip_ms) { skip_ms = skip_ms > 20U ? skip_ms - 20U : 0U; continue; }
    const unsigned before = co2_highs;
    evaluate_rocket_state(g_conf, dt);
    if (co2_highs != before && drogue_t < 0.0f) drogue_t = t;
    if (current() >= Landed && reached < Landed) landed_alt = alt;
    if (current() > reached) reached = current();
  }
  printf("%s: admitted=%u apogee=%.0f resume_vel=%.1f reached=%u drogue_highs=%u@%.2fs main_highs=%u landed@%.1f store_ready=%u check=%u\n",
         argv[1], admitted, apogee, resume_vel, (unsigned)reached, co2_highs, drogue_t, reef_highs, landed_alt,
         store_ready, (unsigned)g_fc_watchdog_resume_check); fflush(stdout);
  if (bench) {
    /* Refused: the evaluation stopped, nothing fired after the resume. */
    assert(g_fc_watchdog_resume_rejected && g_fc_watchdog_resume_check == RESUME_CHECK_IMU_REST);
    assert(co2_highs == 0U && reef_highs == 0U && !fc_recovery_flight_is_admitted() && discards == 1U);
    return 0;
  }
  /* The FSM waited for the check: a window of at least 600 ms after the resume. */
  if (checked) assert(g_fc_watchdog_resume_check == RESUME_CHECK_MATCH && !g_fc_watchdog_resume_rejected &&
                      drogue_t >= resume_t + 0.6f);
  assert(admitted && fc_recovery_flight_is_admitted());
  if (journaled) assert(co2_highs == 1U && highs_at_resume == 1U && drogue_t < reset_t); /* no second drogue */
  else assert(co2_highs == 1U && drogue_t >= resume_t); /* drogue exactly once, after the resume */
  assert(reef_highs == 1U && journal == 3U);
  assert(reached >= Landed && landed_alt == 0.0f);
  return 0;
}
'''


def build_fsm(out):
    v = vigilant_fixture
    evaluation = (ROOT / 'Core/Src/estimator_thread.c').read_text()
    fcapi = (ROOT / 'Core/Inc/fcapi.h').read_text()
    types = (ROOT / 'Core/Inc/fcstructs.h').read_text()
    enum = types[types.index('typedef enum flight_message : fu32 {'):types.index('} fc_msg;') + len('} fc_msg;')]
    enum = enum.replace('flight_message : fu32', 'flight_message').replace('UINT_FAST32_MAX', 'UINT32_MAX')
    stub = v.STUB
    for line in FSM_STUB_DROP:
        assert line in stub, line
        stub = stub.replace(line + '\n', '')
    a = stub.index('static void deployment_pulse_start(bool reef, bool manual) {')
    b = stub.index('\n}\n', a) + 3
    stub = stub[:a] + stub[b:]
    stub = stub.replace('/*ACTUAL_ENUM*/', enum).replace('#define BOARD_WATCHDOG_ENABLE 0',
                                                       '#define BOARD_WATCHDOG_ENABLE 0\n' + FSM_OWNER_STUB)
    owner_pulse = actual('fc_recovery_owner.c', 'deployment_pulse.c',
                         drop=('extern atomic_uint_fast32_t g_conf;',))
    fsm = evaluation[evaluation.index('/* FSM helpers */'):evaluation.index('/* FSM */')]
    pyro = v.extract(fcapi, 'static inline bool release_parachute(') + '\n' + \
        v.extract(fcapi, 'static inline bool expand_parachute(')
    recovery = (ROOT / 'Core/Src/fc_watchdog_recovery.c').read_text()
    a = recovery.index('    if (actions & 1U) g_conf |= option(Parachute_Deployed);')
    b = recovery.index('    if ((actions & 2U) && current() < Reefing) sm.flight = Reefing;\n', a)
    replay = recovery[a:b + len('    if ((actions & 2U) && current() < Reefing) sm.flight = Reefing;\n')]
    assert replay.count('\n') <= 6, replay
    glue = '\n'.join(v.extract(recovery, sig) for sig in (
        'static void resume_check_arm(', 'static void resume_decided(',
        'bool fc_watchdog_resume_unverified(', 'void fc_watchdog_resume_baro(', 'bool fc_watchdog_resume_poll('))
    glue = 'static ' + glue.replace('\nbool fc_watchdog_resume_unverified', '\nstatic bool fc_watchdog_resume_unverified') \
        .replace('\nvoid fc_watchdog_resume_baro', '\nstatic void fc_watchdog_resume_baro') \
        .replace('\nbool fc_watchdog_resume_poll', '\nstatic bool fc_watchdog_resume_poll')
    glue = glue.replace('static static', 'static')
    evaluate = v.extract(evaluation, 'void evaluate_rocket_state(').replace('#if BOARD_WATCHDOG_ENABLE', '#if 1')
    assert evaluate.count('#if 1') == 1  # the resume hold (publish: is unconditional)
    src = stub + '#include "resume_check.h"\n' + owner_pulse + '\n' + pyro + '\n' + fsm + \
        FSM_MAIN.replace('/*ACTUAL_RESUME_GLUE*/', glue).replace('/*ACTUAL_EVALUATE*/', evaluate) \
        .replace('/*ACTUAL_JOURNAL_REPLAY*/', replay)
    (out / 'probe.c').write_text(src)
    return out / 'probe.c'


class ResumeWithoutStoreTests(unittest.TestCase):
    def test_owner_resume_ignores_store_but_not_explicit_holds(self):
        main = owner_fixture.MAIN.replace(' if(!strcmp(argv[1],"store_unready")){',
                                          OWNER_CASES + ' if(!strcmp(argv[1],"store_unready")){', 1)
        self.assertNotEqual(main, owner_fixture.MAIN)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            c = p / 'owner.c'
            c.write_text(owner_fixture.STUB + FLIP_STUB + actual('fc_recovery_owner.c', 'deployment_pulse.c') + main)
            exe = p / 'owner'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-I', str(ROOT / 'Core/Inc'), str(c), '-o', str(exe)], check=True)
            cases = ['resume_store_ready', 'resume_store_unready'] + \
                [f'hold_{h}_{s}' for h in HOLDS for s in ('ready', 'unready')]
            for case in cases:
                with self.subTest(case=case):
                    r = subprocess.run([str(exe), case], capture_output=True, text=True, timeout=30)
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_commissioning_marker_old_behaviour_is_one_define(self):
        main = owner_fixture.MAIN.replace(' if(!strcmp(argv[1],"store_unready")){',
                                          OWNER_CASES + FLIP_CASES + ' if(!strcmp(argv[1],"store_unready")){', 1)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            c = p / 'old.c'
            c.write_text(owner_fixture.STUB + FLIP_STUB + actual('fc_recovery_owner.c', 'deployment_pulse.c') + main)
            exe = p / 'old'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-DFC_COMMISSIONING_MARKER_BLOCKS_RESUME=1', '-I', str(ROOT / 'Core/Inc'), str(c),
                            '-o', str(exe)], check=True)
            for case in ['old_marker_damaged', 'flip_marker_healthy', 'resume_store_unready']:
                with self.subTest(case=case):
                    r = subprocess.run([str(exe), case], capture_output=True, text=True, timeout=30)
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_commissioning_marker_damaged_store_does_not_refuse_by_default(self):
        main = owner_fixture.MAIN.replace(' if(!strcmp(argv[1],"store_unready")){',
                                          OWNER_CASES + FLIP_CASES + ' if(!strcmp(argv[1],"store_unready")){', 1)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            c = p / 'flip.c'
            c.write_text(owner_fixture.STUB + FLIP_STUB + actual('fc_recovery_owner.c', 'deployment_pulse.c') + main)
            exe = p / 'flip'
            subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=address,undefined',
                            '-I', str(ROOT / 'Core/Inc'), str(c),
                            '-o', str(exe)], check=True)
            cases = ['flip_marker_damaged', 'flip_marker_healthy', 'flip_stop_damaged', 'flip_marker_after_runtime',
                     'resume_store_unready'] + [f'hold_{h}_{s}' for h in HOLDS
                                                for s in ('ready', 'unready')]
            for case in cases:
                with self.subTest(case=case):
                    r = subprocess.run([str(exe), case], capture_output=True, text=True, timeout=30)
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_resume_in_coast_after_apogee_fires_drogue_once(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            exe = out / 'probe'
            subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                            '-Wno-unused-parameter', '-fsanitize=address,undefined', '-I', str(ROOT / 'Core/Inc'),
                            str(build_fsm(out)), str(ROOT / 'Core/Src/resume_check.c'), '-o', str(exe), '-lm'],
                           check=True)
            for case in ['store_ready', 'store_unready', 'store_unready_journaled', 'checked', 'checked_bench']:
                with self.subTest(case=case):
                    r = subprocess.run([str(exe), case], capture_output=True, text=True, timeout=60)
                    print(r.stdout.strip())
                    self.assertEqual(r.returncode, 0, r.stdout + r.stderr)


if __name__ == '__main__':
    unittest.main()
