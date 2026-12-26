from pathlib import Path
import subprocess
import tempfile
import unittest
ROOT = Path(__file__).resolve().parents[1]

class WatchdogRecoveryTests(unittest.TestCase):
    def test_faults_and_resume_each_flight_phase(self):
        source = (ROOT/'Core/Src/fc_watchdog_recovery.c').read_text()
        source = source.replace('g_pfnVectors, (uint32_t)((uintptr_t)__data_source_end - (uintptr_t)g_pfnVectors)', 'test_image, sizeof(test_image)')
        source = source.replace('section(".fc_watchdog_retained"), ', '')
        source = '\n'.join(line for line in source.splitlines() if not line.startswith('#include'))
        a=source.index('bool fc_watchdog_hold_for_operator_reset(void)')
        b=source.index('static bool action_history_ready',a)
        stop=source[a:b]
        stop=stop.replace('    retained.stop_seal = OPERATOR_STOP_SEAL;', '    test_crash_point(1);\n    retained.stop_seal = OPERATOR_STOP_SEAL;')
        stop=stop.replace('    __DSB();', '    __DSB(); test_crash_point(2);')
        stop=stop.replace('    if (retained.stop_seal != OPERATOR_STOP_SEAL)', '    if (corrupt_stop_store) retained.stop_seal = 0U;\n    if (retained.stop_seal != OPERATOR_STOP_SEAL)')
        stop=stop.replace('    retained.flight[0].seal = 0U;', '    retained.flight[0].seal = 0U; test_crash_point(3);')
        source=source[:a]+stop+source[b:]
        source=source.replace('    r->crc = flight_crc(r);', '    r->crc = flight_crc(r);\n    test_stop_after_crc();')

        stub = r'''
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <assert.h>
#include <setjmp.h>
#define BOARD_WATCHDOG_ENABLE 1
#define RECORD_TEST 1
#define STATE_HISTORY 8
#define Time_Users 6
#define Global_States 16
#define Armed 2
#define Launch 3
#define Coast 5
#define Descent 7
#define Landed 9
#define Reefing 8
#define Recovery 10
#define Launch_Requested 1U
#define CO2_Asserted 2U
#define REEF_Asserted 4U
#define Ascent_KF_Staged 8U
#define Using_Ascent_KF 16U
#define GPS_Available 128U
#define Parachute_Deployed 32U
#define Parachute_Expanded 64U
#define option(x) (x)
#define current() (sm.flight)
#define RCC_RSR_IWDGRSTF 1U
#define RCC_RSR_BORRSTF 2U
#define PWR_DBPCR_DBP 1U
#define RCC_APB3ENR_RTCAPBEN 1U
#define RCC_BDCR_LSION 1U
#define RCC_BDCR_LSIRDY 2U
#define RCC_BDCR_RTCSEL 12U
#define RCC_BDCR_RTCSEL_1 8U
#define RCC_BDCR_RTCEN 16U
#define RTC_ICSR_BIN 3U
#define RTC_ICSR_BIN_0 1U
#define RTC_ICSR_INIT 4U
#define RTC_ICSR_INITF 8U
#define RTC_PRER_PREDIV_A_Pos 16
#define RTC_CR_BYPSHAD 1U
static struct {uint32_t DBPCR;} pwr;
static struct {uint32_t APB3ENR,BDCR;} rcc;
static struct {uint32_t ICSR,PRER,WPR,CR,SSR;} rtc;
#define PWR (&pwr)
#define RCC (&rcc)
#define RTC (&rtc)
static uint8_t test_image[]={1,2,3,4,5};
typedef unsigned UINT;
typedef struct {unsigned dummy;} TX_THREAD;
#define TX_SUCCESS 0
static TX_THREAD checkpoint_thread;
static unsigned threshold=7, threshold_guards;
static TX_THREAD *tx_thread_identify(void) {return &checkpoint_thread;}
static UINT tx_thread_preemption_change(TX_THREAD *thread, UINT requested, UINT *previous) {
 assert(thread==&checkpoint_thread);
 *previous=threshold;
 if (requested==0) {assert(threshold==7);threshold_guards++;}
 else assert(threshold==0 && requested==7);
 threshold=requested;return TX_SUCCESS;
}
static uint32_t mask, now, frozen, bindings;
static void __NOP(void) {if (!frozen) rtc.SSR--; rtc.ICSR |= RTC_ICSR_INITF;}
static void __DMB(void) {}
static void __DSB(void) {}
static bool fc_recovery_inhibits_pyro(void){return false;}
/* The owner's admission: a station Launch (or its resume), never an operator
 * Kalman start (HITL) or another internal launch. */
static bool admitted, eval_stopped;
static bool fc_recovery_flight_is_admitted(void){return admitted;}
extern volatile uint32_t g_fc_watchdog_resume_rejected;
/* A refusal is decided under PRIMASK, rejected set before the stop. */
static void fc_recovery_request_eval_stop(void){assert(mask&&g_fc_watchdog_resume_rejected);eval_stopped=true;admitted=false;}
#define STATE_HISTORY_MASK (STATE_HISTORY-1)
typedef struct {float alt, vel;} kf_svec;
static kf_svec sv[STATE_HISTORY];
static jmp_buf crash_point;
static unsigned failpoint;
static bool inject_stop_after_crc,corrupt_stop_store;
static void test_stop_after_crc(void);
static void test_crash_point(unsigned point){if(failpoint==point)longjmp(crash_point,1);}
static uint32_t __get_PRIMASK(void) {return mask;}
static void __disable_irq(void) {mask=1;}
static void __set_PRIMASK(uint32_t v) {mask=v;}
static uint32_t now_ms(void) {return now;}
static uint32_t g_conf,local_time[Time_Users];
static struct {uint32_t flight,idx,global_state,confidence;} sm;
static unsigned admission_seeds;
extern volatile uint32_t g_fc_watchdog_resumed;
static bool fc_recovery_restore_admitted_flight(void) {
 assert(g_fc_watchdog_resumed && sm.flight>=Armed && sm.flight<=Recovery);
 assert(g_conf & Launch_Requested);++admission_seeds;return true;
}
static float states[8], covariance[6], baro[3], statistics[2];
typedef struct {void *data; uint32_t size;} fc_resume_region;
#define R(x) {(void*)&(x),sizeof(x)}
const fc_resume_region fc_resume_evaluation[]={R(sm),R(states),R(statistics),{NULL,0}};
const fc_resume_region fc_resume_kalman[]={R(covariance),{NULL,0}};
const fc_resume_region fc_resume_recovery[]={R(g_conf),R(local_time),{NULL,0}};
const fc_resume_region fc_resume_barometer[]={{baro,sizeof(baro)},{NULL,0}};
static void kalman_resume_bindings(bool ascent) {bindings=ascent?1:2;}
'''
        main = r'''
static void test_stop_after_crc(void) {
 if(inject_stop_after_crc){inject_stop_after_crc=false;unsigned old=mask;mask=1;fc_watchdog_hold_for_operator_reset();mask=old;}
}
static void reset_runtime(void) {
 admission_seeds=0;mask=0;failpoint=0;inject_stop_after_crc=false;corrupt_stop_store=false;now=25;g_conf=0;memset(&sm,0,sizeof(sm));
 memset(states,0,sizeof(states));memset(covariance,0,sizeof(covariance));
 memset(baro,0,sizeof(baro));memset(local_time,0,sizeof(local_time));
 image_id=actions=next_slot=sequence=action_slot=action_sequence=0;
 admitted=true;eval_stopped=false;memset(sv,0,sizeof sv);
 clock_ready=false;g_fc_watchdog_resumed=g_fc_watchdog_resume_rejected=0;
}
static void cold_boot(void) {
 reset_runtime(); frozen=0; rcc.BDCR=RCC_BDCR_LSIRDY|RCC_BDCR_RTCSEL_1;
 rtc.ICSR=RTC_ICSR_BIN_0;rtc.PRER=31U<<16;rtc.SSR=500000;
 fc_watchdog_recovery_boot(RCC_RSR_BORRSTF);
 assert(clock_ready && !g_fc_watchdog_resumed && fc_watchdog_can_actuate());
}
static void flight(unsigned phase) {
 g_conf=Launch_Requested | GPS_Available | (phase<Descent?Using_Ascent_KF:0);
 sm.flight=phase;sm.idx=5;sm.global_state=9;sm.confidence=77;
 baro[0]=101000;baro[1]=123;baro[2]=120;
 states[0]=321.5f;covariance[0]=0.125f;now=1000;local_time[0]=200;
 fc_watchdog_checkpoint();assert(!mask && g_fc_watchdog_checkpoints && threshold==7 && threshold_guards);
}
int main(void) {
 for(unsigned phase=Armed;phase<=Recovery;phase++) {
  cold_boot();flight(phase);rtc.SSR-=16000;
  reset_runtime();fc_watchdog_recovery_boot(RCC_RSR_IWDGRSTF);
  assert(g_fc_watchdog_resumed && !g_fc_watchdog_resume_rejected);
  assert(sm.flight==phase && sm.idx==5 && sm.global_state==9 && sm.confidence==0);
  assert(!(g_conf & GPS_Available));
  assert(states[0]==321.5f && covariance[0]==0.125f && baro[0]==101000);
  assert((uint32_t)(now-local_time[0])==16801); /* RTC init advances one tick */
  assert(bindings==(phase<Descent?1:2));
  assert(!(g_conf & (CO2_Asserted|REEF_Asserted|Ascent_KF_Staged)));
 }
 /* Crash before the first Stop store is pre-admission; after the first
  * completed retained store or either partial invalidation old flight is denied. */
 for(unsigned point=1;point<=3;point++) {
  cold_boot();flight(4);flight(4);failpoint=point;
  if(setjmp(crash_point)==0){mask=1;fc_watchdog_hold_for_operator_reset();assert(0);}
  failpoint=0;reset_runtime();fc_watchdog_recovery_boot(1);
  if(point==1)assert(g_fc_watchdog_resumed);else assert(!g_fc_watchdog_resumed&&!fc_watchdog_can_actuate());
 }
 /* An injected failed retained-store readback reports failure before changing
  * either checkpoint seal. The owner/transport fixtures prove no NVM follows. */
 cold_boot();flight(4);uint32_t before0=retained.flight[0].seal,before1=retained.flight[1].seal;
 corrupt_stop_store=true;mask=1;assert(!fc_watchdog_hold_for_operator_reset());mask=0;
 assert(retained.flight[0].seal==before0&&retained.flight[1].seal==before1);
 corrupt_stop_store=false;
 /* A writer finishing CRC after Stop cannot republish an old flight seal. */
 cold_boot();flight(4);unsigned old_count=g_fc_watchdog_checkpoints;
 inject_stop_after_crc=true;fc_watchdog_checkpoint();
 assert(g_fc_watchdog_checkpoints==old_count&&retained.stop_seal!=0U);
 assert(!retained.flight[0].seal&&!retained.flight[1].seal);
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 /* Unknown/corrupt Stop seal and old layout's leading record magic fail closed. */
 cold_boot();flight(4);retained.stop_seal=0xdeadbeef;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 cold_boot();flight(4);retained.stop_seal=RECORD_SEAL;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 /* Verified Startup leaves the seal armed. Only a new authorized flight
  * appends a newer zero action mask; old fired evidence stays in the other slot. */
 cold_boot();flight(4);assert(fc_watchdog_record_deployment(false,false));
 unsigned old_slot=action_slot^1U;action_record old_action=retained.action[old_slot];
 mask=1;fc_watchdog_hold_for_operator_reset();mask=0;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 assert(retained.stop_seal!=0U&&action_valid(&retained.action[old_slot]));
 assert(fc_watchdog_startup_reset_ready()); /* owner must separately prove NVM/safe Startup */
 assert(retained.stop_seal!=0U); /* Startup itself never rearms */
 mask=1;assert(fc_watchdog_begin_new_flight());mask=0;
 assert(retained.stop_seal==0U&&action_sequence==old_action.sequence+1U);
 assert(memcmp(&old_action,&retained.action[old_slot],sizeof old_action)==0);
 flight(Armed);reset_runtime();fc_watchdog_recovery_boot(1);
 assert(g_fc_watchdog_resumed&&sm.flight==Armed&&!(g_conf&Parachute_Deployed));
 /* Interrupted new checkpoint cannot displace the last committed record. */
 cold_boot();flight(3);flight(4);retained.flight[1].seal=0;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(sm.flight==3 && g_fc_watchdog_resumed);
 /* Deployment journal is newer than an estimator record: no repeat pulse. */
 cold_boot();flight(4);fc_watchdog_record_deployment(false,false);
 reset_runtime();fc_watchdog_recovery_boot(1);
 assert(sm.flight==Descent && (g_conf & Parachute_Deployed) && !(g_conf & CO2_Asserted));
 fc_watchdog_record_deployment(true,false);reset_runtime();fc_watchdog_recovery_boot(1);
 assert(sm.flight==Reefing && (g_conf & Parachute_Expanded));
 /* Corrupt journal must not fall back to pre-deployment history. */
 cold_boot();flight(4);fc_watchdog_record_deployment(false,false);
 retained.action[action_slot^1U].crc^=1;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 assert(!fc_watchdog_startup_reset_ready());
 /* Wrong firmware / corrupt payload / missing record / stale record all inhibit. */
 cold_boot();flight(4);test_image[0]^=1;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 cold_boot();flight(4);retained.flight[0].payload[0]^=1;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 cold_boot();reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 cold_boot();flight(4);rtc.SSR-=60001;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 /* Even a valid CRC cannot legitimize an invalid phase or NaN estimator. */
 cold_boot();flight(20);reset_runtime();fc_watchdog_recovery_boot(1);
 assert(!fc_watchdog_can_actuate() && sm.flight==0);
 cold_boot();flight(4);uint32_t nan=0x7fc00000;memcpy(states,&nan,4);
 fc_watchdog_checkpoint();retained.flight[0].seal=0;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(!fc_watchdog_can_actuate());
 /* A BOR/power reset cannot resume stale in-flight state. */
 cold_boot();flight(4);reset_runtime();fc_watchdog_recovery_boot(1|2);
 assert(!g_fc_watchdog_resumed && sm.flight==0);
 /* Counter wrap keeps elapsed timer age; bounded clock failure inhibits. */
 cold_boot();rtc.SSR=10;flight(4);rtc.SSR=UINT32_MAX-19;
 reset_runtime();fc_watchdog_recovery_boot(1);assert(g_fc_watchdog_resumed && g_fc_watchdog_resume_gap_ms==31);
 cold_boot();frozen=1;reset_runtime();fc_watchdog_recovery_boot(1);
 assert(!fc_watchdog_can_actuate());
 /* A rejected resume blocks automatic pyro and checkpoints, but the
  * operator's manual deploy is journaled after the newest prior record. */
 cold_boot();flight(4);assert(fc_watchdog_record_deployment(false,false));
 uint32_t prior=retained.action[action_slot^1U].sequence;rtc.SSR-=60001;
 reset_runtime();fc_watchdog_recovery_boot(1);
 assert(g_fc_watchdog_resume_rejected&&!fc_watchdog_can_actuate()&&fc_watchdog_can_actuate_manual());
 assert(!fc_watchdog_record_deployment(true,false));
 assert(fc_watchdog_record_deployment(true,true));
 {unsigned latest;assert(action_history_ready(&latest));
  assert(retained.action[latest].sequence==prior+1U&&retained.action[latest].actions==3U);}
 assert(fc_watchdog_record_deployment(false,true));
 {unsigned latest;assert(action_history_ready(&latest)&&retained.action[latest].sequence==prior+2U);}
 unsigned before=g_fc_watchdog_checkpoints;fc_watchdog_checkpoint();assert(g_fc_watchdog_checkpoints==before);
 /* After Stop the operator's emergency Deploy/Expand still records and fires;
  * automatic deployments stay refused. */
 mask=1;assert(fc_watchdog_hold_for_operator_reset());mask=0;
 assert(!fc_watchdog_can_actuate_manual()&&!fc_watchdog_record_deployment(false,false));
 assert(fc_watchdog_record_deployment(false,true));
 cold_boot();flight(4);mask=1;fc_watchdog_hold_for_operator_reset();mask=0;
 reset_runtime();fc_watchdog_recovery_boot(1);
 assert(!fc_watchdog_can_actuate_manual()&&!fc_watchdog_record_deployment(false,false));
 assert(fc_watchdog_record_deployment(false,true));
 /* An operator Kalman start (HITL eval at a simulated Coast, 2 km) is not an
  * admitted flight: it writes no checkpoint in any build, so an IWDG reset
  * right after it resumes nothing and nothing fires on the bench. */
 cold_boot();admitted=false;
 g_conf=Launch_Requested|Using_Ascent_KF;sm.flight=Coast;sm.idx=5;sv[4].alt=2000.0f;sv[4].vel=60.0f;
 now=1000;{unsigned n=g_fc_watchdog_checkpoints;fc_watchdog_checkpoint();assert(g_fc_watchdog_checkpoints==n);}
 rtc.SSR-=16000;reset_runtime();fc_watchdog_recovery_boot(RCC_RSR_IWDGRSTF);
 assert(!g_fc_watchdog_resumed&&!fc_watchdog_can_actuate());
 /* A resume is checked against the live barometer before anything acts:
  * no checkpoint while it is pending; a bench reading (the restored 2 km
  * Coast state against a still FC) is a rejected resume and stops the
  * evaluation; a matching window lets the flight go on. */
 for(unsigned matching=0;matching<2;matching++){
  cold_boot();sv[4].alt=2000.0f;sv[4].vel=60.0f;flight(Coast);
  /* sv[] is restored with the kalman region in the firmware. */
  rtc.SSR-=500;reset_runtime();sv[4].alt=2000.0f;sv[4].vel=60.0f;
  now=100;fc_watchdog_recovery_boot(RCC_RSR_IWDGRSTF);
  assert(g_fc_watchdog_resumed&&fc_watchdog_resume_unverified());
  assert(g_fc_watchdog_resume_check==RESUME_CHECK_PENDING);
  {unsigned n=g_fc_watchdog_checkpoints;fc_watchdog_checkpoint();assert(g_fc_watchdog_checkpoints==n);}
  assert(fc_watchdog_resume_poll(150));
  for(unsigned i=0;i<25;i++){
   const float t=1.0f+0.04f*(float)i;   /* s since the checkpoint: gap 0.5 + 0.5 */
   const float h=matching?2000.0f+60.0f*t-4.903f*t*t:0.0f;
   const float a[3]={0.0f,matching?0.3f*(float)i:0.0f,matching?2.0f:9.81f};
   fc_watchdog_resume_baro(600U+40U*i,h,a);
  }
  assert(!fc_watchdog_resume_unverified()&&!fc_watchdog_resume_poll(2000));
  if(matching){
   assert(g_fc_watchdog_resume_check==RESUME_CHECK_MATCH&&!g_fc_watchdog_resume_rejected);
   assert(fc_watchdog_can_actuate()&&!eval_stopped);
   unsigned n=g_fc_watchdog_checkpoints;fc_watchdog_checkpoint();assert(g_fc_watchdog_checkpoints==n+1U);
  }else{
   assert(g_fc_watchdog_resume_check==RESUME_CHECK_LOW);
   assert(g_fc_watchdog_resume_rejected&&!fc_watchdog_can_actuate()&&eval_stopped);
   assert(fc_watchdog_can_actuate_manual());
   unsigned n=g_fc_watchdog_checkpoints;fc_watchdog_checkpoint();assert(g_fc_watchdog_checkpoints==n);
   /* The refusal is final: a second watchdog reset within the 60 s finds
    * no checkpoint and does not resume the flight to check it again. */
   rtc.SSR-=500;reset_runtime();now=100;fc_watchdog_recovery_boot(RCC_RSR_IWDGRSTF);
   assert(!g_fc_watchdog_resumed&&!fc_watchdog_resume_unverified()&&!fc_watchdog_can_actuate());
  }
 }
 /* No window within the timeout is a rejected resume too. */
 cold_boot();flight(Coast);
 rtc.SSR-=500;reset_runtime();now=100;fc_watchdog_recovery_boot(RCC_RSR_IWDGRSTF);
 assert(fc_watchdog_resume_poll(200)&&fc_watchdog_resume_poll(3199)&&!fc_watchdog_resume_poll(3200));
 assert(g_fc_watchdog_resume_check==RESUME_CHECK_NO_BARO&&g_fc_watchdog_resume_rejected&&eval_stopped);
 rtc.SSR-=500;reset_runtime();now=100;fc_watchdog_recovery_boot(RCC_RSR_IWDGRSTF);
 assert(!g_fc_watchdog_resumed&&!fc_watchdog_can_actuate());
}
'''
        import re
        main = re.sub(r'(fc_watchdog_recovery_boot\([^;]+;)', r'\1assert(admission_seeds == (g_fc_watchdog_resumed ? 1U : 0U));', main)
        check = (ROOT/'Core/Src/resume_check.c').read_text()
        check = '\n'.join(line for line in check.splitlines() if not line.startswith('#include'))
        stub = stub + '#include <math.h>\n#include "resume_check.h"\n' + check
        source = source.replace('bool fc_watchdog_resume_unverified(void)', 'static bool fc_watchdog_resume_unverified(void)')
        source = source.replace('void fc_watchdog_resume_baro(uint32_t', 'static void fc_watchdog_resume_baro(uint32_t')
        source = source.replace('bool fc_watchdog_resume_poll(uint32_t', 'static bool fc_watchdog_resume_poll(uint32_t')
        with tempfile.TemporaryDirectory() as directory:
            exe = str(Path(directory)/'recovery')
            subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',exe,'-lm'],input=stub+source+main,text=True,check=True)
            subprocess.run([exe],check=True,timeout=10)

    def test_boot_and_resume_do_not_replay_startup_or_ignition(self):
        source=(ROOT/'Core/Src/sensor_thread.c').read_text()
        entry=source[source.index('void sensor_thread_entry'):]
        self.assertIn('if (!g_fc_watchdog_resumed && fc_watchdog_can_actuate())',entry)
        recovery=(ROOT/'Core/Src/control_thread.c').read_text()
        self.assertIn('baro_conf.rezero = 0; /* retain the launch pressure',recovery)
        pulse=(ROOT/'Core/Src/deployment_pulse.c').read_text()
        self.assertLess(pulse.index('fc_watchdog_record_deployment'),pulse.index('reef_high()'))
        self.assertLess(pulse.index('fc_watchdog_record_deployment'),pulse.index('co2_high()'))
        for name in ['STM32H523xx_FLASH.ld','STM32H523xx_RAM.ld']:
            text=(ROOT/name).read_text()
            self.assertIn('.fc_watchdog_retained (NOLOAD)',text)
            self.assertIn('__fc_watchdog_retained_start = .;',text)
            self.assertIn('__fc_watchdog_retained_end = .;',text)
            self.assertGreater(text.index('.fc_watchdog_retained'),text.index('_ebss ='))
        self.assertNotIn('board_watchdog_progress',pulse)
    def test_fsm_waits_for_an_entire_fresh_history_after_reset(self):
        source=(ROOT/'Core/Src/estimator_thread.c').read_text()
        function=source[source.index('void evaluate_rocket_state'):source.index('static inline void enter_flight_mode')]
        stub=r'''
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#define BOARD_WATCHDOG_ENABLE 1
#define NDEBUG 1
#define STATE_HISTORY 8
#define Vigilant_Mode 1
#define BOARD_WATCHDOG_SAFETY 4
#define option(x) (x)
typedef uint32_t fu32;
typedef enum {Armed,Launch,Ascent,Coast,Apogee,Descent,Reefing,Landed,Recovery} state;
static unsigned g_fc_watchdog_resumed=1,decisions,published,checkpoints,progress;
static unsigned g_fc_cold_resumed,g_fc_cold_main_now;
/* The resume's live-sensor check (fc_watchdog_recovery.c): pending for
 * `pending` more polls; a rejected resume stays held. */
static unsigned g_fc_watchdog_resume_rejected,pending,polls;
static uint32_t now_ms(void) {return 0;}
static bool fc_watchdog_resume_poll(uint32_t t) {(void)t;polls++;if(!pending)return false;pending--;return true;}
static state current(void) {return Armed;}
#define DECISION(name) static void name(fu32 c) {(void)c;decisions++;}
DECISION(detect_boost) DECISION(detect_ascent) DECISION(detect_coast)
DECISION(detect_apogee) DECISION(detect_descent) DECISION(detect_reefing)
DECISION(detect_landed) DECISION(announce_recovery) DECISION(report_lowpass_gps)
static void log_metric(const char *s,int v,int b) {(void)s;(void)v;(void)b;}
static void vigilant_watchdog(fu32 c,state s,float dt) {(void)c;(void)s;(void)dt;}
/* The break-up detector is covered by test_rud_detect.py. */
static void watch_for_breakup(fu32 c,state s) {(void)c;(void)s;}
static void watch_velocity(fu32 c,float dt) {(void)c;(void)dt;}
static int ekf_velocity_trusted(void) {return 1;}
static int apogee_source_trusted(void) {return 1;}
static void propel_kalman_state(fu32 c) {(void)c;published++;}
static void fc_watchdog_checkpoint(void) {checkpoints++;}
static void board_watchdog_progress(unsigned m) {assert(m==4);progress++;}
/* A cold resume's immediate main (cold_ref.h): never set here. */
static bool release_parachute(bool f,bool m) {(void)f;(void)m;assert(0);return false;}
static bool expand_parachute(bool f,bool m) {(void)f;(void)m;assert(0);return false;}
static void flight_advance(state s) {(void)s;assert(0);}
#define id "test"
'''
        main=r'''
int main(void) {
 for(unsigned i=0;i<STATE_HISTORY;i++) {
  evaluate_rocket_state(0,0.04f);
  assert(decisions==0 && published==i+1 && progress==i+1);
 }
 /* Until the resume matched the live barometer the FSM stays held. */
 pending=3;
 for(unsigned i=0;i<3;i++){evaluate_rocket_state(0,0.04f);assert(decisions==0);}
 evaluate_rocket_state(0,0.04f);
 assert(decisions==1 && published==12 && checkpoints==12);
 g_fc_watchdog_resumed=0;evaluate_rocket_state(0,0.04f);
 assert(decisions==2); /* a normal startup has no recovery gate */
 /* A rejected resume never reaches the FSM again. */
 g_fc_watchdog_resumed=1;g_fc_watchdog_resume_rejected=1;
 for(unsigned i=0;i<20;i++)evaluate_rocket_state(0,0.04f);
 assert(decisions==2);
}
'''
        with tempfile.TemporaryDirectory() as directory:
            exe=str(Path(directory)/'fresh-history')
            subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-x','c','-','-o',exe],input=stub+function+main,text=True,check=True)
            subprocess.run([exe],check=True,timeout=5)
    def test_retained_region_is_writable_and_noncacheable(self):
        source=(ROOT/'Core/Src/main.c').read_text()
        function=source[source.index('void MPU_Config(void)\n{'):]
        function=function[:function.index('\n}')+2]
        function='\n'.join(line for line in function.splitlines() if 'extern const uint8_t __fc_watchdog_retained_start' not in line)
        function=function.replace('__fc_watchdog_retained_start','retained_test').replace('__fc_watchdog_retained_end','(retained_test + sizeof(retained_test))')
        stub=r'''
#include <stdint.h>
#include <assert.h>
#include <string.h>
#define MPU_REGION_ENABLE 1
#define MPU_REGION_NUMBER0 0
#define MPU_REGION_NUMBER1 1
#define MPU_REGION_NUMBER2 2
#define MPU_REGION_NUMBER3 3
#define BOARD_PERSIST_BASE 0x0807C000u
#define BOARD_PERSIST_SIZE 0x00004000u
#define MPU_ATTRIBUTES_NUMBER0 0
#define MPU_ATTRIBUTES_NUMBER1 1
#define MPU_REGION_ALL_RO 0
#define MPU_REGION_ALL_RW 1
#define MPU_INSTRUCTION_ACCESS_DISABLE 1
#define MPU_ACCESS_NOT_SHAREABLE 0
#define MPU_NOT_CACHEABLE 9
#define INNER_OUTER(x) (x)
#define MPU_PRIVILEGED_DEFAULT 1
static _Alignas(32) uint8_t retained_test[4096];
typedef struct {unsigned Enable,Number;uintptr_t BaseAddress,LimitAddress;unsigned AttributesIndex,AccessPermission,DisableExec,IsShareable;} MPU_Region_InitTypeDef;
typedef struct {unsigned Number,Attributes;} MPU_Attributes_InitTypeDef;
static MPU_Region_InitTypeDef regions[4];
static unsigned configured,attributes[2],enabled;
static void HAL_MPU_Disable(void) {enabled=0;}
static void HAL_MPU_ConfigRegion(const MPU_Region_InitTypeDef *p) {regions[p->Number]=*p;configured++;}
static void HAL_MPU_ConfigMemoryAttributes(const MPU_Attributes_InitTypeDef *p) {attributes[p->Number]=p->Attributes;}
static void HAL_MPU_Enable(unsigned mode) {assert(mode==1);enabled=1;}
'''
        main=r'''
int main(void) {
 MPU_Config();assert(enabled);
 (void)retained_test;
#if BOARD_WATCHDOG_ENABLE
 assert(configured==4 && attributes[regions[2].AttributesIndex]==MPU_NOT_CACHEABLE);
 assert(regions[2].BaseAddress==(uintptr_t)retained_test);
 assert(regions[2].LimitAddress==(uintptr_t)retained_test+sizeof(retained_test)-1);
 assert(regions[2].AccessPermission==MPU_REGION_ALL_RW && regions[2].DisableExec);
#else
 assert(configured==3);
#endif
 /* The persistent store is non-cacheable so each read reaches the flash ECC check. */
 assert(regions[3].Enable && regions[3].BaseAddress==0x0807C000u && regions[3].LimitAddress==0x0807FFFFu);
 assert(attributes[regions[3].AttributesIndex]==MPU_NOT_CACHEABLE);
 assert(regions[3].AccessPermission==MPU_REGION_ALL_RW && regions[3].DisableExec);
}
'''
        with tempfile.TemporaryDirectory() as directory:
            for enabled in (0,1):
                exe=str(Path(directory)/('mpu'+str(enabled)))
                subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-DBOARD_WATCHDOG_ENABLE='+str(enabled),'-x','c','-','-o',exe],input=stub+function+main,text=True,check=True)
                subprocess.run([exe],check=True,timeout=5)


class CheckpointCapacityTests(unittest.TestCase):
    def test_checkpoint_payload_fits_and_the_simulator_checks_it(self):
        # Regions that overrun PAYLOAD_CAPACITY make payload_transfer return 0,
        # which silently refuses every resume (review 2026-12-26; about
        # 1,425 of 2,048 B after g_fc_cold_resumed). The boot records the
        # size, and the firmware simulation requires it within capacity.
        import json
        src = (ROOT / 'Core/Src/fc_watchdog_recovery.c').read_text()
        self.assertIn('#define PAYLOAD_CAPACITY 2048U', src)
        self.assertIn('if (r->size > PAYLOAD_CAPACITY - offset) return 0U;', src)
        boot = src[src.index('void fc_watchdog_recovery_boot('):]
        self.assertIn('const uint32_t size = payload_transfer(NULL, false);\n'
                      '    g_fc_watchdog_payload_bytes = size;', boot)
        board = json.loads((ROOT / 'sim/board.json').read_text())
        probes = {p['name']: p for p in board['execution']['memory_probes']}
        probe = probes['watchdog_checkpoint_bytes']
        self.assertEqual(probe['symbol'], 'g_fc_watchdog_payload_bytes')
        self.assertEqual((probe['minimum'], probe['maximum']), (1, 2048))
