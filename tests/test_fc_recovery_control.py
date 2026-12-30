"""Actual ThreadX owner hooks: no terminate until a lock-free safe-point."""
from pathlib import Path
import subprocess,tempfile,unittest
ROOT=Path(__file__).resolve().parents[1]
STUB=r'''
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>
#include <stdatomic.h>
#define TX_READY 0U
#define TX_SUSPENDED 1U
#define TX_COMPLETED 2U
#define TX_TERMINATED 3U
#define TX_QUEUE_SUSP 4U
#define TX_SLEEP 5U
#define TX_SUCCESS 0U
#define TX_OR 1U
#define IMU 0
#define Baro 1
#define Acq memory_order_acquire
#define Baro_Mask 1
#define Gyro_Mask 2
#define Accl_Mask 4
#define Invalid_Message UINT32_MAX
#define TELEMETRY_ENABLED 1
#define option(x) (x)
enum {Startup,Postinit,Armed,Launch};
enum {Eval_Abort_Flag=1U,Postinit_Requested=2U,Launch_Requested=4U,In_Aborted_State=8U,
Graceful_Reset=16U,Ascent_KF_Staged=32U,Defer_Baro_Fallback=64U,Using_Ascent_KF=128U,
Parachute_Deployed=256U,Parachute_Expanded=512U,CO2_Asserted=1024U,REEF_Asserted=2048U,
Manual_Biases=4096U,SD_Pipeline_Reset=8192U,Lost_GroundStation=16384U,G_Startup=0};
typedef unsigned UINT;
typedef struct {unsigned tx_thread_state;void *tx_thread_suspend_control_block;} TX_THREAD;
static TX_THREAD estimator_thread,control_thread;
static int seds_syscall,eval_stage,other_queue;
static uint32_t g_recovery_receive_loop_ready,g_last_network_flight_command_msg;
static struct {atomic_uint lock;}meas_locks[2];
static struct {uint32_t flight,global_state;int confidence,kf_deviations;}sm;
static struct {int rezero;}baro_conf;
/* _Atomic: clang (Apple's too) refuses atomic_load_explicit on a plain integer, GCC does not. */
static _Atomic uint32_t g_conf;
static uint32_t clock_samples[3]={11,22,33};
enum {FC_EST_IDLE,FC_EST_INIT,FC_EST_RUNNING,FC_EST_STOPPED=5};static uint8_t g_fc_est_phase;static uint32_t g_fc_est_cycles,g_fc_est_start;
static float calibration=123.5f;
static bool held=true,reset_ready=true;
static unsigned irq,events,resumes,terminates,resets,flushes,aborts;
#define load(p,o) atomic_load_explicit(p,o)
static uint32_t current(void){return sm.flight;}
static uint32_t __get_PRIMASK(void){return irq;}
static void __disable_irq(void){irq=1;}
static void __set_PRIMASK(uint32_t n){irq=n;}
/* This extracted controller fixture omits its IRQ-owning caller. */
static unsigned ota_reset_retire_calls;
static void fc_recovery_ota_reset_retire_locked(void){++ota_reset_retire_calls;}
static void __DMB(void){}
static bool fc_recovery_holds_sequence(void){return held;}
static bool fc_watchdog_startup_reset_ready(void){return reset_ready;}
static UINT tx_thread_suspend(TX_THREAD*t){assert(t==&estimator_thread);t->tx_thread_state=TX_SUSPENDED;return 0;}
static UINT tx_thread_resume(TX_THREAD*t){assert(t==&estimator_thread);++resumes;t->tx_thread_state=TX_READY;return 0;}
static UINT tx_thread_terminate(TX_THREAD*t){assert(t==&estimator_thread);++terminates;t->tx_thread_state=TX_TERMINATED;return 0;}
static UINT tx_thread_reset(TX_THREAD*t){assert(t==&estimator_thread);++resets;t->tx_thread_state=TX_SUSPENDED;return 0;}
static UINT tx_event_flags_set(int*g,unsigned flags,unsigned mode){assert(g==&eval_stage&&flags==7&&mode==TX_OR);++events;return 0;}
/* thread_comm.c: the command queue is modelled by seds_syscall. */
static void thread_comm_flush(void){++flushes;g_last_network_flight_command_msg=Invalid_Message;}
static bool thread_comm_receiver_waiting(const TX_THREAD*t){return t->tx_thread_state==TX_QUEUE_SUSP&&t->tx_thread_suspend_control_block==&seds_syscall;}
static UINT tx_thread_wait_abort(TX_THREAD*t){assert(irq&&t==&control_thread);++aborts;return 0;}
/* The reset's evaluation cancel: the estimator's memory (estimator_thread.c)
 * and the sensor-failure monitor (actual, below). */
#define TO_ABORT 120U
#define TO_REINIT 40U
static struct {unsigned to_abort,to_reinit,gps_delayed,gps_malform,failures,triggers;} smon={TO_ABORT,TO_REINIT,0,0,0,0};
static unsigned devctr_if[2],estimator_cancels;
static void estimator_cancel_evaluation(void){++estimator_cancels;}
/* Kalman stop's hook (actual, below). */
typedef uint8_t fu8;
static bool beyond(uint32_t s){return sm.flight>s;}
static unsigned discards;static void fc_watchdog_discard_flight(void){++discards;}
/* The estimator status byte (fc_estimator_status.h). */
typedef uint32_t fu32;
enum { FC_EST_MODE_DISABLED, FC_EST_MODE_ARMED, FC_EST_MODE_RUNNING, FC_EST_MODE_STOPPED };
enum { FC_EST_ORIGIN_NONE, FC_EST_ORIGIN_STATION, FC_EST_ORIGIN_OPERATOR, FC_EST_ORIGIN_FC };
#define FC_EST_STATUS(mode, origin, flight) ((uint8_t)(((uint32_t)(mode) & 3U) | (((uint32_t)(origin) & 3U) << 2) | (((uint32_t)(flight) & 0xFU) << 4)))
static bool admitted;static bool fc_recovery_flight_is_admitted(void){return admitted;}
'''
MAIN=r'''
int main(void){
 g_recovery_receive_loop_ready=1;estimator_thread.tx_thread_state=TX_READY;
 fc_recovery_evaluation_running();meas_locks[IMU].lock=1;
 assert(!fc_recovery_control_quiesce()&&events==1&&terminates==0);
 estimator_thread.tx_thread_state=TX_SUSPENDED;
 assert(!fc_recovery_control_quiesce()&&resumes==1&&terminates==0);
 fc_recovery_evaluation_quiescent();
 assert(!fc_recovery_control_quiesce()&&terminates==0); /* safe-point not enough while shared lock held */
 meas_locks[IMU].lock=0;
 assert(fc_recovery_control_quiesce()&&terminates==1&&resets==1&&flushes==1);
 assert(g_last_network_flight_command_msg==Invalid_Message);
 fc_recovery_control_mark_eval_stopped();assert(g_conf&Eval_Abort_Flag&&g_fc_est_phase==FC_EST_IDLE);
 g_fc_est_phase=FC_EST_RUNNING;g_fc_est_cycles=9;g_fc_est_start=77;fc_recovery_control_mark_eval_stopped();assert(g_fc_est_phase==FC_EST_STOPPED);
 g_conf|=Manual_Biases|SD_Pipeline_Reset|Parachute_Deployed|Parachute_Expanded|Launch_Requested;
 sm.flight=Launch;sm.global_state=3;baro_conf.rezero=1;
 smon.to_abort=TO_ABORT*10;smon.to_reinit=3;smon.failures=9;smon.triggers=2;smon.gps_delayed=4;smon.gps_malform=5;
 devctr_if[IMU]=6;devctr_if[Baro]=7;
 reset_ready=false;assert(!fc_recovery_control_finalize_startup()&&sm.flight==Launch);
 assert(estimator_cancels==0&&smon.to_abort==TO_ABORT*10&&devctr_if[IMU]==6);
 reset_ready=true;assert(fc_recovery_control_finalize_startup()&&sm.flight==Startup);
 /* The reset cancelled the evaluation: nothing of it survives. */
 assert(estimator_cancels==1&&smon.to_abort==TO_ABORT&&smon.to_reinit==TO_REINIT);
 assert(!smon.failures&&!smon.triggers&&!smon.gps_delayed&&!smon.gps_malform&&!devctr_if[IMU]&&!devctr_if[Baro]);
 assert((g_conf&(Manual_Biases|SD_Pipeline_Reset|Parachute_Deployed|Parachute_Expanded))==(Manual_Biases|SD_Pipeline_Reset|Parachute_Deployed|Parachute_Expanded));
 assert(!(g_conf&(Eval_Abort_Flag|Launch_Requested))&&baro_conf.rezero==0);
 assert(g_fc_est_phase==FC_EST_IDLE&&!g_fc_est_cycles&&!g_fc_est_start);
 assert(ota_reset_retire_calls==1);
 assert(calibration==123.5f&&clock_samples[0]==11&&clock_samples[2]==33);
 sm.flight=Postinit;assert(!fc_recovery_control_new_flight_ready());
 sm.flight=Armed;g_conf|=Postinit_Requested;assert(!fc_recovery_control_new_flight_ready());
 g_conf&=~Postinit_Requested;assert(fc_recovery_control_new_flight_ready());
 fc_recovery_control_new_flight();assert(!(g_conf&(Parachute_Deployed|Parachute_Expanded)));
 control_thread.tx_thread_state=TX_SLEEP;fc_recovery_control_wake();assert(aborts==0);
 control_thread.tx_thread_state=TX_QUEUE_SUSP;control_thread.tx_thread_suspend_control_block=&other_queue;
 fc_recovery_control_wake();assert(aborts==0);
 control_thread.tx_thread_suspend_control_block=&seds_syscall;fc_recovery_control_wake();assert(aborts==1&&!irq);
 irq=1;fc_recovery_control_wake();assert(aborts==2&&irq==1);
 /* Kalman stop's hook: the evaluation side only, back to the pad state. */
 const unsigned cancels=estimator_cancels;
 sm.flight=Launch;sm.global_state=7;g_conf=Launch_Requested|Graceful_Reset|Parachute_Deployed|Manual_Biases;smon.to_abort=TO_ABORT*10;
 fc_recovery_control_kf_stopped();
 assert(sm.flight==Armed&&sm.global_state==7&&discards==1&&estimator_cancels==cancels+1&&smon.to_abort==TO_ABORT);
 assert(g_conf==(Parachute_Deployed|Manual_Biases|Using_Ascent_KF));
 kf_launch_from=Postinit;sm.flight=Launch;fc_recovery_control_kf_stopped();assert(sm.flight==Postinit);
 sm.flight=Armed;fc_recovery_control_kf_stopped();assert(sm.flight==Armed);
 return 0;}
'''
class FCRecoveryControlTests(unittest.TestCase):
 def test_actual_control_owner_safe_point_and_preserved_context(self):
  source=(ROOT/'Core/Src/control_thread.c').read_text();a=source.index('static volatile uint8_t evaluation_quiescent');b=source.index('/* Critical conditions */',a);actual=source[a:b]
  with tempfile.TemporaryDirectory()as tmp:
   p=Path(tmp);f=p/'test.c';f.write_text(STUB+actual+MAIN);exe=p/'test'
   subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-Wno-unused-function','-fsanitize=address,undefined',str(f),'-o',str(exe)],check=True);subprocess.run([str(exe)],check=True)
