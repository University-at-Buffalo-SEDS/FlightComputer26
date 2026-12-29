"""A re-delivered manual ABORT (same stamp) does not advance the FC epoch.

Actual FC recovery owner, pulse code and Manual_Abort_handler. The untimed
marker is keyed on its frame header stamp: a re-delivered copy is admitted
once, a copy stamped before a completed Reset is retired, a new press acts in
full, and any copy during a running reset still beats the reset.
"""
from pathlib import Path
import subprocess,tempfile,unittest,os
from test_fc_recovery_owner import STUB as BASE_STUB
ROOT=Path(os.environ.get("FC_OWNER_SOURCE_DIR",str(Path(__file__).resolve().parents[1])))
HANDLER_STUB=r'''
typedef int SedsResult;typedef int SedsRouter;
typedef struct {uint32_t ty;const char*sender;size_t sender_len;const uint8_t*payload;size_t payload_len;uint64_t timestamp;uint16_t time_epoch;} SedsPacketView;
#define SEDS_OK 0
#define SEDS_BAD_ARG -10
#define SEDS_PERMISSION_DENIED -11
#define SEDS_DT_ABORT 135612662U
static SedsRouter router;
static struct {SedsRouter*r;}g_router={&router};
static volatile uint32_t g_reliable_refusal_count;
static bool board_recovery_manual_stop_source_allowed(const SedsRouter*r,const SedsPacketView*p){(void)r;(void)p;return true;}
'''
MAIN=r'''
static const char MARKED[]="SEDS_MANUAL_ABORT_V1:K",BARE[]="SEDS_MANUAL_ABORT_V1:";
static void deliver(const char*body,uint64_t ms){
 SedsPacketView p={.ty=SEDS_DT_ABORT,.sender="GS",.sender_len=2,.payload=(const uint8_t*)body,.payload_len=strlen(body),.timestamp=ms};
 assert(Manual_Abort_handler(&p,0)==SEDS_OK);
}
#define T(n) (UINT64_C(1767225600000)+(n)*1000U) /* network UTC ms */
static void reset_complete(uint64_t at){
 uint32_t epoch=fc_recovery_epoch();assert(fc_recovery_request_startup(epoch)==-14);
 quiet=true;fc_recovery_control_service();fc_recovery_network_service();fc_recovery_control_service();
 assert(actual==0&&fc_recovery_epoch()==epoch+1&&!fc_recovery_abort_latched());
 floor_ms=at;quiet=false;
}
int main(int argc,char**argv){assert(argc==2);const char*c=argv[1];
 deliver(BARE,T(1));assert(fc_recovery_abort_latched()&&fc_recovery_epoch()==2&&seal);
 if(!strcmp(c,"untimed_same_stamp")){
  unsigned latches=stop_latches;
  deliver(BARE,T(1));deliver(BARE,T(1));
  assert(fc_recovery_epoch()==2&&stop_latches==latches&&fc_recovery_abort_latched());
  assert(fc_recovery_prepare_startup(2)); /* this epoch's ticket still valid */
 }else if(!strcmp(c,"untimed_late_after_reset")){
  reset_complete(T(5));const uint32_t e=fc_recovery_epoch();unsigned latches=stop_latches;
  deliver(BARE,T(1));deliver(BARE,T(4));deliver(MARKED,T(2));
  assert(!fc_recovery_abort_latched()&&fc_recovery_epoch()==e&&stop_latches==latches);
  assert(fc_recovery_request_startup(e-1)==0); /* completed reset stays completed */
  /* A new untimed press after the Reset acts in full. */
  deliver(BARE,T(6));assert(fc_recovery_abort_latched()&&fc_recovery_epoch()==e+1);
 }else if(!strcmp(c,"new_press")){
  deliver(BARE,T(2));assert(fc_recovery_epoch()==3);
  deliver(MARKED,T(3));assert(fc_recovery_epoch()==4);
  /* An uptime or missing stamp keys nothing: acts in full every time. */
  deliver(BARE,100U);assert(fc_recovery_epoch()==5);
  deliver(BARE,100U);assert(fc_recovery_epoch()==6);
  deliver(BARE,0U);assert(fc_recovery_epoch()==7);
 }else if(!strcmp(c,"beats_recovery")){
  assert(fc_recovery_request_startup(2)==-14);
  deliver(BARE,T(1));               /* same stamp while the reset runs */
  assert(fc_recovery_epoch()==3&&owner.phase==RESET_FAILED);
  quiet=true;fc_recovery_control_service();fc_recovery_network_service();
  assert(!commits&&!finals&&fc_recovery_request_startup(2)==-10);
  assert(fc_recovery_prepare_startup(3)&&fc_recovery_request_startup(3)==-14);
  deliver(MARKED,T(1));assert(fc_recovery_epoch()==4&&owner.phase==RESET_FAILED);
 }else if(!strcmp(c,"beats_recovery_marked")){
  deliver(MARKED,T(2));assert(fc_recovery_epoch()==3);
  assert(fc_recovery_request_startup(3)==-14);
  deliver(MARKED,T(2));             /* same marked stamp while the reset runs */
  assert(fc_recovery_epoch()==4&&owner.phase==RESET_FAILED&&fc_recovery_request_startup(3)==-10);
 }else if(!strcmp(c,"completed_before_boundary")){
  /* Reset completed, commissioning boundary not yet published (floor does
   * not retire yet): a late copy of the latching Stop must not re-abort. */
  reset_complete(0U);const uint32_t e=fc_recovery_epoch();unsigned latches=stop_latches;
  deliver(BARE,T(1));
  assert(!fc_recovery_abort_latched()&&fc_recovery_epoch()==e&&stop_latches==latches);
  deliver(BARE,T(2));assert(fc_recovery_abort_latched()&&fc_recovery_epoch()==e+1);
  deliver(BARE,T(2));assert(fc_recovery_epoch()==e+1);
 }else assert(!"unknown case");
 return 0;}
'''
class FCRedeliveredAbortTests(unittest.TestCase):
 def test_redelivered_untimed_new_press_and_recovery(self):
  stub=BASE_STUB
  old='static uint8_t board_recovery_manual_time_retired(uint64_t source){(void)source;return 0;}'
  assert old in stub
  # Completed-floor model of board_recovery_floor.c.
  stub=stub.replace(old,'static uint64_t floor_ms;\nstatic uint8_t board_recovery_manual_time_retired(uint64_t source){return source&&source!=UINT64_MAX&&floor_ms&&source<network_stamp_key(0,floor_ms);}')
  stub=stub.replace('#include "fc_recovery_owner.h"','#include "fc_recovery_owner.h"\n#include "network_stamp.h"')
  owner=(ROOT/'Core/Src/fc_recovery_owner.c').read_text();pulse=(ROOT/'Core/Src/deployment_pulse.c').read_text()
  actual='\n'.join(l for l in (owner+'\n'+pulse).splitlines()if not l.startswith('#include'))
  telemetry=(ROOT/'Core/Src/telemetry.c').read_text();start=telemetry.index('static SedsResult Manual_Abort_handler(const SedsPacketView *packet, void *user)');end=telemetry.index('\nstatic SedsResult Board_Recovery_handler(',start)
  with tempfile.TemporaryDirectory()as tmp:
   p=Path(tmp);src=p/'test.c';src.write_text(stub+actual+HANDLER_STUB+telemetry[start:end]+MAIN);exe=p/'test'
   subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-fsanitize=address,undefined','-I',str(ROOT/'Core/Inc'),str(src),'-o',str(exe)],check=True)
   for case in ['untimed_same_stamp','untimed_late_after_reset','new_press','beats_recovery','beats_recovery_marked','completed_before_boundary']:
    with self.subTest(case=case):
     r=subprocess.run([str(exe),case],capture_output=True,text=True)
     self.assertEqual(r.returncode,0,r.stderr[-2000:])
if __name__=='__main__':unittest.main()
