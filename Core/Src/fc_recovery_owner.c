#include "main.h"
#include "fc_recovery_owner.h"
#include "fc_watchdog_recovery.h"
#include "flight_state_cache.h"
#include "persistent_store.h"
#include "board_recovery_floor.h"
#include "cold_ref.h"
#include <stddef.h>
#ifdef TELEMETRY_ENABLED
#include "ota_stream.h"
#endif

enum { RESET_IDLE, RESET_REQUESTED, RESET_WAIT_EVAL, RESET_NETWORK,
       RESET_COMMITTING, RESET_FINAL, RESET_FAILED };
static volatile struct {
    uint32_t epoch, requested, completed, restart_epoch, commission_epoch;
    uint8_t phase, sensor_restart;
    bool manual_stop, reset_inhibit, new_flight, verified_startup;
    bool stop_handled, legacy_stop, commissioning_hold;
    bool admitted_flight; /* current owner epoch; not the evaluator init flag */
    bool monitor_mode, monitor_ready; /* released only by a full MCU reset */
} owner = {.epoch = 1U};
_Static_assert(sizeof owner <= 32U, "Bounded single FC recovery mailbox");
/* Op 3 accepted and running: no pulse may start (read under the IRQ guard). */
static volatile bool reset_any;
/* Operator Kalman stop pending (outside the bounded mailbox above). */
static volatile bool kf_stop;
/* Original UTC of the manual Stop that set the current latch. The station
 * can deliver one operator Abort more than once (retries, relays); every
 * copy carries the same original UTC and must not invalidate tickets again. */
static volatile uint64_t latched_stop_source;
/* A reset completed after that Stop: a late copy of it is retired from the
 * owner's completion on, before the commissioning boundary is published and
 * the recovery floor retires it. */
static volatile bool latched_stop_retired;
/* cold_ref.c (cold_ref.h): the backup-domain ABORT latch, IRQ-masked, and
 * the store task's wake for the Stop's ENDED write, unmasked. */
void cold_ref_stop_latch_locked(void);
void cold_ref_stop_wake(void);

static bool reset_active(void)
{
    return owner.phase >= RESET_REQUESTED && owner.phase <= RESET_FINAL;
}
static void advance_epoch(void)
{
    fc_recovery_ota_reset_retire_locked();
    owner.admitted_flight = false;
    if (owner.epoch != UINT32_MAX) ++owner.epoch;
}
uint32_t fc_recovery_epoch(void) { return owner.epoch; }
bool fc_recovery_reset_failed(void) { return owner.phase == RESET_FAILED; }
/* The explicit holds: a wired monitor session, a commissioning marker, a
 * manual Stop, a reset inhibit, and an unverified boot after a rejected
 * watchdog resume. Persistent-store readiness is not one of them. Inlined
 * so the pyro-path check costs no extra call. */
static inline __attribute__((always_inline)) bool explicit_hold(void)
{
    return owner.monitor_mode || owner.commissioning_hold || owner.manual_stop ||
           owner.reset_inhibit || (!owner.verified_startup && !fc_watchdog_can_actuate());
}
bool fc_recovery_holds_sequence(void)
{
    return explicit_hold() || (!owner.admitted_flight && !persistent_store_controls_ready());
}
bool fc_recovery_monitor_enter(void)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (owner.monitor_mode) { __set_PRIMASK(mask); return true; }
    /* Raw ownership also covers accepted Launch before its FSM/flag update,
     * and a validated watchdog restore. A refusal has no control effects. */
    if (owner.admitted_flight || reset_active() ||
        !fc_recovery_control_monitor_preflight()) {
        __set_PRIMASK(mask); return false;
    }
    fc_recovery_ota_reset_retire_locked();
    owner.monitor_mode = true;
    deployment_pulse_cancel_locked();
    __set_PRIMASK(mask);
    return true;
}
bool fc_recovery_monitor_ready(void) { return owner.monitor_ready; }
bool fc_recovery_requires_new_flight(void) { return owner.new_flight; }
bool fc_recovery_abort_latched(void)
{
    return owner.commissioning_hold || owner.manual_stop || owner.phase == RESET_FAILED ||
        (!owner.verified_startup && !fc_watchdog_can_actuate());
}
bool fc_recovery_inhibits_pyro(void)
{
    return fc_recovery_holds_sequence() || owner.new_flight || reset_any;
}
/* The operator's manual Deploy/Expand is an emergency action the ground
 * station gates by mode and authority: no flight state, Stop, reset, new-flight
 * or storage hold refuses it here. Only a wired bench monitor session, which
 * holds the outputs on purpose, does. Automatic pyro keeps
 * fc_recovery_inhibits_pyro(). */
bool fc_recovery_inhibits_manual_pyro(void)
{
    return owner.monitor_mode || reset_any;
}
/* Op 3 RESET_STARTUP_ANY: check that no pulse is HIGH or ticking and, under
 * the same IRQ guard deployment_pulse_start uses, block every new pulse until
 * the reset finishes. The reset therefore never cuts a pulse, and a Deploy
 * pressed meanwhile is refused (control_thread.c tells the station), not started. */
bool fc_recovery_reserve_reset_any(void)
{
    uint32_t outputs;
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    const bool safe = deployment_pulse_safe_outputs_locked(&outputs);
    if (safe) reset_any = true;
    __set_PRIMASK(mask);
    return safe;
}
void fc_recovery_release_reset_any(void) { reset_any = false; }
bool fc_recovery_reset_any_inflight(void) { return reset_any; }
bool fc_recovery_control_pending(void)
{
    return (owner.monitor_mode && !owner.monitor_ready) ||
           reset_active() || owner.sensor_restart == 1U || owner.legacy_stop ||
           kf_stop || (owner.manual_stop && !owner.stop_handled);
}
bool fc_recovery_eval_pause_requested(void)
{
    return fc_recovery_inhibits_pyro() || owner.legacy_stop || kf_stop ||
           owner.sensor_restart == 1U;
}
bool fc_recovery_postinit_allowed(uint32_t epoch)
{
    return epoch == owner.epoch && !fc_recovery_holds_sequence();
}

void fc_recovery_manual_stop_original_utc(uint64_t source)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if(board_recovery_manual_time_retired(source)){__set_PRIMASK(mask);return;}
    if (source != 0U && source != UINT64_MAX && !owner.manual_stop &&
        latched_stop_retired && latched_stop_source == source) {
        /* Late copy of the Stop a completed reset already cleared. */
        __set_PRIMASK(mask);
        return;
    }
    if (source != 0U && source != UINT64_MAX && owner.manual_stop &&
        latched_stop_source == source && !reset_active()) {
        /* Same command identity while its latch still holds and no reset is
         * running: already admitted. During a reset it acts in full, so an
         * ABORT always beats a recovery. */
        __set_PRIMASK(mask);
        return;
    }
    /* The backup-domain ABORT latch, before anything else: a brownout from
     * here on still refuses a cold resume of this flight (cold_ref.h). */
    cold_ref_stop_latch_locked();
    /* FIRST retained store: an IWDG at every subsequent crash point rejects
     * old checkpoint replay. The same guard serializes every pyro HIGH. */
    const bool sealed = fc_watchdog_hold_for_operator_reset();
    /* Only a newly delivered, verified manual marker calls this. Exact SDK
     * duplicates are retired by SDK ownership; every new Stop invalidates
     * an older readback ticket even when already latched. */
    advance_epoch();
    if (reset_active() || !sealed) owner.phase = RESET_FAILED;
    owner.manual_stop = true;
    latched_stop_source = source;
    latched_stop_retired = false;
    owner.reset_inhibit = true;
    owner.new_flight = true;
    owner.verified_startup = false;
    owner.stop_handled = false;
    owner.sensor_restart = 0U;
    deployment_pulse_cancel_locked();
    __set_PRIMASK(mask);
    fc_recovery_control_wake();
    cold_ref_stop_wake(); /* ENDED now, from the store task */
}

/* Admission proof is sampled under the same IRQ owner as Stop/pyro. Sensor
 * restart itself does not revoke the already-admitted mission. */
bool fc_recovery_flight_is_admitted(void)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    const bool valid = owner.admitted_flight && !owner.new_flight &&
        !owner.legacy_stop && owner.phase != RESET_FAILED &&
        !fc_recovery_holds_sequence();
    __set_PRIMASK(mask);
    return valid;
}
/* Boot-only call site: a complete active-flight checkpoint was already
 * semantically validated. Never infer this from a generic resumed flag.
 * Only the explicit holds refuse it: a rejected or unready persistent store
 * does not, so a valid checkpoint resumes the flight and its automatic
 * deployment (docs/watchdog.md). Once admitted, fc_recovery_holds_sequence()
 * ignores the store as it does after a station Launch. */
bool fc_recovery_restore_admitted_flight(void)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
#if !FC_COMMISSIONING_MARKER_BLOCKS_RESUME
    /* The hold main.c restored from a marker moments ago (nothing else has
     * run since) is dropped when that marker came from a damaged store.
     * manual_stop, reset_inhibit and new_flight are cleared only together
     * with that hold, and only when fc_recovery_restore_commissioning_hold()
     * set them: it records commission_epoch = epoch with phase IDLE and
     * stop_handled false. The only caller is fc_watchdog_recovery_boot(),
     * once, before any task, right after main.c's restore, so the runtime
     * setters (a manual Stop, a reset request, the commissioning prepare and
     * retain, the control service) cannot have run yet. Even so, a Stop
     * advances the epoch, a reset leaves phase IDLE and a handled Stop sets
     * stop_handled, and each of those keeps the hold. */
    if (owner.commissioning_hold && owner.commission_epoch == owner.epoch &&
        !owner.stop_handled && owner.phase == RESET_IDLE &&
        !persistent_store_recovery_ready()) {
        owner.commissioning_hold = false; owner.manual_stop = false;
        owner.reset_inhibit = false; owner.new_flight = false;
    }
#endif
    const bool valid = !owner.new_flight && !owner.legacy_stop &&
        !reset_active() && owner.phase != RESET_FAILED && !explicit_hold();
    if (valid) {
        fc_recovery_ota_reset_retire_locked();
        owner.admitted_flight = true;
    }
    __set_PRIMASK(mask);
    return valid;
}

bool fc_recovery_admit_cold_resume(void)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    const bool valid = !owner.admitted_flight && !owner.new_flight && !owner.legacy_stop &&
        !reset_active() && owner.phase != RESET_FAILED && !explicit_hold();
    if (valid) {
        fc_recovery_ota_reset_retire_locked();
        owner.admitted_flight = true;
    }
    __set_PRIMASK(mask);
    return valid;
}

bool fc_recovery_request_sensor_restart(void)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (fc_recovery_inhibits_pyro()) { __set_PRIMASK(mask); return false; }
    if (owner.sensor_restart == 0U) {
        fc_recovery_ota_reset_retire_locked();
        owner.restart_epoch = owner.epoch;
        owner.sensor_restart = 1U;
    }
    __set_PRIMASK(mask);
    fc_recovery_control_wake();
    return true;
}
bool fc_recovery_take_sensor_restart(void)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    const bool ready = owner.sensor_restart == 2U;
    const bool valid = ready && owner.restart_epoch == owner.epoch &&
                       !fc_recovery_inhibits_pyro();
    if (ready) owner.sensor_restart = 0U;
    __set_PRIMASK(mask);
    return valid;
}

void fc_recovery_request_eval_stop(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    fc_recovery_ota_reset_retire_locked();
    owner.admitted_flight = false;
    if (reset_active() || owner.sensor_restart != 0U) {
        advance_epoch();
        if (reset_active()) owner.phase = RESET_FAILED;
        /* Do not release an already acquired reset/pyro inhibit. */
    }
    owner.sensor_restart = 0U;
    owner.legacy_stop = true;
    __set_PRIMASK(mask);
    fc_recovery_control_wake();
}

/* Operator Kalman stop. Refused (no effect) for a flight a station Launch
 * admitted: a real flight is never stoppable this way. Unlike the eval stop
 * above it never fails a reset or advances the epoch: it is refused while
 * a reset, a held sequence (Stop, monitor session, commissioning) or another
 * stop owns the evaluator. A pending sensor
 * restart is cancelled so it cannot start the evaluator again. */
bool fc_recovery_request_kf_stop(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (owner.admitted_flight || reset_active() || owner.phase == RESET_FAILED ||
        owner.legacy_stop || fc_recovery_holds_sequence()) {
        __set_PRIMASK(mask);
        return false;
    }
    owner.sensor_restart = 0U;
    kf_stop = true;
    __set_PRIMASK(mask);
    fc_recovery_control_wake();
    return true;
}
bool fc_recovery_kf_stop_pending(void) { return kf_stop; }

/* Transport has already validated identity, boot, epoch and canonical time.
 * Seal readback precedes even the replay-floor write. A failed barrier cannot
 * start asynchronous persistence; runtime LOW/inhibit remains conservative. */
bool fc_recovery_prepare_startup(uint32_t expected)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (!fc_recovery_control_ready() || expected == 0U ||
        expected == UINT32_MAX || expected != owner.epoch || reset_active()) {
        __set_PRIMASK(mask); return false;
    }
    fc_recovery_ota_reset_retire_locked();
    owner.admitted_flight = false;
    const bool retained = fc_watchdog_hold_for_operator_reset();
    deployment_pulse_cancel_locked();
    if (!retained) {
        owner.reset_inhibit = true;
        owner.new_flight = true;
        owner.verified_startup = false;
        owner.phase = RESET_FAILED;
    }
    if (retained && owner.phase == RESET_FAILED)
        owner.phase = RESET_IDLE; /* Only a fresh transport intent may retry. */
    __set_PRIMASK(mask);
    return retained;
}

int32_t fc_recovery_request_startup(uint32_t expected)
{
    if (!fc_recovery_control_ready()) return -14;
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (expected != 0U && expected != UINT32_MAX &&
        owner.completed == expected && owner.epoch == expected + 1U &&
        !owner.manual_stop && fc_recovery_control_is_startup()) {
        uint32_t outputs;
        const bool safe = deployment_pulse_safe_outputs_locked(&outputs);
        __set_PRIMASK(mask);
        return safe ? 0 : -9;
    }
    if (expected == 0U || expected == UINT32_MAX || expected != owner.epoch) {
        __set_PRIMASK(mask); return -10;
    }
    if (reset_active()) { __set_PRIMASK(mask); return -14; }
    if (owner.phase == RESET_FAILED) { __set_PRIMASK(mask); return -9; }
    fc_recovery_ota_reset_retire_locked();
    owner.admitted_flight = false;
    if (!fc_watchdog_hold_for_operator_reset()) {
        owner.reset_inhibit = true;
        owner.new_flight = true;
        owner.verified_startup = false;
        owner.phase = RESET_FAILED;
        deployment_pulse_cancel_locked();
        __set_PRIMASK(mask); return -9;
    }
    owner.requested = expected;
    owner.sensor_restart = 0U;
    owner.phase = RESET_REQUESTED;
    owner.reset_inhibit = true;
    owner.new_flight = true;
    owner.verified_startup = false;
    __set_PRIMASK(mask);
    fc_recovery_control_wake();
    return -14;
}

/* Only the existing highest-priority control owner calls this. It performs no SDK,
 * flash, logging, or sensor initialization and never spins awaiting a peer. */
void fc_recovery_control_service(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    /* Restores the prior explicit durable commissioning Stop after cold boot.
     * RAM inhibit was established before watchdog replay; seal only now, after
     * watchdog initialization. No flash/SDK or evaluator work under IRQ here. */
    if(owner.commissioning_hold&&owner.manual_stop&&!owner.stop_handled){
        deployment_pulse_cancel_locked();
        if(!fc_watchdog_hold_for_operator_reset())owner.phase=RESET_FAILED;
    }
    if (owner.phase == RESET_REQUESTED) {
        deployment_pulse_cancel_locked();
        owner.phase = RESET_WAIT_EVAL;
    }
    const bool need_stop = (owner.monitor_mode && !owner.monitor_ready) ||
        owner.sensor_restart == 1U || owner.legacy_stop || kf_stop ||
        (owner.manual_stop && !owner.stop_handled) || owner.phase == RESET_WAIT_EVAL;
    __set_PRIMASK(mask);
    if (need_stop && fc_recovery_control_quiesce()) {
        fc_recovery_control_mark_eval_stopped();
        mask = __get_PRIMASK(); __disable_irq();
        if (owner.monitor_mode) owner.monitor_ready = true;
        owner.legacy_stop = false;
        if (kf_stop) {
            /* No Launch can be admitted meanwhile: the control owner takes
             * no command while this is pending (fc_recovery_control_pending). */
            kf_stop = false;
            fc_recovery_control_kf_stopped();
        }
        if (owner.sensor_restart == 1U) {
            owner.sensor_restart = owner.restart_epoch == owner.epoch &&
                                   !fc_recovery_inhibits_pyro() ? 2U : 0U;
        }
        if (owner.manual_stop) owner.stop_handled = true;
        if (owner.phase == RESET_WAIT_EVAL && owner.requested == owner.epoch)
            owner.phase = RESET_NETWORK;
        __set_PRIMASK(mask);
    }
    mask = __get_PRIMASK(); __disable_irq();
    if (owner.phase == RESET_FINAL && owner.requested == owner.epoch) {
        uint32_t outputs;
        const uint32_t completing = owner.epoch;
        const bool finalized = deployment_pulse_safe_outputs_locked(&outputs) &&
                               fc_recovery_control_finalize_startup();
        if (owner.phase != RESET_FINAL || owner.epoch != completing) {
            /* A cancellation must never be overwritten by completion. */
        } else if (!finalized) {
            owner.phase = RESET_FAILED;
        } else {
            owner.completed = owner.requested;
            advance_epoch();
            owner.phase = RESET_IDLE;
            owner.manual_stop = false;
            latched_stop_retired = true;
            owner.reset_inhibit = false;
            owner.verified_startup = true;
            owner.stop_handled = false;
            /* new_flight/retained Stop seal remain: Startup does NOT rearm. */
        }
    }
    __set_PRIMASK(mask);
}

/* Only the serialized telemetry owner calls this, outside a packet callback.
 * It never waits for control. Cancellation during I/O cannot finalize reset. */
void fc_recovery_network_service(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (owner.phase != RESET_NETWORK || owner.requested != owner.epoch) {
        __set_PRIMASK(mask); return;
    }
    const uint32_t epoch = owner.epoch;
    owner.phase = RESET_COMMITTING;
    __set_PRIMASK(mask);
    const int32_t result = flight_state_cache_reset_startup();
    mask = __get_PRIMASK(); __disable_irq();
    if (owner.phase == RESET_COMMITTING && owner.epoch == epoch)
        owner.phase = result == 0 ? RESET_FINAL : RESET_FAILED;
    __set_PRIMASK(mask);
    fc_recovery_control_wake();
}

/* internal (an operator Kalman start, a FAKESTATION or other internal
 * Launch) may start the evaluation when nothing holds it, but never admits a
 * flight: admitted_flight stays false, so Kalman stop can end it and the
 * watchdog writes no checkpoint for it (fc_watchdog_checkpoint()). Only the
 * station's Launch (internal false) admits. */
bool fc_recovery_admit_new_flight(bool internal)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (!owner.new_flight) {
        const bool allowed = !fc_recovery_holds_sequence() && fc_watchdog_can_actuate();
        if (allowed && !internal) {
            fc_recovery_ota_reset_retire_locked();
            owner.admitted_flight = true;
        }
        __set_PRIMASK(mask); return allowed;
    }
    if (internal || !owner.verified_startup || fc_recovery_holds_sequence() ||
        owner.epoch == UINT32_MAX || !fc_recovery_control_new_flight_ready() ||
        !fc_watchdog_begin_new_flight()) {
        __set_PRIMASK(mask); return false;
    }
    fc_recovery_control_new_flight();
    advance_epoch(); /* Old recovery tickets cannot cross a new flight. */
    owner.verified_startup = false;
    owner.new_flight = false;
    owner.admitted_flight = true; /* only the checked explicit branch reaches here */
    __set_PRIMASK(mask);
    return true;
}

/* Boot caller only, after GPIO init and before watchdog replay/control tasks.
 * This is restoration of an explicit durable BRPC PENDING, never an Abort
 * caused merely by virgin/unknown media. No retained-RAM persistence claim. */
void fc_recovery_restore_commissioning_hold(void){
 const uint32_t mask=__get_PRIMASK();__disable_irq();
 fc_recovery_ota_reset_retire_locked();
 owner.admitted_flight=false;
 owner.commissioning_hold=true;owner.commission_epoch=owner.epoch;
 owner.manual_stop=true;owner.reset_inhibit=true;owner.new_flight=true;
 owner.verified_startup=false;owner.stop_handled=false;owner.sensor_restart=0;
 deployment_pulse_cancel_locked();__set_PRIMASK(mask);
}
int32_t board_recovery_commission_prepare(uint32_t expected){
 if(!fc_recovery_prepare_startup(expected))return expected==owner.epoch?-9:-10;
 const uint32_t mask=__get_PRIMASK();__disable_irq();
 if(expected!=owner.epoch||reset_active()){__set_PRIMASK(mask);return -10;}
 if(!owner.commissioning_hold||owner.commission_epoch!=expected){
  owner.commission_epoch=expected;owner.stop_handled=false;
 }
 owner.commissioning_hold=true;owner.manual_stop=true;owner.reset_inhibit=true;
 owner.new_flight=true;owner.verified_startup=false;owner.sensor_restart=0;
 deployment_pulse_cancel_locked();__set_PRIMASK(mask);fc_recovery_control_wake();return 0;
}
bool board_recovery_commission_held(uint32_t expected){
 const uint32_t mask=__get_PRIMASK();__disable_irq();uint32_t outputs;
 bool valid=expected==owner.epoch&&owner.commissioning_hold&&owner.manual_stop&&owner.stop_handled&&owner.phase!=RESET_FAILED&&fc_recovery_control_ready()&&deployment_pulse_safe_outputs_locked(&outputs);
 __set_PRIMASK(mask);return valid;
}
int32_t board_recovery_commission_apply(uint32_t expected){return fc_recovery_request_startup(expected);}
bool board_recovery_commission_applied(uint32_t expected,uint32_t*actual){
 const uint32_t mask=__get_PRIMASK();__disable_irq();uint32_t outputs;
 bool valid=actual&&expected&&expected!=UINT32_MAX&&owner.commissioning_hold&&owner.completed==expected&&owner.epoch==expected+1U&&!owner.manual_stop&&fc_recovery_control_is_startup()&&deployment_pulse_safe_outputs_locked(&outputs);
 if(valid){*actual=owner.epoch;}
 __set_PRIMASK(mask);return valid;
}
bool board_recovery_commission_finish(uint32_t expected,uint32_t actual){
 const uint32_t mask=__get_PRIMASK();__disable_irq();uint32_t live=0;
 bool valid=board_recovery_commission_applied(expected,&live)&&live==actual&&persistent_store_publish_commission_complete();
 if(valid){owner.commissioning_hold=false;}
 __set_PRIMASK(mask);return valid;
}
void board_recovery_commission_retain(void){
 const uint32_t mask=__get_PRIMASK();__disable_irq();
 fc_recovery_ota_reset_retire_locked();
 owner.admitted_flight=false;
 owner.commissioning_hold=true;owner.manual_stop=true;owner.reset_inhibit=true;
 owner.new_flight=true;owner.verified_startup=false;owner.stop_handled=false;
 owner.sensor_restart=0;owner.phase=RESET_FAILED;deployment_pulse_cancel_locked();
 __set_PRIMASK(mask);fc_recovery_control_wake();
}

void fc_recovery_manual_stop(void){fc_recovery_manual_stop_original_utc(0U);}

/* These functions reuse the FC owner; a false mission accessor is never an
 * OTA permit. No output/state change is performed to make Startup eligible. */
void fc_recovery_ota_reset_retire_locked(void)
{
#ifdef TELEMETRY_ENABLED
    ota_stream_retire_reset_locked();
#endif
}
#ifdef TELEMETRY_ENABLED
static bool ota_reset_safe_locked(void)
{
    uint32_t outputs;
    return owner.epoch != 0U && owner.epoch != UINT32_MAX &&
        !owner.admitted_flight && !owner.new_flight && !owner.legacy_stop &&
        !fc_recovery_holds_sequence() && !fc_recovery_control_pending() &&
        !fc_recovery_reset_failed() && fc_recovery_control_ready() &&
        fc_recovery_control_is_startup() &&
        deployment_pulse_safe_outputs_locked(&outputs);
}
#endif
bool fc_recovery_ota_reset_capture(uint32_t *epoch)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
#ifdef TELEMETRY_ENABLED
    const bool valid = epoch != NULL && ota_reset_safe_locked();
    if (valid) *epoch = owner.epoch;
#else
    (void)epoch;
    const bool valid = false;
#endif
    __set_PRIMASK(mask);
    return valid;
}
bool fc_recovery_ota_reset_commit(uint32_t epoch)
{
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
#ifdef TELEMETRY_ENABLED
    const bool valid = fc_recovery_ota_reset_boundary_ready() &&
                       epoch == owner.epoch && ota_reset_safe_locked() &&
                       ota_stream_take_reset_locked(epoch);
    if (valid) NVIC_SystemReset();
    else fc_recovery_ota_reset_retire_locked();
#else
    (void)epoch;
    const bool valid = false;
#endif
    __set_PRIMASK(mask);
    return valid;
}
