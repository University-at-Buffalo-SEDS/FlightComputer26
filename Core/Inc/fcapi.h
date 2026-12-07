/* Core/Inc/fcapi.h */

#ifndef FC_API
#define FC_API

#include "fctypes.h"
#include "fc_watchdog_recovery.h"
#include "platform.h"
#include "fcstructs.h"
#include "fccommon.h"
#include "fcconfig.h"
#include "sweetbench.h"
#include "fc_sd_events.h"
#include "ground_test.h"


/* DMA */

bool try_fetch_baro(baro *);
bool try_fetch_gyro(f_xyz *);
bool try_fetch_accl(f_xyz *);
/* Read every ready sensor; unless a wanted sample is pending, block until a
 * data-ready interrupt, distribution_wake() or one scheduler tick, then read
 * again. Distribution thread only. */
#define DMA_SENSOR_MASKS (DMA_BARO_MASK | DMA_GYRO_MASK | DMA_ACCL_MASK)
void dma_wait_for_samples(fu16 wanted);
void distribution_wake(void);
/* The DMA completion semaphore and sensor events; before the distribution
 * thread starts. */
UINT dma_acquisition_init(void);


/* SD pipeline */

UINT sd_pipeline_prepare(void);
void sd_pipeline_task(void);
void sd_append_f32(SedsDataType, const float *, fu8);
void sd_append_sensor(unsigned sensor, const float *raw, const float *converted, fu8 count);
void sd_append_string(SedsDataType, const char *);
void sd_conclude(void);

fi16 seds_ftoa4(char *dst, fu16 capacity, const float *data, fu8 count);


/* Kalman filter */

extern quat qv;
extern kf_svec imedsv;
extern void *kfpool_buf;

void descent_predict(const float);
void descent_predict_accel(const float dt, const float accel, const float var);
void descent_update(void);
void descent_update_z(const float *z);
void descent_update_gps(const float *z, float alt_var);
bool descent_update_velocity(float innovation, float var);
bool ascent_update_velocity(float innovation, float var);
bool ascent_update_altitude(float innovation, float var);
void descent_hold(void);
void descent_initialize(fu32);

void ascent_predict(const float, fu32);
void ascent_update(void);
void ascent_hold(void);
void ascent_initialize(fu32);

bool accel_to_quaternion(const f_xyz *, uint32_t epoch);
#if FC_GROUND_TEST
void kalman_seed_attitude(const f_xyz *);
#endif


/* Evaluation */

extern TX_EVENT_FLAGS_GROUP eval_stage;

extern kf_svec sv[];
extern sv_meta sm;
extern measm meas;
/* The last GPS fix taken (sensor thread): navigation fields and the local
 * time (now_ms) the receiver read it, from the packet stamp when network
 * time allows, else its arrival. */
extern volatile gps_nav g_gps_nav;
extern volatile uint32_t g_gps_fix_ms;
/* The FC's own clock when the newest fix arrived: GPS velocity is timed from
 * it (fcconfig.h GPS_VEL_LATENCY_MS), not from the network-time stamp, which
 * carries any offset between the RF board's and the FC's network clocks. */
extern volatile uint32_t g_gps_rx_ms;
extern spinlock meas_locks[];

/* What brought a descent step: a barometer sample, a GPS fix (outside
 * Vigilant mode), or a silent barometer's period. */
typedef enum { EST_NONE, EST_BARO, EST_GPS, EST_SILENT } est_input;

void evaluate_rocket_state(fu32, float);
void estimator_ascent_update(bool fresh);
void estimator_descent_step(fu32, float, est_input);
ULONG estimator_request(bool ascent);
void estimator_pass(bool ascent, ULONG done);
void estimator_left_ascent(void);
void estimator_cancel_evaluation(void);

#if defined(TELEMETRY_ENABLED) || defined(FAKESTATION)
SedsResult on_fc_packet(const SedsPacketView *, void *);
#endif


/* Recovery */

extern atomic_uint_fast32_t g_conf;

extern TX_BYTE_POOL *tx_app_shared;

extern volatile log_rates rates;

void try_allocate_reserve_pool(void);

static inline void clear_spi1_irq(void)
{
  irq_off(SPI1_GLOBAL_IRQ);
  irq_off(DMA_RECEIVER_SPI1);

  irq_off(Baro_EXTI);
  irq_off(Gyro_EXTI_1);
/*irq_off(Gyro_EXTI_2);   not used for IREC 2026 */
  irq_off(Accl_EXTI_1);
/*irq_off(Accl_EXTI_2);   not used for IREC 2026 */
}

static inline void restore_spi1_irq(void)
{
  irq_on(SPI1_GLOBAL_IRQ);
  irq_on(DMA_RECEIVER_SPI1);

  irq_on(Baro_EXTI);
  irq_on(Gyro_EXTI_1);
/*irq_on(Gyro_EXTI_2);    not used for IREC 2026 */
  irq_on(Accl_EXTI_1);
/*irq_on(Accl_EXTI_2);    not used for IREC 2026 */
}


/* Blocking indicator (panic, debug) */

extern const led_gpio light[];

static inline void blink(led kind, bool slow,
                         volatile fi32 count)
{
  volatile fu32 cycles;
  const fu32 delay = slow
                   ? LED_BLOCKING_CYCLES * 4
                   : LED_BLOCKING_CYCLES;

  while (count--)
  {
    led_on(light[kind].port, light[kind].pin);

    cycles = delay;
    while (--cycles) __NOP();

    led_off(light[kind].port, light[kind].pin);

    cycles = delay;
    while (--cycles) __NOP();
  }
}


/* Timer */

extern volatile fu32 local_time[Time_Users];

static inline fu32 timer_exchange(timer u)
{
  fu32 prev = local_time[u];
  local_time[u] = now_ms();
  return local_time[u] - prev;
}

static inline void timer_update(timer u)
{
  local_time[u] = now_ms();
}

static inline fu32 timer_fetch(timer u)
{
  return now_ms() - local_time[u];
}

static inline bool timer_probe(timer u, fu32 timeout)
{
  if (timer_fetch(u) >= timeout)
  {
    timer_update(u);
    return true;
  }
  
  return false;
}


/* Periodic telemetry keeps its phase when a sample or send runs late. Skip
 * missed slots in one step, rather than resetting the phase or bursting old
 * reports. Acquisition, control and SD timers retain timer_probe semantics. */
static inline bool timer_probe_periodic(timer u, fu32 timeout)
{
  const fu32 sample = now_ms();
  const fu32 previous = local_time[u];
  const fu32 elapsed = sample - previous;
  if (timeout == 0)
  {
    local_time[u] = sample;
    return true;
  }
  if (elapsed < timeout) return false;
  local_time[u] = previous + (elapsed / timeout) * timeout;
  return true;
}


/* Recovery may slow or disable ground reports. A producer-owned gate must
 * also retain the board's compiled maximum rate before bypassing the generic
 * publisher limiter. Acquisition, SD and control timers do not use this. */
static inline bool timer_probe_ground(timer u, fu32 configured_period)
{
  if (configured_period == (fu32)UINT_FAST32_MAX) return false;
  const fu32 minimum = FC_TELEMETRY_PERIOD_MS;
  return timer_probe_periodic(u, configured_period < minimum ? minimum : configured_period);
}


/* Flight state helpers */

static inline state current(void)
{
  return load(&sm.flight, Acq);
}

static inline bool beyond(state bound)
{
  return current() > bound;
}

/* Pure local -> network FLIGHT_STATE mapping (state-split contract, set (a)
 * only). The detailed phase stays in the FC's BOARD_STATE_STATUS. */
static inline gnd_state global_state_of(state local)
{
  switch (local) {
    case Startup:   return G_Startup;
    case Postinit:
    case Armed:     return G_Armed;
    case Launch:    return G_Launch;
    case Ascent:
    case Coast:
    case Apogee:
    case Descent:
    case Reefing:   return G_InFlight;
    case Landed:
    case Recovery:  return G_Landed;

    /* Something went terribly wrong */
    default:        return G_Aborted;
  }
}


static inline gnd_state *to_global_state(state local)
{
  sm.global_state = global_state_of(local);
  return &sm.global_state;
}


/* Single-threaded spinlock */

static inline void fc_lock(spinlock *object)
{
  fu8 unlocked = 0;

  while (!cas_weak(&object->lock, &unlocked, 1, Acq, Rlx))
  {
    unlocked = 0;
    fetch_add(&object->waiters, 1, Rel);
    __asm volatile("" ::: "memory");
    tx_thread_relinquish();
    __asm volatile("" ::: "memory");
    fetch_sub(&object->waiters, 1, Rlx);
  }
}

static inline bool fc_trylock(spinlock *object)
{
  fu8 unlocked = 0;
  return cas_strong(&object->lock, &unlocked, 1, Acq, Rlx);
}

static inline void fc_unlock(spinlock *object)
{
  __asm volatile("" ::: "memory");
  store(&object->lock, 0, Rel);
}

static inline void fc_concede(spinlock *object)
{
  fc_unlock(object);

  if (load(&object->waiters, Acq) > 0)
  {
    __asm volatile("" ::: "memory");
    tx_thread_relinquish();
    __asm volatile("" ::: "memory");
  }
}


/* Logging wrappers */

static inline void message(const char *msg, bool critical)
{
#ifdef SD_AVAILABLE
  if (critical || timer_probe(MessageLocal, rates.sd))
  {
    SedsDataType ty = critical ? SEDS_DT_ORDERED_MESSAGE
                               : SEDS_DT_MESSAGE_DATA;
    sd_append_string(ty, msg);
  }
#endif

  if (critical)
  {
    log_critical(msg);
  }
  else if (timer_probe(MessageRemote, rates.gnd))
  {
    log_msg(msg);
  }
}

/* TODO logging errors without double vsnprintf */

/* A diagnostic for the FC's own log only: kept off the shared radio. */
static inline void
log_metric_local(const char *msg, fi32 metric)
{
#ifdef SD_AVAILABLE
  if (timer_probe(MessageLocal, rates.sd))
  {
    char buf[MAX_METRIC_REPORT_SIZE];
    int n = snprintf(buf, sizeof buf, "%s: %d", msg, metric);
    if (n > 0 && n < sizeof buf)
    {
      sd_append_string(SEDS_DT_MESSAGE_DATA, buf);
    }
  }
#else
  (void)msg;
  (void)metric;
#endif
}

static inline void
log_metric(const char *msg, fi32 metric, bool critical)
{
  char buf[MAX_METRIC_REPORT_SIZE];
  int n = snprintf(buf, sizeof buf, "%s: %d", msg, metric);

  if (n > 0 && n < sizeof buf)
  {
    message(buf, critical);
  }
}


/* Deployment routines */

void deployment_pulse_start(bool reef, bool manual);

static inline bool release_parachute(bool force, bool manual)
{
  if (!manual && !fc_watchdog_can_actuate()) { fc_sd_capture_event(FC_LOG_PYRO_REJECTED, false); return false; }
  if (!force && !beyond(Armed))
  {
    log_metric("PD drogue blocked, state", current(), true);
    fc_sd_capture_event(FC_LOG_PYRO_REJECTED, false); return false;
  }

  if (!force && (g_conf & option(Parachute_Deployed))) { fc_sd_capture_event(FC_LOG_PYRO_REJECTED, false); return false; }
  deployment_pulse_start(false, manual);
#if FC_GROUND_TEST
  if (igt_pyro_dry()) message("IGT dry-run: drogue not fired", true);
#endif
  log_metric("PD approx altitude", svec(0).alt, true);

  sweetbench_start(4, 1);


  return true;
}

static inline bool expand_parachute(bool force, bool manual)
{
  if (!manual && !fc_watchdog_can_actuate()) { fc_sd_capture_event(FC_LOG_PYRO_REJECTED, true); return false; }
  if (!force && !beyond(Launch))
  {
    log_metric("PR reef blocked, state %u", current(), true);
    fc_sd_capture_event(FC_LOG_PYRO_REJECTED, true); return false;
  }
  
  if (!(load(&g_conf, Acq) & option(Parachute_Deployed)))
  {
    message("PR reef blocked: not drogue", true);
    fc_sd_capture_event(FC_LOG_PYRO_REJECTED, true); return false;
  }

  if (!force && (g_conf & option(Parachute_Expanded))) { fc_sd_capture_event(FC_LOG_PYRO_REJECTED, true); return false; }
  deployment_pulse_start(true, manual);
#if FC_GROUND_TEST
  if (igt_pyro_dry()) message("IGT dry-run: main not fired", true);
#endif
  log_metric("PR approx altitude", svec(0).alt, true);

  sweetbench_start(4, 1);


  return true;
}


/* Debug type descriptors */

#if !defined(TELEMETRY_ENABLED) && defined(USB_ENUMERATES)

static inline char *debug_descriptor(SedsDataType logged)
{
  switch (logged) {
    case SEDS_DT_BAROMETER_DATA:  return "BaroRemote";
    case SEDS_DT_GYRO_DATA:       return "GyroRemote";
    case SEDS_DT_ACCEL_DATA:      return "AccelRemote";
    case SEDS_DT_IMU_DATA:        return "IMURemote";
    case SEDS_DT_BAROMETER_LOCAL: return "BaroLocal";
    case SEDS_DT_GYRO_LOCAL:      return "GyroLocal";
    case SEDS_DT_ACCEL_LOCAL:     return "AccelLocal";
    case SEDS_DT_IMU_LOCAL:       return "IMULocal";
    case SEDS_DT_ASCENT_STATE:    return "AscentRemote";
    case SEDS_DT_DESCENT_STATE:   return "DescentRemote";
    case SEDS_DT_ASCENT_LOCAL:    return "AscentLocal";
    case SEDS_DT_DESCENT_LOCAL:   return "DescentLocal";
    case SEDS_DT_EULER_ANGLES:    return "EulerAngles";
    case SEDS_DT_MESSAGE_DATA:    return "MessageData";
    case SEDS_DT_ORDERED_MESSAGE: return "OrderedMessage";
    case SEDS_DT_GENERIC_ERROR:   return "GenericError";
    case SEDS_DT_FLIGHT_STATE:    return "GlobalState";
    case SEDS_DT_FLIGHT_COMMAND:  return "FlightCommand";
    case SEDS_DT_HEARTBEAT:       return "G_Heartbeat";
    case SEDS_DT_GPS_DATA:        return "GPSData";
    case SEDS_DT_GPS_NAV:         return "GPSNav";
    case SEDS_DT_ASCENT_BIASES:   return "AscentBiases";
    default:                      return "SomeRandomData";
  }
}

static inline char *debug_g_state(gnd_state state)
{
  switch (state) {
    case G_Startup:       return "Startup";
    case G_Idle:          return "Idle";
    case G_PreFill:       return "PreFill";
    case G_FillTest:      return "FillTest";
    case G_NitrogenFill:  return "NitrogenFill";
    case G_NitrousFill:   return "NitrousFill";
    case G_Armed:         return "Armed";
    case G_Launch:        return "Launch";
    case G_Ascent:        return "Ascent";
    case G_Coast:         return "Coast";
    case G_Apogee:        return "Apogee";
    case G_Descent:       return "Descent";
    case G_Reefing:       return "Reefing";
    case G_Landed:        return "Landed";
    case G_Recovery:      return "Recovery";
    case G_Aborted:       return "Aborted";
    default:              return "Unknown";
  }
}

#endif /* !TELEMETRY_ENABLED && USB_ENUMERATES */


#endif /* FC_API */
