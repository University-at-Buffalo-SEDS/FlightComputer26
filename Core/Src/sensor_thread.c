#include "flight_state_contract.h"
#include "ground_heartbeat_owner.h"
/* Core/Src/sensor_thread.c */

#include "platform.h"
#include "board_watchdog.h"
#include "fc_watchdog_recovery.h"
#ifdef TELEMETRY_ENABLED
#include "flight_state_cache.h"
#endif
#include "fctypes.h"
#include "fcstructs.h"
#include "FC-Threads.h"
#include "fccommon.h"
#include "fcapi.h"
#include "fc_recovery_owner.h"
#if defined(TELEMETRY_ENABLED) || defined(FAKESTATION)
#include "board_recovery_transport.h"
#endif
#include "fcconfig.h"
#include "sweetbench.h"
#include "fc_monitor_bench.h"
#include "ground_test.h"
#include "thread_comm.h"
#include "baro_reference.h"
#include "cold_ref.h"
#include <math.h>
#include <string.h>

#define id "DI "


TX_THREAD sensor_thread;

measm meas = {0};
volatile uint32_t g_accl_samples;
volatile gps_nav g_gps_nav = {0};
volatile uint32_t g_gps_fix_ms = 0U;
volatile uint32_t g_gps_rx_ms = 0U;

float g_launch_site[3] = {
  LAUNCH_SITE_LAT_DEFAULT, LAUNCH_SITE_LON_DEFAULT, LAUNCH_SITE_SEA_DEFAULT
};

spinlock meas_locks[MEMS_Devices] = {0};

#ifdef GPS_AVAILABLE
static rf_receiver rfboard = {0};
#if BOARD_WATCHDOG_ENABLE
const fc_resume_region fc_resume_distribution[] = {
  FC_RESUME_REGION(rfboard.rail), FC_RESUME_REGION(g_launch_site), { NULL, 0U }
};
#endif
#endif


#if defined (TELEMETRY_ENABLED) || defined(FAKESTATION)
#ifdef TELEMETRY_CMD_COMPAT

static const fc_msg extmap[Compat_Messages] = {
    Postinit_Signal,
    Launch_Signal,

    /* 2..11 retired: the runtime options and their revokes. */
    Invalid_Message, Invalid_Message, Invalid_Message, Invalid_Message,
    Invalid_Message, Invalid_Message, Invalid_Message, Invalid_Message,
    Invalid_Message, Invalid_Message,

    Deploy_Parachute,
    Expand_Parachute,
    Invalid_Message, /* retired: EvaluationRelax */
    Invalid_Message, /* retired: EvaluationFocus */
    Invalid_Message, /* retired: EvaluationAbort (the reset to Startup does it) */
    Reinit_Sensors,
    Reinit_Barometer,
    Reinit_IMU,
    Disable_IMU,
    Advance_State,
    Rewind_State,

    /* 23..28 retired: AbortAfter40/100/250, ReinitAfter15/30/50. */
    Invalid_Message, Invalid_Message, Invalid_Message,
    Invalid_Message, Invalid_Message, Invalid_Message,

    IGT_Enter,
    Invalid_Message, /* retired: IgtLivePyro (a ground test always fires) */
    Invalid_Message, /* retired: IgtDryRun */
    IGT_Exit,
    SD_Retry,
    Kalman_Stop,
    Kalman_Reset,
    Kalman_Start,
    IGT_Thrust,
};
_Static_assert(sizeof extmap / sizeof extmap[0] == Compat_Messages,
               "one entry per compatibility byte");

#define MIN_CMD_SIZE 1

static inline fc_msg decode_cmd(const uint8_t *k)
{
  return *k < Compat_Messages ? extmap[*k] : Invalid_Message;
}

#else /* TELEMETRY_CMD_COMPAT */

#define MIN_CMD_SIZE 4

static inline fc_msg decode_cmd(const uint8_t *k)
{
  return (fc_msg) fc_unmask(U32(k[0], k[1], k[2], k[3]));
}

#endif /* TELEMETRY_CMD_COMPAT */

/* The operator's emergency Deploy/Expand, admitted by sender identity only. */
static inline bool operator_pyro_command(const SedsPacketView *pkt)
{
  if (pkt->ty != SEDS_DT_FLIGHT_COMMAND || pkt->payload == NULL || pkt->payload_len != MIN_CMD_SIZE)
    return false;
  const fc_msg msg = decode_cmd(pkt->payload);
  return msg == Deploy_Parachute || msg == Expand_Parachute;
}
#endif /* TELEMETRY_ENABLED + FAKESTATION */


/* GPS coordinates handling */

/* The stamp-based fix age, averaged into the "GPS interval" report: a large
 * one means the RF board's and the FC's network clocks disagree. */
#ifdef GPS_AVAILABLE
static uint32_t gps_age_sum, gps_age_n;
#endif

static inline bool fetch_real_gps(kf_gps *buf)
{
#ifdef GPS_AVAILABLE

  fc_lock(&rfboard.rflock);
  
  if (!rfboard.updated)
  {
    fc_unlock(&rfboard.rflock);
    return false;
  }

  /* Reordering: RF streams XYZ, KF expects [Z]YX */
  buf->sea = rfboard.coords_buf.z;
  buf->lon = rfboard.coords_buf.y;
  buf->lat = rfboard.coords_buf.x;
  const gps_nav nav = *(const gps_nav *)&rfboard.nav_buf;
  const uint64_t stamp = rfboard.stamp_ms;
  const uint32_t rx = rfboard.rx_ms;

  rfboard.updated = false;

  fc_unlock(&rfboard.rflock);

  /* Fix age from the stamp, in network time (outside the router callback,
   * which must not take the router again). Without network time, or an
   * implausible age, the fix counts as read on arrival. */
  const uint32_t now = now_ms();
#ifdef TELEMETRY_ENABLED
  const uint64_t unix_now = telemetry_unix_ms();
#else
  const uint64_t unix_now = 0ULL;
#endif
  uint32_t age = 0U;
  if (stamp != 0ULL && unix_now >= stamp && unix_now - stamp <= GPS_STAMP_MAX_AGE_MS)
    age = (uint32_t)(unix_now - stamp);
  g_gps_nav = nav;
  g_gps_fix_ms = now - age;
  g_gps_rx_ms = rx;
  gps_age_sum += age; ++gps_age_n;
  return true;

#else
  return false;

#endif
}

/* Ground test: replayed fixes until the replay ends at Landed, then real GPS
 * again. The rail reference follows the replay's pad and is restored. */
static inline bool fetch_gps_data(kf_gps *buf)
{
#if FC_GROUND_TEST && defined(GPS_AVAILABLE)
  static kf_gps real_rail;
  static uint8_t rail_swapped;
  if (igt_gps_simulated())
  {
    if (!igt_gps_fix(&buf->sea, now_ms())) return false;
    timer_update(HeartbeatRF);
    g_gps_fix_ms = g_gps_rx_ms = now_ms();
    g_gps_nav.fix_type = 3U;
    g_gps_nav.h_acc = g_gps_nav.v_acc = g_gps_nav.s_acc = -1.0f;
    if (!rail_swapped) { real_rail = rfboard.rail; rfboard.rail = *buf; rail_swapped = 1U; }
    return true;
  }
  if (rail_swapped)
  {
    rfboard.rail = real_rail;
    rail_swapped = 0U;
  }
#endif
  return fetch_real_gps(buf);
}

static inline fu32
validate_coords(const f_xyz *gps, size_t len, fu32 conf)
{
  if (len != sizeof(f_xyz))
  {
    return fc_mask(GPS_Malformed);
  }

  fc_msg st = fc_mask(GPS_Data_Code);
  bool launch = conf & option(Launch_Requested);
  
  if (launch ? !proxim_lat(gps->x)
             : gps->x > MAX_LAT || gps->x < MIN_LAT)
  {
    st |= Bad_Lattitude;
  }
  if (launch ? !proxim_lon(gps->y)
             : gps->y > MAX_LON || gps->y < MIN_LON)
  {
    st |= Bad_Longtitude;
  }
  if ((conf & option(Vigilant_Mode)) && !beyond(Landed) &&
      (gps->z > MAX_SEA || gps->z < MIN_SEA))
  {
    // Allow for triangulation to gain enough satellites
    // st |= Bad_Sea_Level;
  }

  return st;
}

static inline SedsResult
process_gps_packet(const uint8_t *data, size_t len, uint64_t stamp_ms)
{
#ifdef GPS_AVAILABLE

  sweetbench_catch(10);

  timer_update(HeartbeatRF);

  fu32 cfg = fetch_or(&g_conf, option(GPS_Available), Rlx);
  /* GPS_NAV (RF NAV-PVT): lat, lon, alt, vel_n, vel_e, vel_d, h_acc, v_acc,
   * s_acc, fix_type, num_sv. GPS_DATA (RF firmware before GPS_NAV): lat,
   * lon, alt only: velocity and accuracy unknown (-1), a fix (3). Packet
   * payloads are byte-aligned, not necessarily float-aligned. */
  f_xyz coords;
  float rest[GPS_NAV_FLOATS - 3U] = {0.0f, 0.0f, 0.0f, -1.0f, -1.0f, -1.0f, 3.0f, 0.0f};
  const bool nav = len == GPS_NAV_FLOATS * sizeof(float);
  if (data == NULL || !(nav || len == sizeof(coords)))
  {
    fu32 rep = fc_mask(GPS_Malformed);
    thread_comm_send(rep, TX_NO_WAIT);
    return SEDS_ERR;
  }
  memcpy(&coords, data, sizeof(coords));
  if (nav) memcpy(rest, data + sizeof(coords), sizeof(rest));
  /* A 2D fix holds its altitude: no use to the estimator or the barometer
   * anchor. The station still shows it (its own copy of the packet). */
  if (!(rest[6] >= 3.0f && rest[6] <= 4.0f))
  {
    return SEDS_OK;
  }
  fu32 rep = validate_coords(&coords, sizeof(coords), cfg);

  if (rep != fc_mask(GPS_Data_Code))
  {
    thread_comm_send(rep, TX_NO_WAIT);
    return SEDS_ERR;
  }

  fc_lock(&rfboard.rflock);
  rfboard.coords_buf = coords;
  rfboard.nav_buf.vel_n = rest[0];
  rfboard.nav_buf.vel_e = rest[1];
  rfboard.nav_buf.vel_d = rest[2];
  rfboard.nav_buf.h_acc = rest[3];
  rfboard.nav_buf.v_acc = rest[4];
  rfboard.nav_buf.s_acc = rest[5];
  rfboard.nav_buf.fix_type = (uint8_t)rest[6];
  rfboard.nav_buf.num_sv = rest[7] >= 0.0f && rest[7] <= 255.0f ? (uint8_t)rest[7] : 0U;
  rfboard.stamp_ms = stamp_ms;
  rfboard.rx_ms = now_ms();
  rfboard.updated = true;
  fc_concede(&rfboard.rflock);
  distribution_wake();

  sweetbench_start(10, 50);

#endif /* GPS_AVAILABLE */

  return SEDS_OK;
}

static inline void to_relative_coords(kf_gps *buf)
{
#ifdef GPS_AVAILABLE
  buf->lon = fabsf(buf->lon - rfboard.rail.lon);
  buf->lat = fabsf(buf->lat - rfboard.rail.lat);
#endif
}

/* The newest GPS position: the pad, until Launch (cold_ref.h). */
bool fc_gps_rail(float *lat, float *lon)
{
#ifdef GPS_AVAILABLE
  if (!(load(&g_conf, Acq) & option(GPS_Available)) || g_gps_fix_ms == 0U) return false;
  *lat = rfboard.rail.lat;
  *lon = rfboard.rail.lon;
  return !(*lat == 0.0f && *lon == 0.0f);
#else
  (void)lat; (void)lon;
  return false;
#endif
}


static inline void
watch_for_gps_packets(fu32 conf, fu32 *acc, fu32 *ctr)
{
#ifdef GPS_AVAILABLE

  if ((conf & option(GPS_Available)) && fetch_gps_data(&meas.gps))
  {
    *acc += timer_exchange(GPSWatchdog);

    if (!within(rfboard.rail.lat - meas.gps.lat, GPS_RAIL_TOLER) ||
        !within(rfboard.rail.lon - meas.gps.lon, GPS_RAIL_TOLER))
    {
      const float rep[2] = {meas.gps.lat, meas.gps.lon};
      char buf[MAX_METRIC_MESSAGE_SIZE] = id "new GPS reference: ";

      seds_ftoa4(buf + strlen(buf), (fu16)(sizeof(buf) - strlen(buf)), rep, 2);
      message(buf, true);
    }

    rfboard.rail = meas.gps;

    /* The barometer's GPS anchor, on the pad only (baro_reference.h). */
    /* A fix whose reported vertical accuracy is poor does not move the
     * anchor (unknown accuracy, NMEA: the gate in baro_ref_gps stands in). */
    if ((g_gps_nav.v_acc < 0.0f || g_gps_nav.v_acc <= BARO_GPS_MAX_VACC_M) &&
        baro_ref_gps(meas.gps.sea, now_ms(),
                     current() < Launch && !(conf & option(Launch_Requested))))
      log_metric(id "baro zero GPS alt dm", (fi32)(baro_gps.alt * 10.0f), true);

    if (++*ctr % 61 == 0 /* Golang! */)
    {
      float avg = *(float *)acc / *(float *)ctr;
      log_metric(id "GPS interval", (fi32) avg, false);
      if (gps_age_n)
      {
        log_metric(id "GPS stamp age ms", (fi32)(gps_age_sum / gps_age_n), false);
        gps_age_sum = gps_age_n = 0U;
      }
    }
  }

#endif /* GPS_AVAILABLE */
}


/* General packet handling */

#if defined(TELEMETRY_ENABLED) || defined(FAKESTATION)

volatile uint32_t g_network_flight_commands_received
    __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_network_flight_commands_accepted
    __attribute__((used, externally_visible)) = 0U;
volatile uint32_t g_last_network_flight_command_id
    __attribute__((used, externally_visible)) = 0U;

static inline SedsResult
dispatch_flight_cmd(const uint8_t *data, size_t len)
{
  fc_msg msg;
  UINT st = TX_SUCCESS;

  msg = decode_cmd(data);

  g_network_flight_commands_received++;
  g_last_network_flight_command_id = data[0];

  if (msg == Invalid_Message || !fc_recovery_command_admissible((uint32_t)msg, false))
  {
    st = INVALID_MESSAGE_STATUS;
  }
  else
  {
    /* The queue message carries its network origin. */
    st = thread_comm_send_network(msg);
  }

  if (st == TX_SUCCESS)
  {
    g_network_flight_commands_accepted++;
  }

  /* An invalid or unadmitted command is refused for good: acknowledge it so
   * it is not retransmitted (and run late). A full queue is retried. */
  if (st == INVALID_MESSAGE_STATUS) ++g_reliable_refusal_count;
  return st == TX_SUCCESS || st == INVALID_MESSAGE_STATUS ? SEDS_OK : SEDS_ERR;
}

static inline SedsResult pulse_ground(void)
{
  sweetbench_catch(11);
  timer_update(HeartbeatGND);
  sweetbench_start(11, 100);
  return SEDS_OK;
}

/* Station-set launch site, applied only on the pad; the reply is the site
 * in use either way, so the station can confirm or resend. */
static inline SedsResult update_launch_site(const uint8_t *data, size_t len)
{
  float site[3];
  if (data == NULL || len != sizeof site) return SEDS_OK;
  memcpy(site, data, sizeof site);
  if (!(load(&g_conf, Acq) & option(Launch_Requested)) && !beyond(Armed) &&
      !igt_sim_running() && within(site[0], 90.0f) && within(site[1], 180.0f) &&
      site[2] >= -500.0f && site[2] <= 9000.0f)
    memcpy(g_launch_site, site, sizeof site);
  log_f32(SEDS_DT_LAUNCH_SITE, 3, g_launch_site);
  return SEDS_OK;
}

static inline SedsResult
update_ascent_biases(const uint8_t *data, size_t len)
{
  /* Malformed or in-flight biases are refused for good, yet acknowledged. */
  if (data == NULL || len != sizeof(ekf_bias))
  {
    ++g_reliable_refusal_count;
    return SEDS_OK;
  }

  if (load(&g_conf, Acq) & option(Launch_Requested))
  {
    message(id "biases blocked: flight", true);
    ++g_reliable_refusal_count;
    return SEDS_OK;
  }

  /* Copy before typed access: the network buffer may be unaligned. */
  ekf_bias biases;
  memcpy(&biases, data, sizeof(biases));

  /* TODO Bias validation? */

  for (fu8 k = 0; k < STATE_HISTORY; ++k)
  {
    svec(k).bias = biases;
  }

  imedsv.bias = biases;

  fetch_or(&g_conf, option(Manual_Biases), Rel);

  return SEDS_OK;
}

/* A station flight command runs once. The SDK forgets a packet ID after 16
 * newer packets, while the station re-sends an unacknowledged command for up
 * to 4.8 s, so a late copy (same sender, station timestamp and bytes) would
 * run again: a second Deploy/Expand pulse once the first ended, a second
 * state step. The last 16 commands the FC has taken are remembered for longer
 * than one would still pass as fresh (15 s); a repeat is acknowledged, not
 * applied. A deliberate re-press carries a new station timestamp and runs. */
#define FLIGHT_CMD_SEEN 16U
#define FLIGHT_CMD_SEEN_MS 16000U
volatile uint32_t g_flight_cmd_repeats_dropped;
static bool flight_cmd_repeat(const SedsPacketView *pkt, bool remember)
{
  static struct { uint64_t stamp; uint32_t key, tick; uint16_t epoch; } seen[FLIGHT_CMD_SEEN];
  uint32_t key = 2166136261u;
  for (size_t i = 0; i < pkt->sender_len; ++i) key = (key ^ (uint8_t)pkt->sender[i]) * 16777619u;
  for (size_t i = 0; i < pkt->payload_len; ++i) key = (key ^ pkt->payload[i]) * 16777619u;
  const uint32_t now = HAL_GetTick() | 1U; /* 0 marks an empty slot */
  if (remember)
  {
    /* An empty or expired slot first, else the oldest live one. */
    unsigned slot = 0U; uint32_t oldest = 0U;
    for (unsigned i = 0; i < FLIGHT_CMD_SEEN; ++i)
    {
      const uint32_t age = seen[i].tick ? now - seen[i].tick : UINT32_MAX;
      if (age >= FLIGHT_CMD_SEEN_MS) { slot = i; break; }
      if (age > oldest) { oldest = age; slot = i; }
    }
    seen[slot].stamp = pkt->timestamp; seen[slot].epoch = pkt->time_epoch;
    seen[slot].key = key; seen[slot].tick = now;
    return false;
  }
  for (unsigned i = 0; i < FLIGHT_CMD_SEEN; ++i)
    if (seen[i].tick && seen[i].stamp == pkt->timestamp && seen[i].epoch == pkt->time_epoch &&
        seen[i].key == key &&
        now - seen[i].tick < FLIGHT_CMD_SEEN_MS)
      return true;
  return false;
}

static inline SedsResult
implicit_postinit(const uint8_t *data, size_t len)
{
  static bool armed_postinit_pending;
  static uint32_t armed_postinit_epoch;
  const uint32_t epoch = fc_recovery_epoch();
  if (armed_postinit_epoch != epoch) {
    armed_postinit_pending = false;
    armed_postinit_epoch = epoch;
  }
  if (data == NULL || len != sizeof(uint8_t) || network_flight_state(*data) < 0)
  {
    return SEDS_HANDLER_ERROR;
  }
  if (*data != G_Armed)
  {
    /* Only Armed requests anything here. A held sequence (the manual Stop
     * latched by the Abort that precedes the station's FLIGHT_STATE=15) must
     * not withhold the receipt of a write that asks for nothing: the station
     * re-sent it for its whole 4.8 s window on every Abort. */
    armed_postinit_pending = false;
    return SEDS_OK;
  }
  if (fc_recovery_holds_sequence()) return SEDS_IO;
  if (!armed_postinit_pending && current() < Postinit &&
      !(g_conf & option(Postinit_Requested)))
  {
    fc_msg post = fc_mask(Postinit_Signal);
    if (thread_comm_send(post, TX_NO_WAIT) != TX_SUCCESS)
      return SEDS_IO;
    armed_postinit_pending = true;
  }

  return SEDS_OK;
}

/* Managed FLIGHT_STATE updates are delivered through this callback, even when
 * their schema endpoints do not include FLIGHT_CONTROLLER. Acknowledge only
 * after the recovery queue has accepted the intended Postinit request. */
SedsResult flight_state_cache_apply_network_update(const SedsPacketView *packet)
{
  if (packet == NULL || packet->ty != SEDS_DT_FLIGHT_STATE)
    return SEDS_HANDLER_ERROR;
  /* persist_update calls this only for an authorized, in-order write: the
   * station's Aborted, with its original stamp, for a cold boot's check. */
  if (packet->payload != NULL && packet->payload_len == 1U && packet->payload[0] == 15U)
    cold_ref_station_aborted(packet->time_epoch, packet->timestamp);
  return implicit_postinit(packet->payload, packet->payload_len);
}

static SedsResult on_fc_packet_impl(const SedsPacketView *pkt, void *_)
{
  if (!pkt || !pkt->sender || !pkt->sender_len)
  {
    return SEDS_HANDLER_ERROR;
  }

  // led_toggle(LED1_PORT, LED1_PIN);
  /* A refused delivery (this FC's own report, a stale or unready station
   * write, an unadmitted controller update) is never applied, but failing it
   * withheld the SDK receipt: the sender retransmitted it forever. */
  if ((pkt->ty == SEDS_DT_FLIGHT_STATE && !board_recovery_managed_update_allowed(pkt)) ||
      ((pkt->ty == SEDS_DT_FLIGHT_COMMAND || pkt->ty == SEDS_DT_ASCENT_BIASES ||
        pkt->ty == SEDS_DT_LAUNCH_SITE) &&
       !(operator_pyro_command(pkt) ? board_recovery_operator_pyro_allowed(pkt)
                                    : board_recovery_controller_update_allowed(pkt))))
  {
    ++g_reliable_refusal_count;
    return SEDS_OK;
  }

  switch (pkt->ty)
  {
    case SEDS_DT_HEARTBEAT:
      return ground_heartbeat_owner_matches(pkt->sender, pkt->sender_len)
                 ? pulse_ground() : SEDS_OK;
    case SEDS_DT_FLIGHT_STATE:
      /* An older station write than the last applied one asks for nothing. */
      if (flight_state_cache_order(pkt, false)) return SEDS_OK;
      return implicit_postinit(pkt->payload, pkt->payload_len);
    case SEDS_DT_GPS_NAV:
    case SEDS_DT_GPS_DATA:
      return process_gps_packet(pkt->payload, pkt->payload_len,
                                pkt->time_epoch != 0U ? pkt->timestamp : 0ULL);
    case SEDS_DT_FLIGHT_COMMAND:
      if (flight_cmd_repeat(pkt, false))
      {
        ++g_flight_cmd_repeats_dropped;
        return SEDS_OK;
      }
      {
        const SedsResult result = dispatch_flight_cmd(pkt->payload, pkt->payload_len);
        /* Taken or refused for good; a full queue is retried. */
        if (result == SEDS_OK) (void)flight_cmd_repeat(pkt, true);
        return result;
      }
    case SEDS_DT_ASCENT_BIASES:
      return update_ascent_biases(pkt->payload, pkt->payload_len);
    case SEDS_DT_LAUNCH_SITE:
      return update_launch_site(pkt->payload, pkt->payload_len);
    case SEDS_DT_AV_BAY_UNDERGLOW:
    case SEDS_DT_FLIGHT_BUZZER:
      /* The registered network-variable callback already validated/applied
       * these values. Do not reject them again in the endpoint dispatcher:
       * that would suppress the first end-to-end receipt after delivery. */
      return (pkt->payload != NULL && pkt->payload_len == 1U)
                 ? SEDS_OK : SEDS_HANDLER_ERROR;
  }

  /* Endpoint fan-out (the station ABORT names FLIGHT_CONTROLLER; its own
   * handler owns it): not this dispatcher's type, nothing to apply. */
  return SEDS_OK;
}

/* Retain the actual endpoint failure, separate from transport backpressure. */
volatile uint32_t g_fc_endpoint_error_type;
volatile int32_t g_fc_endpoint_error_result;
SedsResult on_fc_packet(const SedsPacketView *pkt, void *user)
{
#if FC_GROUND_TEST
  /* Integrated ground test, thrust source: the station controller only (the
   * LAUNCH_SITE admission). Best effort (the station resends what the status
   * lacks): a refused or stale payload is dropped, never failed back. */
  if (pkt != NULL && pkt->ty == SEDS_DT_GT_THRUST)
  {
    if (!board_recovery_controller_update_allowed(pkt)) ++g_reliable_refusal_count;
    else (void)igt_thrust_packet(pkt->payload, pkt->payload_len);
    return SEDS_OK;
  }
#endif
  const SedsResult result = on_fc_packet_impl(pkt, user);
  if (result != SEDS_OK) {
    g_fc_endpoint_error_type = pkt != NULL ? pkt->ty : 0U;
    g_fc_endpoint_error_result = (int32_t)result;
  }
  return result;
}

#endif /* TELEMETRY_ENABLED + FAKESTATION */


/* On-board sensor data validation */

static inline void
maybe_report_measm(fu32 conf, fc_msg code, devid kind)
{
  extern atomic_uint_fast16_t devctr_if[];

  if (!(conf & option(Using_Ascent_KF)) && kind == IMU)
  {
    return;
  }

  fu16 ctr = load(&devctr_if[kind], Rlx);

  if (code == fc_mask(Sensor_Measm_Code))
  {
    if ((conf & option(Reset_Failures)) && ctr > 0
        && fetch_sub(&devctr_if[kind], 1, Rel) == 0)
    {
      store(&devctr_if[kind], 0, Rel);
    }
  }
  else if (ctr <= TO_ABORT)
  {
    fetch_add(&devctr_if[kind], 1, Rel);

    if (conf & option(Measm_Reports))
    {
      thread_comm_send(code, TX_NO_WAIT);
    }
  }
}

static inline bool
validate_gyro(const f_xyz *gyro, fu32 conf)
{
  fc_msg code = fc_mask(Sensor_Measm_Code);

  if (gyro->x > MAX_DPS || gyro->x < MIN_DPS)
  {
    code |= Bad_Attitude_X;
  }
  if (gyro->y > MAX_DPS || gyro->y < MIN_DPS)
  {
    code |= Bad_Attitude_Y;
  }
  if (gyro->z > MAX_DPS || gyro->z < MIN_DPS)
  {
    code |= Bad_Attitude_Z;
  }

  maybe_report_measm(conf, code, IMU);

  return code == fc_mask(Sensor_Measm_Code);
}

static inline bool
validate_accl(const f_xyz *accl, fu32 conf)
{
  fc_msg code = fc_mask(Sensor_Measm_Code);

  if (accl->x > MAX_ACC || accl->x < MIN_ACC)
  {
    code |= Bad_Accel_X;
  }
  if (accl->y > MAX_ACC || accl->y < MIN_ACC)
  {
    code |= Bad_Accel_Y;
  }
  if (accl->z > MAX_ACC || accl->z < MIN_ACC)
  {
    code |= Bad_Accel_Z;
  }

  maybe_report_measm(conf, code, IMU);

  return code == fc_mask(Sensor_Measm_Code);
}

static inline bool
validate_baro(const baro *baro, fu32 conf)
{
  fc_msg code = fc_mask(Sensor_Measm_Code);

  if (baro->prs > MAX_PRS || baro->prs < MIN_PRS)
  {
    code |= Bad_Pressure;
  }
  if (baro->alt > MAX_ALT || baro->alt < MIN_ALT)
  {
    code |= Bad_Altitude;
  }

  maybe_report_measm(conf, code, Baro);

  return code == fc_mask(Sensor_Measm_Code);
}

static inline conditional fu8
validate_all(const measm *buf, fu32 conf)
{
  return validate_baro(&buf->baro, conf) +
         validate_gyro(&buf->gyro, conf) +
         validate_accl(&buf->accl, conf);
}


/* Measurement logging */

static inline bool maybe_log_measm(devid dev, const void *buf)
{
  static const log_lookup mems[MEMS_Devices] = {
    [IMU]  = {  .tim_sd = IMULocal, 
                .tim_gnd = IMURemote,
                .size = 6,
                .kind_sd = SEDS_DT_IMU_LOCAL,
                .kind_gnd = SEDS_DT_IMU_DATA  },
    [Baro] = {  .tim_sd = BaroLocal,
                .tim_gnd = BaroRemote,
                .size = 3,
                .kind_sd = SEDS_DT_BAROMETER_LOCAL,
                .kind_gnd = SEDS_DT_BAROMETER_DATA  },
  };

  bool recorded = false;

#if FC_GROUND_TEST
  /* Replayed values go out only as SIM_SAMPLE; the normal types keep the
   * real sensors (IMU: accl then gyro, contiguous like meas). */
  if (igt_sim_running())
  {
    igt_publish(dev == IMU ? IGT_KIND_IMU : IGT_KIND_BARO, (const float *)buf,
                mems[dev].size, now_ms());
    buf = dev == IMU ? igt_real_imu() : igt_real_baro();
  }
#endif

#ifdef SD_AVAILABLE
  if (timer_probe(mems[dev].tim_sd, rates.sd))
  {
    sd_append_f32(mems[dev].kind_sd, buf, mems[dev].size);
    recorded = true;
  }
#endif

  const fu32 ground_period = rates.gnd;
  bool central_baro_gate = false;
#ifdef TELEMETRY_ENABLED
  /* Fresh barometer frames already pass the shared per-type rate limiter.
   * A second independent phase can consume a due turn before publication.
   * Keep producer gating for deliberate recovery slowdowns and for the IMU's
   * much faster acquisition path. The configured telemetry cap is unchanged. */
  central_baro_gate = dev == Baro && ground_period <= FC_TELEMETRY_PERIOD_MS;
#endif
  if (central_baro_gate)
  {
    /* Upstream central gate remains authoritative for fresh barometer data. */
    log_f32(mems[dev].kind_gnd, mems[dev].size, buf);
    recorded = true;
  }
  else if (timer_probe_ground(mems[dev].tim_gnd, ground_period))
  {
    /* IMU/recovery reports own one phase-anchored producer gate. */
    log_periodic_f32(mems[dev].kind_gnd, mems[dev].size, buf);
    recorded = true;
  }

  return recorded;
}


/* Distribution for Ascent */

static inline void for_ascent_update(fu32 conf)
{
  baro baro_suspect;

  if (try_fetch_baro(&baro_suspect) && validate_baro(&baro_suspect, conf))
  {
    fc_lock(&meas_locks[Baro]);
    meas.baro = baro_suspect;
    fc_concede(&meas_locks[Baro]);
  }
  else
  {
    /* Staged: only a barometer sample (or a wake from the evaluator
     * clearing the stage) has work for this pass. */
    dma_wait_for_samples(DMA_BARO_MASK);
    return;
  }

  tx_event_flags_set(&eval_stage, Baro_Mask, TX_OR);

  maybe_log_measm(Baro, &meas.baro);

  sweetbench_catch(8);
}

static inline void for_ascent_predict(fu32 conf, fu8 *imu)
{
  static f_xyz accum_gyro, accum_accl;

  f_xyz suspect_gyro, suspect_accl;

  sweetbench_start(8);

  /* Sensor acquisition/publication must not depend on an IMU prediction
   * completing. A missing IMU must not freeze otherwise healthy barometry. */
  baro live_baro;
  if (try_fetch_baro(&live_baro) && validate_baro(&live_baro, conf))
  {
    fc_lock(&meas_locks[Baro]);
    meas.baro = live_baro;
    fc_concede(&meas_locks[Baro]);
    /* Retain the update for the evaluator's next barometer stage. */
    tx_event_flags_set(&eval_stage, Baro_Mask, TX_OR);
    maybe_log_measm(Baro, &meas.baro);
  }

  if (try_fetch_gyro(&suspect_gyro) && validate_gyro(&suspect_gyro, conf))
  {
    accum_gyro = suspect_gyro;
    *imu |= Gyro_Mask;
  }

  if (try_fetch_accl(&suspect_accl) && validate_accl(&suspect_accl, conf))
  {
    accum_accl = suspect_accl;
    *imu |= Accl_Mask;
  }

  if (*imu != (Gyro_Mask | Accl_Mask))
  {
    dma_wait_for_samples(DMA_SENSOR_MASKS);
    return;
  }

  fc_lock(&meas_locks[IMU]);

  meas.accl = accum_accl;
  ++g_accl_samples;
  meas.gyro = accum_gyro;

  fc_concede(&meas_locks[IMU]);

  tx_event_flags_set(&eval_stage, Gyro_Mask | Accl_Mask, TX_OR);

  *imu &= ~(Gyro_Mask | Accl_Mask);

  maybe_log_measm(IMU, &meas.accl);
}


/* Distribution for Descent: publish each fresh barometer sample (and GPS
 * fix) and let the estimator (evaluation thread) run the descent filter and
 * the state machine on it, as it does in ascent. */

/* Ascent: GPS fixes still arrive. The estimator takes their velocity late in
 * the climb, their altitude with the barometer out, and steps on them with
 * the IMU silent; it waits for the flag only then. */
static inline void ascent_gps(fu32 conf)
{
#if FC_GROUND_TEST
  if (((conf & option(GPS_Available)) || igt_gps_simulated()) &&
      fetch_gps_data(&meas.gps))
#else
  if ((conf & option(GPS_Available)) && fetch_gps_data(&meas.gps))
#endif
  {
    to_relative_coords(&meas.gps);
    if (!(conf & option(Vigilant_Mode))) tx_event_flags_set(&eval_stage, EVAL_STAGE_GPS, TX_OR);
  }
}

static inline void descent_publish(fu32 conf)
{
  ULONG stage = 0;
  f_xyz accl;

  sweetbench_start(9);

  if (try_fetch_baro(&meas.baro))
  {
    stage |= Baro_Mask;
    maybe_log_measm(Baro, &meas.baro);
  }

  /* The accelerometer: its magnitude is the descent filter's input. */
  if (try_fetch_accl(&accl) && validate_accl(&accl, conf))
  {
    fc_lock(&meas_locks[IMU]);
    meas.accl = accl;
    ++g_accl_samples;
    fc_concede(&meas_locks[IMU]);
    stage |= Accl_Mask;
  }

#if FC_GROUND_TEST
  if (((conf & option(GPS_Available)) || igt_gps_simulated()) &&
      fetch_gps_data(&meas.gps))
#else
  if ((conf & option(GPS_Available)) && fetch_gps_data(&meas.gps))
#endif
  {
    to_relative_coords(&meas.gps);

    if (!(conf & option(Vigilant_Mode)))
    {
      stage |= EVAL_STAGE_GPS;
    }
  }

  if (stage != 0U)
  {
    tx_event_flags_set(&eval_stage, stage, TX_OR);
    sweetbench_catch(9);
  }
  else dma_wait_for_samples(DMA_BARO_MASK | DMA_ACCL_MASK); /* GPS wakes via distribution_wake */
}


/* Stage 0 of fill sequence */

static inline void data_streaming_mode(void)
{
  fu32 acc_baro = 0.0f, acc_gps = 0.0f;
  fu32 ctr_baro = 0, ctr_gps = 0;
  fu32 conf = 0, imu = 0;

  timer_update(Auxiliary);

  while (!(!fc_recovery_holds_sequence() &&
            (fc_watchdog_can_actuate() || fc_recovery_requires_new_flight()) &&
            ((conf & option(Postinit_Requested)) || (conf & option(Launch_Requested)))))
  {
    board_watchdog_progress(BOARD_WATCHDOG_ACQUISITION | BOARD_WATCHDOG_SAFETY);
    const bool fresh_gyro = try_fetch_gyro(&meas.gyro);
    if (fresh_gyro)
    {
      imu |= Gyro_Mask;
      validate_gyro(&meas.gyro, conf);
    }
    const bool fresh_accel = try_fetch_accl(&meas.accl);
    if (fresh_accel)
    {
      imu |= Accl_Mask;
      validate_accl(&meas.accl, conf);
    }
    const bool fresh_baro = try_fetch_baro(&meas.baro);
    if (fresh_baro)
    {
      validate_baro(&meas.baro, conf);
      maybe_log_measm(Baro, &meas.baro);

      acc_baro += timer_exchange(Auxiliary);

      if (++ctr_baro % 61 == 0 /* Golang! */)
      {
        float avg = (float)acc_baro / (float)ctr_baro;
        log_metric_local(id "Baro interval", (fi32) avg);
      }
    }
    if ((imu & (Accl_Mask | Gyro_Mask)) && maybe_log_measm(IMU, &meas.accl))
    {
      imu = 0;
    }
    fc_monitor_bench_sample(fresh_gyro, fresh_accel, fresh_baro);
    watch_for_gps_packets(conf, &acc_gps, &ctr_gps);
    /* A cold boot's airborne check (cold_ref.h): live samples only. */
    if (cold_ref_check_pending())
    {
      cold_ref_check_gps(g_gps_fix_ms, meas.gps.sea, meas.gps.lat, meas.gps.lon);
      cold_ref_check_step(fresh_accel ? &meas.accl.x : NULL,
                          fresh_baro ? meas.baro.prs : NAN);
    }

    dma_wait_for_samples(DMA_SENSOR_MASKS);

    conf = load(&g_conf, Acq);
  }
}


/* Stage 1 of fill sequence */

static inline void post_initialization(void)
{
  const uint32_t epoch = fc_recovery_epoch();
  if (!fc_recovery_postinit_allowed(epoch)) return;
  f_xyz accl_acc = {0};
  fu32 accl_ctr = 0, gps_ctr = 0, gps_acc = 0;

  timer_update(Auxiliary);

  while (!(timer_fetch(Auxiliary) > POSTINIT_DURATION || !fc_recovery_postinit_allowed(epoch)))
  {
    fu32 conf = load(&g_conf, Acq);
    board_watchdog_progress(BOARD_WATCHDOG_ACQUISITION | BOARD_WATCHDOG_SAFETY);

    if (try_fetch_accl(&meas.accl))
    {
      maybe_log_measm(IMU, &meas.accl);

      if (validate_accl(&meas.accl, conf))
      {
        accl_acc.x += meas.accl.x;
        accl_acc.y += meas.accl.y;
        accl_acc.z += meas.accl.z;
        ++accl_ctr;
      }
    }
    /* Postinit collects acceleration biases without stopping live pressure. */
    if (try_fetch_baro(&meas.baro))
    {
      validate_baro(&meas.baro, conf);
      maybe_log_measm(Baro, &meas.baro);
    }
    watch_for_gps_packets(conf, &gps_acc, &gps_ctr);

    dma_wait_for_samples(DMA_BARO_MASK | DMA_ACCL_MASK);
  }

  if (!fc_recovery_postinit_allowed(epoch)) return;
  if (accl_ctr == 0U)
  {
    const uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (fc_recovery_postinit_allowed(epoch))
      fetch_and(&g_conf, ~option(Postinit_Requested), Rel);
    __set_PRIMASK(mask);
    message(id "postinit failed: no acceleration samples; telemetry continues", true);
    return;
  }
  accl_acc.x /= accl_ctr;
  accl_acc.y /= accl_ctr;
  accl_acc.z /= accl_ctr;

  if (accel_to_quaternion(&accl_acc, epoch))
    message(id "armed; await launch", true);
}


/* Task */

static inline void fill_sequence_states(void)
{
  fu32 conf;
  fc_msg cmd = fc_mask(Reinit_Sensors);

  do
  {
    data_streaming_mode();
    message(id "left streaming mode", true);

    conf = load(&g_conf, Acq);

    if (conf & option(Postinit_Requested))
    {
      thread_comm_send(cmd, TX_NO_WAIT);
      post_initialization();
    }
  }
  while (!(!fc_recovery_inhibits_pyro() && fc_watchdog_can_actuate() &&
            beyond(Startup) && (conf & option(Launch_Requested))));

  /* Ignition is owned by the Valve and Actuator boards; the FC only follows
   * Launch into flight mode. */
  if (fc_recovery_inhibits_pyro()) return;
  /* A cold boot resumed in the air (cold_ref.h) also leaves here: no
   * ignition happened. */
  message(g_fc_cold_resumed ? id "cold resume; flight mode" : id "ignition; flight mode", true);
}

void sensor_thread_entry(ULONG _)
{
  fu8 imu = 0;
  fu32 conf;

  if (!g_fc_watchdog_resumed && fc_watchdog_can_actuate()) {
    fill_sequence_states();
  }
  while (!fc_watchdog_can_actuate() && !fc_recovery_requires_new_flight()) {
    data_streaming_mode();
    board_watchdog_progress(BOARD_WATCHDOG_ACQUISITION | BOARD_WATCHDOG_SAFETY);
    tx_thread_sleep(TX_TIMER_TICKS_PER_SECOND / 4U);
  }
  for (;;)
  {
    if (!fc_watchdog_can_actuate() || fc_recovery_inhibits_pyro() ||
        (current() <= Armed && !(g_conf & option(Launch_Requested)))) {
      fill_sequence_states();
      imu = 0U;
      continue;
    }
    conf = load(&g_conf, Acq);
    board_watchdog_progress(BOARD_WATCHDOG_ACQUISITION);
    /* A resume still being checked times out here too: in ascent with the
     * IMU, barometer and GPS all silent the evaluator never runs, and the
     * check would otherwise stay pending instead of reporting NO_BARO. */
    (void)fc_watchdog_resume_poll(now_ms());
    if (conf & option(Eval_Abort_Flag)) board_watchdog_progress(BOARD_WATCHDOG_SAFETY);

    if (conf & option(Using_Ascent_KF))
    {
      ascent_gps(conf);
      thread_comm_ascent_staged()
           ? for_ascent_update(conf)
           : for_ascent_predict(conf, &imu);
    }
    else descent_publish(conf);
  }
}

UINT create_sensor_thread(TX_BYTE_POOL *byte_pool)
{
  UINT st;
  CHAR *pointer;

  const char *critical = "creation failure:";

  st = tx_byte_allocate(byte_pool, (VOID **)&pointer,
                        SENSOR_STACK_BYTES, TX_NO_WAIT);

  if (st != TX_SUCCESS)
  {
    log_err(id "stack %s %u", critical, st);
    return FC_INIT_FAILED;
  }

  st = tx_thread_create(&sensor_thread,
                        "Sensor",
                        sensor_thread_entry,
                        SENSOR_INPUT,
                        pointer,
                        SENSOR_STACK_BYTES,
                        SENSOR_PRIORITY,
                        /* No preemption threshold */
                        SENSOR_PRIORITY,
                        TX_NO_TIME_SLICE,
                        TX_AUTO_START);

  if (st != TX_SUCCESS)
  {
    log_err(id "task %s %u", critical, st);
    return FC_INIT_FAILED;
  }

  return TX_SUCCESS;
}
