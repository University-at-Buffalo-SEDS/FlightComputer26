/* Core/Src/kalman.c */

#include "platform.h"
#include "board_watchdog.h"
#include "fc_watchdog_recovery.h"
#include "fctypes.h"
#include "fcstructs.h"
#include "FC-Threads.h"
#include "fccommon.h"
#include "fcapi.h"
#include "fc_recovery_owner.h"
#include "fcconfig.h"
#include "sweetbench.h"
#include "testing.h"
#include "fc_monitor_bench.h"
#include "thread_comm.h"

/* CMSIS arm_sin_f32/arm_cos_f32, arithmetic unchanged, reading a quarter
 * of CMSIS's 513-entry sinTable_f32: entry i (0..512) is q[i] for i <= 128,
 * q[256 - i] up to 256 and the negation of entry i - 256 above (the CMSIS
 * table is exactly symmetric, signed zeros included). */
static const float sin_quarter[129] = {
  0.00000000f, 0.01227154f, 0.02454123f, 0.03680722f,
  0.04906767f, 0.06132074f, 0.07356456f, 0.08579731f,
  0.09801714f, 0.11022221f, 0.12241068f, 0.13458071f,
  0.14673047f, 0.15885814f, 0.17096189f, 0.18303989f,
  0.19509032f, 0.20711138f, 0.21910124f, 0.23105811f,
  0.24298018f, 0.25486566f, 0.26671276f, 0.27851969f,
  0.29028468f, 0.30200595f, 0.31368174f, 0.32531029f,
  0.33688985f, 0.34841868f, 0.35989504f, 0.37131719f,
  0.38268343f, 0.39399204f, 0.40524131f, 0.41642956f,
  0.42755509f, 0.43861624f, 0.44961133f, 0.46053871f,
  0.47139674f, 0.48218377f, 0.49289819f, 0.50353838f,
  0.51410274f, 0.52458968f, 0.53499762f, 0.54532499f,
  0.55557023f, 0.56573181f, 0.57580819f, 0.58579786f,
  0.59569930f, 0.60551104f, 0.61523159f, 0.62485949f,
  0.63439328f, 0.64383154f, 0.65317284f, 0.66241578f,
  0.67155895f, 0.68060100f, 0.68954054f, 0.69837625f,
  0.70710678f, 0.71573083f, 0.72424708f, 0.73265427f,
  0.74095113f, 0.74913639f, 0.75720885f, 0.76516727f,
  0.77301045f, 0.78073723f, 0.78834643f, 0.79583690f,
  0.80320753f, 0.81045720f, 0.81758481f, 0.82458930f,
  0.83146961f, 0.83822471f, 0.84485357f, 0.85135519f,
  0.85772861f, 0.86397286f, 0.87008699f, 0.87607009f,
  0.88192126f, 0.88763962f, 0.89322430f, 0.89867447f,
  0.90398929f, 0.90916798f, 0.91420976f, 0.91911385f,
  0.92387953f, 0.92850608f, 0.93299280f, 0.93733901f,
  0.94154407f, 0.94560733f, 0.94952818f, 0.95330604f,
  0.95694034f, 0.96043052f, 0.96377607f, 0.96697647f,
  0.97003125f, 0.97293995f, 0.97570213f, 0.97831737f,
  0.98078528f, 0.98310549f, 0.98527764f, 0.98730142f,
  0.98917651f, 0.99090264f, 0.99247953f, 0.99390697f,
  0.99518473f, 0.99631261f, 0.99729046f, 0.99811811f,
  0.99879546f, 0.99932238f, 0.99969882f, 0.99992470f,
  1.00000000f
};

static float sin_table(unsigned i)
{
  const unsigned j = i > 256u ? i - 256u : i;
  const float v = sin_quarter[j <= 128u ? j : 256u - j];
  return i > 256u ? -v : v;
}

/* The CMSIS bodies verbatim but for the table reads, and not inlined, so
 * they compile exactly as Drivers/CMSIS/DSP/Source/FastMathFunctions did. */
__attribute__((noinline)) float fc_sin(float x)
{
  float32_t sinVal, fract, in;                   /* Temporary input, output variables */
  uint16_t index;                                /* Index variable */
  float32_t a, b;                                /* Two nearest output values */
  int32_t n;
  float32_t findex;

  /* input x is in radians */
  /* Scale input to [0 1] range from [0 2*PI] , divide input by 2*pi */
  in = x * 0.159154943092f;

  /* Calculation of floor value of input */
  n = (int32_t) in;

  /* Make negative values towards -infinity */
  if (in < 0.0f)
  {
    n--;
  }

  /* Map input value to [0 1] */
  in = in - (float32_t) n;

  /* Calculation of index of the table */
  findex = (float32_t)FAST_MATH_TABLE_SIZE * in;
  index = (uint16_t)findex;

  /* when "in" is exactly 1, we need to rotate the index down to 0 */
  if (index >= FAST_MATH_TABLE_SIZE) {
    index = 0;
    findex -= (float32_t)FAST_MATH_TABLE_SIZE;
  }

  /* fractional value calculation */
  fract = findex - (float32_t) index;

  /* Read two nearest values of input value from the sin table */
  a = sin_table(index);
  b = sin_table(index+1);

  /* Linear interpolation process */
  sinVal = (1.0f - fract) * a + fract * b;

  /* Return output value */
  return (sinVal);
}

__attribute__((noinline)) float fc_cos(float x)
{
  float32_t cosVal, fract, in;                   /* Temporary input, output variables */
  uint16_t index;                                /* Index variable */
  float32_t a, b;                                /* Two nearest output values */
  int32_t n;
  float32_t findex;

  /* input x is in radians */
  /* Scale input to [0 1] range from [0 2*PI] , divide input by 2*pi, add 0.25 (pi/2) to read sine table */
  in = x * 0.159154943092f + 0.25f;

  /* Calculation of floor value of input */
  n = (int32_t) in;

  /* Make negative values towards -infinity */
  if (in < 0.0f)
  {
    n--;
  }

  /* Map input value to [0 1] */
  in = in - (float32_t) n;

  /* Calculation of index of the table */
  findex = (float32_t)FAST_MATH_TABLE_SIZE * in;
  index = (uint16_t)findex;

  /* when "in" is exactly 1, we need to rotate the index down to 0 */
  if (index >= FAST_MATH_TABLE_SIZE) {
    index = 0;
    findex -= (float32_t)FAST_MATH_TABLE_SIZE;
  }

  /* fractional value calculation */
  fract = findex - (float32_t) index;

  /* Read two nearest values of input value from the cos table */
  a = sin_table(index);
  b = sin_table(index+1);

  /* Linear interpolation process */
  cosVal = (1.0f - fract) * a + fract * b;

  /* Return output value */
  return (cosVal);
}


quat qv = {0};
kf_svec imedsv = {0};
static kf_matrix kf = {0};
void kalman_resume_bindings(bool ascent);

static struct {
    float EKF_P[EKF_STATE][EKF_STATE];
    float EKF_Q[EKF_STATE][EKF_STATE];
    float EKF_O[EKF_OMEGA][EKF_OMEGA];
    float EKF_F[EKF_STATE][EKF_STATE];
    float EKF_H[1][EKF_MEASM];
    float DKF_P[DKF_STATE][DKF_STATE];
    float DKF_Q[DKF_STATE][DKF_STATE];
    float DKF_A[DKF_STATE][DKF_STATE];
    float DKF_R[DKF_MEASM][DKF_MEASM];
    float DKF_H[DKF_MEASM][DKF_STATE];
} kalman_storage;
#define EKF_P kalman_storage.EKF_P
#define EKF_Q kalman_storage.EKF_Q
#define EKF_O kalman_storage.EKF_O
#define EKF_F kalman_storage.EKF_F
#define EKF_H kalman_storage.EKF_H
#define DKF_P kalman_storage.DKF_P
#define DKF_Q kalman_storage.DKF_Q
#define DKF_A kalman_storage.DKF_A
#define DKF_R kalman_storage.DKF_R
#define DKF_H kalman_storage.DKF_H

#if BOARD_WATCHDOG_ENABLE
const fc_resume_region fc_resume_kalman[] = {
  FC_RESUME_REGION(qv), FC_RESUME_REGION(imedsv),
  FC_RESUME_REGION(kalman_storage), { NULL, 0U }
};
#endif



/* One scratch area (estimator_thread.c) for every predict/update step: the steps
 * never overlap, so they share the largest one's size. */
static inline float *kfalloc(size_t size)
{
  (void)size;
  return (float *)kfpool_buf;
}

static inline void kffree(float *ptr)
{
  (void)ptr;
}

static inline void clear_shared_buffers(bool ascent)
{
  memset(&imedsv, 0, sizeof imedsv);

  if (ascent)
  {
    memset(EKF_P, 0, sizeof EKF_P);
    memset(EKF_Q, 0, sizeof EKF_Q);
    memset(EKF_O, 0, sizeof EKF_O);
    memset(EKF_F, 0, sizeof EKF_F);
    memset(EKF_H, 0, sizeof EKF_H);
  }
  else
  {
    memset(DKF_P, 0, sizeof DKF_P);
    memset(DKF_Q, 0, sizeof DKF_Q);
    memset(DKF_A, 0, sizeof DKF_A);
    memset(DKF_R, 0, sizeof DKF_R);
    memset(DKF_H, 0, sizeof DKF_H);
  }
}


static inline constexpr float isqrtf_quake(float x)
{
  if (within(x - 1, TOLERANCE))
  {
    return 1.0f;
  }

  union { float f; fu32 d; } alias = {x};

  alias.d = 0x5f3759df - (alias.d >> 1);

  for (fu8 i = 0; i < NR_ITERATIONS; ++i)
  {
    alias.f *= 1.5f - 0.5f * x * alias.f * alias.f;
  }

  return alias.f;
}

static inline void euler_to_quat(eul *ang, quat *out)
{
  ang->phi *= 0.5f;
  ang->theta *= 0.5f;
  ang->psi *= 0.5f;

  float cosphi = fcos(ang->phi);
  float sinphi = fsin(ang->phi);
  float costhe = fcos(ang->theta);
  float sinthe = fsin(ang->theta);
  float cospsi = fcos(ang->psi);
  float sinpsi = fsin(ang->psi);

  float costhepsi = costhe * cospsi;
  float sinthepsi = sinthe * sinpsi;
  float sinthecospsi = sinthe * cospsi;
  float costhesinpsi = costhe * sinpsi;

  out->q0 = cosphi * costhepsi + sinphi * sinthepsi;
  out->rho1 = sinphi * costhepsi - cosphi * sinthepsi;
  out->rho2 = cosphi * sinthecospsi + sinphi * costhesinpsi;
  out->rho3 = cosphi * costhesinpsi - sinphi * sinthecospsi;

  float norm = inorm4(out->q0, out->rho1, out->rho2, out->rho3);

  out->q0 *= norm;
  out->rho1 *= norm;
  out->rho2 *= norm;
  out->rho3 *= norm;

}


bool accel_to_quaternion(const f_xyz *accl, uint32_t epoch)
{
  conditional eul ang, rep_in_deg;

  fatan2(accl->y, accl->z, &ang.phi);
  vnorm2(accl->y, accl->z, &ang.psi);
  fatan2(-accl->x, ang.psi, &ang.theta);
  ang.psi = 0;

  rep_in_deg.phi = deg(ang.phi);
  rep_in_deg.theta = deg(ang.theta);
  rep_in_deg.psi = deg(ang.psi);

  quat candidate;
  euler_to_quat(&ang, &candidate);
  const uint32_t mask = __get_PRIMASK(); __disable_irq();
  if (!fc_recovery_postinit_allowed(epoch) || current() != Postinit) {
    __set_PRIMASK(mask); return false;
  }
  qv = candidate;
  fc_recovery_ota_reset_retire_locked();
  sm.flight = Armed;
  g_conf &= ~option(Postinit_Requested);
  __set_PRIMASK(mask);
  /* Report only a committed calibration; no SDK/SD work in the commit guard. */
#ifdef SD_AVAILABLE
  sd_append_f32(SEDS_DT_EULER_ANGLES, (float *)&rep_in_deg, 3);
#endif
  log_f32(SEDS_DT_EULER_ANGLES, 3, &rep_in_deg);
  float init_quat[EKF_STATE];
  *((quat *)init_quat) = candidate;
  init_quat[EKF_STATE - 2] = 0.0f;
  init_quat[EKF_STATE - 1] = 0.0f;
#ifdef SD_AVAILABLE
  sd_append_f32(SEDS_DT_ASCENT_STATE, init_quat, EKF_STATE);
#endif
  log_f32(SEDS_DT_ASCENT_STATE, EKF_STATE, init_quat);
  return true;
}

static inline pure float *mxoff(const matrix *prev)
{
  return prev->pData + prev->numRows * prev->numCols;
}


/* Descent (regular) KF.
 * Implementer's notes:
 *    1. Uses mxa to store A (state transition matrix)
 *    2. Uses imedsv to store x_2 (predict -> update) 
 *    3. Can reuse space within the heap-allocated buffer
 *       and repurpose stack-allocated matrix wrappers.
 *       Comments relate such wrappers to MATLAB names.
 *    4. Prerequisites for Predict: None.
 *    5. Prerequisites for Update:  Barometer or GPS.     */


void descent_initialize(fu32 conf)
{
  clear_shared_buffers(false);

  for (fu8 i = 0; i < DKF_MEASM; ++i)
  {
    DKF_H[i][i] = 1.0f;
  }
  for (fu8 i = 0; i < DKF_STATE; ++i)
  {
    DKF_A[i][i] = 1.0f;
  }

  DKF_P[0][0] = DKF_P[1][1] = DKF_TOLER;
  DKF_P[2][2] = DKF_P[3][3] = 1.0f;
  DKF_P[DKF_BIAS][DKF_BIAS] = DESC_IMU_BIAS_P0;
  DKF_Q[DKF_BIAS][DKF_BIAS] = DESC_IMU_BIAS_Q;
  /* The bias slot held the ascent filter's (a different quantity). */
  for (fu8 k = 0; k < STATE_HISTORY; ++k) svec(k).bias.az = 0.0f;
  imedsv.bias.az = 0.0f;

  DKF_Q[0][0] = DKF_Q[1][1] = TOLERANCE;
  DKF_Q[2][2] = DKF_Q[3][3] = DKF_TOLER;

  DKF_R[0][0] = DKF_R[1][1] = DKF_GPS_TRUST;
  DKF_R[2][2] = DKF_BARO_TRUST;

  kalman_resume_bindings(false);

  fc_msg toggle = Using_Ascent_KF;
  /* The gyro is done; the accelerometer feeds the descent prediction. */
  fc_msg cmd = fc_mask(Descent_Sensors);
  thread_comm_send(cmd, TX_NO_WAIT);

  if (conf & option(Defer_Baro_Fallback))
  {
    toggle |= Defer_Baro_Fallback;
    conf = Vigilant_Mode | Measm_Reports;
    cmd = fc_mask(Reinit_Barometer);

    fetch_or(&g_conf, option(conf), Rlx);
    thread_comm_send(cmd, TX_NO_WAIT);
  }

  timer_update(DescentKF);
  fetch_and(&g_conf, ~option(toggle), Rel);
}


void descent_predict(const float dt)
{
  descent_predict_accel(dt, 0.0f, 0.0f);
}

/* The descent prediction with a measured vertical acceleration as the
 * control input (accel = |f| - g, m/s^2, up positive; var 0: no input, the
 * constant velocity model): x = A x + B a with B = [0 0 dt^2/2 dt 0]', the
 * bias state b subtracted through A (alt -= dt^2/2 b, vel -= dt b), and
 * P = A P A' + Q + B var B' for the input's own error. Without the input the
 * bias is decoupled and only its random walk grows. */
void descent_predict_accel(const float dt, const float accel, const float var)
{
  const bool input = var > 0.0f;
  DKF_A[DKF_ALT][DKF_VEL] = dt;
  DKF_A[DKF_ALT][DKF_BIAS] = input ? -0.5f * dt * dt : 0.0f;
  DKF_A[DKF_VEL][DKF_BIAS] = input ? -dt : 0.0f;

  float *start = kfalloc(DKF_PREDICT_BYTES);

  matrix m_at = {DKF_STATE, DKF_STATE, start};
  matrix m_ap = {DKF_STATE, DKF_STATE, mxoff(&m_at)};
  matrix m_fi = {DKF_STATE, DKF_STATE, mxoff(&m_ap)};

  matvec_mul(&kf.mxa, dkf_view(&svec(1)), dkf_view(&imedsv));

  mx_transpose(&kf.mxa, &m_at);

  mx_mul(&kf.mxa, &kf.mxp, &m_ap);
  mx_mul(&m_ap, &m_at, &m_fi);
  mx_add(&m_fi, &kf.mxq, &kf.mxp);

  kffree(start);

  if (input)
  {
    const float b_alt = 0.5f * dt * dt, b_vel = dt;
    float *x = dkf_view(&imedsv);
    x[DKF_ALT] += b_alt * accel;
    x[DKF_VEL] += b_vel * accel;
    DKF_P[DKF_ALT][DKF_ALT] += b_alt * b_alt * var;
    DKF_P[DKF_ALT][DKF_VEL] += b_alt * b_vel * var;
    DKF_P[DKF_VEL][DKF_ALT] += b_vel * b_alt * var;
    DKF_P[DKF_VEL][DKF_VEL] += b_vel * b_vel * var;
  }
}

/* No usable measurement this step: keep the prediction (dead reckoning). */
void descent_hold(void)
{
  memcpy(dkf_view(&svec(0)), dkf_view(&imedsv), fbyte(DKF_STATE));
}

void descent_update(void)
{
  descent_update_z(dkf_view(&meas.gps));
}

/* z: GPS longitude and latitude offsets from the rail, altitude above the
 * pad (normally the barometer's; meas.gps and meas.baro are adjacent). */
void descent_update_z(const float *z)
{
  matrix v_sv0 = {DKF_STATE, 1, dkf_view(&svec(0))};
  matrix v_sv1 = {DKF_STATE, 1, dkf_view(&imedsv)};
  matrix v_msm = {DKF_MEASM, 1, (float *)z};

  float *start = kfalloc(DKF_UPDATE_BYTES);

  matrix m_ht   = {DKF_STATE, DKF_MEASM, start};
  matrix m_hp   = {DKF_MEASM, DKF_STATE, mxoff(&m_ht)};
  matrix m_hpht = {DKF_MEASM, DKF_MEASM, mxoff(&m_hp)};
  matrix m_s    = {DKF_MEASM, DKF_MEASM, mxoff(&m_hpht)};
  matrix m_pht  = {DKF_STATE, DKF_MEASM, mxoff(&m_s)};

  mx_transpose(&kf.mxh, &m_ht);
  mx_mul(&kf.mxh, &kf.mxp, &m_hp);
  mx_mul(&m_hp, &m_ht, &m_hpht);
  mx_add(&m_hpht, &kf.mxr, &m_s);

#ifndef MATH_FN_DEBUG
  math_status maybe_singular = mx_inverse(&m_s, &m_hpht);

  if (maybe_singular != ARM_MATH_SUCCESS)
  {
    /* Dead reckon from Predict */
    memcpy(dkf_view(&svec(0)), dkf_view(&imedsv), fbyte(DKF_STATE));
    kffree(start);
    return;
  }
#else
  mx_inverse(&m_s, &m_hpht);
#endif

  mx_mul(&kf.mxp, &m_ht, &m_pht);
  mx_mul(&m_pht, &m_hpht, &m_ht);

  /* m_ht -> "m_k"; m_s -> "m_hx"; m_hpht -> "m_zhx";
   * m_hp -> "m_kzhx"
   */

  m_s.numCols = m_hp.numCols = m_hpht.numCols = 1;
  m_hp.numRows = DKF_STATE;

  matvec_mul(&kf.mxh, v_sv1.pData, m_s.pData);
  mx_sub(&v_msm, &m_s, &m_hpht);
  matvec_mul(&m_ht, m_hpht.pData, m_hp.pData);
  mx_add(&v_sv1, &m_hp, &v_sv0);

  /* Coalesce m_hp + m_hpht; m_s + m_pht.
   * m_hp -> "m_kh" -> "m_p_f"; m_s -> "m_khp"
   */

  m_hp.numRows = m_hp.numCols = DKF_STATE;
  m_s.numRows = m_s.numCols = DKF_STATE;
  m_s.pData = m_hp.pData + DKF_STATE_SQ;   /* KHP must not overlap KH */

  mx_mul(&m_ht, &kf.mxh, &m_hp);
  mx_mul(&m_hp, &kf.mxp, &m_s);
  mx_sub(&kf.mxp, &m_s, &kf.mxp);

  kffree(start);
}


/* A GPS step: the altitude row's measurement variance for this update only,
 * from the receiver's reported vertical accuracy (alt_var, m^2), so a fix of
 * a few metres pulls as hard as the barometer and a poor one gently, instead
 * of either replacing the estimate or being refused for dead reckoning. */
void descent_update_gps(const float *z, float alt_var)
{
  const float keep = DKF_R[2][2];
  if (alt_var > keep) DKF_R[2][2] = alt_var;
  descent_update_z(z);
  DKF_R[2][2] = keep;
}


/* A scalar measurement of one state (index 'iv' of an n-state filter):
 * innovation y (already formed against the estimate at the measurement's
 * time), variance var. Gated at GPS_VEL_GATE_SIGMA sigma, never tighter than
 * gate_min. Applied to the current posterior. */
static bool scalar_update(float *P, unsigned n, unsigned iv, float *x,
                          float y, float var, float gate_min)
{
  const float s = P[iv * n + iv] + var;
  if (!(s > 0.0f) || !(var > 0.0f)) return false;
  const float gate = GPS_VEL_GATE_SIGMA * GPS_VEL_GATE_SIGMA * s;
  if (y * y > gate && y * y > gate_min * gate_min) return false;
  float k[MAX_STATE], row[MAX_STATE];
  for (unsigned i = 0; i < n; ++i) { k[i] = P[i * n + iv] / s; row[i] = P[iv * n + i]; }
  for (unsigned i = 0; i < n; ++i)
  {
    x[i] += k[i] * y;
    for (unsigned j = 0; j < n; ++j) P[i * n + j] -= k[i] * row[j];
  }
  return true;
}

bool descent_update_velocity(float innovation, float var)
{
  return scalar_update(&DKF_P[0][0], DKF_STATE, DKF_VEL, dkf_view(&svec(0)), innovation, var,
                       GPS_VEL_GATE_MIN_MPS);
}

bool ascent_update_velocity(float innovation, float var)
{
  return scalar_update(&EKF_P[0][0], EKF_STATE, 1, ekf_view(&svec(0)), innovation, var,
                       GPS_VEL_GATE_MIN_MPS);
}

/* A GPS altitude (m above the launch site) in the climb while the barometer
 * is out, against the filter's altitude at the fix time. */
bool ascent_update_altitude(float innovation, float var)
{
  return scalar_update(&EKF_P[0][0], EKF_STATE, 0, ekf_view(&svec(0)), innovation, var,
                       GPS_ALT_GATE_MIN_M);
}


/* Ascent (extended) KF.
 * Implementer's notes:
 *    1. Uses mxa to store Omega (quaternion propagation)
 *    2. Uses mxr to store (in Predict) F (transition Jacobian)
                           (in Update)  I (referenced identity)
 *    3. Biases are either constant or user-set at runtime.
 *    4. Can reuse space within the heap-allocated buffer
 *       and repurpose stack-allocated matrix wrappers.
 *       Comments relate such wrappers to MATLAB names.
 *    5. Predict includes currently non-functional midpoint
 *       integration for quaternion (commented out).
 *    6. Prerequisites for Predict: IMU.
 *    7. Prerequisites for Update:  Barometer.               */


void ascent_initialize(fu32 conf) 
{
  clear_shared_buffers(true);

  for (fu8 i = 0; i < EKF_STATE; ++i)
  {
    EKF_F[i][i] = 1.0f;
  }

  EKF_H[0][0] = 1.0f;
  EKF_Q[0][0] = 1e-2;
  EKF_Q[1][1] = 1e-2;
  EKF_Q[2][2] = 1e-7f;
  EKF_Q[3][3] = EKF_Q[4][4] = EKF_Q[5][5] = 1e-10f;

  kalman_resume_bindings(true);

  if (!(conf & option(Manual_Biases)))
  {
    for (fu8 k = 0; k < STATE_HISTORY; ++k)
    {
      svec(k).bias.gx = EKF_BIAS_GYRO_X;
      svec(k).bias.gy = EKF_BIAS_GYRO_Y;
      svec(k).bias.gz = EKF_BIAS_GYRO_Z;
      svec(k).bias.az = EKF_BIAS_ACCL_Z;
    }
    
    imedsv.bias.gx = EKF_BIAS_GYRO_X;
    imedsv.bias.gy = EKF_BIAS_GYRO_Y;
    imedsv.bias.gz = EKF_BIAS_GYRO_Z;
    imedsv.bias.az = EKF_BIAS_ACCL_Z;
  }

  if (!(conf & option(Using_Ascent_KF)))
  {
    /* Switched to Ascent mid-flight or user messed with
     * FC_DEFAULTS. */

    fc_msg cmd = fc_mask(Reinit_IMU);
    thread_comm_send(cmd, TX_WAIT_FOREVER);
  }

  timer_update(AscentKF);
  fetch_or(&g_conf, option(Using_Ascent_KF), Rel);
}


#if FC_GROUND_TEST
/* Integrated ground test: the replay's T0 attitude, not the stand's. Called
 * by the recovery task before it resumes the evaluator at Launch. */
void kalman_seed_attitude(const f_xyz *accl)
{
  eul ang;
  fatan2(accl->y, accl->z, &ang.phi);
  vnorm2(accl->y, accl->z, &ang.psi);
  fatan2(-accl->x, ang.psi, &ang.theta);
  ang.psi = 0;
  euler_to_quat(&ang, &qv);
}
#endif

static bool monitor_finite(float value)
{
  union { float value; uint32_t bits; } cast = {.value = value};
  return (cast.bits & 0x7f800000U) != 0x7f800000U;
}
bool kalman_monitor_initialize(void)
{
  const f_xyz a = meas.accl;
  if (!monitor_finite(a.x) || !monitor_finite(a.y) || !monitor_finite(a.z) ||
      !monitor_finite(meas.baro.alt) || a.x*a.x+a.y*a.y+a.z*a.z < 0.01f) return false;
  eul angles;
  fatan2(a.y, a.z, &angles.phi);
  vnorm2(a.y, a.z, &angles.psi);
  fatan2(-a.x, angles.psi, &angles.theta);
  angles.psi = 0;
  euler_to_quat(&angles, &qv);
  sm.idx = 0;
  ascent_initialize(load(&g_conf, Acq) | option(Using_Ascent_KF));
  for (unsigned i = 0; i < STATE_HISTORY; ++i) {
    sv[i].alt = meas.baro.alt; sv[i].vel = 0;
  }
  imedsv.alt = meas.baro.alt;
  return true;
}

void ascent_predict(const float dt, fu32 conf)
{
  fc_lock(&meas_locks[IMU]);

  f_xyz w = meas.gyro;
  f_xyz a = meas.accl;

  fc_unlock(&meas_locks[IMU]);

  w.x = rad(w.x) - svec(1).bias.gx;
  w.y = rad(w.y) - svec(1).bias.gy;
  w.z = rad(w.z) - svec(1).bias.gz;

  EKF_O[0][1] = EKF_O[3][2] = -w.x;
  EKF_O[1][0] = EKF_O[2][3] = w.x;
  EKF_O[0][2] = EKF_O[1][3] = -w.y;
  EKF_O[2][0] = EKF_O[3][1] = w.y;
  EKF_O[2][1] = EKF_O[0][3] = -w.z;
  EKF_O[1][2] = EKF_O[3][0] = w.z;

  float *start = kfalloc(EKF_PREDICT_BYTES);
  const float qmid_scale = 0.5f * dt;

  EKF_F[0][1] = dt;

  matrix v_quat = {EKF_OMEGA, 1, &qv.q0};
  matrix v_qmid = {EKF_OMEGA, 1, start};
  matrix v_k1k2 = {EKF_OMEGA, 1, mxoff(&v_qmid)};
  matrix m_pq = {EKF_STATE, EKF_STATE, NULL};

  offok(&v_k1k2, &v_qmid, "o k1k2");

  matvec_mul(&kf.mxa, &qv.q0, v_qmid.pData);
  mx_scale(&v_qmid, qmid_scale, &v_qmid);

  /* If using midpoint method, adjust qmid_scale */

  // mx_add(&v_qmid, &v_quat, &v_qmid);
  // matvec_mul(&kf.mxa, v_qmid.pData, v_k1k2.pData);
  // mx_scale(&v_quat, qmid_scale, &v_quat);

  mx_add(&v_quat, &v_qmid, &v_quat);

  veok(&v_quat, &qv.q0, "v quat");

  float inormq = inorm4(qv.q0, qv.rho1, qv.rho2, qv.rho3);

  qv.q0   *= inormq;
  qv.rho1 *= inormq;
  qv.rho2 *= inormq;
  qv.rho3 *= inormq;

  float r13 = 2.0f * (qv.rho1*qv.rho3 - qv.q0*qv.rho2);
  float r23 = 2.0f * (qv.rho2*qv.rho3 + qv.q0*qv.rho1);
  float r33 = 1.0f - 2.0f * (qv.rho1*qv.rho1 + qv.rho2*qv.rho2);

  float a_vert = (r13 * a.x + r23 * a.y + r33 * a.z);

  imedsv.alt = svec(1).alt + dt * svec(1).vel;
  imedsv.vel = svec(1).vel + dt * (a_vert - svec(1).bias.az - GRAVITY_SI);

  /* v_qmid -> "m_fp"; v_k1k2 (start moved) -> "m_ft"
   */

  v_qmid.numRows = v_qmid.numCols = EKF_STATE;
  v_k1k2.numRows = v_k1k2.numCols = EKF_STATE;
  v_qmid.pData = start;
  v_k1k2.pData = v_qmid.pData + EKF_STATE_SQ;
  m_pq.pData = v_k1k2.pData + EKF_STATE_SQ;

  mxok(&v_qmid, EKF_STATE, EKF_STATE, "#2 m fp");
  mxok(&v_k1k2, EKF_STATE, EKF_STATE, "#2 m ft");
  offok(&v_k1k2, &v_qmid, "#2 o ft");
  offok(&m_pq, &v_k1k2, "#2 o pq");
  
  mx_transpose(&kf.mxr, &v_k1k2);
  mx_mul(&kf.mxr, &kf.mxp, &v_qmid);
  mx_mul(&v_qmid, &v_k1k2, &m_pq);
  mx_add(&m_pq, &kf.mxq, &kf.mxp);

  kffree(start);
}

/* No usable barometer this step: keep the IMU prediction (dead reckoning).
 * The covariance stays the predicted one. */
void ascent_hold(void)
{
  memcpy(ekf_view(&svec(0)), ekf_view(&imedsv), fbyte(EKF_STATE));
  EKF_F[0][1] = 0;
}

void ascent_update(void)
{
  fc_lock(&meas_locks[Baro]);

  const float baroz_innv = meas.baro.alt - imedsv.alt;

  fc_unlock(&meas_locks[Baro]);

  float *start = kfalloc(EKF_UPDATE_BYTES);
  
  matrix r_hp  = {1, EKF_STATE, start};
  matrix v_ht  = {EKF_STATE, 1, mxoff(&r_hp)};
  matrix v_pht = {EKF_STATE, 1, mxoff(&v_ht)};

  offok(&v_ht, &r_hp, "#1 o ht");
  offok(&v_pht, &v_ht, "#1 o pht");

  float k_denom;

  mx_mul(&kf.mxh, &kf.mxp, &r_hp);
  mx_transpose(&kf.mxh, &v_ht);
  matvec_mul(&r_hp, v_ht.pData, &k_denom);

  k_denom += EKF_BARO_VARIANCE;

  matvec_mul(&kf.mxp, v_ht.pData, v_pht.pData);
  mx_scale(&v_pht, 1.0f / k_denom, &v_pht);

  veok(&v_pht, v_ht.pData + EKF_STATE, "#1 v pht");

  /* v_pht -> "v_k"; r_hp -> "v_ky"
   */

  matrix v_sv1 = {EKF_STATE, 1, ekf_view(&imedsv)};
  matrix v_sv0 = {EKF_STATE, 1, ekf_view(&svec(0))};

  r_hp.numRows = EKF_STATE;
  r_hp.numCols = 1;

  veok(&v_sv1, (float *)&imedsv + 3, "#2 v sv1");
  veok(&v_sv0, (float *)&svec(0) + 3, "#2 v sv0");

  mx_scale(&v_pht, baroz_innv, &r_hp);
  mx_add(&v_sv1, &r_hp, &v_sv0);

  /* v_sv1 -> "m_kh" -> "m_p_"; v_sv0 -> "m_i-kh"
   */

  v_sv1.numCols = v_sv0.numCols = EKF_STATE;
  v_sv1.pData = mxoff(&v_pht);
  v_sv0.pData = mxoff(&v_sv1);
  EKF_F[0][1] = 0;

  mxok(&v_sv1, EKF_STATE, EKF_STATE, "#3 m kh");
  mxok(&v_sv0, EKF_STATE, EKF_STATE, "#3 m i-kh");
  offok(&v_sv1, &v_pht, "#3 o kh");
  offok(&v_sv0, &v_sv1, "#3 o i-kh");
  
  mx_mul(&v_pht, &kf.mxh, &v_sv1);
  mx_sub(&kf.mxr, &v_sv1, &v_sv0);

  memcpy(v_sv1.pData, EKF_P, fbyte(EKF_STATE_SQ));

  mx_mul(&v_sv0, &v_sv1, &kf.mxp);

  kffree(start);
}void __attribute__((noinline)) kalman_resume_bindings(bool ascent)
{
  if (ascent) {
  kf.mxp.numRows = kf.mxp.numCols = EKF_STATE;
  kf.mxq.numRows = kf.mxq.numCols = EKF_STATE;
  kf.mxa.numCols = kf.mxa.numRows = EKF_OMEGA;
  kf.mxr.numCols = kf.mxr.numRows = EKF_STATE;
  kf.mxh.numRows = 1;
  kf.mxh.numCols = EKF_MEASM;
  kf.mxp.pData = (float *)EKF_P;
  kf.mxq.pData = (float *)EKF_Q;
  kf.mxa.pData = (float *)EKF_O;
  kf.mxr.pData = (float *)EKF_F;
  kf.mxh.pData = (float *)EKF_H;
  } else {
  kf.mxp.numRows = kf.mxp.numCols = DKF_STATE;
  kf.mxq.numRows = kf.mxq.numCols = DKF_STATE;
  kf.mxa.numCols = kf.mxa.numRows = DKF_STATE;
  kf.mxr.numCols = kf.mxr.numRows = DKF_MEASM;
  kf.mxh.numRows = DKF_MEASM;
  kf.mxh.numCols = DKF_STATE;
  kf.mxp.pData = (float *)DKF_P;
  kf.mxq.pData = (float *)DKF_Q;
  kf.mxa.pData = (float *)DKF_A;
  kf.mxr.pData = (float *)DKF_R;
  kf.mxh.pData = (float *)DKF_H;
  }
}
