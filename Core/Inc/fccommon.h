/* Core/Inc/fccommon.h */

#ifndef FC_COMMON
#define FC_COMMON

#include "fctypes.h"
#include "fcconfig.h"
#include "testing.h"


/* DMA */

#define SENSOR_BUF_SIZE 8

#define DMA_TIMEOUT_MS 20

#define DMA_BARO_MASK BARO_EXTI_Pin
#define DMA_GYRO_MASK (GYRO_EXTI_1_Pin | GYRO_EXTI_2_Pin)
#define DMA_ACCL_MASK (ACCL_EXTI_1_Pin | ACCL_EXTI_2_Pin)

#define DMA_BARO_OFFSET 0x2u
#define DMA_GYRO_OFFSET 0x1u
#define DMA_ACCL_OFFSET 0x2u


/* Evaluation */

#define FLOAT_LOG_PRECISION     8
#define MAX_METRIC_MESSAGE_SIZE 84

#define MAX_SPURIOUS_REPORT_SIZE 40

#define MAX_METRIC_REPORT_SIZE 															      \
	(MAX_METRIC_MESSAGE_SIZE + FLOAT_LOG_PRECISION)

#define GPS_RING_SIZE_MASK (GPS_RING_SIZE - 1)
#define STATE_HISTORY_MASK (STATE_HISTORY - 1)

#define CLEAR_IDX ((fu16)UINT_FAST8_MAX << 8)

#define EVALUATION_STAGED (fu8)(1u << 7)

/* eval_stage bits besides Baro/Gyro/Accl_Mask: a fresh descent GPS fix, and
 * a wake that only makes the estimator re-read its mode. */
#define EVAL_STAGE_GPS  (1UL << 8)
#define EVAL_STAGE_WAKE (1UL << 9)

#define AZ_RAIL_THRES (GRAVITY_SI + EKF_ACCL_RAIL_DIV)


/* Kalman filter */

#define TOLERANCE 1e-3f
#define DKF_TOLER 1e-2f

#define NR_ITERATIONS 2

/* Descent filter: longitude, latitude (offsets from the rail), altitude,
 * vertical velocity, and the bias of the IMU's vertical acceleration input
 * (the float after vel in kf_svec, bias.az). Telemetry and the SD log carry
 * the first DKF_REPORTED. */
#define DKF_STATE 5
#define DKF_MEASM 3
#define DKF_REPORTED 4
#define DKF_ALT  2
#define DKF_VEL  3
#define DKF_BIAS 4

#define EKF_STATE 6
#define EKF_MEASM 6
#define EKF_OMEGA 4

#define DKF_STATE_SQ (DKF_STATE * DKF_STATE)
#define DKF_MEASM_SQ (DKF_MEASM * DKF_MEASM)

#define EKF_STATE_SQ (EKF_STATE * EKF_STATE)
#define EKF_MEASM_SQ (EKF_MEASM * EKF_MEASM)
#define EKF_OMEGA_SQ (EKF_OMEGA * EKF_OMEGA)

#define DKF_ST_ME (DKF_STATE * DKF_MEASM)
#define EKF_ST_ME (EKF_STATE * EKF_STATE)

#define DKF_PREDICT_BYTES fbyte(DKF_STATE_SQ * 3)
/* The update's scratch: K, HP, HPH', S, PH', then KH and KHP side by side. */
#define DKF_UPDATE_BYTES  fbyte(maxd(DKF_MEASM_SQ * 2 + DKF_ST_ME * 3, \
                                     DKF_ST_ME + DKF_STATE_SQ * 2))

#define EKF_PREDICT_BYTES fbyte(EKF_STATE_SQ * 3)
#define EKF_UPDATE_BYTES  fbyte(EKF_STATE_SQ * 3                \
                                 + EKF_STATE * 3)

#define MAX_STATE maxd(EKF_STATE, DKF_STATE)
#define MAX_MEASM maxd(EKF_MEASM, DKF_MEASM)

#define LARGEST_POOL maxq(DKF_PREDICT_BYTES, DKF_UPDATE_BYTES,  \
                          EKF_PREDICT_BYTES, EKF_UPDATE_BYTES)

#define KF_POOL_SIZE LARGEST_POOL


/* Recovery */

#define CONFIRM_LAUNCH 0x01
#define CONFIRM_POSTINIT 0x02

#define ALIGN_MASK (EXCESS_ALIGN - 1)

#define INVALID_MESSAGE_STATUS 0xFFu

#define FC_DEFAULTS ( (fc_msg) (0                   	  \
                    | option(Using_Ascent_KF)           \
                    ) )


/* SD */

#define EXCESS_ALIGN 8
#define POOL_RETRIES 3

#define F32_TO_STR_MAX_SIZE   384
#define F32_SCALE             1e4f
#define MAX_VARIADIC_ERR_SIZE 96

#define SD_POST_MARGIN (SD_BUFFER_SIZE - SD_MAX_MSG_SIZE)


/* Common macros */

#define mlen(len) (len + sizeof(id))

#define fc_mask(message)   ((message) | FlightComputer_Mask)
#define fc_unmask(message) ((message) & ~FlightComputer_Mask)

#define maxd(a, b) ((a) > (b) ? (a) : (b))
#define mind(a, b) ((a) < (b) ? (a) : (b))
#define maxq(a, b, c, d) maxd(maxd(a, b), maxd(c, d))

#define msmcode(code) (fu32)((code) & ~Sensor_Measm_Code)

#define option(opt) ((opt) & ~Runtime_Configuration)


#define fsec(ms) ((float)(ms) * 0.001f)
#define fbyte(f) ((f) * sizeof(float))

#define ekf_view(vec) (float *)((void *)(vec) + sizeof(kf_gps))
#define dkf_view(vec) (float *)((void *)(vec) + sizeof(float))

#define deg(rad) ((rad) * 180.0f / PI)
#define rad(deg) ((deg) * PI / 180.0f)

#define vnorm2(x, y, res) fvsqrt((x)*(x) + (y)*(y), (res))
#define inorm4(w, x, y, z) isqrtf_quake((w)*(w) + (x)*(x) + \
                                        (y)*(y) + (z)*(z))

#define saturating_incr(_n, _th)              \
  ((_n) + 1 <= (_th) ? ++(_n) : (_th))

#define saturating_decr(_n, _th)              \
  ((_n) - 1 >= (_th) ? --(_n) : (_th))

#define within(expr, bound)                   \
  (fabsf((float)(expr)) <= (bound))

#define proxim_lat(k)                         \
  within((k) - LAUNCH_SITE_LAT, GPS_TOLER)

#define proxim_lon(k)                         \
  within((k) - LAUNCH_SITE_LON, GPS_TOLER)

/* The estimator's state history (sv, sm.idx): svec(0) is the slot the
 * current step writes, svec(1) the last one written, and so on back to
 * STATE_HISTORY - 1. A macro, not an accessor function: it is an lvalue
 * (the filters write through it), and an inline accessor changed the
 * compiler's inlining of the state machine (task-layout step 11). */
#define svec(k) (sv[(((sm.idx) - (k)) & STATE_HISTORY_MASK)])

#define try_init_sensor(_fn, _ctr, _sn)       \
  do {                                        \
    fu8 k = 0;                                \
    for (; k < SENSOR_REINIT_ATTEMPTS &&      \
           (_fn) != HAL_OK; ++k)              \
           ;                                  \
    if (k >= SENSOR_REINIT_ATTEMPTS)          \
    {                                         \
      (_ctr) += (_sn);                        \
    }                                         \
  } while (0)

#define mx_scale(src, scl, dst)               \
  math_call(matrix_scl, src, scl, dst)
#define mx_chol_l(src, dst)                   \
  math_call(chol_lotri, src, dst)
#define mx_inverse(src, dst)                  \
  math_call(matrix_inv, src, dst)
#define mx_transpose(src, dst)                \
  math_call(mtranspose, src, dst)
#define mx_mul(srca, srcb, dst)               \
  math_call(matrix_mul, srca, srcb, dst)
#define mx_add(srca, srcb, dst)               \
  math_call(matrix_add, srca, srcb, dst)
#define mx_sub(srca, srcb, dst)               \
  math_call(matrix_sub, srca, srcb, dst)


#endif /* FC_COMMON */
