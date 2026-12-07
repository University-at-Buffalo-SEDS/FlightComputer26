/* Core/Inc/ground_test_thrust.h
 *
 * Integrated ground test, thrust source (GroundStation26
 * docs/integrated-ground-test.md section 13). Instead of SD-card CSVs the
 * replay is a point-mass flight driven by the stand's measured thrust: the
 * station uploads the vehicle and the predicted thrust curve before the fire
 * and streams the live load-cell thrust during the burn (SEDSnet GT_THRUST).
 * The FC integrates thrust, mass depletion, drag and gravity on a fixed
 * playback delay and synthesises the IMU, barometer and GPS samples that the
 * replay hooks (ground_test.h) hand to the real estimator. Built only into
 * the ground-test image (FC_GROUND_TEST). */

#ifndef FC_GROUND_TEST_THRUST_H
#define FC_GROUND_TEST_THRUST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* GT_THRUST payload (station -> FC), 46 bytes, little-endian. Byte 0:
 * kind in bits 0..1, bit 2 batch A ends the stream, bit 3 batch B present,
 * bit 4 batch B ends the stream. Byte 1: session (the station's upload). */
#define GTT_FRAME_BYTES   46U
#define GTT_STATUS_BYTES  14U
#define GTT_BATCH         10U   /* samples per batch */
#define GTT_SAMPLE_MS     20U   /* 50 Hz */
#define GTT_BATCH_MS      (GTT_BATCH * GTT_SAMPLE_MS)
#define GTT_LIVE_MAX      128U  /* 25.6 s of live stream */
#define GTT_PRED_MAX      64U   /* 12.8 s of predicted curve */
#define GTT_NO_SEQ        0xFFFFU
/* This many missing batches in a row (2 s): the stream stopped. */
#define GTT_STOP_BATCHES  10U

enum gtt_kind { GTT_KIND_LIVE, GTT_KIND_PRED, GTT_KIND_CONFIG };
#define GTT_F_END_A  (1U << 2)
#define GTT_F_HAS_B  (1U << 3)
#define GTT_F_END_B  (1U << 4)

/* GT_THRUST_STATUS byte 1 bits 0..2 */
enum gtt_state {
  GTT_S_OFF, GTT_S_LOADING, GTT_S_READY, GTT_S_LIVE, GTT_S_FALLBACK,
  GTT_S_ENDED, GTT_S_DROPPED, GTT_S_STOPPED
};
#define GTT_ST_CONFIG  (1U << 3)
#define GTT_ST_PRED    (1U << 4)
#define GTT_ST_IGNITED (1U << 5)

/* What the barometer step asks ground_test.c to do. */
enum gtt_event { GTT_EV_NONE, GTT_EV_REAL_MOTION, GTT_EV_ENDED };

#ifndef FC_GROUND_TEST
#define FC_GROUND_TEST 0
#endif

#if FC_GROUND_TEST

/* ground_test.c, for the thrust source */
uint8_t igt_mode_now(void);
bool igt_mode_cas(uint8_t from, uint8_t to);
void igt_fail(uint8_t why, const char *text);
/* Ready waits for both parts: the CSVs (or none) and the thrust upload. */
void igt_part_done(uint8_t part);
void igt_part_clear(uint8_t part);

/* Recovery task: IgtThrust accepted (tables cleared, waiting for the
 * upload), and any exit, Stop or Abort. */
void gtt_enter(void);
void gtt_stop(void);
/* Telemetry task: one GT_THRUST payload. Returns false when refused. */
bool gtt_packet(const uint8_t *p, size_t len);
/* Recovery task, at Launch from Ready. */
void gtt_launch(uint32_t now);
/* Distribution task: the synthetic samples at now (FC ms). 'real' is the
 * real sample the hook replaced (accl m/s^2, baro alt/prs/tmp). */
void gtt_accl(float v[3], const float real[3], uint32_t now);
void gtt_gyro(float v[3]);
int gtt_baro(float v[3], const float real[3], uint32_t now);
/* {lat, lon, alt_msl} of the synthetic vehicle (straight up over the pad). */
void gtt_gps(float fix[3], uint32_t now);
/* The playback delay (ms) the upload set. */
uint32_t gtt_delay_ms(void);
/* Telemetry task: the GT_THRUST_STATUS payload when one is due. */
bool gtt_status(uint8_t out[GTT_STATUS_BYTES], uint32_t now);

#endif /* FC_GROUND_TEST */
#endif /* FC_GROUND_TEST_THRUST_H */
