/* Core/Inc/fcconfig.h */

#ifndef FC_USER_CONFIG
#define FC_USER_CONFIG

#include "telemetry_rate.h"

#ifdef SIMULATION_CONFIG

#include "simulation.h"

#else


/* IREC 2026 */

#define GRAVITY_SI 9.80665f

#define LAUNCH_SITE_LAT_DEFAULT 31.758f
#define LAUNCH_SITE_LON_DEFAULT -102.046f
#define LAUNCH_SITE_SEA_DEFAULT	890.016f



/* Logging */

#define MSP_STACK_MARGIN	32768
#define TELEMETRY_HEAP 		(48U * 1024U)

#define LOG_RATE_SD	 	    50
#define LOG_RATE_GND         FC_TELEMETRY_PERIOD_MS
#define LOG_RATE_LIMITED	15000

#ifdef TELEMETRY_USE_TLSF
/* Preserve total SRAM3 usage while reserving headroom for receive/discovery. */
#define SD_BUFFER_SIZE (16U * 1024U)
#define TELEMETRY_EXTRA_HEAP (32U * 1024U)
#else
#define SD_BUFFER_SIZE 32768
#endif
#define SD_FLUSH_INTERVAL   1000
#define SD_MAX_MSG_SIZE      1024


/* Deployment GPIO (sensors' GPIO is in main.h) */

#define PYRO_PORT GPIOB
#define CO2_PIN   GPIO_PIN_5
#define REEF_PIN  GPIO_PIN_6


/* Ring data structures capacity */

#define GPS_RING_SIZE 4
#define STATE_HISTORY 8


/* Evaluation */

#define SPURIOUS_THRESHOLD  2
#define SPURIOUS_PENALTY    1

#define MOTOR_BURN_TIME		3500

#define MIN_SAMP_LAUNCH		3
#define MIN_SAMP_ASCENT     3
#define MIN_SAMP_COAST  	3
#define MIN_SAMP_APOGEE		4
#define MIN_SAMP_DESCENT    4
#define MIN_SAMP_REEF       3
#define MIN_SAMP_LANDED     36

#define LAUNCH_MIN_VEL  	20.0f
#define LAUNCH_MIN_ALT		10.0f
#define ASCENT_MIN_VEL		30.0f
#define COAST_MIN_VEL 		100.0f
#define APOGEE_MAX_VEL 		4.0f
#define APOGEE_ALT_TLR      5.0f
#define DESCENT_MIN_VEL		4.25f
#define REEF_TARGET_ALT 	457.2f
#define FLYING_ALTITUDE		30.0f
#define LANDED_MAX_ALT		60.0f
#define LANDED_MAX_VEL		1.0f

#define LAUNCH_CONFIRM_DELAY 30
#define APOGEE_CONFIRM_DELAY 80
#define RECOVERY_ANNOUNCE_DELAY 5000
#define URGENT_DEPLOYMENT_DELAY 750

#define KF_FLUC_THRES 	 80
#define VIGILANT_MAX_ALT 3657.6f
#define VIGILANT_MIN_ALT -25.0f
#define VIGILANT_MIN_APG 1250.0f
#define HYBRID_VEL_SPIKE -110.0f
#define SVHIST_ALT_TREND 2.0f
#define VIGILANT_MIN_VEL 4.0f

/* Altitude         ALT     meters  
 * Pressure         PRS     pascals
 * Attitude         DPS     deg/sec
 * Acceleration     ACC     m/s^2
 * Lattitude        LAT     degrees
 * Longtitude       LON     degrees
 * Alt. above sea   SEA     meters    */

#define MAX_ALT 4572.0f
#define MAX_PRS 110000.0f
#define MAX_DPS 2000.0f
#define MAX_ACC (GRAVITY_SI * 24.0f)
#define MAX_LAT (LAUNCH_SITE_LAT + 1.0f)
#define MAX_LON (LAUNCH_SITE_LON + 1.0f)
#define MAX_SEA (LAUNCH_SITE_SEA + MAX_ALT)

#define MIN_ALT -30.0f
#define MIN_PRS 57200.0f
#define MIN_DPS -MAX_DPS
#define MIN_ACC -MAX_ACC
#define MIN_LAT (LAUNCH_SITE_LAT - 1.0f)
#define MIN_LON (LAUNCH_SITE_LON - 1.0f)
#define MIN_SEA (LAUNCH_SITE_SEA - 100.0f)

#define ALT_TOLER 2.0f
#define VEL_TOLER 1.5f
#define GPS_TOLER 1.41f
#define GPS_RAIL_TOLER 0.05f

/* GPS_NAV (RF NAV-PVT): 11 float32, see config/sedsnet.json. GPS_DATA: 3. */
#define GPS_NAV_FLOATS 11U
/* A packet stamp older than this is implausible: the fix counts as read on
 * arrival instead (clock not settled, a stamp from another time base). */
#define GPS_STAMP_MAX_AGE_MS 10000U
/* Reported vertical accuracy (-1, unknown under NMEA, passes):
 * - the pad barometer anchor ignores fixes worse than BARO_GPS_MAX_VACC_M;
 * - the descent filter weights a GPS altitude by its accuracy (variance
 *   v_acc^2, never tighter than the barometer's) and refuses only fixes worse
 *   than GPS_MAX_VACC_M: when the barometer is out, even a coarse fix beats
 *   dead reckoning (host replay: refusing 30 m fixes fired the main about
 *   12 s early on dead reckoning). */
#define BARO_GPS_MAX_VACC_M 8.0f
#define GPS_MAX_VACC_M 100.0f


/* Kalman */

#define DKF_GPS_TRUST	1.2f
#define DKF_BARO_TRUST 0.05f

#define EKF_BARO_VARIANCE 0.1f
#define EKF_ACCL_RAIL_DIV (GRAVITY_SI * 2.0f)

#define EKF_BIAS_GYRO_X 0
#define EKF_BIAS_GYRO_Y 0
#define EKF_BIAS_GYRO_Z 0
#define EKF_BIAS_ACCL_Z 0


/* Recovery */

#define TO_REINIT 40
#define TO_ABORT  120

#define SENSOR_REINIT_ATTEMPTS 3

/* GPS counts as delayed (GPS_Delayed, "#delayed GPS" in flight) when no fix
 * arrived for this long: the estimator's own freshness (GPS_FRESH_MS). It was
 * 200 ms, shorter than any fix interval (250 ms at 4 Hz, 1 s before), so the
 * warning fired on almost every check (firmware simulation: 78 in one flight
 * with GPS arriving throughout). */
#define GPS_DELAY_MS 	2000
#define GPS_MAX_DELAYS	40
#define GPS_MAX_MALFORM 40
#define GPS_SUS_DELAYS	(GPS_MAX_DELAYS / 2)
#define GPS_SUS_MALFORM (GPS_MAX_MALFORM / 2)

#define FC_TIMEOUT	3000
#define GND_TIMEOUT 3000

#define CONFIRMATION_TIMEOUT 5000

#define POSTINIT_DURATION 5000
#define POSTINIT_INTERVAL 100

#define HEALTH_CHECK_TICKS       450
#define HEALTH_CHECK_FIRST_TICKS (HEALTH_CHECK_TICKS * 2)

#define CO2_ASSERT_INTERVAL  500
#define REEF_ASSERT_INTERVAL 500

/* Compiled defaults of the former operator options (fcstructs.h); the
 * station can no longer change them. */
#define USER_OPTIONS ( (fc_msg) (0                   	\
                      | option(Reset_Failures)          \
                      | option(Measm_Reports)    		\
                      | option(Velocity_Checks)         \
                      | option(Vigilant_Mode)           \
                      ) )

#define LED_BLOCKING_CYCLES 10000000
#define LED_BLINKS_ON_CO2	 5
#define LED_BLINKS_ON_REEF 20


#endif /* SIMULATION_CONFIG */

/* The launch site centres the GPS acceptance windows. The compiled site is
 * the boot default; the station can set another one before Launch
 * (LAUNCH_SITE, sensor_thread.c). Order: lat, lon, sea. */
extern float g_launch_site[3];
#define LAUNCH_SITE_LAT (g_launch_site[0])
#define LAUNCH_SITE_LON (g_launch_site[1])
#define LAUNCH_SITE_SEA (g_launch_site[2])

#endif /* FC_USER_CONFIG */
