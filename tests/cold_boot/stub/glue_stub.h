/* Host stand-ins for the FC boundaries cold_ref.c uses (tests/test_cold_ref.py).
 * Only the RTOS, HAL, flight-state and store edges are stubbed; the record,
 * the rule and the barometer reference are the real sources. */
#ifndef GLUE_STUB_H
#define GLUE_STUB_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef uint32_t fu32;
typedef unsigned long ULONG;
typedef char CHAR;
typedef void VOID;
typedef unsigned int UINT;
typedef struct { int unused; } TX_THREAD;
typedef struct { int unused; } TX_BYTE_POOL;
typedef struct { unsigned flags; } TX_EVENT_FLAGS_GROUP;
#define TX_OR 0U
#define TX_OR_CLEAR 1U
#define TX_NO_EVENTS 7U
UINT tx_event_flags_create(TX_EVENT_FLAGS_GROUP *g, CHAR *name);
UINT tx_event_flags_set(TX_EVENT_FLAGS_GROUP *g, ULONG flags, UINT option);
UINT tx_event_flags_get(TX_EVENT_FLAGS_GROUP *g, ULONG requested, UINT option, ULONG *actual,
                        ULONG wait);
#define TX_SUCCESS 0U
#define TX_NO_MEMORY 0x10U
#define TX_NO_WAIT 0U
#define TX_NO_TIME_SLICE 0U
#define TX_AUTO_START 1U
#define TX_TIMER_TICKS_PER_SECOND 1000U
#define RCC_RSR_IWDGRSTF (1U << 26)
#define STATE_HISTORY 8
#define REEF_TARGET_ALT 457.2f
#define COLD_REF_PRIORITY 6
#define COLD_REF_STACK_BYTES (6U * 1024U)

enum { Startup, Idle, Armed, Launch, Burnout, Coast, Apogee, Descent, Reef, Landed, Recovery };
enum { Launch_Requested = 1, Postinit_Requested = 2 };
enum { AscentKF, DescentKF };
#define Acq 0
#define Rel 0
#define option(x) (1U << (x))
#define load(p, o) (*(p))
#define store(p, v, o) (*(p) = (v))
#define fetch_or(p, v, o) (*(p) |= (v))

typedef struct { float alt, vel; } state_vec;
typedef struct { uint32_t flight; uint32_t idx, confidence, kf_deviations; } state_machine;
typedef struct { float vel_d, h_acc, v_acc; uint8_t fix_type, num_sv; } gps_nav;

extern state_vec sv[STATE_HISTORY];
extern state_machine sm;
extern volatile fu32 g_conf;
extern volatile gps_nav g_gps_nav;
extern TX_THREAD estimator_thread;
static inline uint32_t current(void) { return sm.flight; }

/* Test controls and observations. */
extern uint32_t stub_now_ms;
extern uint64_t stub_unix_ms;
extern bool stub_admitted, stub_can_actuate, stub_admit_refuses, stub_store_fails, stub_stopped;
extern uint32_t stub_resumed;
extern int stub_admit_calls, stub_descent_calls, stub_resume_calls, stub_keep_calls,
           stub_retire_calls, stub_irq_depth;

uint32_t now_ms(void);
void message(const char *text, bool important);
void descent_initialize(fu32 conf);
void timer_update(int which);
UINT tx_thread_resume(TX_THREAD *t);
UINT tx_thread_sleep(ULONG ticks);
UINT tx_byte_allocate(TX_BYTE_POOL *pool, VOID **p, ULONG size, ULONG wait);
UINT tx_thread_create(TX_THREAD *t, CHAR *name, void (*entry)(ULONG), ULONG input, VOID *stack,
                      ULONG size, UINT prio, UINT preempt, ULONG slice, UINT start);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);
void thread_comm_estimator_enter(void);
void thread_comm_estimator_leave(void);

/* fc_watchdog_recovery.h */
#define g_fc_watchdog_resumed stub_resumed
bool fc_watchdog_can_actuate(void);

/* persistent_store.h */
typedef enum { LAUNCHCORE_PERSIST_OK = 0, LAUNCHCORE_PERSIST_NOT_FOUND = 1,
               LAUNCHCORE_PERSIST_CORRUPT = 2, LAUNCHCORE_PERSIST_IO = 3 } launchcore_persist_status_t;
launchcore_persist_status_t persistent_store_get(uint32_t key, void *value, size_t *value_size);
launchcore_persist_status_t persistent_store_set(uint32_t key, const void *value, size_t value_size);

/* telemetry.h */
uint64_t telemetry_locked_unix_ms(uint32_t max_error_us);
int telemetry_stamp_after(uint16_t time_epoch, uint64_t stamp_ms, uint64_t since_unix_ms,
                          uint32_t max_error_us);

/* The backup domain the operator's ABORT latch uses (cold_ref.c): only the
 * registers it touches. The glue keeps the TAMP backup registers in a file
 * beside the store, so they survive a "reset" (the next process) unless the
 * test removes it (a full power loss without VBAT). */
typedef struct { volatile uint32_t DBPCR; } stub_pwr_t;
typedef struct { volatile uint32_t APB3ENR; } stub_rcc_t;
typedef struct { volatile uint32_t BKP30R, BKP31R; } stub_tamp_t;
extern stub_pwr_t stub_pwr;
extern stub_rcc_t stub_rcc;
extern stub_tamp_t stub_tamp;
#define PWR (&stub_pwr)
#define RCC (&stub_rcc)
#define TAMP (&stub_tamp)
#define PWR_DBPCR_DBP (1U << 0)
#define RCC_APB3ENR_RTCAPBEN (1U << 21)
static inline void __DSB(void) {}
#endif
