#ifndef FC_WATCHDOG_RECOVERY_H
#define FC_WATCHDOG_RECOVERY_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#ifndef BOARD_WATCHDOG_ENABLE
#define BOARD_WATCHDOG_ENABLE 0
#endif
typedef struct { void *data; uint32_t size; } fc_resume_region;
#define FC_RESUME_REGION(x) { (void *)&(x), sizeof(x) }
#if BOARD_WATCHDOG_ENABLE
extern volatile uint32_t g_fc_watchdog_resumed;
extern volatile uint32_t g_fc_watchdog_resume_rejected;
extern volatile uint32_t g_fc_watchdog_checkpoints;
void fc_watchdog_recovery_boot(uint32_t reset_flags);
void fc_watchdog_checkpoint(void);
bool fc_watchdog_hold_for_operator_reset(void);
bool fc_watchdog_begin_new_flight(void);
/* Kalman stop/reset: a stopped evaluation is never resumed after a reset. */
void fc_watchdog_discard_flight(void);
bool fc_watchdog_startup_reset_ready(void);
bool fc_watchdog_record_deployment(bool reef, bool manual);
bool fc_watchdog_can_actuate(void);
bool fc_watchdog_can_actuate_manual(void);
void kalman_resume_bindings(bool ascent);
/* The resume's live-sensor check (resume_check.h), fed by the evaluator. */
extern volatile uint32_t g_fc_watchdog_resume_check;
bool fc_watchdog_resume_unverified(void);
void fc_watchdog_resume_baro(uint32_t t_ms, float alt, const float accel[3]);
bool fc_watchdog_resume_poll(uint32_t t_ms);
#else
#define g_fc_watchdog_resumed 0U
#define g_fc_watchdog_resume_rejected 0U
static inline void fc_watchdog_recovery_boot(uint32_t f) { (void)f; }
static inline void fc_watchdog_checkpoint(void) {}
static inline bool fc_watchdog_hold_for_operator_reset(void) { return true; }
static inline bool fc_watchdog_begin_new_flight(void) { return true; }
static inline void fc_watchdog_discard_flight(void) {}
static inline bool fc_watchdog_startup_reset_ready(void) { return true; }
static inline bool fc_watchdog_record_deployment(bool r, bool m) { (void)r; (void)m; return true; }
static inline bool fc_watchdog_can_actuate(void) { return true; }
static inline bool fc_watchdog_can_actuate_manual(void) { return true; }
static inline bool fc_watchdog_resume_unverified(void) { return false; }
static inline void fc_watchdog_resume_baro(uint32_t t, float a, const float *g) { (void)t; (void)a; (void)g; }
static inline bool fc_watchdog_resume_poll(uint32_t t) { (void)t; return false; }
#endif
#endif
