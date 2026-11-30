/* Core/Src/sdpipeline_off.c */

/* Built instead of sdpipeline.c without the on-board logger (--no-sd, no
 * SD_AVAILABLE). Producers keep their unconditional calls and every record is
 * discarded; the generated FileX thread still runs sd_pipeline_task, and the
 * health counters stay defined and read zero. */

#include "platform.h"
#include "fctypes.h"
#include "fcapi.h"
#include "sd_vector_format.h"
#include "fc_sd_events.h"

volatile uint32_t g_sd_launch_closed;
volatile uint32_t g_sd_unavailable_drops;
volatile uint32_t g_sd_enqueued_records;
volatile uint32_t g_sd_written_records;
volatile uint32_t g_sd_flushed_records;
volatile uint32_t g_sd_shutdown_lost_records;
volatile uint32_t g_sd_shutdown_lost_events;
volatile uint32_t g_sd_write_errors;
volatile uint32_t g_sd_max_write_ms;
volatile uint32_t g_sd_format_errors;
volatile uint32_t g_sd_lock_contention_drops;

void sd_launch_landed(uint32_t tick) { (void)tick; }

fi16 seds_ftoa4(char *dst, fu16 capacity, const float *data, fu8 count)
{
    return (fi16)sd_format_vector(dst, capacity, data, count);
}

void sd_append_f32(SedsDataType ty, const float *data, fu8 count)
{
    (void)ty; (void)data; (void)count;
}

void sd_append_sensor(unsigned sensor, const float *raw, const float *converted, fu8 count)
{
    (void)sensor; (void)raw; (void)converted; (void)count;
}

void sd_append_string(SedsDataType ty, const char *str) { (void)ty; (void)str; }

void sd_conclude(void) {}

/* The FileX thread mounts the card, then has no logger to run. */
void sd_pipeline_task(void) {}
