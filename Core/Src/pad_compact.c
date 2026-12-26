#include "pad_compact.h"
#include "persistent_store.h"

volatile uint32_t g_pad_compact_runs __attribute__((used));
volatile uint32_t g_pad_compact_compactions __attribute__((used));
volatile uint32_t g_pad_compact_failures __attribute__((used));
volatile uint32_t g_pad_compact_status __attribute__((used));
volatile uint32_t g_pad_compact_free __attribute__((used));
volatile uint32_t g_pad_compact_wrong_thread __attribute__((used));

static bool was_postinit;


void pad_compact_on_state(bool in_postinit)
{
    const bool entered = in_postinit && !was_postinit;
    was_postinit = in_postinit;
    if (!entered) return;
    if (!pad_compact_on_telemetry_thread()) {
        ++g_pad_compact_wrong_thread;
        return;
    }
    bool compacted = false;
    uint32_t free_bytes = 0U;
    const launchcore_persist_status_t status =
        persistent_store_reserve(PAD_COMPACT_BUDGET_BYTES, &compacted, &free_bytes);
    ++g_pad_compact_runs;
    g_pad_compact_status = (uint32_t)status;
    g_pad_compact_free = free_bytes;
    if (compacted) ++g_pad_compact_compactions;
    if (status != LAUNCHCORE_PERSIST_OK) {
        ++g_pad_compact_failures;
        pad_compact_report_failure((uint32_t)status);
    }
}
