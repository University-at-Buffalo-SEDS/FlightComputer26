#include "pad_compact.h"
#include "persistent_store.h"
#include "cold_ref.h"

volatile uint32_t g_pad_compact_runs __attribute__((used));
volatile uint32_t g_pad_compact_compactions __attribute__((used));
volatile uint32_t g_pad_compact_failures __attribute__((used));
volatile uint32_t g_pad_compact_status __attribute__((used));
volatile uint32_t g_pad_compact_free __attribute__((used));
volatile uint32_t g_pad_compact_wrong_thread __attribute__((used));

static uint8_t last_local = UINT8_MAX, last_network = UINT8_MAX;
static bool flown; /* past Armed since the last Startup: not until the next */

void pad_compact_on_state(uint8_t local_state, uint8_t network_state)
{
    /* Back in Startup (a reset, or the operator's Startup reset after a Stop:
     * a new Launch may be admitted) re-arms it; a Kalman stop returns to
     * Postinit or Armed and does not. */
    if (local_state == PAD_COMPACT_LOCAL_STARTUP) flown = false;
    if (local_state > PAD_COMPACT_LOCAL_ARMED) flown = true;
    /* The vehicle may be in the air (a reset in flight leaves the FC in
     * Startup with the restored network Fill or Armed): no reserve, and the
     * entry is kept for when the launch record has ended. */
    if (cold_ref_flight_open()) return;
    const bool entered =
        (local_state == PAD_COMPACT_LOCAL_POSTINIT && last_local != local_state) ||
        ((network_state == PAD_COMPACT_NET_FILL || network_state == PAD_COMPACT_NET_ARMED) &&
         last_network != network_state);
    last_local = local_state;
    last_network = network_state;
    if (!entered || flown) return;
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
