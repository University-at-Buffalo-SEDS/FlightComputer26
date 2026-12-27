#pragma once
#include "sedsnet_config.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  SedsRouter *r;
  uint8_t created;
  uint64_t start_time;
} RouterState;

extern RouterState g_router;

SedsResult tx_send(const uint8_t *bytes, size_t len, void *user);

SedsResult on_radio_packet(const SedsPacketView *pkt, void *user);
SedsResult on_time_sync_packet(const SedsPacketView *pkt, void *user);

SedsResult init_telemetry_router(void);

SedsResult log_telemetry_synchronous(SedsDataType data_type, const void *data,
                                     size_t element_count, size_t element_size);

SedsResult log_telemetry_asynchronous(SedsDataType data_type, const void *data,
                                      size_t element_count, size_t element_size);

SedsResult log_telemetry_string_asynchronous(SedsDataType data_type, const char *str);

/* Queue one unsigned-byte publication for the telemetry task to send. Use it
 * from small task stacks: the SDK's managed-variable/route work then runs on
 * the telemetry task's stack, not the caller's. */
SedsResult log_telemetry_queued_u8(SedsDataType data_type, const uint8_t *data,
                                   size_t element_count);

SedsResult dispatch_tx_queue(void);

void rx_asynchronous(const uint8_t *bytes, size_t len);

SedsResult process_rx_queue(void);

SedsResult dispatch_tx_queue_timeout(uint32_t timeout_ms);
SedsResult process_rx_queue_timeout(uint32_t timeout_ms);
SedsResult process_all_queues_timeout(uint32_t timeout_ms);

SedsResult print_telemetry_error(int32_t error_code);
SedsResult log_error_asynchronous(const char *fmt, ...);
SedsResult log_error_synchronous(const char *fmt, ...);
SedsResult log_error_asyncronous(const char *fmt, ...);
SedsResult log_error_syncronous(const char *fmt, ...);

SedsResult telemetry_poll_timesync(void);
SedsResult telemetry_announce_discovery(void);
SedsResult telemetry_poll_discovery(void);

uint64_t telemetry_now_ms(void);
uint64_t telemetry_unix_ms(void);
uint64_t telemetry_unix_s(void);
uint64_t telemetry_locked_unix_ms(uint32_t max_error_us);
/* Whether a packet stamp (time_epoch, ms) is later than since_unix_ms by the
 * locked network clock, across the time steps the router remembers: 1 yes,
 * 0 no (or an older epoch it cannot translate), -1 not known yet. */
int telemetry_stamp_after(uint16_t time_epoch, uint64_t stamp_ms, uint64_t since_unix_ms,
                          uint32_t max_error_us);
uint8_t telemetry_unix_is_valid(void);

void telemetry_set_unix_time_ms(uint64_t unix_ms);

void die(const char *fmt, ...);

#ifdef __cplusplus
}
#endif
