/* The FC does not decode zstd SEDSnet payloads (FC_ZSTD_DECODE OFF, the
 * default). zstd's decoder needs a ~31 KB context; this board's RAM is 91%
 * used and its newlib heap is at most 18.8 KB, so every decode failed anyway.
 * SEDSnet is built with SEDSNET_ZSTD_WORKSPACE and the FC never reserves a
 * decoder context, so SEDSnet does not advertise PAYLOAD_COMPRESSION and
 * refuses a compressed frame itself before reaching zstd; peers send plain.
 *
 * SEDSnet still references zstd's decoder entry points, and those references
 * would pull zstd's whole decoder (about 16 KB of flash) into the image.
 * Defining them here keeps it out. Each call refuses cleanly: a decode
 * returns zstd's generic error (SEDSnet then drops the frame as
 * "decompression failed") and is counted in g_zstd_decode_refused; creating a
 * decoder context fails. Nothing here touches the buffers.
 *
 * FC_ZSTD_DECODE ON leaves this file out and links the real decoder. */
#include <stddef.h>
#include <stdint.h>

#define ZSTD_STUB_ERROR ((size_t)-1) /* -ZSTD_error_GENERIC */

/* Decode calls that reached the stub. Stays 0 while SEDSnet refuses first. */
volatile uint32_t g_zstd_decode_refused __attribute__((used)) = 0U;

size_t ZSTD_decompress(void *dst, size_t dst_capacity, const void *src, size_t src_size);
size_t ZSTD_decompressDCtx(void *dctx, void *dst, size_t dst_capacity, const void *src,
                           size_t src_size);
void *ZSTD_initStaticDCtx(void *workspace, size_t workspace_size);
size_t ZSTD_estimateDCtxSize(void);

size_t ZSTD_decompress(void *dst, size_t dst_capacity, const void *src, size_t src_size)
{
    (void)dst; (void)dst_capacity; (void)src; (void)src_size;
    g_zstd_decode_refused++;
    return ZSTD_STUB_ERROR;
}

size_t ZSTD_decompressDCtx(void *dctx, void *dst, size_t dst_capacity, const void *src,
                           size_t src_size)
{
    (void)dctx; (void)dst; (void)dst_capacity; (void)src; (void)src_size;
    g_zstd_decode_refused++;
    return ZSTD_STUB_ERROR;
}

/* No decoder context: seds_init_zstd_workspace(decode) fails and the FC
 * keeps not advertising zstd decoding. */
void *ZSTD_initStaticDCtx(void *workspace, size_t workspace_size)
{
    (void)workspace; (void)workspace_size;
    return NULL;
}

size_t ZSTD_estimateDCtxSize(void)
{
    return ZSTD_STUB_ERROR;
}
