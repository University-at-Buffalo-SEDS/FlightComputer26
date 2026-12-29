/* The FC never compresses SEDSnet payloads: telemetry.c sets
 * payload_compress_threshold = SIZE_MAX because zstd's one-shot compressor
 * needs a ~3.8 KiB stack context plus a >= 18.9 KiB heap workspace, more
 * than this heap has, and it never reserves a SEDSnet zstd encoder context.
 * SEDSnet still references zstd's compressor entry points (the one-shot
 * ZSTD_compress, and the static-context calls of SEDSNET_ZSTD_WORKSPACE),
 * and those references made the linker pull zstd's whole compressor (about
 * 18 KB of flash that never runs). Defining them here satisfies them, so
 * zstd_compress.o and everything only it needs stay out of the image.
 * A compress call returns zstd's generic error code, which SEDSnet already
 * treats as "send the payload uncompressed"; creating an encoder context
 * fails, so seds_init_zstd_workspace never gets an encoder. */
#include <stddef.h>

#define ZSTD_STUB_ERROR ((size_t)-1) /* -ZSTD_error_GENERIC */

/* zstd's ZSTD_compressionParameters: six unsigned fields and the strategy
 * enum, 28 bytes. Passed and returned by value, so the size must match. */
typedef struct {
    unsigned window_log, chain_log, hash_log, search_log, min_match, target_length;
    unsigned strategy;
} zstd_cparams_stub;

size_t ZSTD_compress(void *dst, size_t dst_capacity, const void *src, size_t src_size,
                     int compression_level);
size_t ZSTD_compress2(void *cctx, void *dst, size_t dst_capacity, const void *src,
                      size_t src_size);
void *ZSTD_initStaticCCtx(void *workspace, size_t workspace_size);
size_t ZSTD_CCtx_setCParams(void *cctx, zstd_cparams_stub cparams);
size_t ZSTD_estimateCCtxSize_usingCParams(zstd_cparams_stub cparams);
zstd_cparams_stub ZSTD_getCParams(int compression_level, unsigned long long src_size,
                                  size_t dict_size);
zstd_cparams_stub ZSTD_adjustCParams(zstd_cparams_stub cparams, unsigned long long src_size,
                                     size_t dict_size);

size_t ZSTD_compress(void *dst, size_t dst_capacity, const void *src, size_t src_size,
                     int compression_level)
{
    (void)dst; (void)dst_capacity; (void)src; (void)src_size; (void)compression_level;
    return ZSTD_STUB_ERROR;
}

size_t ZSTD_compress2(void *cctx, void *dst, size_t dst_capacity, const void *src,
                      size_t src_size)
{
    (void)cctx; (void)dst; (void)dst_capacity; (void)src; (void)src_size;
    return ZSTD_STUB_ERROR;
}

void *ZSTD_initStaticCCtx(void *workspace, size_t workspace_size)
{
    (void)workspace; (void)workspace_size;
    return NULL;
}

size_t ZSTD_CCtx_setCParams(void *cctx, zstd_cparams_stub cparams)
{
    (void)cctx; (void)cparams;
    return ZSTD_STUB_ERROR;
}

size_t ZSTD_estimateCCtxSize_usingCParams(zstd_cparams_stub cparams)
{
    (void)cparams;
    return ZSTD_STUB_ERROR;
}

zstd_cparams_stub ZSTD_getCParams(int compression_level, unsigned long long src_size,
                                  size_t dict_size)
{
    (void)compression_level; (void)src_size; (void)dict_size;
    return (zstd_cparams_stub){0};
}

zstd_cparams_stub ZSTD_adjustCParams(zstd_cparams_stub cparams, unsigned long long src_size,
                                     size_t dict_size)
{
    (void)src_size; (void)dict_size;
    return cparams;
}
