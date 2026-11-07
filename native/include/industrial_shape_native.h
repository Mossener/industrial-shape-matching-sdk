#ifndef INDUSTRIAL_SHAPE_NATIVE_H
#define INDUSTRIAL_SHAPE_NATIVE_H

#include <stdint.h>

#if defined(_WIN32)
# if defined(INDUSTRIAL_SHAPE_NATIVE_BUILD)
#  define ISM_NATIVE_API __declspec(dllexport)
# else
#  define ISM_NATIVE_API __declspec(dllimport)
# endif
#elif defined(__GNUC__)
# define ISM_NATIVE_API __attribute__((visibility("default")))
#else
# define ISM_NATIVE_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Optional ordered local-scoring accelerator; see native/README.md.
 * All buffers are borrowed for this synchronous call. No input is modified.
 * Point arrays have count elements; hit arrays have hits elements. Output
 * contains triples (score,x,y), with capacity measured in int32_t elements.
 * Return: number of output triples, or -1 on rejection without output writes.
 * Callers must supply valid, nonoverlapping buffers of the declared lengths.
 */
ISM_NATIVE_API int cvp_vendor_local_topk_v1(
    const uint8_t* code, int code_length, int width, int height,
    const uint8_t* weights, int weights_length,
    const int32_t* weight_rows, const int32_t* dx, const int32_t* dy, int count,
    const int32_t* hit_x, const int32_t* hit_y, int hits, int wanted,
    int min_x, int max_x, int min_y, int max_y,
    int32_t* output, int output_length);

#ifdef __cplusplus
}
#endif

#endif
