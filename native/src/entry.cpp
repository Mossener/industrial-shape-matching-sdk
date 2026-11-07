#include "industrial_shape_native.h"

static_assert(sizeof(int) == sizeof(int32_t), "This version requires 32-bit int");

// The implementation is an exact frozen source snapshot. Keep ABI export
// adaptation here so the kernel's provenance hash remains reproducible.
#define CVP_API extern "C" ISM_NATIVE_API
#include "vendor_local_topk.h"
