# Optional native local-scoring accelerator

This small C++17 library accelerates the managed matcher's ordered local
refinement. It does **not** implement template training or a complete image
matcher. The SDK works without it through its managed fallback. The library
has no OpenCV or device SDK dependency and is named `industrial_shape_native`.

## Build and verify

For a MinGW-w64 x64 toolchain on Windows (replace the paths as needed):

```powershell
$env:PATH = 'F:\mysys2\ucrt64\bin;' + $env:PATH
cmake -S native -B native/build -G Ninja -DCMAKE_BUILD_TYPE=Release `
  -DCMAKE_C_COMPILER=F:/mysys2/ucrt64/bin/gcc.exe `
  -DCMAKE_CXX_COMPILER=F:/mysys2/ucrt64/bin/g++.exe
cmake --build native/build
ctest --test-dir native/build --output-on-failure
cmake --install native/build --prefix native/install
```

The Windows binary is `native/build/industrial_shape_native.dll`. Place the
DLL in the application's native-library search directory when using the SDK's
optional accelerator. Do not rename or load the full CKVisionBuilder native
DLL. Compiler runtime dependencies depend on the selected compiler; include
its required runtimes and notices when redistributing a binary.

CMake consumers may use the installed package:

```cmake
find_package(IndustrialShapeNative CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE IndustrialShapeNative::industrial_shape_native)
```

The public header `include/industrial_shape_native.h` compiles as C99 and C++.
The tested environment is Windows x64, GCC 15.1.0 / MinGW-w64 UCRT64, CMake and
Ninja. Other platforms and compilers need their own validation.

## Low-level C ABI

`cvp_vendor_local_topk_v1` takes a tightly packed **direction-code image**,
not a raw grayscale image. The managed matcher prepares this representation.
The function is synchronous, reentrant and has no persistent state, internal
threads or heap allocations. It does not poll cancellation while scoring.

All memory belongs to the caller. Inputs must remain readable and unchanged
until return; output must remain writable. Buffers must not overlap. No pointer
is retained or released. In addition to lengths checked below, every pointer
must address the declared number of actual elements; C cannot verify object
extent from a pointer.

| Argument | Contract |
|---|---|
| `code`, `code_length`, `width`, `height` | Positive dimensions; `width * height <= code_length`; one byte per pixel, no row padding. Codes 0..179 index the table; 180..255 contribute zero. |
| `weights`, `weights_length` | Byte lookup data. Every `weight_rows[k]` must be nonnegative and have at least 180 bytes remaining. |
| `weight_rows`, `dx`, `dy`, `count` | Three arrays of `count` 32-bit elements; `count` is 1..4096. Displacements are integer pixels relative to a candidate center. Both `dy[k] * width` and `dy[k] * width + dx[k]` must fit signed 32 bits. |
| `hit_x`, `hit_y`, `hits` | Two arrays of `hits` centers; `hits` is 1..512. Each coordinate must allow adding and subtracting 2 without signed 32-bit overflow. |
| `wanted` | 1..512; limits the number of retained centers. |
| `min_x`, `max_x`, `min_y`, `max_y` | Inclusive center bounds intersected with each hit's 5x5 neighborhood. Empty intersections retain that hit with score -1, subject to center suppression. |
| `output`, `output_length` | At least `3 * min(wanted, hits)` writable `int32_t` elements. Length is measured in elements, not bytes. |

Each output triple contains integer **sum score**, x and y; the score is not the
public match confidence percentage. Features outside the scene contribute
zero. Each local maximum uses row-major y/x order and keeps the first pixel
on ties. Input hits are processed in their supplied order. A refined center
within 2 pixels of a previously retained center in **both** coordinates is
suppressed. The output preserves that ordered selection; it is not globally
sorted. The managed layer applies its own final sort.

A nonnegative return value is the number of triples written. A return of -1
means a rejected contract, and no output elements are written. Elements past
the returned count remain untouched. The exact pinned implementation uses
roughly 112 KiB of fixed local stack storage per concurrent call; callers using
custom small native thread stacks must account for it.

## Provenance and verification limits

`src/vendor_local_topk.h` is an exact byte-for-byte snapshot from
[`Mossener/CKVisionBuilder-x64`](https://github.com/Mossener/CKVisionBuilder-x64),
commit `57800a7a84b19ec90de9f18ac3ff210b0c418d97`, path
`src/native/vendor_local_topk.h`. SHA-256:

```text
05fb8c77a4bd4b944edd23092e2f1d49094c6fb3e4ea5e2a63fc679148d6c370
```

Only the independent entry point, build files, public C header and tests were
added around that snapshot. The source uses four interleaved scalar table
scores and a padded table for at most 256 features. It evaluates every local
position and feature; it does not introduce pruning or approximate scoring.

The contract suite compares exact triples against a simple scalar oracle over
192 reproducible randomized cases (including 256/257-feature transitions and
4096 features), 96 concurrent cases, ties, borders, empty windows, invalid
contracts and extreme coordinates. A separate C executable verifies C linkage
and header usability. These checks establish local-kernel parity; full-image
recognition accuracy and performance are measured by the SDK's separate tests.
See the repository license and provenance notices before redistribution.

中文：该目录只包含可选的局部评分加速库，使用冻结版本的 C++ 内核，不依赖
OpenCV。公开接口接收方向码图和权重表，而不是灰度原图。所有内存由调用方
持有；没有加载此库时，SDK 使用托管回退。上述精确性测试不代表整图识别验收。
