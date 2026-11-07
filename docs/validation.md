# Extraction validation — 2026-11-07

This SDK extracts the committed CKVisionBuilder x64 direction-voting backend at `57800a7a84b19ec90de9f18ac3ff210b0c418d97`. These are actual local runs on Windows x64, not historical product results or a comparison claiming algorithmic improvement.

## Build and correctness

| Check | Executed result |
|---|---|
| .NET library Release build | 0 warnings, 0 errors |
| Complete solution and verification script | All five .NET projects built; example, native tests and local package creation completed |
| Core and public API executable | 27 checks, 1,235 assertions, 0 failed |
| Managed kernel oracle executable | 13 checks, over 4.14 million assertions, 0 failed; native-enabled and forced scalar/fallback runs also passed |
| Committed upstream versus extracted SDK | 50/50 cases passed; 210 returned field values equal as IEEE754 bits |
| Standalone C++ Release build + CTest | 2/2 passed; 256 contract checks, including 192 seeded randomized and 96 concurrent cases |
| Installed C ABI consumer | Built with `find_package`, executed successfully |
| Package-only .NET consumer | Restored a local `.nupkg`, trained and matched without WPF, OpenCV, a native helper or a project reference |
| Source extraction | Both managed files equal the original bytes after namespace substitution; native kernel equals original bytes exactly |

The public checks cover stride/offset and owned image storage, invalid input, model support and masks, independent controlled pose truth, negatives, multiple objects, ROI, polarity, concurrency, cancellation, disposal and a real photograph. Kernel oracles cover direction LUTs, scalar/SIMD accumulation, candidate ordering, local search, borders and workspace reuse. Millions of scalar assertions do not mean millions of independent real images.

Review found that accepting angle ranges beyond the core's periodic refinement mapping could lose subpixel refinement. The wrapper now accepts endpoints only in `[-360,360]` with a span at most 360°. A deliberate mutation widening those bounds was initially missed by a range-width check; isolated out-of-range singleton intervals were added. The mutation then failed the intended regression check, and the restored code passed all 27 checks.

The [upstream parity report](evidence/original-parity.json) compares separately compiled committed sources against the SDK assembly. The [final check summary](evidence/sdk-checks.json) records native-enabled and explicitly disabled AVX2/SSSE3 runs. CMake initially failed when the local MinGW runtime directory was absent from PATH; rerunning with the documented toolchain directory on PATH completed the full verification script.

## Megapixel timing

Hardware: Intel Core i5-13500HX, 20 logical processors; Windows build 26200, .NET runtime 10.0.3 x64, SDK 10.0.103, AVX2 and SSSE3 available. The optional native helper was absent. Measured assembly SHA-256:

```text
2e603a778bbf68e03e2c85c5e6479108bd6de2874607ef6060c8e7da42f9c203
```

Each run used eight different 1024 × 1024 frames, 20 warmups and 100 measured calls, cycling changed frames so adjacent calls could not reuse an identical scene. The external timer includes **owned grayscale snapshot construction and the public Match call through return**. File decoding, fixture creation, training, acquisition and display are excluded. Scale is fixed at 1, score 60, one requested result, 64 candidates and no ROI. Every measured call passed the independent 1 px / 2° pose gates.

| Scenario | Angle range | Workers | Mean ms | Median ms | P95 ms | Pose gates |
|---|---:|---:|---:|---:|---:|---:|
| Controlled synthetic shape | ±20° | 4 | 2.612 | 2.530 | 3.221 | 100/100 |
| Controlled synthetic shape | ±180° | 4 | 3.839 | 3.797 | 4.282 | 100/100 |
| Controlled synthetic shape | ±20° | 1 | 3.905 | 3.855 | 4.452 | 100/100 |
| Translated real photograph on a constant canvas | ±20° | 4 | 5.054 | 5.003 | 5.575 | 100/100 |

The synthetic template is 96 × 80 with four retained pyramid levels and 120 actual features from a requested budget of 200. The photograph template is 260 × 300, three levels, 200 features. The photographic scenes contain the actual 600 × 400 coffee photograph translated onto a constant 1024 × 1024 canvas; they are **derived scenes**, not separately acquired megapixel industrial photographs. The synthetic images have sparse controlled content. These results demonstrate millisecond-level SDK execution under the stated configurations; they do not guarantee 10 ms for arbitrary parts, clutter, scale ranges or CPUs.

Reproduce from the repository root:

```powershell
dotnet run --project examples/Benchmark -c Release -- --scenario synthetic --threads 4 --warmup 20 --iterations 100 --angle-min -180 --angle-max 180 --report artifacts/full-angle.json
dotnet run --project examples/Benchmark -c Release -- --scenario photo --threads 4 --warmup 20 --iterations 100 --report artifacts/photo.json
```

Machine-readable summaries retain options, actual feature counts, all eight frame hashes, stage statistics, allocation/GC counters and the full local report's SHA-256:

- [Synthetic, four workers](evidence/bench-synthetic-t4.json)
- [Synthetic, full angle](evidence/bench-synthetic-full-t4.json)
- [Synthetic, one worker](evidence/bench-synthetic-t1.json)
- [Derived photographic scenes](evidence/bench-photo-t4.json)

## Real image evidence

The redistributable coffee example uses an actual CC0 photograph, with a template crop from the same source image. Expected center `(294.5,159.5)`; observed `(294.32794,159.54981)`, angle `-0.13111°`, score `96.40816`. The [visible result](images/coffee-result.png) is drawn from the actual SDK output. This is a file/API integration check, not an independent industrial dataset.

The SDK was also replayed against **all eight real LED photographs** in the upstream fixture manifest, using the original mask and fixed settings: two training levels, threshold 50, requested feature budget 128 (65 actually retained), full ±180° search, scale 1, score 70, one worker. It returned the correct target in 8/8, with no extra output and no missed target under the frozen fixture criteria. There was no smoothing retry or threshold adjustment.

These LED labels are approximate, with 12 px position tolerance, 10° angle tolerance and 180° symmetry. The largest observed errors were about **7.10 px and 6.81°**. One frame is the training-source image; seven are other photographs of the same LED sample. This supports detection of that sample; it does not establish precision metrology, general industrial accuracy or negative-set false-positive rates. Private inputs and full-resolution overlays remain local; [the result summary](evidence/led-replay.json) retains source hashes, truth, settings and every pose without publishing the image files. Single-call LED timings were not used as a benchmark.

## Limits and follow-up

No fresh camera capture, hardware latency, physical precision, broad industrial dataset, perspective/deformation, model persistence, full C ABI or vendor binary/model equivalence was verified. The product's separate Gaussian-retry wrapper is intentionally outside this extraction. The library provides a reproducible SDK boundary for further accuracy and performance work, rather than silently altering acceptance criteria during extraction.
