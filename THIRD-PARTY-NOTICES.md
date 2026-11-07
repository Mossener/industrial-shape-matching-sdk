# Third-party notices

## Extracted CKVisionBuilder x64 source

The managed direction-voting implementation in `src/Industrial.ShapeMatching/Internal/` is adapted from:

<https://github.com/Mossener/CKVisionBuilder-x64>

- Commit: `57800a7a84b19ec90de9f18ac3ff210b0c418d97`
- Source files: `src/app/VendorVoteMatch.cs`, `src/app/VendorWorkers.cs`
- Transformation: namespace changed from `CKVision.Rebuilt` to `Industrial.ShapeMatching.Internal`; WPF and product glue were excluded. Exact source and destination SHA-256 values are in `src/Industrial.ShapeMatching/source-provenance.json`.

The optional native helper in `native/src/vendor_local_topk.h` is the pinned local scoring helper from the same commit. Its SHA-256 is recorded in `native/README.md`. The helper is distributed under the repository license for this adaptation, subject to the upstream project and source notices applicable to that file.

The SDK does **not** ship CKVisionBuilder executables, camera drivers, vendor plugins, vendor model files, OpenCV, line2Dup, or product runtime binaries. A native helper binary built by a consumer has compiler-runtime obligations; see `native/README.md`.

The core/kernel regression programs under `tests/` also adapt eight test sources from that fixed CKVisionBuilder commit. Their original Git blob identities and transformations are recorded in [tests/source-provenance.json](tests/source-provenance.json). Public SDK integration cases and file adapters were added for this extraction.

## Test image

The optional coffee photograph in `examples/data/` is the scikit-image `data/coffee` image. Its upstream source and license metadata are recorded alongside the fixture. Do not treat private LED fixtures from CKVisionBuilder as redistributable without their owner's permission.

## .NET sorting implementation

The specialized candidate sorting routines inside `Internal/VendorVoteMatch.cs` are adapted upstream from `.NET 10.0.3 ArraySortHelper<T>`'s comparison path. Copyright (c) .NET Foundation and Contributors, MIT licensed.

- Source: <https://github.com/dotnet/runtime/blob/v10.0.3/src/libraries/System.Private.CoreLib/src/System/Collections/Generic/ArraySortHelper.cs>
- Original license text: [licenses/dotnet-runtime-MIT.txt](licenses/dotnet-runtime-MIT.txt).
