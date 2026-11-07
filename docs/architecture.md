# Architecture

[简体中文](architecture.zh-CN.md)

The SDK preserves the direction-voting implementation extracted from [CKVisionBuilder x64](https://github.com/Mossener/CKVisionBuilder-x64/tree/57800a7a84b19ec90de9f18ac3ff210b0c418d97). It separates model training, per-frame matching and application integration. The primary algorithm is managed C#; an optional C++ helper accelerates local candidate scoring.

```mermaid
flowchart TD
    T[Gray template + exclusion mask] --> V[Validate dimensions and training options]
    V --> P[Integer image pyramid]
    P --> G[Sobel gradients]
    G --> N[Directional nonmaximum suppression]
    N --> C[Strong and weak contour support]
    C --> F[Sparse subpixel features per level]
    F --> M[Reusable immutable ShapeModel]
    I[Gray scene + stride + optional center ROI] --> B[Validate and pack rows]
    B --> S[Scene pyramid and direction code maps]
    S --> Q[Coarse rotation and scale hypotheses]
    M --> Q
    Q --> A[Integer weighted direction voting]
    A --> K[Bounded candidate selection]
    K --> L[Local search through finer levels]
    L --> R[Geometric subpixel refinement]
    R --> D[Score gate and duplicate suppression]
    D --> O[Poses and stage diagnostics]
    H[Optional C++ local TopK helper] -.-> K
    W[Exclusive workspace lease and bounded worker team] -.-> S
    W -.-> A
    W -.-> L
```

## Training

Training computes gradients and selects contour support with directional nonmaximum suppression, strong/weak support rules and spatial feature suppression. It retains feature positions, directions and normals at up to four pyramid levels. A nonzero exclusion mask pixel excludes a template point; it does not paint a new edge into the training image. Training owns its retained data, so subsequent changes to the caller's template do not modify the model.

The learning policy controls feature support. It does not change the public match acceptance threshold. The SDK intentionally keeps the committed upstream selection rules rather than substituting OpenCV contour extraction or a different training pipeline.

## Matching

For each scene, integer Sobel gradients feed a bounded direction lookup table. Valid signed directions use 180 two-degree codes. The matcher evaluates pre-rotated template offsets and byte weights with integer sums; available x64 SIMD instructions accelerate supported loops, with a managed scalar fallback.

Search begins on a coarse pyramid level. A stride-three scan proposes candidates across the configured angle and scale range. Bounded candidate selection limits further work. The matcher follows candidates through finer levels, searches local neighborhoods and refines geometry at subpixel resolution. Final scores are direction-agreement percentages from 0 to 100, **not calibrated probabilities**.

ROI limits acceptable **model centers** in full-image coordinates. It does not crop the input or require the entire transformed template to fit inside the ROI. The result count and score threshold are enforced after refinement and duplicate suppression.

## Memory, concurrency and lifetime

`ShapeModel` retains no WPF objects or native image handle. `ShapeMatcher` owns reusable scratch storage and resident workers; dispose it when its processing lifetime ends. The extracted worker implementation grants exclusive leases for retained scratch buffers. Overlapping calls use independent fallback work rather than sharing writable scene maps. Repeated-frame map reuse checks pixel content, dimensions and pyramid depth; changing an array in place must invalidate scene reuse.

`GrayImage` copies the supplied rows into an owned, immutable packed snapshot, including for already packed input. The caller can reuse its buffer after construction; `CopyPixels()` also returns a copy. This makes concurrent model and image reuse predictable. Image snapshot construction is measured separately from `ShapeMatcher.Match`; include both when measuring camera-buffer-to-result latency. Stage diagnostics measure the pipeline inside the wrapper; the benchmark also measures external elapsed time through the call's return, including workspace release.

## Native boundary

`native/` contains only a local TopK scoring helper and its C contract, independent of OpenCV. The managed library can operate without this helper. Missing library, missing symbol and architecture-load failures trigger the upstream managed fallback. The helper is an optimization of candidate scoring; it is not a separate complete matching engine or a C API for the full SDK.

## Extraction scope

No WPF application classes, workflow execution, image decoders, camera interfaces, vendor binaries, vendor model parsers, native line2Dup backend or product release machinery are included. The first API supports in-memory trained models. Model persistence and a complete C ABI are separate future API work.

See [source provenance](../src/Industrial.ShapeMatching/source-provenance.json) for exact upstream hashes and transformations, and [the SDK contract](sdk-contract.md) for acceptance criteria.
