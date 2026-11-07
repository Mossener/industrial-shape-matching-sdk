# Industrial Shape Matching SDK

[简体中文](README.zh-CN.md)

A standalone **.NET 10 / x64** SDK for locating a trained shape in grayscale images. It uses integer direction-code voting and coarse-to-fine pyramid search, extracted from the fast direction-voting backend in [CKVisionBuilder x64](https://github.com/Mossener/CKVisionBuilder-x64).

Use it for rigid-part localization, component alignment, and repeated-object inspection where translation, in-plane rotation and uniform scale are the required pose parameters. No neural model or GPU is needed. The .NET matching pipeline builds without WPF, OpenCV, a camera SDK or the CKVisionBuilder application.

## Capabilities

- Train once and reuse an immutable model across frames and concurrent calls.
- Search translation, rotation and uniform scale with selectable gradient polarity.
- Apply a template exclusion mask and a full-image ROI restricting model centers.
- Return center, angle, scale, score and template size, with subpixel pose refinement.
- Inspect learned features and preprocessing/search/refinement diagnostics.
- Cancel operations and reject invalid buffers or search settings explicitly.
- Use managed SIMD where supported, with scalar fallback and an optional small C++ local-scoring accelerator.

## Build and verify

Install the [.NET SDK 10](https://dotnet.microsoft.com/download/dotnet/10.0). Run from the repository root:

```powershell
dotnet build Industrial.ShapeMatching.slnx -c Release
dotnet run --project tests/Industrial.ShapeMatching.Tests -c Release
dotnet run --project tests/Industrial.ShapeMatching.Kernel.Tests -c Release
```

These tests are executable assertion programs. `dotnet test` alone does not execute them. The optional native helper has its own [CMake build and tests](native/README.md).

## Use the library

Reference `src/Industrial.ShapeMatching/Industrial.ShapeMatching.csproj` from your application, or build a local NuGet package with `dotnet pack`.

```csharp
using Industrial.ShapeMatching;

// One byte per pixel. Optional stride and offset support padded camera buffers.
var template = new GrayImage(templatePixels, templateWidth, templateHeight);
var model = ShapeModel.Train(template, new TrainingOptions
{
    PyramidLevels = 4,
    EdgeThreshold = 40,
    MaxFeatures = 200
});

using var matcher = new ShapeMatcher(); // Keep this instance across frames.
var image = new GrayImage(scenePixels, sceneWidth, sceneHeight, stride: sceneStride);
var report = matcher.Match(image, model, new SearchOptions
{
    MinimumAngle = -180, MaximumAngle = 180,
    MinimumScale = 1, MaximumScale = 1,
    MinimumScore = 60,
    MaxMatches = 1,
    Threads = 4,
    Polarity = Polarity.Either
});

foreach (var hit in report.Matches)
    Console.WriteLine($"({hit.X:F2}, {hit.Y:F2}), {hit.Angle:F2}°, " +
                      $"scale={hit.Scale:F4}, score={hit.Score:F1}");
```

`GrayImage` makes an owned snapshot, so the caller may reuse its input buffer after construction. Image decoding and snapshot construction occur outside `Match`; include them in end-to-end measurements when relevant. Nonzero mask pixels mean **exclude**. `SearchRegion` uses a half-open rectangle in full-image coordinates and restricts the model center.

The model center is `((templateWidth-1)/2, (templateHeight-1)/2)`. Scene coordinates have x right and y down; positive pose angle is clockwise. Returned angle is normalized to `(-180,180]`. Width and height are the original template dimensions; multiply by scale when constructing the transformed outline. Scores are 0–100 direction similarity, not probability. A valid search with no accepted target returns an empty collection.

Search angles must be within `[-360,360]`, in an ordered interval at most 360° wide. Scale is `0.05..10`, threads `1..16`, and both `MaxMatches` and `CandidateCount` are `1..64`, with enough candidates to cover the requested matches. Invalid options throw an argument exception. A template without usable support throws an invalid-operation exception. See [the API contract](docs/sdk-contract.md).

## Examples and timing

![Observed match on an actual coffee photograph](docs/images/coffee-result.png)

Actual photograph by Rachel Michetti, CC0. The green outline comes from the SDK output. This example trains a 260 × 300 crop from the same 600 × 400 image: expected center `(294.5,159.5)`, observed center `(294.328,159.550)`, angle `-0.131°`, score `96.41`. It demonstrates real-image integration; it is not an independent industrial accuracy benchmark.

The [photograph example](examples/MatchImage) reads PGM grayscale images without additional imaging packages. Its included photograph has source and license metadata under [examples/data](examples/data). The [benchmark](examples/Benchmark) separates controlled synthetic scenes from photographic scenarios and records options, image hashes and the timing boundary.

```powershell
dotnet run --project examples/MatchImage -c Release
dotnet run --project examples/Benchmark -c Release -- --scenario synthetic --threads 4 --warmup 20 --iterations 100 --report artifacts/benchmark.json
```

See [measured results and limitations](docs/validation.md). Search time depends on template support, image size, pose range, candidates, worker count and CPU. A historical near-10 ms result under one configuration is not a guarantee for arbitrary megapixel scenes. Training, decoding, UI rendering and acquisition are separate operations.

## Architecture and scope

The [architecture article](docs/architecture.md) describes training, direction maps, candidate search, refinement, workspace reuse and the optional native boundary. The first SDK provides the complete **managed .NET API**. The native C header exposes only a local-scoring helper. There is no full-pipeline C ABI, vendor `.smd` importer, model persistence, perspective/deformation matching or camera driver in this version.

This extraction preserves the committed upstream algorithm. The product's separate Gaussian retry wrapper and other matching backends are not included; difficult noisy or low-support scenes need application-specific validation. Do not infer physical measurement accuracy from synthetic pixel-coordinate tests.

## Source and license

Source baseline: CKVisionBuilder x64 commit [`57800a7`](https://github.com/Mossener/CKVisionBuilder-x64/tree/57800a7a84b19ec90de9f18ac3ff210b0c418d97), direction-voting backend 3. Exact hashes and extraction transformations are recorded in [source-provenance.json](src/Industrial.ShapeMatching/source-provenance.json).

The upstream implementation is an independent reconstruction informed by documented direction-voting behavior; this SDK does not claim vendor binary equivalence. It does not use the upstream product's line2Dup backend. SDK source and examples are licensed under [MIT](LICENSE); individual fixture and dependency notices appear in [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
