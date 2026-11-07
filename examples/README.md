# Examples

Requirements: .NET SDK 10, x64. Run from the repository root. No image package,
OpenCV installation, camera or Python is needed for these managed examples.

```powershell
dotnet run --project examples/MatchImage -c Release -- --report artifacts/photo.json --overlay artifacts/photo.svg
dotnet run --project examples/Benchmark -c Release -- --scenario synthetic --iterations 100 --warmup 20 --threads 4 --report artifacts/benchmark.json
dotnet run --project examples/Benchmark -c Release -- --scenario photo --angle-min -180 --angle-max 180 --iterations 100 --warmup 20 --threads 4 --report artifacts/benchmark-photo-full.json
```

`MatchImage` localizes a crop of the supplied real CC0 photograph. Pass your own
8-bit binary **P5 PGM** image with `--scene file.pgm`, and either an independently
acquired template with `--template template.pgm` or explicit crop coordinates.
Use `--help` to list arguments. SVG output embeds the actual input raster and
draws the observed transformed template rectangle and center.

`Benchmark` creates eight distinct 1024 × 1024 frames, trains once, warms up,
then checks every measured result against independently supplied truth. The
synthetic case uses analytic polygons and changes position and angle. The photo
case translates the real photograph onto a constant canvas. It does **not**
represent eight independently acquired industrial photographs. Runtime includes
the `GrayImage` owned copy and `ShapeMatcher.Match`; I/O, rendering and model
training are excluded, with training reported separately. Mean, median, p95,
minimum, maximum, CPU/runtime, all input hashes and options are recorded. No
latency result is a guarantee for other templates, scenes or search ranges.

The native helper is optional. For an enabled-helper run, copy the built
`industrial_shape_native.dll` (Windows) into the example output directory before
starting a **new process**. An unavailable-helper decision is cached for that
process. Confirm helper usage separately with the kernel suite's forced-route
test: `--expect-native enabled` / `--expect-native disabled`.
