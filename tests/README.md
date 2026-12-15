# Validation

These are executable test programs, not `dotnet test` test adapters.

```powershell
dotnet run --project tests/Industrial.ShapeMatching.Tests -c Release -- --report artifacts/core-public.json
dotnet run --project tests/Industrial.ShapeMatching.Kernel.Tests -c Release -- --report artifacts/kernel.json --expect-native disabled
```

Use unique report paths to retain prior evidence. The kernel suite refuses to
overwrite existing reports; without `--report`, it creates a timestamped report
under `artifacts/`. Tests use the SDK assembly through `ProjectReference`.

- Core regressions and independent scalar kernel oracles were extracted from
  the pinned upstream commit `57800a7`; see the repository provenance document
  for the exact source identity. Original comments describe reverse-engineering
  evidence and its limitations; they are not claims of proprietary equivalence.
- Public API regressions cover packed/strided owned image snapshots, training
  support and masks, invalid options, independent synthetic translation/angle/
  scale truth, polarity, ROI, negatives, multiple targets, concurrent matching,
  cancellation recovery and concurrent disposal.
- A real CC0 photograph test checks known coordinates of a crop in the same
  source image. This is useful integration evidence, not independent industrial
  accuracy validation. See `examples/data/README.md` for provenance and license.
- The kernel suite includes independent formula and full-sort oracles, SIMD
  tails, canaries, direction codes, reusable buffers and a forced optional native
  route. For an enabled-helper run, copy the built helper beside the test
  executable before a new process, then pass `--expect-native enabled`.

Performance is measured separately by `examples/Benchmark` and does not run as
a noisy machine-independent CI time threshold. Synthetic and derived-photo
results must remain distinct from real industrial acceptance.
