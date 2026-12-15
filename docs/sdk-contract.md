# SDK contract

This first SDK extracts the **direction-voting backend (backend 3)** from the pinned upstream product source. It is a .NET library with an optional native scoring helper. The other product backends, WPF application, image decoders, camera drivers and proprietary vendor runtimes are outside this package.

## Acceptance criteria

- Build the library and console applications from this repository using .NET SDK 10, without the product application, WPF, OpenCV or a camera SDK.
- Train a reusable model and match grayscale scenes with translation, rotation and scale search, polarity selection, a template exclusion mask, center ROI, cancellation and bounded result count.
- Validate dimensions, stride, offset, numerical search limits and model support at the public boundary.
- Preserve the committed upstream algorithm; changes needed for namespace, interop and data contracts are identified in the provenance manifest.
- Run independent pose/negative-input/concurrency checks and compare extracted internals against their upstream baseline.
- Build and execute a standalone oracle for the optional native kernel, including edge and invalid inputs.
- Publish measured performance with image identity, dimensions, options, warmup, sample count, hardware and timing boundary. Synthetic timing scenes are labelled as synthetic; photographic examples retain source notices. The current extraction does not make a universal megapixel/10 ms claim.
- Publish only reviewed SDK source, tests, small licensed fixtures, examples and documentation to the new public repository.

## Compatibility scope

The first package exposes managed .NET calls. The C header under `native/` exposes the optional **local scoring helper**, not the complete matching pipeline. The public API is versioned independently of the upstream product version. There is no vendor `.smd` model reader or model persistence format in this first version. Train a model from its source template and reuse it in memory.
