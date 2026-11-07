# Real photograph fixture

`coffee-gray.pgm` is an 8-bit grayscale conversion of an actual photograph,
**Coffee**, by **Rachel Michetti**, courtesy of **Pikolo Espresso Bar**. It is
not a generated or rendered image. The upstream scikit-image documentation
states: "No copyright restrictions. CC0 by the photographer (Rachel Michetti)."

- Original: <https://github.com/scikit-image/scikit-image/blob/v0.25.2/skimage/data/coffee.png>
- License evidence: <https://github.com/scikit-image/scikit-image/blob/v0.25.2/skimage/data/_fetchers.py#L912-L927>
- CC0: <https://creativecommons.org/publicdomain/zero/1.0/>
- Original PNG SHA256: `CC02F8CA188B167C775A7101B5D767D1E71792CF762C33D6FA15A4599B5A8DE7`
- Converted PGM SHA256: `76749AA988EB03C970CC4A68405E378B1FBE0829E9071A71AEC3F01A8A079A4E`
- Dimensions: 600 × 400. No resize, denoising, sharpening or artificial targets.
- Conversion for each pixel: `floor((299*R + 587*G + 114*B + 500)/1000)`.

The default example learns a crop from this image and localizes that same crop
within the image. This demonstrates real-image SDK integration, **not** an
independent industrial accuracy dataset. Controlled synthetic transformations,
negatives and algorithm oracles are separate tests. Do not infer industrial
robustness or a universal latency guarantee from this single photograph.
