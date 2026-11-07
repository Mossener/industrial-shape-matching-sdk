using Industrial.ShapeMatching.Internal;
internal static partial class Oracle
{
    static object SimdAccumulator()
    {
        const int poison = unchecked((int)0xD173CAFE); int calls = 0; long cells = 0; var observations = new List<int>();
        void Run(int width, int stride, int columns, int rows, int n, int startX, int distribution, int weightCase, int lastWeightRow = 179)
        {
            int startY = 1, height = startY + (rows > 0 ? (rows - 1) * stride : 0) + 1;
            var code = new byte[width * height];
            for (int i = 0; i < code.Length; i++) code[i] = distribution switch { 0 => (byte)(i % 256), 1 => (byte)180, 2 => (byte)181, _ => (byte)((i * 71 + 17) % 256) };
            // Dedicated eight distinct source lanes catch dropped upper four
            // codes and lane reordering. Integer oracle reads every actual byte.
            if (stride == 3 && columns >= 8) for (int lane = 0; lane < 8; lane++) code[startY * width + startX + lane * 3] = (byte)(lane * 23 + 1);
            int maxCode = code.Max(v => (int)v), length = weightCase == 2 ? lastWeightRow * 182 + maxCode + 1 : 182 * 182;
            var weights = new byte[length];
            for (int i = 0; i < length; i++) weights[i] = weightCase == 1 ? (byte)255 : (byte)((i * 37 + i / 182 * 11 + 13) % 256);
            // Input arrays contain deliberate unused tail poison.
            var wrows = new int[n + 3]; var dx = new int[n + 3]; var dy = new int[n + 3];
            for (int k = 0; k < n; k++) { wrows[k] = (k == n - 1 ? lastWeightRow : (k * 47) % 180) * 182; dx[k] = 0; dy[k] = 0; }
            for (int k = n; k < n + 3; k++) { wrows[k] = int.MaxValue; dx[k] = int.MaxValue; dy[k] = int.MinValue; }
            var savedCode = code.ToArray(); var savedWeights = weights.ToArray(); var savedRows = wrows.ToArray(); var savedDx = dx.ToArray(); var savedDy = dy.ToArray();
            var accumulator = Enumerable.Repeat(poison, columns * rows + 13).ToArray(); var expected = new int[columns * rows];
            // Position-first, feature-inner long arithmetic is independent of
            // production feature-first loops, pointers, SIMD and table packing.
            for (int y = 0; y < rows; y++) for (int x = 0; x < columns; x++)
            {
                long sum = 0;
                for (int k = 0; k < n; k++) { int xx = startX + x * stride + dx[k], yy = startY + y * stride + dy[k]; Need(xx >= 0 && xx < width && yy >= 0 && yy < height, "Bad oracle coordinates"); sum += weights[wrows[k] + code[yy * width + xx]]; }
                expected[y * columns + x] = checked((int)sum);
            }
            Invoke(Method("Accumulate"), [new VendorVoteMatch.Scene { Width = width, Height = height, Code = code }, weights, wrows, dx, dy, n, startX, startY, stride, columns, rows, accumulator]);
            for (int i = 0; i < expected.Length; i++) { Eq(expected[i], accumulator[i], $"Accumulate w{width}/s{stride}/c{columns}/r{rows}/n{n}/x{startX}/d{distribution}/t{weightCase} cell{i}"); observations.Add(accumulator[i]); cells++; }
            for (int i = expected.Length; i < accumulator.Length; i++) Eq(poison, accumulator[i], "Accumulator tail overwritten");
            Need(code.SequenceEqual(savedCode) && weights.SequenceEqual(savedWeights) && wrows.SequenceEqual(savedRows) && dx.SequenceEqual(savedDx) && dy.SequenceEqual(savedDy), "Accumulate mutated read-only input"); calls++;
        }
        foreach (int width in new[] { 27, 28, 29, 52, 79 }) foreach (int stride in new[] { 1, 2, 3, 4 })
        foreach (int columns in Enumerable.Range(0, 18)) foreach (int rows in new[] { 0, 1, 3 })
        foreach (int n in new[] { 0, 1, 8, 19 })
        {
            if (columns > 0 && (columns - 1) * stride >= width) continue;
            int key = width + columns + rows + n; Run(width, stride, columns, rows, n, 0, key % 4, key % 3);
        }
        // Exact vector source read boundary, last scene row, all tail widths.
        foreach (int remaining in new[] { 21, 22, 27, 28, 29, 30 }) foreach (int width in new[] { 32, 52, 79 })
        foreach (int rows in new[] { 1, 3 }) foreach (int n in new[] { 1, 7, 19 })
        { int start = width - remaining; if (start < 0) continue; int columns = Math.Min(17, (remaining - 1) / 3 + 1); Run(width, 3, columns, rows, n, start, 0, 0); }
        // Every canonical table row, including last row, with arbitrary actual
        // bytes (sentinels intentionally nonzero) proves lookup equivalence.
        for (int row = 0; row < 180; row++) foreach (int distribution in new[] { 0, 1, 2, 3 }) Run(79, 3, 17, 1, 1, 0, distribution, 0, row);
        // Maximum production count: 4096*255=1044480, not saturating16-bit.
        Run(52, 3, 16, 1, 4096, 1, 0, 1);
        byte[] bytes = new byte[observations.Count * sizeof(int)]; Buffer.BlockCopy(observations.ToArray(), 0, bytes, 0, bytes.Length);
        return new { Calls = calls, Cells = cells, Avx2Supported = System.Runtime.Intrinsics.X86.Avx2.IsSupported,
            Ssse3Supported = System.Runtime.Intrinsics.X86.Ssse3.IsSupported, Strides = new[] { 1, 2, 3, 4 }, MaximumFeatures = 4096,
            DistinctEightLanes = true, WidthMinus28And27 = true, ArbitraryWeightsAndByteCodes = true, ShortWeightTables = true,
            ObservationsSHA256 = Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(bytes)) };
    }
}
