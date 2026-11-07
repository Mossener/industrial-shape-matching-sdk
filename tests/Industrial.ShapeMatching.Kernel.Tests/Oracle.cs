using System.Reflection;
using System.Security.Cryptography;
using System.Text.Json;
using Industrial.ShapeMatching.Internal;

internal static partial class Oracle
{
    static long assertions;
    static readonly List<object> Checks = [];
    static MethodInfo Method(string name) => typeof(VendorVoteMatch).GetMethod(name, BindingFlags.Static | BindingFlags.NonPublic) ?? throw new MissingMethodException(name);
    static object? Invoke(MethodInfo method, object?[] values)
    {
        try { return method.Invoke(null, values); }
        catch (TargetInvocationException error) { throw error.InnerException ?? error; }
    }
    static void Need(bool value, string message) { assertions++; if (!value) throw new InvalidDataException(message); }
    static void Eq(int expected, int actual, string context) { assertions++; if (expected != actual) throw new InvalidDataException($"{context}: expected {expected}, got {actual}"); }

    static int Main(string[] args)
    {
        string? Option(string key) { int i = Array.IndexOf(args, key); return i >= 0 && i + 1 < args.Length ? args[i + 1] : null; }
        string report = Path.GetFullPath(Option("--report") ?? Path.Combine("artifacts", "kernel-" + DateTime.UtcNow.ToString("yyyyMMddTHHmmssfffffff") + ".json"));
        if (File.Exists(report)) throw new IOException("Preserve previous evidence: " + report);
        int failed = 0;
        void Check(string name, Func<object> check)
        {
            long before = assertions;
            try { object detail = check(); Checks.Add(new { Name = name, Passed = true, Assertions = assertions - before, Detail = detail }); }
            catch (Exception error) { failed++; Checks.Add(new { Name = name, Passed = false, Assertions = assertions - before, Error = error.ToString() }); }
        }
        Check("all-511x511-sobel-pairs-three-thresholds-exact-formula-and-magnitude", VoteCode);
        Check("topk-full-sort-oracle-all-limits1-through512-signed-extremes-ties-strides", TopK);
        Check("accumulator-scalar-oracle-all-polarities-oddwidths-strides-poisoned-prefix", Accumulate);
        Check("optional-direction-lut-singleton-shape-and-immutable-read", DirectionTable);
        long originalHelperAssertions = assertions;
        Check("same-accumulator-changing-windows-and-gate-fallback-independent-score-sort", ReusedAccumulator);
        Check("actual-serial-parallel-match-seven-result-fields-identical", ParallelMatch);
        Check("cancelled-attempts-do-not-poison-following-real-match", CancellationRecovery);
        Check("optional-histogram-topk-boundaries-fullsort-equivalence-and-heap-fallback", HistogramTopK);
        Check("nonpositive-topk-strides-preserve-score-y-x-order-default-and-hinted", NonpositiveStrideTopK);
        Check("stride3-simd-independent-byte-votes-vector-tails-short-tables-and-canaries", SimdAccumulator);
        Check("localsearch-independent-scalar-fullsort-borders-ties-sentinels-and-guard-fallback", LocalSearchBoundaries);
        Check("horizontal-local-windows-independent-scalar-all-widths-tail-sentinels-and-short-table", HorizontalLocalWindows);
        Check("optional-native-wide-local-route-independent-fullsort-oracle", () => NativeLocalRoute(Option("--expect-native")));
        var result = new { Passed = failed == 0, Completed = true, Count = Checks.Count, Failed = failed, Assertions = assertions,
            OriginalHelperAssertions = originalHelperAssertions,
            Label = Option("--label") ?? "unlabelled", HarnessSHA256 = HashFile(typeof(Oracle).Assembly.Location),
            SdkAssemblySHA256 = HashFile(typeof(VendorVoteMatch).Assembly.Location),
            SourceBinding = "ProjectReference to Industrial.ShapeMatching; pinned extraction identity is established by source-provenance.json and the extraction audit.",
            TimingBudgetClaimed = false, ResourceRedClaimed = false, Checks };
        Directory.CreateDirectory(Path.GetDirectoryName(report)!);
        using (var stream = new FileStream(report, FileMode.CreateNew)) JsonSerializer.Serialize(stream, result, new JsonSerializerOptions { WriteIndented = true });
        Console.WriteLine(JsonSerializer.Serialize(new { result.Passed, result.Completed, result.Count, result.Failed, result.Assertions, Report = report }));
        return failed == 0 ? 0 : 1;
    }

    static object VoteCode()
    {
        const int side = 511, count = side * side; var gx = new short[count]; var gy = new short[count];
        for (int y = -255, i = 0; y <= 255; y++) for (int x = -255; x <= 255; x++, i++) { gx[i] = (short)x; gy[i] = (short)y; }
        var method = Method("VoteCode"); long pairs = 0;
        foreach (int threshold in new[] { 1, 50, 255 })
        {
            var magnitude = new float[count]; Array.Fill(magnitude, float.NaN);
            object?[] values = [gx, gy, threshold, null, magnitude]; Invoke(method, values); var code = (byte[])values[3]!;
            Eq(count, code.Length, "code length");
            for (int i = 0; i < count; i++)
            {
                int x = gx[i], y = gy[i]; float m = MathF.Sqrt(x * x + y * y);
                int expected = 181;
                if (m >= threshold)
                {
                    double degrees = Math.Atan2(y, x) / 0.017453292519943295;
                    expected = (int)Math.Round(-degrees / 2.0, MidpointRounding.ToEven) % 180;
                    if (expected < 0) expected += 180;
                }
                Eq(expected, code[i], "code formula"); Eq(BitConverter.SingleToInt32Bits(m), BitConverter.SingleToInt32Bits(magnitude[i]), "magnitude bits"); pairs++;
            }
            // The no-magnitude branch must produce exactly the same direction codes.
            object?[] withoutMagnitude = [gx, gy, threshold, null, null]; Invoke(method, withoutMagnitude);
            var codesWithoutMagnitude = (byte[])withoutMagnitude[3]!;
            Eq(count, codesWithoutMagnitude.Length, "code length without magnitude");
            for (int i = 0; i < count; i++) Eq(code[i], codesWithoutMagnitude[i], "null magnitude code");
        }
        return new { GradientPairs = count, Thresholds = new[] { 1, 50, 255 }, PairThresholdComparisons = pairs, IncludedZeroFlatSentinel = true, IncludedAxesAndDiagonals = true };
    }

    static object TopK()
    {
        var random = new Random(720635); int cases = 0; long entries = 0;
        var gates = new[] { int.MinValue, -9, 0, 1, int.MaxValue };
        // Every valid effective limit1..512 appears, including less/more than grid length.
        for (int limit = 1; limit <= 512; limit++)
        {
            int columns = 1 + random.Next(1, 38), rows = 1 + random.Next(1, 24), stride = (limit & 1) == 0 ? 1 : 3;
            int startX = limit % 3 == 0 ? -29 : 13, startY = limit % 4 == 0 ? -41 : 17;
            int gate = gates[limit % gates.Length]; var scores = new int[columns * rows];
            for (int i = 0; i < scores.Length; i++) scores[i] = (limit % 6) switch
            {
                0 => 0,
                1 => i % 4 == 0 ? int.MaxValue : i % 4 == 1 ? int.MinValue : -1,
                2 => random.Next(-3, 4),
                3 => random.Next(-10000, 10001),
                4 => i % 2 == 0 ? 6 : 7,
                _ => random.Next() * (i % 2 == 0 ? -1 : 1)
            };
            var saved = scores.ToArray();
            var expected = Enumerable.Range(0, scores.Length).Where(i => scores[i] >= gate)
                .Select(i => (Score: scores[i], X: startX + i % columns * stride, Y: startY + i / columns * stride))
                .OrderByDescending(v => v.Score).ThenBy(v => v.Y).ThenBy(v => v.X).Take(limit).ToArray();
            var actual = VendorVoteMatch.SelectTopCandidates(scores, columns, rows, startX, startY, stride, gate, limit);
            Eq(expected.Length, actual.Length, "topk length");
            for (int i = 0; i < expected.Length; i++) { Eq(expected[i].Score, actual[i].Score, "topk score"); Eq(expected[i].X, actual[i].X, "topk X"); Eq(expected[i].Y, actual[i].Y, "topk Y"); entries++; }
            Need(scores.SequenceEqual(saved), "TopK changed input accumulator"); cases++;
        }
        // Explicit guard coverage: zero limit maps to one, empty arrays stay empty.
        var effectiveOne = VendorVoteMatch.SelectTopCandidates([int.MinValue, int.MaxValue], 2, 1, -3, -5, 3, int.MinValue, 0);
        Eq(1, effectiveOne.Length, "limit0 effective1"); Eq(int.MaxValue, effectiveOne[0].Score, "extreme score priority"); Eq(0, effectiveOne[0].X, "effective1 X");
        Eq(0, VendorVoteMatch.SelectTopCandidates([], 0, 0, 0, 0, 1, int.MinValue, 512).Length, "empty grid");
        return new { Cases = cases + 2, LimitsCovered = "1..512", FullSortEntriesCompared = entries, Gates = gates, Strides = new[] { 1, 3 }, NegativeOrigins = true, SourceUnmodified = true };
    }

    static object Accumulate()
    {
        var method = Method("Accumulate"); int cases = 0; long cells = 0; var random = new Random(720636);
        foreach (int width in new[] { 9, 17, 31, 65 }) foreach (int height in new[] { 11, 19, 33 })
        foreach (int stride in new[] { 1, 3 }) foreach (int polarity in new[] { 0, 1, 2 }) foreach (int n in new[] { 0, 1, 7, 19 })
        {
            var code = new byte[width * height];
            for (int i = 0; i < code.Length; i++) code[i] = (byte)(i % 182 < 180 ? i % 182 : 181);
            var savedCode = code.ToArray(); var scene = new VendorVoteMatch.Scene { Width = width, Height = height, Code = code };
            var weights = VendorVoteMatch.Weights(polarity); var savedWeights = weights.ToArray();
            var wrows = new int[n]; var dx = new int[n]; var dy = new int[n];
            for (int k = 0; k < n; k++) { wrows[k] = random.Next(180) * 182; dx[k] = random.Next(-2, 3); dy[k] = random.Next(-2, 3); }
            int startX = 2, startY = 2, columns = (width - 5) / stride + 1, rows = (height - 5) / stride + 1;
            const int poison = unchecked((int)0xDEAD7206); var accumulator = Enumerable.Repeat(poison, columns * rows + 13).ToArray();
            Invoke(method, [scene, weights, wrows, dx, dy, n, startX, startY, stride, columns, rows, accumulator]);
            for (int y = 0; y < rows; y++) for (int x = 0; x < columns; x++)
            {
                int expected = 0;
                for (int k = 0; k < n; k++)
                {
                    int xx = startX + x * stride + dx[k], yy = startY + y * stride + dy[k];
                    Need(xx >= 0 && xx < width && yy >= 0 && yy < height, "Oracle generated an unbounded source access");
                    byte c = code[yy * width + xx]; if (c < 180) expected += weights[wrows[k] + c];
                }
                Eq(expected, accumulator[y * columns + x], "accumulator cell/clear"); cells++;
            }
            for (int i = columns * rows; i < accumulator.Length; i++) Eq(poison, accumulator[i], "accumulator outside prefix");
            Need(code.SequenceEqual(savedCode), "Accumulator mutated scene codes"); Need(weights.SequenceEqual(savedWeights), "Accumulator mutated weights"); cases++;
        }
        return new { Cases = cases, Cells = cells, Polarities = new[] { 0, 1, 2 }, Strides = new[] { 1, 3 }, Widths = new[] { 9, 17, 31, 65 }, IncludedFlatSentinel181 = true, PrefixPoisoned = true, TailCanary = true };
    }

    static object DirectionTable()
    {
        var field = typeof(VendorVoteMatch).GetField("DirectionCodes", BindingFlags.Static | BindingFlags.NonPublic);
        if (field is null) return new { Present = false, Required = false, Reason = "Baseline formula has no LUT; exact formula check still mandatory." };
        object lazy = field.GetValue(null) ?? throw new InvalidDataException("Direction LUT field was null");
        var value = lazy.GetType().GetProperty("Value") ?? throw new InvalidDataException("LUT must expose immutable published Value");
        var first = value.GetValue(lazy) as byte[] ?? throw new InvalidDataException("LUT Value is not byte[]");
        var second = value.GetValue(lazy) as byte[];
        Need(ReferenceEquals(first, second), "LUT creates fresh storage on repeated access"); Eq(512 * 512, first.Length, "LUT shape");
        var before = SHA256.HashData(first);
        object?[] read = [new short[] { -255, 0, 255 }, new short[] { 255, 0, -255 }, 1, null, null]; Invoke(Method("VoteCode"), read);
        Need(before.SequenceEqual(SHA256.HashData(first)), "VoteCode mutated the shared direction LUT");
        return new { Present = true, Required = false, SharedBacking = true, Bytes = first.Length, SHA256 = Convert.ToHexString(before) };
    }
    static string HashFile(string path) { using var stream = File.OpenRead(path); return Convert.ToHexString(SHA256.HashData(stream)); }
}
