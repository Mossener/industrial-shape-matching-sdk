using System.Diagnostics;
using System.Security.Cryptography;
using Industrial.ShapeMatching.Internal;

internal static partial class Oracle
{
    static int ScalarScore(VendorVoteMatch.Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy, int n, int x, int y)
    {
        int score = 0;
        for (int k = 0; k < n; k++)
        {
            int xx = x + dx[k], yy = y + dy[k];
            if (xx < 0 || yy < 0 || xx >= scene.Width || yy >= scene.Height) continue;
            byte code = scene.Code[yy * scene.Width + xx];
            if (code < 180) score += weights[wrows[k] + code];
        }
        return score;
    }

    static ((int Score, int X, int Y)[] Hits, int[] Scores) FullTopKOracle(VendorVoteMatch.Scene scene, byte[] weights,
        int[] wrows, int[] dx, int[] dy, int n, int windowX0, int windowX1, int windowY0, int windowY1, int stride, int k, int gate,
        int positionMinX, int positionMaxX, int positionMinY, int positionMaxY)
    {
        int minX = Math.Min(0, dx.Take(n).DefaultIfEmpty(0).Min()), maxX = Math.Max(0, dx.Take(n).DefaultIfEmpty(0).Max());
        int minY = Math.Min(0, dy.Take(n).DefaultIfEmpty(0).Min()), maxY = Math.Max(0, dy.Take(n).DefaultIfEmpty(0).Max());
        int startX = Math.Max(windowX0, -minX), endX = Math.Min(windowX1, scene.Width - 1 - maxX);
        int startY = Math.Max(windowY0, -minY), endY = Math.Min(windowY1, scene.Height - 1 - maxY);
        if (endX < startX || endY < startY) return ([], []);
        int columns = (endX - startX) / stride + 1, rows = (endY - startY) / stride + 1;
        var all = new List<(int Score, int X, int Y)>(); var scores = new int[columns * rows];
        for (int y = 0; y < rows; y++) for (int x = 0; x < columns; x++)
        {
            int xx = startX + x * stride, yy = startY + y * stride;
            int score = ScalarScore(scene, weights, wrows, dx, dy, n, xx, yy); scores[y * columns + x] = score;
            if (score >= gate) all.Add((score, xx, yy));
        }
        var seeds = all.OrderByDescending(p => p.Score).ThenBy(p => p.Y).ThenBy(p => p.X).Take(Math.Max(k * 8, 32)).ToArray();
        var result = new List<(int Score, int X, int Y)>();
        foreach (var seed in seeds)
        {
            int score = -1, bestX = seed.X, bestY = seed.Y;
            for (int y = Math.Max(positionMinY, seed.Y - 2); y <= Math.Min(positionMaxY, seed.Y + 2); y++)
            for (int x = Math.Max(positionMinX, seed.X - 2); x <= Math.Min(positionMaxX, seed.X + 2); x++)
            {
                int value = ScalarScore(scene, weights, wrows, dx, dy, n, x, y);
                if (value > score) { score = value; bestX = x; bestY = y; }
            }
            if (!result.Any(p => Math.Abs(p.X - bestX) <= 2 && Math.Abs(p.Y - bestY) <= 2)) result.Add((score, bestX, bestY));
            if (result.Count >= k) break;
        }
        // Local refinements can tie. Match the established public score-only
        // ordering without assigning an invented new tie policy.
        result.Sort(static (a, b) => b.Score.CompareTo(a.Score));
        return (result.ToArray(), scores);
    }

    static object ReusedAccumulator()
    {
        const int width = 53, height = 41, n = 13, k = 7;
        var random = new Random(720637); var code = new byte[width * height];
        for (int i = 0; i < code.Length; i++) code[i] = (byte)(i % 7 == 0 ? 181 : random.Next(180));
        var scene = new VendorVoteMatch.Scene { Width = width, Height = height, Code = code };
        var dx = new int[n]; var dy = new int[n]; var wrows = new int[n];
        for (int i = 0; i < n; i++) { dx[i] = random.Next(-3, 4); dy[i] = random.Next(-2, 3); wrows[i] = random.Next(180) * 182; }
        (int X0, int X1, int Y0, int Y1, int Stride)[] windows = [ (0, 52, 0, 40, 1), (7, 22, 9, 24, 3),
            (0, 45, 0, 33, 3), (19, 25, 13, 17, 1), (0, 52, 0, 40, 1), (51, 52, 39, 40, 3) ];
        var method = Method("TopK"); bool explicitReuseSupported = method.GetParameters().Length == 19; int calls = 0; long cells = 0;
        foreach (int polarity in new[] { 0, 1, 2 })
        {
            var weights = VendorVoteMatch.Weights(polarity);
            var accumulator = Enumerable.Repeat(unchecked((int)0xAC720637), width * height + 19).ToArray();
            foreach (var window in windows)
            {
                int[] before = accumulator.ToArray(); int impossibleGate = 100 * n + 1;
                var emptyOracle = FullTopKOracle(scene, weights, wrows, dx, dy, n, window.X0, window.X1, window.Y0, window.Y1, window.Stride, k, impossibleGate, 0, width - 1, 0, height - 1);
                object?[] Args(int gate, bool reuse)
                {
                    object?[] values = [scene, weights, wrows, dx, dy, n, window.X0, window.X1, window.Y0, window.Y1, window.Stride, k, gate, 0, width - 1, 0, height - 1, accumulator];
                    return explicitReuseSupported ? [.. values, reuse] : values;
                }
                var empty = ((IEnumerable<(int Score, int X, int Y)>)Invoke(method, Args(impossibleGate, false))!).ToArray();
                Eq(0, empty.Length, "impossible gate has no TopK seeds");
                for (int i = 0; i < emptyOracle.Scores.Length; i++) { Eq(emptyOracle.Scores[i], accumulator[i], "current window score prefix"); cells++; }
                for (int i = emptyOracle.Scores.Length; i < accumulator.Length; i++) Eq(before[i], accumulator[i], "outside current window prefix unchanged");
                int[] scored = accumulator.ToArray();
                var expected = FullTopKOracle(scene, weights, wrows, dx, dy, n, window.X0, window.X1, window.Y0, window.Y1, window.Stride, k, 0, 0, width - 1, 0, height - 1);
                var actual = ((IEnumerable<(int Score, int X, int Y)>)Invoke(method, Args(0, true))!).ToArray();
                Eq(expected.Hits.Length, actual.Length, "gate0 reused TopK count");
                for (int i = 0; i < actual.Length; i++) { Eq(expected.Hits[i].Score, actual[i].Score, "gate0 reused score"); Eq(expected.Hits[i].X, actual[i].X, "gate0 reused X"); Eq(expected.Hits[i].Y, actual[i].Y, "gate0 reused Y"); }
                Need(accumulator.SequenceEqual(scored), "reuseScores recomputed or changed the scored buffer"); calls += 2;
            }
        }
        return new { Calls = calls, WindowSequencePerPolarity = windows.Length, CheckedPrefixCells = cells, ExplicitReuseSupported = explicitReuseSupported,
            IncludesLargeSmallLargeWindows = true, IncludesEmptyClippedWindow = true, GateTransition = "unreachable >maximum to0", IndependentOracle = "scalar full-grid scoring + complete seed sort + scalar local refinement" };
    }

    static byte[] RenderGray(int width, int height, double centerX, double centerY, double angle, double scale, bool invert = false)
    {
        double a = angle * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a);
        static bool Foreground(double x, double y) => (x >= -34.5 && x < -10.5 && y >= -27.5 && y < 27.5)
            || (x >= -34.5 && x < 28.5 && y >= 3.5 && y < 27.5) || (x >= 9.5 && x < 29.5 && y >= -25.5 && y < -11.5);
        var bytes = new byte[width * height];
        for (int y = 0; y < height; y++) for (int x = 0; x < width; x++)
        {
            double sum = 0;
            for (int yy = 0; yy < 4; yy++) for (int xx = 0; xx < 4; xx++)
            {
                double dx = x + (xx + .5) / 4 - .5 - centerX, dy = y + (yy + .5) / 4 - .5 - centerY;
                sum += Foreground((c * dx + s * dy) / scale, (-s * dx + c * dy) / scale) ? 215 : 30;
            }
            byte value = (byte)Math.Round(sum / 16); bytes[y * width + x] = invert ? (byte)(255 - value) : value;
        }
        return bytes;
    }

    static VendorVoteMatch.SearchOptions Options(int threads, bool wide = false) => new(wide ? -180 : -20, wide ? 180 : 20,
        wide ? .5 : 1, wide ? 2 : 1, 1, 70, 50, 2, 96, 16, threads, 56, 0);
    static string PixelsHash(byte[] value) => Convert.ToHexString(SHA256.HashData(value));
    static string ModelFingerprint(VendorVoteMatch.Model model)
    {
        using var stream = new MemoryStream(); using var writer = new BinaryWriter(stream);
        writer.Write(model.TemplateWidth); writer.Write(model.TemplateHeight); writer.Write(model.Threshold); writer.Write(model.TotalPoints);
        foreach (var layer in model.Levels) { writer.Write(layer.Width); writer.Write(layer.Height); writer.Write(layer.Count); foreach (var array in new[] { layer.Dx, layer.Dy, layer.Dir }) foreach (float f in array) writer.Write(f); }
        writer.Flush(); return PixelsHash(stream.ToArray());
    }
    static void SameHits(MatchResult[] expected, MatchResult[] actual, string label)
    {
        Eq(expected.Length, actual.Length, label + " count");
        for (int i = 0; i < expected.Length; i++)
        {
            var left = new[] { expected[i].X, expected[i].Y, expected[i].Angle, expected[i].Scale, expected[i].Score, expected[i].Width, expected[i].Height };
            var right = new[] { actual[i].X, actual[i].Y, actual[i].Angle, actual[i].Scale, actual[i].Score, actual[i].Width, actual[i].Height };
            for (int f = 0; f < left.Length; f++) Need(BitConverter.DoubleToInt64Bits(left[f]) == BitConverter.DoubleToInt64Bits(right[f]), label + " result bits differ");
        }
    }

    static object ParallelMatch()
    {
        var template = RenderGray(96, 80, 47.5, 39.5, 0, 1); string templateHash = PixelsHash(template);
        var model = VendorVoteMatch.Build(template, 96, 80, null, 2, 50, 96, CancellationToken.None); string modelHash = ModelFingerprint(model);
        var evidence = new List<object>();
        foreach (var test in new[] { (Angle: 0.0, Invert: false, Polarity: 0, Roi: false), (Angle: 13.25, Invert: false, Polarity: 2, Roi: true), (Angle: -12.5, Invert: true, Polarity: 1, Roi: false) })
        {
            var image = RenderGray(160, 136, 80.25, 67.75, test.Angle, 1, test.Invert); string imageHash = PixelsHash(image);
            int[]? roi = test.Roi ? [35, 22, 92, 92] : null;
            var serial = VendorVoteMatch.Match(image, 160, 136, roi, model, Options(1), test.Polarity, CancellationToken.None, out var st);
            var parallel = VendorVoteMatch.Match(image, 160, 136, roi, model, Options(4), test.Polarity, CancellationToken.None, out var pt);
            Need(serial.Length == 1, "Deterministic positive must not establish equality through two misses");
            Need(Math.Abs(serial[0].X - 80.25) < 1.5 && Math.Abs(serial[0].Y - 67.75) < 1.5, "Deterministic positive localization failed");
            Need(Math.Abs(Math.IEEERemainder(serial[0].Angle - test.Angle, 360)) < 2.5, "Deterministic positive angle failed");
            SameHits(serial, parallel, "serial/parallel");
            foreach (int threads in new[] { 2, 8, 12, 4, 2 })
                SameHits(serial, VendorVoteMatch.Match(image, 160, 136, roi, model, Options(threads), test.Polarity, CancellationToken.None, out _), "resident team " + threads);
            using (var busy = VendorWorkers.Shared.TryLease(12))
            {
                Need(busy is not null, "Cannot reserve resident team for occupied fallback");
                var calls = Enumerable.Range(0, 4).Select(callIndex => Task.Run(() =>
                    VendorVoteMatch.Match(image, 160, 136, roi, model, Options(4), test.Polarity, CancellationToken.None, out _))).ToArray();
                Task.WaitAll(calls);
                foreach (var call in calls) SameHits(serial, call.Result, "occupied-team concurrent fallback");
            }
            Need(PixelsHash(image) == imageHash && PixelsHash(template) == templateHash && ModelFingerprint(model) == modelHash, "Serial/parallel Match mutated input/model");
            evidence.Add(new { test.Angle, test.Polarity, test.Roi, SerialPoses = st.Poses, ParallelPoses = pt.Poses, Hits = serial.Length, ResultFieldsCompared = serial.Length * 7, Exact = true });
        }
        return new { Cases = evidence.Count, SerialThreads = 1, ParallelThreads = 4, Evidence = evidence };
    }

    static object CancellationRecovery()
    {
        var template = RenderGray(96, 80, 47.5, 39.5, 0, 1); string templateHash = PixelsHash(template);
        var image = RenderGray(256, 224, 128.25, 111.75, 7.5, 1); string imageHash = PixelsHash(image);
        var model = VendorVoteMatch.Build(template, 96, 80, null, 2, 50, 96, CancellationToken.None); string modelHash = ModelFingerprint(model);
        var baseline = VendorVoteMatch.Match(image, 256, 224, null, model, Options(1), 2, CancellationToken.None, out _);
        Need(baseline.Length == 1, "Cancellation recovery baseline must find the deterministic target");
        bool preCancelled = false;
        try { _ = VendorVoteMatch.Match(image, 256, 224, null, model, Options(4), 2, new CancellationToken(true), out _); }
        catch (OperationCanceledException) { preCancelled = true; }
        Need(preCancelled, "Precancelled Match did not observe cancellation");
        SameHits(baseline, VendorVoteMatch.Match(image, 256, 224, null, model, Options(4), 2, CancellationToken.None, out _), "after precancel");
        var attempts = new List<object>();
        foreach (int delay in new[] { 1, 10 })
        {
            using var source = new CancellationTokenSource(); source.CancelAfter(delay);
            bool tokenAlreadyCancelled = source.IsCancellationRequested, observed = false, completed = false; int returned = 0;
            var timer = Stopwatch.StartNew();
            try { returned = VendorVoteMatch.Match(image, 256, 224, null, model, Options(4, wide: true), 2, source.Token, out _).Length; completed = true; }
            catch (OperationCanceledException) { observed = true; Need(source.IsCancellationRequested, "Match reported cancellation without a cancelled token"); }
            timer.Stop();
            // Timer races are reported, not turned into a functional failure.
            // A run that completes before CancelAfter is explicitly not claimed
            // as an observed mid-call cancellation.
            attempts.Add(new { RequestedDelayMilliseconds = delay, TokenAlreadyCancelledBeforeCall = tokenAlreadyCancelled,
                CancellationObserved = observed, CompletedBeforeCancellationObserved = completed, ReturnedHits = returned, ElapsedMilliseconds = timer.Elapsed.TotalMilliseconds });
            SameHits(baseline, VendorVoteMatch.Match(image, 256, 224, null, model, Options(1), 2, CancellationToken.None, out _), "after timed attempt serial");
            SameHits(baseline, VendorVoteMatch.Match(image, 256, 224, null, model, Options(4), 2, CancellationToken.None, out _), "after timed attempt parallel");
            Need(PixelsHash(image) == imageHash && PixelsHash(template) == templateHash && ModelFingerprint(model) == modelHash, "Cancellation attempt mutated input/model");
        }
        return new { PrecancelledCallObserved = preCancelled, TimedAttempts = attempts, TimeRaceForcedAsFailure = false,
            ActualRecoveryCalls = 5, SharedModelAndLutRemainUsable = true };
    }

    static object HistogramTopK()
    {
        var method = Method("SelectTopCandidates"); var parameters = method.GetParameters();
        if (parameters.Length != 9 || parameters[^1].ParameterType != typeof(int))
            return new { Present = false, Required = false, Reason = "Baseline lacks optional maximum-score histogram hint; preserved default-heap oracle still executes." };
        var random = new Random(720638); int calls = 0; long entries = 0; var evidence = new List<object>();
        (string Name, int Columns, int Rows, int Maximum, int Distribution)[] configs = [
            ("zero-score-ties", 33, 33, 0, 0),
            ("small-byte-weight-range", 35, 37, 100, 1),
            ("feature23-score-range", 65, 65, 2300, 1),
            ("maximum-histogram-bound", 513, 401, 409600, 1),
            ("one-below-minimum-grid", 31, 33, 100, 1),
            ("exact-minimum-grid", 32, 32, 100, 1),
            ("maximum-range-exceeds-cap", 65, 65, 409601, 1),
            ("negative-hint-default-heap", 33, 35, -1, 2),
            ("negative-scores-and-extremes-fallback", 33, 35, 100, 2),
            ("positive-outside-declared-zero-range-fallback", 33, 35, 0, 3),
            ("positive-outside-declared-100-range-fallback", 33, 35, 100, 3)
        ];
        foreach (var config in configs)
        {
            var scores = new int[config.Columns * config.Rows];
            for (int i = 0; i < scores.Length; i++) scores[i] = config.Distribution switch
            {
                0 => 0,
                1 => i % 7 == 0 ? Math.Max(0, config.Maximum) : i % 5 == 0 ? 0 : random.Next(Math.Max(1, config.Maximum + 1)),
                2 => i % 4 == 0 ? int.MinValue : i % 4 == 1 ? int.MaxValue : i % 4 == 2 ? -7 : 0,
                _ => i % 4 == 0 ? int.MaxValue : i % 4 == 1 ? config.Maximum + 1 : 0
            };
            var saved = scores.ToArray();
            foreach (int gate in new[] { int.MinValue, -9, 0, 75, Math.Max(0, config.Maximum), config.Maximum < 0 ? 1 : config.Maximum + 1, int.MaxValue }.Distinct())
            {
                var sorted = Enumerable.Range(0, scores.Length).Where(i => scores[i] >= gate)
                    .Select(i => (Score: scores[i], X: -19 + i % config.Columns * 3, Y: 23 + i / config.Columns * 3))
                    .OrderByDescending(p => p.Score).ThenBy(p => p.Y).ThenBy(p => p.X).ToArray();
                foreach (int limit in new[] { 1, 32, 64, 512 })
                {
                    var expected = sorted.Take(limit).ToArray();
                    var normal = VendorVoteMatch.SelectTopCandidates(scores, config.Columns, config.Rows, -19, 23, 3, gate, limit);
                    var hinted = ((IEnumerable<(int Score, int X, int Y)>)Invoke(method,
                        [scores, config.Columns, config.Rows, -19, 23, 3, gate, limit, config.Maximum])!).ToArray();
                    foreach (var actual in new[] { normal, hinted })
                    {
                        Eq(expected.Length, actual.Length, "histogram/default length");
                        for (int i = 0; i < actual.Length; i++) { Eq(expected[i].Score, actual[i].Score, "histogram/default score"); Eq(expected[i].X, actual[i].X, "histogram/default X"); Eq(expected[i].Y, actual[i].Y, "histogram/default Y"); entries++; }
                        calls++;
                    }
                    Need(scores.SequenceEqual(saved), "Histogram/default TopK mutated score storage");
                }
            }
            evidence.Add(new { config.Name, config.Columns, config.Rows, config.Maximum, Cells = scores.Length });
        }
        return new { Present = true, Calls = calls, ResultEntriesCompared = entries, Limits = new[] { 1, 32, 64, 512 },
            AllComparedToIndependentFullSort = true, BothDefaultHeapAndExplicitHint = true, Configurations = evidence };
    }

    static object NonpositiveStrideTopK()
    {
        var method = Method("SelectTopCandidates"); bool supportsHint = method.GetParameters().Length == 9;
        var random = new Random(720639); int calls = 0; long entries = 0;
        void Compare(int[] scores, int columns, int rows, int startX, int startY, int stride, int gate, int limit)
        {
            var expected = Enumerable.Range(0, columns * rows).Where(i => scores[i] >= gate)
                .Select(i => (Score: scores[i], X: startX + i % columns * stride, Y: startY + i / columns * stride))
                .OrderByDescending(p => p.Score).ThenBy(p => p.Y).ThenBy(p => p.X).Take(Math.Max(1, limit)).ToArray();
            var saved = scores.ToArray();
            var normal = VendorVoteMatch.SelectTopCandidates(scores, columns, rows, startX, startY, stride, gate, limit);
            var variants = new List<(string Name, (int Score, int X, int Y)[] Hits)> { ("default", normal) };
            if (supportsHint)
                foreach (int maximum in new[] { 0, 100, 2300, 409600 })
                    variants.Add(("hint" + maximum, ((IEnumerable<(int Score, int X, int Y)>)Invoke(method,
                        [scores, columns, rows, startX, startY, stride, gate, limit, maximum])!).ToArray()));
            foreach (var variant in variants)
            {
                Eq(expected.Length, variant.Hits.Length, "nonpositive-stride " + variant.Name + " length");
                for (int i = 0; i < expected.Length; i++)
                {
                    Eq(expected[i].Score, variant.Hits[i].Score, "nonpositive-stride score");
                    Eq(expected[i].X, variant.Hits[i].X, "nonpositive-stride X");
                    Eq(expected[i].Y, variant.Hits[i].Y, "nonpositive-stride Y"); entries++;
                }
                calls++;
            }
            Need(scores.SequenceEqual(saved), "Nonpositive-stride selection modified accumulator");
        }
        // Reviewer's minimal counterexample: row-major order is not Y/X order
        // when the coordinate stride is negative.
        var explicitCase = VendorVoteMatch.SelectTopCandidates([1, 1, 1, 1], 2, 2, 10, 20, -1, 0, 2);
        Eq(2, explicitCase.Length, "negative stride explicit length");
        Eq(9, explicitCase[0].X, "negative stride first X"); Eq(19, explicitCase[0].Y, "negative stride first Y");
        Eq(10, explicitCase[1].X, "negative stride second X"); Eq(19, explicitCase[1].Y, "negative stride second Y");
        Compare([1, 1, 1, 1], 2, 2, 10, 20, -1, 0, 2);
        foreach (int stride in new[] { -3, -1, 0 }) foreach (int limit in new[] { 1, 2, 32, 64, 512 })
        foreach (int gate in new[] { int.MinValue, -9, 0, 1, 100, int.MaxValue })
        foreach (int distribution in new[] { 0, 1, 2 })
        {
            const int columns = 35, rows = 33; var scores = new int[columns * rows];
            for (int i = 0; i < scores.Length; i++) scores[i] = distribution switch
            {
                0 => 1,
                1 => i % 5 == 0 ? 100 : random.Next(101),
                _ => i % 4 == 0 ? int.MinValue : i % 4 == 1 ? int.MaxValue : i % 4 == 2 ? -7 : 0
            };
            Compare(scores, columns, rows, -13, 29, stride, gate, limit);
        }
        return new { Calls = calls, ResultEntriesCompared = entries, Strides = new[] { -3, -1, 0 },
            DefaultAndOptionalHints = supportsHint, ExplicitExpectedFirst = new { X = 9, Y = 19 },
            ExplicitExpectedSecond = new { X = 10, Y = 19 }, GenericContractOnly = true, ProductionCoarseStride = 3 };
    }
}
