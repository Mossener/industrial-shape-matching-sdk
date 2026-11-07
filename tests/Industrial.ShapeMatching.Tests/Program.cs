using System.Reflection;
using System.Text.Json;
using Industrial.ShapeMatching.Internal;

internal static partial class Program
{
    const BindingFlags Flags = BindingFlags.Static | BindingFlags.NonPublic | BindingFlags.Public;
    static string[] arguments = [];
    static readonly List<object> Checks = [];
    static readonly List<object> Evidence = [];
    static int failures, assertions;

    static int Main(string[] args)
    {
        arguments = args;
        if (args.Contains("--probe")) return Probe();
        RunChecks();
        RunPublicChecks();
        return Report(new { Passed = failures == 0, Completed = true, SdkAssembly = true,
            Count = Checks.Count, Failed = failures, Assertions = assertions, Checks, Evidence }, failures == 0 ? 0 : 1);
    }

    static string? Option(string name)
    {
        int at = Array.IndexOf(arguments, name);
        return at >= 0 && at + 1 < arguments.Length ? arguments[at + 1] : null;
    }

    static int Report(object value, int code)
    {
        string text = JsonSerializer.Serialize(value, new JsonSerializerOptions { WriteIndented = true, IncludeFields = true });
        if (Option("--report") is { } path)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(path))!);
            File.WriteAllText(path, text);
        }
        Console.WriteLine(text);
        return code;
    }

    static void Require(bool value, string message)
    {
        assertions++;
        if (!value) throw new InvalidOperationException(message);
    }

    static void Check(string name, Action action)
    {
        try { action(); Checks.Add(new { Name = name, Passed = true }); }
        catch (Exception error) { failures++; Checks.Add(new { Name = name, Passed = false, Error = error.ToString() }); }
    }

    static object? Invoke(string method, params object?[] values)
    {
        try
        {
            var target = typeof(VendorVoteMatch).GetMethod(method, Flags)!;
            if (method == "Pyramid" && target.GetParameters()[0].ParameterType == typeof(byte[]) && values[0] is int[] image)
                values[0] = image.Select(value => checked((byte)value)).ToArray();
            return target.Invoke(null, WithOptionalDefaults(target, values));
        }
        catch (TargetInvocationException error) when (error.InnerException is not null) { throw error.InnerException; }
    }

    static object?[] WithOptionalDefaults(MethodInfo method, object?[] values)
    {
        var parameters = method.GetParameters();
        int supplied = values.Length;
        if (supplied == parameters.Length) return values;
        if (supplied > parameters.Length) throw new TargetParameterCountException();
        Array.Resize(ref values, parameters.Length);
        for (int i = supplied; i < parameters.Length; i++)
        {
            if (!parameters[i].IsOptional) throw new TargetParameterCountException();
            values[i] = parameters[i].DefaultValue;
        }
        return values;
    }

    static VendorVoteMatch.SearchOptions Options(double minAngle = -20, double maxAngle = 20,
        double minScale = .8, double maxScale = 1.2, int levels = 2, int threads = 1) =>
        new(minAngle, maxAngle, minScale, maxScale, 1, 50, 50, levels, 128, 32, threads, 40, 0);

    static VendorVoteMatch.Model Model(int levels = 2, bool[]? mask = null) =>
        VendorVoteMatch.Build(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80, mask, levels, 50, 128, CancellationToken.None);

    // Fixed 4x4 quadrature of continuous polygons. The expected transform is an
    // independent input, never a matcher-derived pose or a score-based oracle.
    static byte[] Render(int width, int height, double centerX, double centerY, double angle, double scale, bool reverse = false)
    {
        byte[] pixels = new byte[width * height];
        double radians = angle * Math.PI / 180, c = Math.Cos(radians), s = Math.Sin(radians);
        static bool Foreground(double x, double y) =>
            (x >= -34.5 && x < -10.5 && y >= -27.5 && y < 27.5) ||
            (x >= -34.5 && x < 28.5 && y >= 3.5 && y < 27.5) ||
            (x >= 9.5 && x < 29.5 && y >= -25.5 && y < -11.5);
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
            {
                double sum = 0;
                for (int yy = 0; yy < 4; yy++) for (int xx = 0; xx < 4; xx++)
                {
                    double dx = x + (xx + .5) / 4 - .5 - centerX, dy = y + (yy + .5) / 4 - .5 - centerY;
                    sum += Foreground((c * dx + s * dy) / scale, (-s * dx + c * dy) / scale) ? 215 : 30;
                }
                byte value = (byte)Math.Round(sum / 16);
                pixels[y * width + x] = reverse ? (byte)(255 - value) : value;
            }
        return pixels;
    }

    static int IntegerScore(VendorVoteMatch.Scene scene, VendorVoteMatch.Level level,
        double scale, double angle, double x, double y, int polarity = 2)
    {
        object?[] rotated = [level, scale, angle, null, null, null];
        Invoke("MakeRot", rotated);
        return (int)Invoke("ScoreAt", scene, VendorVoteMatch.Weights(polarity), rotated[3], rotated[4], rotated[5],
            level.Count, (int)Math.Round(x), (int)Math.Round(y))!;
    }

    static int Probe()
    {
        var model = Model();
        byte[] gray = Render(256, 208, 128.25, 103.75, 13.25, 1);
        int[] image = gray.Select(value => (int)value).ToArray();
        var scenes = (VendorVoteMatch.Scene[])Invoke("Pyramid", image, 256, 208, 50, 0, CancellationToken.None)!;
        var scene = scenes[0]; var level = model.Levels[0];
        const double scale = 1.0098214285714282, angle = 12.65625, x = 128, y = 104;
        var values = new List<object>();
        foreach (int iterations in new[] { 1, 2, 4, 8, 16 })
        {
            var refined = ((double Scale, double Angle, double X, double Y))Invoke("Refine", scene, level,
                scale, angle, x, y, iterations)!;
            values.Add(new { Iterations = iterations, refined.Scale, refined.Angle, refined.X, refined.Y,
                IntegerScore = IntegerScore(scene, level, refined.Scale, refined.Angle, refined.X, refined.Y) });
        }
        var hits = VendorVoteMatch.Match(gray, 256, 208, null, model, Options(), 2, CancellationToken.None, out var timings);
        return Report(new { Completed = true, DiagnosticOnly = true, Truth = new { X = 128.25, Y = 103.75, Angle = 13.25, Scale = 1.0 },
            Seed = new { X = x, Y = y, Angle = angle, Scale = scale, IntegerScore = IntegerScore(scene, level, scale, angle, x, y) },
            Refinement = values, Final = hits, Timings = timings }, 0);
    }

    static void RunChecks()
    {
        Check("Flat and weak profiles cannot dilute supported refinement", () => SignalSupportTests.Check(Require));
        Check("Constrained similarity recomputes center before output", () => ConstrainedPoseTests.FixedSimilarity(Require));
        Check("Narrow angle intervals select the closest periodic endpoint", () => ConstrainedPoseTests.AngleEndpoints(Require));
        Check("Learned fractional normals retain exact math and refinement", () =>
        {
            var model = VendorVoteMatch.Build(Render(96, 80, 47.5, 39.5, 13.25, 1), 96, 80, null, 2, 50, 128, CancellationToken.None);
            Require(model.Levels.SelectMany(l => l.Dir).Any(d => d != MathF.Truncate(d)), "Fixture must exercise learned fractional directions");
            foreach (var level in model.Levels)
            {
                Require(level.NormalX.Length == level.Count && level.NormalY.Length == level.Count, "Model normal cache length mismatch");
                for (int k = 0; k < level.Count; k++)
                {
                    double radians = level.Dir[k] * (Math.PI / 180.0);
                    Require(BitConverter.DoubleToInt64Bits(level.NormalX[k]) == BitConverter.DoubleToInt64Bits(Math.Cos(radians)) && BitConverter.DoubleToInt64Bits(level.NormalY[k]) == BitConverter.DoubleToInt64Bits(-Math.Sin(radians)), "Fractional normal cache differs from scalar math");
                }
                var fallback = new VendorVoteMatch.Level { Width = level.Width, Height = level.Height, Count = level.Count, Dx = level.Dx, Dy = level.Dy, Dir = level.Dir };
                var scene = new VendorVoteMatch.Scene { Width = 256, Height = 208, Magnitude = Enumerable.Range(0, 256 * 208).Select(i => (float)(30 + Math.Sin(i * .0017) * 20)).ToArray() };
                foreach (double angle in new[] { -179.0, -13.25, 0.0, 179.0 })
                foreach (double scale in new[] { .7, 1.0, 1.3 })
                {
                    var cached = ((double Scale, double Angle, double X, double Y))Invoke("Refine", scene, level, scale, angle, 127.5, 103.5, 4)!;
                    var scalar = ((double Scale, double Angle, double X, double Y))Invoke("Refine", scene, fallback, scale, angle, 127.5, 103.5, 4)!;
                    var a = new[] { cached.Scale, cached.Angle, cached.X, cached.Y }; var b = new[] { scalar.Scale, scalar.Angle, scalar.X, scalar.Y };
                    Require(a.Select(BitConverter.DoubleToInt64Bits).SequenceEqual(b.Select(BitConverter.DoubleToInt64Bits)), "Cached normals alter full refinement output");
                }
            }
            Require(model.RetainedBytes == model.TotalPoints * 28L + 96 * 80 * 8L + 182 * 182 * 3L, "Normal cache retention not accounted");
        });
        Check("Learning retains a masked two-pixel edge at its physical half-pixel", () =>
        {
            const int width = 24, height = 48;
            var pixels = new byte[width * height]; var excluded = new bool[pixels.Length];
            for (int y = 0; y < height; y++) for (int x = 0; x < width; x++)
            { pixels[y * width + x] = (byte)(x <= 7 ? 0 : 100); excluded[y * width + x] = x != 7; }
            var model = VendorVoteMatch.Build(pixels, width, height, excluded, 1, 50, 128, CancellationToken.None);
            var features = VendorVoteMatch.Features(model);
            Require(features.Length >= 8, "masked edge did not produce a model");
            Require(features.All(feature => Math.Abs(feature.X - 7.5) < .01),
                "learned edge was quantised away from the physical boundary");
        });

        Check("Scene direction codes are invariant to contrast scaling", () =>
        {
            const int width = 96, height = 80;
            var high = new int[width * height]; var low = new int[high.Length];
            for (int y = 0; y < height; y++) for (int x = 0; x < width; x++)
            {
                int i = y * width + x;
                high[i] = x < 48 ? 30 : 230;
                low[i] = x < 48 ? 30 : 130;
            }
            var highScenes = (VendorVoteMatch.Scene[])Invoke("Pyramid", high, width, height, 50, 0, CancellationToken.None)!;
            var lowScenes = (VendorVoteMatch.Scene[])Invoke("Pyramid", low, width, height, 50, 0, CancellationToken.None)!;
            int edge = 40 * width + 47;
            Require(highScenes[0].Code[edge] == 0 && lowScenes[0].Code[edge] == 0,
                "exactly scaled step changed the independently known direction code");
        });

        Check("Scene lookup retains a nonzero low-amplitude gradient", () =>
        {
            // Independent RED probe for reverse-v2 §11.5: only the zero gradient
            // has the flat sentinel. The learning threshold must not erase this
            // exact +x step merely because its gradient is below threshold/2.
            const int width = 96, height = 80;
            var weak = new int[width * height];
            for (int y = 0; y < height; y++) for (int x = 0; x < width; x++)
                weak[y * width + x] = x < 48 ? 30 : 34;
            var scenes = (VendorVoteMatch.Scene[])Invoke("Pyramid", weak, width, height, 50, 0, CancellationToken.None)!;
            Require(scenes[0].Code[40 * width + 47] == 0,
                "nonzero +x gradient was erased by the scene contrast gate");
        });

        Check("Full-range pose grid retains the two-degree vendor interval", () =>
        {
            var poses = VendorVoteMatch.Poses(new(-180, 180, 1, 1, 1, 70, 50, 1, 128, 16, 1, 40, 0));
            var angles = poses.Select(p => p.Angle).Distinct().OrderBy(a => a).ToArray();
            Require(angles.Length >= 180 && angles[0] <= -179 && angles[^1] >= 179,
                "full rotation interval did not cover both boundaries");
            for (int i = 1; i < angles.Length; i++)
                Require(angles[i] - angles[i - 1] <= 2.000001, "pose grid has a gap greater than two degrees");
            foreach (double target in new[] { -43.0, 17.0, 137.0 })
                Require(angles.Min(angle => Math.Abs(angle - target)) <= 1.000001,
                    $"pose grid is more than one degree from {target}");
        });

        Check("Polarity weight table follows the reverse-v2 narrow-cone branches", () =>
        {
            // The reverse-v2 report §10 describes the branch bounds and outputs as
            // decompiler evidence, but also says the near-antipodal byte-wrap and
            // arbitrary-polarity semantics are unresolved. This test records the
            // current branch-based hypothesis (Python approximation is not identical);
            // the production implementation must be measured before treating it as fact.
            var normal = VendorVoteMatch.Weights(0);
            var inverted = VendorVoteMatch.Weights(1);
            var any = VendorVoteMatch.Weights(2);
            const int stride = 182;
            for (int delta = 0; delta < 180; delta++)
            {
                int distance = Math.Min(delta, 180 - delta);
                int narrowCone = distance <= 20 ? 100 - 2 * distance : 0;
                int opposite = Math.Abs(distance - 90);
                int expectedInverted = opposite <= 20 ? 100 - 2 * opposite : 0;
                int column = (10 + delta) % 180;
                Require(normal[10 * stride + column] == narrowCone,
                    $"normal narrow-cone weight differs at {delta * 2} degrees");
                Require(inverted[10 * stride + column] == expectedInverted,
                    $"inverted narrow-cone weight differs at {delta * 2} degrees");
                Require(any[10 * stride + column] == Math.Max(narrowCone, expectedInverted),
                    $"any-polarity weight differs at {delta * 2} degrees");
            }
        });

        Check("ROI constrains direct search at the boundary", () =>
        {
            var model = Model(); var image = Render(256, 208, 80.25, 70.75, 0, 1);
            var options = Options(-20, 20, 1, 1, 2, 1);
            var hits = VendorVoteMatch.Match(image, 256, 208, new[] { 78, 68, 8, 8 }, model, options, 2, CancellationToken.None, out _);
            Require(hits.Length == 1 && hits[0].X >= 78 && hits[0].X < 86 && hits[0].Y >= 68 && hits[0].Y < 76,
                "ROI edge search escaped or lost its valid target");
        });

        Check("empty search reports completed preprocessing and search diagnostics", () =>
        {
            var gray = Render(256, 208, 80.25, 70.75, 0, 1);
            var model = Model();
            var hits = VendorVoteMatch.Match(gray, 256, 208, new[] { 1024, 1024, 8, 8 }, model, Options(), 2, CancellationToken.None, out var emptyRoi);
            Require(hits.Length == 0 && emptyRoi.Preprocess > 0 && emptyRoi.Features > 0
                && emptyRoi.Poses == 0 && emptyRoi.Candidates == 0, "empty ROI erased preprocessing diagnostics");
            var tooLarge = new VendorVoteMatch.Model { Levels = new[] { new VendorVoteMatch.Level {
                Count = 8, Dx = Enumerable.Repeat(300f, 8).ToArray(), Dy = new float[8], Dir = new float[8] } },
                Threshold = 50, TemplateWidth = 60, TemplateHeight = 52, TotalPoints = 8 };
            var none = VendorVoteMatch.Match(gray, 256, 208, null, tooLarge, Options(0, 0, 1, 1, 1, 1), 2, CancellationToken.None, out var zeroCandidates);
            Require(none.Length == 0 && zeroCandidates.Preprocess > 0 && zeroCandidates.Search > 0
                && zeroCandidates.Features == 8 && zeroCandidates.Poses > 0 && zeroCandidates.Candidates == 0,
                "zero-candidate search erased performed search diagnostics");
        });

        Check("Blank scenes reject coarse candidates at a positive score gate", () =>
        {
            var model = Model();
            var hits = VendorVoteMatch.Match(new byte[256 * 208], 256, 208, null, model,
                Options(-20, 20, 1, 1, 2, 1), 0, CancellationToken.None, out var timing);
            Require(hits.Length == 0 && timing.Poses > 0 && timing.Candidates == 0,
                "Zero-evidence scene bypassed the positive coarse percentage gate");
        });

        Check("Explicit zero-gate primitive retains only a bounded deterministic candidate set", () =>
        {
            const int width = 1024, height = 1024, stride = 3;
            var scene = new VendorVoteMatch.Scene { Width = width, Height = height, Code = new byte[width * height] };
            Array.Fill(scene.Code, (byte)VendorVoteMatch.CodeNone);
            var weights = VendorVoteMatch.Weights(0);
            var zero = new[] { 0 };
            var accumulator = new int[((width - 1) / stride + 1) * ((height - 1) / stride + 1)];
            var method = typeof(VendorVoteMatch).GetMethod("TopK", Flags)!;
            // Both source versions compile this test: the RED must be an actual
            // allocation/position failure, never a missing helper/signature.
            object?[] values = method.GetParameters().Length == 14
                ? [scene, weights, zero, zero, zero, 1, 0, width - 1, 0, height - 1, stride, 4, 0, accumulator]
                : [scene, weights, zero, zero, zero, 1, 0, width - 1, 0, height - 1, stride, 4, 0,
                    0, width - 1, 0, height - 1, accumulator];
            values = WithOptionalDefaults(method, values);
            // Warm reflection and generic helpers before counting managed bytes.
            method.Invoke(null, values);
            long before = GC.GetAllocatedBytesForCurrentThread();
            var hits = (List<(int Score, int X, int Y)>)method.Invoke(null, values)!;
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            Evidence.Add(new { Case = "bounded-zero-score-fallback", AllocatedBytes = allocated, BudgetBytes = 262144,
                GridPositions = accumulator.Length, Returned = hits.ToArray() });
            Require(allocated <= 262144, "zero-score fallback allocated an unbounded grid-sized hit list");
            Require(hits.SequenceEqual(new[] { (0, 0, 0), (0, 4, 0), (0, 7, 0), (0, 10, 0) }),
                "zero-score fallback changed the previous deterministic score/Y/X candidates");
            // Independent full-sort oracle checks that bounding storage did not
            // change the original candidate prefix when scores and ties are mixed.
            if (typeof(VendorVoteMatch).GetMethod("SelectTopCandidates", Flags) is { } select)
            {
                const int columns = 37, rows = 19;
                var scores = Enumerable.Range(0, columns * rows).Select(i => (i * 73 + i / columns * 11) % 101).ToArray();
                foreach (int gate in new[] { 0, 60, 100, 101 })
                {
                    var expected = Enumerable.Range(0, scores.Length)
                        .Select(i => (Score: scores[i], X: 100 + i % columns * 3, Y: 200 + i / columns * 3))
                        .Where(hit => hit.Score >= gate).OrderByDescending(hit => hit.Score)
                        .ThenBy(hit => hit.Y).ThenBy(hit => hit.X).Take(32).ToArray();
                    var actual = ((int Score, int X, int Y)[])select.Invoke(null,
                        WithOptionalDefaults(select, [scores, columns, rows, 100, 200, 3, gate, 32]))!;
                    Require(actual.SequenceEqual(expected), "bounded candidate selection changed the full-sort oracle prefix");
                }
            }
        });

        Check("Histogram candidate scatter preserves full-sort cutoff and coordinate ties", () =>
        {
            var random = new Random(0x095051);
            foreach (int maximum in new[] { 0, 1, 7, 100, 2300, 4095, 4096 })
            foreach (int limit in new[] { 1, 17, 128, 512, 1024 })
            foreach (int stride in new[] { -3, 0, 3 })
            {
                const int columns = 43, rows = 37;
                var scores = Enumerable.Range(0, columns * rows)
                    .Select(i => i % 3 == 0 ? maximum : random.Next(maximum + 1)).ToArray();
                var original = scores.ToArray();
                int gate = maximum / 2;
                var expected = Enumerable.Range(0, scores.Length)
                    .Select(i => (Score: scores[i], X: -7 + i % columns * stride, Y: 13 + i / columns * stride))
                    .Where(hit => hit.Score >= gate).OrderByDescending(hit => hit.Score)
                    .ThenBy(hit => hit.Y).ThenBy(hit => hit.X).Take(limit).ToArray();
                var actual = VendorVoteMatch.SelectTopCandidates(scores, columns, rows, -7, 13, stride, gate, limit, maximum);
                Require(actual.SequenceEqual(expected), "histogram cutoff or score/Y/X tie order changed");
                Require(scores.SequenceEqual(original), "candidate scatter modified input scores");
            }
        });

        Check("ROI bounds are applied inside local position search", () =>
        {
            var scene = new VendorVoteMatch.Scene { Width = 12, Height = 12, Code = new byte[12 * 12] };
            Array.Fill(scene.Code, (byte)VendorVoteMatch.CodeNone);
            scene.Code[5 * scene.Width + 7] = 0; // unique higher score, one pixel outside ROI
            var weights = VendorVoteMatch.Weights(0);
            var method = typeof(VendorVoteMatch).GetMethod("LocalSearch", Flags)!;
            object?[] values = method.GetParameters().Length == 9
                ? [scene, weights, new[] { 0 }, new[] { 0 }, new[] { 0 }, 1, 5, 5, 2]
                : [scene, weights, new[] { 0 }, new[] { 0 }, new[] { 0 }, 1, 5, 5, 2, 4, 6, 4, 6];
            var result = ((int Score, int X, int Y))method.Invoke(null, values)!;
            Require(result.Score == 0 && result.X >= 4 && result.X <= 6 && result.Y >= 4 && result.Y <= 6,
                "local refinement selected the higher-scoring position outside the ROI");
            var level = new VendorVoteMatch.Level { Width = 8, Height = 8, Count = 1, Dx = new[] { 0f }, Dy = new[] { 0f }, Dir = new[] { 0f } };
            var coarseMethod = typeof(VendorVoteMatch).GetMethod("CoarseScan", Flags)!;
            object?[] coarseValues = coarseMethod.GetParameters().Length == 15
                ? [scene, weights, level, 1.0, 0.0, 6, 5, 0, .02, 2.0, 3, 1.0, 1.0, 0.0, 0.0]
                : [scene, weights, level, 1.0, 0.0, 6, 5, 0, .02, 2.0, 3, 1.0, 1.0, 0.0, 0.0, 4, 6, 4, 6];
            var scanned = ((int Score, double Scale, double Angle, int X, int Y))coarseMethod.Invoke(null, coarseValues)!;
            Require(scanned.Score == 0 && scanned.X >= 4 && scanned.X <= 6 && scanned.Y >= 4 && scanned.Y <= 6,
                "pose descent selected the higher-scoring position outside the ROI");
        });

        Check("Concurrent polarity calls keep deterministic weight tables", () =>
        {
            var model = Model(); var image = Render(256, 208, 128.25, 103.75, 13.25, 1);
            var expected = Enumerable.Range(0, 3).Select(p => VendorVoteMatch.Match(image, 256, 208, null, model, Options(-20, 20, 1, 1, 2, 1), p, CancellationToken.None, out _)).ToArray();
            Require(expected[0].Length > 0, "positive-polarity baseline unexpectedly returned no match");
            var actual = new MatchResult[18][];
            Parallel.For(0, actual.Length, i => actual[i] = VendorVoteMatch.Match(image, 256, 208, null, model, Options(-20, 20, 1, 1, 2, 1), i % 3, CancellationToken.None, out _));
            for (int i = 0; i < actual.Length; i++)
            {
                var want = expected[i % 3]; Require(actual[i].Length == want.Length, "concurrent result count changed");
                for (int j = 0; j < want.Length; j++)
                {
                    var got = actual[i][j]; var baseline = want[j];
                    Require(BitConverter.DoubleToInt64Bits(got.X) == BitConverter.DoubleToInt64Bits(baseline.X)
                        && BitConverter.DoubleToInt64Bits(got.Y) == BitConverter.DoubleToInt64Bits(baseline.Y)
                        && BitConverter.DoubleToInt64Bits(got.Angle) == BitConverter.DoubleToInt64Bits(baseline.Angle)
                        && BitConverter.DoubleToInt64Bits(got.Scale) == BitConverter.DoubleToInt64Bits(baseline.Scale)
                        && BitConverter.DoubleToInt64Bits(got.Score) == BitConverter.DoubleToInt64Bits(baseline.Score)
                        && BitConverter.DoubleToInt64Bits(got.Width) == BitConverter.DoubleToInt64Bits(baseline.Width)
                        && BitConverter.DoubleToInt64Bits(got.Height) == BitConverter.DoubleToInt64Bits(baseline.Height),
                        "concurrent polarity result changed in one or more result fields");
                }
            }
        });

        Check("Cancellation is observed during match preprocessing", () =>
        {
            var model = Model(); var token = new CancellationToken(true);
            try { VendorVoteMatch.Match(new byte[256 * 208], 256, 208, null, model, Options(), 2, token, out _); throw new Exception("expected cancellation"); }
            catch (OperationCanceledException) { }
        });
    }
}
