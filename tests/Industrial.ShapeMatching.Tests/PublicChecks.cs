using System.Text;
using Industrial.ShapeMatching;
using ShapeMatching.Examples;

internal static partial class Program
{
    static TrainingOptions Training() => new() { PyramidLevels = 2, EdgeThreshold = 50, MaxFeatures = 128 };
    static SearchOptions Search() => new()
    {
        MinimumAngle = -20, MaximumAngle = 20, MinimumScale = .8, MaximumScale = 1.2,
        MinimumScore = 50, CandidateCount = 32, Threads = 1,
    };

    static void Throws<T>(Action action) where T : Exception
    {
        try { action(); }
        catch (T) { assertions++; return; }
        throw new Exception("Expected " + typeof(T).Name);
    }

    static void RunPublicChecks()
    {
        Check("Public image snapshot preserves stride/offset and owns its pixels", () =>
        {
            byte[] input = [99, 1, 2, 88, 3, 4, 77];
            var image = new GrayImage(input, 2, 2, 3, 1);
            Array.Fill(input, (byte)0);
            Require(image.CopyPixels().SequenceEqual(new byte[] { 1, 2, 3, 4 }), "strided snapshot or ownership failed");
            var output = image.CopyPixels(); Array.Fill(output, (byte)9);
            Require(image.CopyPixels().SequenceEqual(new byte[] { 1, 2, 3, 4 }), "copy exposed private image storage");
            Throws<ArgumentException>(() => new GrayImage(new byte[5], 3, 2));
            Throws<ArgumentOutOfRangeException>(() => new GrayImage([], int.MaxValue, int.MaxValue));
            Throws<ArgumentOutOfRangeException>(() => new GrayImage([], 2, 2, -1));
            Throws<ArgumentOutOfRangeException>(() => new GrayImage([], 0, 1));
            Throws<ArgumentOutOfRangeException>(() => new GrayImage([], 2, 2, offset: -1));
        });

        Check("Public training validates support, parameters and mask dimensions", () =>
        {
            var template = new GrayImage(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80);
            Throws<InvalidOperationException>(() => ShapeModel.Train(new GrayImage(new byte[96 * 80], 96, 80), Training()));
            Throws<ArgumentException>(() => ShapeModel.Train(new GrayImage(new byte[7 * 8], 7, 8)));
            Throws<ArgumentOutOfRangeException>(() => ShapeModel.Train(template, Training() with { EdgeThreshold = 0 }));
            Throws<ArgumentOutOfRangeException>(() => ShapeModel.Train(template, Training() with { MaxFeatures = 7 }));
            Throws<ArgumentException>(() => ShapeModel.Train(template, Training(), new GrayImage(new byte[64], 8, 8)));
            Throws<InvalidOperationException>(() => ShapeModel.Train(template, Training(), new GrayImage(Enumerable.Repeat((byte)255, 96 * 80).ToArray(), 96, 80)));
            var model = ShapeModel.Train(template, Training());
            Require(model.Width == 96 && model.Height == 80 && model.FeatureCount >= 8 && model.Features.Count > 0, "missing public model metadata");
            Require(model.Features.All(f => f.PyramidLevel >= 0 && f.PyramidLevel < model.PyramidLevels), "feature pyramid identity escaped model");
        });

        Check("Public matches recover independently rendered translation rotation and scale", () =>
        {
            var model = ShapeModel.Train(new GrayImage(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80), Training());
            using var matcher = new ShapeMatcher();
            var details = new List<object>();
            foreach (var truth in new[] { (128.25, 103.75, 0.0, 1.0), (115.75, 91.25, 13.25, 1.0),
                (138.25, 110.75, -13.0, 1.0), (125.25, 100.75, 7.0, .9), (130.75, 108.25, -8.0, 1.1) })
            {
                var image = new GrayImage(Render(256, 208, truth.Item1, truth.Item2, truth.Item3, truth.Item4), 256, 208);
                var report = matcher.Match(image, model, Search());
                Require(report.Matches.Count == 1, "expected exactly one controlled target");
                var hit = report.Matches[0];
                double positionError = Math.Sqrt(Math.Pow(hit.X - truth.Item1, 2) + Math.Pow(hit.Y - truth.Item2, 2));
                double angleError = Math.Abs(hit.Angle - truth.Item3), scaleError = Math.Abs(hit.Scale - truth.Item4);
                details.Add(new { Truth = truth, Match = hit, PositionError = positionError, AngleError = angleError, ScaleError = scaleError });
                Require(positionError <= 1 && angleError <= 2 && scaleError <= .03, "controlled pose tolerance failed: " + System.Text.Json.JsonSerializer.Serialize(details[^1]));
                Require(hit.Score >= 50 && hit.Score <= 100 && report.Diagnostics.PoseCount > 0 && report.Diagnostics.CoarseFeatureCount > 0, "score or diagnostics invalid");
            }
            Evidence.Add(new { Case = "controlled-synthetic-poses", Synthetic = true, Cases = details });
        });

        Check("Public search distinguishes negative, multiple targets, ROI and polarity", () =>
        {
            var model = ShapeModel.Train(new GrayImage(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80), Training());
            using var matcher = new ShapeMatcher();
            var options = Search() with { MinimumAngle = 0, MaximumAngle = 0, MinimumScale = 1, MaximumScale = 1 };
            Require(matcher.Match(new GrayImage(new byte[320 * 208], 320, 208), model, options).Matches.Count == 0, "blank image returned a target");
            var first = Render(320, 208, 80.25, 85.75, 0, 1); var second = Render(320, 208, 235.25, 128.75, 0, 1);
            var pixels = first.Zip(second, (a, b) => Math.Max(a, b)).ToArray();
            var multiple = matcher.Match(new GrayImage(pixels, 320, 208), model, options with { MaxMatches = 2, MinCenterDistance = 40 });
            Require(multiple.Matches.Count == 2, "two distinct controlled targets were not returned");
            foreach (var p in new[] { (80.25, 85.75), (235.25, 128.75) })
                Require(multiple.Matches.Any(h => Math.Abs(h.X - p.Item1) <= 1 && Math.Abs(h.Y - p.Item2) <= 1), "multi-target center missing");
            var roi = matcher.Match(new GrayImage(pixels, 320, 208), model, options with { Roi = new SearchRegion(230, 124, 12, 12) });
            Require(roi.Matches.Count == 1 && Math.Abs(roi.Matches[0].X - 235.25) <= 1, "ROI did not constrain matched center");
            var reverse = new GrayImage(Render(256, 208, 128.25, 103.75, 0, 1, reverse: true), 256, 208);
            var opposite = matcher.Match(reverse, model, options with { Polarity = Polarity.Opposite });
            var same = matcher.Match(reverse, model, options with { Polarity = Polarity.Same, MinimumScore = 90 });
            Require(opposite.Matches.Count == 1 && same.Matches.Count == 0, "contrast polarity contract failed");
        });

        Check("Public image/model reuse, cancellation recovery and disposal are explicit", () =>
        {
            var templateBytes = Render(96, 80, 47.5, 39.5, 0, 1);
            var imageBytes = Render(256, 208, 128.25, 103.75, 13.25, 1);
            var template = new GrayImage(templateBytes, 96, 80); var image = new GrayImage(imageBytes, 256, 208);
            var model = ShapeModel.Train(template, Training());
            Array.Clear(templateBytes); Array.Clear(imageBytes); Array.Clear(template.CopyPixels());
            using var matcher = new ShapeMatcher();
            var baseline = matcher.Match(image, model, Search());
            Require(baseline.Matches.Count == 1, "caller mutation affected trained model or snapshot");
            var cancelled = new CancellationToken(true);
            Throws<OperationCanceledException>(() => matcher.Match(image, model, Search(), cancelled));
            Throws<OperationCanceledException>(() => ShapeModel.Train(template, cancellationToken: cancelled));
            Require(matcher.Match(image, model, Search()).Matches.SequenceEqual(baseline.Matches), "cancelled call poisoned matcher reuse");
            var outputs = new MatchReport[8];
            Parallel.For(0, outputs.Length, i => outputs[i] = matcher.Match(image, model, Search()));
            Require(outputs.All(r => r.Matches.SequenceEqual(baseline.Matches)), "concurrent public calls changed poses");
            var disposed = new ShapeMatcher(); disposed.Dispose(); disposed.Dispose();
            Throws<ObjectDisposedException>(() => disposed.Match(image, model, Search()));
        });

        Check("Public search rejects invalid options before entering the engine", () =>
        {
            var model = ShapeModel.Train(new GrayImage(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80), Training());
            var image = new GrayImage(new byte[256 * 208], 256, 208);
            using var matcher = new ShapeMatcher();
            foreach (var options in new[] { Search() with { MinimumScore = double.NaN }, Search() with { MinimumScore = 0 },
                Search() with { MinimumScale = -1 }, Search() with { MaximumAngle = -50 }, Search() with { CandidateCount = 0 },
                Search() with { MinimumAngle = -361 }, Search() with { MaximumAngle = 361 },
                Search() with { MinimumAngle = 361, MaximumAngle = 361 },
                Search() with { MinimumAngle = -361, MaximumAngle = -361 },
                Search() with { MaxMatches = 2, CandidateCount = 1 }, Search() with { Threads = 17 },
                Search() with { Roi = new SearchRegion(250, 0, 8, 8) }, Search() with { Polarity = (Polarity)99 } })
                Throws<ArgumentOutOfRangeException>(() => matcher.Match(image, model, options));
        });

        Check("Equivalent supported angle intervals preserve normalized pose", () =>
        {
            var model = ShapeModel.Train(new GrayImage(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80), Training());
            var image = new GrayImage(Render(256, 208, 128.25, 103.75, -13.0, 1), 256, 208);
            using var matcher = new ShapeMatcher();
            var options = Search() with { MinimumScale = 1, MaximumScale = 1, MinimumAngle = -20, MaximumAngle = 0 };
            var first = matcher.Match(image, model, options);
            var shifted = matcher.Match(image, model, options with { MinimumAngle = 340, MaximumAngle = 360 });
            Require(first.Matches.Count == 1 && shifted.Matches.Count == 1, "valid equivalent interval lost target");
            Require(Math.Abs(first.Matches[0].Angle - shifted.Matches[0].Angle) <= .01
                && Math.Abs(first.Matches[0].X - shifted.Matches[0].X) <= .01
                && Math.Abs(first.Matches[0].Y - shifted.Matches[0].Y) <= .01, "periodic interval changed refined pose");
        });

        Check("Concurrent disposal returns cleanly and prevents new admissions", () =>
        {
            var model = ShapeModel.Train(new GrayImage(Render(96, 80, 47.5, 39.5, 0, 1), 96, 80), Training());
            var image = new GrayImage(Render(256, 208, 128.25, 103.75, 13.25, 1), 256, 208);
            var matcher = new ShapeMatcher();
            Require(matcher.Match(image, model, Search() with { Threads = 4 }).Matches.Count == 1, "parallel warmup lost target");
            using var gate = new ManualResetEventSlim();
            var calls = Enumerable.Range(0, 4).Select(index => Task.Run(() =>
            {
                gate.Wait();
                try { _ = matcher.Match(image, model, Search() with { Threads = 4 }); }
                catch (ObjectDisposedException) { }
            })).ToArray();
            var disposers = Enumerable.Range(0, 4).Select(_ => Task.Run(() => { gate.Wait(); matcher.Dispose(); })).ToArray();
            gate.Set();
            Require(Task.WaitAll(calls.Concat(disposers).ToArray(), TimeSpan.FromSeconds(10)), "concurrent disposal deadlocked");
            Throws<ObjectDisposedException>(() => matcher.Match(image, model, Search()));
        });

        Check("P5 reader keeps leading raster whitespace and rejects missing data", () =>
        {
            string path = Path.GetTempFileName();
            try
            {
                File.WriteAllBytes(path, [.. Encoding.ASCII.GetBytes("P5\n# comment\n2 2\n255\n"), 10, 13, 32, 255]);
                Require(ImageFiles.ReadPgm(path).CopyPixels().SequenceEqual(new byte[] { 10, 13, 32, 255 }), "raster whitespace bytes were eaten");
                File.WriteAllBytes(path, [.. Encoding.ASCII.GetBytes("P5\n2 2\n255\n"), 0, 0, 0]);
                Throws<InvalidDataException>(() => ImageFiles.ReadPgm(path));
            }
            finally { File.Delete(path); }
        });

        Check("Real CC0 photograph crop localizes at independently known source coordinates", () =>
        {
            var scene = ImageFiles.ReadPgm(Path.Combine(AppContext.BaseDirectory, "data", "coffee-gray.pgm"));
            const int x = 165, y = 10, width = 260, height = 300;
            var model = ShapeModel.Train(ImageFiles.Crop(scene, x, y, width, height),
                new TrainingOptions { PyramidLevels = 3, EdgeThreshold = 30, MaxFeatures = 200 });
            using var matcher = new ShapeMatcher();
            var report = matcher.Match(scene, model, new SearchOptions { MinimumAngle = -20, MaximumAngle = 20, MinimumScore = 60 });
            Require(report.Matches.Count == 1, "real photograph crop returned no match");
            var hit = report.Matches[0]; double expectedX = x + (width - 1) / 2.0, expectedY = y + (height - 1) / 2.0;
            Require(Math.Abs(hit.X - expectedX) <= 1 && Math.Abs(hit.Y - expectedY) <= 1 && Math.Abs(hit.Angle) <= 1, "real source crop failed expected-location tolerance");
            Evidence.Add(new { Case = "real-photograph-same-image-crop", Synthetic = false, IndependentAcquisition = false,
                ScenePixelSHA256 = ImageFiles.Hash(scene), ExpectedX = expectedX, ExpectedY = expectedY, Match = hit });
        });
    }
}
