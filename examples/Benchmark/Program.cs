using System.Diagnostics;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text.Json;
using Industrial.ShapeMatching;
using ShapeMatching.Examples;

try
{
    if (args.Contains("--help"))
    {
        Console.WriteLine("Benchmark [--scenario synthetic|photo] [--iterations 50] [--warmup 10] [--threads 1] [--angle-min -20 --angle-max 20] [--report output.json]\nEight changed 1024x1024 frames. Measures owned image snapshot + public Match; model training, fixture preparation and I/O excluded. Accuracy gates run on every measured frame. Photo scenes are derived translations, not independently acquired industrial frames.");
        return 0;
    }
    string? Option(string key) { int i = Array.IndexOf(args, key); return i < 0 ? null : i + 1 < args.Length ? args[i + 1] : throw new ArgumentException("Missing value for " + key); }
    int Number(string key, int fallback) => Option(key) is { } value ? int.Parse(value) : fallback;
    double Real(string key, double fallback) => Option(key) is { } value ? double.Parse(value, CultureInfo.InvariantCulture) : fallback;
    int iterations = Number("--iterations", 50), warmup = Number("--warmup", 10), threads = Number("--threads", 1);
    if (iterations is < 8 or > 10000 || warmup is < 1 or > 1000) throw new ArgumentException("iterations must be 8..10000; warmup must be 1..1000.");
    string scenario = Option("--scenario") ?? "synthetic";
    if (scenario is not ("synthetic" or "photo")) throw new ArgumentException("scenario must be synthetic or photo.");
    const int width = 1024, height = 1024, frameCount = 8;
    var frames = new byte[frameCount][]; var truths = new (double X, double Y, double Angle)[frameCount];
    GrayImage template;
    TrainingOptions training;
    if (scenario == "synthetic")
    {
        template = new GrayImage(Render(96, 80, 47.5, 39.5, 0), 96, 80);
        training = new TrainingOptions { PyramidLevels = 4, EdgeThreshold = 50, MaxFeatures = 200 };
        for (int i = 0; i < frameCount; i++)
        {
            truths[i] = (360.25 + 19 * i, 490.75 - 11 * i, (i - 4) * 3.0);
            frames[i] = Render(width, height, truths[i].X, truths[i].Y, truths[i].Angle);
        }
    }
    else
    {
        var photo = ImageFiles.ReadPgm(Path.Combine(AppContext.BaseDirectory, "data", "coffee-gray.pgm"));
        byte[] photoBytes = photo.CopyPixels();
        template = ImageFiles.Crop(photo, 165, 10, 260, 300);
        training = new TrainingOptions { PyramidLevels = 3, EdgeThreshold = 30, MaxFeatures = 200 };
        for (int i = 0; i < frameCount; i++)
        {
            int left = 130 + 7 * i, top = 280 - 5 * i;
            frames[i] = Enumerable.Repeat((byte)80, width * height).ToArray();
            for (int y = 0; y < photo.Height; y++) Buffer.BlockCopy(photoBytes, y * photo.Width, frames[i], (y + top) * width + left, photo.Width);
            truths[i] = (left + 294.5, top + 159.5, 0);
        }
    }
    var options = new SearchOptions { MinimumAngle = Real("--angle-min", -20), MaximumAngle = Real("--angle-max", 20), MinimumScale = 1, MaximumScale = 1,
        MinimumScore = 60, CandidateCount = 64, Threads = threads };
    var trainingClock = Stopwatch.StartNew(); var model = ShapeModel.Train(template, training); trainingClock.Stop();
    using var matcher = new ShapeMatcher();
    for (int i = 0; i < warmup; i++) matcher.Match(new GrayImage(frames[i % frameCount], width, height), model, options);
    var samples = new List<object>(); var snapshots = new List<double>(); var totals = new List<double>(); var matches = new List<double>();
    var pre = new List<double>(); var search = new List<double>(); var refine = new List<double>();
    int failures = 0; double maxPositionError = 0, maxAngleError = 0;
    long allocationBefore = GC.GetTotalAllocatedBytes(precise: true); int[] collectionsBefore = [GC.CollectionCount(0), GC.CollectionCount(1), GC.CollectionCount(2)];
    for (int i = 0; i < iterations; i++)
    {
        int frame = i % frameCount;
        long start = Stopwatch.GetTimestamp();
        var image = new GrayImage(frames[frame], width, height);
        double snapshotMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        var report = matcher.Match(image, model, options);
        double totalMs = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        double? positionError = null, angleError = null;
        if (report.Matches.Count == 1)
        {
            var hit = report.Matches[0]; var truth = truths[frame];
            positionError = Math.Sqrt(Math.Pow(hit.X - truth.X, 2) + Math.Pow(hit.Y - truth.Y, 2));
            angleError = Math.Abs(hit.Angle - truth.Angle);
            maxPositionError = Math.Max(maxPositionError, positionError.Value); maxAngleError = Math.Max(maxAngleError, angleError.Value);
            if (positionError > 1 || angleError > 2) failures++;
        }
        else failures++;
        snapshots.Add(snapshotMs); totals.Add(totalMs); matches.Add(report.Diagnostics.TotalMilliseconds);
        pre.Add(report.Diagnostics.PreprocessMilliseconds); search.Add(report.Diagnostics.SearchMilliseconds); refine.Add(report.Diagnostics.RefineMilliseconds);
        samples.Add(new { Iteration = i, Frame = frame, SnapshotMilliseconds = snapshotMs, SnapshotAndMatchMilliseconds = totalMs,
            PositionError = positionError, AngleError = angleError, report.Matches, report.Diagnostics });
    }
    long allocated = GC.GetTotalAllocatedBytes(precise: true) - allocationBefore;
    int[] collections = [GC.CollectionCount(0) - collectionsBefore[0], GC.CollectionCount(1) - collectionsBefore[1], GC.CollectionCount(2) - collectionsBefore[2]];
    string cpu = Environment.GetEnvironmentVariable("PROCESSOR_IDENTIFIER") ?? RuntimeInformation.ProcessArchitecture.ToString();
    if (OperatingSystem.IsWindows()) cpu = Microsoft.Win32.Registry.GetValue(@"HKEY_LOCAL_MACHINE\HARDWARE\DESCRIPTION\System\CentralProcessor\0", "ProcessorNameString", cpu)?.ToString()?.Trim() ?? cpu;
    var output = new { Completed = true, Passed = failures == 0, Scenario = scenario,
        Scope = "Owned grayscale snapshot + public Match; fixture rendering/I-O/model training excluded. No frame-result cache. Training measured separately.",
        DataKind = scenario == "photo" ? "Actual CC0 coffee photograph translated onto a constant 1024x1024 canvas; derived scenes, not separately acquired industrial frames."
            : "Controlled synthetic polygon rasterizations with independently supplied position/angle truth; not real-image industrial validation.",
        Environment = new { Cpu = cpu, LogicalProcessors = Environment.ProcessorCount, Framework = RuntimeInformation.FrameworkDescription,
            OS = RuntimeInformation.OSDescription, Architecture = RuntimeInformation.ProcessArchitecture.ToString(),
            Avx2 = System.Runtime.Intrinsics.X86.Avx2.IsSupported, Ssse3 = System.Runtime.Intrinsics.X86.Ssse3.IsSupported,
            RuntimeVersion = System.Environment.Version.ToString(), AssemblySHA256 = Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(typeof(ShapeMatcher).Assembly.Location))) },
        Width = width, Height = height, FrameCount = frameCount, Iterations = iterations, Warmup = warmup,
        Training = training, Search = options, model.FeatureCount, model.PyramidLevels, TrainingMilliseconds = trainingClock.Elapsed.TotalMilliseconds,
        Frames = frames.Select((pixels, i) => new { Frame = i, PixelSHA256 = Convert.ToHexString(SHA256.HashData(pixels)), ExpectedX = truths[i].X, ExpectedY = truths[i].Y, ExpectedAngle = truths[i].Angle }).ToArray(),
        Summary = new { SnapshotAndMatchMilliseconds = Stats(totals), SnapshotMilliseconds = Stats(snapshots), MatchMilliseconds = Stats(matches),
            PreprocessMilliseconds = Stats(pre), SearchMilliseconds = Stats(search), RefineMilliseconds = Stats(refine),
            FailedFrames = failures, MaxPositionError = maxPositionError, MaxAngleError = maxAngleError,
            ManagedAllocatedBytes = allocated, GarbageCollections = collections }, Samples = samples };
    string json = JsonSerializer.Serialize(output, new JsonSerializerOptions { WriteIndented = true });
    if (Option("--report") is { } path) ImageFiles.WriteText(path, json);
    Console.WriteLine(JsonSerializer.Serialize(new { output.Passed, output.Scenario, output.Width, output.Height, output.Iterations, output.Summary }, new JsonSerializerOptions { WriteIndented = true }));
    return failures == 0 ? 0 : 1;
}
catch (Exception error) { Console.Error.WriteLine(error.ToString()); return 2; }

static object Stats(IReadOnlyList<double> values)
{
    var ordered = values.Order().ToArray();
    double median = ordered.Length % 2 == 0 ? (ordered[ordered.Length / 2 - 1] + ordered[ordered.Length / 2]) / 2 : ordered[ordered.Length / 2];
    return new { Mean = values.Average(), Median = median, P95 = ordered[(int)Math.Ceiling(.95 * ordered.Length) - 1], Min = ordered[0], Max = ordered[^1] };
}

static byte[] Render(int width, int height, double centerX, double centerY, double angle)
{
    var pixels = Enumerable.Repeat((byte)30, width * height).ToArray();
    double a = angle * Math.PI / 180, c = Math.Cos(a), s = Math.Sin(a);
    static bool Shape(double x, double y) => (x >= -34.5 && x < -10.5 && y >= -27.5 && y < 27.5)
        || (x >= -34.5 && x < 28.5 && y >= 3.5 && y < 27.5) || (x >= 9.5 && x < 29.5 && y >= -25.5 && y < -11.5);
    // Compact analytic support avoids spending time on guaranteed background.
    for (int y = Math.Max(0, (int)centerY - 50); y < Math.Min(height, (int)centerY + 51); y++)
    for (int x = Math.Max(0, (int)centerX - 50); x < Math.Min(width, (int)centerX + 51); x++)
    {
        int count = 0;
        for (int yy = 0; yy < 4; yy++) for (int xx = 0; xx < 4; xx++)
        {
            double dx = x + (xx + .5) / 4 - .5 - centerX, dy = y + (yy + .5) / 4 - .5 - centerY;
            if (Shape(c * dx + s * dy, -s * dx + c * dy)) count++;
        }
        pixels[y * width + x] = (byte)Math.Round(30 + count * 185.0 / 16);
    }
    return pixels;
}
