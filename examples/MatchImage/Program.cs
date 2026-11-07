using System.Globalization;
using System.Text.Json;
using Industrial.ShapeMatching;
using ShapeMatching.Examples;

try
{
    if (args.Contains("--help"))
    {
        Console.WriteLine("MatchImage [--scene image.pgm] [--template template.pgm | --template-x 165 --template-y 10 --template-width 260 --template-height 300] [--threads 1] [--report output.json] [--overlay output.svg]\nP5 grayscale input; the default demonstrates a real CC0 photograph with a same-image template crop. Exit 0=match, 2=no match, 1=error.");
        return 0;
    }
    string? Option(string key) { int i = Array.IndexOf(args, key); return i < 0 ? null : i + 1 < args.Length ? args[i + 1] : throw new ArgumentException("Missing value for " + key); }
    int Number(string key, int fallback) => Option(key) is { } value ? int.Parse(value, CultureInfo.InvariantCulture) : fallback;
    var scene = ImageFiles.ReadPgm(Option("--scene") ?? Path.Combine(AppContext.BaseDirectory, "data", "coffee-gray.pgm"));
    int x = Number("--template-x", 165), y = Number("--template-y", 10), width = Number("--template-width", 260), height = Number("--template-height", 300);
    var template = Option("--template") is { } file ? ImageFiles.ReadPgm(file) : ImageFiles.Crop(scene, x, y, width, height);
    var training = new TrainingOptions { PyramidLevels = 3, EdgeThreshold = 30, MaxFeatures = 200 };
    var options = new SearchOptions { MinimumAngle = -20, MaximumAngle = 20, MinimumScore = 60, Threads = Number("--threads", 1) };
    var model = ShapeModel.Train(template, training);
    using var matcher = new ShapeMatcher();
    var result = matcher.Match(scene, model, options);
    var output = new { Completed = true, Found = result.Matches.Count > 0,
        Fixture = Option("--scene") is null ? "Real CC0 coffee photograph; same-image template crop, not industrial acceptance." : "User-provided P5 grayscale image.",
        Scene = new { scene.Width, scene.Height, PixelSHA256 = ImageFiles.Hash(scene) },
        Template = new { template.Width, template.Height, PixelSHA256 = ImageFiles.Hash(template) },
        Training = training, Search = options, model.FeatureCount, model.PyramidLevels, Result = result };
    string json = JsonSerializer.Serialize(output, new JsonSerializerOptions { WriteIndented = true });
    if (Option("--report") is { } report) ImageFiles.WriteText(report, json);
    if (Option("--overlay") is { } overlay) ImageFiles.WriteOverlay(overlay, scene, result.Matches);
    Console.WriteLine(json);
    return result.Matches.Count > 0 ? 0 : 2;
}
catch (Exception error) { Console.Error.WriteLine(error.Message); return 1; }
