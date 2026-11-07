using System.Diagnostics;
using Industrial.ShapeMatching.Internal;

namespace Industrial.ShapeMatching;

/// <summary>
/// A pose in full-image coordinates: x right, y down, pixel center (0,0).
/// Positive angle is clockwise, normalized to (-180,180]. Score is directional
/// similarity on 0..100, not probability. Width/Height are unscaled template
/// dimensions; apply Scale when constructing a transformed template extent.
/// </summary>
public readonly record struct Match(double X, double Y, double Angle, double Scale, double Score, double Width, double Height);

public sealed record MatchDiagnostics(double TotalMilliseconds, double PreprocessMilliseconds,
    double SearchMilliseconds, double RefineMilliseconds, int PoseCount, int CoarseFeatureCount,
    int CandidateCount, int RequestedThreads);

public sealed record MatchReport(IReadOnlyList<Match> Matches, MatchDiagnostics Diagnostics);

/// <summary>
/// Owns a bounded reusable worker team and scene workspace. Concurrent calls use
/// independent scratch when the team is already leased. Dispose waits for calls
/// already admitted and releases this instance's workers and retained buffers.
/// </summary>
public sealed class ShapeMatcher : IDisposable
{
    readonly VendorWorkers workers = new();
    readonly object lifetime = new();
    bool disposed, cleanupComplete;
    int activeCalls;

    public MatchReport Match(GrayImage image, ShapeModel model, SearchOptions? options = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(image);
        ArgumentNullException.ThrowIfNull(model);
        options ??= new SearchOptions();
        options.Validate(image);
        lock (lifetime)
        {
            ObjectDisposedException.ThrowIf(disposed, this);
            activeCalls++;
        }
        try
        {
            var total = Stopwatch.StartNew();
            using var team = options.Threads > 1 ? workers.TryLease(options.Threads) : null;
            var settings = model.Options;
            var coreOptions = new VendorVoteMatch.SearchOptions(options.MinimumAngle, options.MaximumAngle,
                options.MinimumScale, options.MaximumScale, options.MaxMatches, options.MinimumScore,
                settings.EdgeThreshold, model.PyramidLevels, settings.MaxFeatures, options.CandidateCount,
                options.Threads, Math.Max(15, options.MinimumScore * .8), options.MinCenterDistance);
            int[]? roi = options.Roi is { } r ? [r.X, r.Y, r.Width, r.Height] : null;
            var results = VendorVoteMatch.MatchWithWorkspace(image.Data, image.Width, image.Height, roi,
                model.Core, coreOptions, (int)options.Polarity, cancellationToken, team, out var timings);
            cancellationToken.ThrowIfCancellationRequested();
            var matches = Array.AsReadOnly(results.Select(r => new Match(r.X, r.Y, r.Angle,
                r.Scale, r.Score, r.Width, r.Height)).ToArray());
            total.Stop();
            return new MatchReport(matches, new MatchDiagnostics(total.Elapsed.TotalMilliseconds,
                timings.Preprocess, timings.Search, timings.Refine, timings.Poses, timings.Features,
                timings.Candidates, options.Threads));
        }
        finally
        {
            lock (lifetime)
            {
                activeCalls--;
                Monitor.PulseAll(lifetime);
            }
        }
    }

    public void Dispose()
    {
        lock (lifetime)
        {
            if (disposed)
            {
                while (!cleanupComplete) Monitor.Wait(lifetime);
                return;
            }
            disposed = true;
            while (activeCalls != 0) Monitor.Wait(lifetime);
        }
        try { workers.Dispose(); }
        finally
        {
            lock (lifetime)
            {
                cleanupComplete = true;
                Monitor.PulseAll(lifetime);
            }
        }
    }
}
