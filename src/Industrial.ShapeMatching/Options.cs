namespace Industrial.ShapeMatching;

/// <summary>Controls model support without changing the scene score threshold.</summary>
public enum LearningPolicy
{
    Balanced = 0,
    StrongContours = 1,
    ConnectedWeak = 2,
}

/// <summary>Which direction-consistency weighting table to use.</summary>
public enum Polarity
{
    Same = 0,
    Opposite = 1,
    Either = 2,
}

public sealed record TrainingOptions
{
    public int PyramidLevels { get; init; } = 4;
    public int EdgeThreshold { get; init; } = 40;
    /// <summary>
    /// Requested total feature budget. Each retained pyramid layer has an
    /// eight-point floor, so very small budgets can be exceeded by that floor.
    /// Inspect ShapeModel.FeatureCount for the actual learned count.
    /// </summary>
    public int MaxFeatures { get; init; } = 200;
    public LearningPolicy LearningPolicy { get; init; } = LearningPolicy.Balanced;
    public int WeakThresholdPercent { get; init; } = 50;
    public int MinContourLength { get; init; }
    public int StrongSupportPercent { get; init; } = 25;

    internal void Validate()
    {
        Range(PyramidLevels, 1, 4, nameof(PyramidLevels));
        Range(EdgeThreshold, 1, 255, nameof(EdgeThreshold));
        Range(MaxFeatures, 8, 4096, nameof(MaxFeatures));
        if (!Enum.IsDefined(LearningPolicy)) throw new ArgumentOutOfRangeException(nameof(LearningPolicy));
        Range(WeakThresholdPercent, 1, 100, nameof(WeakThresholdPercent));
        Range(MinContourLength, 0, 1000, nameof(MinContourLength));
        Range(StrongSupportPercent, 1, 100, nameof(StrongSupportPercent));
    }

    internal static void Range(int value, int minimum, int maximum, string name)
    {
        if (value < minimum || value > maximum)
            throw new ArgumentOutOfRangeException(name, $"Value must be between {minimum} and {maximum}.");
    }
}

/// <summary>A half-open rectangle restricting matched centers in full-image coordinates.</summary>
public readonly record struct SearchRegion(int X, int Y, int Width, int Height);

public sealed record SearchOptions
{
    public double MinimumAngle { get; init; } = -180;
    public double MaximumAngle { get; init; } = 180;
    public double MinimumScale { get; init; } = 1;
    public double MaximumScale { get; init; } = 1;
    public double MinimumScore { get; init; } = 60;
    public int MaxMatches { get; init; } = 1;
    public int CandidateCount { get; init; } = 64;
    public int Threads { get; init; } = 1;
    public Polarity Polarity { get; init; } = Polarity.Either;

    /// <summary>
    /// Duplicate suppression uses |dx| and |dy| at most this distance.
    /// Zero selects 0.4 times the shorter template side. It is not Euclidean NMS.
    /// </summary>
    public double MinCenterDistance { get; init; }
    public SearchRegion? Roi { get; init; }

    internal void Validate(GrayImage image)
    {
        FiniteRange(MinimumAngle, -360, 360, nameof(MinimumAngle));
        FiniteRange(MaximumAngle, -360, 360, nameof(MaximumAngle));
        if (MaximumAngle < MinimumAngle || MaximumAngle - MinimumAngle > 360)
            throw new ArgumentOutOfRangeException(nameof(MaximumAngle), "An angle interval must be ordered and cover at most 360 degrees.");
        FiniteRange(MinimumScale, .05, 10, nameof(MinimumScale));
        FiniteRange(MaximumScale, .05, 10, nameof(MaximumScale));
        if (MaximumScale < MinimumScale) throw new ArgumentOutOfRangeException(nameof(MaximumScale));
        FiniteRange(MinimumScore, double.Epsilon, 100, nameof(MinimumScore));
        TrainingOptions.Range(MaxMatches, 1, 64, nameof(MaxMatches));
        TrainingOptions.Range(CandidateCount, 1, 64, nameof(CandidateCount));
        if (CandidateCount < MaxMatches)
            throw new ArgumentOutOfRangeException(nameof(CandidateCount), "CandidateCount must cover MaxMatches.");
        TrainingOptions.Range(Threads, 1, 16, nameof(Threads));
        if (!Enum.IsDefined(Polarity)) throw new ArgumentOutOfRangeException(nameof(Polarity));
        FiniteRange(MinCenterDistance, 0, 1_000_000, nameof(MinCenterDistance));
        if (Roi is { } roi && (roi.X < 0 || roi.Y < 0 || roi.Width <= 0 || roi.Height <= 0
            || (long)roi.X + roi.Width > image.Width || (long)roi.Y + roi.Height > image.Height))
            throw new ArgumentOutOfRangeException(nameof(Roi), "ROI must be a nonempty rectangle wholly inside the image.");
    }

    static void FiniteRange(double value, double minimum, double maximum, string name)
    {
        if (!double.IsFinite(value) || value < minimum || value > maximum)
            throw new ArgumentOutOfRangeException(name, $"Value must be finite and between {minimum} and {maximum}.");
    }
}
