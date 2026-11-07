using Industrial.ShapeMatching.Internal;

namespace Industrial.ShapeMatching;

/// <summary>A learned feature in template pixel coordinates and screen-space normal angle.</summary>
/// <param name="PyramidLevel">Zero is the original-resolution layer.</param>
public readonly record struct ModelFeature(double X, double Y, double Angle, int PyramidLevel);

/// <summary>An immutable trained model. It may be shared by concurrent match calls.</summary>
public sealed class ShapeModel
{
    internal VendorVoteMatch.Model Core { get; }
    internal TrainingOptions Options { get; }
    public int Width => Core.TemplateWidth;
    public int Height => Core.TemplateHeight;
    public int PyramidLevels => Core.Levels.Length;
    public int FeatureCount => Core.TotalPoints;
    public IReadOnlyList<ModelFeature> Features { get; }

    ShapeModel(VendorVoteMatch.Model core, TrainingOptions options)
    {
        Core = core;
        Options = options;
        Features = Array.AsReadOnly(VendorVoteMatch.Features(core)
            .Select(f => new ModelFeature(f.X, f.Y, f.Angle, f.Contour - 1)).ToArray());
    }

    /// <summary>
    /// Trains from 8-bit grayscale pixels. A nonzero exclusion-mask pixel suppresses
    /// that template location. Masks must have identical dimensions. The original
    /// template center is ((width-1)/2, (height-1)/2), including even-sized templates.
    /// Small or unsupported coarse layers may be omitted; inspect PyramidLevels.
    /// </summary>
    public static ShapeModel Train(GrayImage template, TrainingOptions? options = null,
        GrayImage? exclusionMask = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentNullException.ThrowIfNull(template);
        options ??= new TrainingOptions();
        options.Validate();
        if (template.Width < 8 || template.Height < 8)
            throw new ArgumentException("A template must be at least 8 by 8 pixels.", nameof(template));
        bool[]? excluded = null;
        if (exclusionMask is not null)
        {
            if (exclusionMask.Width != template.Width || exclusionMask.Height != template.Height)
                throw new ArgumentException("The exclusion mask must have the same dimensions as the template.", nameof(exclusionMask));
            excluded = new bool[exclusionMask.Data.Length];
            bool any = false;
            for (int i = 0; i < excluded.Length; i++)
            {
                if ((i & 4095) == 0) cancellationToken.ThrowIfCancellationRequested();
                any |= excluded[i] = exclusionMask.Data[i] != 0;
            }
            if (!any) excluded = null;
        }
        var training = new VendorVoteMatch.TrainingOptions((int)options.LearningPolicy,
            options.WeakThresholdPercent, options.MinContourLength, options.StrongSupportPercent);
        var core = VendorVoteMatch.Build(template.Data, template.Width, template.Height, excluded,
            options.PyramidLevels, options.EdgeThreshold, options.MaxFeatures, cancellationToken, training);
        cancellationToken.ThrowIfCancellationRequested();
        return new ShapeModel(core, options);
    }
}
