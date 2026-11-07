namespace Industrial.ShapeMatching;

/// <summary>An immutable, owned snapshot of an 8-bit grayscale image.</summary>
public sealed class GrayImage
{
    /// <summary>The maximum number of pixels accepted by one SDK image.</summary>
    public const int MaximumPixels = 16_777_216;

    internal byte[] Data { get; }
    public int Width { get; }
    public int Height { get; }

    /// <summary>
    /// Copies the image into packed storage. A zero stride means width bytes.
    /// Stride must be positive; offset identifies the first row's first pixel.
    /// Padding bytes are ignored. The caller may reuse its buffer after construction.
    /// </summary>
    public GrayImage(byte[] pixels, int width, int height, int stride = 0, int offset = 0)
    {
        ArgumentNullException.ThrowIfNull(pixels);
        if (width <= 0) throw new ArgumentOutOfRangeException(nameof(width));
        if (height <= 0) throw new ArgumentOutOfRangeException(nameof(height));
        long area = (long)width * height;
        if (area > MaximumPixels)
            throw new ArgumentOutOfRangeException(nameof(width), $"An image must contain at most {MaximumPixels} pixels.");
        if (stride == 0) stride = width;
        if (stride < width) throw new ArgumentOutOfRangeException(nameof(stride), "Stride must be positive and at least width.");
        if (offset < 0) throw new ArgumentOutOfRangeException(nameof(offset));
        long required = offset + (long)(height - 1) * stride + width;
        if (required > pixels.LongLength)
            throw new ArgumentException("The buffer does not contain every requested row.", nameof(pixels));
        Width = width;
        Height = height;
        Data = new byte[(int)area];
        for (int y = 0; y < height; y++)
            Buffer.BlockCopy(pixels, checked(offset + y * stride), Data, y * width, width);
    }

    /// <summary>Returns an independent packed copy, with width bytes per row.</summary>
    public byte[] CopyPixels() => (byte[])Data.Clone();
}
