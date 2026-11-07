using System.Runtime.InteropServices;

namespace Industrial.ShapeMatching.Internal;

internal struct MatchResult { public double X, Y, Angle, Scale, Score, Width, Height; }
internal struct ShapeFeature { public double X, Y, Angle; public int Contour, Flags; }

internal static class VendorShapeMatch
{
    internal static double VendorGate(double minimumScore) =>
        Math.Clamp(double.IsFinite(minimumScore) ? minimumScore : 70, 0, 100);
}

internal static class Native
{
    [DllImport("industrial_shape_native", EntryPoint = "cvp_vendor_local_topk_v1", CallingConvention = CallingConvention.Cdecl)]
    internal static extern unsafe int VendorLocalTopKV1(byte* code, int codeLength, int width, int height,
        byte* weights, int weightsLength, int* weightRows, int* dx, int* dy, int count,
        int* hitX, int* hitY, int hits, int wanted, int minX, int maxX, int minY, int maxY,
        int* output, int outputLength);
}
