using System.Reflection;
using Industrial.ShapeMatching.Internal;

internal static class SignalSupportTests
{
    internal static void Check(Action<bool, string> require)
    {
        const int width = 240, height = 200;
        foreach (double offset in new[] { -.25, .25 })
        foreach (string unsupported in new[] { "flat", "weak" })
        foreach (int count in new[] { 6, 12 })
        {
            var magnitude = new float[width * height];
            var u = new float[count]; var v = new float[count];
            for (int k = 0; k < count; k++)
            {
                u[k] = k % 3 * 30 - 30; v[k] = k / 3 * 20 - 30;
                int px = 120 + (int)u[k], py = 100 + (int)v[k];
                for (int y = py - 2; y <= py + 2; y++) for (int x = px - 3; x <= px + 3; x++)
                {
                    double d = x - px - (k < 6 ? offset : -offset);
                    magnitude[y * width + x] = k < 6 ? (float)(1000 - 100 * d * d)
                        : unsupported == "flat" ? 200 : (float)Math.Max(0, 20 - 4 * d * d);
                }
            }
            var scene = new VendorVoteMatch.Scene { Width = width, Height = height, Magnitude = magnitude };
            var level = new VendorVoteMatch.Level { Width = 80, Height = 80, Count = count,
                Dx = u, Dy = v, Dir = new float[count], NormalX = Enumerable.Repeat(1.0, count).ToArray(), NormalY = new double[count] };
            // Model-owned signal threshold is explicit. A different mutable
            // search threshold must not change the captured sampling policy.
            foreach (int optionThreshold in new[] { 1, 50, 2000 })
            {
                var options = new VendorVoteMatch.SearchOptions(0, 0, 1, 1, 1, 50, optionThreshold, 1, 128, 32, 1, 40, 0);
                var r = ((double Scale, double Angle, double X, double Y))typeof(VendorVoteMatch)
                    .GetMethod("Refine", BindingFlags.NonPublic | BindingFlags.Static)!
                    .Invoke(null, [scene, level, 1.0, 0.0, 120.0, 100.0, 1, options, 50])!;
                require(Math.Abs(r.X - 120 - offset) < 1e-9 && Math.Abs(r.Y - 100) < 1e-9,
                    $"{unsupported} observations dilute independent ridge translation");
                require(r.Scale == 1 && r.Angle == 0, "Fixed pose changed");
            }
        }
        foreach (float value in new[] { 0f, 20f, 200f })
        {
            var scene = new VendorVoteMatch.Scene { Width = width, Height = height,
                Magnitude = Enumerable.Repeat(value, width * height).ToArray() };
            var level = new VendorVoteMatch.Level { Width = 80, Height = 80, Count = 6,
                Dx = [-30, 0, 30, -30, 0, 30], Dy = [-20, -20, -20, 20, 20, 20], Dir = new float[6] };
            var r = ((double Scale, double Angle, double X, double Y))typeof(VendorVoteMatch)
                .GetMethod("Refine", BindingFlags.NonPublic | BindingFlags.Static)!
                .Invoke(null, [scene, level, 1.0, 0.0, 120.0, 100.0, 4, null, 50])!;
            require(r == (1.0, 0.0, 120.0, 100.0), "Unsupported scene moved pose");
        }
    }
}
