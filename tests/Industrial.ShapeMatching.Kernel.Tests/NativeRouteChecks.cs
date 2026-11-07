using System.Reflection;
using Industrial.ShapeMatching.Internal;

internal static partial class Oracle
{
    static object NativeLocalRoute(string? expectation)
    {
        if (expectation is not (null or "enabled" or "disabled")) throw new ArgumentException("--expect-native must be enabled or disabled.");
        const int width = 128, height = 96, count = 7, wanted = 8;
        var scene = new VendorVoteMatch.Scene { Width = width, Height = height,
            Code = Enumerable.Range(0, width * height).Select(i => (byte)((i * 71 + i / width * 13) % 182)).ToArray() };
        var dx = Enumerable.Range(0, count).Select(i => i % 3 - 1).ToArray();
        var dy = Enumerable.Range(0, count).Select(i => i % 3 - 1).ToArray();
        var rows = Enumerable.Range(0, count).Select(i => (i * 29 % 180) * 182).ToArray();
        var weights = VendorVoteMatch.Weights(2);
        var expected = FullTopKOracle(scene, weights, rows, dx, dy, count, 0, width - 1, 0, height - 1, 3, wanted, 0, 0, width - 1, 0, height - 1);
        var availability = typeof(VendorVoteMatch).GetField("NativeLocalAvailable", BindingFlags.Static | BindingFlags.NonPublic)!;
        // Re-enable the one-attempt capability probe after earlier tests. The
        // >4096-pixel local extent excludes the dense managed alternative, so
        // this valid TopK call must attempt the optional native route.
        availability.SetValue(null, 1);
        var topK = Method("TopK");
        object?[] values = [scene, weights, rows, dx, dy, count, 0, width - 1, 0, height - 1, 3, wanted, 0,
            0, width - 1, 0, height - 1, new int[width * height], false];
        var actual = ((IEnumerable<(int Score, int X, int Y)>)Invoke(topK, values)!).ToArray();
        Need(actual.SequenceEqual(expected.Hits), "optional native/fallback route changed independent scalar oracle");
        int nativeState = (int)availability.GetValue(null)!;
        if (expectation == "enabled") Eq(1, nativeState, "native helper was not available after forced valid route");
        if (expectation == "disabled") Eq(0, nativeState, "fallback run unexpectedly loaded a native helper");
        return new { Expectation = expectation ?? "automatic", NativeHelperAvailable = nativeState == 1,
            ForcedNativeAttempt = true, ManagedDenseRouteExcluded = true, IndependentOracle = "Full scalar grid + complete seed sort + scalar local refinement", ComparedResults = actual.Length };
    }
}
