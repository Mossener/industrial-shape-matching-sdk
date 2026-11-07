using Industrial.ShapeMatching.Internal;

internal static partial class Oracle
{
    static object LocalSearchBoundaries()
    {
        var method = Method("LocalSearch"); int calls = 0; var observations = new List<int>();
        void Run(VendorVoteMatch.Scene scene, byte[] weights, int n, int x, int y, int radius,
            int minX, int maxX, int minY, int maxY, int extent)
        {
            int count = Math.Max(0, n); var dx = new int[count + 3]; var dy = new int[count + 3]; var rows = new int[count + 3];
            for (int i = 0; i < count; i++) { dx[i] = (i & 1) == 0 ? -extent : extent; dy[i] = (i % 3 - 1) * extent; rows[i] = (i * 47 % 180) * 182; }
            for (int i = count; i < rows.Length; i++) { dx[i] = int.MaxValue; dy[i] = int.MinValue; rows[i] = int.MaxValue; }
            var savedCode = scene.Code.ToArray(); var savedWeights = weights.ToArray(); var savedDx = dx.ToArray(); var savedDy = dy.ToArray(); var savedRows = rows.ToArray();
            // Enumerate all positions and fully sort independent scalar scores.
            // No production bounds/offset fastpath is copied into the oracle.
            int left = Math.Max(minX, x - radius), right = Math.Min(maxX, x + radius);
            int top = Math.Max(minY, y - radius), bottom = Math.Min(maxY, y + radius);
            var candidates = (from yy in Enumerable.Range(top, Math.Max(0, bottom - top + 1))
                              from xx in Enumerable.Range(left, Math.Max(0, right - left + 1))
                              select (Score: ScalarScore(scene, weights, rows, dx, dy, n, xx, yy), X: xx, Y: yy))
                .OrderByDescending(p => p.Score).ThenBy(p => p.Y).ThenBy(p => p.X).ToArray();
            var expected = candidates.Length == 0 ? (Score: -1, X: x, Y: y) : candidates[0];
            var actual = ((int Score, int X, int Y))Invoke(method, [scene, weights, rows, dx, dy, n, x, y, radius, minX, maxX, minY, maxY])!;
            Eq(expected.Score, actual.Score, "LocalSearch independent score"); Eq(expected.X, actual.X, "LocalSearch first tie X"); Eq(expected.Y, actual.Y, "LocalSearch first tie Y");
            Need(scene.Code.SequenceEqual(savedCode) && weights.SequenceEqual(savedWeights) && dx.SequenceEqual(savedDx)
                && dy.SequenceEqual(savedDy) && rows.SequenceEqual(savedRows), "LocalSearch mutated input");
            observations.AddRange([actual.Score, actual.X, actual.Y]); calls++;
        }
        (int X, int Y, int Radius, int MinX, int MaxX, int MinY, int MaxY)[] windows = [
            (6, 5, 1, 0, 12, 0, 10), (3, 5, 1, 0, 12, 0, 10), (9, 5, 1, 0, 12, 0, 10),
            (6, 3, 1, 0, 12, 0, 10), (6, 7, 1, 0, 12, 0, 10), (2, 5, 1, -1, 12, 0, 10),
            (10, 5, 1, 0, 13, 0, 10), (6, 2, 1, 0, 12, -1, 10), (6, 8, 1, 0, 12, 0, 11),
            (-1, -1, 1, -3, 12, -3, 10), (1, 1, 3, 2, 10, 2, 8), (6, 5, 1, 10, 8, 0, 10) ];
        var arbitraryWeights = new byte[182 * 182];
        for (int i = 0; i < arbitraryWeights.Length; i++) arbitraryWeights[i] = (byte)((i * 29 + 7) & 255);
        foreach (int n in new[] { 0, 1, 2, 3, 7, 8, 15, 65 }) foreach (bool flatTie in new[] { false, true })
        {
            var scene = new VendorVoteMatch.Scene { Width = 13, Height = 11, Code = new byte[13 * 11] };
            for (int i = 0; i < scene.Code.Length; i++) scene.Code[i] = flatTie ? (byte)181 : (byte)((i * 71 + 17) & 255);
            foreach (var w in windows) Run(scene, arbitraryWeights, n, w.X, w.Y, w.Radius, w.MinX, w.MaxX, w.MinY, w.MaxY, 2);
        }
        var genericScene = new VendorVoteMatch.Scene { Width = 11, Height = 9, Code = new byte[99] };
        for (int i = 0; i < genericScene.Code.Length; i++) genericScene.Code[i] = (byte)((i % 5) switch { 0 => 0, 1 => 179, 2 => 180, 3 => 181, _ => 255 });
        foreach (int n in new[] { 0, 1, 2, 3, 7, 8, 65, 4096, 4097 })
        {
            Run(genericScene, arbitraryWeights, n, 5, 4, 1, 0, 10, 0, 8, 1);
            Run(genericScene, arbitraryWeights, n, 0, 0, 1, 0, 2, 0, 2, 1);
        }
        // Degenerate but safely executable historical inputs preserve their
        // zero-feature/tie semantics; short backing cannot enter raw reads.
        foreach (var size in new[] { (0, 9), (11, 0), (-1, 9), (11, -1) })
            Run(new VendorVoteMatch.Scene { Width = size.Item1, Height = size.Item2, Code = [] }, arbitraryWeights, 0, 3, 3, 1, 0, 10, 0, 8, 1);
        Run(genericScene, arbitraryWeights, -1, 5, 4, 1, 0, 10, 0, 8, 1);
        Run(genericScene, arbitraryWeights, -1, 0, 0, 1, 0, 2, 0, 2, 1);
        Run(new VendorVoteMatch.Scene { Width = 11, Height = 9, Code = genericScene.Code.Take(80).ToArray() }, arbitraryWeights, 2, 3, 3, 1, 0, 10, 0, 8, 1);
        byte[] bytes = new byte[observations.Count * sizeof(int)]; Buffer.BlockCopy(observations.ToArray(), 0, bytes, 0, bytes.Length);
        return new { Calls = calls, ExpectedAssertions = calls * 4, BoundaryWindows = windows.Length, FirstYXMaximumTie = true,
            NoncanonicalWeightsAndCodes = true, Codes = new[] { 0, 179, 180, 181, 255 }, FeatureCountBoundary = new[] { 4096, 4097 },
            NonpositiveCountAndDimensions = true, ShortBackingSafeFallback = true, UnusedTailPoison = true,
            ObservationsSHA256 = Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(bytes)) };
    }
}
