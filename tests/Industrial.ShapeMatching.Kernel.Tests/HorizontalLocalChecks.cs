using Industrial.ShapeMatching.Internal;

internal static partial class Oracle
{
    static object HorizontalLocalWindows()
    {
        int calls = 0;
        var method = Method("LocalSearch");
        foreach (int width in new[] { 9, 13, 37 })
        foreach (int lanes in Enumerable.Range(1, Math.Min(19, width - 4)))
        foreach (int count in new[] { 0, 1, 2, 7, 65, 4096 })
        foreach (int tableKind in new[] { 0, 1, 2, 3 })
        {
            const int height = 9;
            var pixels = new byte[width * height];
            for (int i = 0; i < pixels.Length; i++)
                pixels[i] = (byte)((i % 7) switch { 0 => 180, 1 => 181, 2 => 255, _ => (i * 61 + 23) % 180 });
            byte[] weights = tableKind < 3 ? VendorVoteMatch.Weights(tableKind) : new byte[182 * 182];
            if (tableKind == 3)
                for (int i = 0; i < weights.Length; i++) weights[i] = (byte)((i * 29 + 3) & 255);
            var rows = new int[count]; var dx = new int[count]; var dy = new int[count];
            for (int i = 0; i < count; i++)
            {
                rows[i] = ((i * 73 + 179) % 180) * 182;
                dx[i] = i % 3 - 1; dy[i] = i % 3 - 1;
            }
            int minX = width - 2 - lanes, maxX = width - 3;
            int expectedScore = -1, expectedX = minX, expectedY = 2;
            // Independently enumerate scalar byte scores in public Y/X order.
            // The last allowed horizontal position is beside the row boundary.
            for (int y = 2; y <= 6; y++) for (int x = minX; x <= maxX; x++)
            {
                int score = 0;
                for (int i = 0; i < count; i++)
                {
                    byte c = pixels[(y + dy[i]) * width + x + dx[i]];
                    if (c < 180) score += weights[rows[i] + c];
                }
                if (score > expectedScore) { expectedScore = score; expectedX = x; expectedY = y; }
            }
            var beforePixels = pixels.ToArray(); var beforeWeights = weights.ToArray();
            var scene = new VendorVoteMatch.Scene { Width = width, Height = height, Code = pixels };
            var actual = ((int Score, int X, int Y))Invoke(method,
                [scene, weights, rows, dx, dy, count, minX, 4, 32, minX, maxX, 2, 6])!;
            Eq(expectedScore, actual.Score, "horizontal scalar score");
            Eq(expectedX, actual.X, "horizontal first X tie"); Eq(expectedY, actual.Y, "horizontal first Y tie");
            Need(pixels.SequenceEqual(beforePixels) && weights.SequenceEqual(beforeWeights), "horizontal scoring mutated input");
            calls++;
        }
        // This table contains the exact indexed bytes, but insufficient tail
        // padding for a word gather. The scalar fallback must remain valid.
        var shortTable = new byte[180]; for (int i = 0; i < 180; i++) shortTable[i] = (byte)i;
        var narrow = new VendorVoteMatch.Scene { Width = 7, Height = 3, Code = Enumerable.Range(0, 21).Select(i => (byte)i).ToArray() };
        var fallback = ((int Score, int X, int Y))Invoke(method, [narrow, shortTable, new[] { 0 }, new[] { 0 }, new[] { 0 }, 1, 3, 1, 2, 1, 5, 1, 1])!;
        Eq(12, fallback.Score, "short table fallback score"); Eq(5, fallback.X, "short table fallback X"); Eq(1, fallback.Y, "short table fallback Y");
        // The vector's last byte is the final pixel of the final image row.
        // The table's last readable byte is exactly rowBase + 258.
        foreach (int padding in new[] { 258, 259 })
        {
            var table = new byte[padding]; table[12] = 93;
            var lastRow = new VendorVoteMatch.Scene { Width = 4, Height = 2, Code = new byte[] { 0, 0, 0, 0, 180, 181, 255, 12 } };
            var edge = ((int Score, int X, int Y))Invoke(method, [lastRow, table, new[] { 0 }, new[] { 0 }, new[] { 0 }, 1, 0, 1, 8, 0, 3, 1, 1])!;
            Eq(93, edge.Score, "last-pixel exact table boundary score"); Eq(3, edge.X, "last-pixel X"); Eq(1, edge.Y, "last-row Y");
            calls++;
        }
        return new { Calls = calls + 1, IndependentScalar = true, Widths = new[] { 9, 13, 37 },
            HorizontalWidthsOneThrough19 = true, Sentinel180181255 = true, NoncanonicalWeights = true,
            MaxCount = 4096, RowBoundaryAndScalarTail = true, ShortTableFallback = true };
    }
}
