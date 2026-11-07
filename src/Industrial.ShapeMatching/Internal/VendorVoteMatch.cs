using System.Runtime.CompilerServices;
using System.Diagnostics;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;

namespace Industrial.ShapeMatching.Internal;

// 逆向 A 族「整数方向码投票」形状匹配。
//
// 依据 docs/ckvisionbuilder-vendor-reverse-v2.md §26 与 docs/shape_match_ref.py
// 的分级实证复刻，只引用其①行为一致与②结构一致两级结论：
//   ① 可分离 Sobel 梯度 / 4；
//   ② 2°/桶方向码（0..179，181 为平坦哨兵）；
//   ③ 182x182 窄锥方向一致性权重表（极性 0 同向 / 1 反向 / 2 取两表最大）；
//   ④ 金字塔逐级 2x2 均值降采样，逐层取强方向码点集；
//   ⑤ 粗层整窗 stride=3 整数投票 + ±2 密扫出候选；
//   ⑥ 逐级上采样位姿爬山（±1 姿态步 x ±1 位置）；
//   ⑦ 最细层三抽头亚像素相似性最小二乘精修；
//   ⑧ 按分数排序 + 中心距合并去重。
//
// 评分口径：score = Σ 权重 / 点数，单点权重 0..100，因此 score 本身就是 0..100 的
// 相似度，与 MinimumScore 同量纲（见 VendorShapeMatch.VendorGate，直接当百分比门槛）。
// 本复刻不承诺逐位一致：参考实现给出的正是①/②两级结论，③未闭环。
internal static class VendorVoteMatch
{
    internal const int Backend = 3;
    internal const int CodeMax = 180;
    internal const int CodeNone = 181;

    const int MinPoints = 8;
    const int MinSide = 8;
    const int MaxLevels = 4;
    const int SuppressRadius = 2;
    const int TableStride = 182;
    const double Deg2Rad = 0.017453292519943295;

    sealed class NoTrainingSupportException : InvalidOperationException
    {
        internal NoTrainingSupportException() : base("逆向投票底层在模板中未找到足够的强方向码特征点（至少 8 个）；请降低梯度阈值或扩大模板。") { }
    }

    // 特征上限是模型点总数预算，按层分配：最细层拿大头，粗层递减（70/15/10/5）。
    static readonly int[] LevelSplit = [70, 15, 10, 5];

    static int LevelBudget(int maxPoints, int levels, int level)
    {
        if (levels <= 1) return maxPoints;
        int sum = 0, share = 0;
        for (int i = 0; i < levels; i++)
        {
            int weight = LevelSplit[Math.Min(i, LevelSplit.Length - 1)];
            sum += weight;
            if (i == level) share = weight;
        }
        if (share == 0) return MinPoints;
        return Math.Max(MinPoints, (int)Math.Round(maxPoints * (double)share / sum));
    }

    // ---------------- 模型 ----------------

    internal sealed class Level
    {
        internal int Width, Height;
        internal float[] Dx = [], Dy = [], Dir = [];
        internal double[] NormalX = [], NormalY = [];
        internal int Count;
    }

    internal sealed class Model
    {
        internal Level[] Levels = [];
        internal int Threshold;
        internal int TemplateWidth, TemplateHeight;
        internal int TotalPoints;
        internal long RetainedBytes;
    }

    internal sealed record SearchOptions(
        double MinAngle, double MaxAngle, double MinScale, double MaxScale,
        int MaxResults, double MinimumScore, int Threshold, int Levels, int MaxPoints,
        int Candidates, int Threads, double CoarseGate, double MinCenterDistance);

    internal sealed record TrainingOptions(int Policy = 0, int WeakThresholdPercent = 50,
        int MinContourLength = 0, int StrongSupportPercent = 25)
    {
        // User-facing learning levels control only model support; search and
        // result acceptance keep their independently configured thresholds.
        internal static TrainingOptions FromLearningLevel(int level) => level switch
        {
            0 => new(Policy: 1),
            1 => new(),
            2 => new(Policy: 2),
            _ => throw new ArgumentOutOfRangeException(nameof(level)),
        };
        internal int LearningLevelIndex => this == FromLearningLevel(0) ? 0
            : this == FromLearningLevel(1) ? 1 : this == FromLearningLevel(2) ? 2 : -1;
        internal void Validate()
        {
            if (Policy is <0 or >2 || WeakThresholdPercent is <1 or >100
                || MinContourLength is <0 or >1000 || StrongSupportPercent is <1 or >100)
                throw new ArgumentOutOfRangeException(nameof(TrainingOptions), "A族学习参数超出允许范围。");
        }
        internal int ChainLength(int levels, int level) => MinContourLength == 0
            ? Math.Max(MinPoints, (8 << (levels - 1)) >> level)
            : Math.Max(2, (MinContourLength + (1 << level) - 1) >> level);
    }

    internal readonly record struct Candidate(double Score, double Scale, double Angle, int X, int Y);
    readonly record struct RefinedCandidate(double Score, double Scale, double Angle, double X, double Y);

    internal readonly record struct Timings(double Preprocess, double Search, double Refine, int Poses, int Features, int Candidates);

    internal static void WarmUp(int threads = 0)
    {
        _ = DirectionCodes.Value;
        _ = Weights(0); _ = Weights(1); _ = Weights(2);
        VendorWorkers.Shared.WarmUp(threads == 0 ? VendorWorkers.RecommendedThreads : threads);
    }

    // ---------------- 亮度与屏蔽 ----------------

    // 与 ShapeMatchPixels / ContourDefectProfiles 相同的 BT.601 亮度口径。
    internal static byte[] Luminance(byte[] bgra)
    {
        ArgumentNullException.ThrowIfNull(bgra);
        int count = bgra.Length / 4;
        var gray = new byte[count];
        for (int i = 0, p = 0; i < count; i++, p += 4)
        {
            int value = (int)(.114 * bgra[p] + .587 * bgra[p + 1] + .299 * bgra[p + 2] + .5);
            gray[i] = (byte)(value < 0 ? 0 : value > 255 ? 255 : value);
        }
        return gray;
    }

    // 屏蔽区（true=排除）。mask 是「排除」语义：只在选点时判定，从不在屏蔽区上取梯度；
    // 因此屏蔽边界不会自己产生边缘。灰度口径与原生 cvtColor(BGRA2GRAY) 一致（忽略 alpha），
    // 即「非零灰度 = 排除」，这样同一张屏蔽图在底层 0/1/2 与底层 3 上含义相同。
    internal static bool[]? Exclusion(byte[]? mask, int width, int height)
    {
        if (mask is null || mask.Length < width * height * 4) return null;
        var excluded = new bool[width * height];
        bool any = false;
        for (int i = 0, p = 0; i < excluded.Length; i++, p += 4)
        {
            int grey = (299 * mask[p + 2] + 587 * mask[p + 1] + 114 * mask[p] + 500) / 1000;
            if (grey == 0) continue;
            excluded[i] = true;
            any = true;
        }
        return any ? excluded : null;
    }

    // ---------------- 1. 梯度 ----------------

    static void Gradient(int[] source, int width, int height, out short[] gx, out short[] gy)
    {
        gx = new short[width * height];
        gy = new short[width * height];
        // reverse-v2 §11.2: [1 2 1] x [-1 0 1], followed by >>2.
        // The earlier Python sketch omitted the orthogonal smoothing and doubled
        // a raw central difference, over-learning high-frequency surface texture.
        for (int y = 1; y < height - 1; y++)
        {
            int row = y * width;
            int above = row - width, below = row + width;
            for (int x = 1; x < width - 1; x++)
            {
                gx[row + x] = (short)((source[above + x + 1] + 2 * source[row + x + 1] + source[below + x + 1]
                    - source[above + x - 1] - 2 * source[row + x - 1] - source[below + x - 1]) >> 2);
                gy[row + x] = (short)((source[below + x - 1] + 2 * source[below + x] + source[below + x + 1]
                    - source[above + x - 1] - 2 * source[above + x] - source[above + x + 1]) >> 2);
            }
        }
    }

    // ---------------- 2. 方向码 ----------------

    // The Sobel implementation produces gx/gy in [-255,255]. The reverse-v2
    // implementation uses the same bounded direction LUT instead of paying an
    // atan2 call for every scene pixel on every pyramid level.
    static readonly Lazy<byte[]> DirectionCodes = new(() =>
    {
        var codes = new byte[512 * 512];
        for (int y = -256; y < 256; y++) for (int x = -256; x < 256; x++)
        {
            double degrees = Math.Atan2(y, x) / Deg2Rad;
            int c = (int)Math.Round(-degrees / 2.0, MidpointRounding.ToEven) % CodeMax;
            if (c < 0) c += CodeMax;
            codes[(y + 256) * 512 + x + 256] = (byte)c;
        }
        return codes;
    });

    static void VoteCode(short[] gx, short[] gy, int threshold, out byte[] code, float[]? magnitude)
    {
        int n = gx.Length;
        code = new byte[n];
        var codes = DirectionCodes.Value;
        for (int i = 0; i < n; i++)
        {
            int x = gx[i], y = gy[i];
            float m = MathF.Sqrt(x * x + y * y);
            if (magnitude is not null) magnitude[i] = m;
            if (m < threshold) { code[i] = CodeNone; continue; }
            code[i] = codes[(y + 256) * 512 + x + 256];
        }
    }

    // Scene-only fusion: preserve Sobel and encoding arithmetic while avoiding
    // two materialised gradient planes. Learning still uses Gradient/VoteCode.
    static unsafe void SceneVoteCode(byte[] source, int width, int height, out byte[] code, float[]? magnitude)
    {
        code = new byte[width * height];
        SceneVoteCodeInto(source, width, height, code, magnitude);
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static unsafe void SceneVoteCodeInto(byte[] source, int width, int height, byte[] code, float[]? magnitude)
    {
        Array.Fill(code, (byte)CodeNone);
        if (magnitude is not null) Array.Clear(magnitude);
        var codes = DirectionCodes.Value;
        // Pyramid validates the complete byte image before entering this
        // interior-only loop. All nine Sobel samples stay within that image.
        fixed (byte* pixels = source, lookup = codes, output = code)
        fixed (float* strengths = magnitude)
        {
            for (int y = 1; y < height - 1; y++)
            {
                int row = y * width, above = row - width, below = row + width;
                int x = 1;
                if (Avx2.IsSupported)
                {
                    for (; x + 8 < width; x += 8)
                    {
                        // VPMOVZXBD reads exactly eight input bytes. All output
                        // lanes and their right neighbours lie inside this row.
                        var tl = Avx2.ConvertToVector256Int32(pixels + above + x - 1);
                        var tr = Avx2.ConvertToVector256Int32(pixels + above + x + 1);
                        var ml = Avx2.ConvertToVector256Int32(pixels + row + x - 1);
                        var mr = Avx2.ConvertToVector256Int32(pixels + row + x + 1);
                        var bl = Avx2.ConvertToVector256Int32(pixels + below + x - 1);
                        var br = Avx2.ConvertToVector256Int32(pixels + below + x + 1);
                        var tc = Avx2.ConvertToVector256Int32(pixels + above + x);
                        var bc = Avx2.ConvertToVector256Int32(pixels + below + x);
                        var gx = Avx2.ShiftRightArithmetic(Avx2.Subtract(
                            Avx2.Add(Avx2.Add(tr, Avx2.ShiftLeftLogical(mr, 1)), br),
                            Avx2.Add(Avx2.Add(tl, Avx2.ShiftLeftLogical(ml, 1)), bl)), 2);
                        var gy = Avx2.ShiftRightArithmetic(Avx2.Subtract(
                            Avx2.Add(Avx2.Add(bl, Avx2.ShiftLeftLogical(bc, 1)), br),
                            Avx2.Add(Avx2.Add(tl, Avx2.ShiftLeftLogical(tc, 1)), tr)), 2);
                        var squared = Avx2.Add(Avx2.MultiplyLow(gx, gx), Avx2.MultiplyLow(gy, gy));
                        var strength = Avx.Sqrt(Avx.ConvertToVector256Single(squared));
                        if (strengths != null) Avx.Store(strengths + row + x, strength);
                        var indices = Avx2.Add(Avx2.ShiftLeftLogical(Avx2.Add(gy, Vector256.Create(256)), 9),
                            Avx2.Add(gx, Vector256.Create(256)));
                        // Load an aligned word wholly within the 512x512-byte
                        // table, then select the addressed byte. Never gather
                        // four bytes at an arbitrary last-byte address.
                        var words = Avx2.GatherVector256((int*)lookup, Avx2.ShiftRightLogical(indices, 2), 4).AsUInt32();
                        var shifts = Avx2.ShiftLeftLogical(Avx2.And(indices, Vector256.Create(3)), 3).AsUInt32();
                        var directions = Avx2.And(Avx2.ShiftRightLogicalVariable(words, shifts), Vector256.Create(255u)).AsInt32();
                        var valid = Avx.CompareGreaterThanOrEqual(strength, Vector256.Create(1f)).AsInt32();
                        directions = Avx2.Or(Avx2.And(valid, directions), Avx2.AndNot(valid, Vector256.Create(CodeNone)));
                        var shorts = Sse2.PackSignedSaturate(directions.GetLower(), directions.GetUpper());
                        var bytes = Sse2.PackUnsignedSaturate(shorts, Vector128<short>.Zero);
                        Sse2.StoreScalar((ulong*)(output + row + x), bytes.AsUInt64());
                    }
                }
                for (; x < width - 1; x++)
                {
                    int gx = (short)((pixels[above + x + 1] + 2 * pixels[row + x + 1] + pixels[below + x + 1]
                        - pixels[above + x - 1] - 2 * pixels[row + x - 1] - pixels[below + x - 1]) >> 2);
                    int gy = (short)((pixels[below + x - 1] + 2 * pixels[below + x] + pixels[below + x + 1]
                        - pixels[above + x - 1] - 2 * pixels[above + x] - pixels[above + x + 1]) >> 2);
                    float m = MathF.Sqrt(gx * gx + gy * gy);
                    if (magnitude is not null) magnitude[row + x] = m;
                    if (m < 1) continue;
                    code[row + x] = codes[(gy + 256) * 512 + gx + 256];
                }
            }
        }
    }

    // 8 邻域拓扑码：0=平坦，1..8=方向，+10=强方向。只用于选点，不参与投票。
    static void TopoCode(short[] gx, short[] gy, int threshold, out byte[] topo, int weakThresholdPercent = 50)
    {
        int n = gx.Length;
        topo = new byte[n];
        int inner = threshold * weakThresholdPercent / 100;
        for (int i = 0; i < n; i++)
        {
            int ax = Math.Abs((int)gx[i]), ay = Math.Abs((int)gy[i]);
            int m = ax + ay;
            int d;
            if (ay * 2 < ax) d = gx[i] > 0 ? 1 : 5;
            else if (ax * 2 < ay) d = gy[i] > 0 ? 3 : 7;
            else if (ay <= ax) d = gy[i] > 0 ? 2 : 8;
            else d = gy[i] > 0 ? 4 : 6;
            if (m < inner) d = 0;
            else if (m >= threshold) d += 10;
            topo[i] = (byte)d;
        }
    }

    // ---------------- 3. 方向一致性权重表 ----------------

    static readonly byte[][] Tables = new byte[3][];
    static readonly object TableGate = new();

    internal static byte[] Weights(int polarity)
    {
        polarity = polarity is < 0 or > 2 ? 2 : polarity;
        var table = Tables[polarity];
        if (table is not null) return table;
        lock (TableGate)
        {
            table = Tables[polarity];
            if (table is not null) return table;
            table = new byte[TableStride * TableStride];
            for (int i = 0; i < CodeMax; i++)
            {
                for (int j = 0; j < CodeMax; j++)
                {
                    int d = Math.Abs(i - j);
                    if (d > CodeMax - d) d = CodeMax - d;
                    int d90 = Math.Abs(d - 90);
                    // reverse-v2 §10: k=2*binDistance, k<0x29 keeps 20 bins
                    // (40 physical degrees), then a zero gap. The Python
                    // approximation extended each lobe to 49 bins, awarding
                    // every random direction some credit in either-polarity
                    // mode (mean 55 instead of 36.22 over uniform directions).
                    int w0 = d <= 20 ? 100 - 2 * d : 0;
                    int w90 = d90 <= 20 ? 100 - 2 * d90 : 0;
                    int w = polarity switch { 0 => w0, 1 => w90, _ => Math.Max(w0, w90) };
                    table[i * TableStride + j] = (byte)w;
                }
            }
            Tables[polarity] = table;
            return table;
        }
    }

    // ---------------- 4. 降采样 ----------------

    // 2x2 块均值；与参考实现的 float32 mean + astype(int32) 一致（非负值下即向下截断）。
    static void Down2(int[] source, int width, int height, out int[] target, out int targetWidth, out int targetHeight)
    {
        targetWidth = width / 2;
        targetHeight = height / 2;
        if (targetWidth < 1 || targetHeight < 1)
        {
            target = source;
            targetWidth = width;
            targetHeight = height;
            return;
        }
        target = new int[targetWidth * targetHeight];
        for (int y = 0; y < targetHeight; y++)
        {
            int r0 = y * 2 * width, r1 = r0 + width, dst = y * targetWidth;
            for (int x = 0; x < targetWidth; x++)
            {
                int x0 = x * 2;
                target[dst + x] = (source[r0 + x0] + source[r0 + x0 + 1] + source[r1 + x0] + source[r1 + x0 + 1]) >> 2;
            }
        }
    }

    // ---------------- 5. 建模 ----------------

    static (double X, double Y, double Direction) LearnPoint(short[] gx, short[] gy, Scene magnitude, int x, int y)
    {
        double px = x, py = y;
        double direction = Math.Atan2(gy[y * magnitude.Width + x], gx[y * magnitude.Width + x]);
        double nx = Math.Cos(direction), ny = Math.Sin(direction);
        // §7.4 retains floating learning coordinates. Fit the normal magnitude
        // peak before rotating/quantising search points; an integer step's two
        // equal maxima represent the same physical half-pixel edge.
        for (int iteration = 0; iteration < 10; iteration++)
        {
            double a = Sample(magnitude, px - nx, py - ny), b = Sample(magnitude, px, py), c = Sample(magnitude, px + nx, py + ny);
            double curvature = 2 * b - a - c;
            if (!double.IsFinite(curvature) || curvature <= 1e-12) break;
            double delta = Math.Clamp(.5 * (c - a) / curvature, -.5, .5);
            px += delta * nx; py += delta * ny;
            if (Math.Abs(delta) < 1e-5) break;
        }
        return (px, py, (-direction / Deg2Rad + 360) % 360);
    }

    internal static Model Build(byte[] gray, int width, int height, bool[]? excluded, int levels, int threshold, int maxPoints,
        CancellationToken token, TrainingOptions? training = null)
    {
        training ??= new TrainingOptions(); training.Validate();
        return BuildSupport(gray, width, height, excluded, levels, threshold, maxPoints, token, training.Policy == 2, training);
    }

    static Model BuildSupport(byte[] gray, int width, int height, bool[]? excluded, int levels, int threshold, int maxPoints, CancellationToken token, bool connectedWeak, TrainingOptions? training = null)
    {
        training ??= new TrainingOptions(); training.Validate();
        ArgumentNullException.ThrowIfNull(gray);
        if (gray.Length < width * height) throw new InvalidOperationException("逆向投票底层模板像素不足。");
        if (width < MinSide || height < MinSide) throw new InvalidOperationException("逆向投票底层要求模板至少 8×8 像素。");
        levels = Math.Clamp(levels, 1, MaxLevels);
        threshold = Math.Clamp(threshold, 1, 255);
        maxPoints = Math.Clamp(maxPoints, MinPoints, 4096);

        var image = new int[width * height];
        for (int i = 0; i < image.Length; i++) image[i] = gray[i];
        int w = width, h = height;
        double centerX = (width - 1) * 0.5, centerY = (height - 1) * 0.5;
        var built = new List<Level>(levels);
        int total = 0;

        for (int level = 0; level < levels; level++)
        {
            token.ThrowIfCancellationRequested();
            if (level > 0)
            {
                Down2(image, w, h, out image, out w, out h);
                if (w < MinSide || h < MinSide) break;
            }
            Gradient(image, w, h, out var gx, out var gy);
            // Training support uses hysteresis: weak ridge pixels connect a
            // contour to a strong seed. Direction encoding must not discard
            // those weak pixels before connected support is established.
            // Scene vote generation and its threshold remain unchanged.
            VoteCode(gx, gy, connectedWeak ? 1 : threshold, out var code, null);
            TopoCode(gx, gy, threshold, out var topo, training.WeakThresholdPercent);

            var xs = new List<int>();
            var ys = new List<int>();
            var mag = new int[w * h];
            for (int i = 0; i < mag.Length; i++) mag[i] = gx[i] * gx[i] + gy[i] * gy[i];
            var learningMagnitude = new Scene { Width = w, Height = h, Magnitude = mag.Select(value => MathF.Sqrt(value)).ToArray() };
            int scaleFactor = 1 << level;
            for (int y = 1; y < h - 1; y++)
            {
                int row = y * w;
                for (int x = 1; x < w - 1; x++)
                {
                    int i = row + x;
                    if (connectedWeak ? topo[i] == 0 : topo[i] <= 10) continue;
                    if (code[i] >= CodeMax) continue;
                    // §11.3: retain one side of a gradient ridge, including a
                    // deterministic tie on a two-pixel step. Without NMS the
                    // budget learns texture flanks instead of edge centers.
                    int ax = Math.Abs((int)gx[i]), ay = Math.Abs((int)gy[i]);
                    int nx = ay * 2 < ax ? 1 : ax * 2 < ay ? 0 : 1;
                    int ny = ay * 2 < ax ? 0 : ax * 2 < ay ? 1 : Math.Sign(gx[i]) * Math.Sign(gy[i]);
                    int offset = nx + ny * w;
                    if (mag[i] <= mag[i - offset] || mag[i] < mag[i + offset]) continue;
                    if (excluded is not null)
                    {
                        // A reduced pixel represents the complete source block,
                        // not only its top-left sample.  Conservatively discard
                        // the point when any source pixel is excluded; otherwise
                        // a mask edge leaks into coarse levels and can vote for a
                        // feature that is absent from the learned model.
                        int sx0 = x * scaleFactor, sy0 = y * scaleFactor;
                        int sx1 = Math.Min(width, sx0 + scaleFactor), sy1 = Math.Min(height, sy0 + scaleFactor);
                        bool blocked = false;
                        for (int sy = sy0; sy < sy1 && !blocked; sy++)
                            for (int sx = sx0; sx < sx1; sx++)
                                if (excluded[sy * width + sx]) { blocked = true; break; }
                        if (blocked) continue;
                    }
                    xs.Add(x);
                    ys.Add(y);
                }
            }
            // §7.3/§8.3 learn connected edge support, rather than isolated strong
            // pixels. A few bright specks otherwise consume the point budget and
            // make the model describe changing surface texture instead of shape.
            var edgePixels = new bool[w * h];
            for (int k = 0; k < xs.Count; k++) edgePixels[ys[k] * w + xs[k]] = true;
            var stablePixels = new bool[w * h];
            var component = new List<int>();
            int minimumChain = training.ChainLength(levels, level);
            for (int k = 0; k < xs.Count; k++)
            {
                int seed = ys[k] * w + xs[k];
                if (!edgePixels[seed]) continue;
                component.Clear(); component.Add(seed); edgePixels[seed] = false;
                int strongCount = 0;
                for (int at = 0; at < component.Count; at++)
                {
                    int p = component[at], px = p % w, py = p / w;
                    if (topo[p] > 10) strongCount++;
                    for (int oy = -1; oy <= 1; oy++) for (int ox = -1; ox <= 1; ox++)
                    {
                        int xx = px + ox, yy = py + oy;
                        if ((uint)xx >= (uint)w || (uint)yy >= (uint)h) continue;
                        int neighbor = yy * w + xx;
                        if (!edgePixels[neighbor]) continue;
                        edgePixels[neighbor] = false; component.Add(neighbor);
                    }
                }
                // A connected weak contour needs sustained strong support,
                // not merely one seed. The configurable fraction defaults to
                // the historical quarter of strong pixels.
                if ((!connectedWeak || strongCount * 100L >= (long)component.Count * training.StrongSupportPercent) && component.Count >= minimumChain)
                    foreach (int p in component) stablePixels[p] = true;
            }
            for (int k = xs.Count - 1; k >= 0; k--)
                if (!stablePixels[ys[k] * w + xs[k]]) { xs.RemoveAt(k); ys.RemoveAt(k); }
            if (xs.Count < MinPoints) break;

            // 选点：A 族参考实现按扫描顺序等距抽样，厂商另有"冗余点剔除"一步（§26.1 第 5 项，语义为推断）。
            // 这里按强度降序抽取，并按“预算 / 模板面积”自适应最小间距：预算越大间距越小，
            // 但最低不小于 SuppressRadius，避免全部点叠在最强的那条边缘上堆成一片。
            int levelBudget = LevelBudget(maxPoints, levels, level);
            int spread = SuppressRadius;
            if (levelBudget > 0)
            {
                double ideal = Math.Sqrt((double)w * h / levelBudget) * 0.35;
                spread = Math.Clamp((int)Math.Round(ideal), SuppressRadius, 6);
            }
            var order = new int[xs.Count];
            for (int k = 0; k < order.Length; k++) order[k] = k;
            int[] ranked = order;
            int[] mags = mag;
            Array.Sort(ranked, (a, b) => mags[ys[b] * w + xs[b]].CompareTo(mags[ys[a] * w + xs[a]]));

            int take = Math.Min(levelBudget, xs.Count);
            var selected = new bool[w * h];
            var dx = new float[take];
            var dy = new float[take];
            var dir = new float[take];
            int n = 0;
            for (int k = 0; k < ranked.Length && n < take; k++)
            {
                int index = ranked[k];
                int x = xs[index], y = ys[index];
                if (selected[y * w + x]) continue;
                int c = code[y * w + x];
                if (c >= CodeMax) continue;
                for (int oy = -spread; oy <= spread; oy++)
                {
                    int sy2 = y + oy;
                    if (sy2 < 0 || sy2 >= h) continue;
                    for (int ox = -spread; ox <= spread; ox++)
                    {
                        if (ox * ox + oy * oy > spread * spread) continue;
                        int sx2 = x + ox;
                        if (sx2 >= 0 && sx2 < w) selected[sy2 * w + sx2] = true;
                    }
                }
                // 第 level 层的像素中心在原图上的位置是 (p<<level)+(2^level-1)/2；偏移统一折算到
                // 本层像素尺度，于是逐级下采样时 x*2 与原图坐标严格一致。参考实现用 w//2 取整，
                // 奇数宽高在跨层时会差 1px；这里用几何中心消除该偏差。
                var point = LearnPoint(gx, gy, learningMagnitude, x, y);
                double px = point.X * scaleFactor + scaleFactor * 0.5 - 0.5;
                double py = point.Y * scaleFactor + scaleFactor * 0.5 - 0.5;
                dx[n] = (float)((px - centerX) / scaleFactor);
                dy[n] = (float)((py - centerY) / scaleFactor);
                dir[n] = (float)point.Direction;
                n++;
            }
            if (n < MinPoints) break;
            Array.Resize(ref dx, n);
            Array.Resize(ref dy, n);
            Array.Resize(ref dir, n);
            var normalX = new double[n]; var normalY = new double[n];
            for (int k = 0; k < n; k++)
            {
                double radians = dir[k] * Deg2Rad;
                normalX[k] = Math.Cos(radians); normalY[k] = -Math.Sin(radians);
            }
            built.Add(new Level { Width = w, Height = h, Dx = dx, Dy = dy, Dir = dir, NormalX = normalX, NormalY = normalY, Count = n });
            total += n;
        }

        if (built.Count == 0)
            throw new NoTrainingSupportException();

        var model = new Model
        {
            Levels = built.ToArray(),
            Threshold = threshold,
            TemplateWidth = width,
            TemplateHeight = height,
            TotalPoints = total,
            RetainedBytes = total * 28L + width * height * 8L + 182 * 182 * 3L,
        };
        if (!connectedWeak && training.Policy == 0)
        {
            // Keep a model with substantial strong support unchanged. Weak
            // completion is reserved for the small strong-point models whose
            // finest support is below the required connected-chain length;
            // adding surface texture to an already supported object dilutes
            // its scoring denominator and can lose varying real photographs.
            bool incomplete = false;
            // The support needed to trigger completion is independent of the
            // user's chain filter. A shorter chain must not disable completion.
            int minimumFineSupport = Math.Max(MinPoints, 8 << (levels - 1));
            incomplete = model.Levels[0].Count < Math.Min(LevelBudget(maxPoints, levels, 0), minimumFineSupport);
            if (incomplete)
            {
                Model weak;
                try { weak = BuildSupport(gray, width, height, excluded, levels, threshold, maxPoints, token, true, training); }
                catch (NoTrainingSupportException)
                {
                    // Weak completion is optional. Its rejection must preserve
                    // the already accepted strong model and its exact points.
                    token.ThrowIfCancellationRequested();
                    return model;
                }
                var merged = new Level[model.Levels.Length];
                int mergedTotal = 0;
                for (int level = 0; level < merged.Length; level++)
                {
                    token.ThrowIfCancellationRequested();
                    var strong = model.Levels[level];
                    var extra = level < weak.Levels.Length ? weak.Levels[level] : strong;
                    int budget = LevelBudget(maxPoints, levels, level);
                    var indices = new List<int>();
                    for (int p = 0; p < extra.Count && strong.Count + indices.Count < budget; p++)
                    {
                        bool duplicate = false;
                        for (int q = 0; q < strong.Count; q++)
                        {
                            double dx = extra.Dx[p] - strong.Dx[q], dy = extra.Dy[p] - strong.Dy[q];
                            if (dx * dx + dy * dy <= SuppressRadius * SuppressRadius) { duplicate = true; break; }
                        }
                        if (!duplicate) indices.Add(p);
                    }
                    int count = strong.Count + indices.Count;
                    if (count == strong.Count) { merged[level] = strong; mergedTotal += count; continue; }
                    var dxs = new float[count]; var dys = new float[count]; var dirs = new float[count];
                    var nx = new double[count]; var ny = new double[count];
                    Array.Copy(strong.Dx, dxs, strong.Count); Array.Copy(strong.Dy, dys, strong.Count); Array.Copy(strong.Dir, dirs, strong.Count);
                    Array.Copy(strong.NormalX, nx, strong.Count); Array.Copy(strong.NormalY, ny, strong.Count);
                    for (int p = 0; p < indices.Count; p++)
                    {
                        int q = indices[p], target = strong.Count + p;
                        dxs[target] = extra.Dx[q]; dys[target] = extra.Dy[q]; dirs[target] = extra.Dir[q]; nx[target] = extra.NormalX[q]; ny[target] = extra.NormalY[q];
                    }
                    merged[level] = new Level { Width = strong.Width, Height = strong.Height, Count = count, Dx = dxs, Dy = dys, Dir = dirs, NormalX = nx, NormalY = ny };
                    mergedTotal += count;
                }
                model = new Model { Levels = merged, Threshold = threshold, TemplateWidth = width, TemplateHeight = height,
                    TotalPoints = mergedTotal, RetainedBytes = mergedTotal * 28L + width * height * 8L + 182 * 182 * 3L };
            }
        }
        return model;
    }

    // ---------------- 6. 打分 ----------------

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static int ScoreAt(Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy, int n, int x, int y)
    {
        int total = 0;
        var code = scene.Code;
        for (int k = 0; k < n; k++)
        {
            int xx = x + dx[k], yy = y + dy[k];
            if ((uint)xx >= (uint)scene.Width || (uint)yy >= (uint)scene.Height) continue;
            byte c = code[yy * scene.Width + xx];
            if (c < CodeMax) total += weights[wrows[k] + c];
        }
        return total;
    }

    // 整窗投票，调用方保证所有点都落在数组内（窗口已按实际点集范围收紧），因此是对 SIMD
    // 友好的规约：内层对每个点行做跨步累加。
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void Accumulate(Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy, int n,
        int startX, int startY, int stride, int columns, int rows, int[] accumulator)
    {
        Array.Clear(accumulator, 0, columns * rows);
        if (stride == 3 && scene.Responses is not null && ReferenceEquals(weights, scene.ResponseWeights))
        {
            bool validRows = true;
            for (int k = 0; k < n; k++)
                if (wrows[k] < 0 || wrows[k] >= CodeMax * TableStride || wrows[k] % TableStride != 0) { validRows = false; break; }
            if (validRows) { AccumulateResponse(scene, wrows, dx, dy, n, startX, startY, columns, rows, accumulator); return; }
        }
        if (stride == 3 && columns >= 8 && Avx2.IsSupported && Ssse3.IsSupported)
        {
            AccumulateStride3(scene, weights, wrows, dx, dy, n, startX, startY, columns, rows, accumulator);
            return;
        }
        var code = scene.Code;
        int codeWidth = scene.Width;
        for (int k = 0; k < n; k++)
        {
            int rowBase = (startY + dy[k]) * codeWidth + startX + dx[k];
            int weightBase = wrows[k];
            for (int gy = 0; gy < rows; gy++)
            {
                int source = rowBase + gy * stride * codeWidth;
                int destination = gy * columns;
                for (int gx = 0; gx < columns; gx++)
                {
                    byte c = code[source + gx * stride];
                    // Flat/sentinel columns 180/181 have zero weight. All scene
                    // codes come from VoteCode, so every lookup is in this row.
                    accumulator[destination + gx] += weights[weightBase + c];
                }
            }
        }
    }

    // Eight exact byte-table lookups for the fixed coarse stride. Loads stay
    // within each source row, and each 32-bit gather is proven within weights.
    // Discarding its high bytes leaves precisely the original byte lookup.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static unsafe void AccumulateStride3(Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy, int n,
        int startX, int startY, int columns, int rows, int[] accumulator)
    {
        var shuffle = Vector128.Create((byte)0, 3, 6, 9, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128);
        var lowByte = Vector256.Create(255);
        int width = scene.Width;
        var code = scene.Code;
        fixed (byte* codes = code, table = weights)
        fixed (int* sums = accumulator)
        {
            for (int k = 0; k < n; k++)
            {
                int sourceX = startX + dx[k], weightBase = wrows[k];
                int rowBase = (startY + dy[k]) * width + sourceX;
                // A code byte can be 0..255 in this generic helper. A gathered
                // word reads three additional bytes beyond that exact byte.
                int vectorColumns = weightBase >= 0 && (long)weightBase + 258 < weights.Length
                    ? Math.Min(columns - 7, (width - 28 - sourceX) / 3 + 1) : 0;
                if (sourceX > width - 28) vectorColumns = 0;
                for (int gy = 0; gy < rows; gy++)
                {
                    int source = rowBase + gy * 3 * width, destination = gy * columns, gx = 0;
                    for (; gx < vectorColumns; gx += 8)
                    {
                        byte* p = codes + source + gx * 3;
                        var a = Ssse3.Shuffle(Sse2.LoadVector128(p), shuffle);
                        var b = Ssse3.Shuffle(Sse2.LoadVector128(p + 12), shuffle);
                        var packed = Sse2.UnpackLow(a.AsInt32(), b.AsInt32()).AsByte();
                        var indices = Avx2.ConvertToVector256Int32(packed);
                        var votes = Avx2.And(Avx2.GatherVector256((int*)(table + weightBase), indices, 1), lowByte);
                        int* target = sums + destination + gx;
                        Avx.Store(target, Avx2.Add(Avx.LoadVector256(target), votes));
                    }
                    for (; gx < columns; gx++)
                        accumulator[destination + gx] += weights[weightBase + code[source + gx * 3]];
                }
            }
        }
    }

    // Per-call coarse response planes: the current either-polarity table has
    // equal rows90 apart. Admission proves that symmetry from actual bytes.
    // Each frame overwrites every plane before publishing its scene reference.
    // A conservative count of actual stride3 visits, after feature extents
    // shrink the searchable window. Every rotated/rounded feature lies inside
    // this radius. It only chooses between two exact accumulation paths.
    static bool AmortizesCoarseResponses(Scene scene, Level level, List<(double Scale, double Angle)> poses)
    {
        if (scene.Width < 1 || scene.Height < 1 || poses.Count < 32 || level.Count < 1) return false;
        long area = ((scene.Width + 2L) / 3) * ((scene.Height + 2L) / 3) * 9;
        if (area < 1 || area > 12 * 1024 * 1024 / 90) return false;
        double radiusSquared = 0;
        for (int k = 0; k < level.Count; k++)
            radiusSquared = Math.Max(radiusSquared, (double)level.Dx[k] * level.Dx[k] + (double)level.Dy[k] * level.Dy[k]);
        double radius = Math.Sqrt(radiusSquared);
        if (!double.IsFinite(radius)) return false;
        long visits = 0, required = area * 90 * 2;
        foreach (var pose in poses)
        {
            double roundedRadius = Math.Ceiling(radius * Math.Abs(pose.Scale) + .5);
            if (!double.IsFinite(roundedRadius) || roundedRadius >= Math.Min(scene.Width, scene.Height) / 2.0) continue;
            long inset = (long)roundedRadius;
            long columns = (scene.Width - 1L - 2 * inset) / 3 + 1;
            long rows = (scene.Height - 1L - 2 * inset) / 3 + 1;
            visits += columns * rows * level.Count;
            if (visits >= required) return true;
        }
        return false;
    }

    static unsafe void BuildCoarseResponses(Scene scene, byte[] weights, int poseCount,
        VendorWorkers.Lease? team, CancellationToken token)
    {
        scene.Responses = null; scene.ResponseWeights = null;
        token.ThrowIfCancellationRequested();
        if (scene.Width < 1 || scene.Height < 1) return;
        long pixelCount = (long)scene.Width * scene.Height;
        int gw = (int)((scene.Width + 2L) / 3), gh = (int)((scene.Height + 2L) / 3);
        long area64 = (long)gw * gh * 9;
        if (team is null || poseCount < 32 || area64 < 1 || area64 * 90 > 12 * 1024 * 1024
            || pixelCount < 1 || pixelCount > scene.Code.Length || weights.Length < CodeMax * TableStride) return;
        int area = (int)area64;
        if (scene.Code.AsSpan(0, (int)pixelCount).IndexOfAnyExceptInRange((byte)0, (byte)CodeNone) >= 0) return;
        for (int row = 0; row < 90; row++)
            if (!weights.AsSpan(row * TableStride, TableStride).SequenceEqual(weights.AsSpan((row + 90) * TableStride, TableStride))) return;
        var responses = team.TryResponseBuffer(area * 90);
        if (responses is null) return;
        team.Run(90, (direction, _) =>
        {
            token.ThrowIfCancellationRequested();
            int weightBase = direction * TableStride, outputBase = direction * area;
            fixed (byte* codes = scene.Code, table = weights, target = responses)
            {
                var shuffle = Vector128.Create((byte)0, 3, 6, 9, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128);
                for (int py = 0; py < 3; py++) for (int px = 0; px < 3; px++)
                {
                    int plane = outputBase + (py * 3 + px) * gw * gh;
                    int columns = Math.Max(0, (scene.Width - px + 2) / 3);
                    int rows = Math.Max(0, (scene.Height - py + 2) / 3);
                    int vectorColumns = Avx2.IsSupported && Ssse3.IsSupported
                        ? Math.Min(columns - 7, (scene.Width - 28 - px) / 3 + 1) : 0;
                    if (px > scene.Width - 28) vectorColumns = 0;
                    for (int y = 0; y < rows; y++)
                    {
                        int src = (py + y * 3) * scene.Width + px, dst = plane + y * gw, x = 0;
                        for (; x < vectorColumns; x += 8)
                        {
                            byte* p = codes + src + x * 3;
                            var a = Ssse3.Shuffle(Sse2.LoadVector128(p), shuffle);
                            var b = Ssse3.Shuffle(Sse2.LoadVector128(p + 12), shuffle);
                            var indices = Avx2.ConvertToVector256Int32(Sse2.UnpackLow(a.AsInt32(), b.AsInt32()).AsByte());
                            var values = Avx2.And(Avx2.GatherVector256((int*)(table + weightBase), indices, 1), Vector256.Create(255));
                            var shorts = Sse2.PackSignedSaturate(values.GetLower(), values.GetUpper());
                            var bytes = Sse2.PackUnsignedSaturate(shorts, Vector128<short>.Zero);
                            Sse2.StoreScalar((ulong*)(target + dst + x), bytes.AsUInt64());
                        }
                        for (; x < columns; x++) target[dst + x] = table[weightBase + codes[src + x * 3]];
                        for (; x < gw; x++) target[dst + x] = 0;
                    }
                    for (int at = rows * gw; at < gh * gw; at++) target[plane + at] = 0;
                }
            }
        }, token);
        token.ThrowIfCancellationRequested();
        scene.ResponseWeights = weights; scene.Responses = responses;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static unsafe void AccumulateResponse(Scene scene, int[] wrows, int[] dx, int[] dy, int n,
        int startX, int startY, int columns, int rows, int[] accumulator)
    {
        int gridWidth = (scene.Width + 2) / 3, gridHeight = (scene.Height + 2) / 3;
        int gridCells = gridWidth * gridHeight, area = gridCells * 9;
        fixed (byte* response = scene.Responses)
        fixed (int* sums = accumulator)
        {
            for (int k = 0; k < n; k++)
            {
                int x = startX + dx[k], y = startY + dy[k];
                int rowBase = (wrows[k] / TableStride % 90) * area
                    + (y % 3 * 3 + x % 3) * gridCells + y / 3 * gridWidth + x / 3;
                for (int gy = 0; gy < rows; gy++)
                {
                    int src = rowBase + gy * gridWidth, dst = gy * columns, gx = 0;
                    if (Avx2.IsSupported)
                        for (; gx <= columns - 8; gx += 8)
                        {
                            var votes = Avx2.ConvertToVector256Int32(response + src + gx);
                            int* target = sums + dst + gx;
                            Avx.Store(target, Avx2.Add(Avx.LoadVector256(target), votes));
                        }
                    for (; gx < columns; gx++) accumulator[dst + gx] += response[src + gx];
                }
            }
        }
    }

    // ---------------- 7. 位姿 ----------------

    static void MakeRot(Level level, double scale, double angle, out int[] wrows, out int[] dx, out int[] dy)
    {
        int n = level.Count;
        wrows = new int[n];
        dx = new int[n];
        dy = new int[n];
        FillRot(level, scale, angle, wrows, dx, dy);
    }

    // Scratch belongs to one scan or one parallel pose worker. Every active
    // entry is overwritten; no transformed state survives across calls.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void FillRot(Level level, double scale, double angle, int[] wrows, int[] dx, int[] dy)
    {
        int n = level.Count;
        double radians = angle * Deg2Rad, c = Math.Cos(radians), s = Math.Sin(radians);
        for (int k = 0; k < n; k++)
        {
            double rx = (level.Dx[k] * c - level.Dy[k] * s) * scale;
            double ry = (level.Dx[k] * s + level.Dy[k] * c) * scale;
            dx[k] = (int)Math.Round(rx, MidpointRounding.ToEven);
            dy[k] = (int)Math.Round(ry, MidpointRounding.ToEven);
            // 方向码的定义带负号：code = round(-atan2(gy,gx)/2)，Dir 已按该口径存成 code*2。
            // 图像正向旋转 angle 时梯度方向同向旋转，码值因此减少 angle/2，查询行必须取 Dir-angle。
            // 写成 Dir+angle 会把旋转目标的方向一致性平均压低约 10 个百分点（13° 实测 66.6% → 75.9%）。
            double direction = (level.Dir[k] - angle) % 360.0;
            if (direction < 0) direction += 360.0;
            wrows[k] = ((int)(direction * 0.5) % CodeMax) * TableStride;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static (int MinX, int MaxX, int MinY, int MaxY) Bounds(int[] dx, int[] dy, int n)
    {
        int minX = 0, maxX = 0, minY = 0, maxY = 0;
        for (int k = 0; k < n; k++)
        {
            if (dx[k] < minX) minX = dx[k];
            if (dx[k] > maxX) maxX = dx[k];
            if (dy[k] < minY) minY = dy[k];
            if (dy[k] > maxY) maxY = dy[k];
        }
        return (minX, maxX, minY, maxY);
    }

    // ---------------- 8. 场景金字塔 ----------------

    internal sealed class Scene
    {
        internal int Width, Height;
        internal byte[] Code = [];
        internal float[]? Magnitude;
        internal byte[]? Responses, ResponseWeights;
    }

    // Scene gray is already byte-valued. Keep it borrowed only for this call;
    // each reduced image and output map is independently owned. Integer
    // promotion in Sobel and averaging preserves the previous 0..255 math.
    static unsafe void DownScene2(byte[] source, int width, int height, out byte[] target, out int targetWidth, out int targetHeight)
    {
        targetWidth = width / 2; targetHeight = height / 2;
        if (targetWidth < 1 || targetHeight < 1)
        {
            target = source; targetWidth = width; targetHeight = height; return;
        }
        target = new byte[targetWidth * targetHeight];
        DownSceneInto(source, width, target, targetWidth, targetHeight);
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static unsafe void DownSceneInto(byte[] source, int width, byte[] target, int targetWidth, int targetHeight)
    {
        fixed (byte* pixels = source, reduced = target)
        {
            for (int y = 0; y < targetHeight; y++)
            {
                int r0 = y * 2 * width, r1 = r0 + width, dst = y * targetWidth;
                for (int x = 0; x < targetWidth; x++)
                {
                    int x0 = x * 2;
                    reduced[dst + x] = (byte)((pixels[r0 + x0] + pixels[r0 + x0 + 1] + pixels[r1 + x0] + pixels[r1 + x0 + 1]) >> 2);
                }
            }
        }
    }

    static Scene[] Pyramid(byte[] image, int width, int height, int threshold, int depth, CancellationToken token)
        => PyramidInto(image, width, height, threshold, depth, token, null);

    static Scene[] PyramidInto(byte[] image, int width, int height, int threshold, int depth, CancellationToken token, VendorWorkers.Lease? team)
    {
        if (width < 1 || height < 1 || (long)width * height > image.Length)
            throw new InvalidOperationException("投票场景尺寸与灰度像素不一致。");
        var scenes = new Scene[depth + 1];
        int w = width, h = height;
        for (int level = 0; level <= depth; level++)
        {
            token.ThrowIfCancellationRequested();
            if (level > 0)
            {
                int nw = w / 2, nh = h / 2;
                var reduced = team is null ? new byte[nw * nh] : team.Buffer<byte>(level, nw * nh, 1);
                DownSceneInto(image, w, reduced, nw, nh);
                image = reduced; w = nw; h = nh;
                if (w < MinSide || h < MinSide)
                {
                    Array.Resize(ref scenes, level);
                    return scenes;
                }
            }
            var magnitude = level == 0 ? (team is null ? new float[w * h] : team.Buffer<float>(16, w * h, 4)) : null;
            // §11.5: the scene lookup maps every nonzero gradient. EdgeLow is
            // a learning/contour-selection threshold, not a scene contrast gate.
            // Applying it here erased dim versions of otherwise identical edges.
            var code = team is null ? new byte[w * h] : team.Buffer<byte>(8 + level, w * h, 1);
            SceneVoteCodeInto(image, w, h, code, magnitude);
            scenes[level] = new Scene { Width = w, Height = h, Code = code, Magnitude = magnitude };
        }
        return scenes;
    }

    // ---------------- 9. 候选与位姿爬山 ----------------

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static (int Score, int X, int Y) LocalSearch(Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy, int n,
        int x0, int y0, int radius, int minX, int maxX, int minY, int maxY)
    {
        int startX = Math.Max(minX, x0 - radius), endX = Math.Min(maxX, x0 + radius);
        int startY = Math.Max(minY, y0 - radius), endY = Math.Min(maxY, y0 + radius);
        if (endX < startX || endY < startY) return (-1, x0, y0);
        var bounds = Bounds(dx, dy, n);
        if (n is >= 0 and <= 4096 && scene.Width > 0 && scene.Height > 0
            && (long)scene.Width * scene.Height <= scene.Code.Length
            && (long)startX + bounds.MinX >= 0 && (long)endX + bounds.MaxX < scene.Width
            && (long)startY + bounds.MinY >= 0 && (long)endY + bounds.MaxY < scene.Height)
            return LocalSearchInside(scene, weights, wrows, dx, dy, n, startX, endX, startY, endY);
        int best = -1, bx = x0, by = y0;
        for (int y = startY; y <= endY; y++)
        {
            for (int x = startX; x <= endX; x++)
            {
                int score = ScoreAt(scene, weights, wrows, dx, dy, n, x, y);
                if (score > best) { best = score; bx = x; by = y; }
            }
        }
        return (best, bx, by);
    }

    // The complete window and all feature extents have been checked above.
    // Build each row-major feature offset once, then keep the same integer
    // scoring and first Y/X tie order at every position in that window.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static unsafe (int Score, int X, int Y) LocalSearchInside(Scene scene, byte[] weights, int[] wrows,
        int[] dx, int[] dy, int n, int startX, int endX, int startY, int endY)
    {
        Span<int> offsets = stackalloc int[n];
        for (int k = 0; k < n; k++) offsets[k] = dy[k] * scene.Width + dx[k];
        bool vector = endX - startX >= 3 && Avx2.IsSupported && Sse41.IsSupported;
        if (vector)
            for (int k = 0; k < n; k++)
                if (wrows[k] < 0 || (long)wrows[k] + 258 >= weights.Length) { vector = false; break; }
        int best = -1, bx = startX, by = startY;
        fixed (byte* code = scene.Code)
        fixed (byte* table = weights)
        {
            for (int y = startY; y <= endY; y++)
            {
                int center = y * scene.Width + startX;
                int x = startX;
                if (vector)
                {
                    for (; x + 3 <= endX; x += 4, center += 4)
                    {
                        var total = Vector128<int>.Zero;
                        for (int k = 0; k < n; k++)
                        {
                            uint four = Unsafe.ReadUnaligned<uint>(code + center + offsets[k]);
                            var indices = Sse41.ConvertToVector128Int32(Vector128.CreateScalar(four).AsByte());
                            var gathered = Avx2.GatherVector128((int*)(table + wrows[k]), indices, 1);
                            var votes = Sse2.And(gathered, Vector128.Create(255));
                            votes = Sse2.And(votes, Sse2.CompareGreaterThan(Vector128.Create(CodeMax), indices));
                            total = Sse2.Add(total, votes);
                        }
                        for (int lane = 0; lane < 4; lane++)
                        {
                            int score = total.GetElement(lane);
                            if (score > best) { best = score; bx = x + lane; by = y; }
                        }
                    }
                }
                for (; x <= endX; x++, center++)
                {
                    int total = 0;
                    for (int k = 0; k < n; k++)
                    {
                        byte c = code[center + offsets[k]];
                        if (c < CodeMax) total += weights[wrows[k] + c];
                    }
                    if (total > best) { best = total; bx = x; by = y; }
                }
            }
        }
        return (best, bx, by);
    }

    // Complete exact scores shared only by overlapping local windows of this pose.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static unsafe (int Score, int X, int Y) LocalSearchDense(Scene scene, byte[] weights, int[] wrows,
        int[] dx, int[] dy, int n, int x0, int y0, int radius, int minX, int maxX, int minY, int maxY,
        Span<int> scores, int originX, int originY, int columns)
    {
        int startX = Math.Max(minX, x0 - radius), endX = Math.Min(maxX, x0 + radius);
        int startY = Math.Max(minY, y0 - radius), endY = Math.Min(maxY, y0 + radius);
        if (endX < startX || endY < startY) return (-1, x0, y0);
        var bounds = Bounds(dx, dy, n);
        bool inside = scene.Width > 0 && scene.Height > 0
            && (long)scene.Width * scene.Height <= scene.Code.Length
            && (long)startX + bounds.MinX >= 0 && (long)endX + bounds.MaxX < scene.Width
            && (long)startY + bounds.MinY >= 0 && (long)endY + bounds.MaxY < scene.Height;
        Span<int> offsets = stackalloc int[n];
        if (inside) for (int k = 0; k < n; k++) offsets[k] = dy[k] * scene.Width + dx[k];
        int best = -1, bx = x0, by = y0;
        fixed (byte* code = scene.Code)
        {
            for (int y = startY; y <= endY; y++)
            {
                int center = y * scene.Width + startX;
                int slot = (y - originY) * columns + startX - originX;
                for (int x = startX; x <= endX; x++, center++, slot++)
                {
                    int total = scores[slot];
                    if (total < 0)
                    {
                        if (inside)
                        {
                            total = 0;
                            for (int k = 0; k < n; k++)
                            {
                                byte c = code[center + offsets[k]];
                                if (c < CodeMax) total += weights[wrows[k] + c];
                            }
                        }
                        else total = ScoreAt(scene, weights, wrows, dx, dy, n, x, y);
                        scores[slot] = total;
                    }
                    if (total > best) { best = total; bx = x; by = y; }
                }
            }
        }
        return (best, bx, by);
    }

    static int CompareHits((int Score, int X, int Y) a, (int Score, int X, int Y) b)
    {
        int byScore = b.Score.CompareTo(a.Score);
        if (byScore != 0) return byScore;
        int byY = a.Y.CompareTo(b.Y);
        return byY != 0 ? byY : a.X.CompareTo(b.X);
    }

    internal static (int Score, int X, int Y)[] SelectTopCandidates(int[] scores, int columns, int rows,
        int startX, int startY, int stride, int gate, int limit, int maximumScore = -1) =>
        SelectTopCandidatesScratch(scores, columns, rows, startX, startY, stride, gate, limit, maximumScore, []).ToArray();

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static ReadOnlySpan<(int Score, int X, int Y)> SelectTopCandidatesScratch(int[] scores, int columns, int rows,
        int startX, int startY, int stride, int gate, int limit, int maximumScore,
        Span<(int Score, int X, int Y)> scratch)
    {
        // TopK used to sort every grid position, then inspect only this prefix.
        // A worst-first heap retains that exact prefix (including zero-score
        // fallback seeds) in O(limit) storage, with identical score/Y/X ties.
        limit = Math.Max(1, limit);
        // A bounded integer histogram finds the same cutoff without maintaining
        // a heap at every cell. The second scan keeps earliest row-major ties;
        // only that exact prefix is sorted. Small/sparse or out-of-range inputs
        // retain the generic heap below. No pose, feature, gate or seed is pruned.
        int cells = columns * rows;
        if (stride >= 0 && maximumScore >= 0 && maximumScore <= 409600
            && ((cells >= 1024 && maximumScore <= 2L * cells)
                || (cells >= 128 && maximumScore <= 4095 && maximumScore <= 8L * cells)))
        {
            Span<int> counts = maximumScore <= 4095 ? stackalloc int[maximumScore + 1] : new int[maximumScore + 1];
            counts.Clear();
            int eligible = 0;
            bool bounded = true;
            for (int i = 0; i < cells; i++)
            {
                int score = scores[i];
                if (score < gate) continue;
                if ((uint)score > (uint)maximumScore) { bounded = false; break; }
                counts[score]++; eligible++;
            }
            if (bounded)
            {
                int kept = Math.Min(limit, eligible), cutoff = maximumScore, above = 0;
                if (kept == 0) return [];
                while (cutoff > 0 && above + counts[cutoff] < kept) { above += counts[cutoff]; cutoff--; }
                int tied = kept - above, prefix = 0;
                // The existing exact histogram supplies the final descending
                // score segments. Scan grid cells in original row-major order
                // and append each equal score to its segment. This preserves
                // the same selected prefix and Y/X ties without a key sort.
                for (int score = maximumScore; score > cutoff; score--)
                {
                    int frequency = counts[score];
                    counts[score] = prefix;
                    prefix += frequency;
                }
                counts[cutoff] = above;
                Span<(int Score, int X, int Y)> selected = scratch.Length >= kept ? scratch[..kept] : new (int, int, int)[kept];
                for (int i = 0; i < cells; i++)
                {
                    int score = scores[i];
                    if (score < gate || score < cutoff || (score == cutoff && tied-- <= 0)) continue;
                    selected[counts[score]++] = (score, startX + i % columns * stride, startY + i / columns * stride);
                }
                return selected;
            }
        }

        // Pack score and reverse Y/X order into a signed key. The production
        // stride is positive; a negative helper stride reverses row-major order.
        // One comparison preserves the same score/Y/X ties without tuple dispatch.
        Span<long> heap = limit <= 1024 ? stackalloc long[limit] : new long[limit];
        int count = 0;
        for (int row = 0; row < rows; row++)
        {
            int offset = row * columns;
            for (int column = 0; column < columns; column++)
            {
                int score = scores[offset + column];
                if (score < gate) continue;
                int order = stride < 0 ? cells - 1 - offset - column : offset + column;
                long candidate = ((long)score << 32) | (uint.MaxValue - (uint)order);
                if (count < limit)
                {
                    int child = count++;
                    heap[child] = candidate;
                    while (child > 0)
                    {
                        int parent = (child - 1) >> 1;
                        if (heap[child] >= heap[parent]) break;
                        (heap[child], heap[parent]) = (heap[parent], heap[child]);
                        child = parent;
                    }
                    continue;
                }
                if (candidate <= heap[0]) continue;
                heap[0] = candidate;
                int current = 0;
                while (true)
                {
                    int left = current * 2 + 1;
                    if (left >= count) break;
                    int right = left + 1;
                    int worse = right < count && heap[right] < heap[left] ? right : left;
                    if (heap[current] <= heap[worse]) break;
                    (heap[current], heap[worse]) = (heap[worse], heap[current]);
                    current = worse;
                }
            }
        }
        heap[..count].Sort();
        Span<(int Score, int X, int Y)> output = scratch.Length >= count ? scratch[..count] : new (int, int, int)[count];
        for (int i = 0; i < count; i++)
        {
            long entry = heap[count - 1 - i];
            int order = (int)(uint.MaxValue - (uint)entry);
            int offset = stride < 0 ? cells - 1 - order : order;
            output[i] = ((int)(entry >> 32), startX + offset % columns * stride, startY + offset / columns * stride);
        }
        return output;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static List<(int Score, int X, int Y)> TopK(Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy, int n,
        int windowX0, int windowX1, int windowY0, int windowY1, int stride, int k, int gate,
        int positionMinX, int positionMaxX, int positionMinY, int positionMaxY, int[] accumulator, bool reuseScores = false)
    {
        var (minX, maxX, minY, maxY) = Bounds(dx, dy, n);
        int startX = Math.Max(windowX0, -minX), endX = Math.Min(windowX1, scene.Width - 1 - maxX);
        int startY = Math.Max(windowY0, -minY), endY = Math.Min(windowY1, scene.Height - 1 - maxY);
        if (endX < startX || endY < startY) return [];
        int columns = (endX - startX) / stride + 1, rows = (endY - startY) / stride + 1;
        if (!reuseScores) Accumulate(scene, weights, wrows, dx, dy, n, startX, startY, stride, columns, rows, accumulator);

        int limit = Math.Max(k * 8, 32);
        // This prefix is consumed before TopK returns. Bound the stack use;
        // large internal callers retain the same independent heap fallback.
        Span<(int Score, int X, int Y)> prefix = limit <= 512 ? stackalloc (int, int, int)[limit] : [];
        var hits = SelectTopCandidatesScratch(accumulator, columns, rows, startX, startY, stride, gate, limit, n * 100, prefix);
        if (hits.Length == 0) return [];

        long localX0 = Math.Max((long)positionMinX, (long)startX - 2);
        long localX1 = Math.Min((long)positionMaxX, (long)startX + (columns - 1L) * stride + 2);
        long localY0 = Math.Max((long)positionMinY, (long)startY - 2);
        long localY1 = Math.Min((long)positionMaxY, (long)startY + (rows - 1L) * stride + 2);
        long localWidth = localX1 - localX0 + 1, localHeight = localY1 - localY0 + 1;
        bool useDense = n is >= 0 and <= 4096 && hits.Length >= 4 && stride > 0
            && localWidth > 0 && localWidth <= 4096 && localHeight > 0 && localHeight <= 4096
            && localWidth * localHeight <= 4096
            && startX > int.MinValue + 2 && endX < int.MaxValue - 2
            && startY > int.MinValue + 2 && endY < int.MaxValue - 2;
        if (useDense)
            return RefineTopKDense(scene, weights, wrows, dx, dy, n, hits, k,
                positionMinX, positionMaxX, positionMinY, positionMaxY,
                (int)localX0, (int)localY0, (int)localWidth, (int)localHeight);
        // Bounded scratch and native contract retain the same ordered local scans.
        if(k is >=1 and <=512 && hits.Length<=512)
        {
            Span<int> nativeResults=stackalloc int[3*Math.Min(k,hits.Length)];
            int nativeCount=TryNativeLocal(scene,weights,wrows,dx,dy,n,hits,k,
                positionMinX,positionMaxX,positionMinY,positionMaxY,nativeResults);
            if(nativeCount>=0)
            {
                var nativeOutput=new List<(int Score,int X,int Y)>(nativeCount);
                for(int j=0;j<nativeCount;j++)
                    nativeOutput.Add((nativeResults[j*3],nativeResults[j*3+1],nativeResults[j*3+2]));
                SortPoseCandidates(nativeOutput);
                return nativeOutput;
            }
        }
        var output = new List<(int Score, int X, int Y)>(k);
        for (int i = 0; i < hits.Length; i++)
        {
            var (score, x, y) = LocalSearch(scene, weights, wrows, dx, dy, n, hits[i].X, hits[i].Y, 2,
                positionMinX, positionMaxX, positionMinY, positionMaxY);
            bool duplicate = false;
            foreach (var kept in output)
                if (Math.Abs(x - kept.X) <= 2 && Math.Abs(y - kept.Y) <= 2) { duplicate = true; break; }
            if (!duplicate) output.Add((score, x, y));
            if (output.Count >= k) break;
        }
        SortPoseCandidates(output);
        return output;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static List<(int Score, int X, int Y)> RefineTopKDense(Scene scene, byte[] weights, int[] wrows, int[] dx, int[] dy,
        int n, ReadOnlySpan<(int Score, int X, int Y)> hits, int k, int minX, int maxX, int minY, int maxY,
        int originX, int originY, int columns, int rows)
    {
        Span<int> localScores = stackalloc int[columns * rows];
        localScores.Fill(-1);
        var output = new List<(int Score, int X, int Y)>(k);
        for (int i = 0; i < hits.Length; i++)
        {
            var (score, x, y) = LocalSearchDense(scene, weights, wrows, dx, dy, n, hits[i].X, hits[i].Y, 2,
                minX, maxX, minY, maxY, localScores, originX, originY, columns);
            bool duplicate = false;
            foreach (var kept in output)
                if (Math.Abs(x - kept.X) <= 2 && Math.Abs(y - kept.Y) <= 2) { duplicate = true; break; }
            if (!duplicate) output.Add((score, x, y));
            if (output.Count >= k) break;
        }
        SortPoseCandidates(output);
        return output;
    }

    static int NativeLocalAvailable=1;
    static unsafe int TryNativeLocal(Scene scene,byte[] weights,int[] wrows,int[] dx,int[] dy,int n,
        ReadOnlySpan<(int Score,int X,int Y)> hits,int wanted,int minx,int maxx,int miny,int maxy,Span<int> results)
    {
        if(Volatile.Read(ref NativeLocalAvailable)==0 || n is <1 or >4096 || wanted is <1 or >512
            ||hits.Length is <1 or >512 || dx.Length<n || dy.Length<n || wrows.Length<n
            || results.Length<(long)Math.Min(wanted,hits.Length)*3
            || scene.Width<1 || scene.Height<1 || (long)scene.Width*scene.Height>scene.Code.Length)return -1;
        Span<int> xs=stackalloc int[hits.Length],ys=stackalloc int[hits.Length];
        for(int i=0;i<hits.Length;i++){xs[i]=hits[i].X;ys[i]=hits[i].Y;}
        try
        {
            fixed(byte* code=scene.Code,table=weights)
            fixed(int* wr=wrows,px=dx,py=dy,hx=xs,hy=ys,outp=results)
                return Native.VendorLocalTopKV1(code,scene.Code.Length,scene.Width,scene.Height,table,weights.Length,
                    wr,px,py,n,hx,hy,hits.Length,wanted,minx,maxx,miny,maxy,outp,results.Length);
        }
        catch(DllNotFoundException){Volatile.Write(ref NativeLocalAvailable,0);return -1;}
        catch(EntryPointNotFoundException){Volatile.Write(ref NativeLocalAvailable,0);return -1;}
        catch(BadImageFormatException){Volatile.Write(ref NativeLocalAvailable,0);return -1;}
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static (int Score, double Scale, double Angle, int X, int Y) CoarseScan(Scene scene, byte[] weights, Level level,
        double scale, double angle, int x, int y, int best, double scaleStep, double angleStep, int rounds,
        double minScale, double maxScale, double minAngle, double maxAngle,
        int positionMinX, int positionMaxX, int positionMinY, int positionMaxY)
    {
        int n = level.Count;
        int currentBest = best;
        var rw = new int[n];
        var rdx = new int[n];
        var rdy = new int[n];

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        bool Sweep(double candidateScale, double candidateAngle)
        {
            FillRot(level, candidateScale, candidateAngle, rw, rdx, rdy);
            var (found, fx, fy) = LocalSearch(scene, weights, rw, rdx, rdy, n, x, y, 1,
                positionMinX, positionMaxX, positionMinY, positionMaxY);
            if (found > currentBest) { currentBest = found; x = fx; y = fy; return true; }
            return false;
        }

        for (int round = 0; round < rounds; round++)
        {
            bool improved = Sweep(scale, angle);
            for (int di = -1; di <= 1; di++)
            {
                for (int dj = -1; dj <= 1; dj++)
                {
                    if (di == 0 && dj == 0) continue;
                    double candidateScale = Math.Clamp(scale + di * scaleStep, minScale, maxScale);
                    double candidateAngle = Math.Clamp(angle + dj * angleStep, minAngle, maxAngle);
                    if (candidateScale <= 1e-6 || (Math.Abs(candidateScale - scale) <= 1e-12 && Math.Abs(candidateAngle - angle) <= 1e-12)) continue;
                    if (Sweep(candidateScale, candidateAngle))
                    {
                        scale = candidateScale;
                        angle = candidateAngle;
                        improved = true;
                    }
                }
            }
            if (!improved) break;
            // 每轮不动就停；有进步则步长减半，让下降收敛到亚像素/亚度级，
            // 否则最终精度被初始步长（最大 5.625°）卡住，旋转误差会被尺度误差吸收。
            scaleStep *= .5;
            angleStep *= .5;
        }
        return (currentBest, scale, angle, x, y);
    }

    static double ClampAngleNear(double angle, double reference, double min, double max)
    {
        // Refine emits [0,360), while the public search interval is normally
        // [-180,180].  Select an equivalent representative that is actually
        // inside the interval before clamping; otherwise 181° becomes 180°
        // instead of the equivalent -179° and creates a one-degree seam bias.
        double best = double.NaN, distance = double.PositiveInfinity;
        for (int turn = -2; turn <= 2; turn++)
        {
            double candidate = angle + 360 * turn;
            if (candidate < min - 1e-12 || candidate > max + 1e-12) continue;
            double d = Math.Abs(candidate - reference);
            if (d < distance) { best = candidate; distance = d; }
        }
        if (double.IsFinite(best)) return Math.Clamp(best, min, max);
        if (!double.IsFinite(angle)) return Math.Clamp(angle, min, max);
        // No equivalent representative lies inside a narrow search interval.
        // Pick its closest endpoint on the circle, not by the [0,360) number:
        // 350 degrees constrained to [-5,5] belongs at -5, rather than +5.
        double lowerDistance = Math.Abs(Math.IEEERemainder(angle - min, 360.0));
        double upperDistance = Math.Abs(Math.IEEERemainder(angle - max, 360.0));
        if (lowerDistance < upperDistance) return min;
        if (upperDistance < lowerDistance) return max;
        return Math.Abs(min - reference) <= Math.Abs(max - reference) ? min : max;
    }

    // ---------------- 10. 亚像素精修 ----------------

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static double Sample(Scene scene, double x, double y)
    {
        int xi = (int)Math.Floor(x), yi = (int)Math.Floor(y);
        if (xi < 0 || yi < 0 || xi + 1 >= scene.Width || yi + 1 >= scene.Height) return double.NaN;
        var magnitude = scene.Magnitude!;
        double fx = x - xi, fy = y - yi;
        int i = yi * scene.Width + xi;
        double a = magnitude[i], b = magnitude[i + 1], c = magnitude[i + scene.Width], d = magnitude[i + scene.Width + 1];
        return (a * (1 - fx) + b * fx) * (1 - fy) + (c * (1 - fx) + d * fx) * fy;
    }

    // Integer direction bins are a detection score, not a subpixel objective:
    // moving a point towards the edge can cross a bin or an integer rounding tie.
    // Use normal peak residuals to accept the geometric fit. Missing/flat/nonpeak
    // observations carry the worst half-pixel residual instead of becoming zero.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static (double Error, int Support) RefinementError(Scene scene, Level level,
        double scale, double angle, double cx, double cy, int threshold)
    {
        double radians = angle * Deg2Rad, ca = Math.Cos(radians), sa = Math.Sin(radians);
        double error = 0;
        int support = 0;
        for (int k = 0; k < level.Count; k++)
        {
            double px = cx + (level.Dx[k] * ca - level.Dy[k] * sa) * scale;
            double py = cy + (level.Dx[k] * sa + level.Dy[k] * ca) * scale;
            double normal = radians - level.Dir[k] * Deg2Rad;
            double nx = Math.Cos(normal), ny = Math.Sin(normal);
            double m0 = Sample(scene, px - nx, py - ny), m1 = Sample(scene, px, py), m2 = Sample(scene, px + nx, py + ny);
            double curvature = 2 * m1 - m0 - m2;
            if (!double.IsFinite(curvature) || m1 < threshold || m1 < m0 || m1 < m2 || curvature <= 1e-12)
            {
                error += .25;
                continue;
            }
            double residual = .5 * (m2 - m0) / curvature;
            error += residual * residual;
            support++;
        }
        return (error / Math.Max(1, level.Count), support);
    }

    // 三抽头亚像素相似性最小二乘：沿点法向估计边缘亚像素偏移，再用法方程解出
    // (尺度, 角度, 中心) 的总体相似变换。约束调用返回区间内的角度代表，
    // 空约束的直接调用保留历史 0..360 角度。
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static (double Scale, double Angle, double X, double Y) Refine(Scene scene, Level level, double scale, double angle, double cx, double cy, int iterations, SearchOptions? constraints = null, int? signalThreshold = null)
    {
        int n = level.Count;
        int strengthThreshold = signalThreshold ?? constraints?.Threshold ?? 0;
        Span<double> xs = n <= 1024 ? stackalloc double[n] : new double[n];
        Span<double> ys = n <= 1024 ? stackalloc double[n] : new double[n];
        Span<double> us = n <= 1024 ? stackalloc double[n] : new double[n];
        Span<double> vs = n <= 1024 ? stackalloc double[n] : new double[n];
        for (int iteration = 0; iteration < Math.Max(1, iterations); iteration++)
        {
            double radians = angle * Deg2Rad, ca = Math.Cos(radians), sa = Math.Sin(radians);
            int count = 0;
            for (int k = 0; k < n; k++)
            {
                double dx = level.Dx[k], dy = level.Dy[k];
                double px = cx + (dx * ca - dy * sa) * scale;
                double py = cy + (dx * sa + dy * ca) * scale;
                // Dir is the stored vote code angle: code = round(-gradientAngle / 2).
                // It therefore describes the signed gradient normal (with the image-y
                // convention), not an edge tangent.  The previous implementation used
                // (-sin(Dir), cos(Dir)), which sampled along the edge and introduced a
                // repeatable rotation bias.  Recover the gradient normal directly and
                // use it consistently for all three taps.
                double templateNx, templateNy;
                if (level.NormalX.Length == n && level.NormalY.Length == n)
                {
                    templateNx = level.NormalX[k]; templateNy = level.NormalY[k];
                }
                else
                {
                    // Direct synthetic/internal levels retain the same exact
                    // fallback. Model-owned arrays are immutable after Build.
                    double pr = level.Dir[k] * Deg2Rad;
                    templateNx = Math.Cos(pr); templateNy = -Math.Sin(pr);
                }
                double nx = templateNx * ca - templateNy * sa;
                double ny = templateNx * sa + templateNy * ca;
                double m0 = Sample(scene, px - nx, py - ny);
                double m1 = Sample(scene, px, py);
                double m2 = Sample(scene, px + nx, py + ny);
                // Flat or entirely weak profiles supply no edge displacement.
                // Keep directional slopes: an offset seed can still approach its
                // nearby peak. Final peak/support and score gates stay unchanged.
                if (!double.IsFinite(m0) || !double.IsFinite(m1) || !double.IsFinite(m2)
                    || Math.Max(m0, Math.Max(m1, m2)) < strengthThreshold) continue;
                double denominator = Math.Abs(m1 - m2) + Math.Abs(m1 - m0);
                if (denominator <= 1e-12) continue;
                double offset = (m1 - m0) / denominator - 0.5;
                xs[count] = px + offset * nx;
                ys[count] = py + offset * ny;
                us[count] = dx;
                vs[count] = dy;
                count++;
            }
            if (count < 6) break;

            double xm = 0, ym = 0, um = 0, vm = 0;
            for (int k = 0; k < count; k++) { xm += xs[k]; ym += ys[k]; um += us[k]; vm += vs[k]; }
            xm /= count; ym /= count; um /= count; vm /= count;

            double denominator2 = 0, sumAU = 0, sumCY = 0;
            for (int k = 0; k < count; k++)
            {
                double xc = xs[k] - xm, yc = ys[k] - ym, uc = us[k] - um, vc = vs[k] - vm;
                denominator2 += uc * uc + vc * vc;
                sumAU += xc * uc + yc * vc;
                sumCY += yc * uc - xc * vc;
            }
            if (denominator2 <= 1e-12) break;
            double a = sumAU / denominator2, c = sumCY / denominator2;   // a=s*cosθ, c=s*sinθ
            double nextScale = Math.Sqrt(a * a + c * c);
            if (nextScale <= 1e-9) break;
            double nextAngle = Math.Atan2(c, a) / Deg2Rad % 360.0;
            if (nextAngle < 0) nextAngle += 360.0;
            if (constraints is not null)
            {
                double boundedAngle = ClampAngleNear(nextAngle, angle, constraints.MinAngle, constraints.MaxAngle);
                if (Math.IEEERemainder(boundedAngle - nextAngle, 360.0) != 0)
                {
                    // Once rotation is constrained, minimize scale along that
                    // rotation before computing the center. Clamping a free
                    // similarity afterward keeps a center from the wrong fit.
                    double cr = Math.Cos(boundedAngle * Deg2Rad), sr = Math.Sin(boundedAngle * Deg2Rad);
                    nextScale = Math.Clamp((sumAU * cr + sumCY * sr) / denominator2, constraints.MinScale, constraints.MaxScale);
                    a = nextScale * cr; c = nextScale * sr;
                }
                else
                {
                    double boundedScale = Math.Clamp(nextScale, constraints.MinScale, constraints.MaxScale);
                    if (boundedScale != nextScale)
                    {
                        double ratio = boundedScale / nextScale;
                        a *= ratio; c *= ratio; nextScale = boundedScale;
                    }
                }
                nextAngle = boundedAngle;
            }
            scale = nextScale; angle = nextAngle;
            cx = xm - (a * um - c * vm);
            cy = ym - (c * um + a * vm);
        }
        return (scale, angle, cx, cy);
    }

    // ---------------- 11. 顶层匹配 ----------------

    // Cover the full requested interval with at most two degrees / .025 scale
    // between coarse poses; local pose descent handles the remaining offset.
    internal static List<(double Scale, double Angle)> Poses(SearchOptions options)
    {
        // §13.2 uses a two-degree angular grid. A fixed 13-pose cap turns a
        // full rotation interval into 30-degree gaps: thin edge peaks disappear
        // before the local pose descent ever sees them.
        var angles = Grid(options.MinAngle, options.MaxAngle, 1, 181, 2.0);
        // Keep the scale interval covered as well. Nine samples across .5..2
        // skip unit scale by .0625, a multi-pixel displacement on real templates.
        var scales = Grid(options.MinScale, options.MaxScale, 1, 197, .025);
        var poses = new List<(double Scale, double Angle)>(angles.Count * scales.Count);
        foreach (double scale in scales)
            foreach (double angle in angles)
                poses.Add((scale, angle));
        return poses;
    }

    static List<double> Grid(double low, double high, int preferred, int maximum, double step)
    {
        if (!double.IsFinite(low) || !double.IsFinite(high)) { low = 0; high = 0; }
        if (low > high) (low, high) = (high, low);
        double range = high - low;
        if (range <= 1e-9) return [low];
        int count = (int)Math.Ceiling(range / Math.Max(1e-9, step)) + 1;
        count = Math.Clamp(count, 2, maximum);
        if (count < preferred) count = Math.Min(preferred, maximum);
        var values = new List<double>(count);
        for (int i = 0; i < count; i++) values.Add(low + range * i / (count - 1));
        return values;
    }

    static (int MinX, int MaxX, int MinY, int MaxY) CenterBounds(Scene scene, int[]? roi, int level)
    {
        if (roi is null) return (0, scene.Width - 1, 0, scene.Height - 1);
        int factor = 1 << level;
        // Coarse cells intersecting the original ROI remain seeds, including
        // sub-cell ROIs. At each finer level every position step is bounded again.
        return (Math.Max(0, roi[0] / factor), Math.Min(scene.Width - 1, (roi[0] + roi[2] - 1) / factor),
            Math.Max(0, roi[1] / factor), Math.Min(scene.Height - 1, (roi[1] + roi[3] - 1) / factor));
    }

    internal static MatchResult[] Match(byte[] gray, int width, int height, int[]? roi, Model model, SearchOptions options, int polarity, CancellationToken token, out Timings timings)
    {
        timings = default;
        token.ThrowIfCancellationRequested();
        using var team = options.Threads > 1 ? VendorWorkers.Shared.TryLease(options.Threads) : null;
        return MatchWithWorkspace(gray, width, height, roi, model, options, polarity, token, team, out timings);
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    internal static MatchResult[] MatchWithWorkspace(byte[] gray, int width, int height, int[]? roi, Model model,
        SearchOptions options, int polarity, CancellationToken token, VendorWorkers.Lease? team, out Timings timings)
    {
        timings = default;
        token.ThrowIfCancellationRequested();
        var watch = Stopwatch.StartNew();
        ArgumentNullException.ThrowIfNull(gray);
        if (gray.Length < width * height) throw new InvalidOperationException("逆向投票底层场景像素不足。");
        if (model.Levels.Length == 0) throw new InvalidOperationException("逆向投票底层模型为空。");

        int depth = Math.Min(MaxLevels - 1, model.Levels.Length - 1);
        while (depth > 0 && (Math.Min(width, height) >> depth) < MinSide * 2) depth--;
        depth = Math.Max(0, depth);

        int threads = Math.Clamp(options.Threads, 1, 16);
        var scenes=team?.TryPreparedScene(gray,width,height,depth);
        if(scenes is null){
            scenes=PyramidInto(gray,width,height,model.Threshold,depth,token,team);
            team?.RememberPreparedScene(gray,width,height,depth,scenes,token);
        }
        token.ThrowIfCancellationRequested();
        if (scenes.Length == 0)
        {
            timings = new Timings(watch.Elapsed.TotalMilliseconds, 0, 0, 0, 0, 0);
            return [];
        }
        double preprocess = watch.Elapsed.TotalMilliseconds;
        depth = scenes.Length - 1;
        int top = Math.Min(depth, model.Levels.Length - 1);
        var level = model.Levels[top];
        var scene = scenes[top];

        byte[] weights = Weights(polarity);

        var (roiX0, roiX1, roiY0, roiY1) = CenterBounds(scene, roi, top);
        if (roiX1 < roiX0 || roiY1 < roiY0)
        {
            timings = new Timings(preprocess, watch.Elapsed.TotalMilliseconds - preprocess, 0, 0, level.Count, 0);
            return [];
        }

        // An invocation-only uniqueness check can request two outputs from a
        // node whose public candidate quota is one. Reserve enough temporary
        // proposals for that request without changing the authored settings.
        int candidates = Math.Max(Math.Clamp(options.Candidates, 1, 64), Math.Clamp(options.MaxResults, 1, 64));
        int wanted = Math.Max(candidates * 2, Math.Clamp(options.MaxResults, 1, 100) * 2);
        // Weights contribute integer percentage units, so the sum is 0..100*N.
        int gate = (int)Math.Round(options.CoarseGate * level.Count);

        var poses = Poses(options);
        // The measured tiny ROI cannot amortize full-scene response construction.
        // It keeps exactly the original direct lookup path.
        // Account for template support shrinking the searchable window.
        // Require at least two guaranteed feature visits per response byte.
        if (roi is null && AmortizesCoarseResponses(scene, level, poses)){
            if(team?.TryPreparedResponses(scene,weights)!=true){
                BuildCoarseResponses(scene,weights,poses.Count,team,token);
                team?.RememberPreparedResponses(scene,weights,token);
            }
        }
        token.ThrowIfCancellationRequested();
        var perPose = new List<(int Score, int X, int Y)>[poses.Count];
        int accumulatorWidth = Math.Max(1, scene.Width / 3 + 8) * Math.Max(1, scene.Height / 3 + 8);

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        void ForCandidates(int size, Action<int> action)
        {
            if (threads == 1 || size < 4)
                for (int i = 0; i < size; i++) { token.ThrowIfCancellationRequested(); action(i); }
            else if (team is not null) team.Run(size, (index, _) => action(index), token);
            else Parallel.For(0, size, new ParallelOptions { MaxDegreeOfParallelism = threads, CancellationToken = token }, action);
        }

        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        void RunPose(int index, int[] accumulator)
        {
            var (scale, angle) = poses[index];
            MakeRot(level, scale, angle, out var wrows, out var dx, out var dy);
            var hits = TopK(scene, weights, wrows, dx, dy, level.Count, roiX0, roiX1, roiY0, roiY1, 3, candidates, gate,
                roiX0, roiX1, roiY0, roiY1, accumulator);
            // A narrow contour can fall between the stride3 cells and have a
            // low coarse vote while its exact neighbouring pose is strong.
            // When checking more than one target, a found target must not
            // disable recovery of another merely because its grid phase is
            // different. Reuse the complete accumulator; exact scoring and
            // the final public threshold still decide acceptance.
            if (options.MaxResults >= 2 && hits.Count < options.MaxResults && gate > 0)
            {
                // Rank a bounded set after exact refinement. With a quota of
                // two, nearby weak peaks around the first object could consume
                // both slots before the second object's phase is refined.
                var recovered = TopK(scene, weights, wrows, dx, dy, level.Count, roiX0, roiX1, roiY0, roiY1, 3, Math.Max(32,candidates), 0,
                    roiX0, roiX1, roiY0, roiY1, accumulator, reuseScores: true);
                foreach (var hit in recovered)
                {
                    if (hits.Any(kept => Math.Abs(kept.X - hit.X) <= 2 && Math.Abs(kept.Y - hit.Y) <= 2)) continue;
                    hits.Add(hit);
                }
                SortPoseCandidates(hits);
                if (hits.Count > candidates) hits.RemoveRange(candidates, hits.Count - candidates);
            }
            perPose[index] = hits;
        }

        if (threads == 1 || poses.Count == 1)
        {
            var accumulator = new int[accumulatorWidth];
            for (int i = 0; i < poses.Count; i++) { token.ThrowIfCancellationRequested(); RunPose(i, accumulator); }
        }
        else if (team is not null)
        {
            var scratch = new int[Math.Min(threads, poses.Count)][];
            for (int i = 0; i < scratch.Length; i++) scratch[i] = team.Accumulator(i, accumulatorWidth);
            team.Run(poses.Count, (index, worker) => RunPose(index, scratch[worker]), token);
        }
        else
        {
            Parallel.For(0, poses.Count, new ParallelOptions { MaxDegreeOfParallelism = threads, CancellationToken = token },
                () => new int[accumulatorWidth],
                (index, _, accumulator) => { RunPose(index, accumulator); return accumulator; },
                _ => { });
        }

        int mergedCapacity = 0;
        foreach (var list in perPose) if (list is not null) mergedCapacity = checked(mergedCapacity + list.Count);
        if (mergedCapacity == 0)
        {
            timings = new Timings(preprocess, watch.Elapsed.TotalMilliseconds - preprocess, 0, poses.Count, level.Count, 0);
            return [];
        }
        List<Candidate> merged;
        if (mergedCapacity >= 65536 && CanCompactMerge(perPose))
            merged = MergeCompact(perPose, poses, mergedCapacity, wanted, team);
        else
        {
            // Preserve the complete original path for any internal shape that
            // cannot be represented by the fixed six-bit per-pose index.
            var mergedBuffer = team is null ? new Candidate[mergedCapacity] : team.Buffer<Candidate>(25, mergedCapacity, 32);
            int mergedAt = 0;
            for (int index = 0; index < perPose.Length; index++)
            {
                var list = perPose[index];
                if (list is null) continue;
                var (scale, angle) = poses[index];
                foreach (var (score, x, y) in list) mergedBuffer[mergedAt++] = new Candidate(score, scale, angle, x, y);
            }
            SortMergedCandidates(mergedBuffer.AsSpan());
            merged = DedupeSorted(mergedBuffer, wanted, false);
        }
        double coarse = watch.Elapsed.TotalMilliseconds;
        int coarseCandidates = merged.Count;

        // 逐级下潜：每级坐标翻倍 + ±3 密扫；最细两级再叠加位置/姿态下降。粗层候选位于第
        // top 层，逐级降到第 0 层后坐标才是整像素坐标（levelNow 记录实际停在哪一层，
        // 万一某一级全部越界也能按层号还原）。
        int levelNow = top;
        for (int levelIndex = top - 1; levelIndex >= 0; levelIndex--)
        {
            token.ThrowIfCancellationRequested();
            var nextScene = scenes[levelIndex];
            var positionBounds = CenterBounds(nextScene, roi, levelIndex);
            // 模型第 j 层的偏移量以第 j 层的像素为单位，场景第 j 层也是 1/2^j 分辨率，
            // 因此同层必须同号配对；模型层数不足时退化到最细层。
            var nextLevel = model.Levels[Math.Min(levelIndex, model.Levels.Length - 1)];
            var nextByIndex = new Candidate[merged.Count];
            ForCandidates(merged.Count, index =>
            {
                var candidate = merged[index];
                int x = Math.Clamp(candidate.X * 2, positionBounds.MinX, positionBounds.MaxX);
                int y = Math.Clamp(candidate.Y * 2, positionBounds.MinY, positionBounds.MaxY);
                MakeRot(nextLevel, candidate.Scale, candidate.Angle, out var wrows, out var dx, out var dy);
                var (score, bx, by) = LocalSearch(nextScene, weights, wrows, dx, dy, nextLevel.Count, x, y, 3,
                    positionBounds.MinX, positionBounds.MaxX, positionBounds.MinY, positionBounds.MaxY);
                double scale = candidate.Scale, angle = candidate.Angle;
                int best = score;
                if (levelIndex <= 1)
                {
                    double scaleStep = Math.Max(.01, .05 / (1 << (top - levelIndex)));
                    double angleStep = 11.25 / (1 << Math.Min(top - levelIndex, 2));
                    var scanned = CoarseScan(nextScene, weights, nextLevel, scale, angle, bx, by, best, scaleStep, angleStep, 3,
                        options.MinScale, options.MaxScale, options.MinAngle, options.MaxAngle,
                        positionBounds.MinX, positionBounds.MaxX, positionBounds.MinY, positionBounds.MaxY);
                    best = scanned.Score; scale = scanned.Scale; angle = scanned.Angle; bx = scanned.X; by = scanned.Y;
                }
                nextByIndex[index] = new Candidate(best, scale, angle, bx, by);
            });
            var next = nextByIndex.ToList();
            if (next.Count == 0) break;
            next.Sort(static (a, b) => b.Score.CompareTo(a.Score));
            merged = Dedupe(next, candidates, false);
            levelNow = levelIndex;
        }
        int factor = 1 << levelNow;

        // 最细层：细步姿态下降 + 三抽头亚像素精修 + 复算分数（只接受不回退的结果）。
        var finest = scenes[0];
        var finestBounds = CenterBounds(finest, roi, 0);
        var finestLevel = model.Levels[0];
        var refinedByIndex = new RefinedCandidate[merged.Count];
        ForCandidates(merged.Count, index =>
        {
            var candidate = merged[index];
            token.ThrowIfCancellationRequested();
            int x = Math.Clamp(candidate.X * factor, finestBounds.MinX, finestBounds.MaxX);
            int y = Math.Clamp(candidate.Y * factor, finestBounds.MinY, finestBounds.MaxY);
            MakeRot(finestLevel, candidate.Scale, candidate.Angle, out var wrows, out var dx, out var dy);
            int baseline = ScoreAt(finest, weights, wrows, dx, dy, finestLevel.Count, x, y);
            var scanned = CoarseScan(finest, weights, finestLevel, candidate.Scale, candidate.Angle, x, y, baseline, .02, 5.625, 3,
                options.MinScale, options.MaxScale, options.MinAngle, options.MaxAngle,
                finestBounds.MinX, finestBounds.MaxX, finestBounds.MinY, finestBounds.MaxY);
            double scale = scanned.Scale, angle = scanned.Angle;
            double bx = scanned.X, by = scanned.Y;
            int best = scanned.Score;
            if (finest.Magnitude is not null)
            {
                var beforeError = RefinementError(finest, finestLevel, scale, angle, bx, by, model.Threshold);
                var refined = Refine(finest, finestLevel, scale, angle, bx, by, 4, options, model.Threshold);
                double refinedScale = Math.Clamp(refined.Scale, options.MinScale, options.MaxScale);
                double refinedAngle = ClampAngleNear(refined.Angle, angle, options.MinAngle, options.MaxAngle);
                int rx = (int)Math.Round(refined.X), ry = (int)Math.Round(refined.Y);
                MakeRot(finestLevel, refinedScale, refinedAngle, out var rw, out var rdx, out var rdy);
                int checkedScore = rx < 0 || ry < 0 || rx >= finest.Width || ry >= finest.Height
                    ? -1
                    : ScoreAt(finest, weights, rw, rdx, rdy, finestLevel.Count, rx, ry);
                var afterError = RefinementError(finest, finestLevel, refinedScale, refinedAngle, refined.X, refined.Y, model.Threshold);
                if (double.IsFinite(refined.X) && double.IsFinite(refined.Y)
                    && (roi is null || (refined.X >= roi[0] && refined.X < (long)roi[0] + roi[2]
                        && refined.Y >= roi[1] && refined.Y < (long)roi[1] + roi[3]))
                    && afterError.Support >= Math.Max(6, finestLevel.Count / 2)
                    && afterError.Support >= beforeError.Support
                    && afterError.Error + 1e-12 < beforeError.Error
                    && checkedScore >= VendorShapeMatch.VendorGate(options.MinimumScore) * finestLevel.Count)
                {
                    best = checkedScore;
                    scale = refinedScale;
                    angle = refinedAngle;
                    bx = refined.X;
                    by = refined.Y;
                }
            }
            refinedByIndex[index] = new RefinedCandidate(best, scale, angle, bx, by);
        });
        var results = refinedByIndex.ToList();

        results.Sort(static (a, b) => b.Score.CompareTo(a.Score));
        var kept = new List<MatchResult>();
        double threshold = VendorShapeMatch.VendorGate(options.MinimumScore);
        double distance = options.MinCenterDistance > 0
            ? options.MinCenterDistance
            : .4 * Math.Min(model.TemplateWidth, model.TemplateHeight);
        int limit = Math.Clamp(options.MaxResults, 1, 100);
        foreach (var candidate in results)
        {
            if (roi is not null && (candidate.X < roi[0] || candidate.X >= (long)roi[0] + roi[2]
                || candidate.Y < roi[1] || candidate.Y >= (long)roi[1] + roi[3])) continue;
            // 每个方向码点的权重是 0..100，除以点数直接得到 0..100 的相似度。
            // 与 VendorGate（同样 0..100 的方向一致度）同尺度比较，无需再乘 100。
            double percent = candidate.Score / Math.Max(1, finestLevel.Count);
            if (percent + 1e-9 < threshold) continue;
            bool tooClose = false;
            foreach (var existing in kept)
                if (Math.Abs(existing.X - candidate.X) <= distance && Math.Abs(existing.Y - candidate.Y) <= distance) { tooClose = true; break; }
            if (tooClose) continue;
            kept.Add(new MatchResult
            {
                X = candidate.X,
                Y = candidate.Y,
                Angle = Normalize(candidate.Angle),
                Scale = candidate.Scale,
                Score = percent,
                Width = model.TemplateWidth,
                Height = model.TemplateHeight,
            });
            if (kept.Count >= limit) break;
        }
        timings = new Timings(preprocess, coarse - preprocess, watch.Elapsed.TotalMilliseconds - coarse, poses.Count, level.Count, coarseCandidates);
        return kept.ToArray();
    }

    // 与 Geometry.Marker / 现有三套后端一致的 (-180,180] 角度口径。
    internal static double Normalize(double angle)
    {
        angle %= 360.0;
        if (angle <= -180) angle += 360;
        if (angle > 180) angle -= 360;
        return Math.Abs(angle) < 1e-9 ? 0 : angle;
    }


    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static List<Candidate> DedupeSorted(Candidate[] sorted, int cap, bool ignorePose)
    {
        var kept = new List<Candidate>(Math.Min(cap, sorted.Length));
        foreach (var candidate in sorted)
        {
            bool duplicate = false;
            foreach (var existing in kept)
            {
                if (Math.Abs(candidate.X - existing.X) <= 2 && Math.Abs(candidate.Y - existing.Y) <= 2
                    && (ignorePose || (Math.Abs(candidate.Scale - existing.Scale) <= 1e-9 && Math.Abs(candidate.Angle - existing.Angle) <= 1e-9)))
                { duplicate = true; break; }
            }
            if (!duplicate) kept.Add(candidate);
            if (kept.Count >= Math.Max(1, cap)) break;
        }
        return kept;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static List<Candidate> Dedupe(List<Candidate> sorted, int cap, bool ignorePose)
    {
        var kept = new List<Candidate>(Math.Min(cap, sorted.Count));
        foreach (var candidate in sorted)
        {
            bool duplicate = false;
            foreach (var existing in kept)
            {
                if (Math.Abs(candidate.X - existing.X) <= 2 && Math.Abs(candidate.Y - existing.Y) <= 2
                    && (ignorePose
                        || (Math.Abs(candidate.Scale - existing.Scale) <= 1e-9 && Math.Abs(candidate.Angle - existing.Angle) <= 1e-9)))
                { duplicate = true; break; }
            }
            if (!duplicate) kept.Add(candidate);
            if (kept.Count >= Math.Max(1, cap)) break;
        }
        return kept;
    }

    // 诊断/预览用：把每层的模型点投影回模板坐标（X,Y 为像素中心，Angle 为 2° 桶方向，
    // Contour 记录层号，便于叠加显示逐层采样点）。
    internal static ShapeFeature[] Features(Model model)
    {
        var features = new List<ShapeFeature>(model.TotalPoints);
        double centerX = (model.TemplateWidth - 1) * 0.5, centerY = (model.TemplateHeight - 1) * 0.5;
        for (int level = 0; level < model.Levels.Length; level++)
        {
            var data = model.Levels[level];
            int scaleFactor = 1 << level;
            for (int k = 0; k < data.Count; k++)
            {
                features.Add(new ShapeFeature
                {
                    X = data.Dx[k] * scaleFactor + centerX,
                    Y = data.Dy[k] * scaleFactor + centerY,
                    // Internal voting angles negate atan2(screenGy, screenGx).
                    // The common preview renderer uses screen-space cos/sin.
                    Angle = (360 - data.Dir[k]) % 360,
                    // The editor uses one-based component IDs; level zero is
                    // still the finest pyramid layer, not an invalid contour.
                    Contour = level + 1,
                    Flags = 1,
                });
            }
        }
        return features.ToArray();
    }
    // Specialized from .NET 10.0.3 ArraySortHelper<T>'s Comparison<T> path.
    // Copyright (c) .NET Foundation and Contributors. MIT licensed.
    // Preserve the library's exact permutation for tied scores: downstream
    // deduplication observes order. No partial sort or new tie-break is used.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void SortMergedCandidates(Span<Candidate> keys)
    {
        if (keys.Length > 1)
            MergedIntroSort(keys, 2 * (System.Numerics.BitOperations.Log2((uint)keys.Length) + 1));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static int CompareMerged(Candidate a, Candidate b) => b.Score.CompareTo(a.Score);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static void MergedSwapIfGreater(Span<Candidate> keys, int i, int j)
    {
        if (CompareMerged(keys[i], keys[j]) > 0)
        {
            Candidate key = keys[i]; keys[i] = keys[j]; keys[j] = key;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static void MergedSwap(Span<Candidate> keys, int i, int j)
    {
        Candidate key = keys[i]; keys[i] = keys[j]; keys[j] = key;
    }

    [MethodImpl(MethodImplOptions.NoInlining | MethodImplOptions.AggressiveOptimization)]
    static void MergedIntroSort(Span<Candidate> keys, int depthLimit)
    {
        int partitionSize = keys.Length;
        while (partitionSize > 1)
        {
            if (partitionSize <= 16)
            {
                if (partitionSize == 2)
                {
                    MergedSwapIfGreater(keys, 0, 1); return;
                }
                if (partitionSize == 3)
                {
                    MergedSwapIfGreater(keys, 0, 1);
                    MergedSwapIfGreater(keys, 0, 2);
                    MergedSwapIfGreater(keys, 1, 2); return;
                }
                MergedInsertionSort(keys.Slice(0, partitionSize)); return;
            }
            if (depthLimit == 0)
            {
                MergedHeapSort(keys.Slice(0, partitionSize)); return;
            }
            depthLimit--;
            int p = MergedPickPivotAndPartition(keys.Slice(0, partitionSize));
            MergedIntroSort(keys[(p + 1)..partitionSize], depthLimit);
            partitionSize = p;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static int MergedPickPivotAndPartition(Span<Candidate> keys)
    {
        int hi = keys.Length - 1;
        int middle = hi >> 1;
        MergedSwapIfGreater(keys, 0, middle);
        MergedSwapIfGreater(keys, 0, hi);
        MergedSwapIfGreater(keys, middle, hi);
        Candidate pivot = keys[middle];
        MergedSwap(keys, middle, hi - 1);
        int left = 0, right = hi - 1;
        while (left < right)
        {
            while (CompareMerged(keys[++left], pivot) < 0) ;
            while (CompareMerged(pivot, keys[--right]) < 0) ;
            if (left >= right) break;
            MergedSwap(keys, left, right);
        }
        if (left != hi - 1) MergedSwap(keys, left, hi - 1);
        return left;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void MergedHeapSort(Span<Candidate> keys)
    {
        int n = keys.Length;
        for (int i = n >> 1; i >= 1; i--) MergedDownHeap(keys, i, n);
        for (int i = n; i > 1; i--)
        {
            MergedSwap(keys, 0, i - 1);
            MergedDownHeap(keys, 1, i - 1);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void MergedDownHeap(Span<Candidate> keys, int i, int n)
    {
        Candidate d = keys[i - 1];
        while (i <= n >> 1)
        {
            int child = 2 * i;
            if (child < n && CompareMerged(keys[child - 1], keys[child]) < 0) child++;
            if (!(CompareMerged(d, keys[child - 1]) < 0)) break;
            keys[i - 1] = keys[child - 1]; i = child;
        }
        keys[i - 1] = d;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void MergedInsertionSort(Span<Candidate> keys)
    {
        for (int i = 0; i < keys.Length - 1; i++)
        {
            Candidate t = keys[i + 1];
            int j = i;
            while (j >= 0 && CompareMerged(t, keys[j]) < 0)
            {
                keys[j + 1] = keys[j]; j--;
            }
            keys[j + 1] = t;
        }
    }

    // Each entry is eight bytes: original integer score and an exact pose/hit
    // address. The score-only introsort keeps the original tie permutation.
    // Demand merge consumes the exact sorted prefix; unconsumed scratch may remain unsorted.
    internal readonly record struct CompactCandidate(int Score, int Packed);

    static bool CanCompactMerge(List<(int Score, int X, int Y)>[] perPose)
    {
        if (perPose.Length > (int.MaxValue >> 6) + 1) return false;
        foreach (var list in perPose) if (list is not null && list.Count > 64) return false;
        return true;
    }

    static List<Candidate> MergeCompact(List<(int Score, int X, int Y)>[] perPose,
        List<(double Scale, double Angle)> poses, int count, int cap, VendorWorkers.Lease? team)
    {
        var entries = team is null ? new CompactCandidate[count] : team.Buffer<CompactCandidate>(25, count, 8);
        int at = 0;
        for (int pose = 0; pose < perPose.Length; pose++)
        {
            var list = perPose[pose];
            if (list is null) continue;
            for (int hit = 0; hit < list.Count; hit++)
                entries[at++] = new CompactCandidate(list[hit].Score, (pose << 6) | hit);
        }
        return DedupeCompactDemand(entries, perPose, poses, cap);
    }

    static List<Candidate> DedupeCompactSorted(CompactCandidate[] entries,
        List<(int Score, int X, int Y)>[] perPose, List<(double Scale, double Angle)> poses, int cap)
    {
        var kept = new List<Candidate>(Math.Min(cap, entries.Length));
        foreach (var entry in entries)
        {
            int pose = (int)((uint)entry.Packed >> 6), hit = entry.Packed & 63;
            var point = perPose[pose][hit]; var transform = poses[pose];
            var candidate = new Candidate(point.Score, transform.Scale, transform.Angle, point.X, point.Y);
            bool duplicate = false;
            foreach (var existing in kept)
            {
                if (Math.Abs(candidate.X - existing.X) <= 2 && Math.Abs(candidate.Y - existing.Y) <= 2
                    && Math.Abs(candidate.Scale - existing.Scale) <= 1e-9 && Math.Abs(candidate.Angle - existing.Angle) <= 1e-9)
                { duplicate = true; break; }
            }
            if (!duplicate) kept.Add(candidate);
            if (kept.Count >= Math.Max(1, cap)) break;
        }
        return kept;
    }
    // Specialized from .NET 10.0.3 ArraySortHelper<T>'s Comparison<T> path.
    // Copyright (c) .NET Foundation and Contributors. MIT licensed.
    // Preserve the library's exact permutation for tied scores: downstream
    // deduplication observes order. No partial sort or new tie-break is used.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void SortCompactCandidates(Span<CompactCandidate> keys)
    {
        if (keys.Length > 1)
            CompactIntroSort(keys, 2 * (System.Numerics.BitOperations.Log2((uint)keys.Length) + 1));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static int CompareCompact(CompactCandidate a, CompactCandidate b) => b.Score.CompareTo(a.Score);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static void CompactSwapIfGreater(Span<CompactCandidate> keys, int i, int j)
    {
        if (CompareCompact(keys[i], keys[j]) > 0)
        {
            CompactCandidate key = keys[i]; keys[i] = keys[j]; keys[j] = key;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static void CompactSwap(Span<CompactCandidate> keys, int i, int j)
    {
        CompactCandidate key = keys[i]; keys[i] = keys[j]; keys[j] = key;
    }

    [MethodImpl(MethodImplOptions.NoInlining | MethodImplOptions.AggressiveOptimization)]
    static void CompactIntroSort(Span<CompactCandidate> keys, int depthLimit)
    {
        int partitionSize = keys.Length;
        while (partitionSize > 1)
        {
            if (partitionSize <= 16)
            {
                if (partitionSize == 2)
                {
                    CompactSwapIfGreater(keys, 0, 1); return;
                }
                if (partitionSize == 3)
                {
                    CompactSwapIfGreater(keys, 0, 1);
                    CompactSwapIfGreater(keys, 0, 2);
                    CompactSwapIfGreater(keys, 1, 2); return;
                }
                CompactInsertionSort(keys.Slice(0, partitionSize)); return;
            }
            if (depthLimit == 0)
            {
                CompactHeapSort(keys.Slice(0, partitionSize)); return;
            }
            depthLimit--;
            int p = CompactPickPivotAndPartition(keys.Slice(0, partitionSize));
            CompactIntroSort(keys[(p + 1)..partitionSize], depthLimit);
            partitionSize = p;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static int CompactPickPivotAndPartition(Span<CompactCandidate> keys)
    {
        int hi = keys.Length - 1;
        int middle = hi >> 1;
        CompactSwapIfGreater(keys, 0, middle);
        CompactSwapIfGreater(keys, 0, hi);
        CompactSwapIfGreater(keys, middle, hi);
        CompactCandidate pivot = keys[middle];
        CompactSwap(keys, middle, hi - 1);
        int left = 0, right = hi - 1;
        while (left < right)
        {
            while (CompareCompact(keys[++left], pivot) < 0) ;
            while (CompareCompact(pivot, keys[--right]) < 0) ;
            if (left >= right) break;
            CompactSwap(keys, left, right);
        }
        if (left != hi - 1) CompactSwap(keys, left, hi - 1);
        return left;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void CompactHeapSort(Span<CompactCandidate> keys)
    {
        int n = keys.Length;
        for (int i = n >> 1; i >= 1; i--) CompactDownHeap(keys, i, n);
        for (int i = n; i > 1; i--)
        {
            CompactSwap(keys, 0, i - 1);
            CompactDownHeap(keys, 1, i - 1);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void CompactDownHeap(Span<CompactCandidate> keys, int i, int n)
    {
        CompactCandidate d = keys[i - 1];
        while (i <= n >> 1)
        {
            int child = 2 * i;
            if (child < n && CompareCompact(keys[child - 1], keys[child]) < 0) child++;
            if (!(CompareCompact(d, keys[child - 1]) < 0)) break;
            keys[i - 1] = keys[child - 1]; i = child;
        }
        keys[i - 1] = d;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void CompactInsertionSort(Span<CompactCandidate> keys)
    {
        for (int i = 0; i < keys.Length - 1; i++)
        {
            CompactCandidate t = keys[i + 1];
            int j = i;
            while (j >= 0 && CompareCompact(t, keys[j]) < 0)
            {
                keys[j + 1] = keys[j]; j--;
            }
            keys[j + 1] = t;
        }
    }

    // The final permutation of each exact introsort child is independent of
    // the order in which disjoint children are sorted. Visit the final left
    // prefix before its fixed pivot and right child; stop only when the
    // unchanged caller dedup has consumed enough of that exact permutation.
    struct CompactDemandFrame
    {
        internal int Start, Length, Depth, Ready;
        internal CompactDemandFrame(int start, int length, int depth, int ready)
        { Start = start; Length = length; Depth = depth; Ready = ready; }
    }

    ref struct CompactDemandCursor
    {
        readonly Span<CompactCandidate> entries;
        readonly Span<CompactDemandFrame> frames;
        int frameCount;
        internal CompactDemandCursor(Span<CompactCandidate> entries, Span<CompactDemandFrame> frames, int depth)
        {
            this.entries = entries; this.frames = frames; frameCount = 0;
            if (entries.Length > 0) Push(new CompactDemandFrame(0, entries.Length, depth, 0));
        }
        void Push(CompactDemandFrame frame)
        {
            if (frame.Length < 1) return;
            if (frameCount >= frames.Length) throw new InvalidOperationException("Compact demand traversal exceeds bounded scratch.");
            frames[frameCount++] = frame;
        }
        [MethodImpl(MethodImplOptions.AggressiveOptimization)]
        internal bool MoveNext(out CompactCandidate entry)
        {
            while (frameCount != 0)
            {
                var frame = frames[--frameCount];
                if (frame.Ready != 0)
                {
                    entry = entries[frame.Start];
                    if (frame.Length > 1) Push(new CompactDemandFrame(frame.Start + 1, frame.Length - 1, frame.Depth, 1));
                    return true;
                }
                var keys = entries.Slice(frame.Start, frame.Length);
                if (frame.Length <= 16 || frame.Depth == 0)
                {
                    // Retain the exact 2/3/insertion leaf and heap fallback.
                    CompactIntroSort(keys, frame.Depth);
                    Push(new CompactDemandFrame(frame.Start, frame.Length, frame.Depth, 1));
                    continue;
                }
                int pivot = CompactPickPivotAndPartition(keys), depth = frame.Depth - 1;
                Push(new CompactDemandFrame(frame.Start + pivot + 1, frame.Length - pivot - 1, depth, 0));
                Push(new CompactDemandFrame(frame.Start + pivot, 1, depth, 1));
                Push(new CompactDemandFrame(frame.Start, pivot, depth, 0));
            }
            entry = default; return false;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static List<Candidate> DedupeCompactDemand(CompactCandidate[] entries,
        List<(int Score, int X, int Y)>[] perPose, List<(double Scale, double Angle)> poses, int cap)
    {
        var kept = new List<Candidate>(Math.Min(cap, entries.Length));
        Span<CompactDemandFrame> frames = stackalloc CompactDemandFrame[128];
        int depth = entries.Length < 2 ? 0 : 2 * (System.Numerics.BitOperations.Log2((uint)entries.Length) + 1);
        var cursor = new CompactDemandCursor(entries, frames, depth);
        while (cursor.MoveNext(out var entry))
        {
            int pose = (int)((uint)entry.Packed >> 6), hit = entry.Packed & 63;
            var point = perPose[pose][hit]; var transform = poses[pose];
            var candidate = new Candidate(point.Score, transform.Scale, transform.Angle, point.X, point.Y);
            bool duplicate = false;
            foreach (var existing in kept)
            {
                if (Math.Abs(candidate.X - existing.X) <= 2 && Math.Abs(candidate.Y - existing.Y) <= 2
                    && Math.Abs(candidate.Scale - existing.Scale) <= 1e-9 && Math.Abs(candidate.Angle - existing.Angle) <= 1e-9)
                { duplicate = true; break; }
            }
            if (!duplicate) kept.Add(candidate);
            if (kept.Count >= Math.Max(1, cap)) break;
        }
        return kept;
    }

    // Specialized .NET10.0.3 Comparison<ValueTuple<int,int,int>> introsort.
    // MIT .NET Foundation; exact score-only tied permutation, no tie-break.
    // Lists are private per-pose results; no enumerator is live at this point.
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void SortPoseCandidates(List<(int Score, int X, int Y)> output) =>
        SortPoseCandidatesSpan(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(output));

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void SortPoseCandidatesSpan(Span<(int Score, int X, int Y)> keys)
    {
        if (keys.Length > 1)
            PoseIntroSort(keys, 2 * (System.Numerics.BitOperations.Log2((uint)keys.Length) + 1));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static int ComparePose((int Score, int X, int Y) a, (int Score, int X, int Y) b) => b.Score.CompareTo(a.Score);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static void PoseSwapIfGreater(Span<(int Score, int X, int Y)> keys, int i, int j)
    {
        if (ComparePose(keys[i], keys[j]) > 0)
        {
            var key = keys[i]; keys[i] = keys[j]; keys[j] = key;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static void PoseSwap(Span<(int Score, int X, int Y)> keys, int i, int j)
    {
        var key = keys[i]; keys[i] = keys[j]; keys[j] = key;
    }

    [MethodImpl(MethodImplOptions.NoInlining | MethodImplOptions.AggressiveOptimization)]
    static void PoseIntroSort(Span<(int Score, int X, int Y)> keys, int depthLimit)
    {
        int partitionSize = keys.Length;
        while (partitionSize > 1)
        {
            if (partitionSize <= 16)
            {
                if (partitionSize == 2)
                {
                    PoseSwapIfGreater(keys, 0, 1); return;
                }
                if (partitionSize == 3)
                {
                    PoseSwapIfGreater(keys, 0, 1);
                    PoseSwapIfGreater(keys, 0, 2);
                    PoseSwapIfGreater(keys, 1, 2); return;
                }
                PoseInsertionSort(keys.Slice(0, partitionSize)); return;
            }
            if (depthLimit == 0)
            {
                PoseHeapSort(keys.Slice(0, partitionSize)); return;
            }
            depthLimit--;
            int p = PosePickPivotAndPartition(keys.Slice(0, partitionSize));
            PoseIntroSort(keys[(p + 1)..partitionSize], depthLimit);
            partitionSize = p;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static int PosePickPivotAndPartition(Span<(int Score, int X, int Y)> keys)
    {
        int hi = keys.Length - 1;
        int middle = hi >> 1;
        PoseSwapIfGreater(keys, 0, middle);
        PoseSwapIfGreater(keys, 0, hi);
        PoseSwapIfGreater(keys, middle, hi);
        var pivot = keys[middle];
        PoseSwap(keys, middle, hi - 1);
        int left = 0, right = hi - 1;
        while (left < right)
        {
            while (ComparePose(keys[++left], pivot) < 0) ;
            while (ComparePose(pivot, keys[--right]) < 0) ;
            if (left >= right) break;
            PoseSwap(keys, left, right);
        }
        if (left != hi - 1) PoseSwap(keys, left, hi - 1);
        return left;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void PoseHeapSort(Span<(int Score, int X, int Y)> keys)
    {
        int n = keys.Length;
        for (int i = n >> 1; i >= 1; i--) PoseDownHeap(keys, i, n);
        for (int i = n; i > 1; i--)
        {
            PoseSwap(keys, 0, i - 1);
            PoseDownHeap(keys, 1, i - 1);
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void PoseDownHeap(Span<(int Score, int X, int Y)> keys, int i, int n)
    {
        var d = keys[i - 1];
        while (i <= n >> 1)
        {
            int child = 2 * i;
            if (child < n && ComparePose(keys[child - 1], keys[child]) < 0) child++;
            if (!(ComparePose(d, keys[child - 1]) < 0)) break;
            keys[i - 1] = keys[child - 1]; i = child;
        }
        keys[i - 1] = d;
    }

    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    static void PoseInsertionSort(Span<(int Score, int X, int Y)> keys)
    {
        for (int i = 0; i < keys.Length - 1; i++)
        {
            var t = keys[i + 1];
            int j = i;
            while (j >= 0 && ComparePose(t, keys[j]) < 0)
            {
                keys[j + 1] = keys[j]; j--;
            }
            keys[j + 1] = t;
        }
    }


}
