using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// A right-handed frame: an origin and three unit axes. A homogeneous pole (w·P, w) is taken into it as
    /// (R(X − w·o), w), which is linear, so a curve's poles and its derivatives go in and out alike.
    /// </summary>
    private readonly record struct Frame(Point3D Origin, Vector3D E1, Vector3D E2, Vector3D E3)
    {
        /// <summary>The frame at an origin with its third axis along the axis given and its first towards a point, square to it.</summary>
        public static Frame Toward(Point3D origin, Vector3D axis, Point3D toward)
        {
            var e3 = axis.Normalized();
            var r = toward - origin;
            var e1 = r - e3 * r.Dot(e3);
            // A point on the axis: any direction square to it
            if (!(e1.Magnitude > 1e-12 * Math.Max(1, r.Magnitude)))
            {
                var any = Math.Abs(e3.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
                e1 = any - e3 * any.Dot(e3);
            }
            e1 = e1.Normalized();
            return new Frame(origin, e1, e3.Cross(e1), e3);
        }

        public (double X, double Y, double Z) Of(Point3D p)
        {
            var d = p - Origin;
            return (d.Dot(E1), d.Dot(E2), d.Dot(E3));
        }

        public H4 In(H4 h)
        {
            var d = new Vector3D(h.X - h.W * Origin.X, h.Y - h.W * Origin.Y, h.Z - h.W * Origin.Z);
            return new H4(d.Dot(E1), d.Dot(E2), d.Dot(E3), h.W);
        }

        public H4 Out(H4 f)
        {
            var d = f.X * E1 + f.Y * E2 + f.Z * E3;
            return new H4(d.X + f.W * Origin.X, d.Y + f.W * Origin.Y, d.Z + f.W * Origin.Z, f.W);
        }
    }

    /// <summary>
    /// The loft's own frame (decision 85004): at the first section's center, its third axis towards the last section's
    /// center (the first section's normal where they meet), its first towards the first section's seam. Moving or turning
    /// the sections moves the frame with them, so the loft built in it is the same loft moved.
    /// </summary>
    private static Frame LoftFrame(Point3D origin, Point3D end, Vector3D normal, Point3D seam, double size)
    {
        var axis = end - origin;
        return Frame.Toward(origin, axis.Magnitude > 1e-9 * Math.Max(1, size) ? axis : normal, seam);
    }

    /// <summary>
    /// The basis along a loft whose sections are its knots, each as many times as the degree, so each span between two
    /// sections is one Bézier of its own: degree 1 for <see cref="LoftInterpolation.Straight"/>, 3 for
    /// <see cref="LoftInterpolation.NoOvershoot"/>, 5 for a NoOvershoot loft with a curvature end (decision 89711).
    /// </summary>
    private static LoftBasis BandedBasis(double[] v, int k, bool closed, int degree)
    {
        var spans = closed ? k : k - 1;
        var knots = new List<double>();
        for (int i = 0; i <= degree; i++)
            knots.Add(0);
        for (int s = 1; s < spans; s++)
            for (int i = 0; i < degree; i++)
                knots.Add(v[s]);
        for (int i = 0; i <= degree; i++)
            knots.Add(1);
        return new LoftBasis(degree, [.. knots]);
    }

    /// <summary>A column's poles for a <see cref="LoftInterpolation.Straight"/> loft: each section's own, in turn (a ring's first again at the end).</summary>
    private static H4[,] StraightGrid(Column column, int k, bool closed)
    {
        var count = column.Curves[0].Poles.Length;
        var rows = closed ? k + 1 : k;
        var grid = new H4[count, rows];
        for (int i = 0; i < count; i++)
            for (int s = 0; s < rows; s++)
                grid[i, s] = column.Curves[s % k].Poles[i];
        return grid;
    }

    /// <summary>
    /// A column's poles for a <see cref="LoftInterpolation.NoOvershoot"/> loft (decision 85003): along the loft, each pole
    /// a cubic Hermite on every span, its Bézier poles A_s, A_s + h·m_s/3, A_{s+1} − h·m_{s+1}/3 and A_{s+1}. Its slopes m
    /// are set in each homogeneous coordinate of the loft's frame on its own: within, Fritsch and Butland's weighted harmonic
    /// mean of the slopes either side, 0 where they differ in sign; at a free end, the three-point slope as pchip clamps it;
    /// at an end with a condition, the condition's derivative as asked (scaled by its share, for the weight search). Every
    /// free slope is then kept within Fritsch and Carlson's box (at most three times its span's secant, the same sign), so
    /// each coordinate runs monotone between neighboring sections. Where a free section's slopes all vanish, that section
    /// is marked in <paramref name="moving"/> as not moving, unless another column's pole moves there.
    /// <para>
    /// Where an end asks curvature (<paramref name="startCurved"/>, <paramref name="endCurved"/>; decision 89711), every
    /// span is the same cubic raised to degree 5 exactly, but the end span, whose first three poles (last three, at the
    /// last section) are set by the section, its derivative and its second derivative as asked: Q0 = A, Q1 = A + h·D/5,
    /// Q2 = 2·Q1 − Q0 + h²·D2/20. Its far end keeps the cubic's value, slope and second derivative.
    /// </para>
    /// </summary>
    private static H4[,] MonotoneGrid(Column column, double[] v, Frame frame, double startScale, double endScale,
                                      bool startFixed, bool endFixed, bool[] moving, double still, bool startCurved = false, bool endCurved = false)
    {
        var k = column.Curves.Length;
        var spans = k - 1;
        var count = column.Curves[0].Poles.Length;
        var degree = startCurved || endCurved ? 5 : 3;
        var grid = new H4[count, degree * spans + 1];
        Span<double> h = stackalloc double[spans];
        for (int s = 0; s < spans; s++)
            h[s] = v[s + 1] - v[s];
        Span<double> y = stackalloc double[k];
        Span<double> m = stackalloc double[k];
        var a = new H4[k];
        var slopes = new H4[k];
        for (int i = 0; i < count; i++)
        {
            for (int s = 0; s < k; s++)
                a[s] = frame.In(column.Curves[s].Poles[i]);
            Array.Clear(slopes);
            for (int c = 0; c < 4; c++)
            {
                for (int s = 0; s < k; s++)
                    y[s] = Component(a[s], c);
                Slopes(y, h, m, startFixed, endFixed);
                for (int s = 0; s < k; s++)
                    slopes[s] = With(slopes[s], c, m[s]);
            }
            if (startFixed)
                slopes[0] = frame.In(startScale * column.Derivatives[0]![i]);
            if (endFixed)
                slopes[k - 1] = frame.In(endScale * column.Derivatives[k - 1]![i]);
            for (int s = 0; s < k; s++)
                if (Math.Abs(slopes[s].X) > still || Math.Abs(slopes[s].Y) > still || Math.Abs(slopes[s].Z) > still || Math.Abs(slopes[s].W) > still)
                    moving[s] = true;
            // The sections' own poles exactly; the handles their offsets taken out of the frame (a derivative's origin
            // term is its weight's slope)
            for (int s = 0; s < spans; s++)
            {
                var (from, to) = (column.Curves[s].Poles[i], column.Curves[s + 1].Poles[i]);
                var (leave, arrive) = (from + (h[s] / 3) * frame.Out(slopes[s]), to - (h[s] / 3) * frame.Out(slopes[s + 1]));
                if (degree == 3)
                {
                    (grid[i, 3 * s], grid[i, 3 * s + 1], grid[i, 3 * s + 2]) = (from, leave, arrive);
                    continue;
                }
                // The cubic raised to degree 5: Q_i = Σ_j C(3, j)·C(2, i − j) / C(5, i) · P_j
                var q = 5 * s;
                grid[i, q] = from;
                grid[i, q + 1] = 0.4 * from + 0.6 * leave;
                grid[i, q + 2] = 0.1 * from + 0.6 * leave + 0.3 * arrive;
                grid[i, q + 3] = 0.3 * leave + 0.6 * arrive + 0.1 * to;
                grid[i, q + 4] = 0.6 * arrive + 0.4 * to;
                // An end asking curvature: its derivative and second derivative there exactly (S_vv = A_vv / w where
                // w_v = w_vv = 0), scaled as the weight search scales them (by the share and its square)
                var square = h[s] * h[s] / 20;
                if (s == 0 && startCurved)
                {
                    var first = from + (h[s] / 5) * frame.Out(slopes[0]);
                    grid[i, q + 1] = first;
                    grid[i, q + 2] = 2 * first - from + (square * startScale * startScale) * column.SecondDerivatives[0]![i];
                }
                if (s == spans - 1 && endCurved)
                {
                    var last = to - (h[s] / 5) * frame.Out(slopes[k - 1]);
                    grid[i, q + 4] = last;
                    grid[i, q + 3] = 2 * last - to + (square * endScale * endScale) * column.SecondDerivatives[k - 1]![i];
                }
            }
            grid[i, degree * spans] = column.Curves[k - 1].Poles[i];
        }
        return grid;
    }

    private static double Component(H4 h, int c) => c switch { 0 => h.X, 1 => h.Y, 2 => h.Z, _ => h.W };

    private static H4 With(H4 h, int c, double value) => c switch
    {
        0 => h with { X = value },
        1 => h with { Y = value },
        2 => h with { Z = value },
        _ => h with { W = value },
    };

    /// <summary>
    /// One coordinate's slopes at the sections (see <see cref="MonotoneGrid"/>): Fritsch and Butland within, pchip's
    /// three-point slope at the ends (the secant for two sections), each free one then kept within Fritsch and Carlson's
    /// box of its spans. A fixed end's slope is left for the caller.
    /// </summary>
    private static void Slopes(ReadOnlySpan<double> y, ReadOnlySpan<double> h, Span<double> m, bool startFixed, bool endFixed)
    {
        var k = y.Length;
        var spans = k - 1;
        Span<double> d = stackalloc double[spans];
        for (int s = 0; s < spans; s++)
            d[s] = (y[s + 1] - y[s]) / h[s];
        if (spans == 1)
        {
            m[0] = m[1] = d[0];
            return;
        }
        for (int s = 1; s < k - 1; s++)
        {
            var (h0, h1) = (h[s - 1], h[s]);
            m[s] = d[s - 1] * d[s] <= 0 ? 0 : 3 * (h0 + h1) / ((2 * h1 + h0) / d[s - 1] + (h1 + 2 * h0) / d[s]);
        }
        m[0] = EndSlope(h[0], h[1], d[0], d[1]);
        m[k - 1] = EndSlope(h[spans - 1], h[spans - 2], d[spans - 1], d[spans - 2]);
        // The box: each free slope at most three times each of its spans' secants, of their sign
        for (int s = 0; s < k; s++)
        {
            if ((s == 0 && startFixed) || (s == k - 1 && endFixed))
                continue;
            for (int side = 0; side < 2; side++)
            {
                var span = side == 0 ? s - 1 : s;
                if (span < 0 || span >= spans)
                    continue;
                if (d[span] == 0 || Math.Sign(m[s]) != Math.Sign(d[span]))
                    m[s] = 0;
                else if (Math.Abs(m[s]) > 3 * Math.Abs(d[span]))
                    m[s] = 3 * d[span];
            }
        }
    }

    // pchip's slope at an end, from its span's secant d0 and the next's d1 (h0 and h1 their lengths)
    private static double EndSlope(double h0, double h1, double d0, double d1)
    {
        var m = ((2 * h0 + h1) * d0 - h0 * d1) / (h0 + h1);
        if (Math.Sign(m) != Math.Sign(d0))
            return 0;
        if (Math.Sign(d0) != Math.Sign(d1) && Math.Abs(m) > Math.Abs(3 * d0))
            return 3 * d0;
        return m;
    }

    /// <summary>
    /// For a <see cref="LoftInterpolation.NoOvershoot"/> loft's end with a condition: the largest weight at which the end's
    /// slope stays within Fritsch and Carlson's box of its span (at most three times the span's secant, of its sign) in
    /// every coordinate of the loft's frame, so each pole's way keeps between the span's sections; null where no weight
    /// does (the condition leaves against the way the section's neighbor lies, in some coordinate).
    /// </summary>
    private static double? WeightWithoutOvershoot(Column[] columns, double[] v, Frame frame, int s, double weight)
    {
        var k = columns[0].Curves.Length;
        var next = s == 0 ? 1 : k - 2;
        var h = Math.Abs(v[s] - v[next]);
        // The derivative points along the loft (forwards at both ends); the secant likewise, from the end to its neighbor
        // at the start, from the neighbor to the end at the end
        double largest = double.PositiveInfinity;
        foreach (var column in columns)
            for (int i = 0; i < column.Curves[0].Poles.Length; i++)
            {
                var (here, there) = (frame.In(column.Curves[s].Poles[i]), frame.In(column.Curves[next].Poles[i]));
                var secant = s == 0 ? (1 / h) * (there - here) : (1 / h) * (here - there);
                var d = frame.In(column.Derivatives[s]![i]);
                var size = Math.Sqrt(d.X * d.X + d.Y * d.Y + d.Z * d.Z);
                for (int c = 0; c < 3; c++)
                {
                    var (dc, sc) = (Component(d, c), Component(secant, c));
                    if (Math.Abs(dc) <= 1e-9 * size)
                        continue;
                    if (!(dc * sc > 0))
                        return null;
                    largest = Math.Min(largest, 3 * sc / dc * weight);
                }
            }
        return double.IsFinite(largest) ? largest : null;
    }

    /// <summary>A weight rounded down to three figures, so the weight said is one that keeps what it says.</summary>
    private static double Down(double x)
    {
        var step = Math.Pow(10, Math.Floor(Math.Log10(x)) - 2);
        return Math.Floor(x / step) * step;
    }

    /// <summary>A condition's weight, or null for a free end.</summary>
    private static double? WeightOf(SectionCondition condition) => condition switch
    {
        SectionCondition.Perpendicular p => p.Weight,
        SectionCondition.Along a => a.Weight,
        SectionCondition.Tangent t => t.Weight,
        SectionCondition.Curvature c => c.Weight,
        _ => null,
    };

    /// <summary>The refusal of options that conflict, before anything is built (decision 85005).</summary>
    private static void Conflicts(ModelLoftOptions options)
    {
        var conditioned = options.Start is not SectionCondition.Free || options.End is not SectionCondition.Free;
        var curvature = options.Start is SectionCondition.Curvature || options.End is SectionCondition.Curvature;
        string? conflict = null;
        if (options.Closed && conditioned)
            conflict = "A closed loft has no ends, so it takes no end conditions: free its Start and End, or open it.";
        else if (options.Closed && options.Interpolation == LoftInterpolation.NoOvershoot)
            conflict = "A NoOvershoot loft keeps between its sections in its frame from its first section to its last, which a closed loft hasn't: make it Smooth or Straight, or open it.";
        else if (options.Interpolation == LoftInterpolation.Straight && conditioned)
            conflict = "A Straight loft runs straight from each section to the next, so it can't leave or arrive along an end condition: make it Smooth or NoOvershoot to keep the condition, or free its ends.";
        // A curvature end (decision 89702) sets the loft's second derivative at its section, which rails set themselves; a
        // NoOvershoot loft takes it in a quintic end span (decision 89711)
        else if (curvature && !options.Rails.IsEmpty)
            conflict = "A loft with rails bends at its ends as its rails do: the rails set its second derivative there, so it can't also match the curvature of faces at an end: make the end Tangent, or loft without rails.";
        if (conflict is not null)
            throw Refusal(ModelingDiagnostics.LoftOptionsConflict, conflict, []);
    }

    /// <summary>
    /// An <see cref="SectionCondition.Along"/> end's direction against its section: refused where it lies within 1e-3 of
    /// the section's plane or points against the loft's way there (the section's normal, turned to the loft's way).
    /// </summary>
    private static void CheckAlong(Section section, int s, SectionCondition condition)
    {
        if (condition is not SectionCondition.Along along)
            return;
        var cosine = along.Direction.Normalized().Dot(section.Normal);
        if (!(cosine >= 1e-3))
            throw Refusal(ModelingDiagnostics.LoftDirectionNotAlong, string.Create(CultureInfo.InvariantCulture,
                $"The direction asked at section {s + 1} {(cosine < 0 ? "points back against the loft's way there" : "lies in the section's plane")} (its cosine with the section's normal, turned the loft's way, is {cosine:G3}), so the loft can't leave or arrive along it."),
                [("section", s), ("cosine", cosine)], section.Given);
        // An open section (decision 88003): nor along its own tangent anywhere, where the loft would leave it edge on
        if (!section.Open)
            return;
        var d = along.Direction.Normalized();
        foreach (var piece in section.Pieces)
            for (int i = 0; i <= 16; i++)
            {
                var tangent = piece.Tangent(piece.T0 + (piece.T1 - piece.T0) * i / 16);
                var angle = Math.Atan2(tangent.Cross(d).Magnitude, Math.Abs(tangent.Dot(d)));
                if (!(angle >= 1e-3))
                    throw Refusal(ModelingDiagnostics.LoftDirectionNotAlong, string.Create(CultureInfo.InvariantCulture,
                        $"The direction asked at section {s + 1} runs along the section itself ({angle:G3} rad from its tangent), so the loft can't leave or arrive along it."),
                        [("section", s), ("angle", angle)], section.Given);
            }
    }
}
