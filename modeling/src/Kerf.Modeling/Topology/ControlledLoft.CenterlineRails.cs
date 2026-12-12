using System.Globalization;

namespace Kerf.Modeling;

// Rails along a centerline (decisions 89810 and 89811): each rail's point at v is where it crosses the plane square to the
// centerline at v, proved to be once; the rail is written in the centerline's frames (local coordinates, where the
// centerline is straight and the sections parallel), and the loft's rails applied there as on any straight loft, before the
// loft is carried along the centerline.
internal static partial class ControlledLoft
{
    // The most spans of a rail the crossing proof (decision 89811) tries, all told, before the loft is refused as unproved
    private const int MostRailProofSpans = 1 << 14;
    // The local rail's degree where it isn't a line in local coordinates (as the bend's fitted bands, decision 89802)
    private const int RailFitDegree = 5;

    /// <summary>
    /// A rail's place along a centerline (decision 89811): breakpoints of its parameter, each with the v of the plane square
    /// to the centerline that crosses the rail there, between which the rail is proved to cross each such plane once.
    /// </summary>
    private sealed class RailAlong
    {
        public required RailPath Rail { get; init; }
        public List<(double T, double V)> Breaks { get; } = [];
        // The rail's points evaluated in seeking its crossings: the rail's fit counts them for its work limit (MostFitWork)
        public long Evaluations { get; set; }
    }

    /// <summary>The loft's frame on its centerline at v.</summary>
    private static Frame FrameAtV(CenterlinePath path, double v)
    {
        var band = path.BandAt(v);
        return FramesAt(band, [band.LambdaAt(v)])[0];
    }

    /// <summary>A rail's point and its derivative by its parameter, from its homogeneous pieces.</summary>
    private static (Point3D P, Vector3D D) RailAt(RailPath rail, double t)
    {
        var n = rail.Pieces.Count;
        var k = Math.Clamp((int)Math.Floor(t), 0, n - 1);
        var piece = rail.Pieces[k];
        var tau = Math.Clamp(t - k, 0, 1);
        var (h, d) = (piece.Evaluate(tau), piece.Evaluate(tau, 1));
        var p = h.Point;
        return (p, new Vector3D(d.X - p.X * d.W, d.Y - p.Y * d.W, d.Z - p.Z * d.W) / h.W);
    }

    /// <summary>A root of f between a and b, where f(a) and f(b) differ in sign: the Illinois variant of the false position.</summary>
    private static double RootBetween(Func<double, double> f, double a, double b, double fa, double fb)
    {
        var side = 0;
        for (int step = 0; step < 200 && Math.Abs(b - a) > 1e-15 * Math.Max(1, Math.Abs(a)); step++)
        {
            var m = (a * fb - b * fa) / (fb - fa);
            if (!(m > Math.Min(a, b) && m < Math.Max(a, b)))
                m = (a + b) / 2;
            var fm = f(m);
            if (fm == 0)
                return m;
            if (fm * fb < 0)
            {
                (a, fa) = (b, fb);
                side = side == -1 ? side : -1;
            }
            else if (side == 1)
                fa /= 2;
            else
                side = 1;
            (b, fb) = (m, fm);
        }
        return Math.Abs(fa) < Math.Abs(fb) ? a : b;
    }

    /// <summary>
    /// Where the planes square to the centerline between lo and hi first cross a point: the first v past lo at which the
    /// point is no longer ahead of the plane there, sixteen samples then the false position. Behind, where the point lies
    /// behind the plane at lo already (past rounding); none where it is ahead of every plane to hi.
    /// </summary>
    private static (bool Behind, double? V) PlaneFoot(CenterlinePath path, Point3D p, double lo, double hi, double size)
    {
        double H(double w)
        {
            var f = FrameAtV(path, w);
            return (p - f.Origin).Dot(f.E3);
        }
        var zero = 1e-12 * Math.Max(1, size);
        var (a, fa) = (lo, H(lo));
        if (fa < -zero)
            return (true, null);
        if (fa <= zero)
            return (false, lo);
        const int n = 16;
        for (int i = 1; i <= n; i++)
        {
            var b = i == n ? hi : lo + (hi - lo) * i / n;
            var fb = H(b);
            if (fb <= 0)
                return (false, fb == 0 ? b : RootBetween(H, a, b, fa, fb));
            (a, fa) = (b, fb);
        }
        return (false, null);
    }

    /// <summary>How far the centerline's tangent turns between v = a and b, at most: ∫κ ds, by band.</summary>
    private static double Turning(CenterlinePath path, double a, double b)
    {
        var turn = 0.0;
        foreach (var band in path.Bands)
        {
            var (lo, hi) = (Math.Max(a, band.V0), Math.Min(b, band.V1));
            if (!(hi > lo))
                continue;
            var (l0, l1) = (band.LambdaAt(lo), band.LambdaAt(hi));
            turn += band.Kind switch
            {
                BandKind.Line => 0,
                BandKind.Arc => Math.Abs(band.ArcAngle(l1) - band.ArcAngle(l0)),
                _ => LargestCurvature(band.Piece, band.TOf(l0), band.TOf(l1)) * band.Length * (l1 - l0),
            };
        }
        return turn;
    }

    /// <summary>
    /// Whether a rail's direction over [ta, tb] (within one of its pieces) keeps ahead along the centerline's tangent anywhere
    /// over [a, b] of v (decision 89811): the direction of a rational curve is that of A′W − AW′ (W positive), whose Bernstein
    /// coefficients of degree 2p − 1 on the span are exact from its homogeneous Bézier poles there; each must lie within
    /// 90° less the tangent's turn over [a, b] (∫κ ds) of the tangent at the middle, so their positive blend does too.
    /// </summary>
    private static bool ConeHolds(CenterlinePath path, RailPath rail, double ta, double tb, double a, double b)
    {
        var n = rail.Pieces.Count;
        var k = Math.Clamp((int)Math.Floor(ta), 0, n - 1);
        var piece = rail.Pieces[k];
        var p = piece.Degree;
        if (p < 1)
            return false;
        var (ua, ub) = (Math.Clamp(ta - k, 0, 1), Math.Clamp(tb - k, 0, 1));
        var bernstein = new double[p + 1][];
        for (int j = 0; j <= p; j++)
        {
            bernstein[j] = new double[p + 1];
            for (int r = 0; r <= p; r++)
                bernstein[j][r] = Binomial(p, r) * Math.Pow((double)j / p, r) * Math.Pow(1 - (double)j / p, p - r);
        }
        var lu = LoftLu.Of(bernstein)!;
        var values = new H4[p + 1];
        for (int j = 0; j <= p; j++)
            values[j] = piece.Evaluate(ua + (ub - ua) * j / p);
        var poles = lu.Solve(values);
        var tangent = FrameAtV(path, (a + b) / 2).E3;
        var spread = Math.Min(Turning(path, a, b), 2);
        var m = 2 * p - 1;
        var coefficients = new Vector3D[m + 1];
        for (int i = 0; i < p; i++)
            for (int j = 0; j <= p; j++)
            {
                var (step, w) = (poles[i + 1] - poles[i], poles[j]);
                var d = (step.Spatial * w.W - w.Spatial * step.W) * (p * Binomial(p - 1, i) * Binomial(p, j) / Binomial(m, i + j));
                coefficients[i + j] += d;
            }
        foreach (var c in coefficients)
        {
            var size = c.Magnitude;
            if (!(size > 0) || !(c.Dot(tangent) > size * (spread + 1e-12)))
                return false;
        }
        return true;
    }

    /// <summary>
    /// The rail proved to cross each plane square to the centerline once between its first and last crossings (decision
    /// 89811), or refused: <see cref="ModelingDiagnostics.LoftRailCrossesTwice"/>, found where the rail runs back across such
    /// a plane, or not proved within <see cref="BendDepth"/> halvings. Between each two sections the rail's spans (its
    /// pieces' knots) are taken in order, each span's end given its plane (the first past the last span's that crosses it),
    /// and the span proved to keep ahead along the tangent over the planes between (<see cref="ConeHolds"/>); then, with
    /// the loft's reach under the bend's radius (<see cref="ProveBend"/>), each plane's v is increasing along the rail, so
    /// the rail meets each once. A span that isn't proved is halved.
    /// </summary>
    private static RailAlong ProveRail(CenterlinePath path, RailPath rail, double[] v, int count, double size)
    {
        var along = new RailAlong { Rail = rail };
        along.Breaks.Add((rail.At[0], v[0]));
        var work = 0;
        ModelingException Twice(double t, bool found)
        {
            var q = rail.Point(t);
            return Refusal(ModelingDiagnostics.LoftRailCrossesTwice, found
                    ? string.Create(CultureInfo.InvariantCulture, $"Rail {rail.Index + 1} crosses a plane square to the loft's centerline twice near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}): it runs back along the centerline there, so the loft's section square to the centerline would meet it twice. Draw the rail ahead along the centerline all the way, or loft without the centerline.")
                    : string.Create(CultureInfo.InvariantCulture, $"Rail {rail.Index + 1} couldn't be shown to cross each plane square to the loft's centerline once near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}): it runs nearly square to the centerline there. Draw the rail ahead along the centerline all the way, or loft without the centerline."),
                [("rail", rail.Index), ("x", q.X), ("y", q.Y), ("z", q.Z), ("found", found ? 1 : 0)], path.Given, ((IShape)rail.Given.Path).AsShape());
        }
        for (int s = 0; s + 1 < count; s++)
        {
            var (t0, t1) = (rail.At[s], rail.At[s + 1]);
            var cuts = new SortedSet<double> { t0, t1 };
            for (int k = 0; k < rail.Pieces.Count; k++)
            {
                if (k > t0 + 1e-12 && k < t1 - 1e-12)
                    cuts.Add(k);
                foreach (var (u, _) in rail.Pieces[k].InnerKnots())
                    if (k + u > t0 + 1e-12 && k + u < t1 - 1e-12)
                        cuts.Add(k + u);
            }
            var list = cuts.ToList();
            var stack = new Stack<(double Ta, double Tb, int Depth)>();
            for (int i = list.Count - 2; i >= 0; i--)
                stack.Push((list[i], list[i + 1], 0));
            var a = v[s];
            while (stack.Count > 0)
            {
                var (ta, tb, depth) = stack.Pop();
                if (++work > MostRailProofSpans)
                    throw Twice(ta, false);
                double? b;
                if (tb >= t1)
                    b = v[s + 1];
                else
                {
                    var foot = PlaneFoot(path, rail.Point(tb), a, v[s + 1], size);
                    if (foot.Behind)
                        throw Twice(tb, true);
                    b = foot.V;
                }
                if (b is { } end && end > a && ConeHolds(path, rail, ta, tb, a, end))
                {
                    along.Breaks.Add((tb, end));
                    a = end;
                    continue;
                }
                // Found where the rail at the span's middle runs back across its plane
                var tm = (ta + tb) / 2;
                var middle = PlaneFoot(path, rail.Point(tm), a, v[s + 1], size);
                if (middle.Behind)
                    throw Twice(tm, true);
                if (middle.V is { } vm)
                {
                    var (_, d) = RailAt(rail, tm);
                    if (!(d.Dot(FrameAtV(path, vm).E3) > 0))
                        throw Twice(tm, true);
                }
                if (depth >= BendDepth)
                    throw Twice(tm, false);
                stack.Push((tm, tb, depth + 1));
                stack.Push((ta, tm, depth + 1));
            }
        }
        // The rail as drawn, at the loft's v: its crossing with the plane square to the centerline there
        rail.Phi = x => (RailParameterAt(path, along, x, FrameAtV(path, x)), 1);
        return along;
    }

    /// <summary>The rail's parameter where the plane square to the centerline at v (its frame given) crosses it, once.</summary>
    private static double RailParameterAt(CenterlinePath path, RailAlong along, double v, Frame frame)
    {
        var breaks = along.Breaks;
        var i = 0;
        while (i < breaks.Count - 2 && v > breaks[i + 1].V)
            i++;
        var (ta, tb) = (breaks[i].T, breaks[i + 1].T);
        double G(double t)
        {
            along.Evaluations++;
            return (along.Rail.Point(t) - frame.Origin).Dot(frame.E3);
        }
        var (ga, gb) = (G(ta), G(tb));
        if (ga >= 0)
            return ta;
        if (gb <= 0)
            return tb;
        return RootBetween(G, ta, tb, ga, gb);
    }

    /// <summary>
    /// The cubic Hermite hat of section s along the loft (decision 89812): 1 at its v, none at its neighbors' and beyond,
    /// with no slope at all three.
    /// </summary>
    private static double Hat(double x, int s, double[] v, int count)
    {
        if (s > 0 && x > v[s - 1] && x <= v[s])
        {
            var t = (x - v[s - 1]) / (v[s] - v[s - 1]);
            return t * t * (3 - 2 * t);
        }
        if (s + 1 < count && x >= v[s] && x < v[s + 1])
        {
            var t = (x - v[s]) / (v[s + 1] - v[s]);
            return 1 - t * t * (3 - 2 * t);
        }
        return x == v[s] ? 1 : 0;
    }

    /// <summary>
    /// A rail in the centerline's frames, as the rails are applied there (decision 89810): at each v, its crossing with the
    /// plane square to the centerline there, in the frame there (local z none), lifted to z = L·v (L the centerline's
    /// length) so the local loft runs up a straight axis as a plain loft does; through its crossing with each section
    /// exactly (where a section is square only within 1e-7 rad, the difference blended out by the section's
    /// <see cref="Hat"/>). One piece on [0, 1] in v: degree 1 where it is a line in local coordinates (a straight rail on a
    /// line, a coaxial circle on an arc), else degree 5, fitted as the bend's bands are, each stretch between band ends and
    /// the rail's joins on its own, its spans halved until the bound at samples is within <paramref name="tolerance"/>, its
    /// work counted per band against <see cref="MostFitWork"/> (the rails of one band together). Exact (not fitted) where it is within 1e-12 of the size.
    /// </summary>
    private static RailPath LocalRail(CenterlinePath path, RailAlong along, double[] v, int count, Func<int, bool> isTip, bool startConditioned,
                                      bool endConditioned, double size, double tolerance)
    {
        var rail = along.Rail;
        var length = path.Length;
        var zero = 1e-12 * Math.Max(1, size);
        Vector3D Local(Frame frame, Point3D p)
        {
            var (x, y, z) = frame.Of(p);
            return new Vector3D(x, y, z);
        }
        // Each section's crossing against the plane's, where it isn't square to rounding
        var shift = new Vector3D[count];
        for (int s = 0; s < count; s++)
        {
            if (isTip(s))
                continue;
            var frame = FrameAtV(path, v[s]);
            var d = Local(frame, rail.Crossings[s]) - Local(frame, rail.Point(RailParameterAt(path, along, v[s], frame)));
            shift[s] = d.Magnitude <= zero ? default : d;
        }
        Vector3D Target(double x, Frame frame)
        {
            var at = Local(frame, rail.Point(RailParameterAt(path, along, x, frame)));
            for (int s = 0; s < count; s++)
                if (shift[s] != default)
                    at += shift[s] * Hat(x, s, v, count);
            return at;
        }
        // Its derivative along v at an end: the rail's own direction, at the pace that keeps its point in the moving plane
        Vector3D Leaving(double x, Frame frame)
        {
            var band = path.BandAt(x);
            var (sigma, k1, k2) = Motion(band, band.LambdaAt(x), frame);
            var (p, d) = RailAt(rail, RailParameterAt(path, along, x, frame));
            var (px, py, _) = frame.Of(p);
            var u = d * (sigma * (1 - k1 * px - k2 * py) / d.Dot(frame.E3));
            return new Vector3D(u.Dot(frame.E1), u.Dot(frame.E2), 0);
        }
        // The stretches: between band ends, and at the rail's joins and corners (where its faces are cut)
        var cuts = new List<double>();
        foreach (var join in rail.Joins)
        {
            var i = along.Breaks.FindLastIndex(b => b.T <= join);
            var (lo, hi) = (along.Breaks[Math.Max(0, i)].V, along.Breaks[Math.Min(along.Breaks.Count - 1, i + 1)].V);
            if (PlaneFoot(path, rail.Point(join), lo, hi, size).V is { } at)
                cuts.Add(at);
        }
        for (int s = 1; s + 1 < count; s++)
        {
            var k = Math.Round(rail.At[s]);
            if (Math.Abs(rail.At[s] - k) < 1e-9 && k > 0 && k < rail.Pieces.Count
                && Angle(rail.Pieces[(int)k - 1].TangentAt(1), rail.Pieces[(int)k].TangentAt(0)) > AngularTolerance)
                cuts.Add(v[s]);
        }
        // and at the rail's own knots short of C3, where the fit's smooth pieces couldn't follow it closely (as the bend's
        // bands are cut at the centerline's)
        var knotted = new List<double>();
        for (int k = 0; k < rail.Pieces.Count; k++)
        {
            var piece = rail.Pieces[k];
            var sequence = piece.Knots;
            for (int i = piece.Degree + 1; i < sequence.Length - piece.Degree - 1;)
            {
                var j = i;
                while (j + 1 < sequence.Length - piece.Degree - 1 && sequence[j + 1] == sequence[i])
                    j++;
                var t = k + sequence[i];
                if (piece.Degree - (j - i + 1) < 3 && sequence[i] > 0 && sequence[i] < 1 && t > rail.At[0] && t < rail.At[^1])
                {
                    var b = along.Breaks.FindLastIndex(x => x.T <= t);
                    var (lo, hi) = (along.Breaks[Math.Max(0, b)].V, along.Breaks[Math.Min(along.Breaks.Count - 1, b + 1)].V);
                    if (PlaneFoot(path, rail.Point(t), lo, hi, size).V is { } at)
                        knotted.Add(at);
                }
                i = j + 1;
            }
        }
        var ends = new SortedSet<double> { 0, 1 };
        foreach (var band in path.Bands)
            if (band.V1 > 1e-9 && band.V1 < 1 - 1e-9)
                ends.Add(band.V1);
        foreach (var x in cuts.Concat(knotted))
            if (!ends.Any(e => Math.Abs(e - x) <= 1e-9))
                ends.Add(x);
        var stretches = ends.ToList();
        // The work (MostFitWork), each band's own, counted as the bend's is: the centerline's derivatives evaluated (its
        // frames), each weighted (p + 1)² + 36 for a centerline of degree p, the rail's points (its crossings) likewise by
        // the rail's degree, and each interpolation's LU and solve as n²·2
        static double Weight(int degree) => 36 + Math.Pow(1 + degree, 2);
        var railWeight = Weight(rail.Pieces.Max(x => x.Degree));
        double BandWeight(CenterBand band) => Weight((band.Piece.Basis is TrimmedCurve3D cut ? cut.BasisCurve : band.Piece.Basis) switch
        {
            BSplineCurve3D sp => sp.Degree,
            BezierCurve3D z => z.Degree,
            _ => 3,
        });
        (long Centerline, long Rail) Counted(CenterBand band) => (band.Piece.Evaluations, along.Evaluations);
        double Spent(CenterBand band, (long Centerline, long Rail) from) =>
            BandWeight(band) * (band.Piece.Evaluations - from.Centerline) + railWeight * (along.Evaluations - from.Rail);
        ModelingException Inexact(double largest, double x, int poles, bool over)
        {
            var q = rail.Point(RailParameterAt(path, along, x, FrameAtV(path, x)));
            return Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                $"Rail {rail.Index + 1} couldn't be followed along the loft's centerline within {tolerance:G3} mm near ({q.X:G6}, {q.Y:G6}, {q.Z:G6}): it strays {largest:G3} mm from it with {poles} poles there{(over ? ", and fitting it closer would take more work than the fit is allowed" : "")}."),
                [("rail", rail.Index), ("largest", largest), ("tolerance", tolerance)], path.Given, ((IShape)rail.Given.Path).AsShape());
        }

        // A line in local coordinates on every stretch: degree 1, its poles the stretches' ends
        var affine = true;
        var endPoints = new Vector3D[stretches.Count];
        for (int i = 0; i < stretches.Count && affine; i++)
            endPoints[i] = Target(stretches[i], FrameAtV(path, stretches[i]));
        for (int i = 0; i + 1 < stretches.Count && affine; i++)
        {
            var (a, b) = (stretches[i], stretches[i + 1]);
            var band = path.BandAt((a + b) / 2);
            var xs = Enumerable.Range(1, 15).Select(n => a + (b - a) * n / 16.0).Concat(v.Take(count).Where(x => x > a && x < b)).ToArray();
            var from = Counted(band);
            var frames = FramesAt(band, [.. xs.Select(band.LambdaAt)]);
            for (int n = 0; n < xs.Length && affine; n++)
            {
                var f = (xs[n] - a) / (b - a);
                affine = (Target(xs[n], frames[n]) - (endPoints[i] * (1 - f) + endPoints[i + 1] * f)).Magnitude <= zero;
            }
            path.RailWork[band.Index] = path.RailWork.GetValueOrDefault(band.Index) + Spent(band, from);
            if (startConditioned && a == 0 && affine)
                affine = (Leaving(0, FrameAtV(path, 0)) - (endPoints[1] - endPoints[0]) / (b - a)).Magnitude <= zero;
            if (endConditioned && b == 1 && affine)
                affine = (Leaving(1, FrameAtV(path, 1)) - (endPoints[i + 1] - endPoints[i]) / (b - a)).Magnitude <= zero;
        }
        int degree;
        List<double> knots;
        List<H4> poles;
        var exact = true;
        if (affine)
        {
            degree = 1;
            knots = [0, .. stretches, 1];
            poles = [.. endPoints.Select(p => new H4(p.X, p.Y, p.Z, 1))];
        }
        else
        {
            degree = RailFitDegree;
            knots = [.. Enumerable.Repeat(0.0, degree + 1)];
            poles = [];
            for (int i = 0; i + 1 < stretches.Count; i++)
            {
                var (a, b) = (stretches[i], stretches[i + 1]);
                var band = path.BandAt((a + b) / 2);
                var through = v.Take(count).Where(x => x > a + 1e-9 && x < b - 1e-9).ToList();
                var (derivativeStart, derivativeEnd) = (startConditioned && a == 0, endConditioned && b == 1);
                var spans = Math.Max(2, through.Count + 2);
                var inner = Enumerable.Range(1, spans - 1).Select(c => a + (b - a) * c / spans).ToList();
                for (int round = 0; ; round++)
                {
                    var basis = new LoftBasis(degree, [.. Enumerable.Repeat(a, degree + 1), .. inner, .. Enumerable.Repeat(b, degree + 1)]);
                    var sites = basis.Greville();
                    var orders = new int[sites.Length];
                    var taken = new bool[sites.Length];
                    taken[0] = taken[^1] = true;
                    if (derivativeStart)
                        (orders[1], sites[1], taken[1]) = (1, a, true);
                    if (derivativeEnd)
                        (orders[^2], sites[^2], taken[^2]) = (1, b, true);
                    var clash = false;
                    foreach (var x in through)
                    {
                        var nearest = -1;
                        for (int j = 0; j < sites.Length; j++)
                            if (!taken[j] && (nearest < 0 || Math.Abs(sites[j] - x) < Math.Abs(sites[nearest] - x)))
                                nearest = j;
                        if (nearest < 0)
                        {
                            clash = true;
                            break;
                        }
                        (sites[nearest], taken[nearest]) = (x, true);
                    }
                    var from = Counted(band);
                    path.RailWork[band.Index] = path.RailWork.GetValueOrDefault(band.Index) + 2.0 * sites.Length * sites.Length;
                    var lu = clash ? null : LoftLu.Of([.. sites.Select((x, j) => basis.Row(x, orders[j]))]);
                    var (distinct, _) = basis.Distinct();
                    if (lu is not null)
                    {
                        var frames = FramesAt(band, [.. sites.Select(band.LambdaAt)]);
                        var rhs = new H4[sites.Length];
                        for (int j = 0; j < sites.Length; j++)
                        {
                            var p = orders[j] == 0 ? Target(sites[j], frames[j]) : Leaving(sites[j], frames[j]);
                            rhs[j] = new H4(p.X, p.Y, p.Z, orders[j] == 0 ? 1 : 0);
                        }
                        var solved = lu.Solve(rhs);
                        for (int j = 0; j < solved.Length; j++)
                            solved[j] = solved[j] with { W = 1 };
                        (solved[0], solved[^1]) = (rhs[0], rhs[^1]);
                        // The miss at samples within each span
                        var samples = new List<double>();
                        for (int c = 0; c + 1 < distinct.Length; c++)
                            for (int n = 0; n < degree + 3; n++)
                                samples.Add(distinct[c] + (distinct[c + 1] - distinct[c]) * (n + 0.5) / (degree + 3));
                        var sampleFrames = FramesAt(band, [.. samples.Select(band.LambdaAt)]);
                        var spent = Spent(band, from);
                        path.RailWork[band.Index] += spent;
                        var worst = new double[distinct.Length - 1];
                        var largest = 0.0;
                        for (int n = 0; n < samples.Count; n++)
                        {
                            var fit = basis.Evaluate(solved, samples[n]);
                            var miss = (new Vector3D(fit.X, fit.Y, fit.Z) - Target(samples[n], sampleFrames[n])).Magnitude;
                            worst[n / (degree + 3)] = Math.Max(worst[n / (degree + 3)], miss);
                            largest = Math.Max(largest, miss);
                        }
                        if (largest <= tolerance)
                        {
                            exact &= round == 0 && largest <= zero;
                            knots.AddRange(inner);
                            knots.AddRange(Enumerable.Repeat(b, i + 2 == stretches.Count ? degree + 1 : degree));
                            poles.AddRange(i == 0 ? solved : solved.Skip(1));
                            break;
                        }
                        var next = HalvedSpans(inner, new CenterBand { Kind = BandKind.Other, Index = 0, Piece = band.Piece, PieceIndex = 0, T0 = 0, T1 = 1, V0 = a, V1 = b }, degree, [.. worst.Select(x => x > tolerance)]);
                        // The next round's work past the limit is refused now: its evaluations reckoned as this round's,
                        // by its sites and samples
                        var (nextSites, nextSamples) = (next.Count + degree + 1, (next.Count + 1.0) * (degree + 3));
                        var over = path.RailWork[band.Index] + spent * (nextSites + nextSamples) / (sites.Length + (double)samples.Count)
                            + 2.0 * nextSites * nextSites > MostFitWork;
                        if (inner.Count > MostFitSpans || over)
                            throw Inexact(largest, samples[Array.IndexOf(worst, worst.Max()) * (degree + 3)], inner.Count + degree + 1, over);
                        inner = next;
                        continue;
                    }
                    if (inner.Count > MostFitSpans)
                        throw Inexact(double.PositiveInfinity, (a + b) / 2, inner.Count + degree + 1, false);
                    inner = HalvedSpans(inner, new CenterBand { Kind = BandKind.Other, Index = 0, Piece = band.Piece, PieceIndex = 0, T0 = 0, T1 = 1, V0 = a, V1 = b }, degree, null);
                }
            }
        }
        // Lifted to z = L·v: affine, so exact on the poles (Greville's points reproduce v)
        var made = new LoftBasis(degree, [.. knots]);
        var greville = made.Greville();
        var lifted = poles.Select((h, m) => h with { Z = h.Z + length * greville[m] }).ToArray();
        var local = new RailPath
        {
            Index = rail.Index,
            Given = rail.Given,
            Pieces = [new HCurve(degree, [.. knots], lifted)],
            At = [.. v.Take(count)],
            Crossings = [.. Enumerable.Range(0, count).Select(s =>
            {
                var c = path.Frames[s].Of(rail.Crossings[s]);
                return new Point3D(c.X, c.Y, c.Z + length * v[s]);
            })],
            TrimmedStart = rail.TrimmedStart,
            TrimmedEnd = rail.TrimmedEnd,
            Phi = x => (x, 1),
            Rational = false,
            Fitted = !exact,
        };
        local.Joins.AddRange(cuts.Where(x => x > 1e-9 && x < 1 - 1e-9));
        RailKnots(local, v, count);
        return local;
    }

    /// <summary>
    /// The loft's rails applied in the centerline's frames (decision 89810): each column's local grid lifted to z = L·v
    /// (exact on the poles where its weights don't change along the loft, else at one degree more), the local sections'
    /// points and curves too, so the local loft runs up a straight axis; then the rails applied there by
    /// <see cref="ApplyRails"/>, unchanged, in the world's own axes (an end's direction taken into the section's frame);
    /// each rail's report measured there; and the lift taken off again (z set to none where the surface is L·v within
    /// rounding, else less L·v, exactly, at one degree more). Every column is then put on one basis along the loft (the
    /// largest degree, every knot at its least continuity), exactly, as the bend asks. Returns the rails' reports and that
    /// basis, or null where a weight isn't positive.
    /// </summary>
    private static (List<LoftReport.RailReport> Reports, LoftBasis Basis)? RailsInFrame(CenterlinePath path, List<Loop> loops,
        Dictionary<Column, Column> local, List<RailPath> localRails, List<Point3D> halfway, Func<Column, H4[,]> gridOf, LoftBasis vBasis,
        int count, int first, Func<int, bool> isTip, IReadOnlyList<(int Section, SectionCondition End)> ends,
        (Vector3D Axis, double Reach)?[] noses, double[] v, double size, LoftInterpolation rule, FaceCache cache, double startScale, double endScale)
    {
        var length = path.Length;
        Point3D Lift(int s, Point3D p)
        {
            var (x, y, z) = path.Frames[s].Of(p);
            return new Point3D(x, y, z + length * v[s]);
        }
        H4[,] LiftedGrid(H4[,] grid, LoftBasis basis, out LoftBasis made)
        {
            var (across, along) = (grid.GetLength(0), grid.GetLength(1));
            var constant = true;
            for (int i = 0; i < across && constant; i++)
                for (int m = 1; m < along && constant; m++)
                    constant = grid[i, m].W == grid[i, 0].W;
            if (!constant)
            {
                (made, var lifted) = Lifted(grid, basis, length);
                return lifted;
            }
            made = basis;
            var greville = basis.Greville();
            var result = new H4[across, along];
            for (int i = 0; i < across; i++)
                for (int m = 0; m < along; m++)
                    result[i, m] = grid[i, m] with { Z = grid[i, m].Z + length * greville[m] * grid[i, m].W };
            return result;
        }
        // The local loops, lifted
        var liftedLoops = new List<Loop>();
        var pairs = new List<(Column World, Column Local)>();
        foreach (var loop in loops)
        {
            var columns = new Column[loop.Columns.Length];
            for (int j = 0; j < columns.Length; j++)
            {
                var world = loop.Columns[j];
                var own = local[world];
                var grid = LiftedGrid(world.Grid, world.VBasis, out var basis);
                columns[j] = new Column
                {
                    B0 = own.B0, B1 = own.B1, Piece = own.Piece, TA = own.TA, TB = own.TB, Collapsed = own.Collapsed,
                    Curves = [.. own.Curves.Select((c, s) => new HCurve(c.Degree, [.. c.Knots], [.. c.Poles.Select(h => h with { Z = h.Z + length * v[s] * h.W })]))],
                    Derivatives = own.Derivatives, Guess = own.Guess, Grid = grid, VBasis = basis, Cuts = world.Cuts,
                };
                pairs.Add((world, columns[j]));
            }
            var points = new Point3D[loop.Points.GetLength(0), loop.Points.GetLength(1)];
            for (int s = 0; s < points.GetLength(0); s++)
                for (int j = 0; j < points.GetLength(1); j++)
                    points[s, j] = Lift(s + first, loop.Points[s, j]);
            liftedLoops.Add(new Loop { Sections = loop.Sections, C = loop.C, Columns = columns, Points = points, Sliver = loop.Sliver });
        }
        // An end's direction in its section's frame: square is the frame's own axis there (decision 89810)
        var up = new Vector3D(0, 0, 1);
        var localEnds = ends.Select(e => (e.Section, End: e.End switch
        {
            SectionCondition.Perpendicular => (SectionCondition)new SectionCondition.Along(up),
            SectionCondition.Along along => new SectionCondition.Along(path.Frames[e.Section].In(H4.OfVector(along.Direction)).Spatial),
            _ => e.End,
        })).ToList();
        var centers = Enumerable.Range(0, count).Select(s => new Point3D(0, 0, length * v[s])).ToArray();
        // The centers' column: each section's circle's center in its frame (CircleCenter), at its height
        H4[,] CenterGrid(Column column)
        {
            for (int s = 0; s < count; s++)
            {
                var c = column.Curves[s].Poles[0].Point;
                column.Curves[s] = new HCurve(0, [0, 1], [H4.Of(new Point3D(c.X, c.Y, length * v[s]), 1)]);
            }
            return gridOf(column);
        }
        ApplyRails(liftedLoops, localRails, [.. halfway.Select(p => Lift(first, p))], CenterGrid, vBasis, count, first, isTip,
                   centers, Unit, localEnds, length, noses, v, size, cache, startScale, endScale);
        foreach (var (_, column) in pairs)
            if (!WeightsPositive(column.Grid))
                return null;
        var reports = localRails.Select(rail => RailReportOf(rail, localRails, liftedLoops, first, count, v, Unit, size, rule)).ToList();
        // The lift taken off
        foreach (var (_, column) in pairs)
        {
            var (grid, basis, u) = (column.Grid, column.VBasis, column.Basis);
            var (us, _) = u.Distinct();
            var (vs, _) = basis.Distinct();
            var off = 0.0;
            for (int a = 0; a + 1 < us.Length; a++)
                for (int b = 0; b + 1 < vs.Length; b++)
                    foreach (var (fu, fv) in new[] { (0.0, 0.0), (0.3, 0.6), (0.7, 0.2), (0.5, 0.5), (1.0, 1.0) })
                    {
                        var x = vs[b] + (vs[b + 1] - vs[b]) * fv;
                        off = Math.Max(off, Math.Abs(EvalH(grid, u, basis, us[a] + (us[a + 1] - us[a]) * fu, x).Point.Z - length * x));
                    }
            if (off <= 1e-12 * Math.Max(1, size))
            {
                for (int i = 0; i < grid.GetLength(0); i++)
                    for (int m = 0; m < grid.GetLength(1); m++)
                        grid[i, m] = grid[i, m] with { Z = 0 };
            }
            else
                (column.VBasis, column.Grid) = Lifted(grid, basis, -length);
        }
        // One basis along the loft: the largest degree, each knot at the least continuity any column has there
        var degree = pairs.Max(x => x.Local.VBasis.Degree);
        var continuity = new SortedDictionary<double, int>();
        foreach (var (_, column) in pairs)
        {
            var (values, multiplicities) = column.VBasis.Distinct();
            for (int a = 1; a + 1 < values.Length; a++)
            {
                var key = continuity.Keys.FirstOrDefault(x => Math.Abs(x - values[a]) <= 1e-12, double.NaN);
                var c = column.VBasis.Degree - multiplicities[a];
                if (double.IsNaN(key))
                    continuity[values[a]] = c;
                else
                    continuity[key] = Math.Min(continuity[key], c);
            }
        }
        var knots = new List<double>(Enumerable.Repeat(0.0, degree + 1));
        foreach (var (x, c) in continuity)
            knots.AddRange(Enumerable.Repeat(x, Math.Clamp(degree - c, 1, degree)));
        knots.AddRange(Enumerable.Repeat(1.0, degree + 1));
        var common = new LoftBasis(degree, [.. knots]);
        var sites = common.Greville();
        var lu = LoftLu.Of([.. sites.Select(x => common.Row(x, 0))])
            ?? throw Refusal(ModelingDiagnostics.LoftFailed, "The loft's faces beside its rails couldn't be put on one basis along the centerline.", []);
        foreach (var (world, column) in pairs)
        {
            var (grid, basis) = (column.Grid, column.VBasis);
            var made = new H4[grid.GetLength(0), sites.Length];
            var row = new H4[grid.GetLength(1)];
            for (int i = 0; i < grid.GetLength(0); i++)
            {
                for (int m = 0; m < row.Length; m++)
                    row[m] = grid[i, m];
                var solved = lu.Solve([.. sites.Select(x => basis.Evaluate(row, x))]);
                for (int m = 0; m < sites.Length; m++)
                    made[i, m] = solved[m];
            }
            (world.Grid, world.VBasis, world.UBasis, world.Cuts, world.Plain, world.Rails, world.RailAllowance) =
                (made, common, column.UBasis, column.Cuts, column.Plain, column.Rails, column.RailAllowance);
        }
        return (reports, common);
    }

    /// <summary>
    /// How far the loft as made strays from each rail as drawn (decision 89810): the rail's edge (the face boundary at its
    /// crossing) at eight places of each span along the loft and at every section, each to its nearest point on the rail
    /// near the rail's crossing with the plane square to the centerline there (Newton's method from it).
    /// </summary>
    private static double RailDeviation(CenterlinePath path, RailAlong along, List<Loop> loops, int first, int count, double[] v, double size)
    {
        var rail = along.Rail;
        var tol = 1e-7 * Math.Max(1, size);
        foreach (var loop in loops)
        {
            var n = loop.Columns.Length;
            var breaks = loop.Sections[0].Open ? n + 1 : n;
            for (int j = 0; j < breaks; j++)
            {
                if (!(loop.Points[0, j].DistanceTo(rail.Crossings[first]) <= tol))
                    continue;
                var column = loop.Columns[Math.Min(j, n - 1)];
                var side = j == n ? 1.0 : 0.0;
                var (values, _) = column.VBasis.Distinct();
                var places = new List<double>(v.Take(count));
                for (int a = 0; a + 1 < values.Length; a++)
                    for (int m = 0; m < 8; m++)
                        places.Add(values[a] + (values[a + 1] - values[a]) * (m + 0.5) / 8);
                var deviation = 0.0;
                foreach (var x in places)
                {
                    var p = EvalH(column.Grid, column.Basis, column.VBasis, side, x).Point;
                    var t = RailParameterAt(path, along, x, FrameAtV(path, x));
                    var best = rail.Point(t).DistanceTo(p);
                    for (int step = 0; step < 20; step++)
                    {
                        var (q, d) = RailAt(rail, t);
                        if (!(d.Dot(d) > 0))
                            break;
                        var next = Math.Clamp(t + (p - q).Dot(d) / d.Dot(d), rail.At[0], rail.At[^1]);
                        if (Math.Abs(next - t) < 1e-15 * Math.Max(1, Math.Abs(t)))
                            break;
                        t = next;
                        best = Math.Min(best, rail.Point(t).DistanceTo(p));
                    }
                    deviation = Math.Max(deviation, best);
                }
                for (int s = 0; s < count; s++)
                    deviation = Math.Max(deviation, EvalH(column.Grid, column.Basis, column.VBasis, side, v[s]).Point.DistanceTo(rail.Crossings[s]));
                return deviation;
            }
        }
        return double.PositiveInfinity;
    }
}
