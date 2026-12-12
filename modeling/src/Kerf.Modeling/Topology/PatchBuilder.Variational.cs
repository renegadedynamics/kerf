using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>
/// The variational fill (decision 90001): one trimmed B-spline surface of degree 5 over a molded domain, its poles the
/// least thin-plate energy over the domain with the loop's points along each side, and for an edge asked tangent its
/// face's normal square to the surface's way across, held by penalties; solved by a sparse Cholesky factor, on finer grids
/// in turn until one grid's inside moves less than half the tolerance from the last. Three-sided loops (stage 2).
/// </summary>
internal static partial class PatchBuilder
{
    private const int FillDegree = 5;
    // The cells along the parameter box's longer side, coarse first
    private static readonly int[] FillGrids = [8, 12, 16, 24, 32, 48, 64];
    // A domain corner wider than this is narrowed by bowing its sides inward: the thin plate's limit is smooth at a corner
    // up to 90°, and singular past it (decision 90001)
    private const double FillCornerDegrees = 75;
    // Corners turning less than this, or more than 180° less this, are left to the plate (stage 3 merges or refuses them)
    private const double FillStraightDegrees = 10;
    // The thin plate's weight against the boundary's at 8 cells; it falls as the cube of the cell size (decision 90001)
    private const double FillEnergyWeight = 1e-10;
    // The tangency's weight against the boundary's, times the cell size squared
    private const double FillTangentWeight = 1;
    // The energy outside the domain, against inside: keeps the poles there determined
    private const double FillExterior = 1e-6;
    // Points per side held to the loop, spaced closer near the corners
    private const int FillSamples = 1024;
    // The parameter box's margin round the domain, the domain's longer side being 1
    private const double FillMargin = 0.02;
    // The inside compared between grids and checked for folds: points of this grid over the domain's box, those inside
    private const int FillInsideGrid = 40;
    // A pcurve fitted to its side within this, in the domain's units
    private const double FillCurveTolerance = 1e-9;

    /// <summary>Whether the variational fill is tried first for a loop of this many sides, before the plate: three sides,
    /// behind <see cref="PatchOptions.VariationalFirst"/> until its comparison with the plate is ruled on.</summary>
    // Each grid's figures, for probes (set by reflection); null in use
    internal static Action<string>? s_fillTrace;

    private static bool VariationalFor(int sides, PatchOptions options) => options.VariationalFirst && sides == 3 && options.Points.IsEmpty;

    // One run's arc length from its curve's first parameter, by Gauss-Legendre over equal pieces
    private sealed class ArcLength
    {
        private const int Pieces = 32;
        private readonly Curve3D _curve;
        private readonly double _first, _step;
        private readonly double[] _cumulative = new double[Pieces + 1];

        public ArcLength(Curve3D curve, Interval range)
        {
            (_curve, _first, _step) = (curve, range.Minimum, (range.Maximum - range.Minimum) / Pieces);
            for (int i = 0; i < Pieces; i++)
                _cumulative[i + 1] = _cumulative[i] + Integral(_first + i * _step, _first + (i + 1) * _step);
        }

        public double Length => _cumulative[Pieces];

        public double Speed(double t) => _curve.Derivative(t, 1).Magnitude;

        private double Integral(double a, double b)
        {
            var (x, w) = Gauss(8);
            double sum = 0;
            for (int g = 0; g < x.Length; g++)
                sum += w[g] * Speed(a + x[g] * (b - a));
            return sum * (b - a);
        }

        public double At(double t)
        {
            int i = Math.Clamp((int)Math.Floor((t - _first) / _step), 0, Pieces - 1);
            return _cumulative[i] + Integral(_first + i * _step, t);
        }

        // The parameter at arc length s: bisection kept, Newton steps
        public double Inverse(double s)
        {
            double lo = _first, hi = _first + Pieces * _step;
            if (s <= 0)
                return lo;
            if (s >= Length)
                return hi;
            int i = Array.BinarySearch(_cumulative, s);
            if (i < 0)
                i = ~i - 1;
            i = Math.Clamp(i, 0, Pieces - 1);
            (lo, hi) = (_first + i * _step, _first + (i + 1) * _step);
            double t = lo + (s - _cumulative[i]) / Math.Max(1e-300, _cumulative[i + 1] - _cumulative[i]) * _step;
            for (int iteration = 0; iteration < 60; iteration++)
            {
                double f = At(t) - s;
                if (f > 0)
                    hi = t;
                else
                    lo = t;
                double speed = Speed(t);
                double next = speed > 0 ? t - f / speed : 0.5 * (lo + hi);
                if (!(next > lo && next < hi))
                    next = 0.5 * (lo + hi);
                if (Math.Abs(next - t) <= 1e-15 * (1 + Math.Abs(t)))
                    return next;
                t = next;
            }
            return t;
        }
    }

    // A piece of a domain side: one run, from fraction From to To of the side's arc length, and its curve on the domain in
    // the run's own parameter
    private sealed record FillPiece(Run Run, ArcLength Arc, double From, double To, BSplineCurve2D OnDomain);

    // A point the surface is held to: its parameters, the loop's point, and for an edge asked tangent the face's normal and
    // the domain's way across the side there
    private readonly record struct FillSample(int Run, double U, double V, Point3D Target, Vector3D? Normal, double AcrossU, double AcrossV, double Weight);

    // The domain: its outline (anticlockwise, for clipping and inside tests), its parameter box, and the points held
    private sealed record FillDomain(List<Point2D> Outline, double U0, double V0, double Width, double Height, List<FillSample> Samples,
                                     List<FillPiece> Pieces, Point3D Center);

    // A solved grid: the surface's poles (row a along u, column b along v), knots and measures
    private sealed class FillGrid
    {
        public required int Cells { get; init; }
        public required int Nu { get; init; }
        public required int Nv { get; init; }
        public required double[] UKnots { get; init; }
        public required double[] VKnots { get; init; }
        public required Point3D[] Poles { get; init; }
        public double Deviation { get; set; }
        public double Angle { get; set; }
        public double[] RunDeviation { get; set; } = [];

        public Point3D At(double u, double v, out Vector3D du, out Vector3D dv)
        {
            const int p = FillDegree;
            Span<double> bu = stackalloc double[3 * (p + 1)];
            Span<double> bv = stackalloc double[3 * (p + 1)];
            int su = Span(u, UKnots, Nu), sv = Span(v, VKnots, Nv);
            Basis(su, u, UKnots, bu);
            Basis(sv, v, VKnots, bv);
            double x = 0, y = 0, z = 0, xu = 0, yu = 0, zu = 0, xv = 0, yv = 0, zv = 0;
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= p; b++)
                {
                    var q = Poles[(su - p + a) * Nv + (sv - p + b)];
                    double w = bu[a] * bv[b], wu = bu[p + 1 + a] * bv[b], wv = bu[a] * bv[p + 1 + b];
                    (x, y, z) = (x + w * q.X, y + w * q.Y, z + w * q.Z);
                    (xu, yu, zu) = (xu + wu * q.X, yu + wu * q.Y, zu + wu * q.Z);
                    (xv, yv, zv) = (xv + wv * q.X, yv + wv * q.Y, zv + wv * q.Z);
                }
            du = new Vector3D(xu, yu, zu);
            dv = new Vector3D(xv, yv, zv);
            return new Point3D(x, y, z);
        }

        // The point nearest p, by Gauss-Newton steps from (u, v)
        public Point3D NearestTo(Point3D p, double u, double v)
        {
            double u0 = UKnots[0], u1 = UKnots[^1], v0 = VKnots[0], v1 = VKnots[^1];
            var q = At(u, v, out _, out _);
            for (int iteration = 0; iteration < 20; iteration++)
            {
                At(u, v, out var su, out var sv);
                var r = p - q;
                double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv), det = a * c - b * b;
                if (!(Math.Abs(det) > 1e-300))
                    break;
                double ru = su.Dot(r), rv = sv.Dot(r);
                u = Math.Clamp(u + (c * ru - b * rv) / det, u0, u1);
                v = Math.Clamp(v + (a * rv - b * ru) / det, v0, v1);
                var next = At(u, v, out _, out _);
                bool done = next.DistanceTo(q) < 1e-13 * (1 + p.DistanceTo(Point3D.Origin));
                q = next;
                if (done)
                    break;
            }
            return q;
        }
    }

    // ---- The fill ----

    /// <summary>The variational fill of a three-sided loop, measured and finished; null where it doesn't apply (a corner
    /// nearly straight, a cusp, a reflex corner, sides no triangle has) or where it refuses, then with the reason in
    /// <paramref name="refused"/>, for the plate's failure to carry.</summary>
    private static (Face Face, PatchReport Report)? Variational(Loop loop, List<List<Run>> sides, out Diagnostic? refused)
    {
        refused = null;
        var cancel = Cancellation.Current;
        if (Domain(loop, sides) is not { } domain)
            return null;
        bool tangent = loop.Runs.Any(r => r.Support is not null);
        double tolerance = loop.Tolerance, angular = loop.Options.AngularTolerance.Degrees;
        var inside = InsidePoints(domain);
        long started = System.Diagnostics.Stopwatch.GetTimestamp();
        FillGrid? previous = null;
        bool faceFailed = false;
        double settle = double.NaN, lastDeviation = double.NaN, lastAngle = double.NaN;
        foreach (int cells in FillGrids)
        {
            cancel.ThrowIfCancellationRequested();
            if (Solved(domain, cells, tangent, loop.Runs.Count, cancel) is not { } grid)
            {
                refused = Diagnostic.Error(ModelingDiagnostics.PatchFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's variational surface couldn't be solved at {cells} cells: its system isn't positive definite in working precision."))
                    .WithValue("cells", cells);
                return null;
            }
            (lastDeviation, lastAngle) = (grid.Deviation, grid.Angle);
            double move = double.NaN;
            if (s_fillTrace is { } trace && previous is not null)
            {
                move = 0;
                foreach (var (_, _, u, v) in inside)
                {
                    var p = grid.At(u, v, out _, out _);
                    move = Math.Max(move, previous.NearestTo(p, u, v).DistanceTo(p));
                }
            }
            s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"cells {cells} ({grid.Nu}x{grid.Nv} poles) deviation {grid.Deviation / tolerance:G3} T angle {grid.Angle:G3} move {move / tolerance:G3} T at {System.Diagnostics.Stopwatch.GetElapsedTime(started).TotalMilliseconds:F0} ms"));
            bool within = grid.Deviation <= tolerance / 2 && !(grid.Angle > angular / 2);
            if (previous is not null && within && previous.Deviation <= tolerance && !(previous.Angle > angular))
            {
                settle = 0;
                foreach (var (_, _, u, v) in inside)
                {
                    var p = grid.At(u, v, out _, out _);
                    settle = Math.Max(settle, previous.NearestTo(p, u, v).DistanceTo(p));
                }
                if (settle <= tolerance * SettledTolerance)
                {
                    if (Folded(grid, inside) is { } fold)
                    {
                        refused = Diagnostic.Error(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                            $"The patch's variational surface folds over itself at {Formatting.Point(fold)}: its normal turns back between neighboring points inside."))
                            .WithValue("x", fold.X).WithValue("y", fold.Y).WithValue("z", fold.Z);
                        return null;
                    }
                    if (FaceOf(grid, domain, loop) is not { } face)
                        faceFailed = true;
                    else if (Measured(PatchConstruction.Variational, face, loop) is { } measure && Within(measure.Report, loop))
                        return Finished(measure, face, loop);
                }
            }
            previous = grid;
        }
        if (faceFailed)
        {
            refused = Diagnostic.Error(ModelingDiagnostics.PatchFailed, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface met its loop and settled, but its trimmed face couldn't be made valid."));
            return null;
        }
        refused = settle > tolerance * SettledTolerance && lastDeviation <= tolerance
            ? Diagnostic.Error(ModelingDiagnostics.PatchUnsettled, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface isn't settled by its loop at {FillGrids[^1]} cells: its inside moves {settle:G3} mm from the grid before, more than {tolerance * SettledTolerance:G3} (half its tolerance)."))
                .WithValue("move", settle).WithValue("limit", tolerance * SettledTolerance)
            : Diagnostic.Error(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface is {lastDeviation:G3} mm off its boundary at {FillGrids[^1]} cells{(double.IsNaN(lastAngle) ? "" : $", and up to {lastAngle:G3}° from the faces asked tangent")}, more than its tolerance of {tolerance:G3} mm."))
                .WithValue("deviation", lastDeviation).WithValue("tolerance", tolerance);
        return null;
    }

    // ---- The domain ----

    // The molded domain of a three-sided loop: the triangle whose sides are in proportion to the sides' arc lengths, each
    // side bowed inward on a circular arc where a corner of it is wider than FillCornerDegrees, scaled so its longer
    // extent is 1. Each side is parametrized by its runs' arc length. Null where the fill doesn't apply
    private static FillDomain? Domain(Loop loop, List<List<Run>> sides)
    {
        int n = sides.Count;
        if (n != 3 || !(loop.Area.Magnitude > 0))
            return null;
        var normal = loop.Area.Normalized();
        for (int i = 0; i < n; i++)
        {
            var incoming = sides[(i + n - 1) % n][^1].DirectionAt(1);
            var outgoing = sides[i][0].DirectionAt(0);
            double turn = incoming.AngleTo(outgoing).Degrees;
            if (turn < FillStraightDegrees || turn > 180 - FillStraightDegrees)
                return Declined($"corner {i + 1} turns {turn:G3}°");
            // Reflex: the loop turns the other way about its area's normal there (stage 3)
            if (!(incoming.Cross(outgoing).Dot(normal) > 0))
                return Declined($"corner {i + 1} is reflex");
        }
        var arcs = new Dictionary<Run, ArcLength>();
        foreach (var run in loop.Runs)
            arcs[run] = new ArcLength(run.Curve, run.Range);
        double[] lengths = [.. sides.Select(s => s.Sum(r => arcs[r].Length))];
        if (lengths.Any(l => !(l > 0)) || lengths[0] >= lengths[1] + lengths[2] || lengths[1] >= lengths[0] + lengths[2] || lengths[2] >= lengths[0] + lengths[1])
            return Declined($"the sides' lengths make no triangle");
        // The triangle, anticlockwise: side i from corner i to corner i + 1
        double cosA = (lengths[0] * lengths[0] + lengths[2] * lengths[2] - lengths[1] * lengths[1]) / (2 * lengths[0] * lengths[2]);
        double sinA = Math.Sqrt(Math.Max(0, 1 - cosA * cosA));
        Point2D[] corners = [new(0, 0), new(lengths[0], 0), new(lengths[2] * cosA, lengths[2] * sinA)];
        var angles = new double[n];
        for (int i = 0; i < n; i++)
        {
            var a = corners[(i + 1) % n] - corners[i];
            var b = corners[(i + n - 1) % n] - corners[i];
            angles[i] = Math.Acos(Math.Clamp(a.Dot(b) / (a.Magnitude * b.Magnitude), -1, 1));
        }
        double limit = FillCornerDegrees * Math.PI / 180;
        var bows = new double[n];
        for (int i = 0; i < n; i++)
            bows[i] = Math.Max(0, Math.Max(angles[i] - limit, angles[(i + 1) % n] - limit) / 2);
        // Each side as a function of its fraction: the point and its derivative, raw
        var raw = new List<Func<double, (Point2D P, Vector2D D)>>();
        for (int i = 0; i < n; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % n];
            var chord = b - a;
            double c = chord.Magnitude, beta = bows[i];
            if (beta == 0)
            {
                raw.Add(f => (a + chord * f, chord));
                continue;
            }
            var inward = new Vector2D(-chord.Y / c, chord.X / c);
            double radius = c / (2 * Math.Sin(beta)), h = radius * Math.Cos(beta);
            var o = a + chord * 0.5 - inward * h;
            double a0 = Math.Atan2(a.Y - o.Y, a.X - o.X), a1 = Math.Atan2(b.Y - o.Y, b.X - o.X), d = a1 - a0;
            while (d > Math.PI)
                d -= 2 * Math.PI;
            while (d < -Math.PI)
                d += 2 * Math.PI;
            raw.Add(f => (new Point2D(o.X + radius * Math.Cos(a0 + f * d), o.Y + radius * Math.Sin(a0 + f * d)),
                          new Vector2D(-radius * d * Math.Sin(a0 + f * d), radius * d * Math.Cos(a0 + f * d))));
        }
        // The outline: the corners for straight sides, else each bowed side in 512 chords
        var outlineRaw = new List<Point2D>();
        for (int i = 0; i < n; i++)
        {
            int pieces = bows[i] == 0 ? 1 : 512;
            for (int j = 0; j < pieces; j++)
                outlineRaw.Add(raw[i]((double)j / pieces).P);
        }
        double uMin = outlineRaw.Min(p => p.X), uMax = outlineRaw.Max(p => p.X), vMin = outlineRaw.Min(p => p.Y), vMax = outlineRaw.Max(p => p.Y);
        double scale = 1 / Math.Max(uMax - uMin, vMax - vMin);
        Point2D Scaled(Point2D p) => new((p.X - uMin) * scale, (p.Y - vMin) * scale);
        var outline = outlineRaw.Select(Scaled).ToList();
        var side = raw.Select(f => (Func<double, (Point2D P, Vector2D D)>)(x => { var (p, d) = f(x); return (Scaled(p), d * scale); })).ToList();
        // Each run's piece of its side and its curve on the domain
        var pieces2 = new List<FillPiece>();
        for (int i = 0; i < n; i++)
        {
            double done = 0;
            foreach (var run in sides[i])
            {
                var arc = arcs[run];
                double from = done / lengths[i], to = (done + arc.Length) / lengths[i];
                done += arc.Length;
                var at = side[i];
                double length = arc.Length;
                bool forward = run.Forward;
                (Point2D, Vector2D) Along(double t)
                {
                    double s = arc.At(t) / length, ds = arc.Speed(t) / length;
                    if (!forward)
                        (s, ds) = (1 - s, -ds);
                    var (p, d) = at(from + (to - from) * s);
                    return (p, d * ((to - from) * ds));
                }
                var piece = new FillPiece(run, arc, from, to, Hermite(Along, run.Range.Minimum, run.Range.Maximum, FillCurveTolerance));
                pieces2.Add(piece);
            }
        }
        // The points held: along each side, closer near the corners
        var samples = new List<FillSample>();
        var center = new Point3D(loop.Points.Average(p => p.X), loop.Points.Average(p => p.Y), loop.Points.Average(p => p.Z));
        for (int i = 0; i < n; i++)
        {
            var mine = pieces2.Where(p => sides[i].Contains(p.Run)).ToList();
            for (int j = 0; j < FillSamples; j++)
            {
                double tau = (j + 0.5) / FillSamples, f = 0.5 * (1 - Math.Cos(Math.PI * tau)), weight = 0.5 * Math.PI * Math.Sin(Math.PI * tau) / FillSamples;
                var piece = mine.FirstOrDefault(p => f <= p.To) ?? mine[^1];
                double s = Math.Clamp((f - piece.From) / (piece.To - piece.From), 0, 1);
                var run = piece.Run;
                double t = piece.Arc.Inverse((run.Forward ? s : 1 - s) * piece.Arc.Length);
                var uv = piece.OnDomain.Evaluate(t);
                var across = piece.OnDomain.Derivative(t, 1);
                double m = across.Magnitude;
                var target = run.Curve.Evaluate(t);
                Vector3D? faceNormal = run.Support is { } face ? NormalNear(face, run.SupportEdge, target) : null;
                samples.Add(new FillSample(run.Index, uv.X, uv.Y, target, faceNormal, m > 0 ? -across.Y / m : 0, m > 0 ? across.X / m : 0, weight));
            }
        }
        // Every tangent sample must have its face's normal
        if (samples.Any(s => loop.Runs.First(r => r.Index == s.Run).Support is not null && s.Normal is null))
            return Declined($"a face's normal couldn't be found along its edge");
        double width = 1 + 2 * FillMargin, height = (vMax - vMin) * scale + 2 * FillMargin;
        if ((uMax - uMin) < (vMax - vMin))
            (width, height) = ((uMax - uMin) * scale + 2 * FillMargin, 1 + 2 * FillMargin);
        return new FillDomain(outline, -FillMargin, -FillMargin, width, height, samples, pieces2, center);
    }

    private static FillDomain? Declined(FormattableString why)
    {
        s_fillTrace?.Invoke("declined: " + why.ToString(CultureInfo.InvariantCulture));
        return null;
    }

    // A C1 cubic B-spline through f's points and derivatives at equal steps over [t0, t1] (Hermite), the steps halved until
    // it is within `tolerance` of f between them
    private static BSplineCurve2D Hermite(Func<double, (Point2D P, Vector2D D)> f, double t0, double t1, double tolerance)
    {
        for (int n = 1; ; n *= 2)
        {
            var nodes = new (Point2D P, Vector2D D)[n + 1];
            for (int i = 0; i <= n; i++)
                nodes[i] = f(t0 + (t1 - t0) * i / n);
            double h = (t1 - t0) / n, worst = 0;
            for (int i = 0; i < n && worst <= tolerance; i++)
                foreach (double x in (ReadOnlySpan<double>)[0.25, 0.5, 0.75])
                {
                    double h00 = 2 * x * x * x - 3 * x * x + 1, h10 = x * x * x - 2 * x * x + x, h01 = -2 * x * x * x + 3 * x * x, h11 = x * x * x - x * x;
                    var (p0, d0) = nodes[i];
                    var (p1, d1) = nodes[i + 1];
                    var fitted = new Point2D(h00 * p0.X + h10 * h * d0.X + h01 * p1.X + h11 * h * d1.X, h00 * p0.Y + h10 * h * d0.Y + h01 * p1.Y + h11 * h * d1.Y);
                    worst = Math.Max(worst, fitted.DistanceTo(f(t0 + (i + x) * h).P));
                }
            if (worst <= tolerance || n >= 4096)
            {
                var poles = new List<Point2D> { nodes[0].P, nodes[0].P + nodes[0].D * (h / 3) };
                for (int i = 1; i < n; i++)
                {
                    poles.Add(nodes[i].P - nodes[i].D * (h / 3));
                    poles.Add(nodes[i].P + nodes[i].D * (h / 3));
                }
                poles.Add(nodes[n].P - nodes[n].D * (h / 3));
                poles.Add(nodes[n].P);
                var knots = new double[n + 1];
                var multiplicities = new int[n + 1];
                for (int i = 0; i <= n; i++)
                {
                    knots[i] = i == n ? t1 : t0 + (t1 - t0) * i / n;
                    multiplicities[i] = i == 0 || i == n ? 4 : 2;
                }
                return new BSplineCurve2D([.. poles], knots, multiplicities, 3);
            }
        }
    }

    // The points of a grid over the domain's box that lie inside it
    private static List<(int I, int J, double U, double V)> InsidePoints(FillDomain domain)
    {
        var list = new List<(int, int, double, double)>();
        double u0 = domain.U0 + FillMargin, v0 = domain.V0 + FillMargin, w = domain.Width - 2 * FillMargin, h = domain.Height - 2 * FillMargin;
        for (int i = 1; i < FillInsideGrid; i++)
            for (int j = 1; j < FillInsideGrid; j++)
            {
                double u = u0 + w * i / FillInsideGrid, v = v0 + h * j / FillInsideGrid;
                if (InsideOutline(domain.Outline, u, v))
                    list.Add((i, j, u, v));
            }
        return list;
    }

    private static bool InsideOutline(List<Point2D> outline, double u, double v)
    {
        bool inside = false;
        for (int i = 0, j = outline.Count - 1; i < outline.Count; j = i++)
        {
            var (a, b) = (outline[i], outline[j]);
            if ((a.Y > v) != (b.Y > v) && u < a.X + (v - a.Y) * (b.X - a.X) / (b.Y - a.Y))
                inside = !inside;
        }
        return inside;
    }

    // ---- The system ----

    // The poles of the fill on a grid of `cells` along the box's longer side, and its deviation and angle at the points held
    private static FillGrid? Solved(FillDomain domain, int cells, bool tangent, int runCount, CancellationToken cancel)
    {
        const int p = FillDegree, reach = 2 * p + 1, slots = reach * reach;
        double h = Math.Max(domain.Width, domain.Height) / cells;
        int ku = Math.Max(1, (int)Math.Ceiling(domain.Width / h - 1e-9)), kv = Math.Max(1, (int)Math.Ceiling(domain.Height / h - 1e-9));
        var uKnots = Knots(domain.U0, h, ku);
        var vKnots = Knots(domain.V0, h, kv);
        int nu = ku + p, nv = kv + p, poles = nu * nv, dof = tangent ? 3 : 1;
        var stiffness = new double[(long)poles * slots];
        var coupled = tangent ? new double[poles][] : null;
        var rhs = new double[3][];
        for (int c = 0; c < 3; c++)
            rhs[c] = new double[poles];
        double energy = FillEnergyWeight * Math.Pow(8.0 / cells, 3);

        void Add(int a, int b, double value)
        {
            int ia = a / nv, ja = a % nv, ib = b / nv, jb = b % nv;
            stiffness[(long)a * slots + (ib - ia + p) * reach + (jb - ja + p)] += value;
        }

        // The thin plate over whole cells, as products of the 1D integrals: weight 1 inside, FillExterior outside and on cut
        // cells, whose inside part is added after
        var (gx, gw) = Gauss(p + 1);
        var su = Gram(uKnots, ku, gx, gw);
        var sv = Gram(vKnots, kv, gx, gw);
        var cut = CutCells(domain.Outline, uKnots, vKnots, ku, kv);
        for (int ci = 0; ci < ku; ci++)
        {
            if ((ci & 7) == 0)
                cancel.ThrowIfCancellationRequested();
            for (int cj = 0; cj < kv; cj++)
            {
                bool isCut = cut[ci, cj];
                double weight = energy * (!isCut && InsideOutline(domain.Outline, 0.5 * (uKnots[p + ci] + uKnots[p + ci + 1]), 0.5 * (vKnots[p + cj] + vKnots[p + cj + 1])) ? 1 : FillExterior);
                for (int a = 0; a <= p; a++)
                    for (int b = 0; b <= p; b++)
                    {
                        int row = (ci + a) * nv + (cj + b);
                        for (int a2 = 0; a2 <= p; a2++)
                            for (int b2 = 0; b2 <= p; b2++)
                            {
                                double value = su[ci][2][a, a2] * sv[cj][0][b, b2] + 2 * su[ci][1][a, a2] * sv[cj][1][b, b2] + su[ci][0][a, a2] * sv[cj][2][b, b2];
                                stiffness[(long)row * slots + (a2 - a + p) * reach + (b2 - b + p)] += weight * value;
                            }
                    }
                if (isCut)
                    CutCell(domain.Outline, uKnots, vKnots, ci, cj, nv, energy * (1 - FillExterior), Add);
            }
        }

        // The points held, and the tangency
        Span<double> bu = stackalloc double[3 * (p + 1)];
        Span<double> bv = stackalloc double[3 * (p + 1)];
        Span<double> values = stackalloc double[(p + 1) * (p + 1)];
        Span<double> across = stackalloc double[(p + 1) * (p + 1)];
        Span<int> index = stackalloc int[(p + 1) * (p + 1)];
        foreach (var sample in domain.Samples)
        {
            int spanU = Span(sample.U, uKnots, nu), spanV = Span(sample.V, vKnots, nv);
            Basis(spanU, sample.U, uKnots, bu);
            Basis(spanV, sample.V, vKnots, bv);
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= p; b++)
                {
                    int l = a * (p + 1) + b;
                    values[l] = bu[a] * bv[b];
                    across[l] = sample.AcrossU * bu[p + 1 + a] * bv[b] + sample.AcrossV * bu[a] * bv[p + 1 + b];
                    index[l] = (spanU - p + a) * nv + (spanV - p + b);
                }
            var q = sample.Target - domain.Center;
            for (int l = 0; l < values.Length; l++)
            {
                double wl = sample.Weight * values[l];
                rhs[0][index[l]] += wl * q.X;
                rhs[1][index[l]] += wl * q.Y;
                rhs[2][index[l]] += wl * q.Z;
                for (int m = 0; m < values.Length; m++)
                    Add(index[l], index[m], wl * values[m]);
            }
            if (coupled is not null && sample.Normal is { } normal)
            {
                double wg = FillTangentWeight * sample.Weight / ((double)cells * cells);
                double[] nc = [normal.X, normal.Y, normal.Z];
                for (int l = 0; l < values.Length; l++)
                {
                    int a = index[l], ia = a / nv, ja = a % nv;
                    for (int m = 0; m < values.Length; m++)
                    {
                        int b = index[m], ib = b / nv, jb = b % nv;
                        var block = coupled[b] ??= new double[slots * 9];
                        int at = ((ia - ib + p) * reach + (ja - jb + p)) * 9;
                        double g = wg * across[l] * across[m];
                        for (int c1 = 0; c1 < 3; c1++)
                            for (int c2 = 0; c2 < 3; c2++)
                                block[at + 3 * c1 + c2] += g * nc[c1] * nc[c2];
                    }
                }
            }
        }

        // The order: nested dissection of the pole grid, x, y and z of a pole together where coupled
        var rank = Dissected(nu, nv, p);
        int n = poles * dof;
        var starts = new int[n + 1];
        var rows = new List<int>(n * 64);
        var entries = new List<double>(n * 64);
        var order = new int[poles];
        for (int a = 0; a < poles; a++)
            order[rank[a]] = a;
        for (int r = 0; r < poles; r++)
        {
            int q = order[r], iq = q / nv, jq = q % nv;
            for (int c = 0; c < dof; c++)
            {
                int column = dof * r + c;
                for (int di = -p; di <= p; di++)
                    for (int dj = -p; dj <= p; dj++)
                    {
                        int i = iq + di, j = jq + dj;
                        if (i < 0 || j < 0 || i >= nu || j >= nv)
                            continue;
                        int other = i * nv + j, slot = (di + p) * reach + (dj + p);
                        for (int c2 = 0; c2 < dof; c2++)
                        {
                            int row = dof * rank[other] + c2;
                            if (row > column)
                                continue;
                            double value = c2 == c ? stiffness[(long)q * slots + slot] : 0;
                            if (coupled?[q] is { } block)
                                value += block[slot * 9 + 3 * c2 + c];
                            if (value != 0 || row == column)
                            {
                                rows.Add(row);
                                entries.Add(value);
                            }
                        }
                    }
                starts[column + 1] = rows.Count;
            }
        }
        if (SparseCholesky.Factor(n, starts, [.. rows], [.. entries], cancel) is not { } factor)
            return null;

        // y = A x, in the pole's own numbering
        void Multiply(double[] x, double[] y)
        {
            Array.Clear(y);
            for (int q = 0; q < poles; q++)
            {
                int iq = q / nv, jq = q % nv;
                for (int di = -p; di <= p; di++)
                    for (int dj = -p; dj <= p; dj++)
                    {
                        int i = iq + di, j = jq + dj;
                        if (i < 0 || j < 0 || i >= nu || j >= nv)
                            continue;
                        int other = i * nv + j, slot = (di + p) * reach + (dj + p);
                        double k = stiffness[(long)q * slots + slot];
                        for (int c = 0; c < dof; c++)
                            y[dof * other + c] += k * x[dof * q + c];
                        if (coupled?[q] is { } block)
                            for (int c2 = 0; c2 < 3; c2++)
                                for (int c = 0; c < 3; c++)
                                    y[3 * other + c2] += block[slot * 9 + 3 * c2 + c] * x[3 * q + c];
                    }
            }
        }
        double[] Solve(double[] b)
        {
            var permuted = new double[n];
            double[] Apply(double[] right)
            {
                for (int a = 0; a < poles; a++)
                    for (int c = 0; c < dof; c++)
                        permuted[dof * rank[a] + c] = right[dof * a + c];
                factor.Solve(permuted);
                var x = new double[n];
                for (int a = 0; a < poles; a++)
                    for (int c = 0; c < dof; c++)
                        x[dof * a + c] = permuted[dof * rank[a] + c];
                return x;
            }
            var solution = Apply(b);
            var product = new double[n];
            // Two rounds of refinement against the system as assembled: the boundary's penalty makes it stiff
            for (int round = 0; round < 2; round++)
            {
                Multiply(solution, product);
                var residual = new double[n];
                for (int i = 0; i < n; i++)
                    residual[i] = b[i] - product[i];
                var correction = Apply(residual);
                for (int i = 0; i < n; i++)
                    solution[i] += correction[i];
            }
            return solution;
        }
        var result = new Point3D[poles];
        if (dof == 3)
        {
            var b = new double[n];
            for (int a = 0; a < poles; a++)
                (b[3 * a], b[3 * a + 1], b[3 * a + 2]) = (rhs[0][a], rhs[1][a], rhs[2][a]);
            var x = Solve(b);
            for (int a = 0; a < poles; a++)
                result[a] = domain.Center + new Vector3D(x[3 * a], x[3 * a + 1], x[3 * a + 2]);
        }
        else
        {
            var x = Solve(rhs[0]);
            var y = Solve(rhs[1]);
            var z = Solve(rhs[2]);
            for (int a = 0; a < poles; a++)
                result[a] = domain.Center + new Vector3D(x[a], y[a], z[a]);
        }
        var grid = new FillGrid { Cells = cells, Nu = nu, Nv = nv, UKnots = uKnots, VKnots = vKnots, Poles = result };
        // Its deviation and angle at the points held, each run's apart
        var runDeviation = new double[runCount];
        double angle = double.NaN;
        foreach (var sample in domain.Samples)
        {
            var at = grid.At(sample.U, sample.V, out var du, out var dv);
            runDeviation[sample.Run] = Math.Max(runDeviation[sample.Run], at.DistanceTo(sample.Target));
            if (sample.Normal is { } nf)
            {
                var ns = du.Cross(dv);
                angle = Math.Max(double.IsNaN(angle) ? 0 : angle, ns.Magnitude > 0 ? LineAngle(ns, nf) : 90);
            }
        }
        grid.RunDeviation = runDeviation;
        grid.Deviation = runDeviation.Max();
        grid.Angle = angle;
        return grid;
    }

    // Uniform knots from `first` in steps of h, `cells` of them, the ends of multiplicity degree + 1
    private static double[] Knots(double first, double h, int cells)
    {
        const int p = FillDegree;
        var knots = new double[cells + 2 * p + 1];
        for (int i = 0; i < knots.Length; i++)
            knots[i] = first + h * Math.Clamp(i - p, 0, cells);
        return knots;
    }

    // Each cell's 1D integrals of the basis functions' products, value, first and second derivatives: [cell][order][a, b]
    private static double[][][,] Gram(double[] knots, int cells, double[] gx, double[] gw)
    {
        const int p = FillDegree;
        var result = new double[cells][][,];
        Span<double> b = stackalloc double[3 * (p + 1)];
        for (int c = 0; c < cells; c++)
        {
            double a0 = knots[p + c], a1 = knots[p + c + 1];
            var orders = new double[3][,];
            for (int o = 0; o < 3; o++)
                orders[o] = new double[p + 1, p + 1];
            for (int g = 0; g < gx.Length; g++)
            {
                double u = a0 + gx[g] * (a1 - a0), w = gw[g] * (a1 - a0);
                Basis(p + c, u, knots, b);
                for (int o = 0; o < 3; o++)
                    for (int i = 0; i <= p; i++)
                        for (int j = 0; j <= p; j++)
                            orders[o][i, j] += w * b[o * (p + 1) + i] * b[o * (p + 1) + j];
            }
            result[c] = orders;
        }
        return result;
    }

    // The cells the outline passes through (its segments' boxes, so a few more than it cuts)
    private static bool[,] CutCells(List<Point2D> outline, double[] uKnots, double[] vKnots, int ku, int kv)
    {
        const int p = FillDegree;
        var cut = new bool[ku, kv];
        double u0 = uKnots[p], v0 = vKnots[p], h = uKnots[p + 1] - uKnots[p];
        for (int i = 0; i < outline.Count; i++)
        {
            var (a, b) = (outline[i], outline[(i + 1) % outline.Count]);
            int i0 = Math.Clamp((int)Math.Floor((Math.Min(a.X, b.X) - u0) / h), 0, ku - 1), i1 = Math.Clamp((int)Math.Floor((Math.Max(a.X, b.X) - u0) / h), 0, ku - 1);
            int j0 = Math.Clamp((int)Math.Floor((Math.Min(a.Y, b.Y) - v0) / h), 0, kv - 1), j1 = Math.Clamp((int)Math.Floor((Math.Max(a.Y, b.Y) - v0) / h), 0, kv - 1);
            for (int ci = i0; ci <= i1; ci++)
                for (int cj = j0; cj <= j1; cj++)
                    cut[ci, cj] = true;
        }
        return cut;
    }

    // The thin plate over the part of a cut cell inside the domain: the outline clipped to the cell (Sutherland-Hodgman),
    // fan-triangulated with signed areas, each triangle by collapsed Gauss-Legendre exact for the integrand's degree
    private static void CutCell(List<Point2D> outline, double[] uKnots, double[] vKnots, int ci, int cj, int nv, double weight, Action<int, int, double> add)
    {
        const int p = FillDegree, local = (p + 1) * (p + 1);
        double s0 = uKnots[p + ci], s1 = uKnots[p + ci + 1], t0 = vKnots[p + cj], t1 = vKnots[p + cj + 1];
        var piece = Clipped(outline, s0, s1, t0, t1);
        if (piece.Count < 3)
            return;
        var (qx, qw) = Gauss(2 * p + 1);
        Span<double> bu = stackalloc double[3 * (p + 1)];
        Span<double> bv = stackalloc double[3 * (p + 1)];
        Span<double> uu = stackalloc double[local];
        Span<double> uv = stackalloc double[local];
        Span<double> vv = stackalloc double[local];
        var sum = new double[local * local];
        for (int f = 1; f + 1 < piece.Count; f++)
        {
            Point2D a = piece[0], b = piece[f], c = piece[f + 1];
            double det = (b.X - a.X) * (c.Y - a.Y) - (c.X - a.X) * (b.Y - a.Y);
            if (det == 0)
                continue;
            for (int g = 0; g < qx.Length; g++)
                for (int k = 0; k < qx.Length; k++)
                {
                    double xi = qx[g], eta = qx[k];
                    double s = a.X + xi * (b.X - a.X) + xi * eta * (c.X - b.X), t = a.Y + xi * (b.Y - a.Y) + xi * eta * (c.Y - b.Y);
                    double w = qw[g] * qw[k] * xi * det;
                    Basis(p + ci, Math.Clamp(s, s0, s1), uKnots, bu);
                    Basis(p + cj, Math.Clamp(t, t0, t1), vKnots, bv);
                    for (int i = 0; i <= p; i++)
                        for (int j = 0; j <= p; j++)
                        {
                            int l = i * (p + 1) + j;
                            uu[l] = bu[2 * (p + 1) + i] * bv[j];
                            uv[l] = bu[p + 1 + i] * bv[p + 1 + j];
                            vv[l] = bu[i] * bv[2 * (p + 1) + j];
                        }
                    for (int l = 0; l < local; l++)
                        for (int m = 0; m < local; m++)
                            sum[l * local + m] += w * (uu[l] * uu[m] + 2 * uv[l] * uv[m] + vv[l] * vv[m]);
                }
        }
        for (int l = 0; l < local; l++)
        {
            int a = (ci + l / (p + 1)) * nv + (cj + l % (p + 1));
            for (int m = 0; m < local; m++)
                add(a, (ci + m / (p + 1)) * nv + (cj + m % (p + 1)), weight * sum[l * local + m]);
        }
    }

    // A polygon clipped to an axis-aligned rectangle (Sutherland-Hodgman); for a polygon that isn't convex the result may
    // carry zero-area bridges along the rectangle's sides, which signed integration cancels
    private static List<Point2D> Clipped(List<Point2D> polygon, double s0, double s1, double t0, double t1)
    {
        var current = polygon;
        for (int side = 0; side < 4 && current.Count > 0; side++)
        {
            bool In(Point2D q) => side switch { 0 => q.X >= s0, 1 => q.X <= s1, 2 => q.Y >= t0, _ => q.Y <= t1 };
            Point2D Crossing(Point2D a, Point2D b)
            {
                double f = side switch { 0 => (s0 - a.X) / (b.X - a.X), 1 => (s1 - a.X) / (b.X - a.X), 2 => (t0 - a.Y) / (b.Y - a.Y), _ => (t1 - a.Y) / (b.Y - a.Y) };
                double x = a.X + f * (b.X - a.X), y = a.Y + f * (b.Y - a.Y);
                return side switch { 0 => new(s0, y), 1 => new(s1, y), 2 => new(x, t0), _ => new(x, t1) };
            }
            var next = new List<Point2D>(current.Count + 4);
            for (int i = 0; i < current.Count; i++)
            {
                Point2D a = current[i], b = current[(i + 1) % current.Count];
                bool ia = In(a), ib = In(b);
                if (ia)
                {
                    next.Add(a);
                    if (!ib)
                        next.Add(Crossing(a, b));
                }
                else if (ib)
                    next.Add(Crossing(a, b));
            }
            current = next;
        }
        return current;
    }

    // Each pole's place in the order: nested dissection of the nu x nv grid, separators `width` poles wide (poles further
    // apart than the degree don't couple), each separator after the two parts it divides
    private static int[] Dissected(int nu, int nv, int width)
    {
        var rank = new int[nu * nv];
        int next = 0;
        void Number(int i0, int i1, int j0, int j1)
        {
            for (int i = i0; i < i1; i++)
                for (int j = j0; j < j1; j++)
                    rank[i * nv + j] = next++;
        }
        void Dissect(int i0, int i1, int j0, int j1)
        {
            int ni = i1 - i0, nj = j1 - j0;
            if (ni <= 0 || nj <= 0)
                return;
            if (ni * nj <= 4 * (width + 1) * (width + 1) || (ni <= 2 * width + 2 && nj <= 2 * width + 2))
            {
                Number(i0, i1, j0, j1);
                return;
            }
            if (ni >= nj && ni > 2 * width + 2)
            {
                int middle = i0 + (ni - width) / 2;
                Dissect(i0, middle, j0, j1);
                Dissect(middle + width, i1, j0, j1);
                Number(middle, middle + width, j0, j1);
            }
            else
            {
                int middle = j0 + (nj - width) / 2;
                Dissect(i0, i1, j0, middle);
                Dissect(i0, i1, middle + width, j1);
                Number(i0, i1, middle, middle + width);
            }
        }
        Dissect(0, nu, 0, nv);
        return rank;
    }

    // The span of the knots holding u: degree <= span < count
    private static int Span(double u, double[] knots, int count)
    {
        const int p = FillDegree;
        if (u >= knots[count])
            return count - 1;
        if (u <= knots[p])
            return p;
        int lo = p, hi = count;
        while (hi - lo > 1)
        {
            int middle = (lo + hi) / 2;
            if (u < knots[middle])
                hi = middle;
            else
                lo = middle;
        }
        return lo;
    }

    // The degree + 1 basis functions nonzero at u and their first two derivatives (The NURBS Book, A2.3): ders[order * (p + 1) + j]
    private static void Basis(int span, double u, double[] knots, Span<double> ders)
    {
        const int p = FillDegree, orders = 2;
        Span<double> ndu = stackalloc double[(p + 1) * (p + 1)];
        Span<double> left = stackalloc double[p + 1];
        Span<double> right = stackalloc double[p + 1];
        Span<double> a = stackalloc double[2 * (p + 1)];
        ndu[0] = 1;
        for (int j = 1; j <= p; j++)
        {
            left[j] = u - knots[span + 1 - j];
            right[j] = knots[span + j] - u;
            double saved = 0;
            for (int r = 0; r < j; r++)
            {
                ndu[j * (p + 1) + r] = right[r + 1] + left[j - r];
                double temp = ndu[r * (p + 1) + j - 1] / ndu[j * (p + 1) + r];
                ndu[r * (p + 1) + j] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            ndu[j * (p + 1) + j] = saved;
        }
        for (int j = 0; j <= p; j++)
            ders[j] = ndu[j * (p + 1) + p];
        for (int r = 0; r <= p; r++)
        {
            int s1 = 0, s2 = 1;
            a[0] = 1;
            for (int k = 1; k <= orders; k++)
            {
                double d = 0;
                int rk = r - k, pk = p - k;
                if (r >= k)
                {
                    a[s2 * (p + 1)] = a[s1 * (p + 1)] / ndu[(pk + 1) * (p + 1) + rk];
                    d = a[s2 * (p + 1)] * ndu[rk * (p + 1) + pk];
                }
                int j1 = rk >= -1 ? 1 : -rk, j2 = r - 1 <= pk ? k - 1 : p - r;
                for (int j = j1; j <= j2; j++)
                {
                    a[s2 * (p + 1) + j] = (a[s1 * (p + 1) + j] - a[s1 * (p + 1) + j - 1]) / ndu[(pk + 1) * (p + 1) + rk + j];
                    d += a[s2 * (p + 1) + j] * ndu[(rk + j) * (p + 1) + pk];
                }
                if (r <= pk)
                {
                    a[s2 * (p + 1) + k] = -a[s1 * (p + 1) + k - 1] / ndu[(pk + 1) * (p + 1) + r];
                    d += a[s2 * (p + 1) + k] * ndu[r * (p + 1) + pk];
                }
                ders[k * (p + 1) + r] = d;
                (s1, s2) = (s2, s1);
            }
        }
        double factor = p;
        for (int k = 1; k <= orders; k++)
        {
            for (int j = 0; j <= p; j++)
                ders[k * (p + 1) + j] *= factor;
            factor *= p - k;
        }
    }

    // Gauss-Legendre points and weights on [0, 1] (Newton on the Legendre polynomial)
    private static (double[] X, double[] W) Gauss(int n)
    {
        var x = new double[n];
        var w = new double[n];
        for (int i = 0; i < n; i++)
        {
            double z = Math.Cos(Math.PI * (i + 0.75) / (n + 0.5)), dp = 1;
            for (int iteration = 0; iteration < 100; iteration++)
            {
                double p0 = 1, p1 = z;
                for (int k = 2; k <= n; k++)
                    (p0, p1) = (p1, ((2 * k - 1) * z * p1 - (k - 1) * p0) / k);
                dp = n * (z * p1 - p0) / (z * z - 1);
                double step = p1 / dp;
                z -= step;
                if (Math.Abs(step) < 1e-16)
                    break;
            }
            x[n - 1 - i] = 0.5 * (1 + z);
            w[n - 1 - i] = 1 / ((1 - z * z) * dp * dp);
        }
        return (x, w);
    }

    // ---- The face ----

    // Where the surface's normal turns back between neighbors on the inside grid, or vanishes: the point, else null
    private static Point3D? Folded(FillGrid grid, List<(int I, int J, double U, double V)> inside)
    {
        var normals = new Dictionary<(int, int), Vector3D>();
        foreach (var (i, j, u, v) in inside)
        {
            var p = grid.At(u, v, out var du, out var dv);
            var n = du.Cross(dv);
            if (n.Magnitude <= 1e-12 * Math.Max(1e-300, du.Magnitude * dv.Magnitude))
                return p;
            normals[(i, j)] = n.Normalized();
        }
        foreach (var (i, j, u, v) in inside)
            if ((normals.TryGetValue((i + 1, j), out var a) && a.Dot(normals[(i, j)]) < 0)
                || (normals.TryGetValue((i, j + 1), out var b) && b.Dot(normals[(i, j)]) < 0))
                return grid.At(u, v, out _, out _);
        return null;
    }

    // The trimmed face: the surface from the poles, each run's edge its own curve with its curve on the domain
    private static Face? FaceOf(FillGrid grid, FillDomain domain, Loop loop)
    {
        const int p = FillDegree;
        static (double[] Knots, int[] Multiplicities) Distinct(double[] knots)
        {
            int cells = knots.Length - 2 * p - 1;
            var k = new double[cells + 1];
            var m = new int[cells + 1];
            for (int i = 0; i <= cells; i++)
                (k[i], m[i]) = (knots[p + i], i == 0 || i == cells ? p + 1 : 1);
            return (k, m);
        }
        var (uk, um) = Distinct(grid.UKnots);
        var (vk, vm) = Distinct(grid.VKnots);
        var surface = new BSplineSurface(new Grid<Point3D>(grid.Poles, grid.Nu, grid.Nv), uk, vk, um, vm, p, p);
        var runs = loop.Runs;
        var vertices = runs.Select(r => ShapeFactory.VertexAt(r.Start)).ToList();
        var edges = new List<Edge>();
        for (int i = 0; i < runs.Count; i++)
        {
            var run = runs[i];
            var piece = domain.Pieces.First(x => x.Run == run);
            Vertex first = vertices[i], last = vertices[(i + 1) % runs.Count];
            if (!run.Forward)
                (first, last) = (last, first);
            double tolerance = Math.Max(1e-7, Math.Min(loop.Tolerance, 2 * grid.RunDeviation[run.Index]));
            var made = ShapeFactory.FromCurves(run.Curve, run.Range, first, last, [(piece.OnDomain, (Surface)surface)], tolerance);
            if (!made.TryGetValue(out var edge) && !ShapeFactory.FromCurves(run.Curve, run.Range, first, last, [(piece.OnDomain, (Surface)surface)], loop.Tolerance).TryGetValue(out edge))
                return null;
            edges.Add(run.Forward ? edge : (Edge)edge.Reversed());
        }
        if (!ShapeFactory.FromEdges(edges).TryGetValue(out var wire)
            || !ShapeFactory.FromSurface(surface, boundary: wire, checkResult: false).TryGetValue(out var face))
            return null;
        return face.Validate().IsValid ? face : null;
    }
}
