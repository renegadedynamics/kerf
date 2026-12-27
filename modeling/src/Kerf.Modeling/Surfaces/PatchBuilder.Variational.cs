using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;
using static Kerf.Modeling.DenseMeasure;

namespace Kerf.Modeling;

/// <summary>
/// The variational fill (decision 3327): one trimmed B-spline surface of degree 5 over a molded domain, its poles the
/// least thin-plate energy over the domain with the loop's points along each side, and for an edge asked tangent its
/// face's normal square to the surface's way across, held by penalties; solved by a sparse Cholesky factor, on finer grids
/// in turn until one grid's inside moves less than half the tolerance from the last. Three-sided loops (stage 2).
/// </summary>
internal static partial class PatchBuilder
{
    private const int FillDegree = 5;
    // Gauss-Legendre for the cut cells' triangles (CutCell)
    private static readonly (double[] X, double[] W) CutGauss = Gauss(9);
    // The cells along the parameter box's longer side, coarse first: 8, 12, 16, 24, 32, 48, 64 and on, each 1.5 or 4/3
    // times the last, up to the most poles a grid may have, a square box's 64 cells (69 x 69 poles); a thin box goes to more
    // cells along its longer side for as many poles. (Doubling each time was tried: the move measured over a doubling is
    // larger, and the tilted three-fold loops whose 64-cell grid moves 0.09 to 0.4 T from the 48 moved 1.0 to 1.6 T from the
    // 32, so were refused)
    private const int FillFirstGrid = 8;
    // The most sides a loop the fill takes may have (stage 3: 3 to 8 measured)
    private const int FillMostSides = 8;
    private const int FillMostPoles = (64 + FillDegree) * (64 + FillDegree);
    // A grid's boundary or angle further off than half its tolerance times this power of the finest grid's cells over its
    // own is hopeless: the fill's boundary converges at best as the sixth power of the cell size (degree 5)
    private const double FillHopelessPower = 6;
    // A domain corner wider than this is narrowed by bowing its sides inward: the thin plate's limit is smooth at a corner
    // up to 90°, and singular past it (decision 3327)
    private const double FillCornerDegrees = 75;
    // Corners turning more than 180° less this (a cusp) are left to the plate
    private const double FillStraightDegrees = 10;
    // Corners turning less than this are left to the plate (review 1, S1): the domain's corner is narrowed to 75° while
    // the loop's is nearly straight, and the fill crimps into the corner, converged and within its tolerance but curving
    // there many times as tightly as elsewhere (the dome pentagon: 46 times at a turn of 11°, 15 at 25°, 7.5 at 30°, 1 at
    // 72°). Leaving such a corner unnarrowed was tried and doesn't settle (decision 3327)
    private const double FillNearlyStraightDegrees = 30;
    // A face curving more than this many times as tightly close to a corner as elsewhere pinches there and is declined:
    // the fills of the reviews' and the PR's families reach 3.3 at most, a corner turning 30° on a dome 7.5 (decision 3327)
    private const double FillPinchRatio = 6;
    // The thin plate's weight against the boundary's at 8 cells; it falls as the cube of the cell size (decision 3327). Not
    // smaller: a boundary of cubic splines has third derivatives that jump at its knots, which a degree-5 surface's trace
    // can't follow on any grid not aligned with them; held with too little energy, the rows of poles next to the boundary
    // chase those jumps, and the inside within two cells of it moves 3 to 19 T from grid to grid (1e-10; at 1e-8 under
    // T/2 by 64 cells). Not larger: by 1e-7 the energy starts to pull the boundary (0.49 T at the grid accepted), and by
    // 1e-6 it is the boundary's largest error, at the corners
    private const double FillEnergyWeight = 1e-8;
    // The curvature's variation's weight at 8 cells, for a loop asked curvature continuous (decision 3486). Measured on the
    // tests' holes in quadratics: 1e-10 bends within 6e-7 to 3.1e-4 of the faces in 0.4 to 2.7 s; 1e-11 within 4e-7 to
    // 6e-5 in 0.5 to 6.4 s; 1e-12 within 2e-7 to 4e-5 in 0.6 to 6.8 s, its curvature's rounds slower to settle
    private const double FillThirdEnergyWeight = 1e-10;
    // The tangency's weight against the boundary's, times the cell size squared
    private const double FillTangentWeight = 1;
    // The curvature's weight against the boundary's, times the cell size to the fourth (decision 3486)
    private const double FillCurvatureWeight = 1;
    // The curvature's targets are settled when a round moves none by more than this of the largest, or after this many rounds
    private const double FillCurvatureSettled = 1e-7;
    private const int FillCurvatureRounds = 40;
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
    // The most a pcurve may be off when its fit stops at 4096 steps short of FillCurveTolerance
    private const double FillCurveLoose = 1e-6;

    // Each grid's figures, for probes (set by reflection); null in use
    internal static Action<string>? s_fillTrace;

    /// <summary>Whether the variational fill is tried first for a loop of this many sides, before the plate: three and five to
    /// eight sides, and four where a face is asked tangent or curvature continuous (decision 3487), unless <see cref="PatchOptions.VariationalFirst"/> (a test hook) pins the plate.</summary>
    private static bool VariationalFor(int sides, PatchOptions options, bool tangent) =>
        options.VariationalFirst && sides >= 3 && (sides != 4 || tangent) && sides <= FillMostSides && options.Points.IsEmpty;

    // The parameters where a run's curve changes speed at once, smooth in space though it is there (a network's exact edge at
    // its knots; decision 84304): its arc length and its curve on the domain are parted there
    private static List<double> SpeedJumps(Curve3D curve, Interval range)
    {
        var jumps = new List<double>();
        foreach (double t in Stretches(curve, range).Knots)
        {
            if (!(t > range.Minimum) || !(t < range.Maximum))
                continue;
            var (before, after) = SpeedsAbout(curve, range, t);
            if (Math.Abs(before - after) > 1e-7 * Math.Max(before, after))
                jumps.Add(t);
        }
        return jumps;
    }

    // The curve's speeds just before and just after t
    private static (double Before, double After) SpeedsAbout(Curve3D curve, Interval range, double t)
    {
        double step = 1e-10 * (range.Maximum - range.Minimum);
        return (curve.Derivative(t - step, 1).Magnitude, curve.Derivative(t + step, 1).Magnitude);
    }

    // One run's arc length from its curve's first parameter, by Gauss-Legendre over equal pieces, parted too where its speed
    // jumps
    private sealed class ArcLength
    {
        private const int EqualPieces = 32;
        private readonly Curve3D _curve;
        private readonly double[] _at, _cumulative;

        public ArcLength(Curve3D curve, Interval range)
        {
            _curve = curve;
            Jumps = SpeedJumps(curve, range);
            double step = (range.Maximum - range.Minimum) / EqualPieces;
            var at = Enumerable.Range(0, EqualPieces + 1).Select(i => range.Minimum + i * step);
            _at = Jumps.Count == 0 ? [.. at] : [.. at.Concat(Jumps).Distinct().Order()];
            _cumulative = new double[_at.Length];
            for (int i = 0; i + 1 < _at.Length; i++)
                _cumulative[i + 1] = _cumulative[i] + Integral(_at[i], _at[i + 1]);
        }

        public List<double> Jumps { get; }

        public double Length => _cumulative[^1];

        public double Speed(double t) => _curve.Derivative(t, 1).Magnitude;

        private static readonly (double[] X, double[] W) Rule = Gauss(8);

        private double Integral(double a, double b)
        {
            var (x, w) = Rule;
            double sum = 0;
            for (int g = 0; g < x.Length; g++)
                sum += w[g] * Speed(a + x[g] * (b - a));
            return sum * (b - a);
        }

        public double At(double t)
        {
            int i = Array.BinarySearch(_at, t);
            i = Math.Clamp(i < 0 ? ~i - 1 : i, 0, _at.Length - 2);
            return _cumulative[i] + Integral(_at[i], t);
        }

        // The parameter near arc length s, for placing points held (which needn't be exactly where meant: each is held at its
        // own parameter's point, its curve on the domain's there): the piece's linear guess and one Newton step
        public double Near(double s)
        {
            if (s <= 0)
                return _at[0];
            if (s >= Length)
                return _at[^1];
            int i = Array.BinarySearch(_cumulative, s);
            if (i < 0)
                i = ~i - 1;
            i = Math.Clamp(i, 0, _at.Length - 2);
            double lo = _at[i], hi = _at[i + 1], t = lo + (s - _cumulative[i]) / Math.Max(1e-300, _cumulative[i + 1] - _cumulative[i]) * (hi - lo);
            double speed = Speed(t);
            return speed > 0 ? Math.Clamp(t - (At(t) - s) / speed, lo, hi) : t;
        }
    }

    // A piece of a domain side: one run, from fraction From to To of the side's arc length, and its curve on the domain in
    // the run's own parameter
    private sealed record FillPiece(Run Run, ArcLength Arc, double From, double To, BSplineCurve2D OnDomain);

    // A point the surface is held to: its parameters, the loop's point, and for an edge asked tangent the face's normal and
    // the domain's way across the side there
    private readonly record struct FillSample(int Run, double U, double V, Point3D Target, Vector3D? Normal, double AcrossU, double AcrossV, double Weight)
    {
        // For an edge asked curvature continuous, the face's bending there, against Normal (decision 3486)
        public Bend? Bend { get; init; }
    }

    // The domain: its outline (anticlockwise, for clipping and inside tests), its parameter box, and the points held
    private sealed record FillDomain(List<Point2D> Outline, double U0, double V0, double Width, double Height, List<FillSample> Samples,
                                     List<FillPiece> Pieces, Point3D Center, List<FillCorner> Corners)
    {
        // The points held along curves inside the loop (PatchBuilder.Through), each curve's run numbered after the loop's
        public List<FillSample> Through { get; init; } = [];
    }

    // A domain corner, and the directions of its two sides leaving it (into the domain's wedge between them)
    private readonly record struct FillCorner(Point2D At, Vector2D Out, Vector2D Back);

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
        // The largest curvature error at the points held on edges asked curvature continuous, relative (NaN if none)
        public double Bent { get; set; } = double.NaN;
        // Where it is largest: the run (its index given) and the point held
        public int BentRun { get; set; } = -1;
        public Point3D BentAt { get; set; }
        public int Rounds { get; set; }
        // Where the curvature's rounds stopped at FillCurvatureRounds unsettled, the move of the last round relative to the
        // largest target; else NaN
        public double RoundsUnsettled { get; set; } = double.NaN;
        public double[] RunDeviation { get; set; } = [];
        public FillSample WorstSample { get; init; }
        public FillSample AngleSample { get; init; }     // where its angle from a face asked tangent is largest
        public string Timing { get; set; } = "";

        public Point3D At(double u, double v, out Vector3D du, out Vector3D dv)
        {
            const int p = FillDegree;
            Span<double> bu = stackalloc double[4 * (p + 1)];
            Span<double> bv = stackalloc double[4 * (p + 1)];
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

        // The first and second derivatives at (u, v)
        public void Second(double u, double v, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D duv, out Vector3D dvv)
        {
            const int p = FillDegree;
            Span<double> bu = stackalloc double[4 * (p + 1)];
            Span<double> bv = stackalloc double[4 * (p + 1)];
            int su = Span(u, UKnots, Nu), sv = Span(v, VKnots, Nv);
            Basis(su, u, UKnots, bu);
            Basis(sv, v, VKnots, bv);
            (du, dv, duu, duv, dvv) = (default, default, default, default, default);
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= p; b++)
                {
                    var q = Poles[(su - p + a) * Nv + (sv - p + b)] - Point3D.Origin;
                    du += q * (bu[p + 1 + a] * bv[b]);
                    dv += q * (bu[a] * bv[p + 1 + b]);
                    duu += q * (bu[2 * (p + 1) + a] * bv[b]);
                    duv += q * (bu[p + 1 + a] * bv[p + 1 + b]);
                    dvv += q * (bu[a] * bv[2 * (p + 1) + b]);
                }
        }

        // The larger principal curvature's size at (u, v), 1/mm; NaN where the surface is singular
        public double Curvature(double u, double v)
        {
            const int p = FillDegree;
            Span<double> bu = stackalloc double[4 * (p + 1)];
            Span<double> bv = stackalloc double[4 * (p + 1)];
            int su = Span(u, UKnots, Nu), sv = Span(v, VKnots, Nv);
            Basis(su, u, UKnots, bu);
            Basis(sv, v, VKnots, bv);
            Vector3D du = default, dv = default, duu = default, duv = default, dvv = default;
            for (int a = 0; a <= p; a++)
                for (int b = 0; b <= p; b++)
                {
                    var q = Poles[(su - p + a) * Nv + (sv - p + b)] - Point3D.Origin;
                    du += q * (bu[p + 1 + a] * bv[b]);
                    dv += q * (bu[a] * bv[p + 1 + b]);
                    duu += q * (bu[2 * (p + 1) + a] * bv[b]);
                    duv += q * (bu[p + 1 + a] * bv[p + 1 + b]);
                    dvv += q * (bu[a] * bv[2 * (p + 1) + b]);
                }
            var normal = du.Cross(dv);
            double length = normal.Magnitude;
            if (!(length > 0))
                return double.NaN;
            normal *= 1 / length;
            double e = du.Dot(du), f = du.Dot(dv), g = dv.Dot(dv), l = duu.Dot(normal), m = duv.Dot(normal), nn = dvv.Dot(normal);
            double det = e * g - f * f, mean = (e * nn - 2 * f * m + g * l) / (2 * det), gauss = (l * nn - m * m) / det;
            return Math.Abs(mean) + Math.Sqrt(Math.Max(0, mean * mean - gauss));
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

    /// <summary>The variational fill of a loop of three or five to eight sides, measured and finished; null where it doesn't apply (a corner
    /// nearly straight, a cusp, a reflex corner, sides no polygon has) or where it refuses, then with the reason in
    /// <paramref name="refused"/>, for the plate's failure to carry.</summary>
    private static (Face Face, PatchReport Report)? Variational(Loop loop, List<List<Run>> sides, out Diagnostic? refused)
    {
        refused = null;
        var cancel = Cancellation.Current;
        long begun = System.Diagnostics.Stopwatch.GetTimestamp();
        if (Domain(loop, sides, out var declined) is not { } domain)
        {
            if (declined is not null)
                refused = FillDeclined(declined);
            return null;
        }
        // Curves inside the loop to pass through, placed on the domain (decision 3522)
        List<Point2D[]>? paths = null;
        if (loop.Through is { } through)
        {
            if (ThroughSamples(domain, loop, through, out var unmapped) is not { } mapped)
            {
                refused = Diagnostic.Error(ModelingDiagnostics.PatchFailed, $"The curves inside the loop couldn't be placed on the variational fill's domain: {unmapped}.");
                return null;
            }
            domain = domain with { Through = mapped.Samples };
            paths = mapped.Paths;
        }
        // The worst curve inside off the face as measured, for the refusal: its index, deviation and where
        (int Curve, double Off, Point3D At)? throughOff = null;
        s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"domain in {System.Diagnostics.Stopwatch.GetElapsedTime(begun).TotalMilliseconds:F0} ms"));
        bool tangent = loop.Runs.Any(r => r.Support is not null);
        bool curved = loop.Runs.Any(r => r.Curved);
        double tolerance = loop.Tolerance, angular = loop.Options.AngularTolerance.Degrees, bendable = loop.Options.CurvatureTolerance;
        var inside = InsidePoints(domain);
        long started = System.Diagnostics.Stopwatch.GetTimestamp();
        FillGrid? previous = null, earlier = null;
        bool faceFailed = false;
        double settle = double.NaN, lastDeviation = double.NaN, lastAngle = double.NaN, lastBent = double.NaN, lastRounds = double.NaN;
        int lastCells = 0, lastBentRun = -1;
        Point3D lastBentAt = default;
        // Said in a refusal where the last grid's curvature rounds stopped unsettled
        string Rounds() => double.IsNaN(lastRounds) ? "" : string.Create(CultureInfo.InvariantCulture,
            $" Its curvature's rounds at {lastCells} cells hadn't settled after {FillCurvatureRounds}: the last still moved the curvature targets by {lastRounds:G3} of the largest.");
        bool measuredOff = false;
        var ladder = new List<int>();
        for (int cells = FillFirstGrid; Poles(domain, cells) <= FillMostPoles; cells = ladder.Count % 2 == 1 ? cells * 3 / 2 : cells * 4 / 3)
            ladder.Add(cells);
        foreach (int cells in ladder)
        {
            Cancellation.ThrowIfRequested(cancel);
            settle = double.NaN;
            lastCells = cells;
            if (Solved(domain, cells, tangent, loop.Runs.Count + (loop.Through?.Curves.Count ?? 0), loop.Diagonal, previous, cancel) is not { } grid)
            {
                refused = Diagnostic.Error(ModelingDiagnostics.PatchFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's variational surface couldn't be solved at {cells} cells: its system isn't positive definite in working precision."))
                    .WithValue("cells", cells);
                return null;
            }
            (lastDeviation, lastAngle, lastBent, lastRounds) = (grid.Deviation, grid.Angle, grid.Bent, grid.RoundsUnsettled);
            (lastBentRun, lastBentAt) = (grid.BentRun, grid.BentAt);
            double move = double.NaN;
            string where = "";
            // The points the move is measured at: the inside grid, and the band along the outline at this grid's cells
            var band = BandPoints(domain, Math.Max(domain.Width, domain.Height) / cells);
            double Move(double u, double v)
            {
                var p = grid.At(u, v, out _, out _);
                return previous!.NearestTo(p, u, v).DistanceTo(p);
            }
            if (s_fillTrace is { } trace && previous is not null)
            {
                // The move, and its largest in bands by distance from the outline (the domain's longer side 1)
                move = 0;
                double[] bands = [0.005, 0.01, 0.02, 0.05, double.PositiveInfinity];
                var banded = new double[bands.Length];
                (double U, double V, double D) worst = default;
                foreach (var (u, v) in inside.Select(x => (x.U, x.V)).Concat(band))
                {
                    double d = Move(u, v), edge = OutlineDistance(domain.Outline, u, v);
                    int at = Array.FindIndex(bands, b => edge < b);
                    banded[at] = Math.Max(banded[at], d);
                    if (d > move)
                        (move, worst) = (d, (u, v, edge));
                }
                double bandMove = band.Count == 0 ? 0 : band.Max(x => Move(x.U, x.V));
                where = string.Create(CultureInfo.InvariantCulture, $" worst at ({worst.U:F3}, {worst.V:F3}) {worst.D:F4} in; by distance <.005 {banded[0] / tolerance:G3} <.01 {banded[1] / tolerance:G3} <.02 {banded[2] / tolerance:G3} <.05 {banded[3] / tolerance:G3} rest {banded[4] / tolerance:G3}; band of 2 cells {bandMove / tolerance:G3}");
            }
            if (s_fillTrace is not null)
                where += string.Create(CultureInfo.InvariantCulture, $" | worst boundary run {grid.WorstSample.Run + 1} at ({grid.WorstSample.U:F3}, {grid.WorstSample.V:F3}) | worst angle run {grid.AngleSample.Run + 1} at ({grid.AngleSample.U:F4}, {grid.AngleSample.V:F4}) {Formatting.Point(grid.AngleSample.Target)} | {grid.Timing}");
            s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"cells {cells} ({grid.Nu}x{grid.Nv} poles) deviation {grid.Deviation / tolerance:G3} T angle {grid.Angle:G3}{(curved ? $" bent {grid.Bent:G3} in {grid.Rounds} rounds" : "")} move {move / tolerance:G3} T at {System.Diagnostics.Stopwatch.GetElapsedTime(started).TotalMilliseconds:F0} ms{where}"));
            bool within = grid.Deviation <= tolerance / 2 && !(grid.Angle > angular / 2) && !(grid.Bent > bendable / 2);
            if (previous is not null && within && previous.Deviation <= tolerance && !(previous.Angle > angular) && !(previous.Bent > bendable))
            {
                settle = 0;
                foreach (var (_, _, u, v) in inside)
                    settle = Math.Max(settle, Move(u, v));
                foreach (var (u, v) in band)
                    settle = Math.Max(settle, Move(u, v));
                if (settle <= tolerance * SettledTolerance)
                {
                    if (Folded(grid, inside) is { } fold)
                    {
                        refused = Diagnostic.Error(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                            $"The patch's variational surface folds over itself at {Formatting.Point(fold)}: its normal turns back between neighboring points inside."))
                            .WithValue("x", fold.X).WithValue("y", fold.Y).WithValue("z", fold.Z);
                        return null;
                    }
                    long finishing = System.Diagnostics.Stopwatch.GetTimestamp();
                    var made = FaceOf(grid, domain, loop);
                    s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"face in {System.Diagnostics.Stopwatch.GetElapsedTime(finishing).TotalMilliseconds:F0} ms"));
                    var measure = made is { } built ? Measured(PatchConstruction.Variational, built, loop) : null;
                    // Each curve inside, measured on the face both ways (decision 3522): off its tolerance, the next grid
                    bool throughWithin = true;
                    if (made is { } shaped && loop.Through is { } held && measure is not null && Within(measure.Report, loop))
                    {
                        var (deviation, worstAt) = ThroughMeasured(shaped, held, paths!, tolerance);
                        (held.Deviation, held.WorstAt, held.Poles) = (deviation, worstAt, grid.Nu * grid.Nv);
                        // A network with no inner curves (2 x 2) holds none: nothing to measure but the loop (NBT review)
                        if (deviation.Length > 0)
                        {
                            int worstCurve = Array.IndexOf(deviation, deviation.Max());
                            throughWithin = deviation[worstCurve] <= tolerance;
                            throughOff = throughWithin ? null : (worstCurve, deviation[worstCurve], worstAt[worstCurve]);
                        }
                    }
                    if (made is not { } face)
                        faceFailed = true;
                    else if (!throughWithin)
                        measuredOff = true;
                    else if (measure is not null && Within(measure.Report with { CurvatureError = null }, loop) && !Within(measure.Report, loop))
                    {
                        // Met its loop and tangency, but not its faces' bending as measured on the face: said with the figures
                        var worst = measure.Curvatures.MaxBy(c => c.Error);
                        var run = loop.Runs.First(r => r.Index == worst.Run);
                        refused = NotCurved(run, worst.Error, worst.At, worst.Patch, worst.Face, PatchConstruction.Variational, bendable, Rounds()).Diagnostics[0];
                        return null;
                    }
                    else if (measure is null || !Within(measure.Report, loop))
                        measuredOff = true;
                    else if (Pinch(grid, domain, inside) is var (ratio, corner) && ratio > FillPinchRatio)
                    {
                        refused = FillDeclined(string.Create(CultureInfo.InvariantCulture,
                            $"its surface pinches at corner {corner + 1}, curving {ratio:G3} times as tightly there as elsewhere"));
                        return null;
                    }
                    else
                    {
                        // Through curves inside, it is a network's surface, which is proved there
                        Diagnostic? near = null;
                        if (loop.Through is null && FillCrosses(face, tolerance, out near) is { } crosses)
                        {
                            refused = crosses;
                            return null;
                        }
                        s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"measured in {System.Diagnostics.Stopwatch.GetElapsedTime(finishing).TotalMilliseconds:F0} ms"));
                        var finished = Finished(measure, face, loop);
                        s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"finished in {System.Diagnostics.Stopwatch.GetElapsedTime(finishing).TotalMilliseconds:F0} ms"));
                        if (near is not null)
                            WarningLog.Raise(near.WithShapes([.. loop.Runs.Select(r => (Shape)r.Given)]));
                        return finished;
                    }
                }
            }
            (earlier, previous) = (previous, grid);
            // Hopeless: so far off that even the best convergence can't bring it within half its tolerance by the finest grid
            double reach = Math.Pow((double)ladder[^1] / cells, FillHopelessPower);
            // (curvature converges at best as the fourth power: degree 5's second derivatives)
            if (cells >= 2 * FillFirstGrid && cells < ladder[^1] && (grid.Deviation > tolerance / 2 * reach || grid.Angle > angular / 2 * reach
                || grid.Bent > bendable / 2 * Math.Pow((double)ladder[^1] / cells, FillHopelessPower - 2)))
            {
                s_fillTrace?.Invoke($"hopeless at {cells} cells");
                break;
            }
        }
        if (faceFailed)
        {
            refused = Diagnostic.Error(ModelingDiagnostics.PatchFailed, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface met its loop and settled, but its trimmed face couldn't be made valid."));
            return null;
        }
        double limit = tolerance * SettledTolerance;
        // The settings that the last two grids would have met, said with the refusal (decision 84305): the finer within half
        // of each, the coarser within it, and the inside's move between them within half the tolerance
        string Loosened()
        {
            if (previous is not { } last || earlier is not { } before)
                return "";
            double move = 0;
            foreach (var (u, v) in inside.Select(x => (x.U, x.V)).Concat(BandPoints(domain, Math.Max(domain.Width, domain.Height) / lastCells)))
            {
                var p = last.At(u, v, out _, out _);
                move = Math.Max(move, before.NearestTo(p, u, v).DistanceTo(p));
            }
            var wanted = new List<string>();
            double t = Math.Max(before.Deviation, 2 * Math.Max(last.Deviation, move)), a = Math.Max(before.Angle, 2 * last.Angle), b = Math.Max(before.Bent, 2 * last.Bent);
            if (t > tolerance)
                wanted.Add($"Tolerance {Up(t)} mm");
            if (a > angular)
                wanted.Add($"AngularTolerance {Up(a)}°");
            if (b > bendable)
                wanted.Add($"CurvatureTolerance {Up(b)}");
            return wanted.Count == 0 ? "" : $" It was near enough at {lastCells} cells for {string.Join(" and ", wanted)}: ask for that if it will do.";
        }
        // The edge and point held where the curvature was furthest off, where known
        Diagnostic BentWhere(Diagnostic d) => lastBentRun < 0 ? d
            : d.WithValue("edge", lastBentRun + 1).WithValue("x", lastBentAt.X).WithValue("y", lastBentAt.Y).WithValue("z", lastBentAt.Z);
        bool off = lastDeviation > tolerance / 2 || lastAngle > angular / 2;
        string loosened = Loosened();
        bool unbent = !off && lastBent > bendable / 2;
        refused = unbent
            ? BentWhere(Diagnostic.Error(ModelingDiagnostics.PatchNotCurvatureContinuous, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface doesn't bend as the faces it is asked curvature continuous to at {lastCells} cells: its curvature differs from theirs by up to {lastBent:G3} of the larger at the points held{(lastBentRun >= 0 ? $", along edge {lastBentRun + 1} at {Formatting.Point(lastBentAt)}" : "")}, {(lastCells < ladder[^1] ? $"too far to come within half its curvature tolerance ({bendable / 2:G3}) by {ladder[^1]} cells" : $"more than half its curvature tolerance ({bendable / 2:G3})")}.{Rounds()}{loosened}"))
                .WithValue("error", lastBent).WithValue("tolerance", bendable).WithValue("cells", lastCells))
            : off
            ? Diagnostic.Error(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface is {lastDeviation:G3} mm off its boundary at {lastCells} cells{(double.IsNaN(lastAngle) ? "" : $", and up to {lastAngle:G3}° from the faces asked tangent")}{(lastCells < ladder[^1] ? $", too far to come within half its tolerance ({tolerance / 2:G3} mm{(double.IsNaN(lastAngle) ? "" : $", {angular / 2:G3}°")}) by {ladder[^1]} cells" : $", more than half its tolerance ({tolerance / 2:G3} mm{(double.IsNaN(lastAngle) ? "" : $", {angular / 2:G3}°")})")}.{Rounds()}{loosened}"))
                .WithValue("deviation", lastDeviation).WithValue("tolerance", tolerance).WithValue("cells", lastCells)
            : settle > limit
            ? Diagnostic.Error(ModelingDiagnostics.PatchUnsettled, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface isn't settled by its loop at {lastCells} cells: its inside moves {settle:G3} mm from the grid before, more than {limit:G3} (half its tolerance).{Rounds()}{loosened}"))
                .WithValue("move", settle).WithValue("limit", limit)
            : throughOff is var (curveOff, offBy, offAt)
            ? Diagnostic.Error(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface met its loop and settled, but measured as a face it is {offBy:G3} mm from {loop.Through!.Curves[curveOff].Name}, which it is to pass through, at {Formatting.Point(offAt)}, more than its tolerance of {tolerance:G3} mm, at {lastCells} cells.{Rounds()}"))
                .WithValue("deviation", offBy).WithValue("tolerance", tolerance).WithValue("cells", lastCells).WithValue("through", curveOff)
                .WithValue("x", offAt.X).WithValue("y", offAt.Y).WithValue("z", offAt.Z)
            : Diagnostic.Error(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface met its loop at its points held and settled, but{(measuredOff ? " measured as a face it is outside its tolerance" : " the grid before it was outside its tolerance")} at {lastCells} cells.{Rounds()}"))
                .WithValue("deviation", lastDeviation).WithValue("tolerance", tolerance).WithValue("cells", lastCells);
        return null;
    }

    // Up to two figures, so that a setting said is enough
    private static string Up(double x)
    {
        double unit = Math.Pow(10, Math.Floor(Math.Log10(x)) - 1);
        return (Math.Ceiling(x / unit) * unit).ToString("G3", CultureInfo.InvariantCulture);
    }

    // The pinch at a corner: the surface's largest curvature close to a corner (a fan of points 0.001 to 0.064 of the domain
    // from it) against its largest on the inside points away from every corner (further than 0.1), the worst corner's
    private static (double Ratio, int Corner) Pinch(FillGrid grid, FillDomain domain, List<(int I, int J, double U, double V)> inside)
    {
        double elsewhere = 0;
        foreach (var (_, _, u, v) in inside)
            if (domain.Corners.All(c => Math.Sqrt((u - c.At.X) * (u - c.At.X) + (v - c.At.Y) * (v - c.At.Y)) > 0.1) && grid.Curvature(u, v) is var k && k > elsewhere)
                elsewhere = k;
        double worst = 0;
        int at = -1;
        for (int i = 0; i < domain.Corners.Count; i++)
        {
            var c = domain.Corners[i];
            for (double r = 0.001; r <= 0.064; r *= 2)
                foreach (double t in (ReadOnlySpan<double>)[0.2, 0.5, 0.8])
                {
                    var direction = c.Out * (1 - t) + c.Back * t;
                    if (!(direction.Magnitude > 0))
                        continue;
                    var q = c.At + direction * (r / direction.Magnitude);
                    if (!InsideOutline(domain.Outline, q.X, q.Y) || grid.Curvature(q.X, q.Y) is not (var k and > 0) || k <= worst)
                        continue;
                    (worst, at) = (k, i);
                }
        }
        double ratio = elsewhere > 0 ? worst / elsewhere : worst > 0 ? double.PositiveInfinity : 1;
        s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"pinch: corner {at + 1} curving {worst:G3} /mm against {elsewhere:G3} elsewhere, ratio {ratio:G3}"));
        return (ratio, at);
    }

    // ---- The domain ----

    // The molded domain: the cyclic polygon whose sides are in proportion to the sides' arc lengths, each corner wider than
    // FillCornerDegrees narrowed by its sides turning inward there, scaled so its longer extent is 1. Each side is parametrized by its runs' arc length. Null where the fill doesn't apply
    private static FillDomain? Domain(Loop loop, List<List<Run>> sides, out string? declined)
    {
        declined = null;
        var cancel = Cancellation.Current;
        int n = sides.Count;
        if (n < 3 || n > FillMostSides || !(loop.Area.Magnitude > 0))
            return null;
        for (int i = 0; i < n; i++)
        {
            var incoming = sides[(i + n - 1) % n][^1].DirectionAt(1);
            var outgoing = sides[i][0].DirectionAt(0);
            double turn = incoming.AngleTo(outgoing).Degrees;
            if (turn < FillNearlyStraightDegrees)
                return Declined(out declined, $"corner {i + 1} turns only {turn:G3}°, nearly straight (the fill takes corners of {FillNearlyStraightDegrees:G3}° or more)");
            if (turn > 180 - FillStraightDegrees)
                return Declined(out declined, $"corner {i + 1} turns {turn:G3}°, nearly back on itself");
        }
        if (Convexity(loop, sides) is not { } convex)
            return Declined(out declined, $"the corners' turns can't be compared along the sides");
        if (Array.IndexOf(convex, false) is int reflex and >= 0)
            return Declined(out declined, $"corner {reflex + 1} is reflex");
        long domainClock = System.Diagnostics.Stopwatch.GetTimestamp();
        void Stage(string what) { s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"  domain: {what} at {System.Diagnostics.Stopwatch.GetElapsedTime(domainClock).TotalMilliseconds:F0} ms")); }
        Stage("convexity");
        var arcs = new Dictionary<Run, ArcLength>();
        foreach (var run in loop.Runs)
            arcs[run] = new ArcLength(run.Curve, run.Range);
        double[] lengths = [.. sides.Select(s => s.Sum(r => arcs[r].Length))];
        double longest = lengths.Max();
        if (lengths.Any(l => !(l > 0)) || longest >= lengths.Sum() - longest)
            return Declined(out declined, $"the sides' lengths make no polygon");
        // The cyclic polygon, anticlockwise: side i from corner i to corner i + 1
        if (Cyclic(lengths) is not { } corners)
            return Declined(out declined, $"the sides' lengths make no cyclic polygon");
        var angles = new double[n];
        for (int i = 0; i < n; i++)
        {
            var a = corners[(i + 1) % n] - corners[i];
            var b = corners[(i + n - 1) % n] - corners[i];
            angles[i] = Math.Acos(Math.Clamp(a.Dot(b) / (a.Magnitude * b.Magnitude), -1, 1));
        }
        // Each corner wider than FillCornerDegrees is narrowed to it, half by each of its sides turning inward there: the
        // side a cubic Bézier leaving and arriving so (a corner's narrowing never narrows its sides' other corners: a thin
        // triangle's wide corner leaves its sharp ones as they are). One curve whichever the ends' turns: an arc where they
        // were exactly equal and a Bézier where not made a regular polygon's sides differ by rounding, its inside 2 to
        // 31 T off its symmetry (decision 3327)
        double limit = FillCornerDegrees * Math.PI / 180;
        var turnIn = new double[n];
        for (int i = 0; i < n; i++)
            turnIn[i] = Math.Max(0, angles[i] - limit) / 2;
        var bows = new double[n];
        // Each side as a function of its fraction: the point and its derivative, raw
        var raw = new List<Func<double, (Point2D P, Vector2D D)>>();
        for (int i = 0; i < n; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % n];
            var chord = b - a;
            double c = chord.Magnitude, start = turnIn[i], end = turnIn[(i + 1) % n];
            bows[i] = Math.Max(start, end);
            if (start == 0 && end == 0)
            {
                raw.Add(f => (a + chord * f, chord));
                continue;
            }
            var along = chord * (1 / c);
            var inward = new Vector2D(-chord.Y / c, chord.X / c);
            var p1 = a + (along * Math.Cos(start) + inward * Math.Sin(start)) * (c / 3);
            var p2 = b - (along * Math.Cos(end) - inward * Math.Sin(end)) * (c / 3);
            raw.Add(f =>
            {
                double g = 1 - f;
                var point = new Point2D(g * g * g * a.X + 3 * g * g * f * p1.X + 3 * g * f * f * p2.X + f * f * f * b.X,
                                        g * g * g * a.Y + 3 * g * g * f * p1.Y + 3 * g * f * f * p2.Y + f * f * f * b.Y);
                var d = (p1 - a) * (3 * g * g) + (p2 - p1) * (6 * g * f) + (b - p2) * (3 * f * f);
                return (point, d);
            });
        }
        // The outline: the corners for straight sides, else each bowed side in 512 chords
        var outlineRaw = new List<Point2D>();
        for (int i = 0; i < n; i++)
        {
            int pieces = bows[i] == 0 ? 1 : 512;
            for (int j = 0; j < pieces; j++)
                outlineRaw.Add(raw[i]((double)j / pieces).P);
        }
        if (!Simple(outlineRaw))
            return Declined(out declined, $"the domain's sides cross");
        double uMin = outlineRaw.Min(p => p.X), uMax = outlineRaw.Max(p => p.X), vMin = outlineRaw.Min(p => p.Y), vMax = outlineRaw.Max(p => p.Y);
        double scale = 1 / Math.Max(uMax - uMin, vMax - vMin);
        Point2D Scaled(Point2D p) => new((p.X - uMin) * scale, (p.Y - vMin) * scale);
        var outline = outlineRaw.Select(Scaled).ToList();
        var side = raw.Select(f => (Func<double, (Point2D P, Vector2D D)>)(x => { var (p, d) = f(x); return (Scaled(p), d * scale); })).ToList();
        Stage("arcs and outline");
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
                Cancellation.ThrowIfRequested(cancel);
                var (onDomain, off) = Hermite(Along, run.Range.Minimum, run.Range.Maximum, FillCurveTolerance, arc.Jumps);
                // Short of 1e-9 at 4096 steps (a run whose speed jumps: C0 in its parameter, G1 in space): harmless within
                // FillCurveLoose, as the points held and the face's trim are both on this curve, Patch measures the face
                // against the loop, and only the energy's region, the outline, is the exact side, as far off as this
                if (off > FillCurveLoose)
                    return Declined(out declined, $"edge {run.Index + 1}'s curve on the domain can't be fitted within {FillCurveLoose:G3} of its side ({off:G3})");
                var piece = new FillPiece(run, arc, from, to, onDomain);
                pieces2.Add(piece);
            }
        }
        Stage("pcurves");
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
                double t = piece.Arc.Near((run.Forward ? s : 1 - s) * piece.Arc.Length);
                var uv = piece.OnDomain.Evaluate(t);
                var across = piece.OnDomain.Derivative(t, 1);
                double m = across.Magnitude;
                var target = run.Curve.Evaluate(t);
                Vector3D? faceNormal = null;
                Bend? bend = null;
                if (run.Support is { } face)
                {
                    if (!run.Curved)
                        faceNormal = NormalNear(face, run.SupportEdge, target);
                    else if (BendNear(face, run.SupportEdge, target) is var (normal, bending))
                        (faceNormal, bend) = (normal, bending);
                }
                samples.Add(new FillSample(run.Index, uv.X, uv.Y, target, faceNormal, m > 0 ? -across.Y / m : 0, m > 0 ? across.X / m : 0, weight) { Bend = bend });
            }
        }
        Stage("samples");
        // Every tangent sample must have its face's normal
        if (samples.Any(s => loop.Runs.First(r => r.Index == s.Run).Support is not null && s.Normal is null))
            return Declined(out declined, $"a face's normal couldn't be found along its edge");
        if (samples.Any(s => loop.Runs.First(r => r.Index == s.Run).Curved && s.Bend is null))
            return Declined(out declined, $"a face's curvature couldn't be found along its edge");
        double width = 1 + 2 * FillMargin, height = (vMax - vMin) * scale + 2 * FillMargin;
        if ((uMax - uMin) < (vMax - vMin))
            (width, height) = ((uMax - uMin) * scale + 2 * FillMargin, 1 + 2 * FillMargin);
        var fillCorners = new List<FillCorner>();
        for (int i = 0; i < n; i++)
        {
            var (at, leaving) = side[i](0);
            var (_, arriving) = side[(i + n - 1) % n](1);
            fillCorners.Add(new FillCorner(at, leaving.Normalized(), -arriving.Normalized()));
        }
        return new FillDomain(outline, -FillMargin, -FillMargin, width, height, samples, pieces2, center, fillCorners);
    }

    // Which corners are convex. A corner's turn, incoming × outgoing, is the normal of the surface there if the corner is
    // convex and its reverse if reflex; which, the surface decides, not the corner. So each corner's turn is carried along
    // its outgoing side to the next corner by the side's rotation-minimizing frame (double reflection, Wang et al. 2008)
    // and compared with the turn there: agreeing, the two corners are alike; disagreeing, one is reflex. Which kind is
    // convex, the loop's area decides: any surface the loop bounds has the area as the integral of its normal, so the
    // normal carried along the sides, taken as convex at the corners alike with the first, must agree with the area on
    // average if they are convex. (The corners' turns alone can't decide: a convex corner overhanging turns against the
    // area, and a reflex corner where wide sides meet, as round three overlapping disks, does too.) Null where a turn
    // carried arrives within 15° of square to the next one, so the comparison can't be trusted, or where the comparisons
    // round the loop contradict each other
    private static bool[]? Convexity(Loop loop, List<List<Run>> sides)
    {
        const int steps = 64;
        int n = sides.Count;
        var turns = new Vector3D[n];
        for (int i = 0; i < n; i++)
        {
            var c = sides[(i + n - 1) % n][^1].DirectionAt(1).Cross(sides[i][0].DirectionAt(0));
            if (!(c.Magnitude > 1e-12))
                return null;
            turns[i] = c.Normalized();
        }
        // Relative to corner 1: +1 alike, -1 unlike
        var alike = new int[n];
        alike[0] = 1;
        var area = loop.Area.Normalized();
        double vote = 0;
        var carried = new List<(Vector3D R, Vector3D T, double S, double Ds)>();
        for (int i = 0; i < n; i++)
        {
            var r = turns[i] * alike[i];
            Point3D? x0 = null;
            Vector3D t0 = default;
            double s = 0;
            carried.Clear();
            foreach (var run in sides[i])
                for (int k = 0; k <= steps; k++)
                {
                    var x1 = run.At((double)k / steps);
                    var t1 = run.DirectionAt((double)k / steps);
                    if (x0 is { } x)
                    {
                        var v1 = x1 - x;
                        double c1 = v1.Dot(v1);
                        if (c1 > 0)
                        {
                            var rl = r - v1 * (2 / c1 * v1.Dot(r));
                            var tl = t0 - v1 * (2 / c1 * v1.Dot(t0));
                            var v2 = t1 - tl;
                            double c2 = v2.Dot(v2);
                            r = c2 > 0 ? rl - v2 * (2 / c2 * v2.Dot(rl)) : rl;
                            s += Math.Sqrt(c1);
                            carried.Add((r, t1, s, Math.Sqrt(c1)));
                        }
                    }
                    (x0, t0) = (x1, t1);
                }
            double agree = r.Normalized().Dot(turns[(i + 1) % n]);
            s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"corner {i + 1}'s normal carried to corner {(i + 1) % n + 1}: {Math.Acos(Math.Clamp(Math.Abs(agree), 0, 1)) * 180 / Math.PI:F1}° from its turn's line, {(agree > 0 ? "alike" : "unlike")}"));
            // Not trusted within 15° of square; nor a side with no step (a degenerate run is refused earlier, Snapped)
            if (Math.Abs(agree) < 0.25 || carried.Count == 0)
                return null;
            // The normal along the side for the vote: the one carried, turned about the side by its share of the twist that
            // brings it to the next corner's turn (the frame doesn't twist with the surface; this does, evenly)
            var target = turns[(i + 1) % n] * Math.Sign(agree);
            var end = carried[^1];
            double twist = Math.Atan2(end.R.Cross(target).Dot(end.T), end.R.Dot(target));
            foreach (var (rk, tk, sk, ds) in carried)
            {
                double a = twist * sk / s, cos = Math.Cos(a), sin = Math.Sin(a);
                var turned = rk * cos + tk.Cross(rk) * sin + tk * (tk.Dot(rk) * (1 - cos));
                vote += turned.Dot(area) * ds;
            }
            if (i + 1 < n)
                alike[i + 1] = Math.Sign(agree);
            else if (Math.Sign(agree) != alike[0])
                return null;
        }
        s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"normal carried along the sides against the loop's area: {vote:G3}"));
        if (vote == 0)
            return null;
        return [.. alike.Select(a => a * Math.Sign(vote) > 0)];
    }

    // The convex polygon with these sides in order whose corners lie on one circle (unique; a triangle is its own), its
    // corners anticlockwise from the origin. The circle's radius R solves sum of 2 asin(L / 2R) = 2 pi, the centre inside;
    // or, the centre outside, the longest side's angle is 2 pi less the others'. Null where neither converges
    private static Point2D[]? Cyclic(double[] lengths)
    {
        int n = lengths.Length, m = Array.IndexOf(lengths, lengths.Max());
        double half = lengths[m] / 2;
        double Others(double r) { double sum = 0; for (int i = 0; i < n; i++) if (i != m) sum += 2 * Math.Asin(Math.Min(1, lengths[i] / (2 * r))); return sum; }
        double Longest(double r) => 2 * Math.Asin(Math.Min(1, lengths[m] / (2 * r)));
        bool inside = Others(half) + Math.PI >= 2 * Math.PI;
        // inside: f(r) = Others + Longest - 2 pi, falling in r; outside: g(r) = Others - Longest, which crosses 0 once
        Func<double, double> f = inside ? r => Others(r) + Longest(r) - 2 * Math.PI : r => Others(r) - Longest(r);
        double lo = half, hi = half * 2;
        for (int grow = 0; Math.Sign(f(hi)) == Math.Sign(f(lo)) && grow < 200; grow++)
            hi *= 2;
        if (Math.Sign(f(hi)) == Math.Sign(f(lo)))
            return null;
        for (int iteration = 0; iteration < 200 && hi - lo > 1e-15 * hi; iteration++)
        {
            double mid = 0.5 * (lo + hi);
            if (Math.Sign(f(mid)) == Math.Sign(f(lo)))
                lo = mid;
            else
                hi = mid;
        }
        double radius = 0.5 * (lo + hi), angle = 0, others = Others(radius);
        var corners = new Point2D[n];
        for (int i = 0; i < n; i++)
        {
            corners[i] = new Point2D(radius * Math.Cos(angle), radius * Math.Sin(angle));
            angle += i == m ? 2 * Math.PI - others : 2 * Math.Asin(Math.Min(1, lengths[i] / (2 * radius)));
        }
        return corners;
    }

    // The fill doesn't apply: why, for the trace and for the plate's refusal to carry (modeling.patch-fill-declined)
    private static FillDomain? Declined(out string declined, FormattableString why)
    {
        declined = why.ToString(CultureInfo.InvariantCulture);
        s_fillTrace?.Invoke("declined: " + declined);
        return null;
    }

    // The diagnostic a plate's refusal carries where the fill declined: the fill's reason
    private static Diagnostic FillDeclined(string why) =>
        Diagnostic.Warning(ModelingDiagnostics.PatchFillDeclined, string.Create(CultureInfo.InvariantCulture,
            $"The patch's variational fill doesn't apply to this loop: {why}; the plate was tried instead."));

    // A C1 cubic B-spline through f's points and derivatives at equal steps over [t0, t1] (Hermite), the steps halved until
    // it is within `tolerance` of f between them, or 4096 steps; and how far from f it is at the last. Where f's derivative
    // jumps (`jumps`, inside the range, ascending) it is parted, each part in its own equal steps, with a corner in the
    // parameter there and none in space (decision 84304)
    private static (BSplineCurve2D Curve, double Off) Hermite(Func<double, (Point2D P, Vector2D D)> f, double t0, double t1, double tolerance, List<double> jumps)
    {
        double[] parts = [t0, .. jumps, t1];
        var poles = new List<Point2D>();
        var knots = new List<double> { t0 };
        var multiplicities = new List<int> { 4 };
        double largest = 0;
        double least = 1e-10 * (t1 - t0);
        for (int part = 0; part + 1 < parts.Length; part++)
        {
            double a = parts[part], b = parts[part + 1];
            // A part's own derivative at an end where f's jumps is that just inside it
            double inA = part == 0 ? a : a + least, inB = part + 2 == parts.Length ? b : b - least;
            for (int n = 1; ; n *= 2)
            {
                var nodes = new (Point2D P, Vector2D D)[n + 1];
                for (int i = 0; i <= n; i++)
                    nodes[i] = f(a + (b - a) * i / n);
                if (inA != a)
                    nodes[0].D = f(inA).D;
                if (inB != b)
                    nodes[n].D = f(inB).D;
                double h = (b - a) / n, worst = 0;
                for (int i = 0; i < n && worst <= tolerance; i++)
                    foreach (double x in (ReadOnlySpan<double>)[0.25, 0.5, 0.75])
                    {
                        double h00 = 2 * x * x * x - 3 * x * x + 1, h10 = x * x * x - 2 * x * x + x, h01 = -2 * x * x * x + 3 * x * x, h11 = x * x * x - x * x;
                        var (p0, d0) = nodes[i];
                        var (p1, d1) = nodes[i + 1];
                        var fitted = new Point2D(h00 * p0.X + h10 * h * d0.X + h01 * p1.X + h11 * h * d1.X, h00 * p0.Y + h10 * h * d0.Y + h01 * p1.Y + h11 * h * d1.Y);
                        worst = Math.Max(worst, fitted.DistanceTo(f(a + (i + x) * h).P));
                    }
                if (worst > tolerance && n < 4096)
                    continue;
                largest = Math.Max(largest, worst);
                if (part == 0)
                    poles.Add(nodes[0].P);
                poles.Add(nodes[0].P + nodes[0].D * (h / 3));
                for (int i = 1; i < n; i++)
                {
                    poles.Add(nodes[i].P - nodes[i].D * (h / 3));
                    poles.Add(nodes[i].P + nodes[i].D * (h / 3));
                }
                poles.Add(nodes[n].P - nodes[n].D * (h / 3));
                poles.Add(nodes[n].P);
                for (int i = 1; i <= n; i++)
                {
                    knots.Add(i == n ? b : a + (b - a) * i / n);
                    multiplicities.Add(i < n ? 2 : part + 2 == parts.Length ? 4 : 3);
                }
                break;
            }
        }
        return (new BSplineCurve2D([.. poles], [.. knots], [.. multiplicities], 3), largest);
    }

    // Points in the band along the outline, where a grid too coarse for its boundary ripples: from every fourth point held,
    // inward by a quarter, a half, one, one and a half and two cells of the grid, those inside
    private static List<(double U, double V)> BandPoints(FillDomain domain, double cell)
    {
        var list = new List<(double, double)>();
        for (int i = 0; i < domain.Samples.Count; i += 4)
        {
            var sample = domain.Samples[i];
            double nu = sample.AcrossU, nv = sample.AcrossV;
            if (!InsideOutline(domain.Outline, sample.U + 0.25 * cell * nu, sample.V + 0.25 * cell * nv))
                (nu, nv) = (-nu, -nv);
            foreach (double depth in (ReadOnlySpan<double>)[0.25, 0.5, 1, 1.5, 2])
            {
                double u = sample.U + depth * cell * nu, v = sample.V + depth * cell * nv;
                if (InsideOutline(domain.Outline, u, v))
                    list.Add((u, v));
            }
        }
        return list;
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

    // Whether a closed polygon is simple: no two of its segments that aren't neighbors meet
    private static bool Simple(List<Point2D> polygon)
    {
        int count = polygon.Count;
        static double Cross(Point2D o, Point2D a, Point2D b) => (a.X - o.X) * (b.Y - o.Y) - (a.Y - o.Y) * (b.X - o.X);
        for (int i = 0; i < count; i++)
        {
            Point2D a = polygon[i], b = polygon[(i + 1) % count];
            double minX = Math.Min(a.X, b.X), maxX = Math.Max(a.X, b.X), minY = Math.Min(a.Y, b.Y), maxY = Math.Max(a.Y, b.Y);
            for (int j = i + 2; j < count; j++)
            {
                if (i == 0 && j == count - 1)
                    continue;
                Point2D c = polygon[j], d = polygon[(j + 1) % count];
                if (Math.Max(c.X, d.X) < minX || Math.Min(c.X, d.X) > maxX || Math.Max(c.Y, d.Y) < minY || Math.Min(c.Y, d.Y) > maxY)
                    continue;
                if (Math.Sign(Cross(a, b, c)) * Math.Sign(Cross(a, b, d)) <= 0 && Math.Sign(Cross(c, d, a)) * Math.Sign(Cross(c, d, b)) <= 0)
                    return false;
            }
        }
        return true;
    }

    // The distance from (u, v) to the outline
    private static double OutlineDistance(List<Point2D> outline, double u, double v)
    {
        double best = double.PositiveInfinity;
        var q = new Point2D(u, v);
        for (int i = 0, j = outline.Count - 1; i < outline.Count; j = i++)
        {
            var (a, b) = (outline[j], outline[i]);
            var ab = b - a;
            double f = Math.Clamp((q - a).Dot(ab) / Math.Max(1e-300, ab.Dot(ab)), 0, 1);
            best = Math.Min(best, q.DistanceTo(a + ab * f));
        }
        return best;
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

    // The poles of the fill on a grid of `cells` along the box's longer side, and its deviation and angle at the points held.
    // Along an edge asked curvature continuous the surface's second derivative across, n . S_DD, is held to the face's
    // bending of its first, II_f(S_D, S_D) (decision 3486): the target is taken from the last solution (the grid before's,
    // else none) and the system solved again for the new targets, its factor kept, until they settle
    private static FillGrid? Solved(FillDomain domain, int cells, bool tangent, int runCount, double size, FillGrid? before, CancellationToken cancel)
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
        // Asked curvature continuous, the energy is of third order (decision 3486): the thin plate admits two conditions along
        // its boundary, place and slope, and a third held against it leaves a layer a cell wide whose inside moves as the
        // grid does (the curvature's square hole: 3.9 T down to 0.5 T from 12 to 64 cells, never settling); the curvature's
        // variation admits all three. Its weight falls as the fifth power of the cell size, keeping its balance with the
        // boundary's as the thin plate's third power does
        bool third = domain.Samples.Any(x => x.Bend is not null);
        double energy = third ? FillThirdEnergyWeight * Math.Pow(8.0 / cells, 5) : FillEnergyWeight * Math.Pow(8.0 / cells, 3);

        void Add(int a, int b, double value)
        {
            int ia = a / nv, ja = a % nv, ib = b / nv, jb = b % nv;
            stiffness[(long)a * slots + (ib - ia + p) * reach + (jb - ja + p)] += value;
        }

        // The thin plate over whole cells, as products of the 1D integrals: weight 1 inside, FillExterior outside and on cut
        // cells, whose inside part is added after
        long clock = System.Diagnostics.Stopwatch.GetTimestamp();
        double Lap() { long now = System.Diagnostics.Stopwatch.GetTimestamp(); double ms = (now - clock) * 1000.0 / System.Diagnostics.Stopwatch.Frequency; clock = now; return ms; }
        var (gx, gw) = Gauss(p + 1);
        var su = Gram(uKnots, ku, gx, gw);
        var sv = Gram(vKnots, kv, gx, gw);
        var cut = CutCells(domain.Outline, uKnots, vKnots, ku, kv);
        // The outline clipped to each column of cells once, then to each cut cell of it, in buffers kept from cell to cell
        // (the same half-plane clips in the same order as clipping each cell whole, so the same bits; most of a grid's
        // allocation was the outline copied four times a cut cell)
        var clip = new CellClip();
        for (int ci = 0; ci < ku; ci++)
        {
            bool columnClipped = false;
            if ((ci & 7) == 0)
                Cancellation.ThrowIfRequested(cancel);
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
                                double value = third
                                    ? su[ci][3][a, a2] * sv[cj][0][b, b2] + 3 * su[ci][2][a, a2] * sv[cj][1][b, b2] + 3 * su[ci][1][a, a2] * sv[cj][2][b, b2] + su[ci][0][a, a2] * sv[cj][3][b, b2]
                                    : su[ci][2][a, a2] * sv[cj][0][b, b2] + 2 * su[ci][1][a, a2] * sv[cj][1][b, b2] + su[ci][0][a, a2] * sv[cj][2][b, b2];
                                stiffness[(long)row * slots + (a2 - a + p) * reach + (b2 - b + p)] += weight * value;
                            }
                    }
                if (isCut)
                {
                    if (!columnClipped)
                    {
                        clip.Column(domain.Outline, uKnots[p + ci], uKnots[p + ci + 1]);
                        columnClipped = true;
                    }
                    CutCell(clip, uKnots, vKnots, ci, cj, nv, energy * (1 - FillExterior), third, Add);
                }
            }
        }

        // The points held, the tangency, and the curvature's rows (each one's poles, second derivatives across, and weight)
        var bending = new List<(FillSample Sample, int[] Index, double[] Across, double[] Twice, double Weight)>();
        Span<double> bu = stackalloc double[4 * (p + 1)];
        Span<double> bv = stackalloc double[4 * (p + 1)];
        Span<double> values = stackalloc double[(p + 1) * (p + 1)];
        Span<double> across = stackalloc double[(p + 1) * (p + 1)];
        Span<int> index = stackalloc int[(p + 1) * (p + 1)];
        foreach (var sample in domain.Through.Count == 0 ? domain.Samples : domain.Samples.Concat(domain.Through))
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
            if (coupled is not null && sample.Bend is not null && sample.Normal is { } bendNormal)
            {
                var twice = new double[values.Length];
                for (int a = 0; a <= p; a++)
                    for (int b = 0; b <= p; b++)
                        twice[a * (p + 1) + b] = sample.AcrossU * sample.AcrossU * bu[2 * (p + 1) + a] * bv[b]
                                                 + 2 * sample.AcrossU * sample.AcrossV * bu[p + 1 + a] * bv[p + 1 + b]
                                                 + sample.AcrossV * sample.AcrossV * bu[a] * bv[2 * (p + 1) + b];
                double wc = FillCurvatureWeight * sample.Weight / Math.Pow(cells, 4);
                bending.Add((sample, index.ToArray(), across.ToArray(), twice, wc));
                double[] nc = [bendNormal.X, bendNormal.Y, bendNormal.Z];
                for (int l = 0; l < values.Length; l++)
                {
                    int a = index[l], ia = a / nv, ja = a % nv;
                    for (int m = 0; m < values.Length; m++)
                    {
                        int b = index[m], ib = b / nv, jb = b % nv;
                        var block = coupled[b] ??= new double[slots * 9];
                        int at = ((ia - ib + p) * reach + (ja - jb + p)) * 9;
                        double g = wc * twice[l] * twice[m];
                        for (int c1 = 0; c1 < 3; c1++)
                            for (int c2 = 0; c2 < 3; c2++)
                                block[at + 3 * c1 + c2] += g * nc[c1] * nc[c2];
                    }
                }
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
        double assembled = Lap();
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
        double gathered = Lap();
        if (SparseCholesky.Factor(n, starts, [.. rows], [.. entries], cancel) is not { } factor)
            return null;
        double factored = Lap();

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
        int rounds = 0;
        double roundsUnsettled = double.NaN;
        if (dof == 3)
        {
            var b = new double[n];
            for (int a = 0; a < poles; a++)
                (b[3 * a], b[3 * a + 1], b[3 * a + 2]) = (rhs[0][a], rhs[1][a], rhs[2][a]);
            // The curvature's targets, II_f(S_D, S_D) of the last solution's way across (the grid before's at first, else 0)
            var targets = new double[bending.Count];
            Vector3D WayAcross(double[] x, int k)
            {
                var (_, idx, acr, _, _) = bending[k];
                double sx = 0, sy = 0, sz = 0;
                for (int l = 0; l < idx.Length; l++)
                    (sx, sy, sz) = (sx + acr[l] * x[3 * idx[l]], sy + acr[l] * x[3 * idx[l] + 1], sz + acr[l] * x[3 * idx[l] + 2]);
                return new Vector3D(sx, sy, sz);
            }
            if (before is not null)
                for (int k = 0; k < bending.Count; k++)
                {
                    var sample = bending[k].Sample;
                    before.At(sample.U, sample.V, out var du, out var dv);
                    var way = du * sample.AcrossU + dv * sample.AcrossV;
                    targets[k] = sample.Bend!.Value.Form(way, way);
                }
            double[] x = [];
            for (rounds = 1; ; rounds++)
            {
                var right = (double[])b.Clone();
                for (int k = 0; k < bending.Count; k++)
                {
                    var (sample, idx, _, twice, wc) = bending[k];
                    var normal = sample.Normal!.Value;
                    for (int l = 0; l < idx.Length; l++)
                    {
                        double f = wc * twice[l] * targets[k];
                        right[3 * idx[l]] += f * normal.X;
                        right[3 * idx[l] + 1] += f * normal.Y;
                        right[3 * idx[l] + 2] += f * normal.Z;
                    }
                }
                x = Solve(right);
                if (bending.Count == 0)
                    break;
                double change = 0, largest = 0;
                for (int k = 0; k < bending.Count; k++)
                {
                    var way = WayAcross(x, k);
                    double next = bending[k].Sample.Bend!.Value.Form(way, way);
                    change = Math.Max(change, Math.Abs(next - targets[k]));
                    largest = Math.Max(largest, Math.Abs(next));
                    targets[k] = next;
                }
                if (s_fillTrace is { } roundTrace && (rounds <= 5 || rounds % 10 == 0))
                    roundTrace(string.Create(CultureInfo.InvariantCulture, $"  round {rounds}: targets move {change / Math.Max(largest, 1e-300):G3} of the largest ({largest:G3})"));
                if (change <= FillCurvatureSettled * largest)
                    break;
                if (rounds >= FillCurvatureRounds)
                {
                    roundsUnsettled = change / Math.Max(largest, 1e-300);
                    break;
                }
                Cancellation.ThrowIfRequested(cancel);
            }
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
        double solved = Lap();
        var measured = new FillGrid { Cells = cells, Nu = nu, Nv = nv, UKnots = uKnots, VKnots = vKnots, Poles = result };
        // Its deviation and angle at the points held, each run's apart
        var runDeviation = new double[runCount];
        double angle = double.NaN, worstDeviation = -1, bent = double.NaN, acrossOff = 0, alongOff = 0, twistOff = 0;
        FillSample worst = default, angled = default;
        int bentRun = -1;
        Point3D bentAt = default;
        foreach (var sample in domain.Through.Count == 0 ? domain.Samples : domain.Samples.Concat(domain.Through))
        {
            var at = measured.At(sample.U, sample.V, out var du, out var dv);
            double off = at.DistanceTo(sample.Target);
            runDeviation[sample.Run] = Math.Max(runDeviation[sample.Run], off);
            if (off > worstDeviation)
                (worstDeviation, worst) = (off, sample);
            if (sample.Normal is { } nf)
            {
                var ns = du.Cross(dv);
                double meets = ns.Magnitude > 0 ? LineAngle(ns, nf) : 90;
                if (!(meets <= angle))
                    (angle, angled) = (meets, sample);
                if (sample.Bend is { } faceBend)
                {
                    measured.Second(sample.U, sample.V, out var su1, out var sv1, out var suu, out var suv, out var svv);
                    double error = double.PositiveInfinity;
                    if (ns.Magnitude > 0 && Bend.Of(su1, sv1, suu, suv, svv, ns.Normalized()) is { } own)
                    {
                        var turned = ns.Dot(nf) < 0 ? own.Negated() : own;
                        var cmp = Compared(turned, faceBend, nf, size);
                        error = cmp.Error;
                        if (s_fillTrace is not null)
                        {
                            var along = (su1 * sample.AcrossV - sv1 * sample.AcrossU).Normalized();
                            var acrossW = nf.Cross(along).Normalized();
                            double big = Math.Max(Math.Max(cmp.K1, cmp.K2), 1 / size);
                            acrossOff = Math.Max(acrossOff, Math.Abs(turned.Form(acrossW, acrossW) - faceBend.Form(acrossW, acrossW)) / big);
                            alongOff = Math.Max(alongOff, Math.Abs(turned.Form(along, along) - faceBend.Form(along, along)) / big);
                            twistOff = Math.Max(twistOff, Math.Abs(turned.Form(along, acrossW) - faceBend.Form(along, acrossW)) / big);
                        }
                    }
                    if (!(error <= bent))
                        (bentRun, bentAt) = (sample.Run, sample.Target);
                    bent = Math.Max(double.IsNaN(bent) ? 0 : bent, error);
                }
            }
        }
        var grid = new FillGrid { Cells = cells, Nu = nu, Nv = nv, UKnots = uKnots, VKnots = vKnots, Poles = result, WorstSample = worst, AngleSample = angled };
        grid.RunDeviation = runDeviation;
        grid.Deviation = runDeviation.Max();
        grid.Angle = angle;
        grid.Bent = bent;
        (grid.BentRun, grid.BentAt) = (bentRun, bentAt);
        s_fillTrace?.Invoke(string.Create(CultureInfo.InvariantCulture, $"  bent across {acrossOff:G3} along {alongOff:G3} twist {twistOff:G3}"));
        grid.Rounds = rounds;
        grid.RoundsUnsettled = roundsUnsettled;
        grid.Timing = string.Create(CultureInfo.InvariantCulture, $"assemble {assembled:F0} gather {gathered:F0} factor {factored:F0} solve {solved:F0} measure {Lap():F0} ms");
        return grid;
    }

    // The poles of a grid of `cells` along the domain box's longer side (as Solved makes it)
    private static int Poles(FillDomain domain, int cells)
    {
        double h = Math.Max(domain.Width, domain.Height) / cells;
        int ku = Math.Max(1, (int)Math.Ceiling(domain.Width / h - 1e-9)), kv = Math.Max(1, (int)Math.Ceiling(domain.Height / h - 1e-9));
        return (ku + FillDegree) * (kv + FillDegree);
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
        Span<double> b = stackalloc double[4 * (p + 1)];
        for (int c = 0; c < cells; c++)
        {
            double a0 = knots[p + c], a1 = knots[p + c + 1];
            var orders = new double[4][,];
            for (int o = 0; o < 4; o++)
                orders[o] = new double[p + 1, p + 1];
            for (int g = 0; g < gx.Length; g++)
            {
                double u = a0 + gx[g] * (a1 - a0), w = gw[g] * (a1 - a0);
                Basis(p + c, u, knots, b);
                for (int o = 0; o < 4; o++)
                    for (int i = 0; i <= p; i++)
                        for (int j = 0; j <= p; j++)
                            orders[o][i, j] += w * b[o * (p + 1) + i] * b[o * (p + 1) + j];
            }
            result[c] = orders;
        }
        return result;
    }

    // The cells the outline passes through: each segment's pieces no longer than half a cell, and their boxes (so a few
    // more cells than it cuts, never fewer)
    private static bool[,] CutCells(List<Point2D> outline, double[] uKnots, double[] vKnots, int ku, int kv)
    {
        const int p = FillDegree;
        var cut = new bool[ku, kv];
        double u0 = uKnots[p], v0 = vKnots[p], h = uKnots[p + 1] - uKnots[p];
        for (int i = 0; i < outline.Count; i++)
        {
            var (a, b) = (outline[i], outline[(i + 1) % outline.Count]);
            int pieces = Math.Max(1, (int)Math.Ceiling(a.DistanceTo(b) / (0.5 * h)));
            for (int piece = 0; piece < pieces; piece++)
            {
                var c = a + (b - a) * ((double)piece / pieces);
                var d = a + (b - a) * ((double)(piece + 1) / pieces);
                int i0 = Math.Clamp((int)Math.Floor((Math.Min(c.X, d.X) - u0) / h), 0, ku - 1), i1 = Math.Clamp((int)Math.Floor((Math.Max(c.X, d.X) - u0) / h), 0, ku - 1);
                int j0 = Math.Clamp((int)Math.Floor((Math.Min(c.Y, d.Y) - v0) / h), 0, kv - 1), j1 = Math.Clamp((int)Math.Floor((Math.Max(c.Y, d.Y) - v0) / h), 0, kv - 1);
                for (int ci = i0; ci <= i1; ci++)
                    for (int cj = j0; cj <= j1; cj++)
                        cut[ci, cj] = true;
            }
        }
        return cut;
    }

    // The thin plate over the part of a cut cell inside the domain: the outline clipped to the cell (Sutherland-Hodgman),
    // fan-triangulated with signed areas, each triangle by collapsed (Duffy) Gauss-Legendre: the integrand is of total
    // degree 4p - 4 = 16 in the cell, 17 with the collapse's factor, so 9 points a direction are exact (2 x 9 - 1 = 17)
    private static void CutCell(CellClip clip, double[] uKnots, double[] vKnots, int ci, int cj, int nv, double weight, bool third, Action<int, int, double> add)
    {
        const int p = FillDegree, local = (p + 1) * (p + 1);
        double s0 = uKnots[p + ci], s1 = uKnots[p + ci + 1], t0 = vKnots[p + cj], t1 = vKnots[p + cj + 1];
        var piece = clip.Cell(t0, t1);
        if (piece.Count < 3)
            return;
        var (qx, qw) = CutGauss;
        Span<double> bu = stackalloc double[4 * (p + 1)];
        Span<double> bv = stackalloc double[4 * (p + 1)];
        Span<double> uu = stackalloc double[local];
        Span<double> uv = stackalloc double[local];
        Span<double> vv = stackalloc double[local];
        Span<double> uuu = stackalloc double[third ? local : 0];
        Span<double> uuv = stackalloc double[third ? local : 0];
        Span<double> uvv = stackalloc double[third ? local : 0];
        Span<double> vvv = stackalloc double[third ? local : 0];
        var sum = clip.Sum;
        Array.Clear(sum);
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
                    if (third)
                    {
                        // The curvature's variation: uuu² + 3 uuv² + 3 uvv² + vvv²
                        for (int i = 0; i <= p; i++)
                            for (int j = 0; j <= p; j++)
                            {
                                int l = i * (p + 1) + j;
                                uuu[l] = bu[3 * (p + 1) + i] * bv[j];
                                uuv[l] = bu[2 * (p + 1) + i] * bv[p + 1 + j];
                                uvv[l] = bu[p + 1 + i] * bv[2 * (p + 1) + j];
                                vvv[l] = bu[i] * bv[3 * (p + 1) + j];
                            }
                        for (int l = 0; l < local; l++)
                        {
                            double a1 = w * uuu[l], a2 = 3 * w * uuv[l], a3 = 3 * w * uvv[l], a4 = w * vvv[l];
                            for (int m = l; m < local; m++)
                                sum[l * local + m] += a1 * uuu[m] + a2 * uuv[m] + a3 * uvv[m] + a4 * vvv[m];
                        }
                        continue;
                    }
                    for (int i = 0; i <= p; i++)
                        for (int j = 0; j <= p; j++)
                        {
                            int l = i * (p + 1) + j;
                            uu[l] = bu[2 * (p + 1) + i] * bv[j];
                            uv[l] = bu[p + 1 + i] * bv[p + 1 + j];
                            vv[l] = bu[i] * bv[2 * (p + 1) + j];
                        }
                    for (int l = 0; l < local; l++)
                    {
                        double a1 = w * uu[l], a2 = 2 * w * uv[l], a3 = w * vv[l];
                        for (int m = l; m < local; m++)
                            sum[l * local + m] += a1 * uu[m] + a2 * uv[m] + a3 * vv[m];
                    }
                }
        }
        for (int l = 0; l < local; l++)
        {
            int a = (ci + l / (p + 1)) * nv + (cj + l % (p + 1));
            for (int m = 0; m < local; m++)
                add(a, (ci + m / (p + 1)) * nv + (cj + m % (p + 1)), weight * sum[Math.Min(l, m) * local + Math.Max(l, m)]);
        }
    }

    // A polygon clipped to an axis-aligned rectangle (Sutherland-Hodgman), one side at a time: s0, s1 (a column, once for
    // all its cells), then t0, t1 (the cell); for a polygon that isn't convex the result may carry zero-area bridges along
    // the rectangle's sides, which signed integration cancels. Its buffers, and the cell's sums, are kept from cell to cell
    private sealed class CellClip
    {
        private List<Point2D> _column = [], _below = [], _cell = [];
        public double[] Sum { get; } = new double[(FillDegree + 1) * (FillDegree + 1) * (FillDegree + 1) * (FillDegree + 1)];

        public void Column(List<Point2D> outline, double s0, double s1)
        {
            var left = _below;
            Clip(outline, left, 0, s0);
            Clip(left, _column, 1, s1);
        }

        public List<Point2D> Cell(double t0, double t1)
        {
            Clip(_column, _below, 2, t0);
            Clip(_below, _cell, 3, t1);
            return _cell;
        }

        private static void Clip(List<Point2D> current, List<Point2D> next, int side, double at)
        {
            next.Clear();
            bool In(Point2D q) => side switch { 0 => q.X >= at, 1 => q.X <= at, 2 => q.Y >= at, _ => q.Y <= at };
            Point2D Crossing(Point2D a, Point2D b)
            {
                double f = side < 2 ? (at - a.X) / (b.X - a.X) : (at - a.Y) / (b.Y - a.Y);
                double x = a.X + f * (b.X - a.X), y = a.Y + f * (b.Y - a.Y);
                return side < 2 ? new(at, y) : new(x, at);
            }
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
        }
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

    // The degree + 1 basis functions nonzero at u and their first three derivatives (The NURBS Book, A2.3): ders[order * (p + 1) + j]
    private static void Basis(int span, double u, double[] knots, Span<double> ders)
    {
        const int p = FillDegree, orders = 3;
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
