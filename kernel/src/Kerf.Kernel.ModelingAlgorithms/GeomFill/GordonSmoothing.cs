// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Splines;
using Kerf.Geometry;

namespace Kerf.Engine.Construction.Surfaces;

/// <summary>How a Gordon network's curves are brought to shared crossing parameters.</summary>
internal enum GordonLaw
{
    /// <summary>Linear between crossings, as OCCT's: the surface has a crease at each inner crossing.</summary>
    Linear,
    /// <summary>Quadratic pieces with one continuous derivative: twice the curves' degree.</summary>
    Quadratic,
    /// <summary>Cubic pieces with two continuous derivatives: three times the curves' degree.</summary>
    Cubic,
}

/// <summary>Which surface a Gordon network was given (decision 84101): smooth, or why it was left as OCCT makes it.</summary>
internal enum GordonForm
{
    /// <summary>OCCT's, with no crease worth smoothing.</summary>
    Plain,
    /// <summary>Made again by a smooth law.</summary>
    Smooth,
    /// <summary>Creased: closed, or no smooth law could be had or built.</summary>
    CreasedUnbuilt,
    /// <summary>Creased: the smooth surface would take too many poles.</summary>
    CreasedTooLarge,
    /// <summary>Creased: the smooth surface bends much more sharply, or folds (<see cref="GordonSmoothing.IsFairAs"/>).</summary>
    CreasedFairer,
}

/// <summary>
/// Kerf (decision 84101): brings the curves of one family of a Gordon network to shared crossing parameters by a law
/// that is smooth, where OCCT's (<see cref="GordonUtilities.RebuildCurve"/>) is linear between crossings.
/// </summary>
/// <remarks>
/// A linear law changes each curve's speed at every crossing by a ratio of that curve's own. Along the curve that is
/// harmless, but between two curves the surface blends derivatives that jump by different ratios, so its normal jumps too:
/// a real crease across the whole surface at every inner crossing. Here each curve C is replaced by C(f), f a smooth
/// rising function through its crossings: the same curve, exactly, at two or three times its degree, as continuous at the
/// crossings as f is. Where every curve of the family has the same number of knots, in the same places among its
/// crossings, f also takes each curve's knots to shared ones, so the family has one curve's knots and not all of theirs.
/// </remarks>
internal sealed class GordonSmoothing
{
    /// <summary>
    /// The law <see cref="Kerf.Construction.Surfaces.Gordon"/> uses, for the calling flow, where a test asks for one;
    /// null for the default, quadratic (decision 84101).
    /// </summary>
    internal static readonly AsyncLocal<GordonLaw?> Asked = new();

    /// <summary>
    /// The turn of the normal (radians) from which a crease counts: 0.003 degrees, where a fillet beside one first loses
    /// size (measured, decision 84101). A surface creased less is left as OCCT's law makes it, to the bit.
    /// </summary>
    internal const double LeastCrease = 0.003 * Math.PI / 180;

    /// <summary>
    /// The turn (radians) from which a crease counts, for the calling flow, in place of <see cref="LeastCrease"/>: null,
    /// the default, leaves that. A switch for measuring what smoothing smaller creases would cost and change; nothing sets
    /// it but tests.
    /// </summary>
    internal static readonly AsyncLocal<double?> AskedLeast = new();

    /// <summary>
    /// Whether a smooth surface is kept however unfair, or however many times the poles, for the calling flow: a switch for
    /// measuring what is turned away; nothing sets it but tests.
    /// </summary>
    internal static readonly AsyncLocal<bool> AskedAnyway = new();

    /// <summary>The most poles a smooth surface may take whatever the linear law's takes: Kerf.Modeling refuses a network of
    /// more, so one just under it isn't smoothed past it.</summary>
    internal const long MostPoles = 250_000;

    /// <summary>
    /// How many times the linear law's poles the smooth one may take: the square of its degree's times the curves'. Where
    /// the curves' knots line up it takes fewer (a knot of multiplicity p becomes one of 2p - 1 or 3p - 2 in each
    /// direction); more says the knots don't line up, and the surface would be many times slower to use for a small crease.
    /// It is a ratio of whole numbers that the curves' knots alone decide, so no last digit of a point turns it.
    /// </summary>
    internal static long MostTimesLinear(GordonLaw law) => law == GordonLaw.Cubic ? 9 : 4;

    // Parameters nearer than this are one, as everywhere in the Gordon construction
    private const double Same = 1e-9;
    // A law must rise everywhere by at least this fraction of its least mean slope
    private const double LeastRise = 0.05;
    // A slope at a point of a law with a knot more in each piece, at most this many times the mean of either piece beside
    // it: the slope at the knot between, 2 m - (a + b) / 2, is then at least half the piece's mean m, so it never nears nought
    private const double MostOfMean = 1.5;

    private readonly BSplineCurve3D[] _curves;
    private readonly Law[] _laws;
    private readonly double[] _knots;
    private readonly int[] _mults;
    private readonly int _degree;

    private readonly double[] _targets;

    private GordonSmoothing(BSplineCurve3D[] curves, Law[] laws, double[] targets, double[] knots, int[] mults, int degree) =>
        (_curves, _laws, _targets, _knots, _mults, _degree) = (curves, laws, targets, knots, mults, degree);

    /// <summary>
    /// The poles the surface takes along this family's curves: the curves' own, and those of each knot the blending across
    /// adds between them (a cubic's, at the average of three crossings: <see cref="NetworkSurface"/>). Counted before
    /// anything is built, so that a surface that would be too large costs no time.
    /// </summary>
    public long PoleCount()
    {
        long count = _mults.Sum() - _degree - 1;
        for (int k = 1; k + 3 < _targets.Length; k++)
        {
            double at = (_targets[k] + _targets[k + 1] + _targets[k + 2]) / 3;
            if (!_knots.Any(knot => Math.Abs(knot - at) <= Same))
                count += Math.Max(1, _degree - 2);
        }
        return count;
    }

    /// <summary>
    /// The smooth law of each curve of a family. <paramref name="crossings"/> is each curve's parameter (0 to 1) at every
    /// crossing, <paramref name="targets"/> the shared ones, both rising. Null where the family needs none (every curve
    /// crosses at the shared parameters already, or nothing crosses between its ends) or can have none (the degree would
    /// be too high); <paramref name="needed"/> says which.
    /// </summary>
    public static GordonSmoothing? Plan(GordonLaw law, BSplineCurve3D[] curves, double[][] crossings, double[] targets, out bool needed)
    {
        bool Inner(double t) => t > Same && t < 1 - Same;
        needed = targets.Any(Inner) && crossings.Any(c => c.Zip(targets).Any(x => Math.Abs(x.First - x.Second) > Same));
        if (!needed || law == GordonLaw.Linear)
            return null;
        int degree = (law == GordonLaw.Cubic ? 3 : 2) * curves.Max(c => c.Degree);
        if (degree > BSplineCurve3D.MaxDegree)
            return null;

        // Each curve's crossings and knots inside it, in order, those at one place together
        var places = new List<Place>[curves.Length];
        for (int i = 0; i < curves.Length; i++)
        {
            var at = new List<Place>();
            for (int k = 0; k < targets.Length; k++)
                if (Inner(targets[k]) && Inner(crossings[i][k]))
                    at.Add(new Place(crossings[i][k], k, -1));
                else if (Inner(targets[k]) || Inner(crossings[i][k]))
                    return null;    // at an end of some curves and not of others
            for (int k = 2; k < curves[i].KnotCount; k++)
            {
                double knot = curves[i].Knot(k);
                int same = at.FindIndex(p => p.Crossing >= 0 && Math.Abs(p.At - knot) <= Same);
                if (same >= 0)
                    at[same] = at[same] with { Knot = k };
                else
                    at.Add(new Place(knot, -1, k));
            }
            at.Sort((x, y) => x.At.CompareTo(y.At));
            places[i] = at;
        }
        bool alike = places.All(p => p.Select(x => (x.Crossing, x.Knot)).SequenceEqual(places[0].Select(x => (x.Crossing, x.Knot))));
        return (alike ? Made(law, curves, places, targets, degree, true) : null) ?? Made(law, curves, places, targets, degree, false);
    }

    private readonly record struct Place(double At, int Crossing, int Knot);

    private static GordonSmoothing? Made(GordonLaw law, BSplineCurve3D[] curves, List<Place>[] places, double[] targets, int degree, bool alike)
    {
        // The laws: through the crossings, and through the knots where the curves' are alike
        var laws = new Law[curves.Length];
        double[] shared = [];
        for (int i = 0; i < curves.Length; i++)
        {
            var through = alike ? places[i] : [.. places[i].Where(p => p.Crossing >= 0)];
            if (i == 0)
                shared = [0, .. through.Select((p, k) => p.Crossing >= 0 ? targets[p.Crossing] : places.Average(q => q[k].At)), 1];
            double[] own = [0, .. through.Select(p => p.At), 1];
            for (int k = 0; k + 1 < own.Length; k++)
                if (!(own[k + 1] - own[k] > Same) || !(shared[k + 1] - shared[k] > Same))
                    return null;
            laws[i] = law == GordonLaw.Cubic ? Law.Cubic(shared, own) : Law.Quadratic(shared, own);
        }
        // One continuity for the family: the least of its laws'
        int smooth = laws.Min(l => l.Continuity);

        var knots = new SortedDictionary<double, int>();
        void Add(double at, int mult)
        {
            foreach (double near in knots.Keys)
                if (Math.Abs(near - at) <= Same)
                {
                    knots[near] = Math.Max(knots[near], mult);
                    return;
                }
            knots[at] = mult;
        }
        for (int i = 0; i < curves.Length; i++)
            foreach (double at in laws[i].Knots)
                Add(at, degree - smooth);
        for (int i = 0; i < curves.Length; i++)
            foreach (var p in places[i].Where(p => p.Knot >= 0))
            {
                // C(f) is as smooth at C's knot as C is there (a corner stays one), and no smoother than f where f has a knot
                int kept = Math.Max(0, curves[i].Degree - curves[i].Multiplicity(p.Knot));
                int k = alike ? places[i].IndexOf(p) + 1 : -1;
                Add(k > 0 ? shared[k] : laws[i].Inverse(p.At), degree - kept);
            }
        return new GordonSmoothing(curves, laws, targets, [0, .. knots.Keys, 1], [degree + 1, .. knots.Values, degree + 1], degree);
    }

    /// <summary>
    /// The largest turn of a surface's normal (radians) across its inner knots repeated to its degree, at its degree plus
    /// two points on each span along them: from the poles either side of the row on the knot, so exact but for rounding.
    /// </summary>
    internal static double LargestTurn(BSplineSurface surface)
    {
        double largest = 0;
        if (surface.IsUPeriodic || surface.IsVPeriodic)
            return 0;   // a closed network: the law would have to join up at the seam too, so it is left as it is
        foreach (var s in new[] { surface, surface.SwappedUV() })
        {
            int row = 1;
            for (int k = 2; k < s.UKnotCount; k++)
            {
                row += s.UMultiplicity(k);
                if (s.UMultiplicity(k) < s.UDegree)
                    continue;
                BSplineCurve3D before = Row(s, row - 1), line = Row(s, row), after = Row(s, row + 1);
                for (int j = 1; j < s.VKnotCount; j++)
                    for (int g = 0; g < s.VDegree + 2; g++)
                    {
                        double t = s.VKnot(j) + (s.VKnot(j + 1) - s.VKnot(j)) * (g + 0.5) / (s.VDegree + 2);
                        Point3D at = line.Evaluate(t);
                        Vector3D along = line.Derivative(t, 1), a = (at - before.Evaluate(t)).Cross(along), b = (after.Evaluate(t) - at).Cross(along);
                        if (a.Magnitude > 0 && b.Magnitude > 0)
                            largest = Math.Max(largest, Math.Atan2(a.Cross(b).Magnitude, a.Dot(b)));
                    }
            }
        }
        return largest;
    }

    /// <summary>
    /// Whether the smooth surface is about as fair as the creased one it would replace (decision 84107): turned over
    /// nowhere that one isn't, bent nowhere more than twice as sharply as that is at its sharpest, and with at most a
    /// quarter more bending energy, but for a bend too slight to matter at its size. Where the crossings are spaced very
    /// unevenly a curve's law nearly stops in places, and the surface bends there to a hundred times the
    /// curvature or more, or folds.
    /// </summary>
    internal static bool IsFairAs(BSplineSurface smooth, BSplineSurface creased)
    {
        const double MostSharper = 2, MostEnergy = 1.25;
        var (turnsOver, sharper, energy) = Fairness(smooth, creased);
        return !turnsOver && sharper <= MostSharper && energy <= MostEnergy;
    }

    /// <summary>
    /// How the smooth surface compares with the creased one: whether its normal is turned over anywhere, and how many times
    /// that one's its largest curvature and its bending energy (the squares of the principal curvatures over its area) are.
    /// Each has a floor by the network's size, a bend of a radius of twenty times its size, so a flat network's rounding is
    /// never a ratio. Taken at three Gauss points each way of every span of the smooth one, so off the creases, the creased
    /// one at the same parameters.
    /// </summary>
    internal static (bool TurnsOver, double Sharper, double Energy) Fairness(BSplineSurface smooth, BSplineSurface creased)
    {
        const double SlightBend = 0.05;
        double[] at = [-Math.Sqrt(0.6), 0, Math.Sqrt(0.6)], by = [5 / 9.0, 8 / 9.0, 5 / 9.0];
        double area = 0;
        bool turnsOver = false;
        double[] sharpest = [0, 0], energy = [0, 0];
        var normals = new Vector3D[2];
        for (int i = 1; i < smooth.UKnotCount; i++)
        {
            Cancellation.ThrowIfRequested();
            double u0 = smooth.UKnot(i), hu = 0.5 * (smooth.UKnot(i + 1) - u0);
            for (int j = 1; j < smooth.VKnotCount; j++)
            {
                double v0 = smooth.VKnot(j), hv = 0.5 * (smooth.VKnot(j + 1) - v0);
                for (int a = 0; a < 3; a++)
                    for (int b = 0; b < 3; b++)
                    {
                        for (int which = 0; which < 2; which++)
                        {
                            var d = (which == 0 ? smooth : creased).Derivatives(u0 + hu * (1 + at[a]), v0 + hv * (1 + at[b]), 2);
                            var normal = d.DerivativeU.Cross(d.DerivativeV);
                            double size = normal.Magnitude;
                            normals[which] = normal;
                            if (!(size > 0))
                                continue;
                            normal /= size;
                            double e = d.DerivativeU.Dot(d.DerivativeU), f = d.DerivativeU.Dot(d.DerivativeV), g = d.DerivativeV.Dot(d.DerivativeV);
                            double l = d.DerivativeUU.Dot(normal), m = d.DerivativeUV.Dot(normal), n = d.DerivativeVV.Dot(normal), under = size * size;
                            // The principal curvatures' sum and product, so the sum of their squares and the larger
                            double sum = (e * n - 2 * f * m + g * l) / under, product = (l * n - m * m) / under;
                            double weight = by[a] * by[b] * hu * hv * size;
                            sharpest[which] = Math.Max(sharpest[which], 0.5 * (Math.Abs(sum) + Math.Sqrt(Math.Max(0, sum * sum - 4 * product))));
                            energy[which] += weight * Math.Max(0, sum * sum - 2 * product);
                            if (which == 1)
                                area += weight;
                        }
                        if (normals[0].Dot(normals[1]) < 0)
                            turnsOver = true;
                    }
            }
        }
        double Over(double x, double y, double floor) => Math.Max(x, floor) / Math.Max(y, floor);
        return (turnsOver, Over(sharpest[0], sharpest[1], SlightBend / Math.Sqrt(area)), Over(energy[0], energy[1], SlightBend * SlightBend));
    }

    // The row's poles as a curve in v
    private static BSplineCurve3D Row(BSplineSurface surface, int row)
    {
        int count = surface.VControlPointCount;
        var poles = new NCollection_Array1<Point3D>(1, count);
        var weights = new NCollection_Array1<double>(1, count);
        for (int k = 1; k <= count; k++)
            (poles[k], weights[k]) = (surface.Pole(row, k), surface.Weight(row, k));
        var knots = new NCollection_Array1<double>(1, surface.VKnotCount);
        var mults = new NCollection_Array1<int>(1, surface.VKnotCount);
        for (int k = 1; k <= surface.VKnotCount; k++)
            (knots[k], mults[k]) = (surface.VKnot(k), surface.VMultiplicity(k));
        return new BSplineCurve3D(poles, weights, knots, mults, surface.VDegree);
    }

    /// <summary>The curves composed with their laws, all of one degree on the same knots; null where one fails.</summary>
    public BSplineCurve3D[]? Curves()
    {
        var knots = new NCollection_Array1<double>(1, _knots.Length);
        var mults = new NCollection_Array1<int>(1, _mults.Length);
        for (int k = 0; k < _knots.Length; k++)
            (knots[k + 1], mults[k + 1]) = (_knots[k], _mults[k]);
        int count = BSplCLib.NbPoles(_degree, false, mults);
        var flat = new NCollection_Array1<double>(1, count + _degree + 1);
        BSplCLib.KnotSequence(knots, mults, flat);
        var made = new BSplineCurve3D[_curves.Length];
        for (int i = 0; i < _curves.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            var curve = _curves[i];
            // In homogeneous coordinates, relative to the first pole, so a curve far from the origin rounds with its size
            Point3D origin = curve.Pole(1);
            var from = new double[4 * curve.ControlPointCount];
            for (int k = 0; k < curve.ControlPointCount; k++)
            {
                double w = curve.IsRational ? curve.Weight(k + 1) : 1.0;
                Vector3D p = curve.Pole(k + 1) - origin;
                (from[4 * k], from[4 * k + 1], from[4 * k + 2], from[4 * k + 3]) = (p.X * w, p.Y * w, p.Z * w, w);
            }
            var to = new double[4 * count];
            BSplCLib.FunctionReparameterise(_laws[i], curve.Degree, curve.InternalKnotSequence(), 4, from, flat, _degree, to, out int status);
            if (status != 0)
                return null;
            var poles = new NCollection_Array1<Point3D>(1, count);
            var weights = new NCollection_Array1<double>(1, count);
            for (int k = 0; k < count; k++)
            {
                double w = curve.IsRational ? to[4 * k + 3] : 1.0;
                if (!RationalWeights.IsAllowed(w))
                    return null;
                poles[k + 1] = origin + new Vector3D(to[4 * k] / w, to[4 * k + 1] / w, to[4 * k + 2] / w);
                weights[k + 1] = w;
            }
            // Its ends are the curve's own, to the bit
            poles[1] = curve.Pole(1);
            poles[count] = curve.Pole(curve.ControlPointCount);
            made[i] = curve.IsRational ? new BSplineCurve3D(poles, weights, knots, mults, _degree)
                                       : new BSplineCurve3D(poles, knots, mults, _degree);
        }
        return made;
    }

    /// <summary>A curve's own parameter as a function of the shared one, rising from 0 to 1: a cubic a piece by its slopes
    /// at its knots (a quadratic law's are cubics whose third derivative is 0).</summary>
    internal sealed class Law : EvaluatorFunction
    {
        private readonly double[] _x, _y, _slope;

        private Law(double[] x, double[] y, double[] slope, int continuity) => (_x, _y, _slope, Continuity) = (x, y, slope, continuity);

        /// <summary>How many continuous derivatives it has.</summary>
        public int Continuity { get; }

        /// <summary>Its knots inside (0, 1).</summary>
        public IEnumerable<double> Knots => _x.Skip(1).Take(_x.Length - 2);


        /// <summary>Whether it rises everywhere: the least slope of any piece.</summary>
        public double LeastSlopeOfAll()
        {
            double least = double.PositiveInfinity;
            for (int k = 0; k + 1 < _x.Length; k++)
                least = Math.Min(least, LeastSlope((_y[k + 1] - _y[k]) / (_x[k + 1] - _x[k]), _slope[k], _slope[k + 1]));
            return least;
        }

        private static double[] Means(double[] x, double[] y) =>
            [.. Enumerable.Range(0, x.Length - 1).Select(k => (y[k + 1] - y[k]) / (x[k + 1] - x[k]))];

        /// <summary>The cubic spline with two continuous derivatives, or where it would run back the monotone cubic with one.</summary>
        public static Law Cubic(double[] x, double[] y)
        {
            var mean = Means(x, y);
            var made = new Law(x, y, Spline(x, mean), 2);
            return made.LeastSlopeOfAll() >= LeastRise * mean.Min() ? made : new Law(x, y, Monotone(x, mean), 1);
        }

        /// <summary>
        /// The quadratic with one continuous derivative and no knot but the points it goes through, its one free slope the
        /// one that bends it least; or, where that would run back, Schumaker's, with a knot more in each piece.
        /// </summary>
        public static Law Quadratic(double[] x, double[] y)
        {
            int n = x.Length;
            var mean = Means(x, y);
            // On a quadratic piece the slopes at the ends average the mean: each follows from the one before
            double[] fixedPart = new double[n], turn = new double[n];
            turn[0] = 1;
            double over = 0, under = 0;
            for (int k = 0; k + 1 < n; k++)
            {
                (fixedPart[k + 1], turn[k + 1]) = (2 * mean[k] - fixedPart[k], -turn[k]);
                double a = fixedPart[k + 1] - fixedPart[k], b = turn[k + 1] - turn[k], h = x[k + 1] - x[k];
                (over, under) = (over - a * b / h, under + b * b / h);
            }
            double first = over / under;
            var made = new Law(x, y, [.. fixedPart.Zip(turn).Select(s => s.First + s.Second * first)], 1);
            if (made.LeastSlopeOfAll() >= LeastRise * mean.Min())
                return made;
            var slope = Monotone(x, mean);
            for (int k = 0; k < n; k++)
                slope[k] = Math.Min(slope[k], MostOfMean * Math.Min(mean[Math.Max(0, k - 1)], mean[Math.Min(n - 2, k)]));
            List<double> px = [x[0]], py = [y[0]], ps = [slope[0]];
            for (int k = 0; k + 1 < n; k++)
            {
                // Halfway, with the slope that makes the two halves rise by what the piece does
                double h = x[k + 1] - x[k], s = 2 * mean[k] - 0.5 * (slope[k] + slope[k + 1]);
                px.AddRange([x[k] + 0.5 * h, x[k + 1]]);
                py.AddRange([y[k] + 0.25 * h * (slope[k] + s), y[k + 1]]);
                ps.AddRange([s, slope[k + 1]]);
            }
            return new Law([.. px], [.. py], [.. ps], 1);
        }

        // The least slope of a cubic between two points, of mean slope m and slopes a and b at its ends
        private static double LeastSlope(double m, double a, double b)
        {
            double least = Math.Min(a, b), bend = a + b - 2 * m;
            // The slope is a + 2 (3m - 2a - b) t + 3 bend t², least inside only where it bends upward
            double t = bend > 0 ? (2 * a + b - 3 * m) / (3 * bend) : -1;
            return t > 0 && t < 1 ? Math.Min(least, a - 3 * bend * t * t) : least;
        }

        // The slopes of the spline with two continuous derivatives, its first two pieces one cubic and its last two
        private static double[] Spline(double[] x, double[] mean)
        {
            int n = x.Length;
            double H(int k) => x[k + 1] - x[k];
            if (n == 2)
                return [mean[0], mean[0]];
            if (n == 3)
            {
                double bend = (mean[1] - mean[0]) / (x[2] - x[0]);
                return [mean[0] - bend * H(0), mean[0] + bend * H(0), mean[1] + bend * H(1)];
            }
            // Tridiagonal: below, on and above the diagonal
            double[] below = new double[n], on = new double[n], above = new double[n], s = new double[n];
            double first = H(0) + H(1), last = H(n - 2) + H(n - 3);
            (on[0], above[0]) = (H(1), first);
            s[0] = ((H(0) + 2 * first) * H(1) * mean[0] + H(0) * H(0) * mean[1]) / first;
            for (int k = 1; k + 1 < n; k++)
            {
                (below[k], on[k], above[k]) = (H(k), 2 * (H(k - 1) + H(k)), H(k - 1));
                s[k] = 3 * (H(k) * mean[k - 1] + H(k - 1) * mean[k]);
            }
            (below[n - 1], on[n - 1]) = (last, H(n - 3));
            s[n - 1] = (H(n - 2) * H(n - 2) * mean[n - 3] + (2 * last + H(n - 2)) * H(n - 3) * mean[n - 2]) / last;
            for (int k = 1; k < n; k++)
            {
                double f = below[k] / on[k - 1];
                on[k] -= f * above[k - 1];
                s[k] -= f * s[k - 1];
            }
            s[n - 1] /= on[n - 1];
            for (int k = n - 2; k >= 0; k--)
                s[k] = (s[k] - above[k] * s[k + 1]) / on[k];
            return s;
        }

        // The monotone cubic's slopes: the weighted harmonic mean of the means either side (Fritsch and Butland), which
        // is never 0 and never over three times the smaller, so every piece rises
        private static double[] Monotone(double[] x, double[] mean)
        {
            int n = x.Length;
            var s = new double[n];
            (s[0], s[n - 1]) = (mean[0], mean[n - 2]);
            for (int k = 1; k + 1 < n; k++)
            {
                double a = x[k] - x[k - 1], b = x[k + 1] - x[k];
                s[k] = 3 * (a + b) / ((2 * b + a) / mean[k - 1] + (b + 2 * a) / mean[k]);
            }
            return s;
        }

        public double Value(double w)
        {
            if (w <= _x[0])
                return _y[0];
            if (w >= _x[^1])
                return _y[^1];
            int k = Array.BinarySearch(_x, w);
            if (k >= 0)
                return _y[k];
            k = ~k - 1;
            double h = _x[k + 1] - _x[k], t = (w - _x[k]) / h, rise = _y[k + 1] - _y[k];
            double a = _slope[k] * h, b = _slope[k + 1] * h;
            return _y[k] + t * (a + t * (3 * rise - 2 * a - b + t * (a + b - 2 * rise)));
        }

        /// <summary>The shared parameter at which the law takes the value, by halving: it rises.</summary>
        public double Inverse(double value)
        {
            double low = _x[0], high = _x[^1];
            for (int step = 0; step < 80; step++)
            {
                double mid = 0.5 * (low + high);
                if (Value(mid) < value)
                    low = mid;
                else
                    high = mid;
            }
            return 0.5 * (low + high);
        }

        public override void Evaluate(int derivativeRequest, ReadOnlySpan<double> startEnd, double parameter, out double result, out int errorCode)
        {
            errorCode = derivativeRequest == 0 ? 0 : 1;
            result = errorCode == 0 ? Value(parameter) : 0;
        }
    }
}
