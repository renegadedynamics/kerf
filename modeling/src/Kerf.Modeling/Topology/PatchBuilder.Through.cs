using System.Globalization;
using static Kerf.Modeling.DenseMeasure;

namespace Kerf.Modeling;

/// <summary>
/// Curves inside the loop that the variational fill passes through (decision 93401): a network's inner curves, when the
/// network is asked tangent or curvature continuous at its boundary. Each curve is held at points along it, as the loop is
/// along its sides, without anything across; where each point lies on the fill's molded domain is found through a
/// reference surface whose four boundary isos run along the loop's four sides (the network's Gordon surface), carried into
/// the domain by the Coons map of the reference's boundary onto the domain's outline (the corner correspondence).
/// </summary>
internal static partial class PatchBuilder
{
    // Points per side of the reference's boundary tabulated on the domain, for the Coons map
    private const int ThroughBoundarySamples = 256;
    // A reference boundary point may be this many tolerances from the loop at most: else the reference doesn't run along it
    private const double ThroughBoundaryReach = 10;
    // A curve's point mapped outside the domain's outline by more than this (the domain's longer side 1) is refused: the map
    // doesn't hold it inside
    private const double ThroughOutside = 1e-3;

    /// <summary>The curves a fill passes through, and the reference surface that places them on its domain; the fill sets
    /// each curve's measured deviation from the face, both ways, and where it is largest.</summary>
    internal sealed class FillThrough
    {
        public required BSplineSurface Reference { get; init; }
        public required IReadOnlyList<ThroughCurve> Curves { get; init; }
        public double[] Deviation { get; set; } = [];
        public Point3D[] WorstAt { get; set; } = [];
        public int Poles { get; set; }
    }

    /// <summary>One curve the fill passes through: its name for messages ("section 2"), its curve and range, and its points
    /// held, each at curve parameter <see cref="T"/> and at <see cref="OnReference"/> on the reference surface.</summary>
    internal sealed record ThroughCurve(string Name, Curve3D Curve, Interval Range, double[] T, (double U, double V)[] OnReference);

    /// <summary>
    /// The points each curve is held at on the domain (each curve its own run, numbered after the loop's), and each curve's
    /// path on the domain; null with the reason where the reference's boundary doesn't run along the loop, or a curve maps
    /// outside the domain.
    /// </summary>
    private static (List<FillSample> Samples, List<Point2D[]> Paths)? ThroughSamples(FillDomain domain, Loop loop, FillThrough through, out string? why)
    {
        why = null;
        var reference = through.Reference;
        var (ub, vb) = reference.Bounds;
        // Each boundary iso of the reference, tabulated on the domain: its points carried to the nearest run's curve on the
        // domain at their parameter there
        Point2D[]? Side(Func<double, Point3D> at, string name, out string? off)
        {
            off = null;
            var table = new Point2D[ThroughBoundarySamples + 1];
            for (int k = 0; k <= ThroughBoundarySamples; k++)
            {
                var p = at((double)k / ThroughBoundarySamples);
                var run = loop.Runs.MinBy(r => Distance(r.Curve, r.Range, p))!;
                double gap = Distance(run.Curve, run.Range, p);
                if (!(gap <= ThroughBoundaryReach * loop.Tolerance))
                {
                    off = string.Create(CultureInfo.InvariantCulture, $"the reference surface's {name} side passes {gap:G3} mm from the loop at {Formatting.Point(p)}");
                    return null;
                }
                var piece = domain.Pieces.First(x => x.Run == run);
                table[k] = piece.OnDomain.Evaluate(ParameterNear(run.Curve, run.Range, p));
            }
            return table;
        }
        double U(double s) => ub.Minimum + s * (ub.Maximum - ub.Minimum);
        double V(double t) => vb.Minimum + t * (vb.Maximum - vb.Minimum);
        if (Side(s => reference.Evaluate(U(s), vb.Minimum), "first", out why) is not { } bottom
            || Side(s => reference.Evaluate(U(s), vb.Maximum), "second", out why) is not { } top
            || Side(t => reference.Evaluate(ub.Minimum, V(t)), "third", out why) is not { } left
            || Side(t => reference.Evaluate(ub.Maximum, V(t)), "fourth", out why) is not { } right)
            return null;
        static Point2D Lerp(Point2D[] table, double s)
        {
            double x = Math.Clamp(s, 0, 1) * (table.Length - 1);
            int k = Math.Min((int)x, table.Length - 2);
            double f = x - k;
            return new Point2D(table[k].X + f * (table[k + 1].X - table[k].X), table[k].Y + f * (table[k + 1].Y - table[k].Y));
        }
        // The Coons map of the four sides: the reference's (u, v), as fractions (s, t), to the domain
        Point2D Map(double s, double t)
        {
            Point2D b = Lerp(bottom, s), c = Lerp(top, s), l = Lerp(left, t), r = Lerp(right, t);
            double x = (1 - t) * b.X + t * c.X + (1 - s) * l.X + s * r.X
                       - ((1 - s) * (1 - t) * bottom[0].X + s * (1 - t) * bottom[^1].X + (1 - s) * t * top[0].X + s * t * top[^1].X);
            double y = (1 - t) * b.Y + t * c.Y + (1 - s) * l.Y + s * r.Y
                       - ((1 - s) * (1 - t) * bottom[0].Y + s * (1 - t) * bottom[^1].Y + (1 - s) * t * top[0].Y + s * t * top[^1].Y);
            return new Point2D(x, y);
        }
        var samples = new List<FillSample>();
        var paths = new List<Point2D[]>();
        for (int c = 0; c < through.Curves.Count; c++)
        {
            var curve = through.Curves[c];
            int n = curve.T.Length;
            var points = new Point3D[n];
            var path = new Point2D[n];
            for (int k = 0; k < n; k++)
            {
                points[k] = curve.Curve.Evaluate(curve.T[k]);
                var (u, v) = curve.OnReference[k];
                path[k] = Map((u - ub.Minimum) / (ub.Maximum - ub.Minimum), (v - vb.Minimum) / (vb.Maximum - vb.Minimum));
                if (!InsideOutline(domain.Outline, path[k].X, path[k].Y) && OutlineDistance(domain.Outline, path[k].X, path[k].Y) > ThroughOutside)
                {
                    why = string.Create(CultureInfo.InvariantCulture, $"{curve.Name}'s point at {Formatting.Point(points[k])} maps outside the fill's domain");
                    return null;
                }
            }
            // Each point weighted by its share of the curve's length, so a curve weighs as a side does (its weights summing to 1)
            double length = 0;
            for (int k = 0; k + 1 < n; k++)
                length += points[k].DistanceTo(points[k + 1]);
            if (!(length > 0))
            {
                why = $"{curve.Name} has no length";
                return null;
            }
            for (int k = 0; k < n; k++)
            {
                double share = 0.5 * ((k > 0 ? points[k].DistanceTo(points[k - 1]) : 0) + (k + 1 < n ? points[k].DistanceTo(points[k + 1]) : 0)) / length;
                samples.Add(new FillSample(loop.Runs.Count + c, path[k].X, path[k].Y, points[k], null, 0, 0, share));
            }
            paths.Add(path);
        }
        return (samples, paths);
    }

    /// <summary>
    /// Each curve the fill passes through against the face's surface, both ways, densely (as the loop's edges are measured,
    /// on every span of the curve and of the surface along its path, and Brent about each largest): the surface along the curve's path on the domain from the curve, and the
    /// curve's points from the surface. Its largest distance and where; +∞ where the face has no surface.
    /// </summary>
    private static (double[] Deviation, Point3D[] At) ThroughMeasured(Face face, FillThrough through, List<Point2D[]> paths, double tolerance)
    {
        int count = through.Curves.Count;
        var deviation = new double[count];
        var at = new Point3D[count];
        if (!face.ToSurface().TryGetValue(out var surface))
        {
            Array.Fill(deviation, double.PositiveInfinity);
            return (deviation, at);
        }
        var spans = SurfaceSpans.Of(face);
        for (int c = 0; c < count; c++)
        {
            var curve = through.Curves[c];
            var path = paths[c];
            int n = path.Length - 1;
            (int K, double F) Piece(double s)
            {
                double x = Math.Clamp(s, 0, 1) * n;
                int k = Math.Min((int)x, n - 1);
                return (k, x - k);
            }
            Point2D Uv(double s)
            {
                var (k, f) = Piece(s);
                return new Point2D(path[k].X + f * (path[k + 1].X - path[k].X), path[k].Y + f * (path[k + 1].Y - path[k].Y));
            }
            // Parted at the curve's knots (its parameter T piecewise linear in s) and where the path crosses the face's
            // surface's knot lines (decision 96601)
            var breaks = new Breaks();
            var (knots, each) = Stretches(curve.Curve, curve.Range);
            breaks.Take(each);
            foreach (double t in knots)
            {
                int k = Array.BinarySearch(curve.T, t);
                k = k >= 0 ? Math.Min(k, n - 1) : Math.Clamp(~k - 1, 0, n - 1);
                double width = curve.T[k + 1] - curve.T[k];
                breaks.Add((k + (width > 0 ? Math.Clamp((t - curve.T[k]) / width, 0, 1) : 0)) / n);
            }
            breaks.Crossings(Uv, spans);
            var sites = breaks.Sites();
            // Feet found in order (Near): kept within half the tolerance, so the figure may overstate by that, never understate
            var near = new Near(curve.Curve, curve.Range, 0.5 * tolerance);
            double worst = 0;
            Point3D worstAt = curve.Curve.Evaluate(curve.T[0]);
            // The surface along the path, from the curve
            double away = Largest(s =>
            {
                var uv = Uv(s);
                var q = surface.Evaluate(uv.X, uv.Y);
                double d = near.Distance(q);
                if (d > worst)
                    (worst, worstAt) = (d, q);
                return d;
            }, sites);
            // The curve's points, from the surface
            double onto = Largest(s =>
            {
                var (k, f) = Piece(s);
                var p = curve.Curve.Evaluate(curve.T[k] + f * (curve.T[k + 1] - curve.T[k]));
                var uv = Uv(s);
                double d = NearestOn(surface, p, uv.X, uv.Y).DistanceTo(p);
                if (d > worst)
                    (worst, worstAt) = (d, p);
                return d;
            }, sites);
            deviation[c] = Math.Max(away, onto);
            at[c] = worstAt;
        }
        return (deviation, at);
    }
}
