// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using Bernstein = Kerf.Fillets.PlanarCurvature.Bernstein;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 3384): what a sweep will meet, measured on its own laws before it is built (<see cref="Sweeps.Measure"/>).
/// <list type="bullet">
/// <item><b>Bends.</b> A section point p, in the plane of the frame it is carried in, folds back where 1 − κ·(p·n) ≤ 0, n
/// the unit normal towards the centre of curvature: so the measure is f = κ·h(n), h the sections' support function (their
/// furthest reach towards the centre). The frame's own turning adds only a motion in that plane and can't fold it. f &lt; 1
/// is proved on every piece of the spine, or a point with f ≥ 1 is found, or the piece is left in doubt:
/// <list type="bullet">
/// <item>κ̄, the largest curvature on a piece, is exact: on lines 0, circles 1/r, other conics in closed form; on a
/// B-spline's or Bézier's spans κ² = F/G³ in Bernstein form (F = |X′×X″|², G = |X′|²; for a rational span F = W⁶|W X′×X″ +
/// W″ X×X′ + W′ X″×X|², G = |W X′ − W′ X|²), its largest at the roots of F′G − 3FG′, isolated by subdivision, or at the
/// piece's ends: no peak can lie between samples, as there are none (decision 3130's method, taken to 3D).</item>
/// <item>The direction of n in the frame turns over a piece by at most ∫(|τ| + |ω|)ds: τ the torsion, bounded on a
/// polynomial span by Bernstein bounds of det(X′, X″, X‴) over |X′×X″|² (0 on a conic), ω the frame's turning against the
/// rotation-minimizing one (the closing twist's rate). h moves by at most R (the sections' whole reach) per radian, so
/// f ≤ κ̄·min(R, h(n at the middle) + R·Δθ). Where that can't be bounded (rational spans out of a plane, frames that follow
/// a direction or a rail) R stands for h: conservative.</item>
/// <item>A piece neither proved nor found tight is halved, down to 1e-12 of its edge; then it is left in doubt, and the
/// measure says so (<see cref="SweepBend.Proven"/> false).</item>
/// <item>Curves of other kinds (an offset curve) are sampled, 4096 points to an edge, and are proved only with a margin of
/// two: κ·R &lt; 0.5 at every sample.</item>
/// </list></item>
/// <item><b>Joins.</b> Each join of the spine's edges, its turn, and the sections' reach towards the inside of the turn in the
/// frames either side of it.</item>
/// <item><b>Twist.</b> The frames the sweep places its sections in, compared with a double-reflection transport of the first
/// one along them (across a corner, the least rotation): the largest angle between the two.</item>
/// </list>
/// </summary>
internal static class SweepMeasures
{
    private const int MostPieces = 200_000;

    public static SweepMeasure Measure(IReadOnlyList<Shape> profiles, Wire spine, SweepOptions options, MakePipeShell pipe, double? closing)
    {
        LocationLaw location = pipe.Location ?? throw new ConstructionErrorException("The sweep's laws weren't prepared.");
        Support support = SupportOf(pipe);
        double reach = support.Reach;
        double rate = options.Frame == SweepFrame.MinimalTwist && closing is { } c && pipe.SpineLength() > 0 ? -c / pipe.SpineLength() : 0;
        bool turnsKnown = options.Frame == SweepFrame.MinimalTwist;
        var bend = new BendSearch(location, support, turnsKnown, Math.Abs(rate)).Run();
        var (joins, lengths) = Joins(location, support);
        double twist = 0, tilt = 0;
        Point3D tiltPoint;
        if (turnsKnown && rate == 0 && Straight(location))
        {
            // Kerf (review 2): straight edges in the minimal-twist frame carry the section square and untwisted, turned at
            // the corners by the least rotation, so there is nothing to sample
            location.Law(1).GetDomain(out double first, out _);
            tiltPoint = Origin(location.Frame(1, first));
        }
        else
        {
            List<List<Transform3D>> frames = pipe.LawFrames(64);
            List<List<Vector3D?>> tangents = pipe.LawTangents(64);
            twist = LargestTwist(frames, tangents);
            (tilt, tiltPoint) = LargestTilt(frames, tangents);
        }

        Angle? clearance = null;
        if (options.Frame == SweepFrame.Binormal && options.Binormal is { } binormal)
        {
            Vector3D up = new Vector3D(binormal.X, binormal.Y, binormal.Z).Normalized();
            var (least, bound) = UpBounds(location, up, reach);
            clearance = Angle.FromRadians(Math.Max(0, least));
            // Review 1, S4: the bend's proof is κ·extent < 1 for a section square to the path; a constant-binormal frame
            // tilts it, and folds it where κ·R·|n×B| / (sin(off) · cos θ) reaches 1, bounded in UpBounds; a bound of 1 or
            // more is a bend not proved
            if (!(bound < 1))
            {
                // (a bend that only touches isn't proved under a tilted section)
                bend = bend with { Ratio = Math.Max(bend.Ratio, bound), Proven = bend.Ratio >= 1 && !bend.Touches && bend.Proven, Touches = false };
            }
        }

        return new SweepMeasure(reach, bend, joins, lengths, Angle.FromRadians(twist), closing is { } turned ? Angle.FromRadians(turned) : null)
        {
            LargestTilt = Angle.FromRadians(tilt),
            TiltPoint = tiltPoint,
            UpClearance = clearance,
            Through = SweepBetween.Through(pipe, location, square: turnsKnown, mitered: options.Transition == TransitionMode.RightCorner),
            RailPass = options is { Frame: SweepFrame.Auxiliary, MatchAuxiliaryPathByLength: true, AuxiliaryPath: { } rail }
                ? SweepBetween.RailPass(location, reach, AbscissaPoint.Length(new Kerf.Engine.Topology.Adaptors.WireCurveAdaptor(rail), Precision.Confusion())) : null,
        };
    }

    // Whether every law of the sweep runs along a line
    internal static bool Straight(LocationLaw location)
    {
        for (int i = 1; i <= location.LawCount; i++)
        {
            if (location.Law(i).GetCurve()?.GetType() != CurveKind.Line)
            {
                return false;
            }
        }

        return true;
    }

    // Review 1, S4: the largest angle between the section's normal, carried by the frames from a section square to the path
    // where it starts, and the path's tangent, and where it is; 64 samples a law
    private static (double Tilt, Point3D Point) LargestTilt(List<List<Transform3D>> laws, List<List<Vector3D?>> tangents)
    {
        double largest = 0;
        Point3D where = default;
        bool started = false;
        Vector3D start = default;
        for (int i = 0; i < laws.Count; i++)
        {
            for (int j = 0; j < laws[i].Count; j++)
            {
                Transform3D frame = laws[i][j];
                Vector3D tangent = tangents[i][j] is { } d && d.Magnitude > 0 ? d.Normalized() : Column(frame, 3);
                Vector3D n1 = Column(frame, 1), n2 = Column(frame, 2), n3 = Column(frame, 3);
                if (!started)
                {
                    // The start's tangent in the frame's own axes
                    start = new Vector3D(tangent.Dot(n1), tangent.Dot(n2), tangent.Dot(n3));
                    started = true;
                    where = Origin(frame);
                    continue;
                }

                Vector3D normal = n1 * start.X + n2 * start.Y + n3 * start.Z;
                double tilt = Math.Atan2(normal.Cross(tangent).Magnitude, normal.Dot(tangent));
                if (tilt > largest)
                {
                    (largest, where) = (tilt, Origin(frame));
                }
            }
        }

        return (largest, where);
    }

    // Review 1, S4, and review 2, S1 to S3: for a constant-binormal frame, a lower bound on the angle between the path's
    // tangent and the binormal B, and a bound on the tilted section's fold, κ·R·|n×B| / (sin(off) · cos θ) (n the section's
    // normal, off the tangent's angle from B, θ the section's tilt from square). Between two evaluations Δs apart the
    // tangent is within κ·Δs/2 of one of them; the frame turns only about B, at the rate of the tangent's projection
    // square to B, at most κ / sin(off), so |n×B| is constant and the tilt moves by at most (κ + κ / sin(off))·Δs/2. A
    // stretch is halved where that slack is a large part of what it bounds (a tenth of the clearance, or a fold bound of
    // 1 or more that the stretch's own values keep below 0.9), up to 2¹⁴ stretches a law; a stretch still past 1 takes its
    // own largest curvature. The least is a bound, not a sample: below 0 nothing about the clearance was shown
    private static (double Least, double Bound) UpBounds(LocationLaw location, Vector3D up, double reach)
    {
        const int mostStretches = 1 << 14;
        double least = double.PositiveInfinity, bound = 0;
        Vector3D start = default;
        bool started = false;
        for (int i = 1; i <= location.LawCount; i++)
        {
            SurfaceLocationLaw law = location.Law(i);
            law.GetDomain(out double first, out double last);
            CurveAdaptorBase? curve = law.GetCurve();
            if (curve is null)
            {
                return (double.NegativeInfinity, double.PositiveInfinity);
            }

            double kappa = LargestCurvature(curve, first, last);
            double length = Math.Abs(location.Abscissa(i, last) - location.Abscissa(i, first));
            Sample At(double u)
            {
                Transform3D frame = location.Frame(i, u);
                Vector3D tangent = location.Tangent(i, u) is { } d && d.Magnitude > 0 ? d.Normalized() : Column(frame, 3);
                Vector3D n1 = Column(frame, 1), n2 = Column(frame, 2), n3 = Column(frame, 3);
                if (!started)
                {
                    start = new Vector3D(tangent.Dot(n1), tangent.Dot(n2), tangent.Dot(n3));
                    started = true;
                }

                Vector3D normal = (n1 * start.X + n2 * start.Y + n3 * start.Z).Normalized();
                return new Sample(u,
                                  Math.Atan2(tangent.Cross(up).Magnitude, Math.Abs(tangent.Dot(up))),
                                  Math.Atan2(normal.Cross(tangent).Magnitude, normal.Dot(tangent)),
                                  normal.Cross(up).Magnitude);
            }

            var stack = new Stack<(Sample A, Sample B)>();
            stack.Push((At(first), At(last)));
            int stretches = 1;
            while (stack.Count > 0)
            {
                var (a, b) = stack.Pop();
                double ds = Math.Abs(AbscissaPoint.Length(curve, a.U, b.U, Precision.Confusion()));
                var (lo, fold) = Bounds(a, b, ds, kappa, reach);
                double off = Math.Min(a.Off, b.Off);
                // The fold bound the stretch's own values give, which halving converges to; none where the section turns
                // past square to the path (a tilt of 90° or more), which no halving proves
                double tiltEnds = Math.Max(a.Tilt, b.Tilt);
                double own = off > 0 && tiltEnds < Math.PI / 2
                    ? kappa * reach * Math.Max(a.Across, b.Across) / (Math.Sin(off) * Math.Cos(tiltEnds)) : double.PositiveInfinity;
                bool loose = off - lo > 0.1 * off || (!(fold < 1) && own < 0.9);
                if (loose && stretches < mostStretches && ds > 1e-9 * Math.Max(length, 1e-300))
                {
                    Sample mid = At(0.5 * (a.U + b.U));
                    stack.Push((mid, b));
                    stack.Push((a, mid));
                    stretches++;
                    continue;
                }

                if (!(fold < 1) && ds > 0 && LargestCurvature(curve, a.U, b.U) is var local && double.IsFinite(local) && local < kappa)
                {
                    // The stretch's own largest curvature, where the law's is too much
                    (lo, fold) = Bounds(a, b, ds, local, reach);
                }

                least = Math.Min(least, lo);
                bound = Math.Max(bound, fold);
            }
        }

        return (least, bound);

        static (double Least, double Fold) Bounds(Sample a, Sample b, double ds, double kappa, double reach)
        {
            double turn = kappa * ds / 2;
            double off = Math.Min(a.Off, b.Off) - turn;
            if (!(off > 0))
            {
                return (off, double.PositiveInfinity);
            }

            double tilt = Math.Max(a.Tilt, b.Tilt) + turn + turn / Math.Sin(off);
            double across = Math.Max(a.Across, b.Across);
            return (off, tilt < Math.PI / 2 ? kappa * reach * across / (Math.Sin(off) * Math.Cos(tilt)) : double.PositiveInfinity);
        }
    }

    private readonly record struct Sample(double U, double Off, double Tilt, double Across);

    // ---- the sections' support function ----

    /// <summary>Kerf (decision 3386): the furthest the sweep's sections reach from the spine, in their frames.</summary>
    internal static double ReachOf(MakePipeShell pipe) => SupportOf(pipe, 1e-3).Far;

    // The support, its polygons refined until each is within `fineness` of the reach of its chord: a millionth for the
    // bends, which are told apart at a thousandth; a thousandth for the clearance, which is an upper bound either way
    private static Support SupportOf(MakePipeShell pipe, double fineness = 1e-6)
    {
        var points = new List<(double X, double Y, double Z)>();
        var exact = new ExactSupport();
        foreach (Shape local in pipe.LocalSections())
        {
            SupportPoints(local, points, exact: exact);
        }

        double reach = 0;
        foreach (var (x, y, z) in points)
        {
            reach = Math.Max(reach, Math.Sqrt(x * x + y * y + z * z));
        }

        // The flatness the support polygon is refined to: a millionth of the reach, so h is within it of the truth, above it
        double flat = fineness * Math.Max(reach, 1e-300);
        points.Clear();
        foreach (Shape local in pipe.LocalSections())
        {
            SupportPoints(local, points, flat);
        }

        // The reach from the refined points: the first polygons' corners stand off a curve (a circle's by twice its radius)
        double bound = reach, across = 0, far = 0;
        foreach (var (x, y, z) in points)
        {
            across = Math.Max(across, Math.Sqrt(x * x + y * y));
            far = Math.Max(far, Math.Sqrt(x * x + y * y + z * z));
        }

        return new Support([.. points.Select(p => (p.X, p.Y))], Math.Min(across, bound), Math.Min(far, bound), exact) { Flat = flat };
    }

    // The sections' points (x, y in their frame), enough that their support function is within `flat` above the sections'
    // own: line ends; curves' Bézier control points, halved until each polygon is within `flat` of its chord (a curve lies in
    // its polygon's hull, weights positive). With no flatness asked, the polygons as they are (a bound on the reach). The
    // points on the sections and their Bézier polygons are also kept in `exact`, where it is given, for the exact support
    private static void SupportPoints(Shape local, List<(double, double, double)> into, double flat = 0, ExactSupport? exact = null)
    {
        if (local.Type == ShapeKind.Vertex)
        {
            Point3D p = Tool.Pnt((Vertex)local);
            into.Add((p.X, p.Y, p.Z));
            exact?.Points.Add((p.X, p.Y));
            return;
        }

        for (var edges = new Explorer(local, ShapeKind.Edge); edges.More(); edges.Next())
        {
            var edge = (Edge)edges.Current();
            Curve3D? curve = Tool.Curve(edge, out double first, out double last);
            if (curve is null)
            {
                continue;
            }

            Curve3D basis = curve;
            while (basis is TrimmedCurve3D trimmed)
            {
                basis = trimmed.BasisCurve;
            }

            if (basis is LineCurve3D)
            {
                Point3D a = curve.Value(first), b = curve.Value(last);
                into.Add((a.X, a.Y, a.Z));
                into.Add((b.X, b.Y, b.Z));
                exact?.Points.Add((a.X, a.Y));
                exact?.Points.Add((b.X, b.Y));
                continue;
            }

            List<double[][]>? segments = Offsets.ProvedBoxes.Segments(curve, first, last);
            if (segments is null)
            {
                BSplineCurve3D converted = GeomConvert.CurveToBSplineCurve(new TrimmedCurve3D(curve, first, last));
                segments = Offsets.ProvedBoxes.Segments(converted, converted.FirstParameter, converted.LastParameter);
            }

            if (segments is null)
            {
                // A curve that can't be put in Bézier form: sampled finely, and its reach grown by the chord's sag bound;
                // the exact support isn't known
                if (exact is not null)
                {
                    exact.Known = false;
                }

                for (int i = 0; i <= 1024; i++)
                {
                    Point3D p = curve.Value(first + (last - first) * i / 1024);
                    into.Add((p.X, p.Y, p.Z));
                }

                continue;
            }

            foreach (double[][] polygon in segments)
            {
                Flatten(polygon, flat, into, 0);
                exact?.Polygons.Add(polygon);
            }
        }
    }

    private static void Flatten(double[][] polygon, double flat, List<(double, double, double)> into, int depth)
    {
        int n = polygon.Length;
        Span<double> poles = n <= 32 ? stackalloc double[4 * n] : new double[4 * n];
        for (int i = 0; i < n; i++)
        {
            for (int c = 0; c < 4; c++)
            {
                poles[4 * i + c] = polygon[i][c];
            }
        }

        Flatten(poles, n, flat, into, depth);
    }

    // Kerf (review 1, M3): halved in place on the stack, where cloning each pole of each half allocated megabytes for a disc
    private static void Flatten(ReadOnlySpan<double> poles, int count, double flat, List<(double, double, double)> into, int depth)
    {
        int n = count - 1;
        (double ax, double ay) = (poles[0] / poles[3], poles[1] / poles[3]);
        (double bx, double by) = (poles[4 * n] / poles[4 * n + 3], poles[4 * n + 1] / poles[4 * n + 3]);
        double worst = 0;
        if (flat > 0)
        {
            double dx = bx - ax, dy = by - ay, len = Math.Sqrt(dx * dx + dy * dy);
            for (int i = 1; i < n; i++)
            {
                double px = poles[4 * i] / poles[4 * i + 3] - ax, py = poles[4 * i + 1] / poles[4 * i + 3] - ay;
                worst = Math.Max(worst, len > 0 ? Math.Abs(px * dy - py * dx) / len : Math.Sqrt(px * px + py * py));
            }
        }

        if (flat <= 0 || worst <= flat || depth >= 24)
        {
            for (int i = 0; i <= n; i++)
            {
                double w = poles[4 * i + 3];
                into.Add((poles[4 * i] / w, poles[4 * i + 1] / w, poles[4 * i + 2] / w));
            }

            return;
        }

        int size = 4 * count;
        Span<double> work = count <= 32 ? stackalloc double[size] : new double[size];
        Span<double> left = count <= 32 ? stackalloc double[size] : new double[size];
        Span<double> right = count <= 32 ? stackalloc double[size] : new double[size];
        poles[..size].CopyTo(work);
        for (int level = 0; level < count; level++)
        {
            work.Slice(0, 4).CopyTo(left.Slice(4 * level, 4));
            work.Slice(4 * (count - 1 - level), 4).CopyTo(right.Slice(4 * (count - 1 - level), 4));
            for (int s = 0; s + 1 < count - level; s++)
            {
                for (int c = 0; c < 4; c++)
                {
                    work[4 * s + c] = 0.5 * (work[4 * s + c] + work[4 * (s + 1) + c]);
                }
            }
        }

        Flatten(left, count, flat, into, depth + 1);
        Flatten(right, count, flat, into, depth + 1);
    }

    /// <summary>The sections' support function in their frame's plane, from points that hold them.</summary>
    private sealed class Support((double X, double Y)[] points, double reach, double far, ExactSupport? exact = null)
    {
        // Kerf (decision 92701): the exact support along (x, y), bounds within `within` of each other; (0, ∞) where it
        // isn't known
        public (double Low, double High) Exactly(double x, double y, double within) =>
            exact is { Known: true } e ? e.Along(x, y, within) : (0, double.PositiveInfinity);

        // How far the points stand above the sections at most: the flatness their polygons were refined to
        public double Flat { get; init; }

        // The furthest across the spine, in the frame's plane
        public double Reach => reach;

        // The furthest from the spine's point, along it too (a section not square to the spine)
        public double Far => far;

        // The furthest the sections reach along (x, y), a unit direction of the frame's plane; never below 0, as the spine's
        // point itself (the frame's origin) is where the reach is measured from
        public double Along(double x, double y)
        {
            double most = 0;
            foreach (var p in points)
            {
                most = Math.Max(most, p.X * x + p.Y * y);
            }

            return most;
        }
    }

    /// <summary>
    /// Kerf (decision 92701): the sections' support function in their frame's plane, exactly: from the points on them (line
    /// ends, vertices) and their Bézier polygons, each halved only where it may hold a point further than any found on the
    /// sections, until the polygons' furthest pole (above the curve's, as a rational Bézier with positive weights lies in its
    /// poles' hull) is within the asked width of the furthest point found on the curve (a polygon's end): a branch and bound,
    /// converging quadratically at a smooth extreme, as a polygon's poles stand off its curve by the square of its width.
    /// </summary>
    private sealed class ExactSupport
    {
        public List<(double X, double Y)> Points { get; } = [];

        public List<double[][]> Polygons { get; } = [];

        // False where a section has a curve of no Bézier form
        public bool Known { get; set; } = true;

        public (double Low, double High) Along(double x, double y, double within)
        {
            double low = 0;
            foreach (var p in Points)
            {
                low = Math.Max(low, p.X * x + p.Y * y);
            }

            var work = new Stack<(double[] Poles, int Count, int Depth)>();
            foreach (double[][] polygon in Polygons)
            {
                int n = polygon.Length;
                var poles = new double[4 * n];
                for (int i = 0; i < n; i++)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        poles[4 * i + c] = polygon[i][c];
                    }
                }

                work.Push((poles, n, 0));
            }

            double high = low;
            while (work.Count > 0)
            {
                var (poles, count, depth) = work.Pop();
                int last = count - 1;
                double most = double.NegativeInfinity;
                for (int i = 0; i < count; i++)
                {
                    most = Math.Max(most, (poles[4 * i] * x + poles[4 * i + 1] * y) / poles[4 * i + 3]);
                }

                low = Math.Max(low, Math.Max((poles[0] * x + poles[1] * y) / poles[3],
                                             (poles[4 * last] * x + poles[4 * last + 1] * y) / poles[4 * last + 3]));
                if (most <= low + within || depth >= 60)
                {
                    // Done with: its bound kept (a polygon at the depth limit keeps its poles' bound, loose but above)
                    high = Math.Max(high, most);
                    continue;
                }

                var left = new double[4 * count];
                var right = new double[4 * count];
                var row = (double[])poles.Clone();
                for (int level = 0; level < count; level++)
                {
                    Array.Copy(row, 0, left, 4 * level, 4);
                    Array.Copy(row, 4 * (last - level), right, 4 * (last - level), 4);
                    for (int s = 0; s + 1 < count - level; s++)
                    {
                        for (int c = 0; c < 4; c++)
                        {
                            row[4 * s + c] = 0.5 * (row[4 * s + c] + row[4 * (s + 1) + c]);
                        }
                    }
                }

                work.Push((left, count, depth + 1));
                work.Push((right, count, depth + 1));
            }

            // Every polygon set aside had its bound within `within` of the low it was compared with, and the low only grows
            return (low, Math.Max(low, high));
        }
    }

    // ---- bends ----

    private sealed class BendSearch(LocationLaw location, Support support, bool turnsKnown, double rate)
    {
        // A point of a law where f was taken: the bend is made of it only for the report, as its abscissa is an integral
        // Touch: the sections reach the centre there to within the tolerance, either side of it (decision 92701)
        // (Dx, Dy): the direction towards the centre in the frame's plane
        private readonly record struct Spot(int Index, double T, double Ratio, double Kappa, double Extent, Point3D Point, double Dx = 0, double Dy = 0, bool Touch = false);

        // Kerf (decision 92701): a section that reaches a bend's centre but not past it pinches the sweep to a point or a line
        // on the bend's axis (a horn torus on an arc), a valid solid; within Precision.Confusion of the centre is at it, and
        // only past that a fold. The exact support is taken to a thousandth of that
        private static readonly double Touching = Precision.Confusion();
        private static readonly double Within = 1e-3 * Precision.Confusion();

        private Spot? _best;
        private bool _bestProven = true;
        private bool _doubt;
        private bool _touched;
        private int _pieces;

        public SweepBend Run()
        {
            if (support.Reach > 0)
            {
                for (int law = 1; law <= location.LawCount; law++)
                {
                    if (Edge(law) is { } found)
                    {
                        return Bend(found, true);
                    }
                }
            }

            SweepBend best = _best is { } spot ? Bend(spot, _bestProven) : new(0, double.PositiveInfinity, 0, 0, 0, Point3D.Origin, true);
            if (_touched && !_doubt)
            {
                // Reaching the centre, not past it: the ratio said as 1
                best = best with { Ratio = Math.Max(1, best.Ratio), Touches = true };
            }

            return _doubt ? best with { Proven = false } : best;
        }

        private SweepBend Bend(Spot spot, bool proven) =>
            new(spot.Touch ? 1 : spot.Ratio, spot.Kappa > 0 ? 1 / spot.Kappa : double.PositiveInfinity, spot.Extent, spot.Index - 1,
                location.Abscissa(spot.Index, spot.T), spot.Point, proven);

        // A fold: past the centre, more than the tolerance (a spot at or past 1 only within it is a touch)
        private static bool Folds(Spot spot) => spot.Ratio >= 1 && !spot.Touch;

        // The edge's tight spot (f ≥ 1, found), or null having proved it or left it in doubt
        private Spot? Edge(int index)
        {
            SurfaceLocationLaw law = location.Law(index);
            law.GetDomain(out double first, out double last);
            CurveAdaptorBase curve = law.GetCurve() ?? throw new ConstructionErrorException("A law of the sweep has no curve.");
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    return null;
                case CurveKind.Circle:
                {
                    double r = curve.Circle().Radius;
                    return Search(index, curve, first, last, (_, _) => 1 / r, (a, b) => Turned(0, r * (b - a)));
                }
                case CurveKind.Ellipse:
                {
                    Ellipse3D e = curve.Ellipse();
                    double big = e.MajorRadius, small = e.MinorRadius;
                    return Search(index, curve, first, last, (a, b) =>
                    {
                        double sin2 = ContainsMultiple(a, b, Math.PI) ? 0 : Math.Min(Math.Sin(a) * Math.Sin(a), Math.Sin(b) * Math.Sin(b));
                        double q = big * big * sin2 + small * small * (1 - sin2);
                        return big * small / (q * Math.Sqrt(q));
                    }, (a, b) => Turned(0, big * (b - a)), [0, Math.PI, 2 * Math.PI, -Math.PI]);
                }
                case CurveKind.Parabola:
                {
                    double focal = curve.Parabola().FocalLength;
                    return Search(index, curve, first, last, (a, b) =>
                    {
                        double t = a <= 0 && b >= 0 ? 0 : Math.Min(Math.Abs(a), Math.Abs(b)), u = t / (2 * focal);
                        return 1 / (2 * focal) / Math.Pow(1 + u * u, 1.5);
                    }, (a, b) =>
                    {
                        double far = Math.Max(Math.Abs(a), Math.Abs(b)) / (2 * focal);
                        return Turned(0, Math.Sqrt(1 + far * far) * (b - a));
                    }, [0]);
                }
                case CurveKind.Hyperbola:
                {
                    Hyperbola3D h = curve.Hyperbola();
                    double big = h.MajorRadius, small = h.MinorRadius;
                    return Search(index, curve, first, last, (a, b) =>
                    {
                        double t = a <= 0 && b >= 0 ? 0 : Math.Min(Math.Abs(a), Math.Abs(b));
                        double q = big * big * Math.Sinh(t) * Math.Sinh(t) + small * small * Math.Cosh(t) * Math.Cosh(t);
                        return big * small / (q * Math.Sqrt(q));
                    }, (a, b) =>
                    {
                        double far = Math.Max(Math.Abs(a), Math.Abs(b));
                        double speed = Math.Sqrt(big * big * Math.Sinh(far) * Math.Sinh(far) + small * small * Math.Cosh(far) * Math.Cosh(far));
                        return Turned(0, speed * (b - a));
                    }, [0]);
                }
                case CurveKind.BSplineCurve:
                case CurveKind.BezierCurve:
                {
                    foreach (Span span in Spans(curve, first, last))
                    {
                        Spot? found = Search(index, curve, span.Start, span.End, (a, b) =>
                        {
                            double ta = (a - span.Start) / (span.End - span.Start), tb = (b - span.Start) / (span.End - span.Start);
                            return span.Largest(ta, tb);
                        }, (a, b) =>
                        {
                            double ta = (a - span.Start) / (span.End - span.Start), tb = (b - span.Start) / (span.End - span.Start);
                            return Turned(span.Torsion(ta, tb), span.Length(ta, tb));
                        }, span.Peaks);
                        if (found is not null)
                        {
                            return found;
                        }
                    }

                    return null;
                }
                default:
                {
                    // Sampled, proved only with a margin of two
                    for (int i = 0; i <= 4096; i++)
                    {
                        double t = first + (last - first) * i / 4096;
                        Spot spot = At(index, curve, t);
                        if (Folds(spot))
                        {
                            return spot;
                        }

                        if (spot.Kappa * support.Reach >= 0.5)
                        {
                            _doubt = true;
                        }
                    }

                    return null;
                }
            }
        }

        // The bound on the turn of n in the frame over a piece, from its torsion's integral and length; infinite where the
        // frame's own turning isn't known
        private double Turned(double torsion, double length) => turnsKnown ? torsion + rate * length : double.PositiveInfinity;

        // Kerf (review 1, S6): f is taken at the same points of every piece whatever the proof needs, its ends, its middle
        // and its curvature's peaks, so the figure reported doesn't depend on the scale or on how the proof went; the proof
        // then halves only where the curvature's bound times the reach reaches 1
        private Spot? Search(int index, CurveAdaptorBase curve, double first, double last, Func<double, double, double> kappaBound,
                             Func<double, double, double> turnBound, IEnumerable<double>? candidates = null)
        {
            foreach (double t in (candidates ?? []).Append(first).Append(last).Append(0.5 * (first + last)))
            {
                if (t < first || t > last)
                {
                    continue;
                }

                Spot spot = At(index, curve, t);
                if (Folds(spot))
                {
                    return spot;
                }
            }

            double reach = support.Reach;
            if (kappaBound(first, last) * reach < 1)
            {
                return null;
            }

            var stack = new Stack<(double A, double B, int Depth)>();
            stack.Push((first, last, 0));
            double width = last - first;
            while (stack.Count > 0)
            {
                var (a, b, depth) = stack.Pop();
                double kappa = kappaBound(a, b);
                if (kappa * reach < 1)
                {
                    continue;
                }

                double mid = 0.5 * (a + b);
                Spot spot = At(index, curve, mid, report: false);
                if (Folds(spot))
                {
                    return spot;
                }

                double turn = turnBound(a, b);
                double upper = kappa * Math.Min(reach, spot.Extent + reach * turn);
                if (upper < 1 - kappa * Touching)
                {
                    continue;
                }

                // Kerf (decision 92701): the same bound on the exact support at the middle, taken where the polygons' bound
                // is within the tolerance and their flatness of 1: over the whole piece h ≤ bound/κ̄ ≤ 1/κ + bound's excess,
                // so a bound within the tolerance of 1 is a touch, proved not past the centre, and one below that is clear
                if (upper <= 1 + kappa * (Touching + support.Flat))
                {
                    double extent = spot.Touch ? spot.Extent : support.Exactly(spot.Dx, spot.Dy, Within).High;
                    double bound = kappa * Math.Min(reach, extent + reach * turn);
                    if (bound <= 1 + kappa * Touching)
                    {
                        _touched |= bound >= 1 - kappa * Touching;
                        continue;
                    }
                }

                if (upper < 1)
                {
                    continue;
                }

                if (b - a <= 1e-12 * width || depth >= 60 || ++_pieces > MostPieces)
                {
                    // Left in doubt: the bound is reported, and the sweep refused on it
                    _doubt = true;
                    if (_bestProven || _best is not { } best || upper > best.Ratio)
                    {
                        _best = spot with { Ratio = upper };
                        _bestProven = false;
                    }

                    continue;
                }

                stack.Push((a, mid, depth + 1));
                stack.Push((mid, b, depth + 1));
            }

            return null;
        }

        // f at a parameter of the edge; the largest f at the report's points is kept for the report
        private Spot At(int index, CurveAdaptorBase curve, double t, bool report = true)
        {
            Curve3D.ResD2 d = curve.EvalD2(t);
            double speed = d.D1.Magnitude;
            Vector3D tangent = d.D1 / speed;
            // The curvature vector: the second derivative's part square to the tangent, over the speed squared
            Vector3D k = (d.D2 - tangent * tangent.Dot(d.D2)) / (speed * speed);
            double kappa = k.Magnitude;
            Matrix3x3 m = new();
            Vector3D v = new();
            location.Law(index).D0(t, ref m, ref v);
            Vector3D normal = new(m[1, 1], m[2, 1], m[3, 1]), binormal = new(m[1, 2], m[2, 2], m[3, 2]);
            double dx = kappa > 0 ? k.Dot(normal) / kappa : 0, dy = kappa > 0 ? k.Dot(binormal) / kappa : 0;
            double extent = kappa > 0 ? support.Along(dx, dy) : 0;
            var spot = new Spot(index, t, kappa * extent, kappa, extent, d.Point, dx, dy);
            if (spot.Ratio >= 1 - kappa * Touching)
            {
                // Kerf (decision 92701): within the tolerance of 1 or past it on the support's polygons, which stand above
                // the sections by up to their flatness: the exact support says whether the section passes the centre, by
                // more than the tolerance, reaches it to within the tolerance (a touch), or stops short of it
                double high = support.Exactly(dx, dy, Within).High;
                if (kappa * high <= 1 + kappa * Touching)
                {
                    bool touch = kappa * high >= 1 - kappa * Touching;
                    spot = spot with { Ratio = kappa * high, Extent = high, Touch = touch };
                    _touched |= touch;
                }
            }

            if ((report || spot.Ratio >= 1) && _bestProven && (_best is not { } best || spot.Ratio > best.Ratio))
            {
                _best = spot;
            }

            return spot;
        }
    }

    /// <summary>Kerf (decision 3386): the largest curvature of <paramref name="curve"/> over [first, last], exact (an
    /// upper bound on a parabola's and a hyperbola's, which take their vertex's); a curve of another kind sampled, its
    /// largest doubled.</summary>
    internal static double LargestCurvature(CurveAdaptorBase curve, double first, double last)
    {
        switch (curve.GetType())
        {
            case CurveKind.Line:
                return 0;
            case CurveKind.Circle:
                return 1 / curve.Circle().Radius;
            case CurveKind.Ellipse:
            {
                Ellipse3D e = curve.Ellipse();
                return e.MajorRadius / (e.MinorRadius * e.MinorRadius);
            }
            case CurveKind.Parabola:
                return 1 / (2 * curve.Parabola().FocalLength);
            case CurveKind.Hyperbola:
            {
                Hyperbola3D h = curve.Hyperbola();
                return h.MajorRadius / (h.MinorRadius * h.MinorRadius);
            }
            case CurveKind.BSplineCurve:
            case CurveKind.BezierCurve:
                return Spans(curve, first, last).Select(s => s.Largest(0, 1)).DefaultIfEmpty(0).Max();
            default:
            {
                double most = 0;
                for (int i = 0; i <= 4096; i++)
                {
                    var d = curve.EvalD2(first + (last - first) * i / 4096);
                    most = Math.Max(most, Kappa(d.D1, d.D2));
                }

                return 2 * most;
            }
        }
    }

    private static bool ContainsMultiple(double a, double b, double period) => Math.Floor(b / period) > Math.Floor(a / period) || Math.Abs(Math.IEEERemainder(a, period)) < 1e-15;

    private static double Kappa(Vector3D d1, Vector3D d2) => d1.Cross(d2).Magnitude / Math.Pow(d1.Magnitude, 3);

    /// <summary>A Bézier span of a B-spline or Bézier edge, over [Start, End] of the law's parameter, in Bernstein form.</summary>
    private sealed class Span
    {
        public double Start, End;
        public Bernstein F, G;
        public Bernstein? Det, Cross2, Weight;
        public List<double> Peaks = [];

        // κ at a point of [0, 1]
        public double KappaAt(double t)
        {
            double g = G.At(t), f = F.At(t);
            return g > 0 && f > 0 ? Math.Sqrt(f / (g * g * g)) : f > 0 ? double.PositiveInfinity : 0;
        }

        // The largest κ on [a, b] of [0, 1]: at its ends or its peaks inside
        public double Largest(double a, double b)
        {
            double most = Math.Max(KappaAt(a), KappaAt(b));
            foreach (double p in Peaks)
            {
                double u = (p - Start) / (End - Start);
                if (u > a && u < b)
                {
                    most = Math.Max(most, KappaAt(u));
                }
            }

            return most;
        }

        // A bound on ∫|τ| ds over [a, b]: |det(X′, X″, X‴)|·|X′| / |X′×X″|², bounded by its parts' hulls; infinite for a
        // rational span, or where |X′×X″| may vanish
        public double Torsion(double a, double b)
        {
            if (Det is not { } det || Cross2 is not { } cross)
            {
                return double.PositiveInfinity;
            }

            Bernstein d = det.Restricted(a, b), c = cross.Restricted(a, b), g = G.Restricted(a, b);
            double least = c.LowerBound();
            if (!(least > 0))
            {
                return double.PositiveInfinity;
            }

            double most = Math.Max(Math.Abs(d.UpperBound()), Math.Abs(d.LowerBound()));
            return (b - a) * most * Math.Sqrt(Math.Max(0, g.UpperBound())) / least;
        }

        // A bound on the length of [a, b]: |X′| (over W² for a rational span)
        public double Length(double a, double b)
        {
            double speed = Math.Sqrt(Math.Max(0, G.Restricted(a, b).UpperBound()));
            if (Weight is { } w)
            {
                double least = w.Restricted(a, b).LowerBound();
                speed = least > 0 ? speed / (least * least) : double.PositiveInfinity;
            }

            return (b - a) * speed;
        }
    }

    private static List<Span> Spans(CurveAdaptorBase curve, double first, double last)
    {
        var arcs = new List<(BezierCurve3D Arc, double Start, double End)>();
        if (curve.GetType() == CurveKind.BSplineCurve)
        {
            var converter = new BSplineCurveToBezierCurve(curve.BSpline(), first, last, Precision.PConfusion());
            var knots = new NCollection_Array1<double>(1, converter.ArcCount + 1);
            converter.Knots(knots);
            for (int i = 1; i <= converter.ArcCount; i++)
            {
                arcs.Add((converter.Arc(i), knots[i], knots[i + 1]));
            }
        }
        else
        {
            BezierCurve3D bezier = curve.Bezier();
            arcs.Add((first > 0 || last < 1 ? bezier.Segmented(first, last) : bezier, first, last));
        }

        var spans = new List<Span>();
        foreach (var (arc, start, end) in arcs)
        {
            if (!(end > start))
            {
                continue;
            }

            IReadOnlyList<Point3D> poles = arc.ControlPoints;
            IReadOnlyList<double> weights = arc.Weights;
            int p = poles.Count - 1;
            bool rational = arc.IsRational;
            var hx = new double[p + 1];
            var hy = new double[p + 1];
            var hz = new double[p + 1];
            var hw = new double[p + 1];
            for (int i = 0; i <= p; i++)
            {
                Vector3D d = new(poles[0], poles[i]);
                double w = rational ? weights[i] : 1.0;
                (hx[i], hy[i], hz[i], hw[i]) = (w * d.X, w * d.Y, w * d.Z, w);
            }

            Bernstein x = Bernstein.Of(hx), y = Bernstein.Of(hy), z = Bernstein.Of(hz);
            var span = new Span { Start = start, End = end };
            if (p < 2)
            {
                span.F = Bernstein.Of([0.0]);
                span.G = Bernstein.Of([1.0]);
                spans.Add(span);
                continue;
            }

            Bernstein x1 = x.Derivative(), y1 = y.Derivative(), z1 = z.Derivative();
            Bernstein x2 = x1.Derivative(), y2 = y1.Derivative(), z2 = z1.Derivative();
            if (!rational)
            {
                // M = X′×X″
                Bernstein mx = y1 * z2 - z1 * y2, my = z1 * x2 - x1 * z2, mz = x1 * y2 - y1 * x2;
                span.F = mx * mx + my * my + mz * mz;
                span.G = x1 * x1 + y1 * y1 + z1 * z1;
                Bernstein x3 = x2.Derivative(), y3 = y2.Derivative(), z3 = z2.Derivative();
                span.Det = mx * x3 + my * y3 + mz * z3;
                span.Cross2 = span.F;
            }
            else
            {
                Bernstein w = Bernstein.Of(hw), w1 = w.Derivative(), w2 = w1.Derivative();
                // M = W X′×X″ + W″ X×X′ + W′ X″×X, the homogeneous form's
                Bernstein ax = y1 * z2 - z1 * y2, ay = z1 * x2 - x1 * z2, az = x1 * y2 - y1 * x2;
                Bernstein bx = y * z1 - z * y1, by = z * x1 - x * z1, bz = x * y1 - y * x1;
                Bernstein cx = y2 * z - z2 * y, cy = z2 * x - x2 * z, cz = x2 * y - y2 * x;
                Bernstein mx = w * ax + w2 * bx + w1 * cx, my = w * ay + w2 * by + w1 * cy, mz = w * az + w2 * bz + w1 * cz;
                Bernstein w3 = w * w * w;
                span.F = (mx * mx + my * my + mz * mz) * (w3 * w3);
                Bernstein qx = w * x1 - w1 * x, qy = w * y1 - w1 * y, qz = w * z1 - w1 * z;
                span.G = qx * qx + qy * qy + qz * qz;
                span.Weight = w;
            }

            Bernstein numerator = span.F.Derivative() * span.G - 3.0 * (span.F * span.G.Derivative());
            var roots = new List<double>();
            int budget = 4096;
            // Where (κ²)′'s numerator is lost in rounding against F·G (a helix's span, of nearly constant curvature), its
            // roots are rounding's: the span's ends and middle are taken instead
            double size = Math.Max(Math.Abs(numerator.UpperBound()), Math.Abs(numerator.LowerBound()));
            double against = Math.Abs(span.F.UpperBound()) * Math.Abs(span.G.UpperBound());
            if (size > 1e-9 * against)
            {
                numerator.Roots(0, 1, roots, ref budget, 0);
            }
            span.Peaks = [.. roots.Select(t => start + t * (end - start))];
            spans.Add(span);
        }

        return spans;
    }

    // ---- joins ----

    private static (ImmutableArray<SweepJoin> Joins, ImmutableArray<double> Lengths) Joins(LocationLaw location, Support support)
    {
        int n = location.LawCount;
        var lengths = ImmutableArray.CreateBuilder<double>(n);
        for (int i = 1; i <= n; i++)
        {
            location.CurvilinearBounds(i, out double a, out double b);
            lengths.Add(b - a);
        }

        var joins = ImmutableArray.CreateBuilder<SweepJoin>();
        bool closed = location.IsClosed();
        for (int i = 1; i < n || (closed && i == n); i++)
        {
            int next = i == n ? 1 : i + 1;
            location.Law(i).GetDomain(out _, out double end);
            location.Law(next).GetDomain(out double start, out _);
            Transform3D before = location.Frame(i, end), after = location.Frame(next, start);
            Vector3D t0 = Column(before, 3), t1 = Column(after, 3);
            double turn = Math.Atan2(t0.Cross(t1).Magnitude, t0.Dot(t1));
            double reachBefore = 0, reachAfter = 0;
            if (turn > Math.PI - 1e-9)
            {
                // Back on itself: no side is inside, so every side is (the layer refuses it, decision 3385)
                reachBefore = reachAfter = support.Reach;
            }
            else if (turn > 1e-15)
            {
                Vector3D inside = (t1 - t0 * t0.Dot(t1)).Normalized();
                reachBefore = support.Along(inside.Dot(Column(before, 1)), inside.Dot(Column(before, 2)));
                Vector3D back = (t0 - t1 * t1.Dot(t0)).Normalized() * -1;
                reachAfter = support.Along(back.Dot(Column(after, 1)), back.Dot(Column(after, 2)));
            }

            joins.Add(new SweepJoin(i - 1, Origin(before), Angle.FromRadians(turn), reachBefore, reachAfter));
        }

        return (joins.ToImmutable(), lengths.MoveToImmutable());
    }

    private static Vector3D Column(Transform3D m, int c) => new(m.Value(1, c), m.Value(2, c), m.Value(3, c));

    private static Point3D Origin(Transform3D m) => new(m.Value(1, 4), m.Value(2, 4), m.Value(3, 4));

    // ---- twist ----

    // The largest angle between the frames used and a double-reflection transport of the first frame along them, about the
    // path's own tangent: a constant binormal tilts the frame's third axis off the path (towards the binormal), and its
    // normal, square to the path, is the one compared
    private static double LargestTwist(List<List<Transform3D>> laws, List<List<Vector3D?>> tangents)
    {
        // Unwrapped as it accumulates (review 1, S5): each sample's angle is taken nearest the one before, so a frame that
        // turns by more than half a turn (Up on a steep helix, 448°) reports all of it
        double largest = 0, total = 0, previousAngle = 0;
        Vector3D carried = default;
        Point3D previousPoint = default;
        Vector3D previousTangent = default;
        bool started = false;
        for (int i = 0; i < laws.Count; i++)
        {
            for (int j = 0; j < laws[i].Count; j++)
            {
                Transform3D frame = laws[i][j];
                Point3D point = Origin(frame);
                Vector3D tangent = tangents[i][j] is { } d && d.Magnitude > 0 ? d.Normalized() : Column(frame, 3);
                Vector3D normal = Column(frame, 1);
                normal = (normal - tangent * tangent.Dot(normal)).Normalized();
                carried = started ? MinimalTwist.Reflected(previousPoint, previousTangent, carried, point, tangent) : normal;
                double angle = MinimalTwist.Angle(tangent, carried, normal);
                total += started ? Math.IEEERemainder(angle - previousAngle, 2 * Math.PI) : angle;
                previousAngle = angle;
                started = true;
                largest = Math.Max(largest, Math.Abs(total));
                (previousPoint, previousTangent) = (point, tangent);
            }
        }

        return largest;
    }
}
