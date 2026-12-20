// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Tool = Kerf.Engine.Topology.Brep.Tool;

namespace Kerf.Booleans;

/// <summary>
/// <see cref="BooleanOperations.SectionCurves"/>: two faces intersected directly by the section's own face/face intersector
/// (IntTools_FaceFace), with the section's checks, or by the section where the direct way can't stand behind its answer
/// (decision 92501).
/// </summary>
internal static partial class SectionCurvesRoute
{
    // The sine of the angle below which an edge meets a face tangentially: there it touches, and the point is the
    // section's, with no curve through it (the section's own measure, SectionEdgesLost's)
    private const double LeastSine = SectionEdgesLost.LeastSine;

    // The section's own approximation tolerance (the pave filler's, BOPAlgo_PaveFiller_6)
    private const double ApproximationTolerance = 1.0e-7;

    // Why the direct way gave up, for the tests (the last on this thread)
    [ThreadStatic]
    internal static string? s_lastFallback;

    internal static Result<SectionCurves> Run(Face first, Face second, BooleanOptions options, CancellationToken cancellationToken)
    {
        cancellationToken = Cancellation.Effective(cancellationToken);
        Direct direct;
        ImmutableArray<Diagnostic> warnings;
        using (Cancellation.Scope cancellation = Cancellation.Enter(cancellationToken))
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            using InexactFits.Scope fits = InexactFits.Watch();
            using BoxFallbacks.Scope boxes = BoxFallbacks.Watch();
            using WalkBounds.Scope walks = WalkBounds.Watch();
            try
            {
                direct = Intersect(first, second, options);
            }
            catch (OperationCanceledException canceled)
            {
                Cancellation.Rethrow(canceled);
                throw;
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || ExpectedFailures.Is(e))
            {
                Cancellation.ThrowIfRequested(cancellationToken);
                direct = Direct.GiveUp("the intersector failed: " + e.GetType().Name);
            }
            Cancellation.ThrowIfRequested(cancellationToken);
            var found = new List<Diagnostic>();
            if (EngineOperation.Inexact(fits.Recorded) is { } inexact)
            {
                found.Add(inexact);
            }
            if (boxes.Recorded.Warning() is { } coarse)
            {
                found.Add(coarse);
            }
            if (walks.Recorded.Warning() is { } walked)
            {
                // A walk cut at its bound of points may have left a curve short: the section's way, which warns the same
                // where it meets the same, is asked instead
                direct = Direct.GiveUp("a walk reached its bound");
            }
            warnings = [.. found];
        }

        s_lastFallback = direct.Fallback;
        if (direct.Fallback is null)
        {
            if (direct.Curves.Count == 0 && direct.Touches.Count == 0)
            {
                // As the section warns of its empty result
                warnings = [.. warnings, Diagnostic.Warning(BooleanDiagnostics.EmptyResult, "The result is empty.")];
            }
            var made = new SectionCurves([.. direct.Curves], [.. direct.Touches]);
            // Decision 93303: checked against the surfaces' own equations
            return Checked(first, second, made, closedForm: true,
                           wrong => Result<SectionCurves>.Invalid(made, wrong, warnings),
                           () => Result<SectionCurves>.Success(made, warnings));
        }
        return ViaSection(first, second, options, cancellationToken);
    }

    // The section's answer, read from the shape it builds
    internal static Result<SectionCurves> ViaSection(Face first, Face second, BooleanOptions options, CancellationToken cancellationToken)
    {
        Result<ShapeWithHistory<Shape>> section = BooleanOperations.Section([first.AsShape()], [second.AsShape()],
            options with { SectionCurvesOnFaces = true }, null, cancellationToken);
        bool invalid = false;
        if (!section.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            if (!section.TryGetInvalid(out built))
            {
                return Result<SectionCurves>.Failure(section.Diagnostics);
            }
            invalid = true;
        }

        Result<SectionCurves> read;
        try
        {
            read = Read(built.Shape, first, second);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || ExpectedFailures.Is(e))
        {
            return Result<SectionCurves>.Failure(OperationDiagnostics.FromException(e));
        }
        if (!read.TryGetValue(out SectionCurves? curves))
        {
            return Result<SectionCurves>.Failure([.. section.Diagnostics, .. read.Diagnostics]);
        }
        if (invalid)
        {
            return Result<SectionCurves>.Invalid(curves, section.Diagnostics);
        }
        // Decision 93303: a pair of elementary faces checked against the surfaces' own equations
        return Checked(first, second, curves, closedForm: false,
                       wrong => Result<SectionCurves>.Invalid(curves, wrong, section.Diagnostics),
                       () => Result<SectionCurves>.Success(curves, section.Diagnostics));
    }

    private static Result<SectionCurves> Read(Shape section, Face first, Face second)
    {
        var curves = ImmutableArray.CreateBuilder<SectionPiece>();
        var ends = new List<Point3D>();
        foreach (Edge edge in ShapeTraversal.AllEdges(section))
        {
            if (!edge.TryGetCurve(out Curve3D? curve, out Interval range))
            {
                continue;
            }
            ends.Add(edge.FirstVertex.Point);
            ends.Add(edge.LastVertex.Point);
            Curve2D? onFirst = Tool.CurveOnSurface(edge, first, out _, out _);
            Curve2D? onSecond = Tool.CurveOnSurface(edge, second, out _, out _);
            if (onFirst is null || onSecond is null)
            {
                return Result<SectionCurves>.Failure(Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "A curve of the section has no curve on one of the faces."));
            }
            if (edge.Orientation == Orientation.Reversed)
            {
                // The edge's own curves, whichever way it is used
                onFirst = Tool.CurveOnSurface(edge.Oriented(Orientation.Forward), first, out _, out _) ?? onFirst;
                onSecond = Tool.CurveOnSurface(edge.Oriented(Orientation.Forward), second, out _, out _) ?? onSecond;
            }
            curves.Add(new SectionPiece(curve, range, onFirst, onSecond, edge.Tolerance));
        }
        var points = ImmutableArray.CreateBuilder<SectionTouch>();
        foreach (Vertex vertex in ShapeTraversal.AllVertices(section))
        {
            Point3D p = vertex.Point;
            if (ends.Any(q => q.DistanceTo(p) <= Tolerances.Linear * 1e-5))
            {
                continue;
            }
            points.Add(new SectionTouch(p, ParametersOn(first, p), ParametersOn(second, p)));
        }
        return new SectionCurves(curves.ToImmutable(), points.ToImmutable());
    }

    private static Point2D ParametersOn(Face face, Point3D point)
    {
        ImmutableArray<SurfacePoint> nearest = Tool.Surface(face)!.Project(point);
        return nearest.IsEmpty ? new Point2D(double.NaN, double.NaN) : new Point2D(nearest[0].U, nearest[0].V);
    }

    private sealed class Direct
    {
        public List<SectionPiece> Curves { get; } = [];
        public List<SectionTouch> Touches { get; } = [];
        public string? Fallback { get; private init; }

        public static Direct GiveUp(string why) => new() { Fallback = why };
    }

    // The direct intersection, or why it gave up
    private static Direct Intersect(Face first, Face second, BooleanOptions options)
    {
        if (!Rectangular(first) || !Rectangular(second))
        {
            return Direct.GiveUp("a face is trimmed");
        }
        // A pair with a face that isn't a plane, cylinder, cone, sphere or torus walks (IntPatch's PrmPrm and ImpPrm paths),
        // misses tangential contacts (decision 3359) and costs about what the section does: the section's way, with its proof
        if (!Elementary(first) || !Elementary(second))
        {
            return Direct.GiveUp("a face isn't elementary");
        }
        // The faces' boundaries against each other's face first, as the pave filler's edge/face step asks them, as it's
        // cheaper than the intersection: where an edge lies on the other face the section is made of boundaries, which the
        // section's way builds
        var meetings = new List<Meeting>();
        if ((Meetings(first, second, true, options, meetings) ?? Meetings(second, first, false, options, meetings)) is { } lying)
        {
            return Direct.GiveUp(lying);
        }

        var intersection = new FaceFace();
        intersection.SetParameters(options.ApproximateSection, true, true, ApproximationTolerance);
        intersection.SetFuzzyValue(options.FuzzyTolerance);
        intersection.Perform(first, second);
        if (!intersection.IsDone)
        {
            return Direct.GiveUp("the intersector didn't finish");
        }
        if (intersection.TangentFaces())
        {
            return Direct.GiveUp("the faces coincide");
        }
        intersection.PrepareLines3D(false);

        var direct = new Direct();
        NCollection_Sequence<IntersectionCurve> lines = intersection.Lines();
        for (int i = 1; i <= lines.Length(); i++)
        {
            IntersectionCurve line = lines[i];
            if (line.Curve() is not { } curve || line.FirstCurve2d() is not { } onFirst || line.SecondCurve2d() is not { } onSecond)
            {
                return Direct.GiveUp("a curve has no curve on a face");
            }
            // Lines and conics only, with lines and conics on the faces: the cut below is exact for them (a parameter of a
            // conic on a face has at most one extremum in a half turn, so 64 samples bracket every crossing of a bound).
            // An approximated curve (two cylinders, a sphere and a cylinder, a torus's walk) has B-spline curves on the
            // faces, which the samples could straddle, and costs about what the section does: the section's way.
            if (!ClosedForm(curve) || !ClosedForm(onFirst) || !ClosedForm(onSecond))
            {
                return Direct.GiveUp("a curve is approximated");
            }
            var range = new Interval(curve.FirstParameter, curve.LastParameter);
            if (!double.IsFinite(range.Minimum) || !double.IsFinite(range.Maximum) || !(range.Length > 0))
            {
                return Direct.GiveUp("a curve isn't bounded");
            }
            // Its tolerance as the record promises it: within it of both faces, the curves on them included (the intersector's
            // own measures the 3D curve alone; on a cone its curves on the faces were 1.01e-7 off where it said 1e-7)
            double tolerance = Math.Max(line.Tolerance(), Tolerances.Linear);
            tolerance = Math.Max(tolerance, Deviation(curve, range, onFirst, Tool.Surface(first)!));
            tolerance = Math.Max(tolerance, Deviation(curve, range, onSecond, Tool.Surface(second)!));
            direct.Curves.Add(new SectionPiece(curve, range, onFirst, onSecond, tolerance));
        }
        // The points, as the curves' curves on the faces, come back in the faces' order given, whichever way the intersector
        // took them
        NCollection_Sequence<PntOn2Faces> points = intersection.Points();
        for (int i = 1; i <= points.Length(); i++)
        {
            PntOnFace a = points[i].P1(), b = points[i].P2();
            a.Parameters(out double u1, out double v1);
            b.Parameters(out double u2, out double v2);
            direct.Touches.Add(new SectionTouch(a.Pnt(), new Point2D(u1, v1), new Point2D(u2, v2)));
        }

        // Each curve cut to both faces: where the intersector's curves leave a face's parameter box (each face is its box,
        // as Rectangular asked), the pieces inside both are kept, so whatever it returns, the answer stays on the faces
        ParameterBox boxFirst = ParameterBox.Of(first), boxSecond = ParameterBox.Of(second);
        if (Clip(direct, boxFirst, boxSecond) is { } cut)
        {
            return Direct.GiveUp(cut);
        }
        double pointReach = Reach(direct, options);
        foreach (SectionTouch point in direct.Touches)
        {
            if (boxFirst.Outside(point.OnFirst) > pointReach || boxSecond.Outside(point.OnSecond) > pointReach)
            {
                return Direct.GiveUp("a point is off a face");
            }
        }

        // Where an edge crosses the other face a curve must end; where one touches it, the faces touch there
        if (Placed(meetings, options, direct) is { } why)
        {
            return Direct.GiveUp(why);
        }
        if (Overlaps(direct) is { } met)
        {
            return Direct.GiveUp(met);
        }
        // Every curve inside both boxes, and ending on a side of one, or closed (decision 2301's rule, in the parameters:
        // cheap, so always; the section's own measure in 3D follows where results are checked)
        if (Leaves(direct, boxFirst, boxSecond, options) is { } leaves)
        {
            return Direct.GiveUp(leaves);
        }
        if (options.CheckResult && StopsShort(first, second, options, direct))
        {
            return Direct.GiveUp("a curve stops inside the faces");
        }
        return direct;
    }

    // One parameter of a face: its bounds, and its period where the surface is periodic in it (0 elsewhere); a face spanning
    // the whole period is bounded in it only by its seam, which curves pass through
    private readonly record struct ParameterRange(double Low, double High, double Period)
    {
        public bool Whole => Period > 0 && High - Low >= Period * (1 - 1e-12);

        // Roundoff about the bounds, no more: a curve 6e-7 past a bound is outside
        private double Band => 1e-12 * Math.Max(1, Math.Max(Math.Abs(Low), Math.Abs(High)));

        // x moved by whole periods into [Low, Low + Period)
        private double Wrapped(double x) => Period > 0 ? Low + (x - Low - Period * Math.Floor((x - Low) / Period)) : x;

        public bool Holds(double x)
        {
            if (Whole)
            {
                return true;
            }
            double w = Wrapped(x);
            return (w >= Low - Band && w <= High + Band) || (Period > 0 && w >= Low + Period - Band);
        }

        // The nearest value in the range (a periodic one moved by whole periods)
        public double Clamped(double x)
        {
            if (Holds(x))
            {
                return x;
            }
            if (Period == 0)
            {
                return Math.Clamp(x, Low, High);
            }
            double w = Wrapped(x);
            return w - High <= Low + Period - w ? High : Low;
        }

        // The sides a curve may end on: both bounds, or the seam alone where the face spans the period
        public double[] Sides => Whole ? [Low] : [Low, High];

        // The bounds, moved by whole periods, between lo and hi
        public IEnumerable<double> BoundsBetween(double lo, double hi)
        {
            if (Period == 0)
            {
                if (lo <= Low && Low <= hi)
                {
                    yield return Low;
                }
                if (lo <= High && High <= hi)
                {
                    yield return High;
                }
                yield break;
            }
            for (double k = Math.Floor((lo - High) / Period); k <= Math.Ceiling((hi - Low) / Period); k++)
            {
                foreach (double bound in (double[])[Low + k * Period, High + k * Period])
                {
                    if (lo <= bound && bound <= hi)
                    {
                        yield return bound;
                    }
                }
            }
        }
    }

    // A face's parameter box, with its surface
    private sealed record ParameterBox(ParameterRange U, ParameterRange V, Surface Surface)
    {
        public static ParameterBox Of(Face face)
        {
            Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            Surface surface = Tool.Surface(face)!;
            return new ParameterBox(new ParameterRange(u0, u1, surface.IsUPeriodic ? surface.UPeriod : 0),
                                    new ParameterRange(v0, v1, surface.IsVPeriodic ? surface.VPeriod : 0), surface);
        }

        public bool Holds(Point2D uv) => U.Holds(uv.X) && V.Holds(uv.Y);

        // How far in 3D the point at uv is from the box (0 inside)
        public double Outside(Point2D uv) => Surface.Evaluate(uv.X, uv.Y).DistanceTo(Surface.Evaluate(U.Clamped(uv.X), V.Clamped(uv.Y)));

        // How far in 3D the point at uv is from the box's sides, each side's point at uv's other parameter, clamped
        public double FromSides(Point2D uv)
        {
            Point3D p = Surface.Evaluate(uv.X, uv.Y);
            double u = U.Clamped(uv.X), v = V.Clamped(uv.Y), nearest = double.PositiveInfinity;
            foreach (double side in U.Sides)
            {
                nearest = Math.Min(nearest, p.DistanceTo(Surface.Evaluate(side, v)));
            }
            foreach (double side in V.Sides)
            {
                nearest = Math.Min(nearest, p.DistanceTo(Surface.Evaluate(u, side)));
            }
            return nearest;
        }
    }

    private static bool ClosedForm(Curve3D curve) =>
        (curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve) is LineCurve3D or ConicCurve3D;

    private static bool ClosedForm(Curve2D curve) =>
        (curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve) is LineCurve2D or ConicCurve2D;

    // Each curve cut to the pieces of it whose curves on both faces are inside their boxes: cut where a curve on a face
    // crosses a side of its box, each piece between cuts kept if its middle is inside both; null, or why the direct way
    // gives up
    private static string? Clip(Direct direct, ParameterBox first, ParameterBox second)
    {
        bool cutShort = false;
        var clipped = new List<SectionPiece>(direct.Curves.Count);
        foreach (SectionPiece curve in direct.Curves)
        {
            Interval range = curve.Range;
            var cuts = new List<double> { range.Minimum, range.Maximum };
            Crossings(curve.OnFirst, range, first.U, true, cuts);
            Crossings(curve.OnFirst, range, first.V, false, cuts);
            Crossings(curve.OnSecond, range, second.U, true, cuts);
            Crossings(curve.OnSecond, range, second.V, false, cuts);
            if (cuts.Count == 2 && first.Holds(curve.OnFirst.Evaluate(range.Middle)) && second.Holds(curve.OnSecond.Evaluate(range.Middle)))
            {
                clipped.Add(curve);
                continue;
            }
            cuts.Sort();
            double? start = null;
            double end = range.Minimum;
            for (int i = 0; i + 1 < cuts.Count; i++)
            {
                double a = Math.Max(cuts[i], range.Minimum), b = Math.Min(cuts[i + 1], range.Maximum);
                if (!(b > a))
                {
                    continue;
                }
                double middle = 0.5 * (a + b);
                if (first.Holds(curve.OnFirst.Evaluate(middle)) && second.Holds(curve.OnSecond.Evaluate(middle)))
                {
                    start ??= a;
                    end = b;
                }
                else if (start is double s)
                {
                    cutShort |= Keep(curve, s, end, clipped);
                    start = null;
                }
            }
            if (start is double last)
            {
                cutShort |= Keep(curve, last, end, clipped);
            }
        }
        if (cutShort)
        {
            return "a curve is cut short near a face's boundary";
        }
        direct.Curves.Clear();
        direct.Curves.AddRange(clipped);
        return null;
    }

    // Adds the piece; true where it was cut short: within a thousand tolerances of a point. There the section merges the
    // piece into a vertex of a face, or not, by its pave filler's rules (a circle grazing a square face's corners from
    // inside comes back as four points while its arcs are up to about 9e-7 long at a tolerance of 1e-7, and as arcs beyond),
    // so the section is asked, and the routes agree
    private static bool Keep(SectionPiece curve, double start, double end, List<SectionPiece> into)
    {
        // A piece only roundoff long is a curve's end grazing a side, not a curve
        if (!(end - start > 1e-12 * Math.Max(1, curve.Range.Length)))
        {
            return false;
        }
        var piece = curve with { Range = new Interval(start, end) };
        into.Add(piece);
        if (start == curve.Range.Minimum && end == curve.Range.Maximum)
        {
            return false;
        }
        Point3D from = piece.Curve.Evaluate(start);
        double size = 0;
        for (int k = 1; k <= 4; k++)
        {
            size = Math.Max(size, from.DistanceTo(piece.Curve.Evaluate(start + (end - start) * k / 4)));
        }
        return size <= 1000 * curve.Tolerance;
    }

    // Where one parameter of a curve on a face crosses a bound of the face (moved by whole periods), added to the cuts:
    // the parameter sampled with its derivative, split where the derivative changes sign, so it is monotone between
    // breaks and crosses each bound there at most once, found by bisection
    private static void Crossings(Curve2D curve, Interval range, ParameterRange bounds, bool inU, List<double> cuts)
    {
        if (bounds.Whole)
        {
            return;
        }
        const int n = 64;
        double Value(double t) => inU ? curve.Evaluate(t).X : curve.Evaluate(t).Y;
        double Slope(double t)
        {
            Vector2D d = curve.Derivatives(t, 1).FirstDerivative;
            return inU ? d.X : d.Y;
        }
        var breaks = new List<double>(n + 8);
        double previousSlope = 0;
        for (int k = 0; k <= n; k++)
        {
            double t = k == n ? range.Maximum : range.Minimum + range.Length * k / n;
            double slope = Slope(t);
            if (k > 0 && previousSlope * slope < 0)
            {
                breaks.Add(Bisect(Slope, breaks[^1], t, previousSlope));
            }
            breaks.Add(t);
            previousSlope = slope;
        }
        double va = Value(breaks[0]);
        for (int i = 0; i + 1 < breaks.Count; i++)
        {
            double a = breaks[i], b = breaks[i + 1], vb = Value(b);
            foreach (double bound in bounds.BoundsBetween(Math.Min(va, vb), Math.Max(va, vb)))
            {
                cuts.Add(Bisect(t => Value(t) - bound, a, b, va - bound));
            }
            va = vb;
        }
    }

    // A root of f in [a, b], where f changes sign (or vanishes at an end), by bisection to the parameters' precision
    private static double Bisect(Func<double, double> f, double a, double b, double fa)
    {
        for (int i = 0; i < 200; i++)
        {
            double m = 0.5 * (a + b);
            if (m <= a || m >= b)
            {
                break;
            }
            double fm = f(m);
            if (fa * fm <= 0)
            {
                b = m;
            }
            else
            {
                (a, fa) = (m, fm);
            }
        }
        return 0.5 * (a + b);
    }

    // Belt and braces after the cut: every curve inside both boxes, at 17 points, and each end of one that isn't closed on a
    // side of one of the boxes, within the reach (a seam counts: a curve may be split there); null, or why the direct way
    // gives up
    private static string? Leaves(Direct direct, ParameterBox first, ParameterBox second, BooleanOptions options)
    {
        foreach (SectionPiece curve in direct.Curves)
        {
            for (int k = 0; k <= 16; k++)
            {
                double t = curve.Range.Minimum + curve.Range.Length * k / 16;
                if (!first.Holds(curve.OnFirst.Evaluate(t)) || !second.Holds(curve.OnSecond.Evaluate(t)))
                {
                    return "a curve leaves a face";
                }
            }
            Point3D start = curve.Curve.Evaluate(curve.Range.Minimum), end = curve.Curve.Evaluate(curve.Range.Maximum);
            double reach = 10 * Math.Max(Math.Max(curve.Tolerance, options.FuzzyTolerance), Tolerances.Linear);
            if (start.DistanceTo(end) <= Math.Min(reach, 1e-3 * Size(curve)))
            {
                continue;
            }
            foreach (double t in (ReadOnlySpan<double>)[curve.Range.Minimum, curve.Range.Maximum])
            {
                if (first.FromSides(curve.OnFirst.Evaluate(t)) > reach && second.FromSides(curve.OnSecond.Evaluate(t)) > reach)
                {
                    return "a curve stops inside the faces";
                }
            }
        }
        return null;
    }

    // Whether the face's one wire runs along its parameter box: the intersector's domain is then the face itself
    private static bool Rectangular(Face face)
    {
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)))
        {
            return false;
        }
        double tu = 1e-9 * Math.Max(1, u1 - u0), tv = 1e-9 * Math.Max(1, v1 - v0);
        int wires = 0;
        foreach (Wire wire in ShapeTraversal.AllWires(face.AsShape()))
        {
            if (++wires > 1)
            {
                return false;
            }
            foreach (Edge edge in ShapeTraversal.AllEdges(wire.AsShape()))
            {
                if (Tool.CurveOnSurface(edge, face, out double a, out double b) is not { } pcurve)
                {
                    return false;
                }
                // An edge on the box's boundary keeps one parameter at a bound all along: its ends and middle all on one side
                // (a line in the parameters, as every edge Face.FromSurface makes is)
                if (pcurve is not LineCurve2D && !(pcurve is TrimmedCurve2D { BasisCurve: LineCurve2D }))
                {
                    return false;
                }
                Point2D s = pcurve.Evaluate(a), e = pcurve.Evaluate(b);
                bool along = (Math.Abs(s.X - u0) <= tu && Math.Abs(e.X - u0) <= tu) || (Math.Abs(s.X - u1) <= tu && Math.Abs(e.X - u1) <= tu)
                             || (Math.Abs(s.Y - v0) <= tv && Math.Abs(e.Y - v0) <= tv) || (Math.Abs(s.Y - v1) <= tv && Math.Abs(e.Y - v1) <= tv);
                if (!along)
                {
                    return false;
                }
            }
        }
        return wires == 1;
    }

    private static bool Elementary(Face face) =>
        Tool.Surface(face) is PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface;

    // Where an edge of one face meets the other face at a point: the point, its parameters on the edge's own face and on the
    // other, whether the edge's face is the first, whether the edge crosses the other face there (rather than touching it),
    // and whether the edge is a seam of its face (which a curve passes through rather than ending on); where the edge meets
    // the face tangentially, Refined is the meeting found again where the gap is least
    private sealed record Meeting(Point3D Point, Point2D Own, Point2D There, bool OwnIsFirst, bool Crosses, bool Seam,
                                           Meeting? Refined = null);

    // Each edge of the face against the other face, the points where they meet added to the list: null, or why the direct
    // way gives up
    private static string? Meetings(Face face, Face other, bool faceIsFirst, BooleanOptions options, List<Meeting> meetings)
    {
        var context = new IntersectionContext();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        // Only edges whose boxes meet the other face's, as the pave filler pairs them (its boxes, with the tolerances)
        var otherBox = new Box();
        Bounds.Add(other.AsShape(), ref otherBox, false);
        otherBox = otherBox.Enlarged(options.FuzzyTolerance);
        foreach (Edge edge in ShapeTraversal.AllEdges(face.AsShape()))
        {
            if (Tool.Degenerated(edge) || !seen.Add(edge.AsShape()))
            {
                continue;
            }
            var edgeBox = new Box();
            Bounds.Add(edge.AsShape(), ref edgeBox, false);
            if (edgeBox.IsOut(otherBox))
            {
                continue;
            }
            Tool.Range(edge, out double t0, out double t1);
            Curve3D edgeCurve = Tool.Curve(edge, out _, out _)!;
            Surface otherSurface = Tool.Surface(other)!;
            // An edge lying on the other face's surface over a part of it, even where the other face holds only that part:
            // the section there is made of boundaries, which the edge/face step below misses when the edge leaves the face
            // (it reports a common edge only for the whole edge)
            if (Lies(edgeCurve, t0, t1, otherSurface, 10 * Math.Max(Tool.Tolerance(edge) + Tool.Tolerance(other), options.FuzzyTolerance)))
            {
                return "an edge lies on the other face's surface";
            }
            var meeting = new EdgeFace();
            meeting.SetEdge(edge);
            meeting.SetFace(other);
            meeting.SetContext(context);
            meeting.SetRange(t0, t1);
            meeting.SetFuzzyValue(options.FuzzyTolerance);
            meeting.Perform();
            if (!meeting.IsDone)
            {
                return "an edge couldn't be intersected with the other face";
            }
            NCollection_Sequence<CommonPrt> parts = meeting.CommonParts();
            Curve2D ownCurve = Tool.CurveOnSurface(edge, face, out _, out _)!;
            bool seam = Tool.IsClosed(edge, face);
            for (int k = 1; k <= parts.Length(); k++)
            {
                CommonPrt part = parts[k];
                if (part.Type() == ShapeKind.Edge)
                {
                    return "an edge lies on the other face";
                }
                if (part.Type() != ShapeKind.Vertex)
                {
                    continue;
                }
                double t = part.VertexParameter1();
                edgeCurve.D1(t, out Point3D p, out Vector3D tangent);
                ImmutableArray<SurfacePoint> on = otherSurface.Project(p);
                if (on.IsEmpty)
                {
                    return "a boundary point couldn't be placed on the other face";
                }
                otherSurface.D1(on[0].U, on[0].V, out _, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                double sine = normal.Magnitude > 0 && tangent.Magnitude > 0
                    ? Math.Abs(normal.Dot(tangent)) / (normal.Magnitude * tangent.Magnitude)
                    : 0;
                bool crosses = sine >= LeastSine;
                Meeting? refined = null;
                if (!crosses && Touch(edgeCurve, t0, t1, otherSurface, t) is double touch)
                {
                    // Where the edge touches the other face, the edge/face step places the point only to about sqrt(2 R tol),
                    // R the radius of their relative curvature (the gap grows as s^2 / 2R): 1.5e-5 off a sphere's seam
                    // touching a cylinder of its radius, beyond the ten tolerances it is matched within. The touch is found
                    // again where the gap's derivative along the edge vanishes, to about the parameters' precision. It is
                    // a second try only: where the edge crosses the face at a shallow angle (a cylinder's end circle sunk
                    // 5e-7 into a plane, a sphere's seam through a loop of 1e-5), the gap is least elsewhere, not there.
                    Point3D q = edgeCurve.Evaluate(touch);
                    ImmutableArray<SurfacePoint> onQ = otherSurface.Project(q);
                    if (!onQ.IsEmpty)
                    {
                        refined = new Meeting(q, ownCurve.Evaluate(touch), new Point2D(onQ[0].U, onQ[0].V), faceIsFirst, crosses, seam);
                    }
                }
                meetings.Add(new Meeting(p, ownCurve.Evaluate(t), new Point2D(on[0].U, on[0].V), faceIsFirst, crosses, seam, refined));
            }
        }
        return null;
    }

    // Whether the curve lies on the surface over a part of [t0, t1]: two neighbouring samples of 17 within the reach of it
    // (an edge's curve, a line or circle of an elementary surface, is analytic: on the surface over any part, it is on it
    // all along; a curve crossing or touching the surface is within the reach at one sample at most)
    private static bool Lies(Curve3D curve, double t0, double t1, Surface surface, double reach)
    {
        const int n = 16;
        bool previous = false;
        for (int k = 0; k <= n; k++)
        {
            bool on = Math.Abs(Gap(surface, curve.Evaluate(t0 + (t1 - t0) * k / n))) <= reach;
            if (on && previous)
            {
                return true;
            }
            previous = on;
        }
        return false;
    }

    // Where the curve touches the surface near t, within [t0, t1]: Newton's steps on the gap's derivative along the curve,
    // by central differences; null where they don't settle. They settle to the gap's roundoff over the step h (far from the
    // origin, about 1e-10 of the edge's range), so a step of 1e-8 of the range is settled.
    private static double? Touch(Curve3D curve, double t0, double t1, Surface surface, double t)
    {
        double span = t1 - t0, h = 1e-5 * span;
        for (int i = 0; i < 16; i++)
        {
            double a = Math.Max(t0, t - h), b = Math.Min(t1, t + h);
            if (!(b > a))
            {
                return null;
            }
            double m = 0.5 * (a + b), half = 0.5 * (b - a);
            double ga = Gap(surface, curve.Evaluate(a)), gm = Gap(surface, curve.Evaluate(m)), gb = Gap(surface, curve.Evaluate(b));
            double slope = (gb - ga) / (2 * half), bend = (gb - 2 * gm + ga) / (half * half);
            if (!double.IsFinite(slope) || !double.IsFinite(bend) || bend == 0)
            {
                return null;
            }
            double next = Math.Clamp(m - slope / bend, t0, t1);
            if (Math.Abs(next - t) <= 1e-8 * span)
            {
                return next;
            }
            t = next;
        }
        return null;
    }

    // The signed distance from a point to an elementary surface (NaN for any other), in closed form
    internal static double Gap(Surface surface, Point3D point)
    {
        if (surface is not ElementarySurface elementary)
        {
            return double.NaN;
        }
        CoordinateSystem frame = elementary.CoordinateSystem;
        var d = new Vector3D(frame.Origin, point);
        double x = d.Dot(new Vector3D(frame.XDirection)), y = d.Dot(new Vector3D(frame.YDirection)), z = d.Dot(new Vector3D(frame.ZDirection));
        double rho = Math.Sqrt(x * x + y * y);
        switch (surface)
        {
            case PlaneSurface:
                return z;
            case CylindricalSurface cylinder:
                return rho - cylinder.Radius;
            case SphericalSurface sphere:
                return d.Magnitude - sphere.Radius;
            case ConicalSurface cone:
            {
                // The radius at height z is R + z tan(a), either nappe; the distance to the generator is the radial gap times cos(a)
                double a = cone.SemiAngle.Radians;
                return (rho - Math.Abs(cone.ReferenceRadius + z * Math.Tan(a))) * Math.Cos(a);
            }
            case ToroidalSurface torus:
            {
                // The tube about either of the meridian plane's two circles, at rho = +R and -R, whichever is nearer: on a
                // spindle torus (r > R) the inner sheet is the far circle's
                double near = Math.Sqrt((rho - torus.MajorRadius) * (rho - torus.MajorRadius) + z * z) - torus.MinorRadius;
                double far = Math.Sqrt((rho + torus.MajorRadius) * (rho + torus.MajorRadius) + z * z) - torus.MinorRadius;
                return Math.Abs(near) <= Math.Abs(far) ? near : far;
            }
            default:
                return double.NaN;
        }
    }

    // Each point where an edge meets the other face is on a curve, or a touch, kept as a point: null, or why the direct way
    // gives up. Where an edge crosses the other face, a curve must end there (it leaves the edge's face there), unless the
    // edge is its face's seam, which a curve passes through; where an edge touches the other face, a curve may pass.
    private static string? Placed(List<Meeting> meetings, BooleanOptions options, Direct direct)
    {
        double reach = Reach(direct, options);
        foreach (Meeting m in meetings)
        {
            if (m.Crosses && !m.Seam)
            {
                if (!direct.Curves.Any(c => c.Curve.Evaluate(c.Range.Minimum).DistanceTo(m.Point) <= reach
                                            || c.Curve.Evaluate(c.Range.Maximum).DistanceTo(m.Point) <= reach))
                {
                    return "an edge crosses the other face where no curve ends";
                }
                continue;
            }
            bool Matched(Meeting at) =>
                direct.Curves.Any(c => Near(c, at.Point, reach)) || direct.Touches.Any(q => q.Point.DistanceTo(at.Point) <= reach);
            if (Matched(m) || (m.Refined is Meeting again && Matched(again)))
            {
                continue;
            }
            if (m.Crosses)
            {
                return "a seam crosses the other face where no curve passes";
            }
            // A touch (the sphere and torus touching at a seam, which the intersector alone misses), where it was found again
            Meeting touch = m.Refined ?? m;
            direct.Touches.Add(touch.OwnIsFirst ? new SectionTouch(touch.Point, touch.Own, touch.There) : new SectionTouch(touch.Point, touch.There, touch.Own));
        }
        return null;
    }

    // How near a boundary point must be to a curve or point to be its: the section's reach for an end (decision 2301's ten
    // tolerances), from the largest of the curves' tolerances, the fuzzy value and the kernel's
    private static double Reach(Direct direct, BooleanOptions options)
    {
        double tolerance = Math.Max(options.FuzzyTolerance, Tolerances.Linear);
        foreach (SectionPiece curve in direct.Curves)
        {
            tolerance = Math.Max(tolerance, curve.Tolerance);
        }
        return 10 * tolerance;
    }

    private static bool Near(SectionPiece curve, Point3D point, double reach)
    {
        if (curve.Curve.Evaluate(curve.Range.Minimum).DistanceTo(point) <= reach || curve.Curve.Evaluate(curve.Range.Maximum).DistanceTo(point) <= reach)
        {
            return true;
        }
        var projection = new ProjectPointOnCurve(point, curve.Curve, curve.Range.Minimum, curve.Range.Maximum);
        return projection.NbPoints() > 0 && projection.LowerDistance() <= reach;
    }

    // Two curves that run together (a curve along a seam, once for each side of it) or meet inside either (Viviani's
    // figure eight, where the section splits them): the section's way, which joins and splits them, is asked instead
    private static string? Overlaps(Direct direct)
    {
        List<SectionPiece> curves = direct.Curves;
        for (int i = 0; i < curves.Count; i++)
        {
            for (int k = i + 1; k < curves.Count; k++)
            {
                SectionPiece a = curves[i], b = curves[k];
                double reach = 10 * Math.Max(a.Tolerance, b.Tolerance);
                // Curves whose boxes are farther apart than the reach can't meet
                if (Boxed(a, reach).IsOut(Boxed(b, reach)))
                {
                    continue;
                }
                var extrema = new ExtremaCurveCurve(a.Curve, b.Curve, a.Range.Minimum, a.Range.Maximum, b.Range.Minimum, b.Range.Maximum);
                if (extrema.IsParallel)
                {
                    if (extrema.NbExtrema() > 0 && extrema.Distance(1) <= reach)
                    {
                        return "two curves run together";
                    }
                    continue;
                }
                for (int m = 1; m <= extrema.NbExtrema(); m++)
                {
                    if (extrema.Distance(m) > reach)
                    {
                        continue;
                    }
                    extrema.Parameters(m, out double ta, out double tb);
                    if (!AtEnd(a.Range, ta) || !AtEnd(b.Range, tb))
                    {
                        return "two curves meet inside one of them";
                    }
                }
            }
        }
        return null;
    }

    private static bool AtEnd(Interval range, double t)
    {
        double close = 1e-9 * Math.Max(1, range.Length);
        return Math.Abs(t - range.Minimum) <= close || Math.Abs(t - range.Maximum) <= close;
    }

    // Decision 2301: an end of a curve that isn't closed must be on a boundary of a face (each of them is its only face's)
    private static bool StopsShort(Face first, Face second, BooleanOptions options, Direct direct)
    {
        Shape? border = null;
        foreach (SectionPiece curve in direct.Curves)
        {
            Point3D start = curve.Curve.Evaluate(curve.Range.Minimum), end = curve.Curve.Evaluate(curve.Range.Maximum);
            double reach = 10 * Math.Max(Math.Max(curve.Tolerance, options.FuzzyTolerance), Tolerances.Linear);
            // Closed: its ends within the reach, and close against its own size (a loop of 1e-6 whose ends are 1e-6 apart is
            // a piece of a loop, not a loop)
            if (start.DistanceTo(end) <= Math.Min(reach, 1e-3 * Size(curve)))
            {
                continue;
            }
            border ??= Compound.Create([.. ShapeTraversal.AllEdges(first.AsShape()).Select(static e => e.AsShape()),
                                        .. ShapeTraversal.AllEdges(second.AsShape()).Select(static e => e.AsShape())]);
            foreach (Point3D p in (ReadOnlySpan<Point3D>)[start, end])
            {
                if (!(Vertex.VertexAt(p).AsShape().Distance(border.Value) is { IsSuccess: true } distance && distance.Value.Value <= reach))
                {
                    return true;
                }
            }
        }
        return false;
    }

    // The largest distance from a curve's start to its points, sampled: its size, for telling a closed curve from a piece
    private static double Size(SectionPiece curve)
    {
        Point3D start = curve.Curve.Evaluate(curve.Range.Minimum);
        double size = 0;
        for (int k = 1; k <= 8; k++)
        {
            size = Math.Max(size, start.DistanceTo(curve.Curve.Evaluate(curve.Range.Minimum + curve.Range.Length * k / 8)));
        }
        return size;
    }

    // The largest distance, at 33 points, between a curve and its curve on a surface, a little over (the section's edges'
    // tolerances are grown the same way by its same-parameter step)
    private static double Deviation(Curve3D curve, Interval range, Curve2D on, Surface surface)
    {
        double most = 0;
        for (int k = 0; k <= 32; k++)
        {
            double t = range.Minimum + range.Length * k / 32;
            Point2D uv = on.Evaluate(t);
            most = Math.Max(most, surface.Evaluate(uv.X, uv.Y).DistanceTo(curve.Evaluate(t)));
        }
        return 1.5 * most;
    }

    // A curve's box over its range, enlarged by the reach
    private static Box Boxed(SectionPiece curve, double reach)
    {
        var box = new Box();
        Add3dCurve.Add(new CurveAdaptor(curve.Curve), curve.Range.Minimum, curve.Range.Maximum, reach, ref box);
        return box;
    }
}
