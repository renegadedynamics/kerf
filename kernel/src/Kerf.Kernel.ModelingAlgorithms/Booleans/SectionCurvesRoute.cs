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
internal static class SectionCurvesRoute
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
            cancellationToken.ThrowIfCancellationRequested();
            using InexactFits.Scope fits = InexactFits.Watch();
            using BoxFallbacks.Scope boxes = BoxFallbacks.Watch();
            using WalkBounds.Scope walks = WalkBounds.Watch();
            try
            {
                direct = Intersect(first, second, options);
            }
            catch (OperationCanceledException)
            {
                throw;
            }
            catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || ExpectedFailures.Is(e))
            {
                cancellationToken.ThrowIfCancellationRequested();
                direct = Direct.GiveUp("the intersector failed: " + e.GetType().Name);
            }
            cancellationToken.ThrowIfCancellationRequested();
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
            return Result<SectionCurves>.Success(new SectionCurves([.. direct.Curves], [.. direct.Points]), warnings);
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
        return invalid
            ? Result<SectionCurves>.Invalid(curves, section.Diagnostics)
            : Result<SectionCurves>.Success(curves, section.Diagnostics);
    }

    private static Result<SectionCurves> Read(Shape section, Face first, Face second)
    {
        var curves = ImmutableArray.CreateBuilder<SectionCurve>();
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
            curves.Add(new SectionCurve(curve, range, onFirst, onSecond, edge.Tolerance));
        }
        var points = ImmutableArray.CreateBuilder<SectionPoint>();
        foreach (Vertex vertex in ShapeTraversal.AllVertices(section))
        {
            Point3D p = vertex.Point;
            if (ends.Any(q => q.DistanceTo(p) <= Tolerances.Linear * 1e-5))
            {
                continue;
            }
            points.Add(new SectionPoint(p, ParametersOn(first, p), ParametersOn(second, p)));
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
        public List<SectionCurve> Curves { get; } = [];
        public List<SectionPoint> Points { get; } = [];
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
            direct.Curves.Add(new SectionCurve(curve, range, onFirst, onSecond, tolerance));
        }
        // The points, as the curves' curves on the faces, come back in the faces' order given, whichever way the intersector
        // took them
        NCollection_Sequence<PntOn2Faces> points = intersection.Points();
        for (int i = 1; i <= points.Length(); i++)
        {
            PntOnFace a = points[i].P1(), b = points[i].P2();
            a.Parameters(out double u1, out double v1);
            b.Parameters(out double u2, out double v2);
            direct.Points.Add(new SectionPoint(a.Pnt(), new Point2D(u1, v1), new Point2D(u2, v2)));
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
        // Decision 2301's rule: a curve that isn't closed ends on a boundary
        if (options.CheckResult && StopsShort(first, second, options, direct))
        {
            return Direct.GiveUp("a curve stops inside the faces");
        }
        return direct;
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

    // Where an edge of one face meets the other face at a point: the point, the edge's tangent there, the parameters on
    // the edge's own face and on the other, and whether the edge's face is the first
    private readonly record struct Meeting(Point3D Point, Vector3D Tangent, Point2D Own, Face Other, bool OwnIsFirst);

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
                Tool.Curve(edge, out _, out _)!.D1(t, out Point3D p, out Vector3D tangent);
                Point2D own = Tool.CurveOnSurface(edge, face, out _, out _)!.Evaluate(t);
                meetings.Add(new Meeting(p, tangent, own, other, faceIsFirst));
            }
        }
        return null;
    }

    // Each point where an edge meets the other face is on a curve, or a touch, kept as a point: null, or why the direct way
    // gives up (an edge crossing the other face where no curve ends)
    private static string? Placed(List<Meeting> meetings, BooleanOptions options, Direct direct)
    {
        double reach = Reach(direct, options);
        foreach (Meeting m in meetings)
        {
            if (direct.Curves.Any(c => Near(c, m.Point, reach)) || direct.Points.Any(q => q.Point.DistanceTo(m.Point) <= reach))
            {
                continue;
            }
            Surface surface = Tool.Surface(m.Other)!;
            ImmutableArray<SurfacePoint> on = surface.Project(m.Point);
            if (on.IsEmpty)
            {
                return "a boundary point couldn't be placed on the other face";
            }
            surface.D1(on[0].U, on[0].V, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            double sine = normal.Magnitude > 0 && m.Tangent.Magnitude > 0
                ? Math.Abs(normal.Dot(m.Tangent)) / (normal.Magnitude * m.Tangent.Magnitude)
                : 0;
            if (sine >= LeastSine)
            {
                // The edge crosses the other face, where a curve must end, and none does
                return "an edge crosses the other face where no curve ends";
            }
            // A touch (the sphere and torus touching at a seam, which the intersector alone misses)
            var there = new Point2D(on[0].U, on[0].V);
            direct.Points.Add(m.OwnIsFirst ? new SectionPoint(m.Point, m.Own, there) : new SectionPoint(m.Point, there, m.Own));
        }
        return null;
    }

    // How near a boundary point must be to a curve or point to be its: the section's reach for an end (decision 2301's ten
    // tolerances), from the largest of the curves' tolerances, the fuzzy value and the kernel's
    private static double Reach(Direct direct, BooleanOptions options)
    {
        double tolerance = Math.Max(options.FuzzyTolerance, Tolerances.Linear);
        foreach (SectionCurve curve in direct.Curves)
        {
            tolerance = Math.Max(tolerance, curve.Tolerance);
        }
        return 10 * tolerance;
    }

    private static bool Near(SectionCurve curve, Point3D point, double reach)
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
        List<SectionCurve> curves = direct.Curves;
        for (int i = 0; i < curves.Count; i++)
        {
            for (int k = i + 1; k < curves.Count; k++)
            {
                SectionCurve a = curves[i], b = curves[k];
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
        foreach (SectionCurve curve in direct.Curves)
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
    private static double Size(SectionCurve curve)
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
    private static Box Boxed(SectionCurve curve, double reach)
    {
        var box = new Box();
        Add3dCurve.Add(new CurveAdaptor(curve.Curve), curve.Range.Minimum, curve.Range.Maximum, reach, ref box);
        return box;
    }
}
