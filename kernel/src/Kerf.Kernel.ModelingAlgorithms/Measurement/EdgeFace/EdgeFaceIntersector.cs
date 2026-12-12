// Kerf: where an edge meets a face, every place within the tolerance, certified (not a port of an OCCT file; decisions
// 89601 to 89606).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>
/// The places where an edge's curve comes within a tolerance T of a trimmed face (decision 89601). The reported set R of
/// curve parameters holds every one within T and none beyond 1.1T (an edge's own larger tolerance aside, by choice). It is
/// built from certified sets, the owner's 10% slack split between them (decision 89603):
/// R_S, within T of the surface and none beyond 1.03T; R_K, within 1.06T of an edge or vertex of the face and none beyond
/// 1.1T; and R = R_K ∪ the pieces J of R_S \ R_K that are in the face, each told by one call of the point classifier, at
/// tolerance 1.035T, anywhere in J (decision 89604).
/// </summary>
internal static class EdgeFaceIntersector
{
    private const double SurfaceUpper = 1.03, TubeLower = 0.06, TubeUpper = 0.1, ClassifierLevel = 1.035;

    /// <summary>The most work a call does by default, however many pieces (review 1's M5): a few seconds at most.</summary>
    internal const long WorkCap = 2_000_000;

    private interface IDistance
    {
        double Distance(Vec p);
    }

    private sealed record PolynomialTube(PolynomialBand Band) : IDistance
    {
        public double Distance(Vec p) => Band.Distance(p);
    }

    private sealed record CurveTube(CurveTubeBand Band) : IDistance
    {
        public double Distance(Vec p) => Band.Distance(p);
    }

    /// <summary>One of the face's edges or vertices: its tube, how far it reaches, and whether it bounds the face (a seam,
    /// with the face on both sides, and a vertex on seams and degenerate edges only, cut runs but don't bound it).</summary>
    private sealed record Tube(Func<IReadOnlyList<Piece>, Work, Intervals> Run, IDistance Distance, bool Bounds, double Own)
    {
        internal Intervals Set { get; set; } = new();
    }

    /// <summary>A face's edge as the intersection takes it: its 3D curve (made from its curve on a plane where it has none,
    /// review 1's M2), its own tolerance, and whether it is a seam.</summary>
    private sealed record Boundary(Curve3D Curve, double First, double Last, double Own, bool Seam, List<Piece> Pieces);

    internal static Result<ImmutableArray<EdgeFaceMeeting>> Run(Edge edge, Face face, IntersectionOptions options, double tol)
    {
        bool countEdgeTolerances = options.CountEdgeTolerances;
        double stretch = options.StretchLength ?? (1000 * tol);
        Curve3D curve = Tool.Curve(edge, out double first, out double last)
                        ?? throw new KernelArgumentException("The edge has no 3D curve.", nameof(edge));
        if (CurvePieces.Of(curve, first, last) is not { } pieces || pieces.Count == 0)
        {
            return Unsupported($"The edge's curve is of a kind ({Kind(curve)}) the intersection can't yet certify.", edge, face);
        }

        Surface surface = Tool.Surface(face) ?? throw new KernelArgumentException("The face has no surface.", nameof(face));

        // The face's edges: every one, none skipped (a skipped edge breaks the cut lemma, review 1's M2)
        var boundaries = new List<Boundary>();
        var boundaryVertices = new List<Vertex>();
        var seenEdges = new List<Edge>();
        for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());
            if (Tool.Degenerated(e) || e.Orientation == Orientation.External || seenEdges.Any(x => x.IsSame(e)))
            {
                continue;
            }

            seenEdges.Add(e);
            var (c3, e0, e1, why) = CurveOf(e, face);
            if (c3 is null)
            {
                return Unsupported(why!, edge, face);
            }

            if (CurvePieces.Of(c3, e0, e1) is not { Count: > 0 } edgePieces)
            {
                return Unsupported($"The face has an edge whose curve is of a kind ({Kind(c3)}) the intersection can't yet certify.", edge, face);
            }

            bool seam = Tool.IsClosed(e, face);
            boundaries.Add(new Boundary(c3, e0, e1, Tool.Tolerance(e), seam, edgePieces));
            if (!seam)
            {
                for (var v = new Explorer(e, ShapeKind.Vertex); v.More(); v.Next())
                {
                    boundaryVertices.Add(ShapeCasts.Vertex(v.Current()));
                }
            }
        }

        var (band, why2) = SurfaceBandOf(surface, face, tol, boundaries);
        if (band is null)
        {
            return Unsupported(why2!, edge, face);
        }

        double scale = pieces.Max(p => p.Scale);
        foreach (Boundary b in boundaries)
        {
            scale = Math.Max(scale, b.Pieces.Max(p => p.Scale));
        }

        var vertices = new List<(Vertex Vertex, bool Bounds)>();
        for (var exp = new Explorer(face, ShapeKind.Vertex); exp.More(); exp.Next())
        {
            Vertex vertex = ShapeCasts.Vertex(exp.Current());
            if (!vertices.Any(v => v.Vertex.IsSame(vertex)))
            {
                vertices.Add((vertex, boundaryVertices.Any(v => v.IsSame(vertex))));
            }
        }

        long limit = options.WorkLimit ?? Math.Min(WorkCap, 20_000 + (200L * (pieces.Count + boundaries.Count + vertices.Count)));
        var work = new Work(limit, BandDriver.MaxDepthFor(scale, tol));

        // The tubes of the face's edges and vertices: the cut set R_K (and, with strict tolerances, the classifier's own
        // reach about an edge whose tolerance is larger, which is cut out too and can't be decided, review 1's S5)
        var tubes = new List<Tube>();
        var reach = new List<Func<IReadOnlyList<Piece>, Work, Intervals>>();
        double reachOfFace = 0;
        foreach (Boundary b in boundaries)
        {
            double radius = countEdgeTolerances ? Math.Max(tol, b.Own) : tol;
            tubes.Add(TubeOf(b.Curve, b.First, b.Last, b.Pieces, radius + (TubeLower * tol), radius + (TubeUpper * tol), work, !b.Seam, b.Own));
            reachOfFace = Math.Max(reachOfFace, radius + (TubeUpper * tol));
            if (!countEdgeTolerances && b.Own > tol)
            {
                reach.Add(TubeOf(b.Curve, b.First, b.Last, b.Pieces, b.Own, b.Own + (TubeUpper * tol), work, false, b.Own).Run);
            }
        }

        foreach (var (vertex, bounds) in vertices)
        {
            double own = Tool.Tolerance(vertex);
            double radius = countEdgeTolerances ? Math.Max(tol, own) : tol;
            Vec at = Vec.Of(Tool.Pnt(vertex));
            var ball = new BallBand(radius + (TubeLower * tol), radius + (TubeUpper * tol), at);
            tubes.Add(new Tube(BallRun(ball, at), new PolynomialTube(ball), bounds, own));
            reachOfFace = Math.Max(reachOfFace, radius + (TubeUpper * tol));
            if (!countEdgeTolerances && own > tol)
            {
                reach.Add(BallRun(new BallBand(own, own + (TubeUpper * tol), at), at));
            }
        }

        try
        {
            Intervals surfaceSet = BandDriver.Run(band, pieces, work, FaceReach(face, Math.Max(reachOfFace, SurfaceUpper * tol)));
            foreach (Tube t in tubes)
            {
                t.Set = t.Run(pieces, work);
            }

            Intervals tubeSet = Intervals.Union(tubes.Select(t => t.Set));
            Intervals boundarySet = Intervals.Union(tubes.Where(t => t.Bounds).Select(t => t.Set));
            Intervals reachSet = Intervals.Union(reach.Select(r => r(pieces, work)));
            var context = new Context(curve, pieces, band, tubes, face, tol, work);

            // Strictly: near the surface within an edge's own larger tolerance, the classifier answers by that tolerance
            if (surfaceSet.Intersect(reachSet).Minus(tubeSet).List is [var (ra, rb), ..])
            {
                return Undecided(context.PointAt((ra + rb) / 2), edge, face);
            }

            // Each piece J of R_S outside the tubes is wholly in the face or wholly out (the cut lemma, decision 89604)
            var inside = new Intervals();
            foreach (var (a, b) in surfaceSet.Minus(tubeSet).Minus(reachSet).List)
            {
                bool? isIn = context.Classify(a, b);
                if (isIn is null)
                {
                    return Undecided(context.PointAt((a + b) / 2), edge, face);
                }

                if (isIn.Value)
                {
                    inside.Append(a, b);
                }
            }

            Intervals reported = Intervals.Union([tubeSet, inside]);
            return context.Meetings(reported, inside, boundarySet, stretch);
        }
        catch (WorkExhausted stop)
        {
            double where = ParameterAt(pieces, stop.Where);
            string why = stop.Depth
                ? string.Create(CultureInfo.InvariantCulture, $"The intersection reached its depth limit ({work.MaxDepth} steps of halving or clipping) near the edge curve's parameter {where:R}: the places within the tolerance there can't be told apart in double precision")
                : string.Create(CultureInfo.InvariantCulture, $"The intersection reached its work limit ({work.Limit}) near the edge curve's parameter {where:R} before every place within the tolerance was settled");
            return Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUnsettled, why + ".")
                .WithValue("parameter", where).WithShapes(edge, face));
        }
    }

    private static Result<ImmutableArray<EdgeFaceMeeting>> Undecided(Vec p, Edge edge, Face face) =>
        Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUndecided, string.Create(CultureInfo.InvariantCulture,
                $"The edge runs within the tolerance of the face's surface near ({p.X:R}, {p.Y:R}, {p.Z:R}), and whether the face itself is there couldn't be decided."))
            .WithShapes(edge, face));

    private static string Kind(Curve3D curve) => curve.GetType().Name;

    private static Result<ImmutableArray<EdgeFaceMeeting>> Unsupported(string message, Edge edge, Face face) =>
        Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUnsupported, message).WithShapes(edge, face));

    internal static double ParameterAt(IReadOnlyList<Piece> pieces, double g)
    {
        int i = Math.Clamp((int)Math.Floor(g), 0, pieces.Count - 1);
        return pieces[i].ParameterAt(g - i);
    }

    // A face's edge's 3D curve: its own, or, for an edge with only a curve on the face (review 1's M2), the exact image of
    // that curve where the face is a plane; else none, and why (the boundary can't be skipped: the cut lemma needs it)
    private static (Curve3D? Curve, double First, double Last, string? Why) CurveOf(Edge e, Face face)
    {
        if (Tool.Curve(e, out double e0, out double e1) is { } own)
        {
            return (own, e0, e1, null);
        }

        Surface? s = Tool.Surface(face);
        while (s is TrimmedSurface trimmed)
        {
            s = trimmed.BasisSurface;
        }

        if (Tool.CurveOnSurface(e, face, out double p0, out double p1) is { } onFace && s is PlaneSurface plane)
        {
            CoordinateSystem cs = plane.CoordinateSystem;
            Vec normal = Vec.Of(cs.XDirection).Cross(Vec.Of(cs.YDirection));
            var frame = new Frame3D(cs.Origin, new Direction3D(normal.X, normal.Y, normal.Z), cs.XDirection);
            try
            {
                return (Kerf.Engine.Geometry.Library.GeomLib.To3d(frame, onFace), p0, p1, null);
            }
            catch (Exception ex) when (ex is NotImplementedException or InvalidOperationException or NotSupportedException)
            {
                return (null, 0, 0, $"The face has an edge with no 3D curve whose curve on the face ({onFace.GetType().Name}) has no exact 3D form.");
            }
        }

        return (null, 0, 0, "The face has an edge with no 3D curve, on a surface that isn't a plane: its place in space can't be certified.");
    }

    // The ball's own run, with its box: nothing beyond the upper level of the point is in
    private static Func<IReadOnlyList<Piece>, Work, Intervals> BallRun(BallBand ball, Vec at)
    {
        var pad = new Vec(ball.Upper, ball.Upper, ball.Upper);
        return (p, w) => BandDriver.Run(ball, p, w, (at - pad, at + pad));
    }

    // The face's box widened by the furthest reach of anything reported (no point beyond it is within that of the face);
    // none where the face's box isn't known to hold it (unknown, or measured from a mesh, which holds it only to within its
    // tolerance), read through the one Bounds (decision 3036)
    private static (Vec Min, Vec Max)? FaceReach(Face face, double widen)
    {
        Result<BoundingBox> box = face.Bounds(optimal: false);
        if (!box.IsSuccess || box.Value.IsEmpty || box.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.BoxMeasured))
        {
            return null;
        }

        BoundingBox b = box.Value;
        double pad = (widen * 1.01) + (16 * Bernstein.Unit * (Vec.Of(b.Minimum).Size + Vec.Of(b.Maximum).Size));
        if (!double.IsFinite(pad))
        {
            return null;
        }

        var d = new Vec(pad, pad, pad);
        return (Vec.Of(b.Minimum) - d, Vec.Of(b.Maximum) + d);
    }

    // A tube about an edge's curve: exact polynomials for segments and arcs, hull pairs for the rest; each with its box
    private static Tube TubeOf(Curve3D curve, double first, double last, List<Piece> edgePieces, double lower, double upper, Work work, bool bounds, double own)
    {
        Curve3D basis = curve;
        while (basis is TrimmedCurve3D t)
        {
            basis = t.BasisCurve;
        }

        Vec min = edgePieces[0].Box().Min, max = edgePieces[0].Box().Max;
        foreach (Piece p in edgePieces)
        {
            var (a, b) = p.Box();
            min = Vec.Min(min, a);
            max = Vec.Max(max, b);
        }

        var pad = new Vec(upper, upper, upper);
        (Vec, Vec) box = (min - pad, max + pad);
        if (basis is LineCurve3D)
        {
            var segment = new SegmentBand(lower, upper, Vec.Of(curve.Evaluate(first)), Vec.Of(curve.Evaluate(last)));
            return new Tube((p, w) => BandDriver.Run(segment, p, w, box), new PolynomialTube(segment), bounds, own);
        }

        if (basis is CircleCurve3D circle && upper < circle.Radius && last > first)
        {
            var arc = new ArcBand(lower, upper, LocalFrame.Of(circle.Frame), circle.Radius, first, Math.Min(last, first + (2 * Math.PI)));
            return new Tube((p, w) => BandDriver.Run(arc, p, w, box), new PolynomialTube(arc), bounds, own);
        }

        var band = new CurveTubeBand(lower, upper, edgePieces, work);
        return new Tube((p, w) => BandDriver.Run(band, p, w, band.Reach), new CurveTube(band), bounds, own);
    }

    // The band of the face's surface, or why there is none yet
    private static (SurfaceBand? Band, string? Why) SurfaceBandOf(Surface surface, Face face, double tol, List<Boundary> boundaries)
    {
        while (true)
        {
            if (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            else if (surface is OffsetSurface offset && offset.EquivalentSurface() is { } equivalent)
            {
                surface = equivalent;
            }
            else
            {
                break;
            }
        }

        double lower = tol, upper = SurfaceUpper * tol;
        switch (surface)
        {
            case PlaneSurface plane:
                return (new PlaneBand(lower, upper, LocalFrame.Of(plane.CoordinateSystem)), null);
            case CylindricalSurface cylinder:
                return (new RoundBand(lower, upper, LocalFrame.Of(cylinder.CoordinateSystem), cylinder.Radius, sphere: false), null);
            case SphericalSurface sphere:
                // The cut lemma's ball of radius 1.06T on a sphere is one cap only while the sphere is larger
                return sphere.Radius > 1.1 * tol
                    ? (new RoundBand(lower, upper, LocalFrame.Of(sphere.CoordinateSystem), sphere.Radius, sphere: true), null)
                    : (null, "The face is a sphere no larger than the tolerance.");
            case ToroidalSurface torus:
                return torus.MinorRadius + (1.1 * tol) < torus.MajorRadius
                    ? (new TorusBand(lower, upper, LocalFrame.Of(torus.CoordinateSystem), torus.MajorRadius, torus.MinorRadius), null)
                    : (null, "The face is a torus whose tube reaches its axis (a spindle or horn torus).");
            case ConicalSurface cone:
            {
                double alpha = cone.SemiAngle.Radians, s = Math.Sin(alpha), c = Math.Cos(alpha);
                double r0 = cone.ReferenceRadius, apexZ = -r0 * c / s;
                LocalFrame axes = LocalFrame.Of(cone.CoordinateSystem).Shifted(apexZ, flip: false);
                // Which side of the apex the face lies: from its edges, whose poles hold them and which bound it (review 1's
                // M4: the parameter bounds reached a fit that could throw); a face with no edges by its parameter bounds
                double low = double.MaxValue, high = double.MinValue, size = axes.Origin.Size;
                foreach (Piece p in boundaries.SelectMany(b => b.Pieces))
                {
                    foreach (Vec q in p.Poles)
                    {
                        double zeta = (p.Anchor + q - axes.Origin).Dot(axes.Z);
                        low = Math.Min(low, zeta);
                        high = Math.Max(high, zeta);
                        size = Math.Max(size, (p.Anchor + q).Size);
                    }
                }

                if (boundaries.Count == 0)
                {
                    BrepTools.UVBounds(face, out _, out _, out double v0, out double v1);
                    low = (v0 + (r0 / s)) * c;
                    high = (v1 + (r0 / s)) * c;
                }

                // Rounding's width about the apex
                double margin = 64 * Bernstein.Unit * (size + Math.Abs(apexZ));
                bool after = low >= -margin, before = high <= margin;
                if (!after && !before)
                {
                    return (null, "The face is a cone on both sides of its apex.");
                }

                // In the apex frame z runs into the face's nappe, flipped where it lies before the apex
                LocalFrame frame = after ? axes : axes.Shifted(0, flip: true);
                return (new ConeBand(lower, upper, frame, Math.Abs(s), c), null);
            }
            default:
                return (null, $"The face's surface is of a kind ({surface.GetType().Name}) the intersection can't yet certify.");
        }
    }

    /// <summary>What the meetings are made from, once the sets are known.</summary>
    private sealed class Context(Curve3D curve, List<Piece> pieces, SurfaceBand band, List<Tube> tubes, Face face, double tol, Work work)
    {
        private int? _orientation;

        // The point at g, from its piece (exact, and cheap however many spans the curve has)
        internal Vec PointAt(double g)
        {
            int i = Math.Clamp((int)Math.Floor(g), 0, pieces.Count - 1);
            return pieces[i].At(Math.Clamp(g - i, 0, 1));
        }

        /// <summary>Whether the piece J of the surface band is in the face: the point classifier at tolerance 1.035T at its
        /// deepest sampled points (any one decides; the next are tried only where one is undecided); null where none is decided.</summary>
        internal bool? Classify(double a, double b)
        {
            var samples = Enumerable.Range(0, 9).Select(k => a + ((b - a) * (k + 0.5) / 9))
                .Select(g => (G: g, D: band.Distance(PointAt(g)))).OrderBy(x => x.D).Take(3).ToList();
            foreach (var (g, _) in samples)
            {
                work.Spend(g, 4);
                bool? on = LooseFaces.IsOn(face, PointAt(g).Point, ClassifierLevel * tol);
                if (on is not null)
                {
                    return on;
                }
            }

            return null;
        }

        // The nearest edge's or vertex's distance, of those whose tube holds g
        private double TubeDistance(double g, Vec p, out bool withinOwn)
        {
            double d = double.PositiveInfinity;
            withinOwn = false;
            foreach (Tube t in tubes)
            {
                if (t.Set.Contains(g))
                {
                    double dt = t.Distance.Distance(p);
                    d = Math.Min(d, dt);
                    withinOwn |= dt <= t.Own;
                }
            }

            return d;
        }

        // A cheap lower bound of the distance from the face at g, for searches: the surface's, and the nearest edge's or
        // vertex's in a tube
        private double Proxy(double g, Intervals inside)
        {
            work.Glance(g);
            Vec p = PointAt(g);
            double ds = band.Distance(p);
            if (inside.Contains(g))
            {
                return ds;
            }

            // Held by no tube and no run in the face, the surface's distance is no distance from the face (review 2's M2)
            double de = TubeDistance(g, p, out _);
            return double.IsPositiveInfinity(de) ? double.PositiveInfinity : Math.Min(ds, de);
        }

        // The distance from the face at g, as the sets know it (review 1's M6): the surface's inside a J that is in; in a
        // tube, the surface's where the classifier puts the point on the face within it, else the nearest edge's or
        // vertex's, which bounds it above
        private double DistanceAt(double g, Intervals inside)
        {
            Vec p = PointAt(g);
            double ds = band.Distance(p);
            if (inside.Contains(g))
            {
                return ds;
            }

            double de = TubeDistance(g, p, out bool withinOwn);
            if (withinOwn || double.IsPositiveInfinity(de))
            {
                // Within an edge's or vertex's own larger tolerance the classifier says On by that tolerance, not because
                // the foot is in the face (review 2's M3); and a point no set holds has no distance from the sets (M2):
                // the exact point-face distance, a few microseconds for these few ends
                work.Spend(g, 16);
                return ExactDistance(p) ?? (double.IsPositiveInfinity(de) ? double.PositiveInfinity : de);
            }

            if (ds < de)
            {
                work.Spend(g, 4);
                if (LooseFaces.IsOn(face, p.Point, ds + (0.01 * tol)) == true)
                {
                    return ds;
                }
            }

            return double.IsPositiveInfinity(de) ? ds : de;
        }

        // The distance from the point to the face, as the public distance gives it; null where it fails
        private double? ExactDistance(Vec p)
        {
            Vertex vertex = new();
            new BrepBuilder().MakeVertex(ref vertex, p.Point, Precision.Confusion());
            Result<DistanceResult> d = MeasureOperations.DistanceBetween(vertex, face);
            return d.TryGetValue(out DistanceResult? value) ? value.Value : null;
        }

        private MeetingEnd End(double g, Intervals inside)
        {
            double t = ParameterAt(pieces, g);
            return new MeetingEnd(t, curve.Evaluate(t), DistanceAt(g, inside));
        }

        // +1 where the face's outward normal points the way the band's signed distance grows, −1 the other way
        private int Orientation()
        {
            if (_orientation is { } known)
            {
                return known;
            }

            Surface surface = Tool.Surface(face)!;
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            int result = 1;
            foreach (var (fu, fv) in new[] { (0.5, 0.5), (0.25, 0.75), (0.75, 0.25) })
            {
                Surface.ResD1 d1 = surface.EvalD1(u0 + ((u1 - u0) * fu), v0 + ((v1 - v0) * fv));
                Vec n = Vec.Of(d1.D1U).Cross(Vec.Of(d1.D1V));
                if (n.Length < 1e-12 * (1 + (Vec.Of(d1.D1U).Length * Vec.Of(d1.D1V).Length)))
                {
                    continue;
                }

                // A step small beside the surface's own size (its parametric speeds), large beside the point's rounding
                Vec p = Vec.Of(d1.Point);
                double h = Math.Max(1e-4 * Math.Min(Vec.Of(d1.D1U).Length, Vec.Of(d1.D1V).Length), 1024 * Bernstein.Unit * p.Size);
                n *= h / n.Length;
                result = band.Signed(p + n) >= band.Signed(p - n) ? 1 : -1;
                break;
            }

            if (face.Orientation == Kerf.Topology.Orientation.Reversed)
            {
                result = -result;
            }

            _orientation = result;
            return result;
        }

        private FaceSide SideOf(int sign) => sign == 0 ? FaceSide.Unknown : sign * Orientation() > 0 ? FaceSide.Front : FaceSide.Back;

        // The certain sign of the signed distance at g (0 within rounding of the coordinates: the point's own, a few units)
        private int SignAt(double g)
        {
            Vec p = PointAt(g);
            double v = band.Signed(p), e = 8 * Bernstein.Unit * p.Size;
            return v > e ? 1 : v < -e ? -1 : 0;
        }

        /// <summary>The meetings, from the reported set R, in order; every step counted by the work limit (review 1's M5).</summary>
        internal Result<ImmutableArray<EdgeFaceMeeting>> Meetings(Intervals reported, Intervals inside, Intervals boundarySet, double stretchLength)
        {
            var parts = reported.List.Select(x => new List<(double A, double B)> { x }).ToList();
            // A closed edge's meeting across its seam is one
            bool closed = parts.Count > 1 && (Vec.Of(curve.Evaluate(pieces[0].T0)) - Vec.Of(curve.Evaluate(pieces[^1].T1))).Length <= tol * 1e-3;
            if (closed && parts[0][0].A <= 0 && parts[^1][^1].B >= pieces.Count)
            {
                parts[^1].AddRange(parts[0]);
                parts.RemoveAt(0);
            }

            var meetings = ImmutableArray.CreateBuilder<EdgeFaceMeeting>();
            var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
            foreach (var segments in parts)
            {
                double a = segments[0].A, b = segments[^1].B;
                work.Spend(a);
                var flags = MeetingFlags.None;
                if (segments.Any(x => boundarySet.Overlaps(x.A, x.B)))
                {
                    flags |= MeetingFlags.OnBoundary;
                }

                if (!(closed && segments.Count > 1) && (a <= 0 || b >= pieces.Count))
                {
                    flags |= MeetingFlags.AtEdgeEnd;
                }

                MeetingEnd start = End(a, inside), end = End(b, inside);
                if (IsStretch(segments, stretchLength))
                {
                    MeetingEnd nearest = Nearest(segments, inside);
                    int sa = SignAt(a), sb = SignAt(b);
                    FaceSide side = sa != 0 && sb != 0 && sa != sb ? FaceSide.Mixed : SideOf(sa != 0 ? sa : sb);
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Stretch, start, end, nearest, side, Near(flags, nearest)));
                    continue;
                }

                var walk = new SignWalk();
                foreach (var (x0, x1) in segments)
                {
                    Walk(x0, x1, walk);
                }

                if (walk.Unresolved && walk.First != 0 && walk.Last != 0 && walk.First != walk.Last)
                {
                    // Certain end signs that differ: an odd number of crossings, reported as one, on the side it goes to
                    // (review 2's M1); never "may be two"
                    MeetingEnd nearest = Nearest(segments, inside);
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Crossing, start, end, nearest, SideOf(walk.Last), Near(flags, nearest)));
                    continue;
                }

                if (walk.Unresolved)
                {
                    MeetingEnd nearest = Nearest(segments, inside);
                    flags |= MeetingFlags.MayBeTwoCrossings;
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Touch, start, end, nearest, SideOf(walk.First), Near(flags, nearest)));
                    warnings.Add(Diagnostic.Warning(MeasurementDiagnostics.IntersectionMayBeTwo, string.Create(CultureInfo.InvariantCulture,
                        $"The edge touches the face at ({nearest.Point.X:R}, {nearest.Point.Y:R}, {nearest.Point.Z:R}), and whether it crosses it twice there couldn't be settled within the depth limit.")));
                    continue;
                }

                if (walk.Crossings.Count == 0)
                {
                    MeetingEnd nearest = Nearest(segments, inside);
                    FaceSide side = walk.First != 0 && walk.First == walk.Last ? SideOf(walk.First) : walk.First == 0 ? SideOf(walk.Last) : FaceSide.Unknown;
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Touch, start, end, nearest, side, Near(flags, nearest)));
                    continue;
                }

                // One crossing or more: the run split halfway between neighbouring crossings
                var cuts = walk.Crossings;
                for (int k = 0; k < cuts.Count; k++)
                {
                    double from = k == 0 ? a : (cuts[k - 1].G + cuts[k].G) / 2, to = k == cuts.Count - 1 ? b : (cuts[k].G + cuts[k + 1].G) / 2;
                    MeetingEnd point = End(cuts[k].G, inside);
                    MeetingEnd s0 = k == 0 ? start : End(from, inside), s1 = k == cuts.Count - 1 ? end : End(to, inside);
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Crossing, s0, s1, point, SideOf(cuts[k].After), Near(flags, point)));
                }
            }

            return Result<ImmutableArray<EdgeFaceMeeting>>.Success(meetings.ToImmutable(), warnings.ToImmutable());
        }

        // Longer than the stretch length along the curve: the chord first, the length only where the chord leaves it open
        private bool IsStretch(List<(double A, double B)> segments, double stretchLength)
        {
            double chord = 0;
            foreach (var (x0, x1) in segments)
            {
                chord += (PointAt(x1) - PointAt(x0)).Length;
            }

            if (chord > stretchLength)
            {
                return true;
            }

            // Along the pieces themselves (the curve's own length routine walks the whole curve for every call: on a spline
            // of many spans, many runs cost their product, review 1's M5)
            double length = 0;
            foreach (var (x0, x1) in segments)
            {
                for (int i = Math.Clamp((int)Math.Floor(x0), 0, pieces.Count - 1); i < pieces.Count && i < x1; i++)
                {
                    double lo = Math.Max(x0 - i, 0), hi = Math.Min(x1 - i, 1);
                    if (hi > lo)
                    {
                        work.Spend(x0);
                        length += pieces[i].Length(lo, hi);
                    }
                }
            }

            return length > stretchLength;
        }

        private MeetingFlags Near(MeetingFlags flags, MeetingEnd point) => point.Distance > tol ? flags | MeetingFlags.NearTolerance : flags;

        // The nearest place found: by the distances known to be met (the surface's inside a run in the face, the nearest
        // edge's or vertex's in a tube), and by the lower bound (the surface's anywhere), each refined by golden section;
        // the one nearer by its distance as the sets know it
        private MeetingEnd Nearest(List<(double A, double B)> segments, Intervals inside)
        {
            MeetingEnd best = End(Search(segments, x => Met(x, inside)), inside);
            if (best.Distance > 0)
            {
                MeetingEnd other = End(Search(segments, x => Proxy(x, inside)), inside);
                if (other.Distance < best.Distance)
                {
                    best = other;
                }
            }

            return best;
        }

        // A distance met at g: the surface's inside a run in the face, else the nearest edge's or vertex's
        private double Met(double g, Intervals inside)
        {
            work.Glance(g);
            Vec p = PointAt(g);
            if (inside.Contains(g))
            {
                return band.Distance(p);
            }

            return TubeDistance(g, p, out _);
        }

        private static double Search(List<(double A, double B)> segments, Func<double, double> f)
        {
            double bestG = segments[0].A, best = double.MaxValue;
            double bestLo = bestG, bestHi = bestG;
            foreach (var (a, b) in segments)
            {
                const int n = 16;
                for (int k = 0; k <= n; k++)
                {
                    // The last sample exactly at b: a + (b − a)·n/n can round past it (review 2's M2)
                    double g = k == n ? b : Math.Clamp(a + ((b - a) * k / n), a, b);
                    double d = f(g);
                    if (d < best)
                    {
                        (best, bestG, bestLo, bestHi) = (d, g, Math.Max(a, g - ((b - a) / n)), Math.Min(b, g + ((b - a) / n)));
                    }
                }
            }

            double lo = bestLo, hi = bestHi, width = hi - lo;
            for (int i = 0; i < 60 && hi - lo > (1e-10 * width) + (1e-16 * Math.Abs(lo)); i++)
            {
                double m1 = lo + ((hi - lo) * 0.381966), m2 = lo + ((hi - lo) * 0.618034);
                if (f(m1) < f(m2))
                {
                    hi = m2;
                }
                else
                {
                    lo = m1;
                }
            }

            double gm = Math.Clamp((lo + hi) / 2, bestLo, bestHi);
            return f(gm) < best ? gm : bestG;
        }

        /// <summary>The signs of the signed distance along a run, in order (decision 89606).</summary>
        private sealed class SignWalk
        {
            private (double A, double B)? _zero;

            internal List<(double G, int After)> Crossings { get; } = [];

            internal int First { get; private set; }

            internal int Last { get; private set; }

            internal bool Unresolved { get; set; }

            /// <summary>A sub-interval of one certain sign.</summary>
            internal void Sign(int sign, double at)
            {
                if (Last != 0 && sign != Last)
                {
                    // Changed sign within rounding of nought: a crossing there
                    Crossings.Add((_zero is { } z ? (z.A + z.B) / 2 : at, sign));
                }

                First = First == 0 ? sign : First;
                Last = sign;
                _zero = null;
            }

            /// <summary>One simple root in [a, b], the sign before it <paramref name="before"/>.</summary>
            internal void Root(double a, double at, int before)
            {
                Sign(before, a);
                Crossings.Add((at, -before));
                Last = -before;
            }

            /// <summary>Within rounding of nought throughout [a, b].</summary>
            internal void Zero(double a, double b) => _zero = _zero is { } z ? (z.A, b) : (a, b);
        }

        // The sub-intervals of [x0, x1] by certain sign, simple roots and rounding, piece by piece
        private void Walk(double x0, double x1, SignWalk walk)
        {
            int i0 = Math.Clamp((int)Math.Floor(x0), 0, pieces.Count - 1);
            for (int i = i0; i < pieces.Count && i < x1; i++)
            {
                double lo = Math.Max(x0 - i, 0), hi = Math.Min(x1 - i, 1);
                if (hi <= lo)
                {
                    continue;
                }

                Isolate(pieces[i].Restricted(lo, hi), i + lo, i + hi, 2, walk);
            }
        }

        // The signed polynomial is made again from each halved piece's own poles, as the bands are (decision 89602)
        private void Isolate(Piece piece, double g0, double g1, int depth, SignWalk walk)
        {
            work.Spend(g0);
            SignForm form = band.SignOf(piece);
            bool signOrNought = false;
            if (form.Known != 0)
            {
                walk.Sign(form.Known, g0);
                return;
            }

            if (form.Polynomial is { } p)
            {
                int n = p.Degree, variations = 0, last = 0;
                bool unknown = false;
                for (int k = 0; k <= n; k++)
                {
                    int s = p.SignOf(k);
                    if (s == 0)
                    {
                        unknown = true;
                        continue;
                    }

                    if (last != 0 && s != last)
                    {
                        variations++;
                    }

                    last = s;
                }

                if (!unknown && variations == 0)
                {
                    walk.Sign(last, g0);
                    return;
                }

                signOrNought = variations == 0;

                if (last == 0)
                {
                    // Every coefficient within rounding of nought: tangent at the resolution (decision 89606)
                    walk.Zero(g0, g1);
                    return;
                }

                int s0 = p.SignOf(0), s1 = p.SignOf(n);
                if (!unknown && variations == 1 && s0 * s1 < 0)
                {
                    // One simple root (Descartes): found by halving on the values
                    double lo = 0, hi = 1;
                    for (int it = 0; it < 60; it++)
                    {
                        double m = (lo + hi) / 2;
                        if (Math.Sign(p.ValueAt(m)) == s0)
                        {
                            lo = m;
                        }
                        else
                        {
                            hi = m;
                        }
                    }

                    walk.Root(g0, g0 + ((g1 - g0) * (lo + hi) / 2), s0);
                    return;
                }
            }

            if (depth >= work.MaxDepth)
            {
                if (form.Halve)
                {
                    // A cone's apex (review 2's M1): the sign is the exact signed distance's at the two ends, constant on
                    // each side of the apex along a line through it; nought between where either is within rounding
                    int sa = SignAt(g0), sb = SignAt(g1);
                    if (sa != 0 && sa == sb)
                    {
                        walk.Sign(sa, g0);
                    }
                    else if (sa != 0 && sb != 0)
                    {
                        walk.Root(g0, (g0 + g1) / 2, sa);
                    }
                    else
                    {
                        walk.Zero(g0, g1);
                    }

                    return;
                }

                if (signOrNought)
                {
                    // One certain sign and the rest within rounding of nought: no crossing can be told here, so this end of
                    // a tangency is nought at the resolution (the boundary of the rounding's reach otherwise halves forever)
                    walk.Zero(g0, g1);
                    return;
                }

                walk.Unresolved = true;
                return;
            }

            Piece left = piece.Restricted(0, 0.5), right = piece.Restricted(0.5, 1);
            double gm = (g0 + g1) / 2;
            Isolate(left, g0, gm, depth + 1, walk);
            Isolate(right, gm, g1, depth + 1, walk);
        }
    }
}
