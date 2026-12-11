// Kerf: where an edge meets a face, every place within the tolerance, certified (not a port of an OCCT file; decisions
// 89601 to 89606).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Classification;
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

    internal static Result<ImmutableArray<EdgeFaceMeeting>> Run(Edge edge, Face face, IntersectionOptions options)
    {
        double tol = options.Tolerance;
        double stretch = options.StretchLength ?? (1000 * tol);
        Curve3D curve = Tool.Curve(edge, out double first, out double last)
                        ?? throw new KernelArgumentException("The edge has no 3D curve.", nameof(edge));
        if (CurvePieces.Of(curve, first, last) is not { } pieces)
        {
            return Unsupported($"The edge's curve is of a kind ({Kind(curve)}) the intersection can't yet certify.", edge, face);
        }

        Surface surface = Tool.Surface(face) ?? throw new KernelArgumentException("The face has no surface.", nameof(face));
        var (band, why) = SurfaceBandOf(surface, face, tol);
        if (band is null)
        {
            return Unsupported(why!, edge, face);
        }

        // The face's edges and vertices: tubes for the cut set R_K (and, with strict tolerances, the classifier's own reach)
        var tubes = new List<(BandTestRunner Run, IDistance Distance)>();
        var reach = new List<BandTestRunner>();
        var seenEdges = new List<Edge>();
        for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge boundary = ShapeCasts.Edge(exp.Current());
            if (Tool.Degenerated(boundary) || boundary.Orientation == Orientation.External || seenEdges.Any(e => e.IsSame(boundary)))
            {
                continue;
            }

            seenEdges.Add(boundary);
            if (Tool.Curve(boundary, out double e0, out double e1) is not { } boundaryCurve)
            {
                continue;
            }

            double own = Tool.Tolerance(boundary);
            double radius = options.EdgeTolerances ? Math.Max(tol, own) : tol;
            var tube = TubeOf(boundaryCurve, e0, e1, radius + (TubeLower * tol), radius + (TubeUpper * tol));
            if (tube is null)
            {
                return Unsupported($"The face has an edge whose curve is of a kind ({Kind(boundaryCurve)}) the intersection can't yet certify.", edge, face);
            }

            tubes.Add(tube.Value);
            if (!options.EdgeTolerances && own > tol)
            {
                reach.Add(TubeOf(boundaryCurve, e0, e1, own, own + (TubeUpper * tol))!.Value.Run);
            }
        }

        var seenVertices = new List<Vertex>();
        for (var exp = new Explorer(face, ShapeKind.Vertex); exp.More(); exp.Next())
        {
            Vertex vertex = ShapeCasts.Vertex(exp.Current());
            if (seenVertices.Any(v => v.IsSame(vertex)))
            {
                continue;
            }

            seenVertices.Add(vertex);
            double own = Tool.Tolerance(vertex);
            double radius = options.EdgeTolerances ? Math.Max(tol, own) : tol;
            var ball = new BallBand(radius + (TubeLower * tol), radius + (TubeUpper * tol), Vec.Of(Tool.Pnt(vertex)));
            tubes.Add((BandTestRunner.Of(ball), new PolynomialTube(ball)));
            if (!options.EdgeTolerances && own > tol)
            {
                reach.Add(BandTestRunner.Of(new BallBand(own, own + (TubeUpper * tol), Vec.Of(Tool.Pnt(vertex)))));
            }
        }

        var work = new Work(options.WorkLimit ?? (20_000 + (200 * (pieces.Count + tubes.Count))));
        try
        {
            Intervals surfaceSet = BandDriver.Run(band, pieces, work);
            Intervals tubeSet = Intervals.Union(tubes.Select(t => t.Run.Run(pieces, work)));
            Intervals reachSet = Intervals.Union(reach.Select(r => r.Run(pieces, work)));
            var context = new Context(curve, pieces, band, tubes.Select(t => t.Distance).ToList(), face, tol, work);

            // Each piece J of R_S outside the tubes is wholly in the face or wholly out (the cut lemma, decision 89604)
            var inside = new Intervals();
            foreach (var (a, b) in surfaceSet.Minus(tubeSet).List)
            {
                bool? isIn = context.Classify(a, b, reachSet);
                if (isIn is null)
                {
                    Vec p = context.PointAt((a + b) / 2);
                    return Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUndecided, string.Create(CultureInfo.InvariantCulture,
                            $"The edge runs within the tolerance of the face's surface near ({p.X:R}, {p.Y:R}, {p.Z:R}), and whether the face itself is there couldn't be decided."))
                        .WithShapes(edge, face));
                }

                if (isIn.Value)
                {
                    inside.Append(a, b);
                }
            }

            Intervals reported = Intervals.Union([tubeSet, inside]);
            return context.Meetings(reported, inside, tubeSet, stretch);
        }
        catch (WorkExhausted stop)
        {
            double where = ParameterAt(pieces, stop.Where);
            return Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUnsettled, string.Create(CultureInfo.InvariantCulture,
                    $"The intersection reached its work limit ({work.Limit}) near the edge curve's parameter {where:R} before every place within the tolerance was settled."))
                .WithValue("parameter", where).WithShapes(edge, face));
        }
    }

    private static string Kind(Curve3D curve) => curve.GetType().Name;

    private static Result<ImmutableArray<EdgeFaceMeeting>> Unsupported(string message, Edge edge, Face face) =>
        Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUnsupported, message).WithShapes(edge, face));

    internal static double ParameterAt(IReadOnlyList<Piece> pieces, double g)
    {
        int i = Math.Clamp((int)Math.Floor(g), 0, pieces.Count - 1);
        return pieces[i].ParameterAt(g - i);
    }

    /// <summary>Runs a band test of any state type, for a list of mixed tests.</summary>
    private sealed class BandTestRunner
    {
        private readonly Func<IReadOnlyList<Piece>, Work, Intervals> _run;

        private BandTestRunner(Func<IReadOnlyList<Piece>, Work, Intervals> run) => _run = run;

        internal static BandTestRunner Of<TState>(BandTest<TState> test) => new((p, w) => BandDriver.Run(test, p, w));

        internal Intervals Run(IReadOnlyList<Piece> pieces, Work work) => _run(pieces, work);
    }

    // A tube about an edge's curve: exact polynomials for segments and arcs, hull pairs for the rest
    private static (BandTestRunner Run, IDistance Distance)? TubeOf(Curve3D curve, double first, double last, double lower, double upper)
    {
        Curve3D basis = curve;
        while (basis is TrimmedCurve3D t)
        {
            basis = t.BasisCurve;
        }

        if (basis is LineCurve3D)
        {
            var segment = new SegmentBand(lower, upper, Vec.Of(curve.Evaluate(first)), Vec.Of(curve.Evaluate(last)));
            return (BandTestRunner.Of(segment), new PolynomialTube(segment));
        }

        if (basis is CircleCurve3D circle && upper < circle.Radius && last > first)
        {
            var arc = new ArcBand(lower, upper, LocalFrame.Of(circle.Frame), circle.Radius, first, Math.Min(last, first + (2 * Math.PI)));
            return (BandTestRunner.Of(arc), new PolynomialTube(arc));
        }

        if (CurvePieces.Of(curve, first, last) is not { } edgePieces)
        {
            return null;
        }

        var band = new CurveTubeBand(lower, upper, edgePieces);
        return (BandTestRunner.Of(band), new CurveTube(band));
    }

    // The band of the face's surface, or why there is none yet
    private static (SurfaceBand? Band, string? Why) SurfaceBandOf(Surface surface, Face face, double tol)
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
                double r0 = cone.ReferenceRadius, apexV = -r0 / s, apexZ = -r0 * c / s;
                BrepTools.UVBounds(face, out _, out _, out double v0, out double v1);
                double margin = 1e-9 * (1 + Math.Abs(apexV));
                bool after = v0 >= apexV - margin, before = v1 <= apexV + margin;
                if (!after && !before)
                {
                    return (null, "The face is a cone on both sides of its apex.");
                }

                // In the apex frame z runs into the face's nappe: z' = cos α (v − v_apex), flipped where v < v_apex
                LocalFrame frame = LocalFrame.Of(cone.CoordinateSystem).Shifted(apexZ, flip: !after);
                return (new ConeBand(lower, upper, frame, Math.Abs(s), c), null);
            }
            default:
                return (null, $"The face's surface is of a kind ({surface.GetType().Name}) the intersection can't yet certify.");
        }
    }

    /// <summary>What the meetings are made from, once the sets are known.</summary>
    private sealed class Context(Curve3D curve, List<Piece> pieces, SurfaceBand band, List<IDistance> tubes, Face face, double tol, Work work)
    {
        private int? _orientation;

        internal Vec PointAt(double g) => Vec.Of(curve.Evaluate(ParameterAt(pieces, g)));

        /// <summary>Whether the piece J of the surface band is in the face: the point classifier at tolerance 1.035T at its
        /// deepest sampled points (any one decides; the next are tried only where one is undecided); null where none is decided.</summary>
        internal bool? Classify(double a, double b, Intervals reach)
        {
            var samples = Enumerable.Range(0, 9).Select(k => a + ((b - a) * (k + 0.5) / 9))
                .Where(g => !reach.Contains(g))
                .Select(g => (G: g, D: band.Distance(PointAt(g)))).OrderBy(x => x.D).Take(3).ToList();
            foreach (var (g, _) in samples)
            {
                work.Spend(g);
                bool? on = LooseFaces.IsOn(face, PointAt(g).Point, ClassifierLevel * tol);
                if (on is not null)
                {
                    return on;
                }
            }

            return null;
        }

        // The distance from the face at g, as far as the sets know it: from the surface inside a J that is in, from the
        // nearest edge or vertex on a tube
        private double FaceDistance(double g, Intervals inside, Intervals tubeSet)
        {
            Vec p = PointAt(g);
            double d = double.PositiveInfinity;
            if (inside.Contains(g))
            {
                d = band.Distance(p);
            }

            if (tubeSet.Contains(g))
            {
                foreach (IDistance t in tubes)
                {
                    d = Math.Min(d, t.Distance(p));
                }
            }

            return double.IsPositiveInfinity(d) ? band.Distance(p) : d;
        }

        private MeetingEnd End(double g, Intervals inside, Intervals tubeSet)
        {
            double t = ParameterAt(pieces, g);
            return new MeetingEnd(t, curve.Evaluate(t), FaceDistance(g, inside, tubeSet));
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

                Vec p = Vec.Of(d1.Point);
                double h = 1e-6 * (1 + p.Size);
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

        // The certain sign of the signed distance at g (0 within rounding of the coordinates)
        private int SignAt(double g)
        {
            Vec p = PointAt(g);
            double v = band.Signed(p), e = 1e-13 * (1 + p.Size);
            return v > e ? 1 : v < -e ? -1 : 0;
        }

        /// <summary>The meetings, from the reported set R, in order.</summary>
        internal Result<ImmutableArray<EdgeFaceMeeting>> Meetings(Intervals reported, Intervals inside, Intervals tubeSet, double stretchLength)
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
                double length = segments.Sum(x => curve.LengthBetween(ParameterAt(pieces, x.A), ParameterAt(pieces, x.B)));
                var flags = MeetingFlags.None;
                if (segments.Any(x => Overlaps(tubeSet, x.A, x.B)))
                {
                    flags |= MeetingFlags.OnBoundary;
                }

                if (!(closed && segments.Count > 1) && (a <= 0 || b >= pieces.Count))
                {
                    flags |= MeetingFlags.AtEdgeEnd;
                }

                MeetingEnd start = End(a, inside, tubeSet), end = End(b, inside, tubeSet);
                if (length > stretchLength)
                {
                    MeetingEnd nearest = Nearest(segments, inside, tubeSet);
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

                if (walk.Unresolved)
                {
                    MeetingEnd nearest = Nearest(segments, inside, tubeSet);
                    flags |= MeetingFlags.MayBeTwoCrossings;
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Touch, start, end, nearest, SideOf(walk.First), Near(flags, nearest)));
                    warnings.Add(Diagnostic.Warning(MeasurementDiagnostics.IntersectionMayBeTwo, string.Create(CultureInfo.InvariantCulture,
                        $"The edge touches the face at ({nearest.Point.X:R}, {nearest.Point.Y:R}, {nearest.Point.Z:R}), and whether it crosses it twice there couldn't be settled within the work limit.")));
                    continue;
                }

                if (walk.Crossings.Count == 0)
                {
                    MeetingEnd nearest = Nearest(segments, inside, tubeSet);
                    FaceSide side = walk.First != 0 && walk.First == walk.Last ? SideOf(walk.First) : walk.First == 0 ? SideOf(walk.Last) : FaceSide.Unknown;
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Touch, start, end, nearest, side, Near(flags, nearest)));
                    continue;
                }

                // One crossing or more: the run split halfway between neighbouring crossings
                var cuts = walk.Crossings;
                for (int k = 0; k < cuts.Count; k++)
                {
                    double from = k == 0 ? a : (cuts[k - 1].G + cuts[k].G) / 2, to = k == cuts.Count - 1 ? b : (cuts[k].G + cuts[k + 1].G) / 2;
                    MeetingEnd point = End(cuts[k].G, inside, tubeSet);
                    MeetingEnd s0 = k == 0 ? start : End(from, inside, tubeSet), s1 = k == cuts.Count - 1 ? end : End(to, inside, tubeSet);
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Crossing, s0, s1, point, SideOf(cuts[k].After), Near(flags, point)));
                }
            }

            return Result<ImmutableArray<EdgeFaceMeeting>>.Success(meetings.ToImmutable(), warnings.ToImmutable());
        }

        private MeetingFlags Near(MeetingFlags flags, MeetingEnd point) => point.Distance > tol ? flags | MeetingFlags.NearTolerance : flags;

        private static bool Overlaps(Intervals set, double a, double b) => set.List.Any(x => x.A <= b && x.B >= a);

        // The nearest place found: samples of the distance, refined by golden section about the least
        private MeetingEnd Nearest(List<(double A, double B)> segments, Intervals inside, Intervals tubeSet)
        {
            double bestG = segments[0].A, best = double.MaxValue;
            double bestLo = bestG, bestHi = bestG;
            foreach (var (a, b) in segments)
            {
                const int n = 32;
                for (int k = 0; k <= n; k++)
                {
                    double g = a + ((b - a) * k / n);
                    double d = FaceDistance(g, inside, tubeSet);
                    if (d < best)
                    {
                        (best, bestG, bestLo, bestHi) = (d, g, Math.Max(a, g - ((b - a) / n)), Math.Min(b, g + ((b - a) / n)));
                    }
                }
            }

            double lo = bestLo, hi = bestHi;
            for (int i = 0; i < 80 && hi - lo > 1e-16 * (1 + Math.Abs(lo)); i++)
            {
                double m1 = lo + ((hi - lo) * 0.381966), m2 = lo + ((hi - lo) * 0.618034);
                if (FaceDistance(m1, inside, tubeSet) < FaceDistance(m2, inside, tubeSet))
                {
                    hi = m2;
                }
                else
                {
                    lo = m1;
                }
            }

            double gm = (lo + hi) / 2;
            return FaceDistance(gm, inside, tubeSet) < best ? End(gm, inside, tubeSet) : End(bestG, inside, tubeSet);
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
            internal void Root(double a, double b, double at, int before)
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

                Isolate(pieces[i].Restricted(lo, hi), i + lo, i + hi, 0, walk);
            }
        }

        // The signed polynomial is made again from each halved piece's own poles, as the bands are (decision 89602)
        private void Isolate(Piece piece, double g0, double g1, int depth, SignWalk walk)
        {
            work.Spend(g0);
            Bernstein p = band.SignedPolynomial(piece);
            int n = p.Degree, variations = 0, last = 0;
            bool unknown = false;
            for (int k = 0; k <= n; k++)
            {
                int s = p.SignOf(k, depth);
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

            if (last == 0)
            {
                // Every coefficient within rounding of nought: tangent at the resolution (decision 89606)
                walk.Zero(g0, g1);
                return;
            }

            int s0 = p.SignOf(0, depth), s1 = p.SignOf(n, depth);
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

                walk.Root(g0, g1, g0 + ((g1 - g0) * (lo + hi) / 2), s0);
                return;
            }

            if (depth >= 50)
            {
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
