// Kerf: where an edge meets a face, every place within the tolerance, certified (not a port of an OCCT file; decisions
// 3223 to 3228).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using System.Runtime.CompilerServices;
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
/// The places where an edge's curve comes within a tolerance T of a trimmed face (decision 3223). The reported set R of
/// curve parameters holds every one within T and none beyond 1.1T (an edge's own larger tolerance aside, by choice). It is
/// built from certified sets, the owner's 10% slack split between them (decision 3225):
/// R_S, within T of the surface and none beyond 1.03T; R_K, within 1.06T of an edge or vertex of the face and none beyond
/// 1.1T; and R = R_K ∪ the pieces J of R_S \ R_K that are in the face, each told by one call of the point classifier, at
/// tolerance 1.035T, anywhere in J (decision 3226).
/// </summary>
internal static class EdgeFaceIntersector
{
    private const double SurfaceUpper = 1.03, TubeLower = 0.06, TubeUpper = 0.1, ClassifierLevel = 1.035;

    // The point classifier's count (decision 3340): units a call, and its steps (edges, vertices, polygons and tree nodes
    // looked at) a unit
    private const int ClassifierCallUnits = 4, ClassifierStepsPerUnit = 8;

    /// <summary>The most work a call does by default, however many pieces (review 1's M5): a few seconds at most.</summary>
    internal const long WorkCap = 2_000_000;

    /// <summary>The default work's base for a freeform face (decision 3230), in place of 20,000.</summary>
    internal const long FreeformBase = 200_000;

    /// <summary>
    /// How far beyond T doubles decide (review 2's S2, measured on squares, lines and circles at T = 1e-6 and 1e-7): with
    /// coordinates up to 1.5e13 T every case decided and past 3.9e13 T four in five reached the depth limit (the
    /// coordinates' rounding, about 0.005 T there, against the 0.03 T slack with the bounds' own factors); with an edge or
    /// the curve up to 5e11 T long every case decided, and past 3e12 T none did (the rounding of a piece's polynomials,
    /// in proportion to its whole length). Guidance, not a refusal: a call past either still runs, as many there decide;
    /// where one reaches the depth limit its message names the cause and the tolerance within the envelope.
    /// </summary>
    internal const double EnvelopeCoordinates = 1.5e13, EnvelopeSize = 5e11;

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
    /// review 1's M2), its own tolerance, whether it is a seam, its pieces and their box.</summary>
    private sealed record Boundary(Curve3D Curve, double First, double Last, double Own, bool Seam, List<Piece> Pieces, (Vec Min, Vec Max) Box);

    /// <summary>A face's vertex: where it is, its own tolerance, and whether it is on an edge that bounds the face.</summary>
    private readonly record struct Corner(Vec At, double Own, bool Bounds);

    /// <summary>
    /// What the intersection reads of a face whatever the curve and the tolerance: its edges and their pieces, its vertices,
    /// its box and its orientation against its surface's signed distance; kept with a frozen face (review 2's cost item 3),
    /// and the work its reading took counted again on every call, so a call's work doesn't depend on what was kept.
    /// </summary>
    private sealed class FaceData
    {
        private int _orientation;

        internal required List<Boundary> Boundaries { get; init; }

        internal required List<Corner> Corners { get; init; }

        /// <summary>The face's box where known to hold it (not measured from a mesh), else null.</summary>
        internal required (Vec Min, Vec Max)? Box { get; init; }

        /// <summary>The work units the reading took.</summary>
        internal required long Units { get; init; }

        /// <summary>The work units of one call of the exact distance (<c>BRepExtrema</c>, which reads every edge of the
        /// face): in proportion to the face's edges, as its time is, a third of a unit an edge (review 2's S1: 0.4 to 0.9 µs
        /// an edge on a plate of 100 to 40,000 holes). The point classifier counts its own work instead (decision 3340,
        /// <see cref="Context.IsOn"/>).</summary>
        internal int DistanceUnits => 4 + (Boundaries.Count / 3);

        /// <summary>The freeform surface of the face (or why there is none), once made (decision 3230).</summary>
        internal (FreeformSurface? Surface, string? Why)? Freeform { get; set; }

        /// <summary>+1 or −1 once known (the face taken forward), 0 before.</summary>
        internal int Orientation
        {
            get => Volatile.Read(ref _orientation);
            set => Volatile.Write(ref _orientation, value);
        }
    }

    // The faces' data, kept with their frozen TShapes, up to four placements each (as the point classifier keeps its own)
    private static readonly ConditionalWeakTable<TShape, List<(Face Face, FaceData Data)>> KeptFaces = new();

    private const int PlacementsKept = 4;

    // The face's data: kept, or read now (and kept where the face is frozen, outside a working overlay, and no fit past its
    // tolerance was made in the reading); null with why where the face has an edge the intersection can't take
    private static (FaceData? Data, string? Why) DataOf(Face face, Work work)
    {
        TShape? frozen = face.TShape() is { IsFrozen: true } t && WorkingOverlay.Current is null ? t : null;
        if (frozen is not null && KeptFaces.TryGetValue(frozen, out var kept))
        {
            lock (kept)
            {
                foreach (var (f, data) in kept)
                {
                    if (f.IsSame(face))
                    {
                        work.Spend(-1, (int)Math.Min(int.MaxValue, data.Units));
                        return (data, null);
                    }
                }
            }
        }

        (FaceData? Data, string? Why) made;
        bool keep;
        using (InexactFits.Scope fits = InexactFits.Watch())
        {
            made = Read(face, work);
            keep = fits.Recorded.Count == 0;
        }

        if (frozen is not null && keep && made.Data is { } fresh)
        {
            var list = KeptFaces.GetValue(frozen, static _ => []);
            lock (list)
            {
                if (!list.Any(x => x.Face.IsSame(face)))
                {
                    if (list.Count >= PlacementsKept)
                    {
                        list.RemoveAt(0);
                    }

                    list.Add((face, fresh));
                }
            }
        }

        return made;
    }

    // Reads the face: every edge, none skipped (a skipped edge breaks the cut lemma, review 1's M2), each once, and every
    // vertex once, by sets (review 2's S1: the lists were searched for each, quadratic in the edges), each step counted
    private static (FaceData? Data, string? Why) Read(Face face, Work work)
    {
        long before = work.Used;
        var boundaries = new List<Boundary>();
        var boundaryVertices = new HashSet<Shape>(ShapeHasher.Instance);
        var seenEdges = new HashSet<Shape>(ShapeHasher.Instance);
        for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
        {
            work.Spend(-1);
            Edge e = ShapeCasts.Edge(exp.Current());
            if (Tool.Degenerated(e) || e.Orientation == Orientation.External || !seenEdges.Add(e))
            {
                continue;
            }

            var (c3, e0, e1, why) = CurveOf(e, face);
            if (c3 is null)
            {
                return (null, why!);
            }

            if (CurvePieces.Of(c3, e0, e1) is not { Count: > 0 } edgePieces)
            {
                return (null, $"The face has an edge whose curve is of a kind ({Kind(c3)}) the intersection can't yet certify.");
            }

            work.Spend(-1, edgePieces.Count);
            bool seam = Tool.IsClosed(e, face);
            boundaries.Add(new Boundary(c3, e0, e1, Tool.Tolerance(e), seam, edgePieces, BoxOf(edgePieces)));
            if (!seam)
            {
                for (var v = new Explorer(e, ShapeKind.Vertex); v.More(); v.Next())
                {
                    work.Spend(-1);
                    boundaryVertices.Add(v.Current());
                }
            }
        }

        var corners = new List<Corner>();
        var seenVertices = new HashSet<Shape>(ShapeHasher.Instance);
        for (var exp = new Explorer(face, ShapeKind.Vertex); exp.More(); exp.Next())
        {
            work.Spend(-1);
            if (seenVertices.Add(exp.Current()))
            {
                Vertex vertex = ShapeCasts.Vertex(exp.Current());
                corners.Add(new Corner(Vec.Of(Tool.Pnt(vertex)), Tool.Tolerance(vertex), boundaryVertices.Contains(vertex)));
            }
        }

        return (new FaceData { Boundaries = boundaries, Corners = corners, Box = BoxOf(face), Units = work.Used - before }, null);
    }

    private static (Vec Min, Vec Max) BoxOf(List<Piece> pieces)
    {
        Vec min = pieces[0].Box().Min, max = pieces[0].Box().Max;
        foreach (Piece p in pieces)
        {
            var (a, b) = p.Box();
            min = Vec.Min(min, a);
            max = Vec.Max(max, b);
        }

        return (min, max);
    }

    internal static Result<ImmutableArray<EdgeFaceMeeting>> Run(Edge edge, Face face, MeetingOptions options, double tol)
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

        // Reading the face is counted too, under the caller's limit (or the cap) until the call's own is known
        var work = new Work(options.WorkLimit ?? WorkCap, BandDriver.MaxDepthFor(1, tol));
        try
        {
            var (data, why) = DataOf(face, work);
            if (data is null)
            {
                return Unsupported(why!, edge, face);
            }

            return Settle(edge, face, options, tol, countEdgeTolerances, stretch, curve, pieces, surface, data, work);
        }
        catch (WorkExhausted stop)
        {
            double where = ParameterAt(pieces, Math.Max(0, stop.Where));
            // On a freeform face within the envelope, the depth limit is the surface's shape, not the doubles (review 4's S1
            // and S3: a fold or a pole was blamed on double precision)
            string why = stop.Depth && work.Freeform && Needed(work, tol) is null
                ? string.Create(CultureInfo.InvariantCulture, $"The intersection reached its depth limit ({work.MaxDepth} steps of halving or clipping) near the edge curve's parameter {where:R} on a freeform face: the places within the tolerance there couldn't be separated, where the surface may turn back on itself, come to a point or lie along the curve within about the tolerance{BesideEdges(work, tol)} (coordinates up to {work.Coordinates / tol:G2} T, within what doubles decide)")
                : stop.Depth
                ? string.Create(CultureInfo.InvariantCulture, $"The intersection reached its depth limit ({work.MaxDepth} steps of halving or clipping) near the edge curve's parameter {where:R}: the places within the tolerance there can't be told apart in double precision{Cause(work, tol)}")
                : stop.Where < 0
                    ? string.Create(CultureInfo.InvariantCulture, $"The intersection reached its work limit ({work.Limit}) while reading the face's edges and vertices; raising MeetingOptions.WorkLimit may let it answer")
                    : string.Create(CultureInfo.InvariantCulture, $"The intersection reached its work limit ({work.Limit}) near the edge curve's parameter {where:R} before every place within the tolerance was settled; raising MeetingOptions.WorkLimit may let it answer");
            Diagnostic failure = Diagnostic.Error(MeasurementDiagnostics.IntersectionUnsettled, why + ".").WithShapes(edge, face);
            if (stop.Depth && Needed(work, tol) is double needed)
            {
                failure = failure.WithValue("tolerance", tol).WithValue("needed", needed);
            }

            return Result<ImmutableArray<EdgeFaceMeeting>>.Failure(stop.Where < 0 ? failure : failure.WithValue("parameter", where));
        }
    }

    private static Result<ImmutableArray<EdgeFaceMeeting>> Settle(Edge edge, Face face, MeetingOptions options, double tol, bool countEdgeTolerances, double stretch,
        Curve3D curve, List<Piece> pieces, Surface surface, FaceData data, Work work)
    {
        List<Boundary> boundaries = data.Boundaries;
        var (band, why2) = SurfaceBandOf(surface, face, tol, boundaries);
        FreeformSurface? free = null;
        if (band is null && why2 is null)
        {
            // A freeform face (decision 3230): its surface over the face's parameter box, kept with the face's data
            data.Freeform ??= FreeformSurface.Of(surface, face);
            (free, why2) = data.Freeform.Value;
        }

        if (band is null && free is null)
        {
            return Unsupported(why2!, edge, face);
        }

        double scale = pieces.Max(p => p.Scale);
        foreach (Boundary b in boundaries)
        {
            scale = Math.Max(scale, b.Pieces.Max(p => p.Scale));
        }

        int patches = free?.Patches.Count ?? 0;
        // A freeform face's steps are counted at what they cost (decision 3230), and its searches need more of them than an
        // elementary face's polynomials: its own base, about a quarter of a second
        long limit = options.WorkLimit ?? Math.Min(WorkCap, (free is null ? 20_000 : FreeformBase) + (200L * (pieces.Count + boundaries.Count + data.Corners.Count + patches)));
        work.Bound(limit, BandDriver.MaxDepthFor(free is null ? scale : Math.Max(scale, free.Size), tol), -1);
        work.Spend(-1, patches);
        work.Freeform = free is not null;
        FreeformBand? freeBand = free is null ? null : new FreeformBand(free, tol, SurfaceUpper * tol, work);
        ISurfaceSide side = band is not null ? band : freeBand!;

        // The tubes of the face's edges and vertices: the cut set R_K (and, with strict tolerances, the classifier's own
        // reach about an edge whose tolerance is larger, which is cut out too and can't be decided, review 1's S5); each runs
        // only over the pieces whose boxes meet its own (review 2's S1)
        var tree = new PieceTree(pieces);
        var tubes = new List<Tube>();
        var reach = new List<Func<IReadOnlyList<Piece>, Work, Intervals>>();
        double reachOfFace = 0;
        // A tube whose box meets no piece of the curve holds nothing, and isn't made (review 2's S1: on a face of 40,000
        // holes, making them all took 90 ms a call); the pieces that meet are what the rounding is judged by (S2)
        double coordinates = 0, size = 0;
        foreach (Piece p in pieces)
        {
            coordinates = Math.Max(coordinates, Largest(p.Box()));
            size = Math.Max(size, p.Scale);
        }

        foreach (Boundary b in boundaries)
        {
            double radius = countEdgeTolerances ? Math.Max(tol, b.Own) : tol;
            reachOfFace = Math.Max(reachOfFace, radius + (TubeUpper * tol));
            double upper = Math.Max(radius, b.Own) + (TubeUpper * tol);
            if (tree.Meeting(Padded(b.Box, upper), work) is not { Count: > 0 } near)
            {
                continue;
            }

            coordinates = Math.Max(coordinates, Largest(b.Box));
            size = Math.Max(size, b.Pieces.Max(p => p.Scale));
            work.EdgeOwn = Math.Max(work.EdgeOwn, b.Own);
            tubes.Add(TubeOf(b, radius + (TubeLower * tol), radius + (TubeUpper * tol), work, !b.Seam, b.Own, near));
            if (!countEdgeTolerances && b.Own > tol)
            {
                reach.Add(TubeOf(b, b.Own, b.Own + (TubeUpper * tol), work, false, b.Own, near).Run);
            }
        }

        foreach (Corner corner in data.Corners)
        {
            double radius = countEdgeTolerances ? Math.Max(tol, corner.Own) : tol;
            reachOfFace = Math.Max(reachOfFace, radius + (TubeUpper * tol));
            double upper = Math.Max(radius, corner.Own) + (TubeUpper * tol);
            if (tree.Meeting(Padded((corner.At, corner.At), upper), work) is not { Count: > 0 } near)
            {
                continue;
            }

            work.EdgeOwn = Math.Max(work.EdgeOwn, corner.Own);

            var ball = new BallBand(radius + (TubeLower * tol), radius + (TubeUpper * tol), corner.At);
            tubes.Add(new Tube(BallRun(ball, corner.At, near), new PolynomialTube(ball), corner.Bounds, corner.Own));
            if (!countEdgeTolerances && corner.Own > tol)
            {
                reach.Add(BallRun(new BallBand(corner.Own, corner.Own + (TubeUpper * tol), corner.At), corner.At, near));
            }
        }

        (work.Coordinates, work.Size) = (coordinates, size);

        (Vec Min, Vec Max)? faceReach = FaceReach(data.Box, Math.Max(reachOfFace, SurfaceUpper * tol));
        Intervals surfaceSet = band is not null ? BandDriver.Run(band, pieces, work, faceReach) : BandDriver.Run(freeBand!, pieces, work, faceReach);
        foreach (Tube t in tubes)
        {
            t.Set = t.Run(pieces, work);
        }

        Intervals tubeSet = Intervals.Union(tubes.Select(t => t.Set));
        Intervals boundarySet = Intervals.Union(tubes.Where(t => t.Bounds).Select(t => t.Set));
        Intervals reachSet = Intervals.Union(reach.Select(r => r(pieces, work)));
        // Only the tubes that hold something, indexed by the parts they hold (review 2's S1)
        List<Tube> holding = [.. tubes.Where(t => t.Set.Count > 0)];
        var context = new Context(curve, pieces, side, holding, new TubeIndex([.. holding.Select(t => t.Set)], work), face, data, tol, work);

        // Strictly: near the surface within an edge's own larger tolerance, the classifier answers by that tolerance
        if (surfaceSet.Intersect(reachSet).Minus(tubeSet).List is [var (ra, rb), ..])
        {
            return Undecided(context.PointAt((ra + rb) / 2), edge, face);
        }

        // Each piece J of R_S outside the tubes is wholly in the face or wholly out (the cut lemma, decision 3226); on a
        // trimmed freeform face, where the surface near it is certainly one sheet (decision 3230)
        var inside = new Intervals();
        foreach (var (a, b) in surfaceSet.Minus(tubeSet).Minus(reachSet).List)
        {
            if (freeBand is { Natural: false } && Sheet(freeBand, pieces, a, b, tol, work) is double at)
            {
                return Undecided(context.PointAt(at), edge, face, sheet: true);
            }

            if (freeBand is { Natural: false })
            {
                // One sheet throughout: the sign walk's premise there too (decision 3230)
                context.Proven.Append(a, b);
            }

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
        var meetings = context.Meetings(reported, inside, boundarySet, stretch);
        // A side read from a part of the surface not shown to be one sheet would be a guess (review 5's M3): undecided
        return context.UnreadSide is double unread ? Undecided(context.PointAt(unread), edge, face, sheet: true) : meetings;
    }

    private static double Largest((Vec Min, Vec Max) box) =>
        Math.Max(Math.Max(Math.Max(Math.Abs(box.Min.X), Math.Abs(box.Max.X)), Math.Max(Math.Abs(box.Min.Y), Math.Abs(box.Max.Y))),
            Math.Max(Math.Abs(box.Min.Z), Math.Abs(box.Max.Z)));

    // The cause of a depth limit (review 2's S2: the message said only that the places couldn't be told apart): the
    // coordinates' size and the longest piece against the tolerance, and which of them is past the measured envelope
    private static string Cause(Work work, double tol)
    {
        double c = work.Coordinates / tol, n = work.Size / tol;
        string ratios = string.Create(CultureInfo.InvariantCulture, $"coordinates up to {c:G2} T and pieces up to {n:G2} T long, where doubles decide every case measured below {EnvelopeCoordinates:G2} T and {EnvelopeSize:G2} T");
        if (Needed(work, tol) is not double needed)
        {
            return " (" + ratios + ")";
        }

        return c / EnvelopeCoordinates >= n / EnvelopeSize
            ? string.Create(CultureInfo.InvariantCulture, $": the tolerance {tol:G3} is too fine for coordinates of size {work.Coordinates:G3} ({ratios}; T ≥ {needed:G2} is within, or the shapes moved nearer the origin)")
            : string.Create(CultureInfo.InvariantCulture, $": the tolerance {tol:G3} is too fine for an edge or curve {work.Size:G3} long ({ratios}; T ≥ {needed:G2} is within, or the long edge split)");
    }

    // Where the face's edges near the curve carry their own tolerance larger than T, the curve may lie along one within its
    // tube (review 5's N2: a run in a flat face beside its border was blamed on the surface's shape)
    private static string BesideEdges(Work work, double tol) => work.EdgeOwn > tol
        ? string.Create(CultureInfo.InvariantCulture, $", or run beside one of the face's edges within its own tolerance ({work.EdgeOwn:G3}, larger than the tolerance {tol:G3})")
        : "";

    // The least tolerance within the measured envelope, where the call is past it; null within
    private static double? Needed(Work work, double tol)
    {
        double needed = Math.Max(work.Coordinates / EnvelopeCoordinates, work.Size / EnvelopeSize);
        return needed > tol ? needed : null;
    }

    private static Result<ImmutableArray<EdgeFaceMeeting>> Undecided(Vec p, Edge edge, Face face, bool sheet = false) =>
        Result<ImmutableArray<EdgeFaceMeeting>>.Failure(Diagnostic.Error(MeasurementDiagnostics.IntersectionUndecided, sheet
                ? string.Create(CultureInfo.InvariantCulture,
                    $"The edge runs within the tolerance of the face's surface near {Kerf.Construction.LocalFrame.Said(new Point3D(p.X, p.Y, p.Z), "R")}, where the surface within about the tolerance of it couldn't be shown to be one sheet (it may fold back, crease or come to a point there, or curve too tightly beside its trimmed boundary for the check), so whether the face itself is there couldn't be decided.")
                : string.Create(CultureInfo.InvariantCulture,
                    $"The edge runs within the tolerance of the face's surface near {Kerf.Construction.LocalFrame.Said(new Point3D(p.X, p.Y, p.Z), "R")}, and whether the face itself is there couldn't be decided."))
            .WithShapes(edge, face));

    // Where, in the run [a, b] of R_S outside the tubes, the freeform surface within 1.06T of the curve can't be told one
    // sheet (decision 3230); null where it is throughout
    private static double? Sheet(FreeformBand band, List<Piece> pieces, double a, double b, double tol, Work work)
    {
        for (int i = Math.Clamp((int)Math.Floor(a), 0, pieces.Count - 1); i < pieces.Count && i < b; i++)
        {
            double lo = Math.Max(a - i, 0), hi = Math.Min(b - i, 1);
            if (hi <= lo)
            {
                continue;
            }

            work.At = i + lo;
            if (!band.Connected(pieces[i].Restricted(lo, hi), (1 + TubeLower) * tol, 0))
            {
                return i + ((lo + hi) / 2);
            }
        }

        return null;
    }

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
    private static Func<IReadOnlyList<Piece>, Work, Intervals> BallRun(BallBand ball, Vec at, List<int> near)
    {
        (Vec, Vec) box = Padded((at, at), ball.Upper);
        return (p, w) => BandDriver.Run(ball, p, w, box, near);
    }

    private static (Vec Min, Vec Max) Padded((Vec Min, Vec Max) box, double by)
    {
        var pad = new Vec(by, by, by);
        return (box.Min - pad, box.Max + pad);
    }

    // The face's box, where it is known to hold the face (not unknown, nor measured from a mesh, which holds it only to
    // within its tolerance), read through the one Bounds (decision 3036)
    private static (Vec Min, Vec Max)? BoxOf(Face face)
    {
        Result<BoundingBox> box = face.Bounds(optimal: false);
        if (!box.IsSuccess || box.Value.IsEmpty || box.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.BoxMeasured))
        {
            return null;
        }

        return (Vec.Of(box.Value.Minimum), Vec.Of(box.Value.Maximum));
    }

    // The face's box widened by the furthest reach of anything reported (no point beyond it is within that of the face)
    private static (Vec Min, Vec Max)? FaceReach((Vec Min, Vec Max)? box, double widen)
    {
        if (box is not var (min, max))
        {
            return null;
        }

        double pad = (widen * 1.01) + (16 * Bernstein.Unit * (min.Size + max.Size));
        if (!double.IsFinite(pad))
        {
            return null;
        }

        var d = new Vec(pad, pad, pad);
        return (min - d, max + d);
    }

    // A tube about an edge's curve: exact polynomials for segments and arcs, hull pairs for the rest; each with its box, and
    // run only over the curve's pieces that meet it (<paramref name="near"/>: those within reach of the largest)
    private static Tube TubeOf(Boundary edge, double lower, double upper, Work work, bool bounds, double own, List<int> near)
    {
        var (curve, first, last) = (edge.Curve, edge.First, edge.Last);
        Curve3D basis = curve;
        while (basis is TrimmedCurve3D t)
        {
            basis = t.BasisCurve;
        }

        (Vec, Vec) box = Padded(edge.Box, upper);
        if (basis is LineCurve3D)
        {
            var segment = new SegmentBand(lower, upper, Vec.Of(curve.Evaluate(first)), Vec.Of(curve.Evaluate(last)));
            return new Tube((p, w) => BandDriver.Run(segment, p, w, box, near), new PolynomialTube(segment), bounds, own);
        }

        if (basis is CircleCurve3D circle && upper < circle.Radius && last > first)
        {
            var arc = new ArcBand(lower, upper, LocalFrame.Of(circle.Frame), circle.Radius, first, Math.Min(last, first + (2 * Math.PI)));
            return new Tube((p, w) => BandDriver.Run(arc, p, w, box, near), new PolynomialTube(arc), bounds, own);
        }

        var band = new CurveTubeBand(lower, upper, edge.Pieces, work);
        return new Tube((p, w) => BandDriver.Run(band, p, w, band.Reach, near), new CurveTube(band), bounds, own);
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
            case BSplineSurface or BezierSurface or ExtrusionSurface or RevolutionSurface or OffsetSurface:
                // Freeform (decision 3230): neither band nor reason
                return (null, null);
            default:
                return (null, $"The face's surface is of a kind ({surface.GetType().Name}) the intersection can't yet certify.");
        }
    }

    /// <summary>What the meetings are made from, once the sets are known.</summary>
    private sealed class Context(Curve3D curve, List<Piece> pieces, ISurfaceSide band, List<Tube> tubes, TubeIndex index, Face face, FaceData data, double tol, Work work)
    {
        // Whether the point classifier's making has been counted in this call
        private bool _classifierCounted;

        // The point at g, from its piece (exact, and cheap however many spans the curve has)
        internal Vec PointAt(double g)
        {
            int i = Math.Clamp((int)Math.Floor(g), 0, pieces.Count - 1);
            return pieces[i].ExactAt(Math.Clamp(g - i, 0, 1));
        }

        /// <summary>Whether the piece J of the surface band is in the face: the point classifier at tolerance 1.035T at its
        /// deepest sampled points (any one decides; the next are tried only where one is undecided); null where none is decided.</summary>
        internal bool? Classify(double a, double b)
        {
            var samples = Enumerable.Range(0, 9).Select(k => a + ((b - a) * (k + 0.5) / 9))
                .Select(g => (G: g, D: band.Distance(PointAt(g)))).OrderBy(x => x.D).Take(3).ToList();
            foreach (var (g, _) in samples)
            {
                bool? on = IsOn(g, PointAt(g), ClassifierLevel * tol);
                if (on is not null)
                {
                    return on;
                }
            }

            return null;
        }

        // The nearest edge's or vertex's distance, of those whose tube holds g: only those, by the index, each counted
        // (review 2's S1)
        private double TubeDistance(double g, Vec p, out bool withinOwn)
        {
            double d = double.PositiveInfinity;
            withinOwn = false;
            foreach (int k in index.Holding(g))
            {
                work.Spend(g);
                double dt = tubes[k].Distance.Distance(p);
                d = Math.Min(d, dt);
                withinOwn |= dt <= tubes[k].Own;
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
                work.Spend(g, data.DistanceUnits + 12);
                return ExactDistance(p) ?? (double.IsPositiveInfinity(de) ? double.PositiveInfinity : de);
            }

            if (ds < de)
            {
                if (IsOn(g, p, ds + (0.01 * tol)) == true)
                {
                    return ds;
                }
            }

            return double.IsPositiveInfinity(de) ? ds : de;
        }

        /// <summary>The point classifier at the point with the tolerance, counted by what it did (decision 3340): a few
        /// units up front, then a unit for every <see cref="ClassifierStepsPerUnit"/> edges, vertices, polygon points and
        /// tree nodes it reports looking at. Its trees make that a few dozen inside a face of 40,000 holes, so a call's
        /// count follows its time; one that reads the whole face (its fallbacks) counts every edge and vertex, and a test
        /// against a wire of many edges each point of its polygon (review 1's S1). The first call in a call of
        /// FindMeetings also counts the classifier's making, a unit an edge and vertex, whether it was made now or kept,
        /// so a call's work doesn't depend on what was kept (decision 3227). A call is one bounded step (no more than a
        /// reading of the face), so counting after it overruns the limit by one call at most.</summary>
        internal bool? IsOn(double g, Vec p, double tolerance)
        {
            if (!_classifierCounted)
            {
                _classifierCounted = true;
                work.Spend(g, data.Boundaries.Count + data.Corners.Count);
            }

            work.Spend(g, ClassifierCallUnits);
            bool? on = LooseFaces.IsOn(face, p.Point, tolerance, out long steps);
            work.Spend(g, (int)Math.Min(int.MaxValue, (steps + ClassifierStepsPerUnit - 1) / ClassifierStepsPerUnit));
            return on;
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
            int result = data.Orientation;
            if (result == 0)
            {
                result = Forward();
                data.Orientation = result;
            }

            return face.Orientation == Kerf.Topology.Orientation.Reversed ? -result : result;
        }

        // The orientation of the face taken forward (kept with the face's data)
        private int Forward()
        {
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
                double above = band.Signed(p + n), below = band.Signed(p - n);
                if (double.IsNaN(above) || double.IsNaN(below))
                {
                    continue;
                }

                result = above >= below ? 1 : -1;
                break;
            }

            return result;
        }

        private FaceSide SideOf(int sign) => sign == 0 ? FaceSide.Unknown : sign * Orientation() > 0 ? FaceSide.Front : FaceSide.Back;

        // The certain sign of the signed distance at g (0 within rounding of the coordinates: the point's own, a few units)
        private int SignAt(double g)
        {
            Vec p = PointAt(g);
            double v = band.Signed(p), e = 8 * Bernstein.Unit * p.Size;
            if (double.IsNaN(v))
            {
                // A side that can't be read (a foot at a fold's tip, review 5's M3): the call is undecided there
                UnreadSide ??= g;
                return 0;
            }

            return v > e ? 1 : v < -e ? -1 : 0;
        }

        /// <summary>Where a side was asked for and couldn't be read (the surface not shown to be one sheet there, or a change of
        /// sign with no nought beside it); the meetings are then undecided.</summary>
        internal double? UnreadSide { get; private set; }

        /// <summary>The runs where the freeform surface within about the tolerance of the curve has been shown to be one sheet
        /// (the cut lemma's check on a trimmed face): the sign walk needn't show it again there.</summary>
        internal Intervals Proven { get; } = new();

        // Whether the freeform signed distance is shown continuous along a piece just judged monotone (review 7's M1: a natural
        // ramp lying over itself 1T to 2T apart, never checked, read its nearer turn, so the signed distance jumped between
        // turns without passing nought, and a judgement of the piece as monotone hid the jump: a line crossing one turn came
        // back a touch): within a run the cut lemma's check passed, or the cells the judgement compared one piece in the face's
        // parameters (FreeformBand.Joined; decision 3230) and their surface one sheet over a plane (FreeformBand.OneSheetNear;
        // decision 3583, review 8's M2: a ramp's whole turn near the piece is one piece in parameters, yet two sheets); where
        // not, the walk halves on
        private bool Continuous(FreeformBand free, double g0, double g1) => Proven.Covers(g0, g1) || free.JudgedJoined();

        // A freeform piece read by its ends' signs alone (past the walk's bound, or at the depth limit): their parity is the
        // crossings' only where the signed distance is continuous along it, so one longer than the rounding is read so only where
        // that is shown (as Continuous), halved up to a few times where not (a long piece reaches a sheet its halves don't: a
        // line lying along one sheet of a fold, the other some hundred T off, was refused in review 5's tip2), else the call is
        // undecided (review 7's M1: a jump between two sheets within it flips the parity, and a bracket longer than the sheets'
        // gap holds its ends within reach of nought, so Real can't tell it). Ends both within rounding of nought are held to it
        // too (review 8's M1: skipped wherever both ends read nought, a polyline up from one turn of a ramp to the point of the
        // turn above hid the jump between them half way up, as the nought span carried the parity across it: one crossing
        // came back a touch, two one crossing; review 9's N2: an exemption where the whole piece was shown within 64 units of
        // the surface changed no answer in any case tried, so it was dropped)
        private void Read(FreeformBand free, Piece piece, double g0, double g1, SignWalk walk, int halved = 0)
        {
            Vec p0 = PointAt(g0), p1 = PointAt(g1);
            if (UnreadSide is null && (p1 - p0).Length > 64 * Bernstein.Unit * (p0.Size + p1.Size) && !Proven.Covers(g0, g1))
            {
                work.Spend(g0);
                work.At = g0;
                if (!free.NearJoined(piece, band.Distance(PointAt((g0 + g1) / 2))))
                {
                    if (halved < ReadHalvings)
                    {
                        double gm = (g0 + g1) / 2;
                        Read(free, piece.Restricted(0, 0.5), g0, gm, walk, halved + 1);
                        Read(free, piece.Restricted(0.5, 1), gm, g1, walk, halved + 1);
                        return;
                    }

                    UnreadSide ??= g0;
                }
            }

            Ends(g0, g1, walk);
        }

        // The most times a piece read by its ends is halved to show its signed distance continuous
        private const int ReadHalvings = 6;

        // Whether a change of sign of the freeform signed distance has a nought beside it: each end of its bracket no further
        // from the surface than the bracket's chord, or, where it has none, the place itself within rounding of it (review 7's
        // M1 and S2: a jump between two sheets, read as a change of sign, made the parity of the crossings wrong and let the
        // bracket's reach stand for a distance that wasn't there); on another surface the signed distance is continuous
        private bool Real((double G, int After, double Lo, double Hi) cut)
        {
            if (band is not FreeformBand)
            {
                return true;
            }

            if (double.IsNaN(cut.Lo))
            {
                Vec p = PointAt(Unlapped(cut.G));
                return Math.Abs(band.Signed(p)) <= 64 * Bernstein.Unit * p.Size;
            }

            Vec lo = PointAt(Unlapped(cut.Lo)), hi = PointAt(Unlapped(cut.Hi));
            double reach = (hi - lo).Length + (64 * Bernstein.Unit * (lo.Size + hi.Size));
            return Math.Abs(band.Signed(lo)) <= reach && Math.Abs(band.Signed(hi)) <= reach;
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

                // Across a closed edge's seam the walk goes on past the curve's end (decision 3653): the places it notes in
                // the second segment are a lap on, so a middle taken between two of them lies between them, not half-way round
                var walk = new SignWalk();
                foreach (var (x0, x1) in segments)
                {
                    walk.Lap = x0 < a ? pieces.Count : 0;
                    Walk(x0, x1, walk);
                }

                foreach (var cut in walk.Crossings)
                {
                    if (!Real(cut))
                    {
                        // A change of sign with no nought beside it: a jump between two sheets (decision 3230), undecided
                        UnreadSide ??= Unlapped(cut.G);
                        break;
                    }
                }

                if (walk.Unresolved && walk.First != 0 && walk.Last != 0 && walk.First != walk.Last)
                {
                    // Certain end signs that differ: an odd number of crossings, reported as one, on the side it goes to
                    // (review 2's M1); never "may be two"
                    var (gn, nearest) = NearestAt(segments, inside);
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Crossing, start, end, nearest, SideOf(walk.Last), Crossing(flags, nearest, gn, boundarySet)));
                    continue;
                }

                if (walk.Unresolved)
                {
                    MeetingEnd nearest = Nearest(segments, inside);
                    flags |= MeetingFlags.MayBeTwoCrossings;
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Touch, start, end, nearest, SideOf(walk.First), Near(flags, nearest)));
                    warnings.Add(Diagnostic.Warning(MeasurementDiagnostics.IntersectionMayBeTwo, string.Create(CultureInfo.InvariantCulture,
                        $"The edge touches the face at {Kerf.Construction.LocalFrame.Said(nearest.Point, "R")}, and whether it crosses it twice there can't be told below the coordinates' resolution.")));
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
                    MeetingEnd point = Crossed(cuts[k], inside, reported, boundarySet);
                    MeetingEnd s0 = k == 0 ? start : End(Unlapped(from), inside), s1 = k == cuts.Count - 1 ? end : End(Unlapped(to), inside);
                    meetings.Add(new EdgeFaceMeeting(MeetingKind.Crossing, s0, s1, point, SideOf(cuts[k].After), Crossing(flags, point, Unlapped(cuts[k].G), boundarySet)));
                }
            }

            return Result<ImmutableArray<EdgeFaceMeeting>>.Success(meetings.ToImmutable(), warnings.ToImmutable());
        }

        // A place the sign walk noted, back on the curve: past its end is a lap on, across a closed edge's seam (decision 3653)
        private double Unlapped(double g) => g > pieces.Count ? g - pieces.Count : g;

        // A bracket the sign walk noted, in one part or, across the seam, in two
        private (double A, double B)[] Parts(double lo, double hi) =>
            lo <= pieces.Count && hi > pieces.Count ? [(lo, pieces.Count), (0, hi - pieces.Count)] : [(Unlapped(lo), Unlapped(hi))];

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

        // A crossing away from the face's bounding edges and vertices (in it, or by a seam or a pole, with the face round them)
        // meets the face, so it is never near the tolerance, whatever distance its foot found (review 6's S1: a foot stalled
        // at a pole read 1.6 to 3T at such a crossing, and flagged it); one by a bounding edge or vertex may lie beside the face
        // within that one's own larger tolerance, and is as far as it
        private MeetingFlags Crossing(MeetingFlags flags, MeetingEnd point, double g, Intervals boundarySet) => boundarySet.Contains(g) ? Near(flags, point) : flags;

        // A crossing's point: its distance the one found there, but no more than the reach of its bracket's ends, as the curve
        // meets the surface within the bracket (review 6's S1: a foot stalled at a pole gave 1.6 to 3T at a crossing, beyond
        // the reported set's 1.1T)
        private MeetingEnd Crossed((double G, int After, double Lo, double Hi) cut, Intervals inside, Intervals reported, Intervals boundarySet)
        {
            MeetingEnd point = End(Unlapped(cut.G), inside);
            // Only where the face holds the bracket, away from its bounding edges and vertices: beside them the face may end; and
            // only where the bracket holds a nought (review 7's S2: a jump between sheets has none)
            if (point.Distance == 0 || double.IsNaN(cut.Lo) || !Parts(cut.Lo, cut.Hi).All(x => reported.Covers(x.A, x.B)) || Parts(cut.Lo, cut.Hi).Any(x => boundarySet.Overlaps(x.A, x.B)) ||
                !Real(cut))
            {
                return point;
            }

            Vec p = PointAt(Unlapped(cut.G));
            double reach = Math.Max((PointAt(Unlapped(cut.Lo)) - p).Length, (PointAt(Unlapped(cut.Hi)) - p).Length);
            // The bracket's chord stands for its arc where it is short beside the tolerance; a long one says nothing here
            reach += 64 * Bernstein.Unit * p.Size;
            return reach < point.Distance && reach <= tol ? point with { Distance = reach } : point;
        }

        // The nearest place found: by the distances known to be met (the surface's inside a run in the face, the nearest
        // edge's or vertex's in a tube), and by the lower bound (the surface's anywhere), each refined by golden section;
        // the one nearer by its distance as the sets know it
        private MeetingEnd Nearest(List<(double A, double B)> segments, Intervals inside) => NearestAt(segments, inside).Point;

        private (double G, MeetingEnd Point) NearestAt(List<(double A, double B)> segments, Intervals inside)
        {
            double g = Search(segments, x => Met(x, inside));
            MeetingEnd best = End(g, inside);
            if (best.Distance > 0)
            {
                double go = Search(segments, x => Proxy(x, inside));
                MeetingEnd other = End(go, inside);
                if (other.Distance < best.Distance)
                {
                    (g, best) = (go, other);
                }
            }

            return (g, best);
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

        /// <summary>The signs of the signed distance along a run, in order (decision 3228).</summary>
        private sealed class SignWalk
        {
            private (double A, double B)? _zero;

            /// <summary>Added to every place noted: the number of pieces once the walk has gone past a closed edge's seam, so
            /// the places only grow (decision 3653); 0 before.</summary>
            internal double Lap { get; set; }

            /// <summary>The crossings: where, the sign after, and the bracket holding the change of sign (NaN where none is
            /// known).</summary>
            internal List<(double G, int After, double Lo, double Hi)> Crossings { get; } = [];

            internal int First { get; private set; }

            internal int Last { get; private set; }

            internal bool Unresolved { get; set; }

            /// <summary>The pieces a freeform walk has judged (decision 3230: bounded, past it unresolved).</summary>
            internal int Judged { get; set; }

            /// <summary>A sub-interval of one certain sign.</summary>
            internal void Sign(int sign, double at)
            {
                if (Last != 0 && sign != Last)
                {
                    // Changed sign within rounding of nought: a crossing there
                    Crossings.Add(_zero is { } z ? ((z.A + z.B) / 2, sign, z.A, z.B) : (at + Lap, sign, double.NaN, double.NaN));
                }

                First = First == 0 ? sign : First;
                Last = sign;
                _zero = null;
            }

            /// <summary>One simple root at <paramref name="at"/> within [lo, hi] (from a), the sign before it
            /// <paramref name="before"/>.</summary>
            internal void Root(double a, double at, int before, double lo, double hi)
            {
                Sign(before, a);
                Crossings.Add((at + Lap, -before, lo + Lap, hi + Lap));
                Last = -before;
            }

            /// <summary>Within rounding of nought throughout [a, b].</summary>
            internal void Zero(double a, double b) => _zero = _zero is { } z ? (z.A, b + Lap) : (a + Lap, b + Lap);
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

        // The signed polynomial is made again from each halved piece's own poles, as the bands are (decision 3224)
        private void Isolate(Piece piece, double g0, double g1, int depth, SignWalk walk)
        {
            if (band is FreeformBand free)
            {
                IsolateFree(free, piece, g0, g1, depth, walk);
                return;
            }

            if (piece.Approx > 0)
            {
                IsolateApproximation((SurfaceBand)band, piece, g0, g1, depth, walk);
                return;
            }

            work.Spend(g0);
            SignForm form = ((SurfaceBand)band).SignOf(piece);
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
                    // Every coefficient within rounding of nought: tangent at the resolution (decision 3228)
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

                    walk.Root(g0, g0 + ((g1 - g0) * (lo + hi) / 2), s0, g0 + ((g1 - g0) * lo), g0 + ((g1 - g0) * hi));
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
                        walk.Root(g0, (g0 + g1) / 2, sa, g0, g1);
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

        // The most pieces one run's freeform walk judges
        private const int FreeWalkLimit = 256;

        // Whether the piece is too short to halve further: its ends within the coordinates' rounding, or the depth limit
        private bool Resolved(double g0, double g1, int depth)
        {
            if (depth >= work.MaxDepth)
            {
                return true;
            }

            Vec p0 = PointAt(g0), p1 = PointAt(g1);
            return (p1 - p0).Length <= 64 * Bernstein.Unit * (p0.Size + p1.Size);
        }

        // At the resolution: certain end signs that differ are a crossing between, ends within rounding of nought a
        // tangency at the resolution, and certain ends alike can't tell a touch from two crossings
        private void Ends(double g0, double g1, SignWalk walk)
        {
            int sa = SignAt(g0), sb = SignAt(g1);
            if (sa != 0 && sb != 0 && sa != sb)
            {
                walk.Root(g0, (g0 + g1) / 2, sa, g0, g1);
            }
            else if (sa == 0 && sb == 0)
            {
                walk.Zero(g0, g1);
            }
            else if (sa == 0 || sb == 0)
            {
                walk.Zero(g0, g1);
                walk.Sign(sa != 0 ? sa : sb, g1);
            }
            else
            {
                // Alike ends hold an even count between: their sign is recorded, so the run's parity stays known (review 5's
                // M1: unrecorded, a pole's run of such pieces left the walk's last sign stale and a crossing read as a touch)
                walk.Sign(sa, g0);
                walk.Unresolved = true;
            }
        }

        // One sign throughout: the exact signed distance's at the middle (decision 3231)
        private void Apart(double g0, double g1, SignWalk walk)
        {
            int s = SignAt((g0 + g1) / 2);
            if (s == 0)
            {
                walk.Zero(g0, g1);
            }
            else
            {
                walk.Sign(s, g0);
            }
        }

        // A monotone signed distance: its ends' signs, and a crossing between found by halving on the exact values
        private void Monotone(double g0, double g1, SignWalk walk)
        {
            int sa = SignAt(g0), sb = SignAt(g1);
            if (sa != 0 && sb != 0 && sa != sb)
            {
                double lo = g0, hi = g1;
                for (int it = 0; it < 60 && hi - lo > 1e-15 * (1 + Math.Abs(lo)); it++)
                {
                    work.Glance(lo);
                    double m = (lo + hi) / 2;
                    double v = band.Signed(PointAt(m));
                    if (double.IsNaN(v))
                    {
                        UnreadSide ??= m;
                        break;
                    }

                    if (Math.Sign(v) == sa)
                    {
                        lo = m;
                    }
                    else
                    {
                        hi = m;
                    }
                }

                walk.Root(g0, (lo + hi) / 2, sa, lo, hi);
            }
            else if (sa == 0 && sb == 0)
            {
                walk.Zero(g0, g1);
            }
            else
            {
                walk.Sign(sa != 0 ? sa : sb, g0);
            }
        }

        // An offset curve's approximation against an elementary surface (decision 3231): one sign where the approximation
        // lies further from the surface than its bound, else halved (each half made closer) down to the resolution
        private void IsolateApproximation(SurfaceBand surface, Piece piece, double g0, double g1, int depth, SignWalk walk)
        {
            work.Spend(g0);
            if (surface.Beyond(piece, piece.Blur))
            {
                Apart(g0, g1, walk);
                return;
            }

            if (Resolved(g0, g1, depth))
            {
                Ends(g0, g1, walk);
                return;
            }

            double gm = (g0 + g1) / 2;
            IsolateApproximation(surface, piece.Restricted(0, 0.5), g0, gm, depth + 1, walk);
            IsolateApproximation(surface, piece.Restricted(0.5, 1), gm, g1, depth + 1, walk);
        }

        // A freeform surface (decision 3230): one sign where the piece is apart from the surface, monotone where its
        // tangents and the normals at its feet are transversal, else halved down to the resolution
        private void IsolateFree(FreeformBand free, Piece piece, double g0, double g1, int depth, SignWalk walk)
        {
            if (++walk.Judged > FreeWalkLimit)
            {
                // A curve lying along the surface, or a pole: past the limit each piece is read by its ends' signs alone,
                // as at the resolution (alike, it may cross twice: unresolved, warned)
                work.Spend(g0);
                Read(free, piece, g0, g1, walk);
                return;
            }

            work.Spend(g0);
            work.At = g0;
            double middle = band.Distance(PointAt((g0 + g1) / 2));
            switch (free.Judge(piece, middle))
            {
                case FreeformBand.Judged.Apart:
                    Apart(g0, g1, walk);
                    return;
                case FreeformBand.Judged.Monotone when Continuous(free, g0, g1):
                    Monotone(g0, g1, walk);
                    return;
            }

            if (Resolved(g0, g1, depth))
            {
                Read(free, piece, g0, g1, walk);
                return;
            }

            double gm = (g0 + g1) / 2;
            IsolateFree(free, piece.Restricted(0, 0.5), g0, gm, depth + 1, walk);
            IsolateFree(free, piece.Restricted(0.5, 1), gm, g1, depth + 1, walk);
        }
    }
}
