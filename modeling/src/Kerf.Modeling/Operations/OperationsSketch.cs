using System.Collections.Immutable;
using Kerf.Construction;

namespace Kerf.Modeling;

public static partial class Operations
{
    // ---- text ----

    // ---- full_round ----

    /// <summary>
    /// The face an edge was taken from, with the edge replaced by an arc of the circle that touches the edge and both its
    /// neighbours from inside the face: the end of the face rounded off (or, with <paramref name="invert"/>, hollowed out).
    /// The circle is exact (decision 2749): for lines and circular arcs it is found in closed form (for three lines, the
    /// incentre or an excentre of the triangle they make), for other curves by Newton's method, and it is checked against
    /// the edges before it is used. Each edge's inner side is the face's; where more than one circle touches all three
    /// within their extents, the largest is taken. The neighbours are cut back to where the circle touches them; one it
    /// touches within the modelling tolerance of its far end is replaced by the arc whole, the arc ending at that vertex.
    /// The face made is checked before it is given: valid, within the original (and, hollowed, outside the circle), the arc
    /// touching each cut-back neighbour. The parent's other faces are kept as they are.
    /// </summary>
    /// <param name="edge">The edge to replace, taken from a face or sketch.</param>
    /// <param name="parent">The shape the edge is an edge of, which is rebuilt.</param>
    /// <param name="invert">Make the arc concave instead of convex: the other way round the same circle.</param>
    /// <param name="voronoiPointCount">
    /// The number of points along each edge used to find the Voronoi vertices, build123d's estimate of the circle, which
    /// is used only as the start for Newton's method where an edge is neither a line nor a circular arc. The circle found
    /// doesn't depend on it.
    /// </param>
    /// <returns>
    /// The face rounded, or a failure, <see cref="ModelingDiagnostics.NoSolution"/>, where the geometry takes no full round,
    /// saying why: the edge hasn't a neighbour at each end; the face isn't flat; no circle touches the three from inside
    /// the face; the circle touches an edge's curve beyond the edge's end (a neighbour too short, or the neighbours opening
    /// away from each other, or a corner turning back; a curve's end it passes through at an angle doesn't count as
    /// touched); its arc crosses another edge of the face; it lies outside the face (or the hollow would be deeper than
    /// the face); the round would cut away a hole; or the face made fails its check. Where several circles fail, the
    /// reason given is the one of the circle that came nearest.
    /// </returns>
    /// <exception cref="ArgumentException">The edge wasn't taken from a shape.</exception>
    public static Result<Sketch> FullRound(Edge edge, Shape parent, bool invert = false, int voronoiPointCount = 100) =>
        Failures.Try(() => FullRoundOrThrow(edge, parent, invert, voronoiPointCount));

    private static Sketch FullRoundOrThrow(Edge edge, Shape parent, bool invert, int voronoiPointCount)
    {
        // Phase 5: in builder mode the result is combined with mode (replacing the builder's sketch by default)
        // Note: full_round could be enhanced to handle the case of a face composed of two edges.
        // The misuse check: an edge or parent that is empty throws
        _ = OneD.ConnectedEdges(edge, parent);

        // The face holding the edge, and the three edges as the face holds them, as their direction there tells which
        // side the face is on. The neighbours are the face's own: an edge of another face meeting at a corner isn't one
        var holding = parent.Faces().Select(f => (Face: f, Own: TopoUtil.FindSame(edge, f.Edges().Select(e => (Shape)e))))
            .Where(h => h.Own is not null).ToList();
        if (holding.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "A full round is made in a face, and this edge isn't on one of the shape's faces.", shapes: edge);
        if (holding.Count > 1)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A full round is made in one face, and this edge is shared by {holding.Count} of the shape's faces.", shapes: edge);
        Face? face = holding[0].Face;
        var middle = (Edge)holding[0].Own!.Value;
        var neighbours = OneD.ConnectedEdges(middle, face.Value).ToList();
        if (neighbours.Count != 2)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A full round replaces an edge between two neighbours in its face, and this one has {neighbours.Count}: the face needs 3 or more edges.",
                shapes: edge);

        FullRoundCircle.Found? found = null;
        try
        {
            var circle = FullRoundCircle.Find(face.Value, middle, neighbours[0], neighbours[1], invert, voronoiPointCount);
            found = circle;
            var rounded = RebuildRounded(face.Value, middle, neighbours, circle, invert);
            Face[] others = [.. parent.Faces().Where(f => !f.IsSame(face.Value))];
            return new Sketch([rounded, .. others]);
        }
        catch (Exception e) when (e is not OperationCanceledException && !(e is ModelingException m && m.Diagnostics.Any(d => d.Code == ModelingDiagnostics.NoSolution)))
        {
            // The kernel's own words (a wire that doesn't close, a face its fixing couldn't make valid) say nothing a
            // maker can act on: the round is refused in the operation's words, the kernel's failure kept as the cause
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                found is not { } built
                    ? "The full round's circle couldn't be worked out from these edges: there is no full round here."
                    : string.Create(System.Globalization.CultureInfo.InvariantCulture,
                        $"The full round (radius {built.Radius:G9}) couldn't be built into a valid face from the cut-back edges and its arc{ShortPiece(built)}."),
                inner: e, shapes: edge);
        }
    }

    /// <summary>
    /// The face with the edge replaced by the round's arc and its neighbours cut back, checked: a hole the round would cut
    /// away, a face that isn't valid or that reaches outside the original (or, hollowed, into the circle) is refused.
    /// </summary>
    private static Face RebuildRounded(Face face, Edge middle, IReadOnlyList<Edge> neighbours, FullRoundCircle.Found circle, bool invert)
    {
        // The wire holding the edge, its edges in order with the edge and its neighbours replaced; a neighbour the arc
        // reaches the far end of is replaced by it whole
        var wires = face.Wires();
        var own = wires.Single(w => w.Edges().Any(e => e.IsSame(middle)));
        var replaced = new List<Edge>();
        foreach (var e in own.Edges())
        {
            if (e.IsSame(middle))
                replaced.Add(circle.Arc);
            else if (circle.Kept.Select(k => (k.Original, k.Trimmed)).Where(k => k.Original.IsSame(e)).ToList() is [var kept])
            {
                if (kept.Trimmed is { } trimmed)
                    replaced.Add(trimmed);
            }
            else
                replaced.Add(e);
        }
        var combined = OneD.EdgesToWires(replaced.Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);
        if (combined.Count != 1)
            throw Failures.Expected(ModelingDiagnostics.NoSolution, "The full round's arc and the cut-back edges don't join into one closed wire.", shapes: middle);
        var newWire = combined[0];
        bool outer = own.IsSame(face.OuterWire().ValueOrFailure());
        var holes = face.InnerWires().Where(w => !w.IsSame(own)).ToList();

        // A hole the round (or the hollow) takes in would be cut away with it: refused, as the round can't keep it. Rounding
        // the outer wire, every other hole must stay inside it; rounding a hole's wire, every other hole must stay outside
        // the hole it becomes
        var bounded = FaceExtensions.MakeFromWires(newWire, null, null);
        foreach (var hole in holes)
            if (bounded.IsInside(hole.Edges()[0].PositionAt(0.5)) != outer)
                throw Failures.Expected(ModelingDiagnostics.NoSolution,
                    $"The full round would cut away a hole of the face: the hole lies in the part {(invert ? "the hollow scoops out" : "the round cuts off")}.",
                    shapes: hole);
        var pending = outer ? FaceExtensions.MakeFromWires(newWire, holes, null) : FaceExtensions.MakeFromWires(face.OuterWire().ValueOrFailure(), [.. holes, newWire], null);

        // Flip the face to match the original
        if (!face.NormalAt().IsNear(pending.NormalAt()))
            pending = (Face)(-pending);
        CheckRounded(face, pending, circle, invert, middle);
        return pending;
    }

    /// <summary>
    /// The result itself checked before it is given: valid, not empty, within the original face (and, hollowed, outside
    /// the circle), and the arc meeting each cut-back neighbour with one tangent.
    /// </summary>
    // Whether the arc and a neighbour (cut back, or whole where the arc ends at its far vertex) meet at an end of the
    // arc with one tangent: the angle within the modelling tolerance over the arc's radius, what moving the arc's end by
    // the tolerance turns it by. The size of the cross product is the sine of the angle, which is as small for tangents
    // pointing opposite ways, so the way the arc leaves its end is checked too: along the neighbour towards the corner it
    // shares with the edge rounded, where the round takes the corner's place, and away from it hollowed, where the arc
    // turns back along the neighbour at a cusp. The other way round it would double back on the neighbour, or bulge
    // where it should hollow, with every tangent line right
    internal static bool TouchesAtEnd(Edge arc, Edge neighbour, Point3D corner, bool invert)
    {
        var end = new[] { arc.PositionAt(0), arc.PositionAt(1) }.MinBy(p => neighbour.DistanceTo(p));
        if (neighbour.DistanceTo(end) > Constants.Tolerance)
            return false;
        var along = neighbour.TangentAt(end);
        double angle = arc.TangentAt(end).Cross(along).Magnitude;
        if (angle > 2 * Constants.Tolerance / arc.Radius!.Value + 1e-12)
            return false;
        bool atStart = arc.PositionAt(0).DistanceTo(end) <= arc.PositionAt(1).DistanceTo(end);
        var leaving = atStart ? arc.TangentAt(0) : -arc.TangentAt(1);
        // The neighbour's tangent runs from its start to its end: towards the corner where the corner is its start
        bool cornerAtStart = neighbour.PositionAt(0).DistanceTo(corner) <= neighbour.PositionAt(1).DistanceTo(corner);
        var towardsCorner = cornerAtStart ? -along : along;
        double dot = leaving.Dot(towardsCorner);
        return invert ? dot < 0 : dot > 0;
    }

    // Where a neighbour's piece left beyond the round is short, the likely reason a face couldn't be made with it, as words
    // for the refusal: the kernel resolves a parameter to about 1e-9, and a piece spanning little more may still defeat
    // the face's fixing
    private static string ShortPiece(FullRoundCircle.Found circle)
    {
        var shortest = circle.Kept.Where(k => k.Trimmed is not null)
            .Select(k => (k.Trimmed!.Value.Length, Span: Math.Abs(k.Trimmed!.Value.ParameterAt(1) - k.Trimmed!.Value.ParameterAt(0))))
            .Where(k => k.Span < 1e-7).OrderBy(k => k.Span).ToList();
        return shortest.Count == 0 ? "" : string.Create(System.Globalization.CultureInfo.InvariantCulture,
            $": the piece of a neighbour left beyond the round, {shortest[0].Length:G3} long (spanning {shortest[0].Span:G3} of its curve's parameter), is too short for the kernel to keep in a face");
    }

    // Whether the rounded face lies within the original: its boundary does, each edge at 65 points within ten times the
    // tolerance of the original face (the holes are the original's, and those the round would cut away are refused before).
    // A backstop behind the exact checks before it, the arc clear of the face's other edges and the holes kept: on its own
    // it would miss a crossing less than ten times the tolerance deep, or one between its points.
    // A boolean subtraction of the two, which this was, is noise at large radii: with sides of radius 1e6 and pieces
    // spanning 1.01e-9 and 1.02e-9 of them, and of radius 1e5 and 1.3e-9, it gave the whole face as outside (decision
    // 2749, round 6)
    private static bool BoundaryWithin(Face rounded, Face original) =>
        rounded.Edges().All(e => Enumerable.Range(0, 65).All(i => original.IsInside(e.PositionAt(i / 64.0), 10 * Constants.Tolerance)));

    private static void CheckRounded(Face original, Face rounded, FullRoundCircle.Found circle, bool invert, Edge middle)
    {
        string? why = null;
        double slack = 10 * Constants.Tolerance * original.Edges().Sum(e => e.Length);
        if (!rounded.IsValid)
            why = "isn't valid";
        else if (!(rounded.Area > slack))
            why = "is empty";
        else if (!BoundaryWithin(rounded, original))
            why = "reaches outside the original face";
        else if (invert && TopoUtil.Area(ShapeAlgebra.CommonOfCompound(rounded, [FaceExtensions.MakeFromWires(ShapeBuilders.CircleWire(circle.Radius, Frame3D.At(circle.Centre, null, original.NormalAt())), null, null)])) > slack)
            why = "reaches into the circle it is hollowed by";
        else if (Math.Abs(circle.Arc.Radius!.Value - circle.Radius) > Constants.Tolerance)
            why = "has an arc of another radius than the circle's";
        else if (circle.Kept.Any(k => !TouchesAtEnd(circle.Arc, k.Original, (middle.FindCommonVertex(k.Original) ?? default).Point, invert)))
            // Every neighbour, cut back or replaced whole (the arc then at its far vertex), must leave the arc's end along
            // the arc's own direction: the arc is never bent to a vertex it doesn't touch, nor leaves it the wrong way
            why = "has the arc meeting a neighbour at a corner, not touching it";
        if (why is not null)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"The full round (radius {circle.Radius:G9}) gives a face that {why}{(why == "isn't valid" ? ShortPiece(circle) : "")}: there is no full round here."),
                shapes: middle);
    }

    /// <summary>
    /// The vertices of the Voronoi diagram of points in the plane (scipy's <c>Voronoi(points).vertices</c>): the centres of
    /// the circumcircles of their Delaunay triangulation, which is built by Bowyer-Watson insertion. Coincident points
    /// count once, and coincident centres (of cocircular points) are one vertex, as Qhull merges them.
    /// </summary>
    internal static List<(double X, double Y)> VoronoiVertices(IReadOnlyList<(double X, double Y)> input)
    {
        double minX = input.Min(p => p.X), maxX = input.Max(p => p.X), minY = input.Min(p => p.Y), maxY = input.Max(p => p.Y);
        var extent = Math.Max(Math.Max(maxX - minX, maxY - minY), double.Epsilon);
        var pointTolerance = extent * 1e-12;

        var points = new List<(double X, double Y)>();
        foreach (var p in input)
            if (!points.Any(q => Math.Abs(q.X - p.X) <= pointTolerance && Math.Abs(q.Y - p.Y) <= pointTolerance))
                points.Add(p);
        int n = points.Count;

        // A triangle large enough to hold every point, whose corners are removed at the end
        double cx = (minX + maxX) / 2, cy = (minY + maxY) / 2, size = extent * 100;
        points.Add((cx - 2 * size, cy - size));
        points.Add((cx + 2 * size, cy - size));
        points.Add((cx, cy + 2 * size));

        var triangles = new List<DelaunayTriangle> { DelaunayTriangle.Of(points, n, n + 1, n + 2) };
        for (int i = 0; i < n; i++)
        {
            var (px, py) = points[i];
            var bad = triangles.Where(t => t.Encloses(px, py)).ToList();
            // The boundary of the cavity: the edges of the bad triangles not shared between two of them
            var edgeCounts = new Dictionary<(int, int), int>();
            foreach (var t in bad)
                foreach (var e in t.Edges())
                    edgeCounts[e] = edgeCounts.GetValueOrDefault(e) + 1;
            triangles.RemoveAll(bad.Contains);
            foreach (var t in bad)
                foreach (var (a, b) in t.Edges())
                    if (edgeCounts[(a, b)] == 1)
                        triangles.Add(DelaunayTriangle.Of(points, a, b, i));
        }

        var centerTolerance = extent * 1e-9;
        var vertices = new List<(double X, double Y)>();
        foreach (var t in triangles)
        {
            if (t.A >= n || t.B >= n || t.C >= n || double.IsInfinity(t.RadiusSquared))
                continue;
            if (!vertices.Any(v => Math.Abs(v.X - t.X) <= centerTolerance && Math.Abs(v.Y - t.Y) <= centerTolerance))
                vertices.Add((t.X, t.Y));
        }
        return vertices;
    }

    /// <summary>A triangle of a Delaunay triangulation: its corners (indices) and circumcircle.</summary>
    private sealed record DelaunayTriangle(int A, int B, int C, double X, double Y, double RadiusSquared)
    {
        public static DelaunayTriangle Of(List<(double X, double Y)> points, int a, int b, int c)
        {
            var (ax, ay) = points[a];
            var (bx, by) = points[b];
            var (qx, qy) = points[c];
            var d = 2 * (ax * (by - qy) + bx * (qy - ay) + qx * (ay - by));
            if (d == 0)
                // Degenerate: every point is taken as inside, so the triangle is replaced as soon as possible
                return new DelaunayTriangle(a, b, c, 0, 0, double.PositiveInfinity);
            var a2 = ax * ax + ay * ay;
            var b2 = bx * bx + by * by;
            var c2 = qx * qx + qy * qy;
            var x = (a2 * (by - qy) + b2 * (qy - ay) + c2 * (ay - by)) / d;
            var y = (a2 * (qx - bx) + b2 * (ax - qx) + c2 * (bx - ax)) / d;
            return new DelaunayTriangle(a, b, c, x, y, (ax - x) * (ax - x) + (ay - y) * (ay - y));
        }

        /// <summary>Whether a point is strictly inside the circumcircle (points on it leave the triangle as it is).</summary>
        public bool Encloses(double px, double py)
        {
            if (double.IsInfinity(RadiusSquared))
                return true;
            var dx = px - X;
            var dy = py - Y;
            return dx * dx + dy * dy < RadiusSquared * (1 - 1e-12);
        }

        /// <summary>The edges, each as its corner indices in increasing order.</summary>
        public IEnumerable<(int, int)> Edges()
        {
            yield return A < B ? (A, B) : (B, A);
            yield return B < C ? (B, C) : (C, B);
            yield return C < A ? (C, A) : (A, C);
        }
    }

    // ---- connect_edges (build123d's Wire.combine) ----

    /// <summary>
    /// The wires made by connecting curves end to end where their ends are within <paramref name="tolerance"/>: the
    /// edges of every curve given (edges, wires, curve objects), joined into as few wires as they make, in no particular
    /// order (decision 3040; it was <c>Wire.Combine</c>). The kernel's <c>HealingOperations.ConnectEdges</c> on their edges.
    /// </summary>
    /// <param name="curves">The edges, wires or curve objects; empty ones are left out.</param>
    /// <param name="tolerance">How far apart two ends may be and still join.</param>
    /// <returns>The wires, or the kernel's failure.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="curves"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> is negative, infinite or not a number.</exception>
    public static Result<ShapeList<Wire>> ConnectEdges(IEnumerable<IShape1D> curves, double tolerance = 1e-9)
    {
        LayerArgumentNullException.ThrowIfNull(curves);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new LayerArgumentOutOfRangeException(nameof(tolerance), tolerance, "A tolerance must be a distance of zero or more.");
        var edges = curves.SelectMany(c => c.Edges()).ToList();
        return Failures.Try(() => OneD.EdgesToWires(edges, tolerance));
    }

    /// <inheritdoc cref="ConnectEdges(IEnumerable{IShape1D}, double)"/>
    /// <param name="edges">The edges; empty ones are left out.</param>
    /// <param name="tolerance">How far apart two ends may be and still join.</param>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
    public static Result<ShapeList<Wire>> ConnectEdges(IEnumerable<Edge> edges, double tolerance = 1e-9)
    {
        LayerArgumentNullException.ThrowIfNull(edges);
        return ConnectEdges(edges.Select(e => (IShape1D)e), tolerance);
    }

    // ---- interpolate (Kerf's; was Edge.MakeMidWay) ----

    /// <summary>
    /// The straight line between two edges: from the point <paramref name="fraction"/> of the way from
    /// <paramref name="first"/>'s start to <paramref name="second"/>'s matching end, to the point as far from
    /// <paramref name="first"/>'s end to <paramref name="second"/>'s other end (decision 3045). It interpolates the two
    /// edges' end points along straight lines, not the edges themselves: the result is a line whatever the edges' shape.
    /// The ends are paired by the way each edge runs, so two edges drawn opposite ways pair start with end. A fraction of
    /// 0.5 is midway; 0 gives the line joining <paramref name="first"/>'s ends, 1 <paramref name="second"/>'s. It was
    /// <c>Edge.MakeMidWay</c>.
    /// </summary>
    /// <param name="first">The first edge.</param>
    /// <param name="second">The second edge.</param>
    /// <param name="fraction">How far from the first edge to the second, 0 to 1.</param>
    /// <returns>The line, or the failure: its two points coincide.</returns>
    /// <exception cref="ArgumentException">An edge is empty.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="fraction"/> isn't between 0 and 1.</exception>
    public static Result<Line> Interpolate(Edge first, Edge second, double fraction = 0.5)
    {
        if (first.IsEmpty || second.IsEmpty)
            throw new LayerArgumentException("An edge to interpolate between is empty.", first.IsEmpty ? nameof(first) : nameof(second));
        if (!(fraction >= 0 && fraction <= 1))
            throw new LayerArgumentOutOfRangeException(nameof(fraction), fraction, "A fraction must be from 0 to 1.");
        return Failures.Try(() =>
        {
            // The ends are paired by the way each edge runs, which PositionAt follows
            var firstRun = first.PositionAt(1) - first.PositionAt(0);
            var secondRun = second.PositionAt(1) - second.PositionAt(0);
            bool flip = firstRun.Dot(secondRun) < 0;
            var points = new[] { 0, 1 }
                .Select(i => ShapeBuilders.LineEdge(first.PositionAt(i), second.PositionAt(flip ? 1 - i : i)).PositionAt(fraction)).ToArray();
            return new Line(points[0], points[1]);
        });
    }

    // ---- make_face ----

    /// <summary>
    /// A face (in a Sketch) from perimeter edges, wires or curves, which must join into one closed wire: one face from one
    /// closed loop. Every edge given must be part of the face's boundary; an edge the loop leaves out (a line across it, a
    /// tail, a second closed curve) is an error, where build123d's <c>make_face</c> drops it silently. An edge given twice,
    /// or one lying along another, isn't left out. For faces from any set of curves, use <c>FindRegions</c>.
    /// </summary>
    /// <returns>
    /// The face, in a sketch (no edges give an empty one), or a failure: <see cref="ModelingDiagnostics.LoopNotClosed"/>
    /// where the edges don't close into a loop, carrying them; <see cref="ModelingDiagnostics.CurvesLeftOut"/> where edges
    /// given aren't part of the closed loop, the message saying how many and where the first is, the error's shapes those
    /// edges; <see cref="ModelingDiagnostics.LoopTouchesItself"/> where the loop touches itself (two lobes meeting at a
    /// corner), so it bounds no single face, the message saying where, the error's shapes the loop's edges.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
    /// <exception cref="ArgumentException">An object isn't an edge, wire or curve.</exception>
    public static Result<Sketch> FillOutline<T>(IEnumerable<T> edges) where T : struct, IShape => FillOutlineOf(Shapes(edges), []);

    private static Result<Sketch> FillOutlineOf(IEnumerable<Shape> edges, List<IShape> given)
    {
        LayerArgumentNullException.ThrowIfNull(edges);
        return Failures.Carrying(() =>
        {
            var warnings = ImmutableArray<Diagnostic>.Empty;
            var made = MakeFaceOrThrow(edges, given, ref warnings);
            return Result<Sketch>.Success(made, warnings);
        });
    }

    private static Sketch MakeFaceOrThrow(IEnumerable<Shape> edges, List<IShape> given, ref ImmutableArray<Diagnostic> warnings)
    {
        // Phase 5: in builder mode the edges default to the pending edges, and the face is combined with mode
        var outerEdges = new List<Edge>();
        foreach (var item in edges)
        {
            if (item.IsWire() || item.IsCompound())
                outerEdges.AddRange(item.Edges());
            else
                outerEdges.Add(item.IsEdge() ? (Edge)item : throw new LayerArgumentException($"Unable to make a face from a {TopoUtil.KindName(item)}"));
        }
        if (outerEdges.Count == 0)
            return new Sketch();   // a face of no edges is nothing

        var wires = OneD.EdgesToWires(outerEdges.Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);
        // One closed wire of them all is the face, as it always was; otherwise the loop among them, if there is one, so
        // that what's left out is said whatever the order (unit 16F)
        // A closed edge chained with others (the same circle given twice, or two circles meeting at their seams) isn't one
        // loop: the wire passes its seam twice. Such a wire goes to LoopAmong, which drops the duplicate (decision 92204)
        var loop = wires.Count == 1 && wires[0].IsClosed && !HoldsClosedEdgeAmongOthers(wires[0]) ? wires[0] : LoopAmong(outerEdges) ?? wires[0];
        if (!loop.IsClosed)
            throw Failures.Expected(ModelingDiagnostics.LoopNotClosed,
                $"FillOutline makes one face from one closed loop, and the edges given don't close: the loop is open from "
                + $"{Point(loop.PositionAt(0))} to {Point(loop.PositionAt(1))}. Close it, or use FindRegions for faces from any set of curves.",
                shapes: [.. outerEdges.Select(e => (Shape)e)]);
        Face pendingFace;
        try
        {
            pendingFace = FaceExtensions.MakeFromWires(loop, null, null);
        }
        catch (ModelingException e) when (TouchOf(loop) is { } touch)
        {
            // A loop that touches itself (two lobes meeting at a corner, a notch reaching the far side) makes no valid face
            // (decision 2631): said so, where the fix's "isn't valid" said only that something was wrong
            throw Failures.Expected(ModelingDiagnostics.LoopTouchesItself,
                $"FillOutline makes one face from one closed loop, and this loop touches itself at {Point(touch)}, so it bounds no "
                + "single face. Use FindRegions for a face for each region it encloses.",
                e.Diagnostics, e, [.. loop.Edges().Select(x => (Shape)x)]);
        }
        var leftOut = EdgesLeftOut(outerEdges, pendingFace);
        if (leftOut.Count > 0)
            throw CurvesLeftOut(leftOut, outerEdges.Count);
        if (pendingFace.NormalAt().Z < 0)   // flip up-side-down faces
            pendingFace = (Face)(-pendingFace);
        // A step of its own, so what is made from the face and its edges can be asked about (decision 2762)
        var sketch = (Sketch)new Sketch([pendingFace]).MadeFromCurves("FillOutline");
        // Tags on what was given, carried to the face's edges and vertices (decision 3404). Every edge given is the face's,
        // or the face's edge lies along it (else it was left out, above): the one the face holds, or the one it lies along;
        // a vertex, the face's vertex where it was, on an edge it is an end of
        var tagged = TaggedSources(given);
        if (tagged.Count > 0)
        {
            var boundary = pendingFace.Edges();
            IReadOnlyList<Shape> Images(Shape sub)
            {
                if (sub.Type == ShapeKind.Edge)
                {
                    var edge = (Edge)sub;
                    var on = boundary.Where(b => b.IsSame(edge)).ToList();
                    if (on.Count == 0)
                        on = [.. boundary.Where(b => Coincident(b, edge))];
                    return on.Count == 1 ? [on[0]] : [];
                }
                if (sub.Type != ShapeKind.Vertex)
                    return [];
                var vertex = (Vertex)sub;
                var ends = boundary.SelectMany(b => b.Vertices()).Distinct(ShapeComparer<Vertex>.Same)
                                   .Where(v => v.IsSame(vertex) || v.Point.DistanceTo(vertex.Point) <= Math.Max(Math.Max(v.Tolerance, vertex.Tolerance), Constants.Tolerance))
                                   .ToList();
                return ends.Count == 1 ? [ends[0]] : [];
            }
            sketch = CarryTags(sketch, tagged, Images, "FillOutline", ref warnings,
                "it is no vertex or edge of the face FillOutline made");
        }
        else
            sketch = UntaggedFromEdges(sketch, given, "FillOutline");
        return sketch;
    }

    // The first closed wire the edges make once those given twice (or lying along an earlier one) and those with a free
    // end are set aside, or null if there's none
    private static Wire? LoopAmong(List<Edge> edges)
    {
        var kept = new List<Edge>();
        foreach (var edge in edges)
            if (!kept.Any(k => k.IsSame(edge) || Coincident(k, edge)))
                kept.Add(edge);

        // A tail, and a tail of a tail: drop edges with an end no other edge meets until none is left
        var ends = kept.Select(e => (Edge: e, Start: e.PositionAt(0), End: e.PositionAt(1), e.IsClosed)).ToList();
        bool pruned;
        do
        {
            pruned = false;
            for (int i = ends.Count - 1; i >= 0; i--)
            {
                var (_, start, end, isClosed) = ends[i];
                if (!isClosed && (!Met(i, start) || !Met(i, end)))
                {
                    ends.RemoveAt(i);
                    pruned = true;
                }
            }
        }
        while (pruned);

        var closed = ends.Count == 0 ? [] : OneD.EdgesToWires(ends.Select(e => e.Edge).Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9).Where(w => w.IsClosed).ToList();
        if (closed.Count == 0)
            return CycleAmong(ends.Select(e => (e.Edge, e.Start, e.End)).ToList());
        // A closed edge is a loop by itself: chained with another (two circles meeting at their seams) the wire passes the
        // seam twice, so the loop is the closed edge alone, and the other is said to be left out (decision 92204)
        if (HoldsClosedEdgeAmongOthers(closed[0]))
            return OneD.EdgesToWires([ends.First(e => ClosesOnItself(e.Edge)).Edge], 1e-9)[0];
        return closed[0];

        bool Met(int index, Point3D point) =>
            ends.Where((_, j) => j != index).Any(o => o.Start.IsNear(point) || o.End.IsNear(point));
    }

    // A closed wire of edges that form a cycle when chaining them end to end didn't close (an arc, its diameter and the
    // other half of its circle: the chain runs arc, diameter, other half and stays open, though arc and diameter close),
    // or null if they form none. The edges' ends are grouped into points, and a walk finds a cycle among them (decision
    // 92204): so the loop is found, and the edge it leaves out is said to be left out rather than the loop not closed
    private static Wire? CycleAmong(List<(Edge Edge, Point3D Start, Point3D End)> edges)
    {
        if (edges.Count < 2)
            return null;
        var points = new List<Point3D>();
        int PointOf(Point3D p)
        {
            for (int i = 0; i < points.Count; i++)
                if (points[i].IsNear(p))
                    return i;
            points.Add(p);
            return points.Count - 1;
        }
        var links = edges.Select(e => (From: PointOf(e.Start), To: PointOf(e.End))).ToList();
        // Depth first from each point not yet reached; a link to a point on the current path, other than the link that
        // came in, closes a cycle: the links from that point along the path, and this one
        var depth = Enumerable.Repeat(-1, points.Count).ToArray();
        var path = new List<int>();   // the links walked, in order
        for (int root = 0; root < points.Count; root++)
        {
            if (depth[root] >= 0)
                continue;
            var cycle = Walk(root, -1, 0);
            if (cycle != null)
            {
                var wires = OneD.EdgesToWires(cycle.Select(i => edges[i].Edge), 1e-9);
                return wires.Count == 1 && wires[0].IsClosed ? wires[0] : null;
            }
        }
        return null;

        List<int>? Walk(int at, int cameBy, int level)
        {
            depth[at] = level;
            for (int i = 0; i < links.Count; i++)
            {
                if (i == cameBy || (links[i].From != at && links[i].To != at))
                    continue;
                int next = links[i].From == at ? links[i].To : links[i].From;
                if (depth[next] >= 0)
                {
                    if (depth[next] > level)
                        continue;   // reached already from below: that cycle was looked at there
                    // The path's links from depth[next] on, and this link
                    return [.. path.Skip(depth[next]), i];
                }
                path.Add(i);
                var found = Walk(next, i, level + 1);
                if (found != null)
                    return found;
                path.RemoveAt(path.Count - 1);
            }
            return null;
        }
    }

    // Whether a wire holds a closed edge and other edges too: such a wire passes the closed edge's seam more than once
    private static bool HoldsClosedEdgeAmongOthers(Wire wire)
    {
        var edges = wire.Edges();
        return edges.Count > 1 && edges.Any(ClosesOnItself);
    }

    // Whether an edge ends where it starts: closed, or (in a wire whose builder gave its ends vertices of their own) with
    // its ends at one point
    private static bool ClosesOnItself(Edge edge) => edge.IsClosed || edge.PositionAt(0).IsNear(edge.PositionAt(1));

    // Where a closed loop touches itself: a point where more than two of its edges' ends meet, or an end of one lying on
    // another edge that doesn't end there; null if it doesn't. Only asked once the face has failed
    private static Point3D? TouchOf(Wire loop)
    {
        var edges = loop.Edges();
        var ends = edges.SelectMany(e => new[] { e.PositionAt(0), e.PositionAt(1) }).ToList();
        foreach (var point in ends)
        {
            if (ends.Count(p => p.IsNear(point)) > 2)
                return point;
            foreach (var edge in edges)
                if (!edge.PositionAt(0).IsNear(point) && !edge.PositionAt(1).IsNear(point) && edge.DistanceTo(point) <= Constants.Tolerance)
                    return point;
        }
        return null;
    }

    private static string Point(Point3D p) =>
        $"({Formatting.Component(p.X, null)}, {Formatting.Component(p.Y, null)}, {Formatting.Component(p.Z, null)})";

    // Whether two edges run between the same ends (either way) through the same middle: each lies on the other. Two lines
    // between the same ends are one segment once one lies on the other; curves are measured both ways (decision 92206)
    private static bool Coincident(Edge a, Edge b)
    {
        Point3D a0 = a.PositionAt(0), a1 = a.PositionAt(1), b0 = b.PositionAt(0), b1 = b.PositionAt(1);
        return ((a0.IsNear(b0) && a1.IsNear(b1)) || (a0.IsNear(b1) && a1.IsNear(b0)))
               && EdgeLiesOn(b, a)
               && ((a.GeometryKind == GeometryKind.Line && b.GeometryKind == GeometryKind.Line) || EdgeLiesOn(a, b));
    }

    // The edges given that aren't part of the face's boundary: neither one of its edges nor lying along them (a copy the
    // face was built with, an edge given twice)
    private static List<Edge> EdgesLeftOut(List<Edge> given, Face face)
    {
        var boundary = face.Edges();
        var own = new HashSet<Edge>(boundary, ShapeComparer<Edge>.Same);
        var leftOut = new List<Edge>();
        foreach (var edge in given)
        {
            if (own.Contains(edge))
                continue;
            // A copy of one of the face's edges, else lying along its boundary (along part of an edge, or across several)
            if (!boundary.Any(b => Coincident(b, edge)) && !EdgeLiesOn(edge, face.OuterWire().ValueOrFailure()))
                leftOut.Add(edge);
        }
        return leftOut;
    }

    // Whether an edge lies along a curve: points along it all within tolerance of the curve
    private static bool EdgeLiesOn(Edge edge, Shape curve)
    {
        // An edge on the very curve of the other, placed the same, over part of its range, lies on it: its points are the
        // curve's, at parameters in its range, so each distance below is zero to rounding. The face's edge is usually the
        // edge given, rebuilt on the same curve, and this saves nine distance searches for each (lane PRF, decision 92201)
        if (curve.Type == ShapeKind.Edge && OnSameCurve(edge, (Edge)curve))
            return true;
        // Lying on it lets an edge be dropped without a word, so it is measured, not guessed (decision 92206): the distance
        // at 65 points evenly along the edge, each within the tolerance, then the largest distance searched for about the
        // three largest of those samples that stand above their neighbours, by golden section on the edge's parameter
        // between the samples either side. Nine samples at eighths landed on a closed spline's eight nodes on a circle, so
        // the circle 0.113 from it between them was taken as lying on it, and dropped
        const int samples = 64;
        var distance = new double[samples + 1];
        for (int i = 0; i <= samples; i++)
            if ((distance[i] = curve.DistanceTo(edge.PositionAt(i / (double)samples))) > Constants.Tolerance)
                return false;
        var peaks = Enumerable.Range(0, samples + 1)
            .Where(i => (i == 0 || distance[i] >= distance[i - 1]) && (i == samples || distance[i] >= distance[i + 1]))
            .OrderByDescending(i => distance[i]).Take(3);
        foreach (int peak in peaks)
            if (LargestDistance(edge, curve, Math.Max(0, peak - 1) / (double)samples, Math.Min(samples, peak + 1) / (double)samples) > Constants.Tolerance)
                return false;
        return true;
    }

    // The largest distance from the curve of the edge's points between two fractions along it, by golden section search
    // to a millionth of the span (one maximum between them is assumed; a sample beside it is the most it misses)
    private static double LargestDistance(Edge edge, Shape curve, double from, double to)
    {
        const double ratio = 0.6180339887498949;
        double At(double t) => curve.DistanceTo(edge.PositionAt(t));
        double lo = from, hi = to;
        double x1 = hi - ratio * (hi - lo), x2 = lo + ratio * (hi - lo);
        double f1 = At(x1), f2 = At(x2);
        double largest = Math.Max(f1, f2);
        while (hi - lo > 1e-6 * (to - from))
        {
            if (f1 > f2)
            {
                hi = x2; x2 = x1; f2 = f1;
                x1 = hi - ratio * (hi - lo); f1 = At(x1);
                largest = Math.Max(largest, f1);
            }
            else
            {
                lo = x1; x1 = x2; f1 = f2;
                x2 = lo + ratio * (hi - lo); f2 = At(x2);
                largest = Math.Max(largest, f2);
            }
            if (largest > Constants.Tolerance)
                break;
        }
        return largest;
    }

    // Whether the edge's curve is the other's own curve object, placed the same, its range within the other's. Internal
    // for the tests, which pin which edges take the shortcut (no shared counter: operations are safe across threads)
    internal static bool OnSameCurve(Edge edge, Edge on)
    {
        if (!edge.TryGetLocalCurve(out var curve, out var range, out var placement)
            || !on.TryGetLocalCurve(out var onCurve, out var onRange, out var onPlacement)
            || !ReferenceEquals(curve, onCurve) || !placement.Equals(onPlacement))
            return false;
        double lo = Math.Min(range.Minimum, range.Maximum), hi = Math.Max(range.Minimum, range.Maximum);
        double onLo = Math.Min(onRange.Minimum, onRange.Maximum), onHi = Math.Max(onRange.Minimum, onRange.Maximum);
        return lo >= onLo && hi <= onHi;
    }

    private static ModelingException CurvesLeftOut(List<Edge> leftOut, int given)
    {
        var first = leftOut[0];
        var where = first.IsClosed
            ? $"the first a closed curve through {Point(first.PositionAt(0))}"
            : $"the first from {Point(first.PositionAt(0))} to {Point(first.PositionAt(1))}";
        var count = leftOut.Count == 1 ? $"1 of the {given} edges given isn't" : $"{leftOut.Count} of the {given} edges given aren't";
        return Failures.Expected(ModelingDiagnostics.CurvesLeftOut,
            $"FillOutline makes one face from one closed loop, and {count} part of it ({where}). "
            + "Leave out what isn't the loop, or use FindRegions for faces from any set of curves.",
            shapes: [.. leftOut.Select(e => (Shape)e)]);
    }

    // ---- make_hull ----

    /// <summary>A face (in a Sketch) from the convex hull of the edges.</summary>
    /// <returns>The face, in a sketch (no edges give an empty one), or a failure, <see cref="ModelingDiagnostics.HullFailed"/>,
    /// where the hull bounds no face (the edges lie along one line), carrying them.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="edges"/> is null.</exception>
    public static Result<Sketch> ConvexHull(IEnumerable<Edge> edges)
    {
        LayerArgumentNullException.ThrowIfNull(edges);
        return Failures.Try(() => MakeHullOrThrow(edges));
    }

    private static Sketch MakeHullOrThrow(IEnumerable<Edge> edges)
    {
        // Phase 5: in builder mode the edges default to the pending edges and the sketch's edges, and the face is
        // combined with mode
        var hullEdges = edges.ToList();
        if (hullEdges.Count == 0)
            return new Sketch();   // a hull of no edges is nothing

        Shape[] given = [.. hullEdges.Select(e => (Shape)e)];
        // An edge of next to no size, which the kernel makes with no curve: said first, as the kernel lets its null object out
        // when its curve is asked for (unit MOB's list, decision 3034)
        if (hullEdges.Any(e => !e.TryGetCurve(out _, out _)))
            throw Failures.Expected(ModelingDiagnostics.HullFailed, "The convex hull of the edges couldn't be made: they have next to no size.",
                                    shapes: given);
        Wire hull;
        try
        {
            // Through Doing, so a failure the kernel says is the hull's
            hull = Failures.Doing(() => "hull", () => ConvexHullOfEdges.Make(hullEdges, 1e-3));
        }
        catch (ModelingException e)
        {
            // Edges of next to no size have no hull the kernel can make: said as the hull's failure, the kernel's after it
            throw Failures.Expected(ModelingDiagnostics.HullFailed, "The convex hull of the edges couldn't be made: they have next to no size.",
                                    e.Diagnostics, e, given);
        }
        // Edges along one line have a hull that runs there and back, closed or not: it bounds no face, or one of no area
        if (!hull.IsClosed || AlongOneLine(hull))
            throw Failures.Expected(ModelingDiagnostics.HullFailed, "The convex hull of the edges bounds no face: they lie along one line.",
                                    shapes: given);
        var pendingFace = FaceExtensions.MakeFromWires(hull, null, null);
        if (pendingFace.NormalAt().Z < 0)   // flip up-side-down faces
            pendingFace = (Face)(-pendingFace);
        return new Sketch([pendingFace]);
    }

    /// <inheritdoc cref="ConvexHull(IEnumerable{Edge})"/>
    public static Result<Sketch> ConvexHull(Edge edge) => ConvexHull([edge]);

    // Whether a hull is straight lines whose corners all lie on one line, within the tolerance or a billionth of its size
    private static bool AlongOneLine(Wire hull)
    {
        if (hull.Edges().Any(e => e.GeometryKind != GeometryKind.Line))
            return false;
        var points = hull.Vertices().Select(v => v.Point).ToList();
        var a = points[0];
        var b = points.MaxBy(p => (p - a).Magnitude);
        var along = b - a;
        double length = along.Magnitude, within = Constants.Tolerance + 1e-9 * length;
        return length <= within || points.All(p => (p - a).Cross(along).Magnitude / length <= within);
    }

    // ---- trace ----

    /// <summary>
    /// Faces made from edges, wires or curves by sweeping a perpendicular line of <paramref name="lineWidth"/> along them,
    /// fused into a Sketch. Connected edges are traced together, for neat transitions.
    /// </summary>
    /// <returns>The faces, in a sketch (nothing to trace gives an empty one), or a failure where the sweep or the fuse
    /// can't be built, with the kernel's code.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="lines"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="lineWidth"/> isn't a positive number.</exception>
    public static Result<Sketch> Trace<T>(IEnumerable<T> lines, double lineWidth = 1) where T : struct, IShape => TraceOf(Shapes(lines), lineWidth);

    private static Result<Sketch> TraceOf(IEnumerable<Shape> lines, double lineWidth)
    {
        LayerArgumentNullException.ThrowIfNull(lines);
        // A width of nothing, or less, traces nothing a caller could mean: misuse, checked before any geometry
        if (!(lineWidth > 0) || double.IsInfinity(lineWidth))
            throw new LayerArgumentOutOfRangeException(nameof(lineWidth), lineWidth, "A trace's line width must be a positive number.");
        return Failures.Try(() => TraceOrThrow(lines, lineWidth));
    }

    private static Sketch TraceOrThrow(IEnumerable<Shape> lines, double lineWidth)
    {
        // Phase 5: in builder mode the lines default to the pending edges, and the faces are combined with mode
        var traceEdges = lines.SelectMany(l => l.Edges()).ToList();
        if (traceEdges.Count == 0)
            return new Sketch();   // tracing nothing is nothing

        // Group the edges into wires to allow for nice transitions
        var traceWires = OneD.EdgesToWires(traceEdges.Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9);

        var newFaces = new List<Face>();
        foreach (var toTrace in traceWires)
        {
            var tracePen = toTrace.PerpendicularLine(lineWidth, 0);
            newFaces.AddRange(ShapeBuilders.SweptShell(tracePen, toTrace, new SweepOptions { Transition = TransitionMode.RightCorner }).Faces());
        }

        var combinedFaces = newFaces.Count > 1 ? newFaces[0].Fuse(newFaces.Skip(1)) : newFaces[0];
        return new Sketch(combinedFaces);
    }
}
