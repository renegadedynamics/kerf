using System.Collections.Immutable;
using Kerf.Construction;

namespace Kerf.Modeling;

public static partial class WireExtensions
{
    extension(Wire self)
    {
        /// <summary>
        /// This (planar) wire with the corners at <paramref name="vertices"/> rounded to <paramref name="radius"/>; corners
        /// that are already tangent-continuous are left as they are.
        /// </summary>
        /// <exception cref="InvalidOperationException">The wire is empty.</exception>
        /// <exception cref="ArgumentException">A vertex isn't on it.</exception>
        /// <exception cref="ModelingException"><see cref="ModelingDiagnostics.NotPlanar"/>: the wire isn't planar (decision
        /// 3374); <see cref="ModelingDiagnostics.FilletFailed"/>: a corner can't be filleted with the
        /// radius, or the vertex isn't a corner between two edges.</exception>
        internal Wire Fillet2DOrThrow(double radius, IEnumerable<Vertex> vertices) =>
            Failures.Uncarried(() =>
            {
                if (self.IsEmpty)
                    throw new InvalidOperationException("Can't fillet an empty wire");
                // The messages name a corner by where it is: a shape's own text ("VERTEX REVERSED") is OCCT's, and says nothing
                // a user can find in the model
                // The geometry decides it, so a refusal, and a result op's failure (decision 3374)
                var plane = self.CommonPlane()
                            ?? throw Failures.Expected(ModelingDiagnostics.NotPlanar, "The wire doesn't lie in a plane, and a 2D fillet rounds corners only within one.",
                                                       shapes: [self]);

                // Fillet on Frame3D.XY
                var filleted = plane.ToLocalCoordinates(self);
                var record = ModelHistory.FromRelocation(self, filleted);
                foreach (var vertex in vertices)
                {
                    var local = plane.ToLocalCoordinates(vertex);
                    var current = filleted.Vertices().OrderByDistanceTo(local)[0];
                    if ((current.Point - local.Point).Magnitude > Constants.Tolerance)
                        throw new LayerArgumentException($"There is no vertex of the wire at {Formatting.Point(vertex.Point)}, so there's no corner there to fillet.");
                    var beforeCorner = filleted;
                    filleted = WireFillet.FilletCorner(filleted, current, radius, vertex.Point, p => plane.FromLocalCoordinates(p));
                    if (!filleted.IsSameAndOriented(beforeCorner))
                        record = record.Merge(filleted.History);
                }

                // Back to the wire's plane
                var globalized = plane.FromLocalCoordinates(filleted);
                record = record.Merge(ModelHistory.FromRelocation(filleted, globalized));

                // Back to the original placement rather than the plane's
                var ownLocation = self.Placement;
                var geometryAdjust = ownLocation.Inverted() * globalized.Placement;
                var trsf = geometryAdjust.Transform;
                var identity = new Placement();
                var baseWire = globalized.Located(identity);
                record = record.Merge(ModelHistory.FromRelocation(globalized, baseWire));
                ShapeWithHistory<Shape> transformer;
                try
                {
                    transformer = Failures.Get(baseWire.Transformed(trsf, copyGeometry: true), () => "transform");
                }
                catch (Exception e) when (WireFillet.IsKernelStepFailure(e))
                {
                    throw WireFillet.KernelStepFailed($"The wire couldn't be filleted with a radius of {Formatting.Number(radius)}", e);
                }
                var transformed = (Wire)transformer.Shape;
                record = record.Merge(ModelHistory.FromAlgorithm(transformer.History, [baseWire], transformed));
                var located = transformed.Located(ownLocation);
                record = record.Merge(ModelHistory.FromRelocation(transformed, located));

                // The same direction as this wire
                var final = located;
                if (self.IsForward != final.IsForward)
                    final = (Wire)located.Reversed();
                return (Wire)final.MadeBy(record);
            });
    }

}

/// <summary>The single-corner wire fillet of build123d's one_d.py.</summary>
internal static class WireFillet
{
    internal sealed record Corner(Wire Wire, Vertex Vertex, ShapeList<Edge> AllEdges, List<Edge> ConnectedEdges, List<int> ConnectedEdgeIndices);

    internal sealed record Solution(List<Edge?> TrimmedEdges, Edge FilletEdge);

    /// <summary>
    /// The wire with its corner at <paramref name="vertex"/> filleted; <paramref name="at"/> is where the corner is in the
    /// caller's coordinates, which the wire, moved onto the XY plane to be filleted, no longer has (the vertex's own
    /// point by default), and <paramref name="toCaller"/> takes the wire's points there, for the messages.
    /// </summary>
    internal static Wire FilletCorner(Wire wire, Vertex vertex, double radius, Point3D? at = null, Func<Point3D, Point3D>? toCaller = null)
    {
        var where = Formatting.Point(at ?? vertex.Point);
        // A closed edge (a circle, a whole ellipse, a closed spline) meets only itself at its seam: where it runs on
        // smoothly there is no corner, and it is left as it is, as a smooth joint between two edges is (a sketch with a
        // round hole has its vertices filleted, the hole's seam among them)
        if (ClosedEdgeAt(wire, vertex) is { } closed)
            return SeamIsSmooth(closed) ? wire : FilletSeam(wire, closed, vertex, radius, at, toCaller);
        var corner = Analyze(wire, vertex, at);
        if (IsTangentContinuous(corner))
            return wire;
        var none = "";
        var solution = Guarded(() => Solve(corner, radius, out none))
                       ?? throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                                                  $"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: "
                                                  + none);
        // What was built is judged as the kernel's 2D fillet judges it (kernel decision 2884, rounds 3 and 4): every edge it
        // makes or trims at least the tolerance long, its pieces joined, a closed wire still closed. A piece of an edge left
        // shorter than the tolerance is the radius all but using that edge up, said as that; the rest name a larger radius
        // where one is shown to build, and only then call the radius too small
        var built = Guarded(() => Built(wire, corner, solution));
        if (built.Result is { } result)
            return result;
        var tolerance = Formatting.Number(Constants.Tolerance);
        if (built.Sliver is { } sliver)
        {
            var (from, to) = (Formatting.Point(Caller(sliver.Edge.FirstVertex.Point)), Formatting.Point(Caller(sliver.Edge.LastVertex.Point)));
            throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                $"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: it would leave only "
                + $"{sliver.Left.ToString("G6", System.Globalization.CultureInfo.InvariantCulture)} of the edge from {from} to {to}, shorter than the "
                + $"tolerance of {tolerance}, as the radius all but uses that edge up. A radius that uses the edge up exactly, or leaves more of it, may build.");
        }
        // Pieces that don't join, or a closed wire left open, where the arc runs past an edge's far end: the radius overruns
        // that edge (a 10 square's corner at 10.0000001, or all four at 5.0000005), said as that, never as too small
        if (built.ShortArc is null && Guarded(() => Overrun(corner, solution)) is { } overrun)
        {
            var within = overrun.Excess < Constants.Tolerance ? "within" : "past";
            throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                $"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: its arc would end "
                + $"{overrun.Excess.ToString("G6", System.Globalization.CultureInfo.InvariantCulture)} past the far end of the edge from "
                + $"{Formatting.Point(Caller(overrun.Edge.FirstVertex.Point))} to {Formatting.Point(Caller(overrun.Edge.LastVertex.Point))}, {within} the "
                + $"tolerance of {tolerance}, so its pieces don't join{(built.Unclosed ? " and the closed wire would be left open" : "")}. A radius that uses "
                + "the edge up exactly, or leaves more of it, may build.");
        }
        // Pieces that don't join, or a closed wire left open, where an end of the arc falls short of another vertex of the
        // wire by less than the tolerance: the radius all but uses up the edge to that vertex (a 10 square's corner at
        // 9.99999999, or all four at 4.9999999, where 5 builds), said as that, naming the edge, never as too small
        if (built.ShortArc is null && Guarded(() => NearEnd(corner, solution)) is { } near)
        {
            var edge = near.Edge is { } e
                ? $"the edge from {Formatting.Point(Caller(e.FirstVertex.Point))} to {Formatting.Point(Caller(e.LastVertex.Point))}"
                : "the edge between them";
            throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                $"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: an end of its arc falls "
                + $"{near.End.DistanceTo(near.Vertex).ToString("G6", System.Globalization.CultureInfo.InvariantCulture)} short of the vertex at "
                + $"{Formatting.Point(Caller(near.Vertex))}, within the tolerance of {tolerance}, so {edge} is all but used up and the pieces don't join. "
                + "A radius that uses the edge up exactly, or leaves more of it, may build.");
        }
        var why = built.ShortArc is { } length
            ? $"its arc would be {length.ToString("G3", System.Globalization.CultureInfo.InvariantCulture)} long, shorter than the tolerance of {tolerance}"
            : built.Unclosed
                ? $"the wire was closed, and with the fillet it no longer would be, its pieces not joining all round within the tolerance of {tolerance}"
                : $"its ends fall within the tolerance of {tolerance} of another vertex, so its pieces don't join";
        throw Unbuilt(wire, corner, radius, where, why);

        Point3D Caller(Point3D local) => toCaller is null ? local : toCaller(local);

        // A kernel step of the fillet (splitting an edge, the tangent-arc solver, joining the wire) failing in OCCT's own
        // words ("command not done") is said plainly, with the corner; why it failed isn't known, so nothing is said of it
        // (kernel decision 2884, round 7). The kernel's failure is kept as the inner exception, for reporting
        T Guarded<T>(Func<T> step)
        {
            try
            {
                return step();
            }
            catch (Exception e) when (IsKernelStepFailure(e))
            {
                throw KernelStepFailed($"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}", e);
            }
        }
    }

    /// <summary>
    /// A closed edge (the whole of its wire) with the corner at its seam rounded (decision 84506): the edge is cut at the middle
    /// of its length, the corner between the halves filleted as any corner is, and the halves, trimmed, made one edge
    /// again on the same curve, so what comes back is that edge trimmed and the arc.
    /// </summary>
    private static Wire FilletSeam(Wire wire, Edge closed, Vertex vertex, double radius, Point3D? at, Func<Point3D, Point3D>? toCaller)
    {
        if (!closed.TryGetCurve(out var curve, out var range))
            throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                                    $"The closed edge at {Formatting.Point(at ?? vertex.Point)} has no curve, so its corner can't be filleted.");
        var middle = closed.ParameterAt(0.5);
        if (!(middle > range.Minimum && middle < range.Maximum))
            middle = (range.Minimum + range.Maximum) / 2;
        Edge Piece(double from, double to)
        {
            var piece = Failures.Get(Edge.FromCurve(curve, new Interval(from, to)), () => "edge");
            return closed.IsForward ? piece : (Edge)piece.Reversed();
        }
        Edge[] halves = [Piece(range.Minimum, middle), Piece(middle, range.Maximum)];
        var cut = Failures.Get(Wire.FromEdges(closed.IsForward ? halves : halves.Reverse()), () => "wire");
        var corner = cut.Vertices().OrderByDistanceTo(vertex)[0];
        Wire filleted;
        try
        {
            filleted = FilletCorner(cut, corner, radius, at, toCaller);
        }
        catch (ModelingException e) when (e.Error.Code == ModelingDiagnostics.FilletFailed && !IsPortBug(e))
        {
            // The halves are the fillet's own, and its message may name one
            throw Failures.Expected(ModelingDiagnostics.FilletFailed,
                                    $"{e.Error.Message} The outline is one closed edge, rounded as two edges that meet at the middle of its length.", inner: e);
        }
        // Tangent there after all: no corner
        if (filleted.IsSameAndOriented(cut))
            return wire;

        // The trimmed halves are the pieces of the curve that meet at its middle; the arc is the other edge
        var made = filleted.Edges();
        var near = Math.Max(1e-9 * (range.Maximum - range.Minimum), 1e-12);
        Edge? first = null, second = null, arc = null;
        foreach (var edge in made)
        {
            var r = edge.Range;
            if (edge.GeometryKind == closed.GeometryKind && Math.Abs(r.Maximum - middle) <= near && r.Minimum > range.Minimum)
                first = edge;
            else if (edge.GeometryKind == closed.GeometryKind && Math.Abs(r.Minimum - middle) <= near && r.Maximum < range.Maximum)
                second = edge;
            else
                arc = edge;
        }
        // A half the arc uses up to its end is gone from the wire: what is left of the edge starts or ends at the middle
        if (arc is not { } round || made.Count != 1 + (first is null ? 0 : 1) + (second is null ? 0 : 1) || (first is null && second is null))
            throw Unjoined("what is left of the edge isn't one piece of it");
        var trimmed = Piece(first is { } start ? start.Range.Minimum : middle, second is { } end ? end.Range.Maximum : middle);
        var remade = Wire.FromEdges([trimmed, round]);
        if (remade.IsFailure && remade.Diagnostics.Any(d => d.Code == ConstructionDiagnostics.WireNotConnected))
            throw Unjoined("what is left of the edge and the arc don't meet");
        var joined = Failures.Get(remade, () => "wire");
        var placed = joined.Children.ToList();
        if (placed.Count != 2 || !joined.IsClosed)
            throw Unjoined("what is left of the edge and the arc don't close");
        var history = new List<ShapeHistoryEntry>
        {
            new(closed, ShapeHistoryKind.Modified, [placed[0]]),
            new(vertex, ShapeHistoryKind.Generated, [placed[1]]),
        };
        foreach (var arcEnd in ModelHistory.TrackedSubshapes([placed[1]]))
            if (arcEnd.Type == ShapeKind.Vertex)
                history.Add(new(vertex, ShapeHistoryKind.Generated, [arcEnd]));
        history.Add(new(vertex, ShapeHistoryKind.Removed, []));
        return (Wire)joined.MadeBy(ModelHistory.FromHistory(ShapeHistory.Create(history)).KeepingMakers());

        ModelingException Unjoined(string why) =>
            Failures.Expected(ModelingDiagnostics.FilletFailed,
                              $"The corner at {Formatting.Point(at ?? vertex.Point)} can't be filleted with a radius of {Formatting.Number(radius)}: {why}, "
                              + $"within the tolerance of {Formatting.Number(Constants.Tolerance)}. The outline is one closed edge, rounded as two edges "
                              + "that meet at the middle of its length.");
    }

    // The one classifier for failures caught in the wire fillet's kernel steps, as the kernel's 2D fillet has (kernel
    // decision 2884, round 9): OCCT's own failure (a ModelingException carrying the engine's codes other than a fault),
    // which may be judged (a radius that didn't build), against a bug in the port (a kerf.engine-fault, which the kernel's
    // operations give for an exception of a bug's kind they meet), which never is, and always reaches the caller as
    // kerf.engine-fault diagnostics. An exception of a bug's kind thrown as it is (not through a kernel operation's result) is
    // never caught here: it reaches the caller as it was thrown (decision 3034, unit ERR)

    /// <summary>Whether a failure is the kernel's engine failing (an <c>engine.*</c> code), whose words are OCCT's.</summary>
    internal static bool IsEngineFailure(ModelingException e) =>
        e.Diagnostics.Any(d => d.Code.Value.StartsWith("engine.", StringComparison.Ordinal));

    /// <summary>Whether a failure is a bug in the port: a fault in the kernel (<c>kerf.engine-fault</c>).</summary>
    internal static bool IsPortBug(Exception e) => e is ModelingException m && m.Diagnostics.Any(d => d.Code == DiagnosticCode.EngineFault);

    /// <summary>Whether a failure is OCCT's own: the engine failing, not a bug in the port.</summary>
    internal static bool IsOcctFailure(Exception e) => e is ModelingException m && IsEngineFailure(m) && !IsPortBug(m);

    internal static bool IsKernelStepFailure(Exception e) => IsOcctFailure(e) || IsPortBug(e);

    // A bug's diagnostics: a kernel fault's own entries, or the fault diagnostic of an exception of a bug's kind
    private static ImmutableArray<Diagnostic> FaultsOf(Exception e) =>
        [.. ((ModelingException)e).Diagnostics.Where(d => d.Code == DiagnosticCode.EngineFault)];

    /// <summary>
    /// The one composer of the wire fillet's failure, as the kernel's 2D fillet's (kernel decision 2884, round 9): the
    /// asked radius's own failure, <paramref name="own"/>, first; then, where a step after it (<paramref name="tried"/>)
    /// met a fault, a notice saying what was being tried and where, followed by the fault's own entries; with no step
    /// named, the fault's entries follow directly (the radius asked itself met it, which <paramref name="own"/> says).
    /// </summary>
    internal static ModelingException Composed(string own, string? tried, string? where, ImmutableArray<Diagnostic> faults, Exception? inner)
    {
        if (faults.IsDefaultOrEmpty)
            return Failures.Expected(ModelingDiagnostics.FilletFailed, own, inner: inner);
        if (tried is null)
            return Failures.Expected(ModelingDiagnostics.FilletFailed, own, faults, inner);
        var notice = Diagnostic.Error(ModelingDiagnostics.FilletInterrupted,
                                      $"While {tried}{(where is null ? "" : $" at the corner at {where}")}, the kernel met a fault (a bug); its details follow.");
        return Failures.Expected(ModelingDiagnostics.FilletFailed, own, [notice, .. faults], inner);
    }

    /// <summary>
    /// A kernel step of the fillet failing, in plain words after <paramref name="subject"/>: of OCCT's own failures nothing
    /// more is known, so nothing is said of why; a bug in the port says why, so the message says it is one and its
    /// diagnostics follow (kernel decision 2884, rounds 8 and 9). The failure is the inner exception either way.
    /// </summary>
    internal static ModelingException KernelStepFailed(string subject, Exception e) => IsPortBug(e)
        ? Composed($"{subject}: a step of the fillet failed through a fault in the kernel (a bug); its details follow.", null, null, FaultsOf(e), e)
        : Composed($"{subject}: the kernel failed in a step of the fillet without saying why.", null, null, [], e);

    /// <summary>
    /// The wire with the fillet of <paramref name="solution"/>, or why not: its arc shorter than the tolerance
    /// (<c>ShortArc</c>, its length), a trimmed edge shorter than it (<c>Sliver</c>, the edge as it was and what's left),
    /// its pieces not joining (none of these), or a closed wire left open (<c>Unclosed</c>).
    /// </summary>
    private static (Wire? Result, double? ShortArc, (Edge Edge, double Left)? Sliver, bool Unclosed) Built(Wire wire, Corner corner, Solution solution)
    {
        var arc = solution.FilletEdge.Length;
        if (arc < Constants.Tolerance)
            return (null, arc, null, false);
        for (var i = 0; i < solution.TrimmedEdges.Count; i++)
            if (solution.TrimmedEdges[i] is { } trimmed && trimmed.Length < Constants.Tolerance)
                return (null, null, (corner.ConnectedEdges[i], trimmed.Length), false);
        if (Splice(corner, solution) is not { } result)
            return (null, null, null, false);
        return !wire.IsClosed || result.IsClosed ? (result, null, null, false) : (null, null, null, true);
    }

    /// <summary>
    /// The edge at the corner whose far end the fillet's arc runs past, and by how much: from the corner along the edge's
    /// own curve to the arc's end on it, against the edge's length (the kernel's <c>LengthAlong</c>, the measure its 2D
    /// fillet and chamfer use, kernel decision 2884, round 6). Round 5 measured the straight line, which on an arc edge
    /// falls short of the arc and past half a turn isn't monotone. Null where the arc ends short on both.
    /// </summary>
    private static (Edge Edge, double Excess)? Overrun(Corner corner, Solution solution)
    {
        foreach (var edge in corner.ConnectedEdges)
        {
            if (IsClosedEdge(edge))
                continue;
            var end = solution.FilletEdge.Vertices().OrderByDistanceTo(edge)[0].Point;
            if (Kerf.Measurement.MeasureOperations.LengthAlong(edge, corner.Vertex, end) is not { } along)
                continue;
            var excess = along - edge.Length;
            if (excess > Constants.Tolerance * 1e-3)
                return (edge, excess);
        }
        return null;
    }

    /// <summary>
    /// An end of the fillet's arc within the tolerance of a vertex of the wire other than the corner, the vertex, and the
    /// edge at the corner running to it if there is one; null where there is none.
    /// </summary>
    private static (Point3D End, Point3D Vertex, Edge? Edge)? NearEnd(Corner corner, Solution solution)
    {
        foreach (var end in solution.FilletEdge.Vertices())
            foreach (var v in corner.Wire.Vertices())
                if (!v.IsSame(corner.Vertex) && end.Point.DistanceTo(v.Point) < Constants.Tolerance)
                {
                    Edge? edge = corner.ConnectedEdges.FirstOrDefault(e => e.Vertices().Any(w => w.IsSame(v)));
                    return (end.Point, v.Point, edge is { IsDefault: false } found ? found : null);
                }
        return null;
    }

    /// <summary>The corner at <paramref name="vertex"/>; <paramref name="at"/>, where it is in the caller's coordinates
    /// (the vertex's own point by default), names it in the messages.</summary>
    internal static Corner Analyze(Wire wire, Vertex vertex, Point3D? at = null)
    {
        var all = wire.Edges();
        var connected = all.Where(e => e.Vertices().Any(v => v.IsSame(vertex))).ToList();
        var where = Formatting.Point(at ?? vertex.Point);
        if (connected.Count == 0)
            throw new LayerArgumentException($"The vertex at {where} isn't one of the wire's, so there's no corner there to fillet.");
        // A wire's vertex joins one edge at an open end and two elsewhere, unless the wire runs through it more than once
        // (a closed edge's seam, which joins the edge to itself, never comes here: FilletSeam cuts the edge first)
        if (connected.Count != 2)
            throw Failures.Expected(ModelingDiagnostics.FilletFailed, connected.Count > 2
                ? $"The vertex at {where} joins {connected.Count} of the wire's edges, not two, so it isn't a corner that can be filleted."
                : $"The vertex at {where} is an end of the open wire, not a corner between two of its edges, so it can't be filleted.");
        var indices = connected.Select(e => all.ToList().FindIndex(a => a.IsSame(e))).ToList();
        return new Corner(wire, vertex, all, connected, indices);
    }

    /// <summary>
    /// The failure of a radius the fillet couldn't be built with, saying why (its arc shorter than the tolerance, its pieces
    /// not joining, or a closed wire left open), and, where a larger radius is shown to build there, that the radius is
    /// too small, naming it. Larger radii are tried from twice the radius (from the tolerance, for one far below it) up by
    /// doubling, sixteen times at most and no further than a radius too large for the corner. How small a radius builds
    /// depends on the corner (on a square's 1.1e-6 built and 1e-6 didn't; at 15 degrees 1e-5 built and 5e-6 didn't), so
    /// the radius named is one that was built, not a rule, and not said to be the least.
    /// </summary>
    private static ModelingException Unbuilt(Wire wire, Corner corner, double radius, string where, string why)
    {
        var tried = Math.Max(2 * radius, Constants.Tolerance);
        for (var tries = 0; tries < 16; tries++, tried *= 2)
        {
            // A larger radius the kernel fails on is one that didn't build
            Solution? solution;
            bool joined;
            try
            {
                solution = Solve(corner, tried, out _);
                joined = solution is not null && Built(wire, corner, solution).Result is not null;
            }
            catch (Exception e) when (IsPortBug(e))
            {
                // A bug met while trying a larger radius is reported after the asked radius's own failure, not taken as a
                // radius that didn't build, nor put down to the radius asked
                return Composed($"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: {why}.",
                                $"trying a larger radius ({Formatting.Number(tried)})", where, FaultsOf(e), e);
            }
            catch (Exception e) when (IsOcctFailure(e))
            {
                continue;
            }
            if (solution is null)
                break;
            if (joined)
                return Failures.Expected(ModelingDiagnostics.FilletFailed,
                    $"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: {why}. The radius is too small for this "
                    + $"corner: a radius of {Formatting.Number(tried)} was shown to build there.");
        }
        return Failures.Expected(ModelingDiagnostics.FilletFailed,
            $"The corner at {where} can't be filleted with a radius of {Formatting.Number(radius)}: {why}, and no larger radius tried built there.");
    }

    private static bool IsClosedEdge(Edge edge) => edge.FirstVertex.IsSame(edge.LastVertex);

    /// <summary>The closed edge of the wire whose seam is <paramref name="vertex"/>, if the vertex is on that edge alone.</summary>
    private static Edge? ClosedEdgeAt(Wire wire, Vertex vertex)
    {
        var at = wire.Edges().Where(e => e.Vertices().Any(v => v.IsSame(vertex))).ToList();
        return at.Count == 1 && IsClosedEdge(at[0]) ? at[0] : null;
    }

    /// <summary>Whether a closed edge leaves its seam the way it arrives, by its curve's tangents at the two ends, to the
    /// same tolerance as two edges' tangents at a smooth joint.</summary>
    internal static bool SeamIsSmooth(Edge edge)
    {
        if (!edge.TryGetCurve(out var curve, out var range))
            return false;
        var arriving = curve.Derivatives(range.Maximum, 1).FirstDerivative;
        var leaving = curve.Derivatives(range.Minimum, 1).FirstDerivative;
        if (arriving.Magnitude <= Constants.Tolerance || leaving.Magnitude <= Constants.Tolerance)
            return false;
        var (a, l) = (arriving / arriving.Magnitude, leaving / leaving.Magnitude);
        return a.CrossMagnitude(l) <= Constants.Tolerance && a.Dot(l) > 0;
    }

    private static bool EdgeContainsVertex(Edge edge, Vertex vertex)
    {
        var p = vertex.Point;
        var p0 = edge.FirstVertex.Point;
        var p1 = edge.LastVertex.Point;
        return p0.DistanceTo(p) < Constants.Tolerance || p1.DistanceTo(p) < Constants.Tolerance;
    }

    private static List<Edge> SplitEdgeAtVertex(Edge edge, Vertex splitVertex)
    {
        // Non-destructive, as all the modelling layer's Booleans: the inputs' tolerances are left alone
        var split = Failures.Get(TopoUtil.Boolean(BooleanKind.Split, [edge], [splitVertex]), () => "split").Shape;
        return [.. split.SubShapes<Edge>()];
    }

    /// <summary>Whether the two edges at the corner are tangent-continuous there.</summary>
    internal static bool IsTangentContinuous(Corner corner)
    {
        var (e0, e1) = (corner.ConnectedEdges[0], corner.ConnectedEdges[1]);
        var tangent0 = e0.TangentAt(corner.Vertex);
        var tangent1 = e1.TangentAt(corner.Vertex);
        if (tangent0.Cross(tangent1).Magnitude > Constants.Tolerance)
            return false;

        var sampleLength = corner.ConnectedEdges.Min(e => e.Length) * 1e-3;
        sampleLength = Math.Min(sampleLength, corner.ConnectedEdges.Min(e => e.Length * 0.25));
        sampleLength = Math.Max(sampleLength, Constants.Tolerance * 100);

        var reflected = new List<Point3D>();
        foreach (var edge in corner.ConnectedEdges)
        {
            // PositionAt measures the way the edge runs, a reversed edge's too, so its start is the vertex it starts at as it
            // runs (kernel decision 3654): taken by its curve's own start, a reversed edge was sampled at its far end
            var samplePoint = edge.FirstVertex.IsSame(corner.Vertex)
                ? edge.PositionAt(sampleLength, PositionMode.Length)
                : edge.PositionAt(edge.Length - sampleLength, PositionMode.Length);
            reflected.Add((corner.Vertex.Point.ToVector() * 2 - samplePoint.ToVector()).ToPoint());
        }
        return Math.Min(e1.DistanceTo(reflected[0]), e0.DistanceTo(reflected[1])) <= Math.Max(Constants.Tolerance * 10, sampleLength * 0.25);
    }

    /// <summary>
    /// The fillet from the Geom2dGcc_Circ2d2TanRad tangent-arc solver, or null where there is none, <paramref name="none"/>
    /// then saying why. A corner's fillet is where a circle that grows from the corner, touching both edges, comes to the
    /// radius (decision 84508). So its arc runs on from one edge to the other as the wire does; goes no further than half
    /// a turn, past which such a circle is shrinking again and met the radius nearer the corner; and has nothing of the edges it
    /// cuts away inside its circle, which couldn't have grown through them. Of several, the one nearest the corner if it is
    /// one of these, or else the one that cuts least away.
    /// </summary>
    internal static Solution? Solve(Corner corner, double radius, out string none)
    {
        none = "";
        var (arcs, anyTouches) = ConstrainedSolvers.ArcsRunningOn(corner.ConnectedEdges[0], corner.ConnectedEdges[1], corner.Vertex.Point, radius);
        if (arcs.Count == 0)
        {
            none = anyTouches
                ? "arcs of that radius touch both of its edges, but none runs on from one to the other: each would turn back "
                  + "along an edge, leaving a cusp there. A smaller radius may build."
                : "no arc of that radius touches both of its edges within their lengths, so the radius is too large for them "
                  + "(a fillet already made at an edge's other end leaves less of it).";
            return null;
        }
        var nearest = new ShapeList<Edge>(arcs.Select(a => a.Arc)).OrderByDistanceTo(corner.Vertex)[0];
        var first = arcs.First(a => a.Arc.IsSame(nearest));
        if ((Fits(first) ? first : arcs.Where(Fits).MinBy(a => a.Cut.Value.Length)) is not { } found)
        {
            none = "arcs of that radius run on from one of its edges to the other, but none found fits in the corner: the nearest "
                   + (TurnsPastHalf(first)
                       ? $"would go {Formatting.Number(Math.Round(first.Sweep * 180 / Math.PI, 1))} degrees round, more than half a turn"
                       : $"would have some of the edges it cuts away inside its circle, by {first.Cut.Value.Inside.ToString("G3", System.Globalization.CultureInfo.InvariantCulture)}")
                   + ". A smaller radius may build.";
            return null;
        }
        var (arc, onFirst, onSecond) = (found.Arc, found.OnFirst, found.OnSecond);

        var trimmed = new List<Edge?>();
        foreach (var (connected, contact) in corner.ConnectedEdges.Zip([onFirst, onSecond]))
        {
            var other = connected.Vertices().First(v => !v.IsSame(corner.Vertex));
            // The end of the arc that touches this edge: the other may lie on it too, where the edges cross
            var filletVertex = arc.Vertices().OrderByDistanceTo(contact)[0];
            var pnt = filletVertex.Point;
            var splitVertex = Vertex.VertexAt(pnt);
            // A copy is split, as build123d splits a deepcopy, so the pieces share nothing with the wire: the identity
            // applied with its geometry copied (BRepBuilderAPI_Transform with copy) rebuilds the edge throughout
            var copied = Failures.Get(connected.Transformed(Transform3D.Identity, copyGeometry: true), () => "copy").Shape;
            var pieces = SplitEdgeAtVertex((Edge)copied, splitVertex);
            var otherV = (Vertex)other;
            var cornerV = (Vertex)corner.Vertex;
            trimmed.Add(pieces.Where(e => EdgeContainsVertex(e, otherV) && !EdgeContainsVertex(e, cornerV)).Select(e => (Edge?)e).FirstOrDefault());
        }
        return new Solution(trimmed, arc);
    }

    // Between parallel edges the arc is half a turn, give or take what the solver leaves
    private static bool TurnsPastHalf(ConstrainedSolvers.CornerArc arc) => arc.Sweep > Math.PI + 1e-4;

    private static bool Fits(ConstrainedSolvers.CornerArc arc) => !TurnsPastHalf(arc) && arc.Cut.Value.Inside <= Constants.Tolerance;

    /// <summary>
    /// The wire with the two edges at the corner trimmed and the fillet between them, carrying the record of the corner: the
    /// vertex removed, the edges beside it trimmed, the arc generated from the vertex, and every other edge modified into
    /// the copy <c>BRepBuilderAPI_MakeWire</c> makes of it; null where the pieces don't join into a wire of them all.
    /// </summary>
    private static Wire? Splice(Corner corner, Solution solution)
    {
        var edges = corner.AllEdges.Select(e => (Edge?)e).ToList();
        // Which original edge each entry came from, for the record
        var sources = corner.AllEdges.Select(e => (Shape?)e).ToList();
        var history = new List<ShapeHistoryEntry>();

        var toRemove = new HashSet<int>();
        for (int i = 0; i < solution.TrimmedEdges.Count; i++)
        {
            var index = corner.ConnectedEdgeIndices[i];
            var original = corner.ConnectedEdges[i];
            if (solution.TrimmedEdges[i] is not { } trimmed)
            {
                toRemove.Add(index);
                history.Add(new(original, ShapeHistoryKind.Removed, []));
                continue;
            }
            // Flip any edge reversed by the trim
            edges[index] = trimmed.Orientation != original.Orientation ? (Edge)trimmed.Reversed() : trimmed;
        }

        // The insert index, in the original index space
        int n = edges.Count;
        var (i0, i1) = (corner.ConnectedEdgeIndices[0], corner.ConnectedEdgeIndices[1]);
        var insertIndex = i1 == (i0 + 1) % n ? i0 + 1 : i1 + 1;
        foreach (var index in toRemove.OrderByDescending(i => i))
        {
            edges.RemoveAt(index);
            sources.RemoveAt(index);
            if (index < insertIndex)
                insertIndex--;
        }
        edges.Insert(insertIndex, solution.FilletEdge);
        sources.Insert(insertIndex, null);   // the arc comes from the vertex, not an edge

        // MakeWire copies each edge so neighbours share vertices: record each as the finished wire places it
        var cornerVertex = corner.Vertex;
        // BRepBuilderAPI_MakeWire, the edges added one by one
        var joined = Wire.FromEdges(edges.Select(e => e!.Value));
        // Pieces that don't join, or that MakeWire merges into fewer edges, are a fillet too near the corner for the
        // tolerance: null, for the caller to say so
        if (joined.IsFailure && joined.Diagnostics.Any(d => d.Code == ConstructionDiagnostics.WireNotConnected))
            return null;
        var made = Failures.Get(joined, () => "wire");
        // The edges as the finished wire holds them, in the order added: a later merge may have moved or enlarged an
        // earlier edge's vertex, which native OCCT does in place and Kerf in a copy of the wire built so far
        var placedEdges = made.Children.ToList();
        if (placedEdges.Count != edges.Count)
            return null;
        for (int i = 0; i < edges.Count; i++)
        {
            var placed = placedEdges[i];
            if (sources[i] is not { } source)
            {
                history.Add(new(cornerVertex, ShapeHistoryKind.Generated, [placed]));
                foreach (var arcEnd in ModelHistory.TrackedSubshapes([placed]))
                    if (arcEnd.Type == ShapeKind.Vertex)
                        history.Add(new(cornerVertex, ShapeHistoryKind.Generated, [arcEnd]));
            }
            else
            {
                if (!placed.IsSame(source))
                    history.Add(new(source, ShapeHistoryKind.Modified, [placed]));
                OneD.RecordMatchingVertices(history, source, placed);
            }
        }
        history.Add(new(cornerVertex, ShapeHistoryKind.Removed, []));
        return (Wire)made.MadeBy(ModelHistory.FromHistory(ShapeHistory.Create(history)).KeepingMakers());
    }
}
