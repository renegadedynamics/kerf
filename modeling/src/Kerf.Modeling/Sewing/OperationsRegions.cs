using System.Collections.Immutable;
using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

public static partial class Operations
{
    // ---- make_regions (Kerf's own: Fusion's profiles; build123d has none) ----

    /// <summary>
    /// Every bounded region that curves in one plane enclose, each a face of the Sketch: the curves may be open or closed,
    /// cross, overlap, divide one another and have tails (Fusion's "profiles"). A curve that divides a region makes two
    /// faces, and two crossing circles three; a closed curve inside a region makes a face of its own and a hole in the
    /// region round it. The faces are in a stable order: by area, largest first, then by their centres' x and then y in the
    /// plane, each rounded (areas to a billionth of the largest, positions to <see cref="Constants.Tolerance"/>), so a
    /// selector over them gives the same answer every time. Each face's normal is the plane's: up for curves in XY. A face
    /// has only the edges that divide it from another face or the outside: pieces of curves that bound nothing are left out,
    /// and edges on one line, circle or spline that meet where no other edge does are joined into one.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Curves that bound no region at all (tails, stray lines, a line from an outline to a hole inside it) are left out with
    /// the warning <see cref="ModelingDiagnostics.CurvesEncloseNothing"/>, whose shapes they are and whose message gives their
    /// ends. A curve part of which bounds a region (a line that runs on past a frame) isn't named.
    /// </para>
    /// <para>
    /// It fails with <see cref="ModelingDiagnostics.RegionsNotPlanar"/> for curves that aren't in one plane, or not in
    /// <paramref name="frame"/>, naming them, and with <see cref="ModelingDiagnostics.NoRegions"/> where they enclose nothing.
    /// A curve is in the plane within its own tolerance and the face's (about 2e-7 for curves Kerf makes); ends meet within
    /// their vertices' tolerances (1e-7 each for curves Kerf makes), so a gap of 1e-8 closes and one of 1e-5 doesn't: the
    /// curve that doesn't reach is a tail, and named as one.
    /// </para>
    /// <para>
    /// The regions are found by splitting a plane face larger than the curves by them (the kernel's <c>Split</c>, OCCT's
    /// general fuse and <c>BOPAlgo_BuilderFace</c>) and keeping the faces it doesn't reach the edge of. A free-form curve
    /// (a spline, a Bézier curve, an offset) is first cut where it turns through a right angle, so one that crosses itself is
    /// split where it does, which the general fuse alone doesn't do.
    /// </para>
    /// <para>
    /// <b>How sure</b> (<see cref="ModelShape.Assurance"/>, decision 84501): Exact for flat faces of lines and arcs that lie on the
    /// curves given and meet to rounding. Otherwise Unverified, the reason saying why; <see cref="ModelShape.Verify"/> then
    /// proves the edges where they are still pieces of the curves given.
    /// </para>
    /// </remarks>
    /// <param name="curves">Edges, wires or curves (a compound of them too).</param>
    /// <param name="frame">The plane the curves lie in; null finds it from them. Its normal is the faces'.</param>
    /// <exception cref="ArgumentNullException"><paramref name="curves"/> or one of them is null.</exception>
    /// <exception cref="ArgumentException">An object isn't an edge, wire or curve.</exception>
    public static Result<Sketch> FindRegions<T>(IEnumerable<T> curves, Frame3D? frame = null) where T : struct, IShape =>
        FindRegionsOf(Shapes(curves), [], frame, () => Assured.Selected(curves));

    /// <inheritdoc cref="FindRegions{T}(IEnumerable{T}, Frame3D?)"/>
    /// <remarks>
    /// Tags on the vertices and edges of the curves given as objects (a <see cref="Curve"/> from a constrained sketch's
    /// solution, or one tagged with <c>WithTag</c>) are carried to the faces' (decision 3404): every piece of a tagged edge
    /// carries its tags, and a vertex where tagged ends meet carries all of theirs; edges aren't joined across a tagged
    /// vertex. A tagged vertex or edge in none of the faces (a tail) is warned of with
    /// <see cref="ModelingDiagnostics.TagLost"/>, and changes nothing of them. Tags travel on objects: kernel edges and wires
    /// carry none, so a tagged curve's edges (<c>curve.Edges()</c>, or a constrained sketch's <c>SketchSolution.Edges()</c>)
    /// take none to the faces. Give the <see cref="Curve"/> itself (<c>SketchSolution.ToCurve</c>, of the ids wanted); a
    /// tag asked of a result made from kernel edges says so.
    /// </remarks>
    public static Result<Sketch> FindRegions(IEnumerable<IShape> curves, Frame3D? frame = null)
    {
        var given = Listed(curves);
        return FindRegionsOf(Shapes(given), given, frame, () => Assured.Inputs(given));
    }

    /// <inheritdoc cref="FindRegions(IEnumerable{IShape}, Frame3D?)"/>
    public static Result<Sketch> FindRegions(IShape curves, Frame3D? frame = null) => FindRegions(Single(curves), frame);

    private static Result<Sketch> FindRegionsOf(IEnumerable<Shape> curves, List<IShape> given, Frame3D? frame, Action takeIn) =>
        Failures.Carrying(() =>
        {
            LayerArgumentNullException.ThrowIfNull(curves);
            var inputs = new List<(Shape Curve, Edge[] Edges)>();
            foreach (var item in curves)
            {
                if (item.IsDefault)
                    throw new LayerArgumentNullException(nameof(curves), "A curve is null.");
                if (item.IsEdge())
                    inputs.Add((item, [(Edge)item]));
                else if ((item.IsWire() || item.IsCompound()) && item.AllFaces().Length == 0)
                    inputs.Add((item, [.. item.AllEdges()]));
                else
                    throw new LayerArgumentException($"Unable to make regions from a {TopoUtil.KindName(item)}", nameof(curves));
            }
            if (inputs.All(i => i.Edges.Length == 0))
                return Result<Sketch>.Failure(Diagnostic.Error(ModelingDiagnostics.NoRegions, "There are no curves to make regions from."));

            // A line or arc too short for the tolerance is an edge with no curve: it can't bound a region, so it takes no part
            // and is named with the others that enclose nothing
            var all = inputs;
            inputs = [.. all.Select(i => (i.Curve, i.Edges.Where(e => e.TryGetCurve(out _, out _)).ToArray()))];
            if (inputs.All(i => i.Edges.Length == 0))
                return Result<Sketch>.Failure(Diagnostic.Error(ModelingDiagnostics.NoRegions,
                    inputs.Count == 1 ? "The curve encloses no region: it is shorter than the tolerance."
                        : $"The {Counted(inputs.Count, "curve")} enclose no region: all are shorter than the tolerance."));

            var found = RegionPlane(inputs, frame);
            if (!found.TryKeep(out var surface))
                return Result<Sketch>.Failure(found.Diagnostics);

            // Each curve's edges, free-form ones cut where they turn through a right angle, with the curve each piece is of
            var pieces = new List<(Edge Edge, int Curve)>();
            // The tags on what was given, and each tagged edge and vertex's pieces where it was cut (decision 3404)
            var tagged = TaggedSources(given);
            var cut = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
            for (int i = 0; i < inputs.Count; i++)
                foreach (var edge in inputs[i].Edges)
                {
                    var edgePieces = UnlooppedPieces(edge).ToList();
                    foreach (var piece in edgePieces)
                        pieces.Add((piece, i));
                    if (tagged.Count > 0 && (edgePieces.Count != 1 || !edgePieces[0].IsSame(edge)))
                        NoteCut(cut, edge, edgePieces);
                }

            var (sheet, border) = RegionSheet(surface, pieces.Select(p => p.Edge));
            var first = SplitSheet(sheet, [.. pieces.Select(p => (Shape)p.Edge)]);
            if (!first.TryKeep(out var split))
                return Result<Sketch>.Failure(first.Diagnostics);

            var graph = ShapeGraph.Of(split.Shape);
            var dividing = new HashSet<Shape>(ShapeComparer.Same);
            foreach (var edge in graph.OfType(ShapeKind.Edge))
                if (graph.Ancestors(edge, ShapeKind.Face).Distinct(ShapeComparer.Same).Count() == 2)
                    dividing.Add(edge);
            var regions = Regions(split.Shape, border);

            // A curve none of whose pieces divides two faces bounds nothing
            var bounding = new bool[inputs.Count];
            foreach (var (piece, curve) in pieces)
            {
                var images = split.History.Modified(piece);
                if (images.Count == 0 ? dividing.Contains(piece) : images.Any(dividing.Contains))
                    bounding[curve] = true;
            }
            var warnings = ImmutableArray<Diagnostic>.Empty;
            var stray = Enumerable.Range(0, inputs.Count).Where(i => !bounding[i] && all[i].Edges.Length > 0).ToList();
            if (stray.Count > 0)
                warnings = [Diagnostic.Warning(ModelingDiagnostics.CurvesEncloseNothing,
                    $"{Counted(stray.Count, "curve")} {(stray.Count == 1 ? "encloses" : "enclose")} nothing and {(stray.Count == 1 ? "was" : "were")} left out: "
                    + string.Join("; ", stray.Select(i => DescribeCurve(i, all[i].Edges))) + ".")
                    .WithShapes(stray.Select(i => inputs[i].Curve))];

            if (regions.Count == 0)
                return Result<Sketch>.Failure(Diagnostic.Error(ModelingDiagnostics.NoRegions,
                    $"The {Counted(inputs.Count, "curve")} enclose no region: no closed loop is made of them."), warnings);

            // What each tagged vertex and edge given became, step by step: cut, split, in a region (decision 3404)
            var traced = new RegionImages(cut);
            if (tagged.Count > 0)
                traced.Then(split.History, Compound.Create(regions.Select(f => (Shape)f)));

            // A region holding edges that divide nothing from it (a tail inside it, a line joining its outline to a hole) is
            // made again from the edges that do, which keeps every face as it was without them
            if (regions.Any(f => f.AllEdges().Any(e => !dividing.Contains(e))))
            {
                var again = SplitSheet(sheet, [.. dividing.Where(e => !border.Contains(e))]);
                if (!again.TryKeep(out var clean))
                    return Result<Sketch>.Failure(again.Diagnostics);
                regions = Regions(clean.Shape, border);
                if (tagged.Count > 0)
                    traced.Then(clean.History, Compound.Create(regions.Select(f => (Shape)f)));
            }

            // Edges on one line, circle or spline that meet where no other edge does are joined: a tail's end on a frame's side,
            // the pieces a free-form curve was cut into. Not across a tagged vertex, nor a tagged edge's ends, so what the tags
            // are on stays (decision 3404); untagged curves are joined as ever
            var regionsJoined = tagged.Count == 0 ? RegionEdgesJoined : RegionEdgesJoined with { KeptShapes = [.. traced.KeptVertices(tagged)] };
            var joined = Compound.Create(regions.Select(f => (Shape)f)).Simplify(regionsJoined);
            if (!joined.TryKeep(out var unified))
                return Result<Sketch>.Failure(joined.Diagnostics);

            var faces = Ordered(unified.Shape.AllFaces(), surface);
            // How sure they are, from what came out and what was given (decision 84501)
            takeIn();
            OutlineAssurance.State(faces, [.. inputs.SelectMany(i => i.Edges)]);
            // A step of its own, so what is made from the faces and their edges can be asked about (decision 2762)
            var sketch = (Sketch)new Sketch(faces).MadeFromCurves("FindRegions");
            if (tagged.Count > 0)
            {
                traced.Then(unified.History, unified.Shape);
                sketch = CarryTags(sketch, tagged, traced.Of, "FindRegions", ref warnings,
                    "the curve it was on is in none of the faces FindRegions made: it encloses nothing");
            }
            else
                sketch = UntaggedFromEdges(sketch, given, "FindRegions");
            var report = Compound.Create(faces.Select(f => (Shape)f)).Validate();
            return report.IsValid
                ? Result<Sketch>.Success(sketch, warnings)
                : Result<Sketch>.Invalid(sketch, report.ToDiagnostic("The regions"), warnings);
        });

    private static readonly SimplifyOptions RegionEdgesJoined = new() { MergeEdges = true, MergeFaces = false, ConcatBSplines = true, CheckResult = false };

    // The split keeps every piece apart (no unifying, which would join them again) and is checked at the end, once
    private static readonly BooleanOptions RegionSplit = new() { Simplify = false, CheckResult = false };

    private static Result<ShapeWithHistory<Shape>> SplitSheet(Face sheet, IReadOnlyList<Shape> edges) =>
        BooleanOperations.Split([sheet], edges, RegionSplit);

    // The faces of a split that don't reach the sheet's border
    private static List<Face> Regions(Shape split, HashSet<Shape> border) =>
        [.. split.AllFaces().Where(f => !f.AllEdges().Any(e => border.Contains(e)))];

    // ---- tags (decision 3404) ----

    // Where nothing given carried tags and some of it was kernel edges or wires, which carry none, a result that says so when
    // a tag is asked of it: the likeliest mistake is giving a tagged curve's edges, not the curve (decision 3404)
    private static Sketch UntaggedFromEdges(Sketch sketch, List<IShape> given, string step) =>
        given.Count > 0 && given.All(g => g is ModelShape)
            ? sketch
            : (Sketch)sketch.WithTagTable(TagTable.Untagged(sketch.ShapeHeld,   // not taken in: it is what the step makes
                $"{step} was given kernel edges or wires, which carry no tags: give it the tagged Curve itself (a constrained "
                + "sketch's SketchSolution.ToCurve, of the ids wanted), not its edges, for its tags to reach the faces."));

    // The tagged objects given, each with its shape as given and its tags
    private static List<(Shape Here, TagTable Table)> TaggedSources(IEnumerable<IShape> given) =>
        [.. given.OfType<ModelShape>().Select(m => (m.TagsHere, m)).Where(t => t.TagsHere is { Placed.Count: > 0 } || t.TagsHere is { Lost.Count: > 0 } || t.TagsHere is { Marks.Count: > 0 })
                 .Select(t => (t.m.Shape, t.TagsHere!))];

    // An edge cut into pieces, and its end vertices to the pieces' vertices at them
    private static void NoteCut(Dictionary<Shape, List<Shape>> cut, Edge edge, List<Edge> pieces)
    {
        cut[edge] = [.. pieces.Select(p => (Shape)p)];
        foreach (var vertex in edge.Vertices())
        {
            var at = vertex.Point;
            double within = Math.Max(vertex.Tolerance, Constants.Tolerance);
            var ends = pieces.SelectMany(p => p.Vertices()).Where(v => v.Point.DistanceTo(at) <= within)
                             .Select(v => (Shape)v).Distinct(ShapeComparer.Same).ToList();
            if (!cut.TryGetValue(vertex, out var had))
                cut[vertex] = ends;
            else
                had.AddRange(ends.Where(e => !had.Any(h => h.IsSame(e))));
        }
    }

    /// <summary>
    /// What became of the vertices and edges a region step was given, through its stages: each stage's record (its
    /// <c>Modified</c> answers) and what is left in its result; a sub-shape neither modified nor left is gone.
    /// </summary>
    private sealed class RegionImages(Dictionary<Shape, List<Shape>> cut)
    {
        private readonly List<(ShapeHistory History, HashSet<Shape> Left)> _stages = [];

        internal void Then(ShapeHistory history, Shape result)
        {
            var left = new HashSet<Shape>(ShapeComparer.Same);
            foreach (var kind in (ShapeKind[])[ShapeKind.Vertex, ShapeKind.Edge])
                foreach (var sub in TopoUtil.Entities(result, kind))
                    left.Add(sub);
            _stages.Add((history, left));
        }

        internal IReadOnlyList<Shape> Of(Shape given) => Through(given, _stages.Count);

        // Through the first `stages` stages
        private List<Shape> Through(Shape given, int stages)
        {
            List<Shape> now = cut.TryGetValue(given, out var pieces) ? [.. pieces] : [given];
            for (int i = 0; i < stages; i++)
            {
                var (history, left) = _stages[i];
                var next = new List<Shape>();
                foreach (var sub in now)
                {
                    var modified = history.Modified(sub);
                    foreach (var made in modified.Count > 0 ? modified.Where(left.Contains) : left.Contains(sub) ? [sub] : [])
                        if (!next.Any(n => n.IsSame(made)))
                            next.Add(made);
                }
                now = next;
            }
            return now;
        }

        /// <summary>
        /// The vertices, so far, of what the tags are on and is in the regions: tagged vertices in them, and the ends of tagged
        /// edges with a piece in them. A tag on what the regions leave out (a tail) is lost and changes nothing of them.
        /// </summary>
        internal IEnumerable<Shape> KeptVertices(List<(Shape Here, TagTable Table)> tagged)
        {
            var kept = new List<Shape>();
            foreach (var (here, table) in tagged)
                foreach (var key in table.Placed.Values.SelectMany(k => k))
                {
                    var sub = table.HereOf(here, key);
                    IEnumerable<Shape> vertices = sub.Type == ShapeKind.Vertex ? [sub]
                        : sub.Type == ShapeKind.Edge && Through(sub, _stages.Count).Count > 0 ? sub.Vertices().Select(v => (Shape)v) : [];
                    foreach (var vertex in vertices)
                        foreach (var image in Through(vertex, _stages.Count))
                            if (image.Type == ShapeKind.Vertex && !kept.Any(k => k.IsSame(image)))
                                kept.Add(image);
                }
            return kept;
        }
    }

    // The sketch with the tags of what it was made from carried to its vertices and edges, and a warning for each tag that
    // is on nothing of it
    private static Sketch CarryTags(Sketch sketch, List<(Shape Here, TagTable Table)> tagged, Func<Shape, IReadOnlyList<Shape>> images, string step,
                                    ref ImmutableArray<Diagnostic> warnings, string lostWhy)
    {
        Shape result = sketch.ShapeHeld;   // not taken in: it is what the step makes, not what it was given
        var own = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var kind in (ShapeKind[])[ShapeKind.Vertex, ShapeKind.Edge])
            foreach (var sub in TopoUtil.Entities(result, kind))
                own.Add(sub);
        var table = TagTable.Through(tagged, s => [.. images(s).Where(own.Contains)], result, (_, _) => lostWhy, out var lost);
        if (lost.Count > 0)
        {
            var tags = lost.Select(l => l.Tag).ToList();
            warnings = warnings.Add(Diagnostic.Warning(ModelingDiagnostics.TagLost,
                    $"{step} made no face holding what {(tags.Count == 1 ? "the tag" : "the tags")} {string.Join(", ", tags.Select(t => $"\"{t}\""))} "
                    + $"{(tags.Count == 1 ? "was" : "were")} on, so {(tags.Count == 1 ? "it is" : "they are")} on nothing of the result: {lostWhy}.")
                .WithIds(tags).WithShapes(lost.SelectMany(l => l.Gone)));
        }
        return (Sketch)sketch.WithTagTable(table);
    }

    // ---- the plane ----

    // The plane the curves lie in, its normal the faces': the given one, or the one found from them, facing up (or, in a
    // vertical plane, towards +y, then +x)
    private static Result<Plane3D> RegionPlane(List<(Shape Curve, Edge[] Edges)> inputs, Frame3D? given)
    {
        Plane3D plane;
        string whose;
        if (given is not null)
        {
            plane = new Plane3D(new CoordinateSystem(given.Value));
            whose = "the plane given";
        }
        else if (Compound.Create(inputs.SelectMany(i => i.Edges).Select(e => (Shape)e)).TryFindSurface(-1, out var surface, planarOnly: true)
                 && surface is PlaneSurface found)
        {
            plane = Upward(found.Plane);
            whose = "the plane found from the curves";
        }
        else
        {
            // No plane holds them all: they lie on one line, or some are off the plane the first ones make
            if (FirstPlane(inputs) is not { } first)
                return Result<Plane3D>.Failure(Diagnostic.Error(ModelingDiagnostics.NoRegions,
                    "The curves lie on one line, so they enclose no region."));
            plane = first;
            whose = "the plane of the first curves";
        }

        var off = Enumerable.Range(0, inputs.Count).Where(i => inputs[i].Edges.Any(e => !InPlane(e, plane))).ToList();
        if (off.Count == 0)
            return Result<Plane3D>.Success(plane);
        return Result<Plane3D>.Failure(Diagnostic.Error(ModelingDiagnostics.RegionsNotPlanar,
            $"{Counted(off.Count, "curve")} {(off.Count == 1 ? "isn't" : "aren't")} in {whose}: "
            + string.Join("; ", off.Select(i => DescribeCurve(i, inputs[i].Edges))) + ".")
            .WithShapes(off.Select(i => inputs[i].Curve)));
    }

    private static Plane3D Upward(Plane3D plane)
    {
        var n = plane.Axis.Direction;
        double t = Constants.Tolerance;
        bool flip = Math.Abs(n.Z) > t ? n.Z < 0 : Math.Abs(n.Y) > t ? n.Y < 0 : n.X < 0;
        return flip ? new Plane3D(plane.Origin, -n) : plane;
    }

    // The plane of the first curve that has one of its own, or of the first two lines that aren't on one line, facing up
    private static Plane3D? FirstPlane(List<(Shape Curve, Edge[] Edges)> inputs)
    {
        var edges = inputs.SelectMany(i => i.Edges).ToList();
        for (int n = 1; n <= edges.Count; n++)
        {
            if (Compound.Create(edges.Take(n).Select(e => (Shape)e)).TryFindSurface(-1, out var surface, planarOnly: true)
                && surface is PlaneSurface found)
                return Upward(found.Plane);
        }
        return null;
    }

    // Whether an edge lies in the plane within its tolerance and a face's, at points along it
    private static bool InPlane(Edge edge, Plane3D plane)
    {
        double tolerance = Math.Max(edge.Tolerance, Tolerances.Linear) + Tolerances.Linear;
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return false;
        const int samples = 32;
        for (int k = 0; k <= samples; k++)
            if (plane.DistanceTo(curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / samples)) > tolerance)
                return false;
        return true;
    }

    // ---- the sheet the curves split ----

    // A rectangle on the plane, wider than the curves by their size on every side, and its edges
    private static (Face Sheet, HashSet<Shape> Border) RegionSheet(Plane3D plane, IEnumerable<Edge> edges)
    {
        var box = Kerf.Measurement.MeasureOperations.Bounds(Compound.Create(edges.Select(e => (Shape)e)), optimal: false).ValueOrFailure();
        var origin = plane.Origin;
        Direction3D x = plane.XAxis.Direction, y = plane.YAxis.Direction;
        double uMin = double.MaxValue, uMax = double.MinValue, vMin = double.MaxValue, vMax = double.MinValue;
        foreach (var corner in Corners(box.Minimum, box.Maximum))
        {
            var d = corner - origin;
            double u = d.Dot(x), v = d.Dot(y);
            (uMin, uMax, vMin, vMax) = (Math.Min(uMin, u), Math.Max(uMax, u), Math.Min(vMin, v), Math.Max(vMax, v));
        }
        double pad = Math.Max(Math.Max(uMax - uMin, vMax - vMin), 1);
        (uMin, uMax, vMin, vMax) = (uMin - pad, uMax + pad, vMin - pad, vMax + pad);
        Point3D At(double u, double v) => origin + u * x.ToVector() + v * y.ToVector();
        var wire = Wire.Polygon([At(uMin, vMin), At(uMax, vMin), At(uMax, vMax), At(uMin, vMax)], closed: true).ValueOrFailure();
        var sheet = Face.FromPlane(plane, wire).ValueOrFailure();
        return (sheet, new HashSet<Shape>(sheet.AllEdges().Select(e => (Shape)e), ShapeComparer.Same));
    }

    private static IEnumerable<Point3D> Corners(Point3D min, Point3D max)
    {
        foreach (double cx in (double[])[min.X, max.X])
            foreach (double cy in (double[])[min.Y, max.Y])
                foreach (double cz in (double[])[min.Z, max.Z])
                    yield return new Point3D(cx, cy, cz);
    }

    // ---- curves that cross themselves ----

    // A plane curve that turns through less than half a turn can't cross itself (the loop between the two passes through
    // a crossing turns through more), so a free-form one is cut where it has turned through a right angle. Lines and
    // conics are left whole: they can't cross themselves, and the general fuse splits them where others cross them
    private static IEnumerable<Edge> UnlooppedPieces(Edge edge)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null
            || curve.Kind is CurveKind.Line or CurveKind.Circle or CurveKind.Ellipse or CurveKind.Hyperbola or CurveKind.Parabola)
            return [edge];

        const int samples = 256;
        var cuts = new List<double>();
        double turned = 0;
        Vector3D? before = null;
        for (int k = 0; k <= samples; k++)
        {
            double t = range.Minimum + (range.Maximum - range.Minimum) * k / samples;
            var tangent = curve.Derivative(t, 1);
            if (tangent.Magnitude < Tolerances.Linear)
                continue;
            if (before is { } b)
            {
                turned += b.AngleTo(tangent).Radians;
                if (turned >= Math.PI / 2 && k < samples)
                {
                    cuts.Add(t);
                    turned = 0;
                }
            }
            before = tangent;
        }
        if (cuts.Count == 0)
            return [edge];

        double[] ends = [range.Minimum, .. cuts, range.Maximum];
        var pieces = new List<Edge>(ends.Length - 1);
        for (int k = 0; k + 1 < ends.Length; k++)
            if (Edge.FromCurve(curve, new Interval(ends[k], ends[k + 1])).TryKeep(out var piece))
                pieces.Add(piece);
            else
                return [edge];
        return pieces;
    }

    // ---- order and messages ----

    // By area, largest first, then by the centre's x and y in the plane, each rounded so the order doesn't hang on the last
    // digits of equal areas; the order they came in breaks a tie
    private static List<Face> Ordered(IEnumerable<Face> faces, Plane3D plane)
    {
        var measured = faces.Select(f => (Face: f, Area: f.Area, Centre: f.Center())).ToList();
        double step = Math.Max(measured.Max(m => m.Area), double.Epsilon) * 1e-9;
        var origin = plane.Origin;
        Direction3D x = plane.XAxis.Direction, y = plane.YAxis.Direction;
        return [.. measured
            .OrderByDescending(m => Math.Round(m.Area / step))
            .ThenBy(m => Math.Round((m.Centre - origin).Dot(x) / Constants.Tolerance))
            .ThenBy(m => Math.Round((m.Centre - origin).Dot(y) / Constants.Tolerance))
            .Select(m => m.Face)];
    }

    private static string Counted(int n, string what) => n == 1 ? $"1 {what}" : $"{n} {what}s";

    // "curve 3, from (40, 10, 0) to (50, 10, 0)", or "closed, through (…)"
    private static string DescribeCurve(int index, Edge[] edges)
    {
        if (edges.Length == 0)
            return $"curve {index + 1}, with no edges";
        // One too short for the tolerance has no curve, and its vertices are all there is of it
        if (edges.Any(e => !e.TryGetCurve(out _, out _)))
            return $"curve {index + 1}, shorter than the tolerance{(edges[0].Vertices() is { Count: > 0 } at ? $", at {Format(at[0].Point)}" : "")}";
        Point3D start = edges[0].StartPoint(), end = edges[^1].EndPoint();
        return start.DistanceTo(end) <= Constants.Tolerance
            ? $"curve {index + 1}, closed, through {Format(start)}"
            : $"curve {index + 1}, from {Format(start)} to {Format(end)}";
    }

    private static string Format(Point3D p) =>
        string.Create(CultureInfo.InvariantCulture, $"({Rounded(p.X)}, {Rounded(p.Y)}, {Rounded(p.Z)})");

    private static double Rounded(double value) => Math.Round(value, Constants.ToleranceDigits) is var r && r == 0 ? 0 : r;
}
