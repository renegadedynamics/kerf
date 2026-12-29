// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The check behind "a fillet whose edges cross fails" (decision 2123; OCCT #1570): a result that passes the validity check
/// with two of its edges crossing, which only the Booleans' self-interference check would find. This asks the same
/// question of fewer pairs: only an edge of a face the operation made or trimmed can have been made to cross anything, so
/// those edges are checked against every edge of the result, boxes first, and the pairs of edges the operation left alone
/// aren't asked at all; it stops at the first crossing.
/// </summary>
/// <remarks>
/// A pair is asked as <c>BOPAlgo_CheckerSI</c>'s edge level asks it (<c>BOPAlgo_PaveFiller::PerformEE</c>): each edge on
/// its shrunk range (the part outside its vertices' tolerance spheres, as <c>IntTools_ShrunkRange</c> finds it), through
/// <c>IntTools_EdgeEdge</c>. A point the two have in common counts when its common range lies clear of both edges' ends:
/// one that reaches an end is the edges leaving a vertex together, within tolerance, or a vertex of one on the other,
/// which the validity check allows and the filler reports under other kinds. Two edges between the same vertices that
/// coincide along their length count too. An edge whose shrunk range is empty (a micro edge) is passed over, as the filler
/// passes it over.
/// </remarks>
internal static class EdgeCrossings
{
    /// <summary>
    /// The error if two edges of <paramref name="result"/> cross where the operation on <paramref name="input"/> could have
    /// made them (the edges of faces that aren't the input's), naming the edges, or null.
    /// </summary>
    /// <param name="input">The shape the operation was made on.</param>
    /// <param name="result">What it made.</param>
    /// <param name="what">What to call the result (<c>The fillet's result</c>).</param>
    /// <param name="code">The error's code.</param>
    /// <param name="reaches">The edges blended and how far from each its blend can go, to look too for a face within reach that a face made
    /// crosses in the middle of both, with no edge there (decision 88711); null not to look.</param>
    public static Diagnostic? Problem(Shape input, Shape result, string what, DiagnosticCode code, Func<IReadOnlyList<(Edge Edge, double Reach)>>? reaches = null)
    {
        if (result.IsDefault || input.IsDefault)
        {
            return null;
        }

        Crossing? found;
        try
        {
            // Edges first, as before; then a made face that an edge passes through (decision 3175)
            var known = new Known();
            found = Find(input, result, null, known) ?? ThroughFace(input, result, known) ?? (reaches is null ? null : InsideFaces(input, result, reaches, known));
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return Diagnostic.Error(DiagnosticCode.InvalidResult, $"{what} couldn't be checked for edges that cross: {FailureDiagnostics.PublicText(e)}");
        }

        if (found is not { } crossing)
        {
            return null;
        }

        Point3D p = crossing.Point;
        if (!crossing.Other.IsDefault)
        {
            return Diagnostic.Error(code, FormattableString.Invariant(
                $"{what} isn't reliable: a face it made passes through another part of it, crossing a face at {LocalFrame.Said(p, "G6")}.")).WithShapes(crossing.Face, crossing.Other);
        }
        if (!crossing.Face.IsDefault)
        {
            return Diagnostic.Error(code, FormattableString.Invariant(
                $"{what} isn't reliable: a face it made passes through another part of it, crossing an edge at {LocalFrame.Said(p, "G6")}.")).WithShapes(crossing.Face, crossing.Edge1);
        }
        string where = crossing.Along
            ? "two of its edges run along each other"
            : FormattableString.Invariant($"two of its edges meet at {LocalFrame.Said(p, "G6")}");
        return Diagnostic.Error(code, $"{what} isn't reliable: {where}.").WithShapes(crossing.Edge1, crossing.Edge2);
    }

    /// <summary>Two edges that cross, where, and at what parameter of each (<paramref name="Parameter1"/>,
    /// <paramref name="Parameter2"/>), or run along each other (<paramref name="Along"/>, with no parameters).
    /// <paramref name="Face"/>, where it's set, is a face the operation made that <paramref name="Edge1"/> passes through
    /// (<paramref name="Edge2"/> is then empty), or that crosses the face <paramref name="Other"/> (both edges are then empty).</summary>
    internal readonly record struct Crossing(Edge Edge1, Edge Edge2, Point3D Point, bool Along, double Parameter1 = double.NaN, double Parameter2 = double.NaN,
                                             Face Face = default, Face Other = default);

    /// <summary>Every crossing <see cref="Problem"/> would find, for tests and probes; the check itself stops at the first.</summary>
    internal static IReadOnlyList<Crossing> All(Shape input, Shape result)
    {
        var all = new List<Crossing>();
        Find(input, result, all);
        return all;
    }

    /// <summary>What the checks made inside one <see cref="Counting"/> asked, for tests (<c>EdgeCrossingsTests</c>): checks
    /// made, pairs whose boxes met, pairs settled by their tangents and boxes, and pairs asked the intersector.</summary>
    internal sealed class Counts
    {
        public int Checks { get; set; }

        public int BoxPairs { get; set; }

        public int Settled { get; set; }

        public int Intersections { get; set; }

        /// <summary>Blends' faces asked against another face for a loop inside both (decision 88711).</summary>
        public int FacePairs { get; set; }

        /// <summary>Pairs of faces halved until the depth allowed ran out, so not known to be apart.</summary>
        public int TooDeep { get; set; }

        /// <summary>Edges asked against a made face (decision 3175).</summary>
        public int FaceIntersections { get; set; }
    }

    // The counts of the Counting call running on this thread, if any: the check runs on its caller's thread, so a test's
    // counts are its own whatever else runs beside it
    [ThreadStatic]
    private static Counts? s_counts;

    /// <summary>Whether two faces may meet, by the boxes of their halves alone, for tests: true where it isn't known.</summary>
    internal static bool MayMeet(Face one, Face other) => Piece.Meet(Piece.Of(one), Piece.Of(other));

    /// <summary>Runs <paramref name="act"/> and returns what the checks it made on this thread asked.</summary>
    internal static Counts Counting(Action act)
    {
        Counts? outer = s_counts;
        var counts = new Counts();
        s_counts = counts;
        try
        {
            act();
        }
        finally
        {
            s_counts = outer;
        }
        return counts;
    }

    /// <summary>
    /// A blend's face that crosses another face of the part in the middle of both, along a loop that meets no edge, which is all
    /// <see cref="ThroughFace"/> leaves (decision 88711): a rod passing just over the flat at a boss's foot, say. The faces asked are those whose
    /// boxes meet the blend's face's, that share no vertex with it, and that are within the blend's reach of an edge blended.
    /// </summary>
    private static Crossing? InsideFaces(Shape input, Shape result, Func<IReadOnlyList<(Edge Edge, double Reach)>> reaches, Known known)
    {
        // The input's faces, and those of the result by whether the blends made them: neither the input's nor on a surface of its
        HashSet<TShape> inputFaces = InputFaces(input, known);
        var faces = new List<(Face Face, Surface? Surface, Placement At)>();
        var planes = new List<Plane3D>();
        for (var exp = new Explorer(input, ShapeKind.Face); exp.More(); exp.Next())
        {
            Face face = ShapeCasts.Face(exp.Current());
            Surface? surface = Tool.Surface(face, out Placement at);
            faces.Add((face, surface, at));
            if (surface is PlaneSurface plane)
            {
                planes.Add(plane.Plane.Transformed(at.Transform));
            }
        }
        var made = new List<Face>();
        var remade = new List<Face>(); // faces of the input's cut or carried on, the blends' ends among them
        var others = new List<(Face Face, int[] From)>();
        for (var exp = new Explorer(result, ShapeKind.Face); exp.More(); exp.Next())
        {
            Face face = ShapeCasts.Face(exp.Current());
            int[] from = From(face);
            if (from.Length > 0)
            {
                others.Add((face, from));
            }
            if (face.TShape() is { } tShape && inputFaces.Contains(tShape))
            {
                continue;
            }
            if (from.Length > 0 || OnInputPlane(face, planes))
            {
                remade.Add(face);
            }
            else
            {
                made.Add(face);
            }
        }
        if (made.Count == 0 || others.Count == 0)
        {
            return null;
        }

        // Which meet a blend's face, or a face that ends one (a rod inside the blend goes out through those), by their boxes and share no
        // vertex with it, before anything is measured: few do
        var context = new IntersectionContext();
        (Face Face, int[] From, Box Box, HashSet<TShape> Vertices)[] beside = [.. others.Select(static f => (f.Face, f.From, Boxed(f.Face), VerticesOf(f.Face)))];
        var near = new Dictionary<int, bool>();
        var pieces = new Dictionary<Shape, Piece>(ShapeHasher.Instance);
        var candidates = new Dictionary<int, (Edge Edge, double Reach)[]>();
        Shape[]? before = null, after = null; // the bodies of the input and of the result, asked for at the first crossing
        var stretches = new Dictionary<(Shape, Shape), Stretch[]>();
        (Edge Edge, double Reach, Piece Around, HashSet<TShape> Ends)[]? blended = null;
        var blends = new HashSet<TShape>(made.SelectMany(static f => VerticesOf(f)), ReferenceEqualityComparer.Instance);
        foreach ((Face face, bool end) in made.Select(static f => (f, false)).Concat(remade.Where(f => VerticesOf(f).Overlaps(blends)).Select(static f => (f, true))))
        {
            Cancellation.ThrowIfRequested();
            Box box = Boxed(face);
            HashSet<TShape> own = VerticesOf(face);
            bool flat = Tool.Surface(face, out _) is PlaneSurface;
            foreach ((Face other, int[] from, Box otherBox, HashSet<TShape> vertices) in beside)
            {
                // Two planes' line leaves the faces at an edge, which the edges' own check asks of a blend's face, but not of one that ends it
                if (otherBox.IsOut(box) || vertices.Overlaps(own) || (flat && !end && Tool.Surface(other, out _) is PlaneSurface) || !Piece.Meet(Whole(face), Whole(other))
                    || !from.Any(MayBeNear))
                {
                    continue;
                }
                if (s_counts is { } counts)
                {
                    counts.FacePairs++;
                }

                // The exact distance from an edge to a face takes longer than the two faces' intersection, up to 50 ms for a circle and a round
                // wall about its axis: asked last, of a crossing found
                if (CrossInside(face, other, context) is not null && from.Any(Near) && CrossInside(face, other, context, p => Inherited(face, other, from, p)) is { } point)
                {
                    return new Crossing(default, default, point, false, Face: face, Other: other);
                }
            }
        }
        return null;

        Piece Whole(Face face) => pieces.TryGetValue(face, out Piece? known) ? known : pieces[face] = Piece.Of(face);

        // Whether the input had that crossing, which is the caller's then and not the blend's (decision 95001): the place is inside two of its own
        // faces that these are parts of, or it is inside the solid blended as that was, or the line the two bodies cross along there goes on, over the
        // blend's faces and the other body's, to a place where their own faces crossed. Two bodies that met only somewhere else have no such line: what
        // the blend newly runs into, it crosses along a loop that never leaves its own faces
        bool Inherited(Face face, Face other, int[] from, Point3D point)
        {
            double within = Math.Max(Tool.Tolerance(face), Tool.Tolerance(other));
            int[] own = From(face);
            if (own.Any(i => context.IsPointInFace(point, faces[i].Face, within)) && from.Any(i => context.IsPointInFace(point, faces[i].Face, within)))
            {
                return true;
            }
            after ??= Bodies(result);
            if (Array.Find(after, b => Has(b, face)) is not { IsDefault: false } blended || Array.Find(after, b => Has(b, other)) is not { IsDefault: false } beyond || beyond.IsSame(blended))
            {
                return false;
            }
            before ??= Bodies(input);
            int[] was = [.. blended.AllFaces().SelectMany(From).Select(BodyOf).Where(static b => b >= 0).Distinct()], its = [.. from.Select(BodyOf).Where(b => b >= 0 && !was.Contains(b)).Distinct()];
            return was.Length > 0 && its.Length > 0 && (was.Any(b => IsIn(before[b], point)) || LeadsBack(face, other, point, blended, beyond, was, its));
        }

        static bool IsIn(Shape body, Point3D point)
        {
            if (body.Type != ShapeKind.Solid)
            {
                return false;
            }
            var classifier = new Kerf.Engine.Classification.SolidClassifier(body);
            classifier.Perform(point, Tolerances.Linear);
            return classifier.State() == Containment.In;
        }

        // Whether the crossing line through a point comes, by way of any of the two bodies' faces, to where the input's crossed. What can't be followed, or takes
        // too long to, doesn't
        bool LeadsBack(Face face, Face other, Point3D point, Shape blended, Shape beyond, int[] was, int[] its)
        {
            const int most = 64;
            if (Stretches(face, other).FirstOrDefault(s => s.Points.Any(p => p.DistanceTo(point) < Tolerances.Linear)) is not { } start)
            {
                return false;
            }
            (Face Face, Box Box)[] here = [.. blended.AllFaces().Select(static f => (f, Boxed(f)))], there = [.. beyond.AllFaces().Select(static f => (f, Boxed(f)))];
            int[] ownFaces = [.. Enumerable.Range(0, faces.Count).Where(i => was.Contains(BodyOf(i)))], itsFaces = [.. Enumerable.Range(0, faces.Count).Where(i => its.Contains(BodyOf(i)))];
            var seen = new HashSet<Stretch>(ReferenceEqualityComparer.Instance) { start };
            var next = new Queue<Stretch>([start]);
            while (next.TryDequeue(out Stretch? line))
            {
                Cancellation.ThrowIfRequested();
                if (line.Points.Any(p => ownFaces.Any(i => itsFaces.Any(k => CrossedAt(faces[i].Face, faces[k].Face, p, line.Near)))))
                {
                    return true;
                }
                foreach (Point3D end in new[] { line.Points[0], line.Points[^1] })
                {
                    foreach ((Face f, _) in here.Where(h => Reaches(h.Box, end, line.Near)))
                    {
                        foreach ((Face g, _) in there.Where(h => Reaches(h.Box, end, line.Near)))
                        {
                            foreach (Stretch on in Stretches(f, g).Where(s => !seen.Contains(s) && Math.Min(s.Points[0].DistanceTo(end), s.Points[^1].DistanceTo(end)) < Math.Max(s.Near, line.Near)))
                            {
                                if (seen.Count >= most)
                                {
                                    return false;
                                }
                                seen.Add(on);
                                next.Enqueue(on);
                            }
                        }
                    }
                }
            }
            return false;

            static bool Reaches(Box box, Point3D at, double near) => !box.IsVoid && !box.Enlarged(near).IsOut(at);
        }

        Stretch[] Stretches(Face one, Face other)
        {
            if (!stretches.TryGetValue((one, other), out Stretch[]? known))
            {
                stretches[(one, other)] = known = [.. StretchesOf(one, other, context)];
            }
            return known;
        }

        // Whether two of the input's faces cross at a point, each going on to both sides of the other: a body that only stood on another did not
        bool CrossedAt(Face one, Face other, Point3D at, double near)
        {
            double step = 10 * near;
            return context.IsValidPointForFace(at, one, near) && context.IsValidPointForFace(at, other, near)
                && Normal(one, at, context) is { } n1 && Normal(other, at, context) is { } n2 && n1.Cross(n2).Magnitude > 1e-2 && BothSides(one, n1, n2) && BothSides(other, n2, n1);

            bool BothSides(Face face, Vector3D normal, Vector3D across)
            {
                Vector3D along = across - across.Dot(normal) * normal;
                Vector3D by = step / along.Dot(across) * along;
                return context.IsPointInFace(at + by, face, near) && context.IsPointInFace(at - by, face, near);
            }
        }

        int[] From(Face face)
        {
            Surface? on = Tool.Surface(face, out Placement at);
            return [.. Enumerable.Range(0, faces.Count).Where(i => ReferenceEquals(faces[i].Face.TShape(), face.TShape()) || (ReferenceEquals(faces[i].Surface, on) && faces[i].At.Equals(at)))];
        }

        int BodyOf(int i) => Array.FindIndex(before!, b => Has(b, faces[i].Face));

        static bool Has(Shape body, Face face) => body.AllFaces().Any(f => f.IsSame(face));

        // The solids, the shells in none, and the faces in neither
        static Shape[] Bodies(Shape shape)
        {
            var bodies = new List<Shape>();
            foreach ((ShapeKind kind, ShapeKind[] of) in new[] { (ShapeKind.Solid, Array.Empty<ShapeKind>()), (ShapeKind.Shell, [ShapeKind.Solid]), (ShapeKind.Face, [ShapeKind.Solid, ShapeKind.Shell]) })
            {
                var inside = new HashSet<Shape>(of.SelectMany(k => Of(shape, k)).SelectMany(b => Of(b, kind)), ShapeHasher.Instance);
                bodies.AddRange(Of(shape, kind).Where(b => !inside.Contains(b)));
            }
            return [.. bodies];
        }

        static IEnumerable<Shape> Of(Shape shape, ShapeKind kind)
        {
            for (var exp = new Explorer(shape, kind); exp.More(); exp.Next())
            {
                yield return exp.Current();
            }
        }

        // The edges blended whose reach a face of the input may be within, by the boxes of their pieces and its, but those it ends where they do
        (Edge Edge, double Reach)[] Candidates(int i)
        {
            if (candidates.TryGetValue(i, out (Edge Edge, double Reach)[]? known))
            {
                return known;
            }
            Face face = faces[i].Face;
            HashSet<TShape> vertices = VerticesOf(face);
            Piece own = Whole(face);
            blended ??= [.. reaches().Where(static r => !Tool.Degenerated(r.Edge)).Select(static r => (r.Edge, r.Reach, Piece.Of(r.Edge, double.IsFinite(r.Reach) ? r.Reach : 0.0), VerticesOf(r.Edge)))];
            return candidates[i] = [.. blended.Where(e => !double.IsFinite(e.Reach) || (!vertices.Overlaps(e.Ends) && Piece.Meet(own, e.Around))).Select(static e => (e.Edge, e.Reach))];
        }

        bool MayBeNear(int i) => Candidates(i).Length > 0;

        // Whether it is, by the distance
        bool Near(int i) => near.TryGetValue(i, out bool known) ? known
            : near[i] = Candidates(i).Any(e => !double.IsFinite(e.Reach) || !(Kerf.Measurement.MeasureOperations.Distance(e.Edge, faces[i].Face).TryGetValue(out var off) && off.Value >= e.Reach));

        static Box Boxed(Face face)
        {
            var box = new Box();
            Bounds.Add(face, ref box, false);
            return box;
        }

        static HashSet<TShape> VerticesOf(Shape shape)
        {
            var found = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
            for (var exp = new Explorer(shape, ShapeKind.Vertex); exp.More(); exp.Next())
            {
                if (exp.Current().TShape() is { } vertex)
                {
                    found.Add(vertex);
                }
            }
            return found;
        }
    }

    // A patch of a face's surface or a stretch of an edge in its box, halved as asked: whether two may meet is settled by the boxes of ever
    // smaller halves, as a ring's own box holds all that stands inside the ring
    private sealed class Piece
    {
        private readonly FaceSurfaceAdaptor? _surface;
        private readonly EdgeCurveAdaptor? _curve;
        private readonly double _u0, _u1, _v0, _v1, _grown;
        private readonly Box _box;
        private readonly double _size;
        private readonly BSplineSurface? _patch; // a spline's own part here, whose poles close in on it as it is halved
        private readonly Outline? _outline;
        private readonly bool _outside; // of the face's edges, so none of the face
        private Piece[]? _halves;

        private Piece(FaceSurfaceAdaptor? surface, EdgeCurveAdaptor? curve, double u0, double u1, double v0, double v1, double grown, BSplineSurface? patch = null, Outline? outline = null)
        {
            (_surface, _curve, _u0, _u1, _v0, _v1, _grown, _outline) = (surface, curve, u0, u1, v0, v1, grown, outline);
            if (outline is not null && outline.IsOutside(u0, u1, v0, v1))
            {
                _outside = true;
                return;
            }
            var box = new Box();
            if (patch is not null)
            {
                patch.Segment(u0, u1, v0, v1);
                _patch = patch;
                for (int i = 1; i <= patch.UControlPointCount; i++)
                {
                    for (int j = 1; j <= patch.VControlPointCount; j++)
                    {
                        box.Add(patch.InternalPoles()[i, j]);
                    }
                }
                box.Enlarge(grown);
            }
            else if (surface is not null)
            {
                AddSurface.Add(surface, u0, u1, v0, v1, grown, ref box);
            }
            else
            {
                Add3dCurve.Add(curve!, u0, u1, grown, ref box);
            }
            _box = box;
            if (box.IsVoid || box.IsOpen)
            {
                _size = 0.0;
                return;
            }
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            _size = Math.Max(0.0, new Vector3D(x1 - x0 - 2 * grown, y1 - y0 - 2 * grown, z1 - z0 - 2 * grown).Magnitude);
        }

        private bool IsSpline => _surface?.GetType() == SurfaceKind.BSplineSurface;

        public static Piece Of(Face face)
        {
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            var surface = new FaceSurfaceAdaptor(face);
            BSplineSurface? patch = surface.GetType() == SurfaceKind.BSplineSurface ? (BSplineSurface)surface.BSpline().Copy() : null;
            if (patch is not null)
            {
                // One that closes on itself is opened at its seam, where a face that goes round it has its ends
                if (patch.IsUPeriodic)
                {
                    patch.SetUNotPeriodic();
                }
                if (patch.IsVPeriodic)
                {
                    patch.SetVNotPeriodic();
                }
                patch.ParameterBounds(out double a0, out double a1, out double b0, out double b1);
                patch = a0 <= u0 && u1 <= a1 && b0 <= v0 && v1 <= b1 ? patch : null;
            }
            return new Piece(surface, null, u0, u1, v0, v1, Tool.Tolerance(face), patch, Outline.Of(face));
        }

        public static Piece Of(Edge edge, double reach)
        {
            Tool.Range(edge, out double a, out double b);
            return new Piece(null, new EdgeCurveAdaptor(edge), a, b, 0.0, 0.0, Tool.Tolerance(edge) + reach);
        }

        /// <summary>Whether the two may meet: false only where boxes that hold them don't.</summary>
        public static bool Meet(Piece one, Piece other)
        {
            const double fine = 1.0 / 64.0; // of the smaller whole
            int left = one.IsSpline || other.IsSpline ? 30 : 2000; // a spline's halves cost more, and the exact answer less than 30 of them
            const int deepest = 64; // boxes still there have stopped closing in, as those of a surface offset from a spline's never do, and two thousand calls deep would end the program
            double smallest = fine * Math.Min(one._size, other._size);
            return Halved(one, other, 0);

            bool Halved(Piece a, Piece b, int depth)
            {
                if (a._outside || b._outside || (!a._box.IsVoid && !b._box.IsVoid && a._box.IsOut(b._box)))
                {
                    return false;
                }
                if (depth > deepest)
                {
                    if (s_counts is { } counts)
                    {
                        counts.TooDeep++;
                    }
                    return true;
                }
                if (--left < 0 || Math.Max(a._size, b._size) <= smallest)
                {
                    return true;
                }
                return a._size >= b._size ? a.Halves().Any(h => Halved(h, b, depth + 1)) : b.Halves().Any(h => Halved(a, h, depth + 1));
            }
        }

        // The way it is longer, by its middle lines
        private Piece[] Halves()
        {
            if (_halves is { } known)
            {
                return known;
            }
            double um = (_u0 + _u1) / 2, vm = (_v0 + _v1) / 2;
            bool alongU = _surface is not { } s || Along(s.Value(_u0, vm), s.Value(um, vm), s.Value(_u1, vm)) >= Along(s.Value(um, _v0), s.Value(um, vm), s.Value(um, _v1));
            return _halves = alongU
                ? [Half(_u0, um, _v0, _v1), Half(um, _u1, _v0, _v1)]
                : [Half(_u0, _u1, _v0, vm), Half(_u0, _u1, vm, _v1)];

            Piece Half(double u0, double u1, double v0, double v1) => new(_surface, _curve, u0, u1, v0, v1, _grown, (BSplineSurface?)_patch?.Copy(), _outline);

            static double Along(Point3D a, Point3D b, Point3D c) => a.DistanceTo(b) + b.DistanceTo(c);
        }
    }

    // A face's edges in its surface's parameters, as chords: which patches lie wholly outside them
    private sealed class Outline
    {
        // By wire, with how far right and how far down and up each goes: a face of many holes has thousands of chords
        private readonly List<(double Right, double Low, double High, List<(Point2D From, Point2D To)> Chords)> _wires;

        private Outline(List<(double Right, double Low, double High, List<(Point2D From, Point2D To)> Chords)> wires) => _wires = wires;

        public static Outline? Of(Face face)
        {
            const int pieces = 48;
            var wires = new List<(double Right, double Low, double High, List<(Point2D From, Point2D To)> Chords)>();
            for (var own = new Explorer(face, ShapeKind.Wire); own.More(); own.Next())
            {
                var chords = new List<(Point2D From, Point2D To)>();
                double right = double.NegativeInfinity, low = double.PositiveInfinity, high = double.NegativeInfinity;
                for (var exp = new Explorer(own.Current(), ShapeKind.Edge); exp.More(); exp.Next())
                {
                    if (Tool.CurveOnSurface(ShapeCasts.Edge(exp.Current()), face, out double a, out double b) is not { } curve)
                    {
                        return null;
                    }
                    Point2D last = curve.Value(a);
                    Reach(last);
                    int count = curve is LineCurve2D ? 1 : pieces;
                    for (int i = 1; i <= count; i++)
                    {
                        Point2D next = curve.Value(a + (b - a) * i / count);
                        chords.Add((last, next));
                        Reach(next);
                        last = next;
                    }
                }
                wires.Add((right, low, high, chords));

                void Reach(Point2D p) => (right, low, high) = (Math.Max(right, p.X), Math.Min(low, p.Y), Math.Max(high, p.Y));
            }
            return wires.Count == 0 ? null : new Outline(wires);
        }

        /// <summary>Whether none of a patch, nor of half as much again on each side of it for the chords' bend, is on the face.</summary>
        public bool IsOutside(double u0, double u1, double v0, double v1)
        {
            double um = (u0 + u1) / 2, vm = (v0 + v1) / 2, wide = u1 - u0, high = v1 - v0;
            bool inside = false;
            foreach ((double right, double low, double top, List<(Point2D From, Point2D To)> chords) in _wires)
            {
                if (right < um - wide || top < vm - high || low > vm + high)
                {
                    continue; // neither in the patch nor to the right of its middle
                }
                foreach ((Point2D p, Point2D q) in chords)
                {
                    if (Math.Max(p.X, q.X) >= um - wide && Math.Min(p.X, q.X) <= um + wide && Math.Max(p.Y, q.Y) >= vm - high && Math.Min(p.Y, q.Y) <= vm + high && Reaches(p, q))
                    {
                        return false;
                    }
                    if (p.Y > vm != q.Y > vm && um < p.X + (vm - p.Y) / (q.Y - p.Y) * (q.X - p.X))
                    {
                        inside = !inside;
                    }
                }
            }
            return !inside;

            // Whether the chord comes into the patch so widened: not where all four corners are on one side of it
            bool Reaches(Point2D p, Point2D q)
            {
                double Side(double x, double y) => (q.X - p.X) * (y - p.Y) - (q.Y - p.Y) * (x - p.X);
                double s1 = Side(um - wide, vm - high), s2 = Side(um + wide, vm - high), s3 = Side(um - wide, vm + high), s4 = Side(um + wide, vm + high);
                return !((s1 > 0 && s2 > 0 && s3 > 0 && s4 > 0) || (s1 < 0 && s2 < 0 && s3 < 0 && s4 < 0));
            }
        }
    }

    // A point where the two faces cross, inside both and not merely touching there, but for those passed over
    private static Point3D? CrossInside(Face one, Face other, IntersectionContext context, Func<Point3D, bool>? passed = null)
    {
        const int samples = 16;
        const double touching = 1e-4; // radians between the faces: under it they touch
        var intersection = new FaceFace();
        intersection.SetContext(context);
        intersection.Perform(one, other);
        if (!intersection.IsDone)
        {
            return null;
        }
        NCollection_Sequence<IntersectionCurve> lines = intersection.InternalLines();
        for (int c = 1; c <= lines.Length(); c++)
        {
            IntersectionCurve line = lines.Value(c);
            double first = 0, last = 0;
            Point3D from = default, to = default;
            if (!line.HasBounds() || !line.Bounds(ref first, ref last, ref from, ref to))
            {
                continue;
            }
            double tolerance = Math.Max(line.Tolerance(), Precision.Confusion());
            for (int k = 0; k <= samples; k++)
            {
                Point3D point = default;
                if (line.D0(first + (last - first) * k / samples, ref point) && context.IsPointInFace(point, one, tolerance) && context.IsPointInFace(point, other, tolerance)
                    && Normal(one, point, context) is { } n1 && Normal(other, point, context) is { } n2 && n1.Cross(n2).Magnitude > touching && passed?.Invoke(point) != true)
                {
                    return point;
                }
            }
        }
        return null;
    }

    private static Vector3D? Normal(Face face, Point3D point, IntersectionContext context)
    {
        context.ProjPS(face).Perform(point);
        context.ProjPS(face).LowerDistanceParameters(out double u, out double v);
        new FaceSurfaceAdaptor(face, false).D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal.Magnitude > 0 ? normal / normal.Magnitude : null;
    }

    // A stretch of a line two faces cross along that is on both, as points of it in turn, its ends as near the faces' borders as can be told, and how near
    // the end of another is where that goes on from it: a border is only known to within the tolerance of its edge
    private sealed record Stretch(Point3D[] Points, double Near);

    private static IEnumerable<Stretch> StretchesOf(Face one, Face other, IntersectionContext context)
    {
        const int samples = 64; // four times CrossInside's, whose points are among these
        double near = Math.Clamp(one.AllEdges().Concat(other.AllEdges()).Select(static e => Tool.Tolerance(e)).DefaultIfEmpty().Max(), 1e-5, 1e-3);
        var intersection = new FaceFace();
        intersection.SetContext(context);
        intersection.Perform(one, other);
        if (!intersection.IsDone)
        {
            yield break;
        }
        NCollection_Sequence<IntersectionCurve> lines = intersection.InternalLines();
        for (int c = 1; c <= lines.Length(); c++)
        {
            IntersectionCurve line = lines.Value(c);
            double first = 0, last = 0;
            Point3D from = default, to = default;
            if (!line.HasBounds() || !line.Bounds(ref first, ref last, ref from, ref to))
            {
                continue;
            }
            double tolerance = Math.Max(line.Tolerance(), Precision.Confusion());
            var points = new List<Point3D>();
            for (int k = 0; k <= samples; k++)
            {
                double t = first + (last - first) * k / samples, before = first + (last - first) * (k - 1) / samples;
                Point3D? at = On(t);
                if (at is { } point)
                {
                    if (points.Count == 0 && k > 0)
                    {
                        points.Add(Border(t, before));
                    }
                    points.Add(point);
                }
                if (points.Count > 0 && (at is null || k == samples))
                {
                    if (at is null)
                    {
                        points.Add(Border(before, t));
                    }
                    yield return new Stretch([.. points], near);
                    points.Clear();
                }
            }

            Point3D? On(double t)
            {
                Point3D point = default;
                return line.D0(t, ref point) && context.IsValidPointForFace(point, one, tolerance) && context.IsValidPointForFace(point, other, tolerance) ? point : null;
            }

            Point3D Border(double on, double off)
            {
                for (int i = 0; i < 50; i++)
                {
                    double middle = (on + off) / 2;
                    (on, off) = On(middle) is null ? (on, middle) : (middle, off);
                }
                return On(on)!.Value;
            }
        }
    }

    // An edge of the result with what the check needs of it, found when first asked
    private sealed class Checked(Edge edge, bool isNew)
    {
        public Edge Edge { get; } = edge;

        /// <summary>An edge of a face the operation made or trimmed.</summary>
        public bool IsNew { get; init; } = isNew;

        /// <summary>The edge's box, with its tolerance (null until asked).</summary>
        public Box? Box { get; set; }

        /// <summary>True once the shrunk range has been asked for; <see cref="Skipped"/> if it couldn't be found.</summary>
        public bool HasShrunk { get; set; }

        public bool Skipped { get; set; }

        /// <summary>The edge's range and its shrunk range.</summary>
        public double First { get; set; }

        public double Last { get; set; }

        public double ShrunkFirst { get; set; }

        public double ShrunkLast { get; set; }

        /// <summary>The box of the curve on the shrunk range, with the edge's tolerance.</summary>
        public Box ShrunkBox { get; set; }

        public Vertex FirstVertex { get; set; }

        public Vertex LastVertex { get; set; }

        /// <summary>The curve, once the shrunk range has been found.</summary>
        public EdgeCurveAdaptor? Curve { get; set; }

        /// <summary>The edge's own tolerance, and its vertices' as the shrunk range took them.</summary>
        public double Tolerance { get; set; }

        public double FirstTolerance { get; set; }

        public double LastTolerance { get; set; }

        /// <summary>What the curve does at each end of its shrunk range, once asked.</summary>
        public End? FromFirst { get; set; }

        public End? FromLast { get; set; }

        /// <summary>The edge's curve as stored, with its placement and range, once asked.</summary>
        public bool HasGeometry { get; set; }

        public Curve3D? Geometry { get; set; }

        public Transform3D Placement { get; set; }

        public double GeometryFirst { get; set; }

        public double GeometryLast { get; set; }
    }

    // The first crossing, or every one into all when it's given
    private static Crossing? Find(Shape input, Shape result, List<Crossing>? all, Known? known = null)
    {
        if (s_counts is { } counts)
        {
            counts.Checks++;
        }

        // The faces the operation left alone are the input's own TShapes; every other face it made or trimmed
        HashSet<TShape> inputFaces = InputFaces(input, known);

        var edges = new List<Checked>();
        var seen = new Dictionary<TShape, int>(ReferenceEqualityComparer.Instance);
        int newCount = 0;
        for (var faces = new Explorer(result, ShapeKind.Face); faces.More(); faces.Next())
        {
            Shape face = faces.Current();
            bool isNew = face.TShape() is not { } tShape || !inputFaces.Contains(tShape);
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
            {
                Edge edge = ShapeCasts.Edge(exp.Current());
                if (edge.TShape() is not { } tEdge)
                {
                    continue;
                }
                if (seen.TryGetValue(tEdge, out int at))
                {
                    if (isNew && !edges[at].IsNew)
                    {
                        edges[at] = new Checked(edges[at].Edge, true);
                        newCount++;
                    }
                    continue;
                }
                seen.Add(tEdge, edges.Count);
                edges.Add(new Checked(edge, isNew));
                if (isNew)
                {
                    newCount++;
                }
            }
        }
        if (known is not null)
        {
            foreach (Checked c in edges)
            {
                known.Edges.TryAdd(c.Edge.TShape()!, c);
            }
        }
        if (newCount == 0)
        {
            return null;
        }

        // The new edges' boxes together: an edge outside all of them meets none
        var reach = new Box();
        foreach (Checked c in edges)
        {
            if (c.IsNew && BoxOf(c) is { } box)
            {
                reach = reach.Added(box);
            }
        }
        if (reach.IsVoid)
        {
            return null;
        }

        for (int i = 0; i < edges.Count; i++)
        {
            Checked first = edges[i];
            if (!first.IsNew || BoxOf(first) is not { } box1)
            {
                continue;
            }
            for (int j = 0; j < edges.Count; j++)
            {
                Checked second = edges[j];
                // A pair of new edges is asked once; a pair the operation left alone was in the input as it is
                if (j == i || (second.IsNew && j < i))
                {
                    continue;
                }
                if (BoxOf(second) is not { } box2 || box1.IsOut(box2) || (!second.IsNew && reach.IsOut(box2)))
                {
                    continue;
                }
                if (s_counts is { } pairCounts)
                {
                    pairCounts.BoxPairs++;
                }
                if (!Shrunk(first) || !Shrunk(second) || first.ShrunkBox.IsOut(second.ShrunkBox))
                {
                    continue;
                }
                if (OnlyAtSharedVertex(first, second))
                {
                    if (s_counts is { } settledCounts)
                    {
                        settledCounts.Settled++;
                    }
                    continue;
                }
                if (Cross(first, second) is { } crossing)
                {
                    if (all is null)
                    {
                        return crossing;
                    }
                    all.Add(crossing);
                }
            }
        }
        return null;
    }

    // The edge's box with its tolerance, as the filler's data structure boxes an edge; null for an edge the filler passes over
    private static Box? BoxOf(Checked c)
    {
        if (c.Skipped)
        {
            return null;
        }
        if (c.Box is { } known)
        {
            return known;
        }
        if (Tool.Degenerated(c.Edge))
        {
            c.Skipped = true;
            return null;
        }
        var box = new Box();
        Bounds.Add(c.Edge, ref box, false);
        c.Box = box;
        return box;
    }

    // The edge's shrunk range, the part outside its vertices' tolerance spheres, and its box: false for an edge too short to have one
    private static bool Shrunk(Checked c)
    {
        if (c.Skipped)
        {
            return false;
        }
        if (c.HasShrunk)
        {
            return true;
        }
        c.HasShrunk = true;
        Tool.Range(c.Edge, out double t1, out double t2);
        Exploration.Vertices(c.Edge, out Vertex v1, out Vertex v2);
        if (v1.IsDefault || v2.IsDefault || t2 - t1 < Precision.PConfusion())
        {
            c.Skipped = true;
            return false;
        }

        // As IntTools_ShrunkRange::Perform, without the length it finds for the filler's splitting
        double tolE = Tool.Tolerance(c.Edge);
        double tolV1 = Math.Max(Tool.Tolerance(v1), tolE) + Precision.Confusion();
        double tolV2 = Math.Max(Tool.Tolerance(v2), tolE) + Precision.Confusion();
        var curve = new EdgeCurveAdaptor(c.Edge);
        double ts1 = t1, ts2 = t2;
        if (!BrepLibrary.FindValidRange(curve, tolE, t1, Tool.Pnt(v1), tolV1, t2, Tool.Pnt(v2), tolV2, ref ts1, ref ts2) || ts2 - ts1 < Precision.PConfusion())
        {
            c.Skipped = true;
            return false;
        }
        var box = new Box();
        Add3dCurve.Add(curve, ts1, ts2, tolE + Precision.Confusion(), ref box);
        c.First = t1;
        c.Last = t2;
        c.ShrunkFirst = ts1;
        c.ShrunkLast = ts2;
        c.ShrunkBox = box;
        c.FirstVertex = v1;
        c.LastVertex = v2;
        c.Curve = curve;
        c.Tolerance = tolE;
        c.FirstTolerance = tolV1;
        c.LastTolerance = tolV2;
        return true;
    }

    // Two edges that share a vertex lie within tolerance of each other beside it, which is no crossing (Cross passes such a
    // common part over, as it reaches the edges' ends), and that stretch is short: where their tangents there part at an
    // angle, the curves are apart past the tolerance over the sine of half the angle along each, to first order; where
    // they're tangent, past the square root of the tolerance over half the difference of their curvatures, to second order.
    // Each is cut back by twice that, where the model says they're four tolerances apart, and the boxes of what's left, in
    // the frame of the direction they part in, halved down as Apart does, settle the rest: boxes apart means nothing left
    // to find, and the pair is settled with no intersection. The model has to hold over the cut: each curve's curvature
    // (or, for tangents, the rate its curvature changes) times the cut is held to a fraction of the parting rate, and a
    // pair that bends more than that, or parts too slowly to tell, is boxed as it is and, if the boxes meet, asked in full.
    private static bool OnlyAtSharedVertex(Checked a, Checked b)
    {
        double a1 = a.ShrunkFirst, a2 = a.ShrunkLast, b1 = b.ShrunkFirst, b2 = b.ShrunkLast;
        double tau = a.Tolerance + b.Tolerance + Precision.Confusion();
        CoordinateSystem? frame = null;
        if (!Cut(a.FirstVertex, true) || !Cut(a.LastVertex, false))
        {
            return false;
        }

        // A pair with no vertex in common is looked at as it is, in the world's frame; halved down to quarters, or to
        // thirty-seconds where both boxes come cheap (a line's from its ends, a spline's from its poles)
        int depth = CheapToBox(a) && CheapToBox(b) ? 5 : 2;
        return Apart(a, a1, a2, b, b1, b2, frame ?? new CoordinateSystem(), 0.5 * tau, depth);

        // Cuts both edges back at a vertex they share, and settles the frame they part in there; false if the pair can't
        // be settled at this vertex
        bool Cut(Vertex v, bool aAtFirst)
        {
            bool bAtFirst;
            if (v.IsSame(b.FirstVertex))
            {
                bAtFirst = true;
            }
            else if (v.IsSame(b.LastVertex))
            {
                bAtFirst = false;
            }
            else
            {
                return true;
            }
            End ea = EndOf(a, aAtFirst), eb = EndOf(b, bAtFirst);
            if (ea.Speed < Kerf.Engine.Geometry.Constants.Resolution() || eb.Speed < Kerf.Engine.Geometry.Constants.Resolution())
            {
                return false;
            }
            Vector3D ta = ea.Heading.Divided(ea.Speed), tb = eb.Heading.Divided(eb.Speed);
            Vector3D parting = ta.Subtracted(tb);
            double halfSine = 0.5 * parting.Magnitude;
            double cut;
            Direction3D x, y;
            if (halfSine >= 0.005)
            {
                // Apart at the rate of twice the half-angle's sine along each: four tolerances at the cut
                cut = 2.0 * tau / halfSine;
                if (ea.Curvature * cut > 0.2 * halfSine || eb.Curvature * cut > 0.2 * halfSine)
                {
                    return false;
                }
                x = new Direction3D(parting);
                Vector3D mean = ta.Added(tb);
                Vector3D xv = new(x);
                y = mean.Magnitude > 1.0e-6 ? new Direction3D(mean.Subtracted(xv.Multiplied(mean.Dot(xv)))) : Perpendicular(x);
            }
            else
            {
                // Tangent: apart as half the difference of the curvatures times the square of the length along each
                Vector3D bend = ea.Bend.Subtracted(eb.Bend);
                double rate = bend.Magnitude;
                if (rate < 1.0e-12)
                {
                    return false;
                }
                cut = 2.0 * Math.Sqrt(2.0 * tau / rate);
                if (ea.Twist * cut > 0.2 * rate || eb.Twist * cut > 0.2 * rate)
                {
                    return false;
                }
                x = new Direction3D(bend);
                Vector3D xv = new(x);
                y = new Direction3D(ta.Subtracted(xv.Multiplied(ta.Dot(xv))));
            }
            double du = cut / ea.Speed, dv = cut / eb.Speed;
            if (aAtFirst)
            {
                a1 += du;
            }
            else
            {
                a2 -= du;
            }
            if (bAtFirst)
            {
                b1 += dv;
            }
            else
            {
                b2 -= dv;
            }
            if (a2 - a1 < Precision.PConfusion() || b2 - b1 < Precision.PConfusion())
            {
                return false;
            }
            frame ??= new CoordinateSystem(Tool.Pnt(v), x.Cross(y), x);
            return true;
        }
    }

    private static bool CheapToBox(Checked c)
    {
        if (c.Curve!.GetType() == CurveKind.Line)
        {
            return true;
        }
        Geometry(c);
        return (c.Geometry as BSplineCurve3D ?? (c.Geometry as TrimmedCurve3D)?.BasisCurve as BSplineCurve3D) is { IsPeriodic: false };
    }

    // The edge's curve as stored, with its placement and range, once
    private static void Geometry(Checked c)
    {
        if (!c.HasGeometry)
        {
            c.HasGeometry = true;
            c.Geometry = Tool.Curve(c.Edge, out Placement placement, out double first, out double last);
            c.Placement = placement.Transform;
            c.GeometryFirst = first;
            c.GeometryLast = last;
        }
    }

    // True if the boxes of the two curves' ranges, in the frame, are apart, or those of their halves, and so on down
    private static bool Apart(Checked a, double a1, double a2, Checked b, double b1, double b2, in CoordinateSystem frame, double tol, int depth)
    {
        if (BoxIn(a, a1, a2, frame, tol) is not { } boxA || BoxIn(b, b1, b2, frame, tol) is not { } boxB)
        {
            return false;
        }
        if (boxA.IsOut(boxB))
        {
            return true;
        }
        if (depth == 0)
        {
            return false;
        }
        double am = 0.5 * (a1 + a2), bm = 0.5 * (b1 + b2);
        return Apart(a, a1, am, b, b1, bm, frame, tol, depth - 1) && Apart(a, a1, am, b, bm, b2, frame, tol, depth - 1)
               && Apart(a, am, a2, b, b1, bm, frame, tol, depth - 1) && Apart(a, am, a2, b, bm, b2, frame, tol, depth - 1);
    }

    // A spline's box from its poles, with no copy of it: each span of the curve lies in the hull of its degree + 1 poles (its
    // weights are positive), so the poles of the spans that meet [u1, u2], in the frame, bound the curve there. Null for a
    // periodic spline, whose poles wrap, which is boxed as any other curve.
    private static Box? PoleBox(BSplineCurve3D spline, double u1, double u2, in Transform3D into, double tol)
    {
        if (spline.IsPeriodic)
        {
            return null;
        }
        NCollection_Array1<double> flat = spline.InternalKnotSequence();
        NCollection_Array1<Point3D> poles = spline.InternalPoles();
        int degree = spline.Degree;
        int count = poles.Upper() - poles.Lower() + 1;
        if (flat.Upper() - flat.Lower() + 1 != count + degree + 1)
        {
            return null;
        }
        if (count == degree + 1 && degree <= 32)
        {
            return BezierBox(spline, flat[flat.Lower()], flat[flat.Upper()], u1, u2, into, tol);
        }

        // Span k (1-based in the flat knots) runs from the kth flat knot to the next, for k from degree + 1 to the number
        // of poles, and is shaped by the poles k - degree to k
        int lowest = degree + 1, highest = count;
        int k1 = lowest, k2 = lowest;
        while (k1 < highest && flat[flat.Lower() + k1] <= u1)
        {
            k1++;
        }
        while (k2 < highest && flat[flat.Lower() + k2] < u2)
        {
            k2++;
        }
        var box = new Box();
        for (int i = k1 - degree; i <= k2; i++)
        {
            box = box.Added(poles[poles.Lower() + i - 1].Transformed(into));
        }
        return box.Enlarged(tol);
    }

    // A spline of one span is a Bezier curve, and the control points of its part [u1, u2] come from de Casteljau's
    // subdivision, in homogeneous coordinates where it's rational: their hull holds that part, and nothing more
    private static Box BezierBox(BSplineCurve3D spline, double t0, double t1, double u1, double u2, in Transform3D into, double tol)
    {
        NCollection_Array1<Point3D> poles = spline.InternalPoles();
        NCollection_Array1<double>? weights = spline.IsRational ? spline.InternalWeightsArray() : null;
        int n = spline.Degree;
        Span<double> x = stackalloc double[n + 1], y = stackalloc double[n + 1], z = stackalloc double[n + 1], w = stackalloc double[n + 1];
        for (int i = 0; i <= n; i++)
        {
            Point3D pole = poles[poles.Lower() + i];
            double weight = weights is null ? 1.0 : weights[weights.Lower() + i];
            x[i] = pole.X * weight;
            y[i] = pole.Y * weight;
            z[i] = pole.Z * weight;
            w[i] = weight;
        }
        double span = t1 - t0;
        double s2 = Math.Clamp((u2 - t0) / span, 0.0, 1.0), s1 = Math.Clamp((u1 - t0) / span, 0.0, s2);
        // The left part up to s2: the first point of each column
        if (s2 < 1.0)
        {
            for (int r = 1; r <= n; r++)
            {
                for (int i = n; i >= r; i--)
                {
                    x[i] = (1 - s2) * x[i - 1] + s2 * x[i];
                    y[i] = (1 - s2) * y[i - 1] + s2 * y[i];
                    z[i] = (1 - s2) * z[i - 1] + s2 * z[i];
                    w[i] = (1 - s2) * w[i - 1] + s2 * w[i];
                }
            }
        }
        // Then the right part of that from s1: the last point of each column
        double s = s2 > 0.0 ? s1 / s2 : 0.0;
        if (s > 0.0)
        {
            for (int r = 1; r <= n; r++)
            {
                for (int i = 0; i <= n - r; i++)
                {
                    x[i] = (1 - s) * x[i] + s * x[i + 1];
                    y[i] = (1 - s) * y[i] + s * y[i + 1];
                    z[i] = (1 - s) * z[i] + s * z[i + 1];
                    w[i] = (1 - s) * w[i] + s * w[i + 1];
                }
            }
        }
        var box = new Box();
        for (int i = 0; i <= n; i++)
        {
            box = box.Added(new Point3D(x[i] / w[i], y[i] / w[i], z[i] / w[i]).Transformed(into));
        }
        return box.Enlarged(tol);
    }

    private static Direction3D Perpendicular(in Direction3D d)
    {
        Vector3D v = new(d);
        Vector3D other = Math.Abs(d.X) < 0.5 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        return new Direction3D(v.Cross(other));
    }

    /// <summary>
    /// What the curve does at one end of its shrunk range: its first derivative into the edge and its speed, its curvature
    /// as a number and as a vector (<paramref name="Bend"/>), and how fast its second derivative changes along it, by
    /// length (<paramref name="Twist"/>), from its third.
    /// </summary>
    private readonly record struct End(Vector3D Heading, double Speed, double Curvature, Vector3D Bend, double Twist);

    private static End EndOf(Checked c, bool atFirst)
    {
        End? kept = atFirst ? c.FromFirst : c.FromLast;
        if (kept is { } known)
        {
            return known;
        }
        c.Curve!.D3(atFirst ? c.ShrunkFirst : c.ShrunkLast, out _, out Vector3D d1, out Vector3D d2, out Vector3D d3);
        double speed = d1.Magnitude;
        End end;
        if (speed < Kerf.Engine.Geometry.Constants.Resolution())
        {
            end = new End(d1, speed, double.PositiveInfinity, new Vector3D(0, 0, 0), double.PositiveInfinity);
        }
        else
        {
            // The curvature vector: the second derivative's part across the tangent, over the speed squared
            Vector3D t = d1.Divided(speed);
            Vector3D bend = d2.Subtracted(t.Multiplied(d2.Dot(t))).Divided(speed * speed);
            end = new End(atFirst ? d1 : d1.Reversed(), speed, bend.Magnitude, bend, d3.Magnitude / (speed * speed * speed));
        }
        if (atFirst)
        {
            c.FromFirst = end;
        }
        else
        {
            c.FromLast = end;
        }
        return end;
    }

    // The box of the curve on [u1, u2] in a frame, enlarged by tol; null for an edge without a curve
    private static Box? BoxIn(Checked c, double u1, double u2, in CoordinateSystem frame, double tol)
    {
        Geometry(c);
        if (c.Geometry is not { } geometry)
        {
            return null;
        }
        Transform3D into = Transform3D.ChangeOfCoordinates(frame).Multiplied(c.Placement);
        if (c.Curve!.GetType() == CurveKind.Line)
        {
            // A line's box is its ends'
            Point3D p1 = geometry.Value(u1).Transformed(into), p2 = geometry.Value(u2).Transformed(into);
            var line = new Box();
            line = line.Added(p1).Added(p2);
            return line.Enlarged(tol);
        }
        BSplineCurve3D? spline = geometry as BSplineCurve3D ?? (geometry as TrimmedCurve3D)?.BasisCurve as BSplineCurve3D;
        if (spline is not null && PoleBox(spline, u1, u2, into, tol) is { } hull)
        {
            return hull;
        }
        var adaptor = new TransformedCurve(geometry, c.GeometryFirst, c.GeometryLast, into);
        Box box = new CurveBounds(adaptor).Box(u1, u2, tol);
        return box.IsVoid ? null : box;
    }

    // Where the two edges, on their shrunk ranges, have a point in common clear of their ends, or a length in common
    private static Crossing? Cross(Checked first, Checked second)
    {
        if (s_counts is { } counts)
        {
            counts.Intersections++;
        }
        Edge e1 = first.Edge, e2 = second.Edge;
        bool sameVertices = (first.FirstVertex.IsSame(second.FirstVertex) && first.LastVertex.IsSame(second.LastVertex))
                            || (first.FirstVertex.IsSame(second.LastVertex) && first.LastVertex.IsSame(second.FirstVertex));
        var edgeEdge = new EdgeEdge(e1, first.ShrunkFirst, first.ShrunkLast, e2, second.ShrunkFirst, second.ShrunkLast);
        edgeEdge.UseQuickCoincidenceCheck(sameVertices);
        edgeEdge.Perform();
        if (!edgeEdge.IsDone)
        {
            return null;
        }

        NCollection_Sequence<CommonPrt> parts = edgeEdge.CommonParts();
        int count = parts.Length();
        for (int i = 1; i <= count; i++)
        {
            CommonPrt part = parts[i];
            switch (part.Type())
            {
                case ShapeKind.Vertex:
                {
                    // The filler's paves: the bands between each edge's range and its shrunk range, and the tolerance beyond
                    ParameterRange r1 = part.Range1(), r2 = part.Ranges2().Value(1);
                    if (OnPave(first, r1) || OnPave(second, r2))
                    {
                        continue;
                    }
                    IntersectionTools.VertexParameters(part, out double t1, out double t2);
                    AlgoTools.MakeNewVertex(e1, t1, e2, t2, out Vertex made);
                    return new Crossing(e1, e2, Tool.Pnt(made), false, t1, t2);
                }
                case ShapeKind.Edge:
                {
                    // The filler takes a common length only of edges between the same vertices, found alone
                    if (count == 1 && sameVertices)
                    {
                        return new Crossing(e1, e2, Tool.Pnt(first.FirstVertex), true);
                    }
                    break;
                }
                default:
                    break;
            }
        }
        return null;
    }

    // What the edges' check found that the face check asks again (decision 3198): the input's faces, and each edge's
    // box and shrunk range, which are the edge's alone (its curve, range, vertices and tolerances), so the same whoever asks
    private sealed class Known
    {
        public HashSet<TShape>? InputFaces { get; set; }

        public Dictionary<TShape, Checked> Edges { get; } = new(ReferenceEqualityComparer.Instance);
    }

    private static HashSet<TShape> InputFaces(Shape input, Known? known)
    {
        if (known?.InputFaces is { } found)
        {
            return found;
        }
        var inputFaces = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (faces.Current().TShape() is { } tShape)
            {
                inputFaces.Add(tShape);
            }
        }
        if (known is not null)
        {
            known.InputFaces = inputFaces;
        }
        return inputFaces;
    }

    // The edge's Checked, the edges' check's where it's the same edge (its TShape where it's placed), else a new one, kept
    private static Checked CheckedOf(Edge edge, Known? known)
    {
        if (known is null || edge.TShape() is not { } tEdge)
        {
            return new Checked(edge, false);
        }
        if (known.Edges.TryGetValue(tEdge, out Checked? c) && c.Edge.IsSame(edge))
        {
            return c;
        }
        var made = new Checked(edge, false);
        known.Edges[tEdge] = made;
        return made;
    }

    /// <summary>
    /// An edge of the result that passes through the inside of a face the operation made or trimmed, clear of both the edge's
    /// ends (decision 3175): a face that leaves the solid, or crosses into another part of it, as a fillet wider
    /// than a wall does where it cuts into the space behind it. Where two faces cross, their curve of intersection ends on an
    /// edge of one of them, unless it closes inside both: so this, with the edges' own check, finds every crossing but a loop
    /// inside two faces. A pair is asked as the filler's edge-face level asks it (<c>IntTools_EdgeFace</c>), on the edge's
    /// shrunk range: only a point counts, as a length in a face is an edge lying on it, which the validity check reads.
    /// </summary>
    private static Crossing? ThroughFace(Shape input, Shape result, Known? known = null)
    {
        // The input's faces, and the surfaces they lie on, where they're placed; and its edges
        HashSet<TShape> inputFaces = InputFaces(input, known);
        var inputSurfaces = new List<(Surface Surface, Placement Placement)>();
        var surfaceOf = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (faces.Current().TShape() is { } tShape && surfaceOf.Add(tShape)
                && Tool.Surface(ShapeCasts.Face(faces.Current()), out Placement placement) is { } surface)
            {
                inputSurfaces.Add((surface, placement));
            }
        }
        // And its planes, as a face rebuilt on a copy of one (a chamfer's own construction, unit 13B) lies in it all the same
        var inputPlanes = new List<Plane3D>();
        foreach ((Surface surface, Placement placement) in inputSurfaces)
        {
            if (surface is PlaneSurface plane)
            {
                inputPlanes.Add(plane.Plane.Transformed(placement.Transform));
            }
        }
        var inputEdges = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var edges = new Explorer(input, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (edges.Current().TShape() is { } tEdge)
            {
                inputEdges.Add(tEdge);
            }
        }

        // Only where something else of the part could be in reach (decision 3181): first the edges the operation left
        // alone off the outer boundaries of the faces it changed, as a hole's rim or a cavity's edge. On a box, or a block whose
        // edges are all beside a face rounded, there are none, and no made face's box is found (decision 3190)
        List<Box> apart = KeptApart(input, result, inputEdges, known);
        if (apart.Count == 0)
        {
            return null;
        }

        // The faces made, each with its box and its own edges. A face trimmed from one of the input's, on its very surface, lies
        // within it where its edges do (those the edge check asks): only an edge the operation made can have come to cross it.
        // Asking the input's edges of it too costs a fillet on every edge of a box more than half again, and finds nothing
        var made = new List<(Face Face, Box Box, HashSet<TShape> Own, bool Trimmed)>();
        var reach = new Box();
        for (var faces = new Explorer(result, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            if (face.TShape() is { } tShape && inputFaces.Contains(tShape))
            {
                continue;
            }
            var own = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More(); exp.Next())
            {
                if (exp.Current().TShape() is { } tEdge)
                {
                    own.Add(tEdge);
                }
            }
            Box box = FaceBox(face, known);
            if (box.IsVoid)
            {
                continue;
            }
            bool trimmed = Tool.Surface(face, out Placement at) is { } on
                           && (inputSurfaces.Any(i => ReferenceEquals(i.Surface, on) && i.Placement.Equals(at)) || OnInputPlane(face, inputPlanes));
            made.Add((face, box, own, trimmed));
            reach = reach.Added(box);
        }
        if (made.Count == 0)
        {
            return null;
        }

        // Only where something else of the part is in reach (decision 3181): an edge the operation left alone that
        // isn't on the outer boundary of a face it changed (the faces beside the edges asked, whose own edges the edges' check
        // already asks), its box meeting a made face's. A cavity's edge behind a wall and a hole's rim in a face beside the edge
        // are such; on a box, every edge is on a face beside one rounded, and nothing more is asked. Where there's none, the
        // pass costs two walks over the faces and edges
        Box[] madeBoxes = [.. made.Where(static m => !m.Trimmed).Select(static m => m.Box)];
        if (!apart.Any(box => madeBoxes.Any(m => !m.IsOut(box))))
        {
            return null;
        }

        IntersectionContext? context = null;
        var planes = new Dictionary<TShape, Plane3D?>(ReferenceEqualityComparer.Instance);
        var cylinders = new Dictionary<TShape, (Cylinder3D Cylinder, double U0, double U1, double V0, double V1)?>(ReferenceEqualityComparer.Instance);
        var seen = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var edges = new Explorer(result, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (edge.TShape() is not { } tEdge || !seen.Add(tEdge))
            {
                continue;
            }
            Checked c = CheckedOf(edge, known);
            if (BoxOf(c) is not { } edgeBox || reach.IsOut(edgeBox))
            {
                continue;
            }
            bool edgeIsNew = !inputEdges.Contains(tEdge);
            foreach ((Face face, Box faceBox, HashSet<TShape> own, bool trimmed) in made)
            {
                if (own.Contains(tEdge) || (trimmed && !edgeIsNew) || faceBox.IsOut(edgeBox))
                {
                    continue;
                }
                if (!Shrunk(c))
                {
                    break;
                }
                if (faceBox.IsOut(c.ShrunkBox))
                {
                    continue;
                }
                // A straight edge and a plane: it crosses only if its ends lie either side, which settles most pairs at no cost
                // (an edge from a vertex of the face, or beside it); the intersector is asked only of the rest
                if (OneSide(c, face, planes))
                {
                    continue;
                }
                // A straight or circular edge and a face on an exact cylinder: it can only cross where it's the cylinder's radius from
                // its axis, within the face's angles and length, which a bound on the curve settles (decision 3195)
                if (OffCylinder(c, face, cylinders))
                {
                    continue;
                }
                if (s_counts is { } counts)
                {
                    counts.FaceIntersections++;
                }
                context ??= new IntersectionContext();
                var edgeFace = new EdgeFace();
                edgeFace.SetEdge(edge);
                edgeFace.SetFace(face);
                edgeFace.SetRange(c.ShrunkFirst, c.ShrunkLast);
                edgeFace.SetContext(context);
                edgeFace.Perform();
                if (!edgeFace.IsDone)
                {
                    continue;
                }
                NCollection_Sequence<CommonPrt> parts = edgeFace.CommonParts();
                for (int i = 1; i <= parts.Length(); i++)
                {
                    CommonPrt part = parts[i];
                    if (part.Type() != ShapeKind.Vertex || OnPave(c, part.Range1()))
                    {
                        continue;
                    }
                    double t = part.VertexParameter1();
                    if (!Passes(c, t, face, context))
                    {
                        continue;
                    }
                    return new Crossing(edge, default, c.Curve!.Value(t), false, t, Face: face);
                }
            }
        }
        return null;
    }

    // A made face's box. On a plane or a cylinder it's its edges' boxes together (each with its tolerance), widened by the
    // face's tolerance and the confusion (decision 3198): a linear function on such a face has no greatest or
    // least inside it unless it's constant along the line of the surface through that point (on a plane, any; on a cylinder,
    // the ruling, where the function doesn't change along the axis), and that line, followed within the face, meets its
    // boundary at the same value; so the face's extent in each direction is its edges'. No larger than the surface's box over
    // the face's parameter rectangle (Bounds.Add), which a face trimmed off that rectangle, as at a mitred corner, overruns.
    // Other surfaces, or a face with an edge left unboxed, are boxed as before
    private static Box FaceBox(Face face, Known? known)
    {
        if (known is not null && Tool.Surface(face, out _) is PlaneSurface or CylindricalSurface)
        {
            var box = new Box();
            bool whole = true;
            for (var exp = new Explorer(face, ShapeKind.Edge); exp.More() && whole; exp.Next())
            {
                if (BoxOf(CheckedOf(ShapeCasts.Edge(exp.Current()), known)) is { } edgeBox)
                {
                    box = box.Added(edgeBox);
                }
                else
                {
                    whole = false;
                }
            }
            if (whole && !box.IsVoid)
            {
                box = box.Enlarged(Tool.Tolerance(face) + Precision.Confusion());
                return box;
            }
        }
        var bounded = new Box();
        Bounds.Add(face, ref bounded, false);
        return bounded;
    }

    // The boxes of the edges of the input that the result keeps and that aren't on the outer wire of an input face the result
    // changed: those a made face could have come to cross (decision 3181), found before any made face's box (decision 3190)
    private static List<Box> KeptApart(Shape input, Shape result, HashSet<TShape> inputEdges, Known? known)
    {
        var boxes = new List<Box>();
        var resultFaces = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var faces = new Explorer(result, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (faces.Current().TShape() is { } tFace)
            {
                resultFaces.Add(tFace);
            }
        }
        var local = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current());
            if (face.TShape() is not { } tFace || resultFaces.Contains(tFace))
            {
                continue;
            }
            for (var exp = new Explorer(BrepTools.OuterWire(face), ShapeKind.Edge); exp.More(); exp.Next())
            {
                if (exp.Current().TShape() is { } tEdge)
                {
                    local.Add(tEdge);
                }
            }
        }
        var seen = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        for (var edges = new Explorer(result, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (edge.TShape() is not { } tEdge || !inputEdges.Contains(tEdge) || local.Contains(tEdge) || !seen.Add(tEdge))
            {
                continue;
            }
            if (BoxOf(CheckedOf(edge, known)) is { } box)
            {
                boxes.Add(box);
            }
        }
        return boxes;
    }

    // Whether a straight edge's shrunk range lies on one side of a planar face's plane, or touches it only at an end: no crossing
    // And a circle's or an ellipse's arc: its signed distance from the plane is A + B cos t + C sin t, found from three points,
    // whose least and most on the arc are at its ends or where the derivative is nought (decision 3195)
    private static bool OneSide(Checked c, Face face, Dictionary<TShape, Plane3D?> planes)
    {
        if (c.Curve is not { } curve || curve.GetType() is not (CurveKind.Line or CurveKind.Circle or CurveKind.Ellipse) || face.TShape() is not { } tFace)
        {
            return false;
        }
        if (!planes.TryGetValue(tFace, out Plane3D? known))
        {
            var surface = new FaceSurfaceAdaptor(face);
            known = surface.GetType() == SurfaceKind.Plane ? surface.Plane() : null;
            planes[tFace] = known;
        }
        if (known is not { } plane)
        {
            return false;
        }
        double tolerance = c.Tolerance + Tool.Tolerance(face) + Precision.Confusion();
        double a = plane.SignedDistanceTo(curve.Value(c.ShrunkFirst)), b = plane.SignedDistanceTo(curve.Value(c.ShrunkLast));
        if (curve.GetType() == CurveKind.Line)
        {
            return (a >= -tolerance && b >= -tolerance) || (a <= tolerance && b <= tolerance);
        }
        double d0 = plane.SignedDistanceTo(curve.Value(0)), dHalf = plane.SignedDistanceTo(curve.Value(Math.PI / 2)), dPi = plane.SignedDistanceTo(curve.Value(Math.PI));
        double mid = (d0 + dPi) / 2, cosine = (d0 - dPi) / 2, sine = dHalf - mid;
        (double least, double most) = ArcRange(mid, cosine, sine, c.ShrunkFirst, c.ShrunkLast);
        // Rounding in the three points: a part in 1e-12 of their size
        double slack = 1e-12 * (Math.Abs(mid) + Math.Abs(cosine) + Math.Abs(sine));
        return least >= -tolerance + slack || most <= tolerance - slack;
    }

    // Whether a line's or a circle's shrunk range can't meet a face on an exact cylinder (review 2's cost): split into pieces, each
    // within s h of its middle (s the curve's speed, h half the piece), so its distance from the axis is within s h of the middle's,
    // and its height along the axis too, and its angle within (s h) / (the least distance it can be at). A piece that can't be at
    // the radius, to the tolerances, or can't be within the face's parameter bounds (a box round its pcurves), can't cross; one
    // that might leaves the pair to the intersector. Exact bounds, no sampling: conservative by construction
    private static bool OffCylinder(Checked c, Face face, Dictionary<TShape, (Cylinder3D Cylinder, double U0, double U1, double V0, double V1)?> cylinders)
    {
        if (c.Curve is not { } curve || face.TShape() is not { } tFace)
        {
            return false;
        }
        CurveKind kind = curve.GetType();
        if (kind is not (CurveKind.Line or CurveKind.Circle))
        {
            return false;
        }
        if (!cylinders.TryGetValue(tFace, out var known))
        {
            var surface = new FaceSurfaceAdaptor(face);
            known = null;
            if (surface.GetType() == SurfaceKind.Cylinder)
            {
                BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
                if (u1 > u0 && v1 > v0)
                {
                    known = (surface.Cylinder(), u0, u1, v0, v1);
                }
            }
            cylinders[tFace] = known;
        }
        if (known is not { } cyl)
        {
            return false;
        }
        double speed = kind == CurveKind.Line ? 1 : curve.Circle().Radius;
        double tolerance = c.Tolerance + Tool.Tolerance(face) + Precision.Confusion();
        double r = cyl.Cylinder.Radius;
        CoordinateSystem frame = cyl.Cylinder.CoordinateSystem;
        Point3D origin = frame.Origin;
        Vector3D x = new(frame.XDirection), y = new(frame.YDirection), z = new(frame.ZDirection);
        double t1 = c.ShrunkFirst, t2 = c.ShrunkLast, length = (t2 - t1) * speed;
        if (!(length > 0) || r <= 0)
        {
            return false;
        }
        // A line never inside the cylinder, nor never outside it, can't pass through it: its squared distance from the axis is a
        // quadratic, its least on the range exact (a touch at a corner of the faces made, which is no crossing). Passing, as
        // Passes asks it, needs a point either side of the surface by more than the confusion
        double tight = Precision.Confusion();
        if (kind == CurveKind.Line)
        {
            Point3D p1 = curve.Value(t1), p2 = curve.Value(t2);
            Vector3D w1 = new(origin, p1), step = new(p1, p2);
            Vector3D w1p = w1 - z * w1.Dot(z), stepP = step - z * step.Dot(z);
            double qa = stepP.Dot(stepP), qb = 2 * w1p.Dot(stepP), qc = w1p.Dot(w1p);
            double at = qa > 0 ? Math.Clamp(-qb / (2 * qa), 0, 1) : 0;
            double least = qa * at * at + qb * at + qc, most = Math.Max(qc, qa + qb + qc);
            double inner = Math.Max(0, r - tight), outer = r + tight;
            if (least >= inner * inner * (1 + 1e-12) || most <= outer * outer * (1 - 1e-12))
            {
                return true;
            }
            // Exactly, by the band where it's at the radius (decision 3198); what that leaves, the bound below asks too
            if (LineOffCylinder(w1, step, qa, qb, qc, r, tolerance, cyl.U0, cyl.U1, cyl.V0, cyl.V1, x, y, z))
            {
                return true;
            }
        }
        int n = (int)Math.Min(4096, Math.Max(16, Math.Ceiling(length / (0.05 * r))));
        double h = (t2 - t1) / (2 * n), move = speed * h;
        for (int i = 0; i < n; i++)
        {
            Point3D p = curve.Value(t1 + (2 * i + 1) * h);
            var w = new Vector3D(origin, p);
            double along = w.Dot(z), px = w.Dot(x), py = w.Dot(y);
            double from = Math.Sqrt(px * px + py * py);
            if (Math.Abs(from - r) > move + tolerance)
            {
                continue;
            }
            if (along < cyl.V0 - move - tolerance || along > cyl.V1 + move + tolerance)
            {
                continue;
            }
            double least = from - move;
            if (least <= tolerance)
            {
                return false;
            }
            double spread = (move + tolerance) / least;
            if (spread >= Math.PI)
            {
                return false;
            }
            double u = Math.Atan2(py, px);
            double lo = cyl.U0 - spread, hi = cyl.U1 + spread;
            double k = Math.Ceiling((lo - u) / (2 * Math.PI));
            if (u + 2 * Math.PI * k <= hi)
            {
                return false;
            }
        }
        return true;
    }

    // A line against a face on an exact cylinder, exactly (review 3's cost; decision 3198). On the line's shrunk
    // range, s from 0 to 1, the squared distance from the axis is the quadratic q(s) = qa s² + qb s + qc. The intersector reports
    // a point only within the tolerance of the face (as OffCylinder's bound takes it), so at a distance from the axis within
    // the tolerance of the radius: in the band where q lies between (r − 2 tol)² and (r + 2 tol)², twice the tolerance, which
    // holds the rounding of q's coefficients many times over (checked). That band is at most two intervals, found from q's roots.
    // Over each, the height along the axis is linear, and the angle about it turns one way through less than π (the line stays
    // r − 2 tol or more from the axis there), so both ranges are their ends', and an interval whose ranges, widened by the
    // tolerance, miss the face's parameter box can't hold a reported point. One that meets the box (a touch at a corner of the
    // faces made) is settled by Passes' own test: a crossing at t needs a point within its step either side of t (a thousandth
    // of the range) that lies off the face by more than the confusion on each side, and off it outward means more than r +
    // confusion from the axis: whatever point of the cylinder a side is measured from, at an angle Δθ from the point's own, the
    // distance along its normal is ± (ρ cos Δθ − r), and ρ cos Δθ − r is at most ρ − r. Where q, convex, keeps to (r + confusion)² over the
    // interval widened by the step (its most at an end), and the line stays clear of the axis there (so each side is defined),
    // no point of the interval passes. A point at the range's ends is on its pave, which ThroughFace passes over (OnPave).
    // Anything else goes to the intersector
    private static bool LineOffCylinder(in Vector3D w1, in Vector3D step, double qa, double qb, double qc, double r, double tolerance,
                                        double u0, double u1, double v0, double v1, in Vector3D x, in Vector3D y, in Vector3D z)
    {
        double band = 2 * tolerance, confusion = Precision.Confusion();
        double scale = qa + Math.Abs(qb) + qc + (r + band) * (r + band);
        if (!(r > 10 * band) || !(qa > 0) || 1e-12 * scale > r * tolerance)
        {
            return false;
        }
        // The band: q ≤ (r + 2 tol)² less q < (r − 2 tol)², each a single interval of s as q is convex
        if (Below(qa, qb, qc, (r + band) * (r + band)) is not { } outer)
        {
            return true;
        }
        var parts = new List<(double A, double B)>(2);
        if (Below(qa, qb, qc, (r - band) * (r - band)) is { } inner && inner.B > outer.A && inner.A < outer.B)
        {
            if (inner.A > outer.A)
            {
                parts.Add((outer.A, inner.A));
            }
            if (inner.B < outer.B)
            {
                parts.Add((inner.B, outer.B));
            }
        }
        else
        {
            parts.Add(outer);
        }
        // Rounding in the roots: each interval widened by a part in 1e-9 of the range, far under Passes' step of 1e-3
        const double widen = 1e-9;
        foreach ((double a0, double b0) in parts)
        {
            double a = Math.Max(0, a0 - widen), b = Math.Min(1, b0 + widen);
            if (a > b)
            {
                continue;
            }
            Vector3D wa = w1 + step * a, wb = w1 + step * b;
            double ha = wa.Dot(z), hb = wb.Dot(z);
            bool inHeight = Math.Max(ha, hb) + band >= v0 && Math.Min(ha, hb) - band <= v1;
            double ta = Math.Atan2(wa.Dot(y), wa.Dot(x)), tb = Math.Atan2(wb.Dot(y), wb.Dot(x));
            double turn = Math.IEEERemainder(tb - ta, 2 * Math.PI);
            double spread = 2 * band / (r - band);
            double lo = ta + Math.Min(0, turn) - spread, hi = ta + Math.Max(0, turn) + spread;
            double k = Math.Ceiling((u0 - hi) / (2 * Math.PI));
            bool inAngle = lo + 2 * Math.PI * k <= u1;
            if (!inHeight || !inAngle)
            {
                continue;
            }
            // Passes' window: the step either side, a thousandth of the range
            double wa2 = Math.Max(0, a - 1e-3 - widen), wb2 = Math.Min(1, b + 1e-3 + widen);
            double qLo = qa * wa2 * wa2 + qb * wa2 + qc, qHi = qa * wb2 * wb2 + qb * wb2 + qc;
            double vertex = Math.Clamp(-qb / (2 * qa), wa2, wb2), qLeast = qa * vertex * vertex + qb * vertex + qc;
            if (Math.Max(qLo, qHi) <= (r + confusion) * (r + confusion) * (1 - 1e-12) && qLeast >= band * band * (1 + 1e-12))
            {
                continue;
            }
            return false;
        }
        return true;
    }

    // The interval of s in [0, 1] where qa s² + qb s + qc ≤ level, qa > 0; null if there's none
    private static (double A, double B)? Below(double qa, double qb, double qc, double level)
    {
        double c = qc - level, disc = qb * qb - 4 * qa * c;
        if (disc < 0)
        {
            return null;
        }
        double root = Math.Sqrt(disc);
        double q = -0.5 * (qb + (qb >= 0 ? root : -root));
        double s1 = q / qa, s2 = q != 0 ? c / q : s1;
        double a = Math.Max(0, Math.Min(s1, s2)), b = Math.Min(1, Math.Max(s1, s2));
        return a <= b ? (a, b) : null;
    }

    /// <summary>
    /// The least and most of <c>mid + cosine cos t + sine sin t</c> for t from <paramref name="first"/> to <paramref name="last"/>:
    /// at the ends, or at a turning point between, every one of them wherever the range lies (review 3's N3).
    /// </summary>
    internal static (double Least, double Most) ArcRange(double mid, double cosine, double sine, double first, double last)
    {
        double a = mid + cosine * Math.Cos(first) + sine * Math.Sin(first), b = mid + cosine * Math.Cos(last) + sine * Math.Sin(last);
        double least = Math.Min(a, b), most = Math.Max(a, b);
        double turn = Math.Atan2(sine, cosine);
        for (double k = Math.Floor((first - turn) / Math.PI); turn + k * Math.PI < last; k++)
        {
            double t = turn + k * Math.PI;
            if (t > first && t < last)
            {
                double d = mid + cosine * Math.Cos(t) + sine * Math.Sin(t);
                least = Math.Min(least, d);
                most = Math.Max(most, d);
            }
        }
        return (least, most);
    }

    // Whether a face made by the operation lies in one of the input's planes, to the confusion: same plane, either way round
    private static bool OnInputPlane(Face face, List<Plane3D> planes)
    {
        if (planes.Count == 0)
        {
            return false;
        }
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() != SurfaceKind.Plane)
        {
            return false;
        }
        Plane3D plane = surface.Plane();
        Direction3D normal = plane.CoordinateSystem.ZDirection;
        foreach (Plane3D other in planes)
        {
            if (Math.Abs(Math.Abs(normal.Dot(other.CoordinateSystem.ZDirection)) - 1) <= 1e-12
                && other.DistanceTo(plane.CoordinateSystem.Origin) <= Precision.Confusion())
            {
                return true;
            }
        }
        return false;
    }

    // Whether the edge passes through the face's surface at t, from one side to the other, rather than touching it: the signed
    // distances a thousandth of its shrunk range either side differ in sign. A contact line that just reaches a notch's edge
    // touches it (decision 2131's pinch), which is no crossing. Where either side can't be projected, it's taken as one
    private static bool Passes(Checked c, double t, Face face, IntersectionContext context)
    {
        double step = (c.ShrunkLast - c.ShrunkFirst) * 1e-3;
        double before = Math.Max(c.ShrunkFirst, t - step), after = Math.Min(c.ShrunkLast, t + step);
        if (!(before < t && t < after))
        {
            return true;
        }
        double? below = Side(c.Curve!.Value(before)), above = Side(c.Curve!.Value(after));
        if (below is not { } b || above is not { } a)
        {
            return true;
        }
        return Math.Abs(b) > Precision.Confusion() && Math.Abs(a) > Precision.Confusion() && Math.Sign(a) != Math.Sign(b);

        double? Side(Point3D p)
        {
            ProjectPointOnSurface projector = context.ProjPS(face);
            projector.Perform(p);
            if (!projector.IsDone || projector.NbPoints() == 0)
            {
                return null;
            }
            projector.LowerDistanceParameters(out double u, out double v);
            context.SurfaceAdaptor(face).D1(u, v, out Point3D on, out Vector3D du, out Vector3D dv);
            Vector3D n = du.Cross(dv);
            double length = n.Magnitude;
            return length < 1e-300 ? null : new Vector3D(on, p).Dot(n) / length;
        }
    }

    // True if the common range reaches either end of the edge's shrunk range, as the filler's IsOnPave1 reads it
    private static bool OnPave(Checked c, in ParameterRange common)
    {
        double tol = Precision.Confusion();
        var start = new ParameterRange(c.First, c.ShrunkFirst);
        var end = new ParameterRange(c.ShrunkLast, c.Last);
        return IntersectionTools.IsOnPave1(common.First(), start, tol) || IntersectionTools.IsOnPave1(common.Last(), start, tol)
               || IntersectionTools.IsOnPave1(common.First(), end, tol) || IntersectionTools.IsOnPave1(common.Last(), end, tol);
    }
}
