using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// Whether the faces of a solid are proved not to go through one another (kernel decision 95356), for the sewing's second try
/// alone: <c>Enclose</c>'s own check takes an empty section as no crossing, and the kernel's section can miss a closed loop that
/// touches no edge; the general checks don't ask about faces that share a corner, nor see past a coarse mesh.
/// </summary>
/// <remarks>
/// <para>
/// A spline surface, one that lies in a plane too, whose weights are above zero lies in the convex hull of its poles, and so does each piece of it in that of its own.
/// Cylinders, cones, spheres and tori are asked as the splines they exactly are. A plane's face lies in the hull of its edges' poles. A
/// surface with no exact spline isn't proved, nor is one turned round an axis that is none of those.
/// </para>
/// <para>
/// Two faces are cut into pieces until each piece of the one is told from each piece of the other in one of two ways. <b>Strictly
/// apart:</b> some plane between their hulls leaves more room than all the tolerances of the two faces and the one they were sewn within.
/// <b>Each on its own side of the one plane</b> chosen for the two faces, no pole further past it than the tolerance they were sewn
/// within, and one of the two pieces wholly within a strip along the edges and round the corners that the faces share, a 64th of their size wide.
/// So wherever the faces meet, neither gets past the other by more than twice the tolerance. That is in the strip as a rule, but the hull of a
/// piece whose poles all lie by a bent edge can reach further from it. The plane is the same for all the pieces, as two faces that cross along a cut would touch there, piece by piece, each pair at a plane
/// of its own, and seem clear.
/// </para>
/// <para>
/// Faces that share a curved edge that lies in no plane are so never proved, nor are ones that lie on one side of the plane of the edge
/// they share. Two planes' faces aren't asked: they meet along a line, which can only end at an edge of one of them, and the section finds
/// that. Whether a face folds or goes through itself is the kernel's own proof's to say (<see cref="AreUnfolded"/>). The pairs of pieces are counted, not timed: past any of <see cref="Limits"/>, nothing is proved.
/// </para>
/// </remarks>
internal static class FacesApart
{
    /// <summary>
    /// The most pairs of pieces compared, a pair of many poles counting for more (<see cref="Cost"/>). The pairs grow with the faces that lie near
    /// each other, so the limits do too, and a right part of many faces isn't refused for their number; the last holds the work whatever the part.
    /// </summary>
    /// <param name="EachTwo">For any two faces, over all the planes tried: clear faces that share a straight edge have needed up to 199,540, though those of most right parts need under 2,500.</param>
    /// <param name="EachNear">For the part, for every two faces whose hulls aren't told apart whole, and one <paramref name="EachTwo"/> more: more than any two faces of the many-patch boxes measured have needed.</param>
    /// <param name="InAll">For any part.</param>
    internal readonly record struct Limits(int EachTwo, int EachNear, int InAll);

    internal static readonly Limits Most = new(200_000, 2_500, 2_000_000);

    private static readonly AsyncLocal<Limits?> Given = new();

    /// <summary>Other limits in place of <see cref="Most"/>, until null is set: for the tests.</summary>
    internal static Limits? Budget
    {
        set => Given.Value = value;
    }

    /// <summary>
    /// Whether every two faces of <paramref name="solid"/> are proved clear of each other, sewn within <paramref name="tolerance"/>;
    /// if not, the first two that aren't. <paramref name="used"/> is the pairs of pieces compared.
    /// </summary>
    internal static bool AreProved(Shape solid, double tolerance, out (Face A, Face B)? left, out int used)
    {
        left = null;
        var most = Given.Value ?? Most;
        used = 0;
        var hulls = new List<Hull>();
        foreach (var face in solid.SubShapes<Face>())
        {
            if (Hull.Of(face, tolerance) is not { } hull)
            {
                left = (face, face);
                return false;
            }
            hulls.Add(hull);
        }
        // First every two whole, which tells most apart and counts those near each other
        var near = new List<(int A, int B)>();
        for (int i = 0; i < hulls.Count; i++)
        {
            Cancellation.ThrowIfRequested();
            for (int j = i + 1; j < hulls.Count; j++)
            {
                if (hulls[i].Flat is not null && hulls[j].Flat is not null)
                    continue;
                used += Cost(hulls[i].Whole, hulls[j].Whole);
                if (used > most.InAll)
                {
                    left = (hulls[i].Face, hulls[j].Face);
                    return false;
                }
                if (!Between(hulls[i].Whole, hulls[j].Whole, null, hulls[i].Loosest + hulls[j].Loosest))
                    near.Add((i, j));
            }
        }
        int inAll = (int)Math.Min(most.InAll, used + most.EachTwo + (long)most.EachNear * near.Count), done = 0;
        foreach (var (i, j) in near)
        {
            Cancellation.ThrowIfRequested();
            // The faces before this one are done with, and so are the pieces they were cut into
            for (; done < i; done++)
                hulls[done].Whole.Forget();
            if (Clear(hulls[i], hulls[j], tolerance, Math.Min(inAll, used + most.EachTwo), ref used))
                continue;
            left = (hulls[i].Face, hulls[j].Face);
            return false;
        }
        return true;
    }

    /// <summary>Whether these two faces, sewn within <paramref name="tolerance"/>, are proved clear of each other. Two planes' faces aren't asked, and so aren't proved.</summary>
    internal static bool AreProved(Face a, Face b, double tolerance)
    {
        int used = 0;
        return Hull.Of(a, tolerance) is { } one && Hull.Of(b, tolerance) is { } two && (one.Flat is null || two.Flat is null)
            && Clear(one, two, tolerance, (Given.Value ?? Most).EachTwo, ref used);
    }

    /// <summary>
    /// Whether every face of <paramref name="solid"/>, sewn within <paramref name="tolerance"/>, is proved neither to fold nor to go through itself
    /// (kernel decision 3624), a swept one by its exact spline.
    /// </summary>
    internal static bool AreUnfolded(Shape solid, double tolerance) =>
        solid.SubShapes<Face>().All(face => Hull.Of(face, tolerance) is { } hull
            && (hull.Flat is not null
                || (hull.Whole is SplinePiece { Surface: var spline } ? Surfaces.Folds(spline) : Surfaces.Folds(face)).TryGetValue(out var proof) && proof.Outcome == SurfaceFoldOutcome.Proved));

    // What a pair counts for: one, and one more for every 256 poles, as the work of comparing two pieces grows with those
    private static int Cost(Piece a, Piece b) => 1 + (a.Poles.Length + b.Poles.Length) / 256;

    private static bool Clear(Hull a, Hull b, double tolerance, int most, ref int used)
    {
        double gap = a.Loosest + b.Loosest;
        var shared = new Strip(a.Face, b.Face, Math.Max(Math.Max(a.Whole.Size, b.Whole.Size) / 64, 8 * gap));
        if (shared.IsNone)
            return InPieces(a, b, null, shared, tolerance, gap, most, ref used);
        // First the planes that do for the whole faces, then any that may for the pieces near what they share
        var planes = Planes(a, b, shared).ToList();
        var whole = planes.FindIndex(p => Keeps(a.Whole, p, -1, tolerance) && Keeps(b.Whole, p, 1, tolerance));
        if (whole >= 0)
            return InPieces(a, b, planes[whole], shared, tolerance, gap, most, ref used);
        foreach (var plane in planes)
            if (InPieces(a, b, plane, shared, tolerance, gap, most, ref used))
                return true;
        return false;
    }

    private static bool InPieces(Hull a, Hull b, (Point3D On, Vector3D Up)? plane, Strip shared, double tolerance, double gap, int most, ref int used)
    {
        var pairs = new Stack<(Piece A, Piece B)>();
        pairs.Push((a.Whole, b.Whole));
        double least = Math.Max(a.Whole.Size, b.Whole.Size) / 2048;
        while (pairs.Count > 0)
        {
            var (p, q) = pairs.Pop();
            int before = used;
            used += Cost(p, q);
            if (used > most)
                return false;
            if (used / 1000 > before / 1000)
                Cancellation.ThrowIfRequested();
            if (Between(p, q, plane, gap))
                continue;
            if (shared.Holds(p) || shared.Holds(q))
            {
                if (plane is { } one && Keeps(p, one, -1, tolerance) && Keeps(q, one, 1, tolerance))
                    continue;
            }
            // The larger that can be cut is. Pieces this small, near each other and not told apart, never will be
            bool first = p.CanCut && (!q.CanCut || p.Size >= q.Size);
            var cut = first ? p : q;
            if (!cut.CanCut || cut.Size < least)
                return false;
            var (one1, two) = cut.Halves();
            pairs.Push(first ? (one1, q) : (p, one1));
            pairs.Push(first ? (two, q) : (p, two));
        }
        return true;
    }

    // Whether no pole is further past the plane than the tolerance, on the way round
    private static bool Keeps(Piece piece, (Point3D On, Vector3D Up) plane, int side, double tolerance)
    {
        foreach (var pole in piece.Poles)
            if (side * (pole - plane.On).Dot(plane.Up) < -tolerance)
                return false;
        return true;
    }

    // The planes that two faces could touch at where they share something, the first's side down: each flat face's own; that of a curved edge
    // they share, or those through a straight one, turned about it; and one through a corner
    private static IEnumerable<(Point3D On, Vector3D Up)> Planes(Hull a, Hull b, Strip shared)
    {
        foreach (var flat in new[] { a.Flat, b.Flat })
            if (flat is { } f)
            {
                yield return f;
                yield return (f.On, -f.Up);
            }
        foreach (var edge in shared.Edges)
        {
            if (Hull.PolesOf(edge) is not { Count: > 1 } poles)
                continue;
            Point3D on = poles[0];
            var chord = poles.Select(p => p - on).MaxBy(v => v.Magnitude);
            if (chord.Magnitude == 0)
                continue;
            chord /= chord.Magnitude;
            var off = poles.Select(p => (p - on) - chord * (p - on).Dot(chord)).MaxBy(v => v.Magnitude);
            if (off.Magnitude > 1e-6)
            {
                // A curved edge lies in one plane at most
                var up = chord.Cross(off);
                up /= up.Magnitude;
                yield return (on, up);
                yield return (on, -up);
                continue;
            }
            var seen = Math.Abs(chord.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            var x = chord.Cross(seen);
            x /= x.Magnitude;
            var y = chord.Cross(x);
            for (int k = 0; k < 360; k++)
            {
                double t = Math.PI * k / 180;
                yield return (on, x * Math.Cos(t) + y * Math.Sin(t));
            }
        }
        foreach (var corner in shared.Corners)
            if (Turned(corner, a.Whole, b.Whole, b.Whole.Middle - a.Whole.Middle) is { } up)
                yield return (corner, up);
    }

    // A direction that has one's poles behind the point and the other's before it, found by turning towards each that isn't
    private static Vector3D? Turned(Point3D at, Piece a, Piece b, Vector3D start)
    {
        var ways = a.Poles.Select(p => at - p).Concat(b.Poles.Select(p => p - at)).Where(v => v.Magnitude > 1e-5).Select(v => v / v.Magnitude).ToList();
        if (ways.Count == 0)
            return null;
        var up = start.Magnitude > 0 ? start / start.Magnitude : ways[0];
        for (int turn = 0; turn < 500; turn++)
        {
            var worst = ways.MinBy(w => w.Dot(up));
            double least = worst.Dot(up);
            if (least >= 0)
                return up;
            up += worst * (-least + 1e-3);
            if (!(up.Magnitude > 1e-9))
                return null;
            up /= up.Magnitude;
        }
        return up;
    }

    // Whether some plane lies strictly between two hulls, more than the gap apart: looked for along the axes and the plane given, then along
    // the line between their nearest points (the nearest point to the origin of their difference, by Frank and Wolfe's steps)
    private static bool Between(Piece a, Piece b, (Point3D On, Vector3D Up)? plane, double gap)
    {
        if (a.Low.X > b.High.X + gap || b.Low.X > a.High.X + gap || a.Low.Y > b.High.Y + gap || b.Low.Y > a.High.Y + gap || a.Low.Z > b.High.Z + gap || b.Low.Z > a.High.Z + gap)
            return true;
        if (plane is { } one && Room(a, b, one.Up, out _, out _) > gap)
            return true;
        var between = b.Middle - a.Middle;
        for (int turn = 0; turn < 60; turn++)
        {
            double length = between.Magnitude;
            if (!(length > gap))
                return false;
            if (Room(a, b, between / length, out var far, out var close) > gap)
                return true;
            var to = close - far - between;
            double square = to.Dot(to);
            if (!(square > 0))
                return false;
            double part = Math.Clamp(-between.Dot(to) / square, 0, 1);
            if (part <= 1e-9)
                return false;
            between += to * part;
        }
        return false;
    }

    // The room between two hulls along a direction, below zero where they overlap along it, and the poles that bound it
    private static double Room(Piece a, Piece b, Vector3D way, out Point3D far, out Point3D close)
    {
        double most = double.NegativeInfinity, least = double.PositiveInfinity;
        far = close = default;
        foreach (var p in a.Poles)
            if ((p - Point3D.Origin).Dot(way) is var d && d > most)
                (most, far) = (d, p);
        foreach (var p in b.Poles)
            if ((p - Point3D.Origin).Dot(way) is var d && d < least)
                (least, close) = (d, p);
        return least - most;
    }

    // Within a distance of the edges and corners two faces share
    private sealed class Strip
    {
        private readonly List<Point3D[]> _runs = [];
        private readonly double _wide;

        internal List<Edge> Edges { get; }
        internal List<Point3D> Corners { get; }
        internal bool IsNone => _runs.Count == 0;

        internal Strip(Face a, Face b, double wide)
        {
            _wide = wide;
            var edges = b.SubShapes<Edge>().ToList();
            var corners = b.SubShapes<Vertex>().ToList();
            Edges = [.. a.SubShapes<Edge>().Where(e => edges.Any(o => o.IsSame(e)))];
            Corners = [.. a.SubShapes<Vertex>().Where(v => corners.Any(o => o.IsSame(v))).Select(v => v.Point)];
            // Points on an edge: every one of the lines between them starts and ends on it
            foreach (var edge in Edges.Where(e => !e.IsDegenerate))
                _runs.Add([.. Sewing.Samples(edge, edge.GeometryKind == GeometryKind.Line ? 2 : 257)]);
            _runs.AddRange(Corners.Select(c => new[] { c, c }));
        }

        // Whether every pole of a piece is that near one of them
        internal bool Holds(Piece piece) =>
            _runs.Exists(run =>
            {
                foreach (var pole in piece.Poles)
                {
                    bool near = false;
                    for (int i = 0; i + 1 < run.Length && !near; i++)
                    {
                        var side = run[i + 1] - run[i];
                        double square = side.Dot(side), t = square > 0 ? Math.Clamp((pole - run[i]).Dot(side) / square, 0, 1) : 0;
                        near = pole.DistanceTo(run[i] + side * t) <= _wide;
                    }
                    if (!near)
                        return false;
                }
                return true;
            });
    }

    // Some of a face's surface, by its poles
    private abstract class Piece
    {
        // One object, published by one reference write, so that no reader could see one half of it written
        private sealed record Halved(Piece One, Piece Other);
        private Halved? _halves;

        internal Point3D[] Poles { get; }
        internal Point3D Low { get; }
        internal Point3D High { get; }
        internal Point3D Middle { get; }
        internal double Size { get; }
        internal virtual bool CanCut => true;

        protected Piece(Point3D[] poles)
        {
            Poles = poles;
            Low = new(poles.Min(p => p.X), poles.Min(p => p.Y), poles.Min(p => p.Z));
            High = new(poles.Max(p => p.X), poles.Max(p => p.Y), poles.Max(p => p.Z));
            Middle = Low + (High - Low) * 0.5;
            Size = Low.DistanceTo(High);
        }

        // Cut across its longer way
        internal (Piece, Piece) Halves()
        {
            var halves = _halves;
            if (halves is null)
            {
                var (one, other) = Cut();
                _halves = halves = new Halved(one, other);
            }
            return (halves.One, halves.Other);
        }

        internal void Forget() => _halves = null;

        protected abstract (Piece, Piece) Cut();

        protected static double Length(Func<double, Point3D> at) => Enumerable.Range(0, 4).Sum(i => at(i / 4.0).DistanceTo(at((i + 1) / 4.0)));
    }

    private sealed class FlatPiece(Point3D[] poles) : Piece(poles)
    {
        internal override bool CanCut => false;

        protected override (Piece, Piece) Cut() => throw new InvalidOperationException("A flat face is one piece.");
    }

    private sealed class SplinePiece(BSplineSurface s) : Piece([.. s.ControlPoints.Values.ToArray()])
    {
        internal BSplineSurface Surface => s;

        protected override (Piece, Piece) Cut()
        {
            double u0 = s.UKnots[0], u1 = s.UKnots[^1], v0 = s.VKnots[0], v1 = s.VKnots[^1];
            if (Length(t => s.Evaluate(u0 + (u1 - u0) * t, (v0 + v1) / 2)) >= Length(t => s.Evaluate((u0 + u1) / 2, v0 + (v1 - v0) * t)))
            {
                double at = Between(s.UKnots, u0, u1);
                return (new SplinePiece(s.Segmented(u0, at, v0, v1)), new SplinePiece(s.Segmented(at, u1, v0, v1)));
            }
            else
            {
                double at = Between(s.VKnots, v0, v1);
                return (new SplinePiece(s.Segmented(u0, u1, v0, at)), new SplinePiece(s.Segmented(u0, u1, at, v1)));
            }
        }

        // The middle, or a knot near it
        private static double Between(IReadOnlyList<double> knots, double from, double to)
        {
            double middle = (from + to) / 2, knot = knots.MinBy(k => Math.Abs(k - middle));
            return Math.Abs(knot - middle) < 0.25 * (to - from) ? knot : middle;
        }
    }

    // A cylinder, cone, sphere or torus between two angles, and between two heights, or angles where it is round that way too
    private sealed class RoundPiece(FaceSurface s, bool roundV, double u0, double u1, double v0, double v1) : Piece(PolesOf(s, roundV, u0, u1, v0, v1))
    {
        protected override (Piece, Piece) Cut()
        {
            double u = (u0 + u1) / 2, v = (v0 + v1) / 2;
            return Length(t => s.Evaluate(u0 + (u1 - u0) * t, v)) >= Length(t => s.Evaluate(u, v0 + (v1 - v0) * t))
                ? (new RoundPiece(s, roundV, u0, u, v0, v1), new RoundPiece(s, roundV, u, u1, v0, v1))
                : (new RoundPiece(s, roundV, u0, u1, v0, v), new RoundPiece(s, roundV, u0, u1, v, v1));
        }

        // The poles of its exact rational spline of degree 2, a span for each quarter turn at most. An arc's middle pole is where the tangents
        // at its ends meet; and what holds of the arcs one way holds of the poles they make, turned the other way
        private static Point3D[] PolesOf(FaceSurface s, bool roundV, double u0, double u1, double v0, double v1)
        {
            static Point3D[] Arc(Func<double, Point3D> at, double from, double to)
            {
                int spans = Math.Max(1, (int)Math.Ceiling((to - from) / (Math.PI / 2) - 1e-9));
                double half = (to - from) / spans / 2, cos = Math.Cos(half);
                var poles = new List<Point3D> { at(from) };
                for (int i = 0; i < spans; i++)
                {
                    Point3D a = poles[^1], b = at(from + 2 * half * (i + 1)), chord = a + (b - a) * 0.5;
                    poles.Add(chord + (at(from + half * (2 * i + 1)) - chord) * ((1 + cos) / cos));
                    poles.Add(b);
                }
                return [.. poles];
            }
            Point3D[] Row(double u) => roundV ? Arc(v => s.Evaluate(u, v), v0, v1) : [s.Evaluate(u, v0), s.Evaluate(u, v1)];
            int across = Row(u0).Length;
            return [.. Enumerable.Range(0, across).SelectMany(j => Arc(u => Row(u)[j], u0, u1))];
        }
    }

    // A face by its poles
    private sealed class Hull
    {
        internal required Face Face { get; init; }
        internal required Piece Whole { get; init; }
        internal (Point3D On, Vector3D Up)? Flat { get; init; }

        /// <summary>The loosest tolerance of its edges and corners, and the one sewn within.</summary>
        internal required double Loosest { get; init; }

        // Null where the face is neither flat nor a surface with an exact spline
        internal static Hull? Of(Face face, double tolerance)
        {
            double loosest = face.SubShapes<Edge>().Select(e => e.Tolerance).Concat(face.SubShapes<Vertex>().Select(v => v.Tolerance)).Append(tolerance).Max();
            // A plane itself, not a spline that lies in one: that can fold out past its edges, and its poles say how far
            if (face.TryGetSurface(out var under) && Untrimmed(under) is PlaneSurface && face.TryGetPlane(out var plane))
            {
                var poles = new List<Point3D>();
                var n = plane.Axis.Direction;
                var up = new Vector3D(n.X, n.Y, n.Z);
                foreach (var edge in face.SubShapes<Edge>().Where(e => !e.IsDegenerate))
                {
                    if (PolesOf(edge) is not { } some)
                        return null;
                    // On the plane, where the face is, though the edge may lie off it within its tolerance
                    poles.AddRange(some.Select(p => p - up * (p - plane.Origin).Dot(up)));
                }
                return poles.Count == 0 ? null : new Hull { Face = face, Whole = new FlatPiece([.. poles]), Flat = (plane.Origin, up), Loosest = loosest };
            }
            if (!face.ToSurface().TryGetValue(out var on))
                return null;
            var (u, v) = on.Bounds;
            if (!double.IsFinite(u.Length + v.Length))
                return null;
            Piece? whole = on.Kind switch
            {
                SurfaceKind.Cylinder or SurfaceKind.Cone => new RoundPiece(on, false, u.Minimum, u.Maximum, v.Minimum, v.Maximum),
                SurfaceKind.Sphere or SurfaceKind.Torus => new RoundPiece(on, true, u.Minimum, u.Maximum, v.Minimum, v.Maximum),
                _ => Spline(face, on, u, v, tolerance),
            };
            return whole is null ? null : new Hull { Face = face, Whole = whole, Loosest = loosest };
        }

        private static Surface Untrimmed(Surface surface)
        {
            while (surface is TrimmedSurface trimmed)
                surface = trimmed.BasisSurface;
            return surface;
        }

        // The part of the surface that the face lies on as an exact spline, or null: an offset has none, nor a sweep of a curve that has none. One
        // turned round an axis is left out: the kernel's conversion fits it, and says nothing where that is within its tolerance
        private static SplinePiece? Spline(Face face, FaceSurface on, Interval u, Interval v, double tolerance)
        {
            if (!face.TryGetSurface(out var surface))
                return null;
            surface = Untrimmed(surface);
            if (!StaysWithin(face, surface, tolerance))
                return null;
            if (surface is BezierSurface bezier)
                surface = new BSplineSurface(bezier.ControlPoints, [0, 1], [0, 1], [bezier.UDegree + 1, bezier.UDegree + 1], [bezier.VDegree + 1, bezier.VDegree + 1],
                                             bezier.UDegree, bezier.VDegree, weights: bezier.IsURational || bezier.IsVRational ? bezier.Weights : default);
            else if (surface is ExtrusionSurface swept)
                surface = Swept(swept, u, v);
            if (surface is not BSplineSurface spline)
                return null;
            if (spline.IsUPeriodic)
                spline = spline.WithUNonPeriodic();
            if (spline.IsVPeriodic)
                spline = spline.WithVNonPeriodic();
            double u0 = spline.UKnots[0], u1 = spline.UKnots[^1], v0 = spline.VKnots[0], v1 = spline.VKnots[^1];
            double nearU = 1e-7 * (u1 - u0), nearV = 1e-7 * (v1 - v0);
            // Past its seam, or its ends: not followed
            if (u.Minimum < u0 - nearU || u.Maximum > u1 + nearU || v.Minimum < v0 - nearV || v.Maximum > v1 + nearV)
                return null;
            if (u.Minimum > u0 + nearU || u.Maximum < u1 - nearU || v.Minimum > v0 + nearV || v.Maximum < v1 - nearV)
                spline = spline.Segmented(Math.Max(u0, u.Minimum), Math.Min(u1, u.Maximum), Math.Max(v0, v.Minimum), Math.Min(v1, v.Maximum));
            if (spline.IsURational || spline.IsVRational)
                foreach (double weight in spline.Weights.Values.Span)
                    if (!(weight > 0))
                        return null;
            // The same surface at the same parameters
            for (int i = 0; i <= 4; i++)
                for (int j = 0; j <= 4; j++)
                {
                    double a = Math.Clamp(u.Minimum + u.Length * i / 4, spline.UKnots[0], spline.UKnots[^1]), b = Math.Clamp(v.Minimum + v.Length * j / 4, spline.VKnots[0], spline.VKnots[^1]);
                    if (!(spline.Evaluate(a, b).DistanceTo(on.Evaluate(a, b)) <= 1e-9 * Math.Max(1, (on.Evaluate(a, b) - Point3D.Origin).Magnitude)))
                        return null;
                }
            return new SplinePiece(spline);
        }

        // Whether the face's edges, by their curves on it, stay on the spline's own range, but for what the surface past it is within the tolerance
        // of its end: past its knots the surface goes on (kernel decision 2683), where its poles say nothing, and the face's bounds don't tell
        private static bool StaysWithin(Face face, Surface surface, double tolerance)
        {
            var all = new Interval(double.NegativeInfinity, double.PositiveInfinity);
            var (us, vs) = surface.Bounds;
            (us, vs) = (surface.IsUPeriodic ? all : us, surface.IsVPeriodic ? all : vs);
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (!edge.CurveOnFace(face).TryGetValue(out var found) || found is not { } own)
                    return false;
                var curve = own.Curve.ToCurve3D(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
                // The hull of a sixteenth of it at a time lies close to it
                for (int i = 0; i < 16; i++)
                {
                    double from = own.Range.Minimum + own.Range.Length * i / 16, to = i == 15 ? own.Range.Maximum : own.Range.Minimum + own.Range.Length * (i + 1) / 16;
                    if (PolesOf(curve, new Interval(from, to)) is not { } poles)
                        return false;
                    foreach (var p in poles)
                    {
                        double u = Math.Clamp(p.X, us.Minimum, us.Maximum), v = Math.Clamp(p.Y, vs.Minimum, vs.Maximum);
                        if ((u != p.X || v != p.Y) && !(surface.Evaluate(p.X, p.Y).DistanceTo(surface.Evaluate(u, v)) <= tolerance))
                            return false;
                    }
                }
            }
            return true;
        }

        // An extrusion over the face, by its curve's own exact spline
        private static BSplineSurface? Swept(ExtrusionSurface swept, Interval u, Interval v)
        {
            var range = swept.BasisCurve.Range;
            double near = 1e-7 * u.Length, from = Math.Max(u.Minimum, range.Minimum), to = Math.Min(u.Maximum, range.Maximum);
            if (from > u.Minimum + near || to < u.Maximum - near || !IsExact(swept.BasisCurve)
                || new TrimmedCurve3D(swept.BasisCurve, from, to).ToBSpline() is not { IsSuccess: true } made || !made.Diagnostics.IsEmpty || made.Value is not { IsPeriodic: false } row)
                return null;
            var way = swept.Direction;
            var up = new Vector3D(way.X, way.Y, way.Z);
            var poles = row.ControlPoints.SelectMany(p => new[] { p + up * v.Minimum, p + up * v.Maximum }).ToArray();
            var weights = row.IsRational ? new Grid<double>(row.Weights.SelectMany(w => new[] { w, w }).ToArray(), poles.Length / 2, 2) : default;
            return new BSplineSurface(new Grid<Point3D>(poles, poles.Length / 2, 2), [.. row.Knots], [v.Minimum, v.Maximum], [.. row.Multiplicities], [2, 2], row.Degree, 1, weights: weights);
        }

        // Whether the kernel converts a curve exactly: others it fits, and says nothing where that is within its tolerance
        private static bool IsExact(Curve3D curve)
        {
            while (curve is TrimmedCurve3D trimmed)
                curve = trimmed.BasisCurve;
            return curve is LineCurve3D or ConicCurve3D or BezierCurve3D or BSplineCurve3D;
        }

        // The poles of an edge's curve, null where it has no exact spline with weights above zero
        internal static List<Point3D>? PolesOf(Edge edge)
        {
            if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
                return null;
            return edge.GeometryKind == GeometryKind.Line ? [curve.Evaluate(range.Minimum), curve.Evaluate(range.Maximum)] : PolesOf(curve, range);
        }

        private static List<Point3D>? PolesOf(Curve3D curve, Interval range)
        {
            double from = range.Minimum, to = range.Maximum;
            if (!curve.IsPeriodic)
            {
                double near = 1e-9 * Math.Max(1, range.Length);
                (from, to) = (Math.Max(from, curve.Range.Minimum), Math.Min(to, curve.Range.Maximum));
                if (from > range.Minimum + near || to < range.Maximum - near)
                    return null;
            }
            if (!IsExact(curve) || !(to > from) || new TrimmedCurve3D(curve, from, to).ToBSpline() is not { IsSuccess: true } made || !made.Diagnostics.IsEmpty)
                return null;
            var spline = made.Value;
            return spline.IsPeriodic || spline.IsRational && spline.Weights.Any(w => !(w > 0)) ? null : [.. spline.ControlPoints];
        }
    }
}
