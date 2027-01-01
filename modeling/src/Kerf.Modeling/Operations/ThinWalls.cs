using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// The faces a thin extrusion extrudes (<see cref="ThinWall"/>, decision 4021): the band along each curve of a profile, from the
/// curve's parallel at the inside thickness to its parallel at the outside one.
/// </summary>
/// <remarks>
/// <para>
/// Along lines and arcs the parallels are lines and arcs worked by hand: each side moved across, and carried on or cut short to where
/// it meets the next. The wall is then right where its outline doesn't meet itself, which is checked, whatever the curves are.
/// </para>
/// <para>
/// Where a curve is neither, or a side doesn't survive the distance (an arc smaller than the wall), the parallels are the kernel's
/// planar offsets. Neither is trusted: a parallel at the distance d is right where every point
/// of it is d from the curve (or, past a sharp corner, d from one of the corner's sides carried on), none is nearer, and none
/// of the curve's own parallel is missing. So each edge of it is measured against the curve (lines and arcs at points along
/// them, a fitted edge at every knot span with every peak refined), and the curve's points moved by d must lie on it unless
/// another stretch of the curve is nearer. An offset that trimmed a wall where it met itself, dropped a piece or misplaced a
/// corner fails that, and the wall is refused.
/// </para>
/// <para>
/// A refusal names the largest wall of the same proportions that builds, found by halving; every wall tried is built and checked as
/// the one asked for is, so the size named is known to build.
/// </para>
/// </remarks>
internal static class ThinWalls
{
    /// <summary>The walls along a profile: their faces, in one plane where they overlap joined, and the largest distance a fitted
    /// side was found from where it belongs (0 where every side is a line or an arc, made exactly).</summary>
    internal sealed record Made(List<Face> Faces, double Deviation, bool Joined);

    // A run of joined curves, walked from its start: closed or open, the plane's normal it is seen from, and how thick the wall is
    // on its left (inside) and right
    private sealed record Run(Wire Wire, bool Closed, Frame3D Plane, double Left, double Right, double Outwards);

    /// <summary>The walls along the curves of <paramref name="profiles"/>: a face's outlines, curves in a plane, or both.</summary>
    /// <param name="profiles">Faces, sketches or curves; each is walled on its own, and walls that meet are joined.</param>
    /// <param name="wall">How thick, on which side.</param>
    /// <param name="direction">The direction they will be extruded in, or null for the normal of their plane.</param>
    internal static Made Of(IReadOnlyList<Shape> profiles, ThinWall wall, Vector3D? direction)
    {
        var faces = new List<Face>();
        double deviation = 0;
        foreach (var profile in profiles)
        {
            if (profile.IsEmpty)
                continue;
            var own = profile.Faces();
            if (own.Count > 0)
            {
                foreach (var face in own)
                {
                    var bands = Built(RunsOf(face), wall, face, ref deviation);
                    // The walls of one face's outlines that meet have closed the face up between them: not the walls asked for
                    if (bands.Count > 1 && Joined(bands).Sum(f => f.Area) is var together && bands.Sum(b => b.Area) is var apart
                        && together < apart * (1 - 1e-9))
                        throw TooThick(wall, "the walls along the face's outlines meet each other", face, RunsOf(face), alsoApart: true);
                    faces.AddRange(bands);
                }
                // The curves beside the faces have their walls too, as when given apart, extruded the way the faces are (decision 4188)
                var outlines = new HashSet<Shape>(own.SelectMany(f => f.Edges()).Select(e => (Shape)e), ShapeComparer.Same);
                var loose = profile.Edges().Where(e => !e.IsEmpty && !outlines.Contains(e)).ToList();
                if (loose.Count > 0)
                    faces.AddRange(Built(RunsOf(profile, loose, direction, Frame3D.Of(own[0]).ZDirection.ToVector()), wall, profile, ref deviation));
                continue;
            }
            var edges = profile.Edges().Where(e => !e.IsEmpty).ToList();
            if (edges.Count == 0)
                throw Failures.NoFaces("extrude", [profile], "no faces or curves were given");
            faces.AddRange(Built(RunsOf(profile, edges, direction), wall, profile, ref deviation));
        }
        return new Made(faces.Count > 1 ? Joined(faces) : faces, deviation, faces.Count > 1);
    }

    // ---- The runs of a profile ----

    private static List<Run> RunsOf(Face face)
    {
        if (!face.TryGetPlane(out _))
            throw Failures.Expected(ModelingDiagnostics.NotPlanar, "A thin wall runs along curves in a plane, and this face isn't planar.", shapes: face);
        var plane = Frame3D.Of(face);
        var outer = face.OuterWire().ValueOrFailure();
        // Which way a closed curve is offset is told by its sign (positive outwards), so a hole's inside, the face's own side, is
        // outwards of it
        return [new Run(outer, true, plane, 0, 0, 1), .. face.InnerWires().Select(w => new Run(w, true, plane, 0, 0, -1))];
    }

    private static List<Run> RunsOf(Shape profile, List<Edge> edges, Vector3D? direction, Vector3D? beside = null)
    {
        // Where three curves meet, which two are one run isn't told by the curves
        var ends = new List<(Point3D At, int Count)>();
        var near = 1e-6;
        foreach (var edge in edges)
        {
            if (edge.IsClosed)
                continue;
            foreach (var p in new[] { edge.PositionAt(0), edge.PositionAt(1) })
            {
                var k = ends.FindIndex(e => e.At.DistanceTo(p) <= near);
                if (k < 0)
                    ends.Add((p, 1));
                else
                    ends[k] = (ends[k].At, ends[k].Count + 1);
            }
        }
        if (ends.FirstOrDefault(e => e.Count > 2) is { Count: > 2 } branch)
            throw Refused($"{branch.Count} curves meet at {Formatting.Point(branch.At)}, so which of them the wall runs on along isn't told. "
                          + "Give each run of curves on its own, in a list: walls that meet are joined.", profile);
        var wires = edges.Count == 1 ? [WireExtensions.MakeWire(edges)] : OneD.EdgesToWires(edges).ToList();
        return [.. wires.Select(w => new Run(w, w.IsClosed, PlaneOf(profile, w, direction, beside), 0, 0, 1))];
    }

    // The plane of a run, its normal the way it is extruded: that of the direction given, or of the face beside it, or of the curve's own placement, or +Z
    private static Frame3D PlaneOf(Shape profile, Wire wire, Vector3D? direction, Vector3D? beside)
    {
        var start = wire.PositionAt(0);
        var tangent = wire.TangentAt(0.0);
        Vector3D[] references = direction is { } given ? [given.Normalized()]
            : [.. beside is { } face ? new[] { face } : [], profile.Placement.Frame.ZDirection.ToVector(), wire.Edges()[0].Placement.Frame.ZDirection.ToVector(), new Vector3D(0, 0, 1)];
        var own = Straight(wire) ? null : wire.CommonPlane();
        if (own is null && !Straight(wire))
            throw Failures.Expected(ModelingDiagnostics.NotPlanar, "A thin wall runs along curves in a plane, and these curves don't lie in one.", shapes: wire);
        if (own is { } plane)
        {
            var normal = plane.ZDirection.ToVector();
            foreach (var reference in references)
                if (Math.Abs(normal.Dot(reference)) > 1e-6)
                    return Frame3D.At(start, zDirection: normal * Math.Sign(normal.Dot(reference)));
            throw Refused(direction is not null
                    ? "The direction runs along the plane the curves lie in, so walls along them would have no height."
                    : "The curves stand in a plane seen from either side, so which way they are extruded isn't told: give a Direction in the options.",
                wire);
        }
        // A line lies in many planes: the one square to the direction, or to its placement's Z or +Z where the line is square to it
        foreach (var reference in references)
        {
            var across = reference - tangent * reference.Dot(tangent);
            if (direction is not null ? across.Magnitude > 1e-6 : Math.Abs(reference.Dot(tangent)) < 1e-6)
                return Frame3D.At(start, zDirection: across);
        }
        throw Refused(direction is not null
                ? "The direction runs along the line, so a wall along it would have no height."
                : "A straight line lies in many planes, so which way it is extruded isn't told: give a Direction in the options.", wire);
    }

    private static bool Straight(Wire wire)
    {
        var (start, tangent) = (wire.PositionAt(0), wire.TangentAt(0.0));
        return wire.Edges().All(e => e.GeometryKind == GeometryKind.Line
                                     && (e.PositionAt(0) - start).Cross(tangent).Magnitude <= 1e-7 && (e.PositionAt(1) - start).Cross(tangent).Magnitude <= 1e-7);
    }

    // ---- The band along a run ----

    private static List<Face> Built(List<Run> runs, ThinWall wall, Shape profile, ref double deviation)
    {
        var faces = new List<Face>();
        foreach (var run in runs)
        {
            try
            {
                faces.Add(Band(run, wall, WarningLog.Raise, false, ref deviation));
            }
            catch (WallMeetsItself e)
            {
                throw TooThick(wall, e.Message, profile, [run], alsoApart: false);
            }
        }
        return faces;
    }

    // What isn't the wall asked for: too thick for its curve
    private sealed class WallMeetsItself(string why) : Exception(why);

    // A trial, whose reason to fail nobody reads, is measured first where a wall too thick goes wrong first
    private static Face Band(Run run, ThinWall wall, Action<Diagnostic> warn, bool trial, ref double deviation)
    {
        var chain = new Chain(run);
        var (inside, outside) = (wall.InsideThickness, wall.OutsideThickness);
        // How the kernel's failures read here: at a thickness a curve can't be offset by, the offset fails or comes out in pieces
        T Offsetting<T>(Func<T> make, string why)
        {
            try
            {
                return make();
            }
            catch (Exception e) when (e is not WallMeetsItself && (Failures.IsFailure(e) || e is ArgumentException or InvalidOperationException))
            {
                throw new WallMeetsItself(why);
            }
        }
        Face face;
        if (run.Closed)
        {
            var a = Side(outside * run.Outwards, ref deviation);
            var b = Side(-inside * run.Outwards, ref deviation);
            var (outer, inner) = run.Outwards > 0 ? (a, b) : (b, a);
            face = Offsetting(() => FaceExtensions.MakeFromWires(outer, [inner], null), "the wall meets itself");
        }
        else
        {
            var left = Side(inside, ref deviation);
            var right = Side(-outside, ref deviation);
            var (l0, l1, r0, r1) = (chain.Foot(false, inside), chain.Foot(true, inside), chain.Foot(false, -outside), chain.Foot(true, -outside));
            face = Offsetting(() => FaceExtensions.MakeFromWires(
                WireExtensions.MakeWire([.. right.Edges(), ShapeBuilders.LineEdge(r1, l1), .. left.Edges(), ShapeBuilders.LineEdge(l0, r0)]), null, null), "the wall meets itself");
        }
        if (Failures.Try(() => face.IsValid) is not { IsSuccess: true, Value: true } || chain.TouchesItself(face))
            throw new WallMeetsItself("the wall meets itself");
        return face.NormalAt().Dot(run.Plane.ZDirection.ToVector()) < 0 ? (Face)(-face) : face;

        // The curve's parallel, positive to the left of an open one and outwards of a closed one; the curve itself at no distance
        Wire Side(double distance, ref double deviation)
        {
            if (distance == 0)
                return run.Wire;
            if (chain.Parallel(run.Closed ? chain.Leftwards(distance) : distance, wall.Join) is { } exact)
                return exact;
            var left = run.Closed ? chain.Leftwards(distance) : distance;
            Wire Offset(JoinKind join) => Offsetting(() => TopoUtil.AsWire(run.Closed
                ? OneD.Offset2D(run.Wire, distance, join, Modeling.Side.Both, false, run.Plane, true, warn)
                : OneD.Offset2D(run.Wire, Math.Abs(distance), join, distance > 0 ? Modeling.Side.Left : Modeling.Side.Right, false, run.Plane, true, warn)), "a side of the wall can't be made that far from the curve");
            Wire made;
            try
            {
                made = Offset(wall.Join);
                deviation = Math.Max(deviation, chain.Measure(made, left, wall.Join, trial));
            }
            catch (WallMeetsItself) when (wall.Join == JoinKind.Intersection)
            {
                // The kernel often can't join a free-form curve to its neighbor sharply; it rounds the corners, and the rounds are made sharp here
                made = Offsetting(() => chain.Sharpened(Offset(JoinKind.Arc), left), "a corner of the wall can't be made sharp");
                deviation = Math.Max(deviation, chain.Measure(made, left, wall.Join, trial));
            }
            return made;
        }
    }

    private static List<Face> Joined(List<Face> faces) =>
        [.. Failures.Doing(() => "joining the walls", () => ((Shape)faces[0]).Fuse(faces.Skip(1).Select(f => (Shape)f))).Faces()];

    // ---- Refusals ----

    private static ModelingException Refused(string message, params ReadOnlySpan<Shape> shapes) =>
        Failures.Expected(ModelingDiagnostics.ThinWallFailed, message, shapes: shapes);

    // The wall refused, with the thickest of its proportions that builds
    private static ModelingException TooThick(ThinWall wall, string why, Shape profile, List<Run> runs, bool alsoApart)
    {
        bool Builds(double factor) => BuildsAs(wall.Times(factor));
        bool BuildsAs(ThinWall tried)
        {
            using var trial = WarningLog.Trying();
            double unused = 0;
            try
            {
                var bands = runs.Select(r => Band(r, tried, _ => { }, true, ref unused)).ToList();
                return !alsoApart || Joined(bands).Sum(f => f.Area) >= bands.Sum(b => b.Area) * (1 - 1e-9);
            }
            catch (Exception e) when (e is WallMeetsItself || Failures.IsFailure(e))
            {
                return false;
            }
        }
        double builds = 0, fails = 1;
        // Down to a thickness that builds, then halved to a thousandth of the wall asked for
        for (double factor = 0.5; factor > 1e-4 && builds == 0; factor /= 2)
            if (Builds(factor))
                builds = factor;
            else
                fails = factor;
        while (builds > 0 && fails - builds > 1e-3 * builds)
        {
            var middle = (builds + fails) / 2;
            if (Builds(middle))
                builds = middle;
            else
                fails = middle;
        }
        var most = builds * wall.Thickness;
        var message = $"A thin wall {N(wall.Thickness)} thick can't be made along this profile: {why}. "
                      + (builds > 0
                          ? $"A wall {N(most)} thick{(wall is { InsideThickness: > 0, OutsideThickness: > 0 } ? ", shared between its sides as this one is," : "")} builds."
                          : "No thinner wall built either: the curves may cross or touch each other, or be too large or too small for their parallels to be fitted.");
        if (wall.Join == JoinKind.Intersection && BuildsAs(wall with { Join = JoinKind.Arc }))
            message += " With rounded corners (Join = JoinKind.Arc) the wall asked for builds.";
        var error = Diagnostic.Error(ModelingDiagnostics.ThinWallFailed, message).WithShapes([profile]);
        return Failures.Failed([builds > 0 ? error.WithValue(DiagnosticValue.Limit, most) : error]);
    }

    private static string N(double value) => value.ToString("G6", CultureInfo.InvariantCulture);

    // ---- The curve a wall runs along, measured ----

    // The run's edges as walked, and what a parallel of it is measured by
    private sealed class Chain
    {
        private readonly Run _run;
        private readonly Link[] _links;
        private readonly Vector3D _up;
        private readonly double _size;
        private readonly double _within;
        private readonly bool _leftIsInside;

        // An edge as walked: its curve, and for a line or an arc its carrier, whose distances are worked by hand
        private sealed record Link(Edge Edge, Curve3D Curve, Interval Range, bool Forward, GeometryKind Kind, Point3D Start, Point3D End,
                                   Vector3D StartTangent, Vector3D EndTangent, Point3D Center, double Radius, double Sweep);

        public Chain(Run run)
        {
            _run = run;
            _up = run.Plane.ZDirection.ToVector();
            var links = new List<Link>();
            foreach (var edge in run.Wire.OrderedEdges().ValueOrFailure())
                links.Add(LinkOf(edge));
            // Walked one way: each edge's start where the one before it ended
            for (int k = 0; k < links.Count && links.Count > 1; k++)
            {
                var next = links[(k + 1) % links.Count];
                if (k == 0 && Math.Min(links[0].Start.DistanceTo(next.Start), links[0].Start.DistanceTo(next.End)) + 1e-9
                            < Math.Min(links[0].End.DistanceTo(next.Start), links[0].End.DistanceTo(next.End)))
                    links[0] = Turned(links[0]);
                if (k > 0 && links[k - 1].End.DistanceTo(links[k].End) + 1e-9 < links[k - 1].End.DistanceTo(links[k].Start))
                    links[k] = Turned(links[k]);
            }
            _links = [.. links];
            var box = run.Wire.BoxWithWarnings();
            _size = box.Diagonal;
            var far = Math.Max(Math.Abs(box.Minimum.X), Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Minimum.Z)));
            // What a parallel may be off by: the kernel's own resolution, and rounding far from the origin
            _within = Math.Max(5e-7, 1e-9 * _size) + 1e-12 * (far + _size);
            // The kernel walks the wire as OneD.Offset2D does, from its own start; both must read left alike
            var start = run.Wire.PositionAt(0);
            if (!run.Closed && _links[0].Start.DistanceTo(start) > _links[^1].End.DistanceTo(start))
                _links = [.. _links.Reverse().Select(Turned)];
            double twice = 0;
            if (run.Closed)
            {
                var points = _links.SelectMany(l => Enumerable.Range(0, l.Kind == GeometryKind.Line ? 1 : 64).Select(i => At(l, i / 64.0))).ToList();
                for (int i = 1; i + 1 < points.Count; i++)
                    twice += (points[i] - points[0]).Cross(points[i + 1] - points[0]).Dot(_up);
            }
            _leftIsInside = twice >= 0;
        }

        // A closed curve's offset, positive outwards, as a distance to its left
        public double Leftwards(double outwards) => _leftIsInside ? -outwards : outwards;

        // The end of an open run's parallel at a distance to its left
        public Point3D Foot(bool end, double left)
        {
            var link = end ? _links[^1] : _links[0];
            var (at, tangent) = end ? (link.End, link.EndTangent) : (link.Start, link.StartTangent);
            return at + _up.Cross(tangent).Normalized() * left;
        }

        private static Point3D At(Link l, double t)
        {
            var s = l.Forward ? t : 1 - t;
            return l.Curve.Evaluate(l.Range.Minimum + (l.Range.Maximum - l.Range.Minimum) * s);
        }

        private Vector3D TangentAt(Link l, double t)
        {
            var s = l.Forward ? t : 1 - t;
            var d = l.Curve.Derivatives(l.Range.Minimum + (l.Range.Maximum - l.Range.Minimum) * s, 1).FirstDerivative;
            return (l.Forward ? d : -d).Normalized();
        }

        private Link LinkOf(Edge edge)
        {
            if (!edge.TryGetCurve(out var curve, out var range))
                throw Refused("An edge of the profile has no curve.", edge);
            var forward = edge.Orientation != Orientation.Reversed;
            var link = new Link(edge, curve, range, forward, edge.GeometryKind, default, default, default, default, default, 0, 0);
            var (center, radius, sweep) = (default(Point3D), 0.0, 0.0);
            if (link.Kind == GeometryKind.Circle)
            {
                center = edge.ArcCenter!.Value;
                radius = edge.Radius!.Value;
            }
            link = link with { Start = At(link, 0), End = At(link, 1), StartTangent = TangentAt(link, 0), EndTangent = TangentAt(link, 1), Center = center, Radius = radius };
            if (link.Kind == GeometryKind.Circle)
                sweep = (range.Maximum - range.Minimum) * Math.Sign((link.Start - center).Cross(link.StartTangent).Dot(_up));
            return link with { Sweep = sweep };
        }

        private static Link Turned(Link l) => l with
        {
            Forward = !l.Forward, Start = l.End, End = l.Start, StartTangent = -l.EndTangent, EndTangent = -l.StartTangent, Sweep = -l.Sweep,
        };

        private double DistanceTo(Link l, Point3D p)
        {
            switch (l.Kind)
            {
                case GeometryKind.Line:
                {
                    var along = (l.End - l.Start).Magnitude;
                    var t = Math.Clamp((p - l.Start).Dot(l.StartTangent), 0, along);
                    return p.DistanceTo(l.Start + l.StartTangent * t);
                }
                case GeometryKind.Circle:
                {
                    var v = p - l.Center;
                    if (Math.Abs(l.Sweep) < 2 * Math.PI - 1e-12)
                    {
                        var u = l.Start - l.Center;
                        var angle = Math.Atan2(u.Cross(v).Dot(_up), u.Dot(v)) * Math.Sign(l.Sweep);
                        if (angle < 0)
                            angle += 2 * Math.PI;
                        if (angle > Math.Abs(l.Sweep))
                            return Math.Min(p.DistanceTo(l.Start), p.DistanceTo(l.End));
                    }
                    return Math.Abs(v.Magnitude - l.Radius);
                }
                default:
                {
                    var t = DenseMeasure.ParameterNear(l.Curve, l.Range, p);
                    return l.Curve.Evaluate(t).DistanceTo(p);
                }
            }
        }

        // ---- The parallel worked by hand ----

        /// <summary>
        /// The parallel at <paramref name="left"/> to the left, each line and arc moved across and met with the next; null where a curve is
        /// neither or one doesn't survive, for the kernel's offset.
        /// </summary>
        public Wire? Parallel(double left, JoinKind join)
        {
            var n = _links.Length;
            if (_links.Any(l => l.Kind is not (GeometryKind.Line or GeometryKind.Circle) || l.Kind == GeometryKind.Circle && RadiusAt(l, left) <= _within))
                return null;
            if (n == 1 && _run.Closed)
                return ShapeBuilders.CircleWire(RadiusAt(_links[0], left), Frame3D.At(_links[0].Center, zDirection: _up));
            // Where each side starts and ends, and the rounded corners between them
            var starts = _links.Select(l => l.Start + Across(l.StartTangent) * left).ToArray();
            var ends = _links.Select(l => l.End + Across(l.EndTangent) * left).ToArray();
            var rounded = new bool[n];   // the corner after the link
            for (int k = 0; k < (_run.Closed ? n : n - 1); k++)
            {
                var (a, b) = (k, (k + 1) % n);
                var (u, v) = (_links[a].EndTangent, _links[b].StartTangent);
                var turn = u.Cross(v).Dot(_up);
                if (ends[a].DistanceTo(starts[b]) <= 1e-10 * (_size + Math.Abs(left)) || Math.Abs(turn) < 1e-10 && u.Dot(v) > 0)
                {
                    ends[a] = starts[b];
                    continue;
                }
                if (join == JoinKind.Arc && Math.Sign(turn) != Math.Sign(left))
                {
                    rounded[a] = true;
                    continue;
                }
                if (Meeting(_links[a], _links[b], left) is not { } at)
                    return null;
                ends[a] = starts[b] = at;
            }
            var edges = new List<Edge>();
            for (int k = 0; k < n; k++)
            {
                var l = _links[k];
                if (l.Kind == GeometryKind.Line)
                {
                    if ((ends[k] - starts[k]).Dot(l.StartTangent) <= _within)
                        return null;
                    edges.Add(ShapeBuilders.LineEdge(starts[k], ends[k]));
                }
                else
                {
                    // The sweep, with what the corners carried on or cut off at each end
                    var way = Math.Sign(l.Sweep);
                    var sweep = Math.Abs(l.Sweep) - way * Turn(l.Center, l.Start, starts[k]) + way * Turn(l.Center, l.End, ends[k]);
                    if (sweep * RadiusAt(l, left) <= _within || sweep >= 2 * Math.PI)
                        return null;
                    edges.Add(Arc(l.Center, starts[k], ends[k], sweep, way));
                }
                if (rounded[k])
                {
                    var (corner, next) = (l.End, starts[(k + 1) % n]);
                    var turn = Turn(corner, ends[k], next);
                    edges.Add(Arc(corner, ends[k], next, Math.Abs(turn), Math.Sign(turn)));
                }
            }
            return WireExtensions.MakeWire(edges);
        }

        private Vector3D Across(Vector3D tangent) => _up.Cross(tangent).Normalized();

        private static double RadiusAt(Link arc, double left) => arc.Radius - Math.Sign(arc.Sweep) * left;

        // The angle from a to b about a centre, the short way
        private double Turn(Point3D center, Point3D a, Point3D b)
        {
            var (u, v) = (a - center, b - center);
            return Math.Atan2(u.Cross(v).Dot(_up), u.Dot(v));
        }

        private Edge Arc(Point3D center, Point3D from, Point3D to, double sweep, int way)
        {
            var frame = Frame3D.At(center, zDirection: _up * way, xDirection: from - center);
            return ShapeBuilders.CircularEdge((center.DistanceTo(from) + center.DistanceTo(to)) / 2, frame, Angle.Zero, Angle.FromRadians(sweep));
        }

        // Where the parallels of two links carried on meet, the nearest to their corner; null where they don't
        private Point3D? Meeting(Link a, Link b, double left)
        {
            var corner = b.Start;
            if (a.Kind == GeometryKind.Line && b.Kind == GeometryKind.Line)
            {
                var turn = a.EndTangent.Cross(b.StartTangent).Dot(_up);
                // Back on itself: the sides never meet
                if (Math.Abs(turn) < 1e-10)
                    return null;
                return corner + (Across(a.EndTangent) + a.EndTangent * -((1 - a.EndTangent.Dot(b.StartTangent)) / turn)) * left;
            }
            if (a.Kind == GeometryKind.Circle && b.Kind == GeometryKind.Circle)
            {
                var apart = b.Center - a.Center;
                var d = apart.Magnitude;
                var (ra, rb) = (RadiusAt(a, left), RadiusAt(b, left));
                if (d < _within)
                    return null;
                var along = (d * d + ra * ra - rb * rb) / (2 * d);
                return OnLine(a.Center + apart * (along / d), Across(apart), ra * ra - along * along, corner);
            }
            var (line, arc) = a.Kind == GeometryKind.Line ? (a, b) : (b, a);
            var on = line.Start + Across(line.StartTangent) * left;
            var foot = on + line.StartTangent * (arc.Center - on).Dot(line.StartTangent);
            var r = RadiusAt(arc, left);
            return OnLine(foot, line.StartTangent, r * r - arc.Center.DistanceTo(foot) * arc.Center.DistanceTo(foot), corner);

            static Point3D? OnLine(Point3D foot, Vector3D way, double squared, Point3D near)
            {
                if (!(squared >= 0))
                    return null;
                var half = way * Math.Sqrt(squared);
                return (foot + half).DistanceTo(near) <= (foot - half).DistanceTo(near) ? foot + half : foot - half;
            }
        }

        // Whether the corner after a link opens to the side at the distance to the left, so a wall there goes round its outside
        private bool Opens(Link a, Link b, double left)
        {
            var turn = a.EndTangent.Cross(b.StartTangent).Dot(_up);
            return !(Math.Abs(turn) < 1e-9 && a.EndTangent.Dot(b.StartTangent) > 0) && Math.Sign(turn) != Math.Sign(left);
        }

        private IEnumerable<(Link A, Link B)> Corners() =>
            Enumerable.Range(0, _run.Closed ? _links.Length : _links.Length - 1).Select(k => (_links[k], _links[(k + 1) % _links.Length]));

        /// <summary>
        /// A parallel with rounded corners, its corners made sharp: each round, from where one side ends to where the next starts, taken out and
        /// the two sides carried on to where they meet, a line along itself, an arc round its circle, another curve along its tangent.
        /// </summary>
        public Wire Sharpened(Wire rounded, double left)
        {
            var edges = rounded.OrderedEdges().ValueOrFailure().ToList();
            foreach (var (a, b) in Corners().Where(c => Opens(c.A, c.B, left)))
            {
                var (from, to) = (a.End + Across(a.EndTangent) * left, b.Start + Across(b.StartTangent) * left);
                bool At(Point3D p, Point3D q) => p.DistanceTo(q) <= 2 * _within;
                bool Joins(Edge e, Point3D p, Point3D q) => At(e.PositionAt(0), p) && At(e.PositionAt(1), q) || At(e.PositionAt(0), q) && At(e.PositionAt(1), p);
                var round = edges.FindIndex(e => e.GeometryKind == GeometryKind.Circle && At(e.ArcCenter!.Value, b.Start) && Joins(e, from, to));
                // A round cut short, or gone, is a wall that met itself there
                if (round < 0 || Meeting(Carried(a, true), Carried(b, false), left) is not { } corner)
                    throw new WallMeetsItself("a corner of the wall can't be made sharp");
                edges.RemoveAt(round);
                edges.InsertRange(round, [Carry(a, from, corner), Carry(b, corner, to)]);
            }
            return WireExtensions.MakeWire(edges);

            Edge Carry(Link l, Point3D p, Point3D q)
            {
                if (l.Kind != GeometryKind.Circle)
                    return ShapeBuilders.LineEdge(p, q);
                var turn = Turn(l.Center, p, q);
                return Arc(l.Center, p, q, Math.Abs(turn), Math.Sign(turn));
            }

            // A curve that is no line or arc runs on as the line along its end
            static Link Carried(Link l, bool pastEnd) => l.Kind is GeometryKind.Line or GeometryKind.Circle ? l
                : pastEnd ? l with { Kind = GeometryKind.Line, Start = l.End, StartTangent = l.EndTangent }
                : l with { Kind = GeometryKind.Line, End = l.Start, EndTangent = l.StartTangent };
        }

        // How far p is from the link carried on past its ends: a line along itself, an arc round its circle, another curve along its end's
        // tangent (the kernel's sharp corner runs an offset curve on so)
        private double DistanceToCarrier(Link l, Point3D p, bool pastEnd)
        {
            switch (l.Kind)
            {
                case GeometryKind.Line:
                    return (p - l.Start).Cross(l.StartTangent).Magnitude;
                case GeometryKind.Circle:
                    return Math.Abs((p - l.Center).Magnitude - l.Radius);
                default:
                    var (at, tangent) = pastEnd ? (l.End, l.EndTangent) : (l.Start, l.StartTangent);
                    return (p - at).Cross(tangent).Magnitude;
            }
        }

        private double Distance(Point3D p)
        {
            var best = double.PositiveInfinity;
            foreach (var l in _links)
                best = Math.Min(best, DistanceTo(l, p));
            return best;
        }

        // Whether p is where a sharp corner carries a side on: past a corner opening to this side, at the distance from one of its sides
        private bool PastCorner(Point3D p, double left)
        {
            var d = Math.Abs(left);
            var n = _links.Length;
            for (int k = _run.Closed ? 0 : 1; k < n; k++)
            {
                var (a, b) = (_links[(k + n - 1) % n], _links[k]);
                var turn = a.EndTangent.Cross(b.StartTangent).Dot(_up);
                // The corner opens to the right where the walk turns left
                if (Math.Abs(turn) < 1e-9 && a.EndTangent.Dot(b.StartTangent) > 0 || Math.Sign(turn) == Math.Sign(left))
                    continue;
                // Nearest the corner; or nearer another stretch, but not nearer than the wall is thick, and between the two sides' ends
                var (nearest, off) = (Distance(p), p - b.Start);
                if (Math.Abs(off.Magnitude - nearest) > _within
                    && !(nearest >= d - _within && off.Dot(a.EndTangent) >= -_within && off.Dot(b.StartTangent) <= _within))
                    continue;
                if (Math.Abs(DistanceToCarrier(a, p, true) - d) <= 2 * _within || Math.Abs(DistanceToCarrier(b, p, false) - d) <= 2 * _within)
                    return true;
            }
            return false;
        }

        /// <summary>
        /// How far a parallel strays from <paramref name="left"/> to the curve's left, or 0 where its edges are all lines and arcs;
        /// refused where it isn't the curve's parallel.
        /// </summary>
        public double Measure(Wire side, double left, JoinKind join, bool trial)
        {
            var d = Math.Abs(left);
            // A fitted side may be off by a hundred-thousandth of its distance, as a sweep's surfaces may of their reach; how far is stated
            var fit = Math.Max(_within, 1e-5 * d);
            double largest = 0;
            // A few points of the curve, against thousands of the side
            if (trial)
                NoneMissing();
            foreach (var edge in side.Edges())
            {
                if (!edge.TryGetCurve(out var curve, out var range))
                    throw new WallMeetsItself("the side of the wall has an edge with no curve");
                var exact = curve is LineCurve3D or CircleCurve3D || edge.GeometryKind is GeometryKind.Line or GeometryKind.Circle;
                double Off(double t)
                {
                    var p = curve.Evaluate(t);
                    var off = Math.Abs(Distance(p) - d);
                    if (off > _within && join == JoinKind.Intersection && PastCorner(p, left))
                        return 0;
                    // One point too far off decides it
                    return off <= (exact ? _within : fit) ? off : throw Strays();
                }
                double worst;
                if (exact)
                    worst = Enumerable.Range(0, 17).Max(i => Off(range.Minimum + (range.Maximum - range.Minimum) * i / 16));
                else
                {
                    var (knots, each) = DenseMeasure.Stretches(curve, range);
                    worst = DenseMeasure.Largest(Off, DenseMeasure.Sites(range.Minimum, range.Maximum, knots, each));
                }
                // A line or an arc is where it belongs to rounding: more than that is said, as a fit's distance is
                if (!exact || worst > 1e-9 * _size)
                    largest = Math.Max(largest, worst);
                if (!(worst <= (exact ? _within : fit)))
                    throw Strays();
            }
            if (!trial)
                NoneMissing();
            return largest;

            static WallMeetsItself Strays() => new("the wall meets itself, or a stretch of the curve is too short or too tightly curved for it");

            // None of the curve's own parallel missing: a point of the curve moved across by the distance is on the side made, or
            // another stretch of the curve is nearer to it
            void NoneMissing()
            {
                var made = side.Edges().ToList();
                foreach (var l in _links)
                    foreach (var t in new[] { 0.02, 0.25, 0.5, 0.75, 0.98 })
                    {
                        var p = At(l, t) + _up.Cross(TangentAt(l, t)).Normalized() * left;
                        if (Distance(p) < d - _within)
                            continue;
                        if (made.Min(e => e.DistanceTo(p)) > 4 * fit)
                            throw new WallMeetsItself("a stretch of the wall's side is missing");
                    }
            }
        }

        // Whether two of the wall's edges that don't share an end come together, which its validity needn't say
        public bool TouchesItself(Face face)
        {
            var edges = face.Edges().ToList();
            var boxes = edges.Select(e => e.BoxWithWarnings()).ToList();
            var ends = edges.Select(e => new[] { e.PositionAt(0), e.PositionAt(1) }).ToList();
            for (int i = 0; i < edges.Count; i++)
                for (int j = i + 1; j < edges.Count; j++)
                {
                    if (Apart(boxes[i], boxes[j]) > 2 * _within
                        || ends[i].Any(p => ends[j].Any(q => p.DistanceTo(q) <= _within)))
                        continue;
                    if (edges[i].DistanceTo(edges[j]) <= 2 * _within)
                        return true;
                }
            return false;
        }

        private static double Apart(in BoundingBox a, in BoundingBox b) =>
            Math.Max(Math.Max(a.Minimum.X - b.Maximum.X, b.Minimum.X - a.Maximum.X),
                     Math.Max(Math.Max(a.Minimum.Y - b.Maximum.Y, b.Minimum.Y - a.Maximum.Y), Math.Max(a.Minimum.Z - b.Maximum.Z, b.Minimum.Z - a.Maximum.Z)));
    }
}
