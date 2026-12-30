// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Laws;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// Where a convex edge's blend and a concave one's overlap (decision 88712). Each takes a strip of the face beside its edge, from the edge to the
// blend's contact with the face, and stands on what is beyond it. While no strip of a convex edge covers any of a concave one's, neither blend
// changes what the other was worked out on; where they do overlap, both are wrong as worked out on the shape as it was. So the strips are what
// is asked about, across the face, and not how near the edges are through space: an edge off the end of the other, or that faces away, is near
// and nothing overlaps.
internal static partial class FilletLimits
{
    private const double OverlapRolls = 0.25; // radians: faces that meet at less go on from one another to a ball, which rolls from one to the next
    private const double OverlapSmooth = 0.05; // and to a chamfer, which stays on the face beside its edge
    private const double OverlapBent = 0.5; // radians between the faces at the two edges, past which no strip is measured and nearness settles it
    private const double OverlapSlack = 1.25; // on a curved face the strips are taken this much wider, for the bend they are measured across, and a ball that rolls over one
    private const double OverlapPast = 0.3; // and taken to run past its edge's end by this much of the distance from it

    /// <summary>How near a convex edge and a concave one come that don't meet and whose rounds overlap on a face, or on faces that go smoothly on from
    /// one another; else null. The one round takes the flat the other's ball rests on there, and rounds worked out each on the shape as it was are
    /// wrong, by ChFi3d or by anything after it (decision 88712).</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="chain">Every edge rounded, and its radius at each parameter of it.</param>
    public static Crowding? RoundsOverlap(Shape shape, IReadOnlyList<(Edge Edge, Func<double, double> Radius)> chain)
    {
        // Contacts that overlap by d on a flat lift the second ball by d^2 / 2 (r1 + r2): under the tolerance they only touch
        return Overlap(shape, [.. chain.Select(static c => c.Edge)],
                       (i, _, t, _) => chain[i].Radius(t),
                       static sum => Math.Sqrt(2 * Tolerance * sum), true);
    }

    /// <summary>As <see cref="RoundsOverlap"/>, for chamfers, each by its length on the face.</summary>
    /// <param name="shape">The shape.</param>
    /// <param name="chain">Every edge chamfered, with what was asked of its chain and the face the first length is measured on.</param>
    /// <param name="throat">Whether the lengths are throats, from the edge to the chamfer.</param>
    public static Crowding? ChamfersOverlap(Shape shape, IReadOnlyList<(Edge Edge, EdgeChamfer Spec, Face On)> chain, bool throat) =>
        Overlap(shape, [.. chain.Select(static c => c.Edge)],
                (i, face, _, between) =>
                {
                    (Edge _, EdgeChamfer spec, Face on) = chain[i];
                    double first = spec.Distance, second = spec.SecondDistance ?? first;
                    if (throat)
                    {
                        return Math.Max(first, second) / Math.Max(Math.Sin(between / 2), 0.05);
                    }
                    if (spec.Angle is { } from)
                    {
                        double left = Math.Sin(between - from.Radians);
                        second = left > 0.05 ? first * Math.Sin(from.Radians) / left : first;
                    }
                    return face.IsSame(on) ? first : second;
                },
                static _ => Tolerance, false);

    /// <summary>The radius at each parameter of an edge of a chain whose radius varies along it.</summary>
    public static Func<double, double> RadiusAlong(LawChain chain, Edge edge)
    {
        if (chain.Chain is not { } rolling || rolling.Links.FirstOrDefault(l => l.Edge.IsSame(edge)) is not { } link)
        {
            double most = chain.Law.Size;
            return _ => most;
        }
        SpineLaw law = chain.Over(chain.Law);
        return t => law.Value(StationOf(link, t));
    }

    /// <summary>For each edge of a tangent chain in its order, which spec it is chamfered by and the face the first length is measured on: its own, or
    /// carried on from the edge before or after it, on the same side.</summary>
    public static (int Spec, Face On)[] SidesAlong(Shape shape, Edge[] own, IReadOnlyList<EdgeChamfer> specs, IReadOnlyList<Face> on)
    {
        var found = new (int Spec, Face? On)[own.Length];
        for (int i = 0; i < own.Length; i++)
        {
            int at = Enumerable.Range(0, specs.Count).FirstOrDefault(s => specs[s].Edge.IsSame(own[i]), -1);
            found[i] = (at, at < 0 ? null : on[at]);
        }
        int any = Math.Max(0, Array.FindIndex(found, static f => f.Spec >= 0));
        if (found[any].Spec < 0)
        {
            return [.. own.Select(_ => (0, on[0]))];
        }
        var neighbours = new Neighbours(shape);
        for (int k = 1; k < 2 * own.Length; k++)
        {
            Carry((any + k - 1) % own.Length, (any + k) % own.Length); // on round a closed chain, or back to its start
        }
        for (int i = any - 1; i >= 0; i--)
        {
            Carry(i + 1, i);
        }
        return [.. found.Select(f => (Math.Max(f.Spec, 0), f.On ?? on[found[any].Spec]))];

        void Carry(int from, int to)
        {
            Vertex[] both = [.. own[from].AllVertices().Where(v => own[to].AllVertices().Any(w => w.IsSame(v)))];
            if (found[to].Spec >= 0 || found[from].On is not { } side || both.Length == 0)
            {
                return;
            }
            Vertex at = both[0];
            IReadOnlyList<Face> before = neighbours.Faces(own[from]), after = neighbours.Faces(own[to]);
            if (before.Count != 2 || after.Count != 2)
            {
                return;
            }
            Face other = before[0].IsSame(side) ? before[1] : before[0];
            Face next;
            if (after.Any(f => f.IsSame(side)) != after.Any(f => f.IsSame(other)))
            {
                next = after.Any(f => f.IsSame(side)) ? side : after[0].IsSame(other) ? after[1] : after[0];
            }
            else
            {
                Vector3D was = Unit(OutwardAt(side, own[from], Tool.Parameter(at, own[from])));
                double t = Tool.Parameter(at, own[to]);
                next = was.Dot(Unit(OutwardAt(after[0], own[to], t))) >= was.Dot(Unit(OutwardAt(after[1], own[to], t))) ? after[0] : after[1];
            }
            found[to] = (found[from].Spec, next);
        }
    }

    private static Vector3D Unit(Vector3D v) => v.Magnitude is > 0 and var size ? v / size : default;

    // Each concave edge against each convex one: their boxes first, then whether they share a face, and only then the strips. The reach of an edge's
    // blend is asked by its place in the chain, the face, the parameter and the angle between the faces' normals there: for a ball, its radius
    private static Crowding? Overlap(Shape shape, Edge[] chain, Func<int, Face, double, double, double> reach, Func<double, double> touching, bool rolls)
    {
        if (chain.Length < 2)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        bool[] concave = [.. chain.Select(e => IsConcave(neighbours, e))];
        if (concave.All(static c => c) || !concave.Any(static c => c))
        {
            return null;
        }
        var strips = new BlendedEdge?[chain.Length];
        for (int i = 0; i < chain.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            int at = i;
            strips[i] = neighbours.Faces(chain[i]).Count == 2 && !Tool.Degenerated(chain[i]) ? new BlendedEdge(neighbours, chain[i], (face, t, between) => reach(at, face, t, between), rolls ? concave[i] : null) : null;
        }
        double most = strips.Max(static s => s?.Most ?? 0);
        Crowding? nearest = null;
        HashSet<Shape>? asked = null;
        var boxes = new Dictionary<Shape, Box>(ShapeHasher.Instance);
        for (int i = 0; i < chain.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            if (!concave[i] || strips[i] is not { } foot)
            {
                continue;
            }
            HashSet<Shape>[]? on = null; // from each face beside the foot, as what goes on from the one is beside the other only at the foot
            for (int j = 0; j < chain.Length; j++)
            {
                // Twice each reach, for the corner two strips of one kind make where they meet
                if (concave[j] || strips[j] is not { } rim || foot.Box.Enlarged(2 * (foot.Most + rim.Most)).IsOut(rim.Box) || foot.Vertices.Any(v => rim.Vertices.Any(w => w.IsSame(v))))
                {
                    continue;
                }
                bool shared = foot.Faces.Any(f => rim.Faces.Any(g => g.IsSame(f)));
                if (!shared)
                {
                    on ??= [.. foot.Faces.Select(f => GoingOn(neighbours, foot, f, 2 * (foot.Most + most), rolls ? OverlapRolls : OverlapSmooth, boxes))];
                    if (!rim.Faces.Any(g => on.Any(its => its.Contains(g))))
                    {
                        continue;
                    }
                }
                Corners(i);
                Corners(j);
                if (Enumerable.Range(0, foot.Faces.Count).Any(side => foot.Faces[side] is var f && rim.Faces.Any(g => (g.IsSame(f) || (!shared && on![side].Contains(g))) && Overlaps(neighbours, foot, f, rim, g, touching(foot.Most + rim.Most), rolls) && Shared(i, f, j, g, touching(foot.Most + rim.Most)))))
                {
                    nearest = new Crowding(Math.Min(nearest?.Gap ?? double.PositiveInfinity, foot.Off(rim)), false);
                }
            }
        }
        return nearest ?? (rolls && OverHole() ? new Crowding(0, true) : null);

        // Whether two strips that overlap still do where corners have cut them back (decision 95002): a point counts only where both blends are the ones
        // that shape the part. Looked for as the place deepest in both, from a grid and then closer, so that a narrow piece left is found
        bool Shared(int i, Face f, int j, Face g, double touch)
        {
            BlendedEdge.Strip a = strips[i]!.On(f), b = strips[j]!.On(g);
            if (neighbours.Normal(f) is null || neighbours.Normal(g) is null)
            {
                return true;
            }
            Func<Point3D, double>[] cuts = [.. CutBack(i, f), .. CutBack(j, g)];
            return cuts.Length == 0 || a.DeepestWith(b, cuts) > touch || b.DeepestWith(a, cuts) > touch;
        }

        // How far inside what its corners leave of an edge's strip a point is, one function for each corner that cuts it back
        IEnumerable<Func<Point3D, double>> CutBack(int i, Face face)
        {
            BlendedEdge one = strips[i]!;
            for (int k = 0; k < chain.Length; k++)
            {
                if (k == i || strips[k] is not { } next || next.Vertices.FirstOrDefault(v => one.Vertices.Any(w => w.IsSame(v))) is not { IsDefault: false } at)
                {
                    continue;
                }
                if (concave[k] == concave[i])
                {
                    // Two alike that meet on the face: past the mitre between them the nearer edge's blend is the deeper
                    if (next.Faces.Any(f => f.IsSame(face)) && one.IsLike(next, face))
                    {
                        // Where they turn away from each other, as round the corner of a post, both reach into the square past the corner, and there the
                        // two together take what each would: up to the other's own reach (review of 95002)
                        yield return one.TurnsFrom(next, face, at) ? next.Within(face, at) : p => (next.Off(p) - one.Off(p)) / 2;
                    }
                }
                else if (!rolls && concave[i] && neighbours.Edges(at).All(e => chain.Any(c => c.IsSame(e))) && next.PlaneAt(at) is { } plane)
                {
                    // The upright at a foot's end, chamfered too: its flat takes the end of the foot's chamfer
                    yield return p => new Vector3D(plane.Origin, p).Dot(plane.Inward);
                }
            }
        }

        // Whether any convex edge's blend runs over a hole: ChFi3d closes over part of its mouth, and with a concave edge in the call nothing after it
        // looks. Over a hole beside a concave edge alone it was right
        bool OverHole()
        {
            asked ??= new HashSet<Shape>(chain.Select(static e => (Shape)e), ShapeHasher.Instance);
            for (int i = 0; i < chain.Length; i++)
            {
                Cancellation.ThrowIfRequested();
                if (!concave[i] && strips[i] is { } one)
                {
                    Corners(i);
                    if (RunsOver(neighbours, one, asked, one.Faces.SelectMany(f => GoingOn(neighbours, one, f, 2 * one.Most, OverlapRolls, boxes)).Distinct(ShapeHasher.Instance).Select(static f => ShapeCasts.Face(f)), boxes, touching(one.Most), f => Rounded(i, f)))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // How far inside what's left of a convex edge's strip a point of a face is at the corners where the upright is rounded too: the round follows the
        // arc there, so it reaches less far behind the corner than the mitre two sharp walls would make (decision 88719)
        Func<Point3D, double>? Rounded(int i, Face face)
        {
            BlendedEdge one = strips[i]!;
            int[] met = [.. Enumerable.Range(0, chain.Length).Where(k => k != i && strips[k] is { } other && !other.Box.IsOut(one.Box) && other.Vertices.Any(v => one.Vertices.Any(w => w.IsSame(v))))];
            Func<Point3D, double>[] cuts = [.. met.Where(k => !concave[k]).SelectMany(_ => met.Where(u => concave[u]), (k, u) => one.RoundTo(strips[k]!, strips[u]!, face)).OfType<Func<Point3D, double>>()];
            return cuts.Length == 0 ? null : p => cuts.Min(cut => cut(p));
        }

        // How far the strips of an edge go on past its ends to meet the next of the same kind, round the outside of a corner
        void Corners(int i)
        {
            BlendedEdge one = strips[i]!;
            if (one.CornersKnown)
            {
                return;
            }
            one.CornersKnown = true;
            for (int j = 0; j < chain.Length; j++)
            {
                if (j != i && concave[j] == concave[i] && strips[j] is { } other && !other.Box.IsOut(one.Box))
                {
                    one.MeetAtCorners(other);
                }
            }
        }
    }

    // Whether an edge's blend runs over an edge of the part that isn't blended and doesn't end where it does, on the faces beside it or those that go
    // on from them: a hole's rim, or a part of one where the face is split or bends across the hole. A strip may be cut back on a face
    private static bool RunsOver(Neighbours neighbours, BlendedEdge blend, HashSet<Shape> chain, IEnumerable<Face> faces, Dictionary<Shape, Box> boxes, double touching, Func<Face, Func<Point3D, double>?> cut)
    {
        Func<Point3D, double>?[] cuts = [.. blend.Faces.Select(cut)];
        Box near = blend.Box.Enlarged(2 * blend.Most);
        foreach (Face face in faces)
        {
            foreach (Edge edge in neighbours.Edges(face))
            {
                if (chain.Contains(edge) || Tool.Degenerated(edge) || neighbours.Faces(edge).Count != 2)
                {
                    continue;
                }
                if (near.IsOut(Boxed(edge, boxes)) || edge.AllVertices().Any(v => blend.Vertices.Any(w => w.IsSame(v))) || IsConcave(neighbours, edge))
                {
                    continue;
                }
                var rim = new BlendedEdge(neighbours, edge, static (_, _, _) => 0.0);
                if (!rim.Smooth && Enumerable.Range(0, cuts.Length).Any(side => rim.On(face).Under(blend.On(blend.Faces[side]), touching, 1.0, 0.0, cuts[side])))
                {
                    return true;
                }
            }
        }
        return false;
    }

    private static Box Boxed(Edge edge, Dictionary<Shape, Box> known)
    {
        if (!known.TryGetValue(edge, out Box box))
        {
            box = new Box();
            Bounds.Add(edge, ref box, false);
            known[edge] = box;
        }
        return box;
    }

    // The faces that go smoothly on from one beside an edge, one after another, and that one, as far as its blend and another could reach together
    private static HashSet<Shape> GoingOn(Neighbours neighbours, BlendedEdge from, Face start, double reach, double smooth, Dictionary<Shape, Box> boxes)
    {
        var found = new HashSet<Shape>(ShapeHasher.Instance) { start };
        Box within = from.Box.Enlarged(reach);
        Vector3D up = Unit(OutwardAt(start, from.Edge, from.Middle));
        var left = new Queue<Face>([start]);
        while (left.TryDequeue(out Face face))
        {
            foreach (Edge edge in neighbours.Edges(face))
            {
                if (Tool.Degenerated(edge) || edge.IsSame(from.Edge) || neighbours.Faces(edge) is not { Count: 2 } sides)
                {
                    continue;
                }
                Face next = sides[0].IsSame(face) ? sides[1] : sides[0];
                if (found.Contains(next) || within.IsOut(Boxed(edge, boxes)))
                {
                    continue;
                }
                Tool.Range(edge, out double a, out double b);
                Vector3D n1 = Unit(OutwardAt(face, edge, (a + b) / 2)), n2 = Unit(OutwardAt(next, edge, (a + b) / 2));
                if (n1.Dot(n2) <= 0 || n1.Cross(n2).Magnitude > smooth)
                {
                    continue;
                }
                found.Add(next);
                if (n2.Dot(up) > Math.Cos(OverlapBent)) // round a corner of the part the strips don't lie side by side
                {
                    left.Enqueue(next);
                }
            }
        }
        return found;
    }

    /// <summary>Why the blends of a convex edge and a concave one can't be built together.</summary>
    /// <param name="Gap">How near the edges come, where the blends overlap.</param>
    /// <param name="Hole">Whether they don't overlap, and the convex edge's runs over a hole.</param>
    public sealed record Crowding(double Gap, bool Hole);

    // Whether the strips of two edges on one flat, or on faces that go on from one another, overlap by more than a touch
    private static bool Overlaps(Neighbours neighbours, BlendedEdge one, Face f, BlendedEdge other, Face g, double touching, bool rolls)
    {
        bool flat = neighbours.Normal(f) is { } n1 && neighbours.Normal(g) is { } n2 && new Vector3D(n1).Cross(new Vector3D(n2)).Magnitude < 1e-6;
        BlendedEdge.Strip a = one.On(f), b = other.On(g);
        if (flat)
        {
            return a.Under(b, touching, 1.0, 0.0) || b.Under(a, touching, 1.0, 0.0);
        }
        // Past a bend a ball reaches further than on the face it started on
        double reach = (rolls && !f.IsSame(g) ? OverlapSlack : 1.0) * (a.Most + b.Most);
        if (!(one.Off(other, reach) < reach - touching))
        {
            return false;
        }
        double wider = OverlapSlack, past = OverlapPast;
        if (!rolls && f.IsSame(g) && new FaceSurfaceAdaptor(f) is var round && round.GetType() == SurfaceKind.Cylinder)
        {
            // A chamfer lies in the plane square to its edge, and there a cylinder leaves the line the strip is measured by s^2 / 2R off to the side,
            // which the other edge's strip, at an angle of no more than both bend together, sees as less than that angle squared over 4
            double bend = (a.Most + b.Most) / round.Cylinder().Radius;
            (wider, past) = (Math.Min(1 + bend * bend / 4, wider), Math.Min(bend * bend / 2, past));
        }
        return a.BentFrom(b) > OverlapBent || a.Under(b, 0.0, wider, past) || b.Under(a, 0.0, wider, past);
    }

    // An edge blended, and the strip the blend takes of each face beside it
    private sealed class BlendedEdge
    {
        private readonly Neighbours _neighbours;
        private readonly Func<Face, double, double, double> _reach;
        private readonly (Curve2D? Curve, FaceSurfaceAdaptor Surface)[] _sides;
        private readonly EdgeCurveAdaptor _curve;
        private readonly bool? _ball;
        private readonly double _a, _b;
        private readonly double? _between;
        private readonly Dictionary<Shape, Strip> _strips = new(ShapeHasher.Instance);
        private (double T, Point3D Point)[]? _points;
        private double _step;

        /// <param name="neighbours">The shape's edges and faces.</param>
        /// <param name="edge">The edge.</param>
        /// <param name="reach">How far the blend reaches on a face at a parameter, given the angle between the faces' normals; for a ball, its radius.</param>
        /// <param name="ball">For a ball's blend, whether the edge is concave; else null.</param>
        public BlendedEdge(Neighbours neighbours, Edge edge, Func<Face, double, double, double> reach, bool? ball = null)
        {
            (_neighbours, _reach, _ball, Edge, _curve) = (neighbours, reach, ball, edge, new EdgeCurveAdaptor(edge));
            Tool.Range(edge, out _a, out _b);
            Faces = neighbours.Faces(edge);
            _sides = [.. Faces.Select(f => (Tool.CurveOnSurface(edge, f, out _, out _), new FaceSurfaceAdaptor(f)))];
            Vertices = [.. edge.AllVertices()];
            var box = new Box();
            Bounds.Add(edge, ref box, false);
            Box = box;
            _between = _curve.GetType() == CurveKind.Line && _sides.All(static s => s.Surface.GetType() == SurfaceKind.Plane) ? Between(_a) : null;
            Most = Enumerable.Range(0, 9).Max(i =>
            {
                double t = _a + (_b - _a) * i / 8, between = Between(t);
                return Enumerable.Range(0, Faces.Count).Max(side => Reaches(side, t, between));
            });
        }

        // The angle between the faces' outward normals at a parameter: the same all along a straight edge of two flats
        private double Between(double t)
        {
            if (_between is { } same)
            {
                return same;
            }
            Vector3D n1 = Up(0, t), n2 = Up(1, t);
            return Math.Atan2(n1.Cross(n2).Magnitude, n1.Dot(n2));
        }

        // How far the blend reaches on a face at a parameter
        private double Reaches(int side, double t, double between)
        {
            double size = _reach(Faces[side], t, between);
            if (_ball is not { } concave)
            {
                return size;
            }
            double flat = size * Math.Tan(Math.Min(between, 0.95 * Math.PI) / 2);
            return _sides.All(static s => s.Surface.GetType() == SurfaceKind.Plane) ? flat : BallContact(side, t, between, concave ? size : -size) ?? flat;
        }

        // The distance from the edge to a ball's contact with a face, each face taken in the plane across the edge as the circle it bends by there: a
        // bar's surface that falls away from the edge lets the ball on to it far further along the wall across it. The centre x is off each face by the
        // radius r, positive outside: n.x - k x.x / 2 = r - k r^2 / 2 for its normal n and bend k. So x = r a + w b, with n.a = 1 and n.b = k for
        // both faces, and w = (x.x - r^2) / 2, the lesser root of a quadratic. Null where the ball fits nowhere
        private double? BallContact(int side, double t, double between, double r)
        {
            Vector3D n1 = Unit(Up(0, t)), n2 = Unit(Up(1, t));
            double k1 = Bend(0, t, n1), k2 = Bend(1, t, n2), cos = n1.Dot(n2), under = 1 - cos * cos;
            if (between > 0.95 * Math.PI || under < 1e-8)
            {
                return null;
            }
            Vector3D a = (n1 + n2) / (1 + cos), b = ((k1 - k2 * cos) * n1 + (k2 - k1 * cos) * n2) / under;
            double half = 1 - r * a.Dot(b), last = r * r * (a.Dot(a) - 1), root = half * half - b.Dot(b) * last;
            if (half <= 0 || root < 0)
            {
                return null;
            }
            Vector3D centre = r * a + last / (half + Math.Sqrt(root)) * b;
            (Vector3D n, double k) = side == 0 ? (n1, k1) : (n2, k2);
            double up = n.Dot(centre), along = (centre - up * n).Magnitude;
            return Math.Abs(k) * along < 1e-9 ? along : Math.Abs(2 * Math.Sin(Math.Atan2(k * along, 1 - k * up) / 2) / k);
        }

        // How much a face bends across the edge, positive towards its outward side
        private double Bend(int side, double t, Vector3D normal)
        {
            if (_sides[side].Surface.GetType() == SurfaceKind.Plane || _sides[side].Curve is not { } on)
            {
                return 0;
            }
            _curve.D1(t, out _, out Vector3D tangent);
            Vector3D across = Unit(normal.Cross(tangent));
            Point2D uv = on.Value(t);
            _sides[side].Surface.D2(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
            double e = du.Dot(du), f = du.Dot(dv), g = dv.Dot(dv), whole = e * g - f * f;
            if (!(whole > 1e-14 * e * g))
            {
                return 0;
            }
            double u = (g * across.Dot(du) - f * across.Dot(dv)) / whole, v = (e * across.Dot(dv) - f * across.Dot(du)) / whole;
            return u * u * normal.Dot(duu) + 2 * u * v * normal.Dot(duv) + v * v * normal.Dot(dvv);
        }

        // A face's outward normal at a parameter of the edge
        private Vector3D Up(int side, double t) => OutwardAt(Faces[side], _sides[side].Curve, _sides[side].Surface, t);

        public Edge Edge { get; }

        public IReadOnlyList<Face> Faces { get; }

        public Vertex[] Vertices { get; }

        public Box Box { get; }

        /// <summary>The most its blend reaches on either face.</summary>
        public double Most { get; }

        /// <summary>Whether the faces beside it are tangent there.</summary>
        public bool Smooth => Between(Middle) < 0.01;

        public double Middle => (_a + _b) / 2;

        public bool CornersKnown { get; set; }

        public Strip On(Face face) => _strips.TryGetValue(face, out Strip? known) ? known : _strips[face] = new Strip(this, face);

        // Its points, enough of them that between two the curve bends little
        private (double T, Point3D Point)[] Points
        {
            get
            {
                if (_points is null)
                {
                    int count = _curve.GetType() switch
                    {
                        CurveKind.Line => 16,
                        CurveKind.BSplineCurve => Math.Clamp(4 * _curve.BSpline().Knots.Count, 64, 1024),
                        _ => 64,
                    };
                    _points = [.. Enumerable.Range(0, count + 1).Select(i => _a + (_b - _a) * i / count).Select(t => (t, _curve.Value(t)))];
                    _step = Enumerable.Range(1, count).Max(i => _points[i].Point.DistanceTo(_points[i - 1].Point));
                }
                return _points;
            }
        }

        // The nearest of its points to one, by golden section between the samples beside the nearest; the sample itself where that is out of reach
        private (double T, Point3D Point, double Distance) Nearest(Point3D to, double within)
        {
            (double T, Point3D Point)[] points = Points;
            if (_curve.GetType() == CurveKind.Line)
            {
                Vector3D along = new(points[0].Point, points[^1].Point);
                double share = Math.Clamp(new Vector3D(points[0].Point, to).Dot(along) / along.Dot(along), 0, 1);
                Point3D foot = points[0].Point + share * along;
                return (_a + (_b - _a) * share, foot, foot.DistanceTo(to));
            }
            if (_curve.GetType() == CurveKind.Circle)
            {
                Frame3D at = _curve.Circle().Frame;
                Vector3D from = new(at.Origin, to);
                double turn = Math.Atan2(from.Dot(new Vector3D(at.YDirection)), from.Dot(new Vector3D(at.XDirection))), past = turn - _a;
                double angle = _a + past - Math.Floor(past / (2 * Math.PI)) * 2 * Math.PI;
                if (angle > _b)
                {
                    angle = points[0].Point.DistanceTo(to) <= points[^1].Point.DistanceTo(to) ? _a : _b;
                }
                Point3D foot = _curve.Value(angle);
                return (angle, foot, foot.DistanceTo(to));
            }
            int best = 0;
            double least = double.PositiveInfinity;
            for (int i = 0; i < points.Length; i++)
            {
                double d = points[i].Point.DistanceTo(to);
                if (d < least)
                {
                    (best, least) = (i, d);
                }
            }
            if (least - _step > within)
            {
                return (points[best].T, points[best].Point, least);
            }
            (double t, double off) = Least(s => _curve.Value(s).DistanceTo(to), points[Math.Max(best - 1, 0)].T, points[Math.Min(best + 1, points.Length - 1)].T);
            return off < least ? (t, _curve.Value(t), off) : (points[best].T, points[best].Point, least);
        }

        /// <summary>How near another edge comes: from the points of this one that are nearest it, and between them. No closer figure is found where
        /// it is past a limit.</summary>
        public double Off(BlendedEdge other, double limit = double.PositiveInfinity)
        {
            (double T, Point3D Point)[] points = Points;
            double[] off = [.. points.Select(p => other.Nearest(p.Point, limit + _step).Distance)];
            double least = off.Min();
            if (least - _step - other._step > limit)
            {
                return least;
            }
            foreach (int i in Enumerable.Range(0, points.Length).Where(i => off[i] - _step <= least && (i == 0 || off[i] <= off[i - 1]) && (i == points.Length - 1 || off[i] <= off[i + 1])).OrderBy(i => off[i]).Take(4).ToArray())
            {
                least = Math.Min(least, Least(t => other.Nearest(_curve.Value(t), double.PositiveInfinity).Distance, points[Math.Max(i - 1, 0)].T, points[Math.Min(i + 1, points.Length - 1)].T).Value);
            }
            return least;
        }

        // Where a function with one low between two ends is least
        private static (double At, double Value) Least(Func<double, double> f, double low, double high)
        {
            double ratio = (Math.Sqrt(5) - 1) / 2;
            double x1 = high - ratio * (high - low), x2 = low + ratio * (high - low), f1 = f(x1), f2 = f(x2);
            for (int i = 0; i < 32; i++)
            {
                if (f1 <= f2)
                {
                    (high, x2, f2) = (x2, x1, f1);
                    x1 = high - ratio * (high - low);
                    f1 = f(x1);
                }
                else
                {
                    (low, x1, f1) = (x1, x2, f2);
                    x2 = low + ratio * (high - low);
                    f2 = f(x2);
                }
            }
            return f1 <= f2 ? (x1, f1) : (x2, f2);
        }

        // The unit way out past an end
        private Vector3D Out(bool end)
        {
            _curve.D1(end ? _b : _a, out _, out Vector3D tangent);
            return Unit(end ? tangent : tangent.Reversed());
        }

        /// <summary>Where another edge of the same kind meets this one at a corner that the strips are on the outside of, both go on until they meet.</summary>
        public void MeetAtCorners(BlendedEdge other)
        {
            foreach ((bool end, bool its) in new[] { (false, false), (false, true), (true, false), (true, true) })
            {
                Point3D corner = _curve.Value(end ? _b : _a);
                if (!Vertices.Any(v => other.Vertices.Any(w => w.IsSame(v))) || corner.DistanceTo(other._curve.Value(its ? other._b : other._a)) > 1e-4)
                {
                    continue;
                }
                foreach (Face face in Faces.Where(f => _neighbours.Normal(f) is not null && other.Faces.Any(g => g.IsSame(f))))
                {
                    Strip mine = On(face), theirs = other.On(face);
                    Vector3D on = Out(end), next = other.Out(its).Reversed();
                    double turn = Math.Min(Math.Atan2(on.Cross(next).Magnitude, on.Dot(next)), 5 * Math.PI / 6);
                    if (turn < 0.02 || next.Dot(mine.Into(end ? _b : _a)) >= 0)
                    {
                        continue;
                    }
                    double goesOn = (theirs.Reach(its ? other._b : other._a) - mine.Reach(end ? _b : _a) * Math.Cos(turn)) / Math.Sin(turn);
                    mine.GoesOn(end, Math.Max(goesOn, 0));
                }
            }
        }

        /// <summary>How far inside the round of this edge and the next a point is where they go round a concave upright rounded in the same call:
        /// between the arc's ends the contact is an arc about the upright round's axis, and elsewhere nothing is cut. What is within
        /// the reach of the corner itself counts too, as the edges built one after another go round that. Null where they don't meet at a
        /// corner of straight edges square to the upright, or not all three have one radius.</summary>
        public Func<Point3D, double>? RoundTo(BlendedEdge next, BlendedEdge upright, Face face)
        {
            if (upright._between is not { } turn || turn < 0.02 || upright._curve.GetType() != CurveKind.Line || !next.Faces.Any(f => f.IsSame(face)) || !IsLike(next, face)
                || Vertices.FirstOrDefault(v => next.Vertices.Any(w => w.IsSame(v)) && upright.Vertices.Any(w => w.IsSame(v))) is not { IsDefault: false } at)
            {
                return null;
            }
            Vector3D up = upright.Out(false), along = Out(At(at) == _b).Reversed(), its = next.Out(next.At(at) == next._b).Reversed(), out1 = Unit(along + its);
            if (Math.Abs(along.Dot(up)) > 1e-9 || Math.Abs(its.Dot(up)) > 1e-9)
            {
                return null;
            }
            double arc = upright.Most / Math.Tan(turn / 2), most = On(face).Most;
            if (Math.Abs(arc - _reach(face, _a, Between(_a))) > Tolerance)
            {
                return null;
            }
            Point3D corner = Tool.Pnt(at), centre = corner + arc / Math.Cos(turn / 2) * out1;
            return p =>
            {
                Vector3D to = new(centre, p);
                return to.Dot(along) < 0 && to.Dot(its) < 0 ? Math.Max(arc + most - (to - to.Dot(up) * up).Magnitude, most - p.DistanceTo(corner)) : double.PositiveInfinity;
            };
        }

        /// <summary>How far a point is from the edge.</summary>
        public double Off(Point3D point) => Nearest(point, double.PositiveInfinity).Distance;

        /// <summary>Whether another edge's blend takes the same section of a face as this one's: straight edges of flats at one angle, with one reach.</summary>
        public bool IsLike(BlendedEdge other, Face face)
        {
            if (_between is not { } mine || other._between is not { } theirs || Math.Abs(mine - theirs) > 1e-9 || Faces.Count != 2 || other.Faces.Count != 2)
            {
                return false;
            }
            return Same(On(face), other.On(face)) && Same(On(Beside(this)), other.On(Beside(other)));

            Face Beside(BlendedEdge edge) => edge.Faces[0].IsSame(face) ? edge.Faces[1] : edge.Faces[0];

            static bool Same(Strip a, Strip b) => a.Reach(a.Start) is var reach && Math.Abs(a.Most - reach) < Tolerance && Math.Abs(b.Most - reach) < Tolerance && Math.Abs(b.Reach(b.Start) - reach) < Tolerance;
        }

        /// <summary>Whether a straight edge that meets this one at a vertex goes from there to the side of the face this one's blend isn't on.</summary>
        public bool TurnsFrom(BlendedEdge next, Face face, Vertex at) => On(face).Into(At(at)).Dot(next.Out(next.At(at) == next._b)) > 1e-9;

        /// <summary>How far inside this straight edge's reach across a flat face a point is, the edge taken to go on for ever.</summary>
        public Func<Point3D, double> Within(Face face, Vertex at)
        {
            Strip strip = On(face);
            Point3D corner = Tool.Pnt(at);
            Vector3D into = strip.Into(At(at));
            double most = strip.Most;
            return p => most - (p - corner).Dot(into);
        }

        // The parameter of the end at a vertex
        private double At(Vertex vertex)
        {
            Point3D corner = Tool.Pnt(vertex);
            return corner.DistanceTo(_curve.Value(_a)) <= corner.DistanceTo(_curve.Value(_b)) ? _a : _b;
        }

        /// <summary>The plane of a straight edge's chamfer between two flats, and the unit way into what it leaves; null for any other.</summary>
        public (Point3D Origin, Vector3D Inward)? PlaneAt(Vertex vertex)
        {
            if (_between is null || Faces.Count != 2)
            {
                return null;
            }
            double t = At(vertex);
            Strip one = On(Faces[0]), other = On(Faces[1]);
            Vector3D first = one.Reach(t) * one.Into(t), second = other.Reach(t) * other.Into(t);
            Vector3D inward = Unit((second - first).Cross(Out(false)));
            return inward.Magnitude > 0 ? (_curve.Value(t) + first, inward.Dot(first) > 0 ? inward : inward.Reversed()) : null;
        }

        /// <summary>The strip of one face between the edge and the blend's contact there.</summary>
        internal sealed class Strip(BlendedEdge edge, Face face)
        {
            private BlendedEdge Owner => edge;

            private readonly int _side = edge.Faces[0].IsSame(face) ? 0 : 1;
            private readonly bool _reversed = edge._neighbours.Oriented(face, edge.Edge).Orientation == Orientation.Reversed;
            private double _before, _after; // how far it goes on past the edge's ends, at the contact

            private double[]? _reaches; // at the edge's points

            public void GoesOn(bool end, double by) => (_before, _after) = end ? (_before, Math.Max(_after, by)) : (Math.Max(_before, by), _after);

            public double Reach(double t)
            {
                int pieces = edge.Points.Length - 1;
                double[] reaches = Reaches;
                double at = Math.Clamp((t - edge._a) / (edge._b - edge._a), 0, 1) * pieces;
                int i = Math.Min((int)at, pieces - 1);
                return reaches[i] + (reaches[i + 1] - reaches[i]) * (at - i);
            }

            /// <summary>The most the blend reaches on this face.</summary>
            public double Most => Reaches.Max();

            private double[] Reaches => _reaches ??= [.. edge.Points.Select(p => edge.Reaches(_side, p.T, edge.Between(p.T)))];

            /// <summary>The unit way into the face, square to the edge.</summary>
            public Vector3D Into(double t)
            {
                edge._curve.D1(t, out _, out Vector3D tangent);
                return Unit(edge.Up(_side, t).Cross(_reversed ? tangent.Reversed() : tangent));
            }

            /// <summary>The parameter it starts at.</summary>
            public double Start => edge._a;

            /// <summary>The most a point of the face can be inside this strip, inside another and inside every cut there is, as looked for across this
            /// one; infinite where that can't be settled.</summary>
            public double DeepestWith(Strip other, Func<Point3D, double>[] cuts)
            {
                const int across = 12;
                bool goesOn = _before > 0 || _after > 0;
                double wide = Most, pitch = Math.Min(wide, other.Most) / 6, low = edge._a, high = edge._b;
                edge._curve.D1(edge._a, out _, out Vector3D tangent);
                double speed = tangent.Magnitude;
                if (goesOn)
                {
                    if (edge._curve.GetType() != CurveKind.Line)
                    {
                        return double.PositiveInfinity;
                    }
                    (low, high) = (low - _before / speed, high + _after / speed);
                }
                double length = (edge.Points.Length - 1) * edge._step + _before + _after;
                if (!(pitch > 0) || length / pitch > 4096)
                {
                    return double.PositiveInfinity;
                }
                int along = Math.Max(16, (int)Math.Ceiling(length / pitch));
                double reach = wide + new Vector3D(other.Most, Math.Max(other._before, other._after), 0).Magnitude + pitch;
                var found = new List<(double Value, double T, double S)>();
                for (int i = 0; i <= along; i++)
                {
                    double t = low + (high - low) * i / along;
                    if (other.Nearest(edge._curve.Value(t)).Distance <= reach)
                    {
                        found.AddRange(Enumerable.Range(0, across + 1).Select(k => (In(t, wide * k / across), t, wide * k / across)));
                    }
                }
                double most = double.NegativeInfinity;
                foreach ((double value, double t0, double s0) in found.OrderByDescending(static p => p.Value).Take(8))
                {
                    (double best, double t, double s) = (value, t0, s0);
                    double dt = (high - low) / along, ds = wide / across;
                    for (int i = 0; i < 200 && ds > 1e-4 * wide && !double.IsNegativeInfinity(best); i++)
                    {
                        (double Value, double T, double S) next = new[] { (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1) }
                            .Select(d => (T: Math.Clamp(t + d.Item1 * dt, low, high), S: Math.Clamp(s + d.Item2 * ds, 0, wide))).Select(p => (In(p.T, p.S), p.T, p.S)).MaxBy(static p => p.Item1);
                        if (next.Value > best)
                        {
                            (best, t, s) = next;
                        }
                        else
                        {
                            (dt, ds) = (dt / 2, ds / 2);
                        }
                    }
                    most = Math.Max(most, best);
                }
                return most;

                double In(double t, double s)
                {
                    Point3D p = edge._curve.Value(t) + s * Into(t);
                    double least = Math.Min(Holds(p, 1.0, 0.0), other.Holds(p, 1.0, 0.0));
                    foreach (Func<Point3D, double> cut in cuts)
                    {
                        least = double.IsNegativeInfinity(least) ? least : Math.Min(least, cut(p));
                    }
                    return least;
                }
            }

            /// <summary>The angle between the two faces where the edges are nearest.</summary>
            public double BentFrom(Strip other)
            {
                (Point3D _, double t, double s, double _) = edge.Points.Select(p => (p.Point, p.T, other.Nearest(p.Point))).Select(static p => (p.Point, p.T, p.Item3.T, p.Item3.Distance)).MinBy(static p => p.Distance);
                Vector3D n1 = edge.Up(_side, t), n2 = other.Owner.Up(other._side, s);
                return Math.Atan2(n1.Cross(n2).Magnitude, n1.Dot(n2));
            }

            private (double T, Point3D Point, double Distance) Nearest(Point3D to) => edge.Nearest(to, 0.0);

            /// <summary>Whether a point across this strip, square to its edge, is in another, and in what a cut leaves of that, by more than a touch.</summary>
            public bool Under(Strip other, double touching, double wider, double loose, Func<Point3D, double>? cut = null)
            {
                (double T, Point3D Point)[] points = edge.Points;
                double[] depth = [.. points.Select(p => Depth(p.T))];
                if (depth.Any(d => d > touching))
                {
                    return true;
                }

                // Past the ends, round a corner
                foreach (bool end in new[] { false, true })
                {
                    double on = end ? _after : _before;
                    double t = end ? edge._b : edge._a;
                    if (on > 0)
                    {
                        Vector3D along = edge.Out(end), into = Into(t);
                        double reach = Reach(t);
                        if (Enumerable.Range(1, 8).Any(i => Within(points[end ? ^1 : 0].Point + i / 8.0 * on * along + reach * into) > touching))
                        {
                            return true;
                        }
                    }
                }

                // Between the points, where one is the deepest about it
                foreach (int i in Enumerable.Range(0, points.Length).Where(i => !double.IsNegativeInfinity(depth[i]) && (i == 0 || depth[i] >= depth[i - 1]) && (i == points.Length - 1 || depth[i] >= depth[i + 1]))
                                            .OrderByDescending(i => depth[i]).Take(4))
                {
                    if (depth[i] + 2 * edge._step > touching && -Least(t => -Depth(t), points[Math.Max(i - 1, 0)].T, points[Math.Min(i + 1, points.Length - 1)].T).Value > touching)
                    {
                        return true;
                    }
                }
                return false;

                // How deep in the other the strip is at one place along its edge, at the most
                double Depth(double t)
                {
                    Point3D from = edge._curve.Value(t);
                    double reach = wider * Reach(t), across = other.Owner.Nearest(from, reach + wider * 2 * other.Owner.Most).Distance;
                    // No point of the one is in the other where the edges are further apart than both reach, the other round its corners too
                    double bound = reach + wider * Math.Max(other.Most, new Vector3D(other.Most, Math.Max(other._before, other._after), 0).Magnitude) - across;
                    if (bound <= touching)
                    {
                        return bound;
                    }
                    Vector3D into = Into(t);
                    double most = double.NegativeInfinity;
                    foreach (double s in (ReadOnlySpan<double>)[reach, 0.75 * reach, 0.5 * reach, 0.25 * reach, across, across - other.Owner.Most / 2, 0.0])
                    {
                        if (s >= 0 && s <= reach)
                        {
                            most = Math.Max(most, Within(from + s * into));
                        }
                    }
                    return most;
                }

                double Within(Point3D p) => other.Holds(p, wider, loose) is var deep && cut is not null ? Math.Min(deep, cut(p)) : deep;
            }

            // How deep in the strip a point of the face is, less than nothing where it is past the contact; -infinity where no foot of the edge is
            // square to it on the strip's side
            private double Holds(Point3D point, double wider, double loose)
            {
                (double t, Point3D foot, double off) = edge.Nearest(point, wider * edge.Most);
                if (off <= Tolerance)
                {
                    return wider * Reach(t) - off;
                }
                Vector3D to = new(foot, point);
                double range = 1e-9 * (edge._b - edge._a);
                foreach (bool end in new[] { false, true })
                {
                    if (!(end ? t >= edge._b - range : t <= edge._a + range))
                    {
                        continue;
                    }
                    Vector3D way = edge.Out(end);
                    double past = to.Dot(way), on = end ? _after : _before;
                    if (past > Math.Max(loose, 1e-3) * off + Tolerance)
                    {
                        double beside = (to - past * way).Magnitude, contact = Reach(t);
                        if (!(contact > 0) || past > on * beside / contact + Tolerance)
                        {
                            return double.NegativeInfinity;
                        }
                        (to, off) = (to - past * way, beside);
                    }
                }
                return off > Tolerance && to.Dot(Into(t)) < (loose > 0 ? -0.5 : 0.0) * off - Tolerance ? double.NegativeInfinity : wider * Reach(t) - off;
            }
        }
    }
}
