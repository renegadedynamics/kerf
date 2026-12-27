// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// The inputs of a Boolean with each spherical face whose pole lies on the other inputs, within ten times their tolerances,
/// remade on its sphere turned so that its poles and its seam lie as far from them as they can (decision 2820). A sphere's
/// poles and seam are only where its parameters close, not features of the solid, which a turned sphere is the same as. Where
/// two near-coincident surfaces cross, a band about the crossing as wide as their tolerances over the angle between them lies
/// on both within tolerance: a pole or a seam in it is taken by the pave filler as on the section, the section's edges grow
/// over it, and the faces split along the pole's meridians instead (OCCT #1766); or, where the seam lies in it from pole to
/// pole, the two faces are taken for one surface. Turned away, the crossing is an ordinary one.
/// </summary>
internal static class TurnedSpheres
{
    // How near, in the inputs' tolerances, a pole must lie to the other inputs to be turned away: the margin of tolerance
    // (decision 1861)
    internal const double Band = 10;

    /// <summary>
    /// How near, of the sphere's radius, a pole must lie to the other inputs to be turned away from a Boolean no other way of
    /// making again got right (decision 86703): a section that passes that near a pole turns up to half round it between two of
    /// its points, and its curve on the sphere can't follow it (issue 247, 0.4% of the radius away).
    /// </summary>
    internal const double Nearby = 0.01;

    /// <summary>A reach for every sphere, wherever its poles are: for a Boolean whose seams are moved too (decision 87401).</summary>
    internal const double Anywhere = double.PositiveInfinity;

    // How far, of the radius, the poles of a sphere turned wherever they were must lie from the other inputs
    private const double FarPole = 0.2;

    // How far, of the sphere's radius, a new pole must lie from the face's own edges and vertices
    private const double ClearOfEdges = 0.05;

    // How many times further from the other inputs the new poles must lie than the old for the face to be worth remaking
    private const double Better = 10;

    // The samples along an edge for where it crosses the new seam
    private const int Samples = 64;

    // How closely, of an edge's tolerance, its curve on a turned sphere follows it: where two near-coincident surfaces cross, a
    // curve on one off by half the tolerance moved the crossing along the edge by that over the angle between them, and the
    // volume of a sphere cut by a plane, 1e-5 from its copy, 0.85% of what they differ by
    private const double Fitted = 1e-3;

    // The same volume, of the larger, for a solid remade, as BooleanVolumes measures it, to a part in a million
    private const double Same = 1e-5;

    /// <summary>
    /// The arguments and tools with their spheres' poles turned away from the other side, and the history of that, or null if no
    /// pole lies within the band, or a solid couldn't be remade the same. With a <paramref name="reach"/>, a part of a sphere's
    /// radius, poles that near are turned too, and null is given if none lies between the band and it.
    /// </summary>
    internal static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? Turn(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue, double reach = 0)
    {
        try
        {
            return Turned(arguments, tools, fuzzyValue, reach);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            // A sphere that couldn't be turned leaves the Boolean to the other ways of making it again
            return null;
        }
    }

    /// <summary>
    /// <see cref="Turn(IReadOnlyList{Shape}, IReadOnlyList{Shape}, double, double)"/> for an operation, as the seams' turning is: a bug
    /// in the port met in it is said in <paramref name="fault"/>, which the operation fails with (review 4's S1); an engine
    /// failure still leaves the other ways.
    /// </summary>
    internal static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? Turn(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue,
                                                                                out Diagnostic? fault, double reach = 0)
    {
        fault = null;
        try
        {
            return Turn(arguments, tools, fuzzyValue, reach);
        }
        catch (Exception e) when (FailureDiagnostics.IsBug(e))
        {
            fault = TurnedSeams.Fault("turning the spheres' poles away from the other inputs", e);
            return null;
        }
    }

    // For the tests only: called with each sphere's face the turning looks at, on the thread turning (review 4's S1)
    [ThreadStatic]
    internal static Action<Face>? s_looking;

    private static (Shape[] Arguments, Shape[] Tools, ShapeHistory History)? Turned(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, double fuzzyValue, double reach)
    {
        var reshape = new ReShape();
        var chosen = new List<Direction3D>();
        double tolerance = LargestTolerance(arguments.Concat(tools)) + fuzzyValue;
        bool any = false, past = false;
        foreach ((IReadOnlyList<Shape> side, IReadOnlyList<Shape> other) in new[] { (arguments, tools), (tools, arguments) })
        {
            var others = new Others(other);
            foreach (Shape input in side)
            {
                foreach (Face face in Spheres(input))
                {
                    Cancellation.ThrowIfRequested();
                    s_looking?.Invoke(face);
                    if (!reshape.IsRecorded(face) && Turned(face, others, tolerance, reshape, chosen, reach, ref past))
                    {
                        any = true;
                    }
                }
            }
        }
        if (!any || (reach > 0 && !past))
        {
            return null;
        }

        var turned = new Shape[2][];
        int k = 0;
        foreach (IReadOnlyList<Shape> side in new[] { arguments, tools })
        {
            turned[k] = new Shape[side.Count];
            for (int i = 0; i < side.Count; i++)
            {
                Shape before = side[i];
                Shape after = reshape.Apply(before);
                if (!after.IsSame(before) && !SameSolid(before, after))
                {
                    return null;
                }
                turned[k][i] = after;
            }
            k++;
        }
        return (turned[0], turned[1], ShapeHistory.FromEngine(reshape.History()));
    }

    // The spheres turned, each the surface of the faces remade on it and of their splits in the Booleans after: a merge of faces
    // on one is measured (decision 2823). Weak, so a sphere no shape holds any more is forgotten
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Surface, object> Made = new();
    private static readonly object Marker = new();

    /// <summary>Whether a surface is a sphere this made, turned.</summary>
    internal static bool IsTurned(Surface? surface) => surface is not null && Made.TryGetValue(surface, out _);

    /// <summary>Whether a face of the shapes lies on a sphere and has a pole: a degenerate edge where the sphere closes.</summary>
    internal static bool HasPoles(IEnumerable<Shape> shapes)
    {
        foreach (Shape shape in shapes)
        {
            foreach (Face face in Spheres(shape))
            {
                for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    if (Tool.Degenerated(ShapeCasts.Edge(edges.Current())))
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    /// <summary>
    /// The spherical face remade on its sphere turned, its poles and seam away from the other side, where a pole lies on it
    /// within the band, the replacements recorded in <paramref name="reshape"/>; false if it needn't or couldn't be. For a split
    /// whose plane passes through a sphere's poles near its seam (decision 3350).
    /// </summary>
    internal static bool TurnPoles(Face face, IReadOnlyList<Shape> other, double tolerance, ReShape reshape, List<Direction3D> chosen)
    {
        bool past = false;
        return !reshape.IsRecorded(face) && Turned(face, new Others(other), tolerance, reshape, chosen, 0, ref past);
    }

    // A solid remade: valid, with the same volume, which a face bounded on the wrong side of its edges wouldn't have
    private static bool SameSolid(Shape before, Shape after)
    {
        if (after.IsDefault || Validity.Problem(after, "The turned input") is not null)
        {
            return false;
        }
        double v0 = BooleanVolumes.VolumeOf(before), v1 = BooleanVolumes.VolumeOf(after);
        return Math.Abs(v1 - v0) <= Same * Math.Max(Math.Abs(v0), Math.Abs(v1));
    }

    private static double LargestTolerance(IEnumerable<Shape> shapes)
    {
        double largest = Tolerances.Linear;
        foreach (Shape shape in shapes)
        {
            largest = Math.Max(largest, Validity.LargestTolerance(shape));
        }
        return largest;
    }

    // The other side's faces, edges and vertices, for how far a point is from its boundary (a point inside a solid isn't at 0
    // from it), each face by projecting on its surface: a general search for the nearest point misses a face's own near its pole
    // (from a pole of a sphere 1e-5 from another of radius 100, it found the other's pole, 1e-5 away, for the face 5e-13 away)
    private sealed class Others
    {
        private readonly List<(Face Face, BoundingBox Box)> _faces = [];
        private readonly List<(Edge Edge, BoundingBox Box)> _edges = [];
        private readonly List<Point3D> _vertices = [];
        private readonly List<(Face Face, Point3D Centre, double Radius)> _spheres = [];
        private readonly IntersectionContext _context = new();

        public Others(IReadOnlyList<Shape> shapes)
        {
            var builder = new BrepBuilder();
            var compound = new Compound();
            builder.MakeCompound(ref compound);
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (Shape shape in shapes)
            {
                for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
                {
                    builder.Add(compound, faces.Current());
                    if (seen.Add(faces.Current()))
                    {
                        Face face = ShapeCasts.Face(faces.Current());
                        _faces.Add((face, faces.Current().BoundsOrThrow(optimal: false)));
                        if (Tool.Surface(face) is SphericalSurface sphere)
                        {
                            _spheres.Add((face, sphere.Origin, sphere.Radius));
                        }
                    }
                }
                for (var edges = new Explorer(shape, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    Edge edge = ShapeCasts.Edge(edges.Current());
                    if (seen.Add(edge) && !Tool.Degenerated(edge))
                    {
                        _edges.Add((edge, edges.Current().BoundsOrThrow(optimal: false)));
                    }
                }
                for (var vertices = new Explorer(shape, ShapeKind.Vertex); vertices.More(); vertices.Next())
                {
                    if (seen.Add(vertices.Current()))
                    {
                        _vertices.Add(Tool.Pnt(ShapeCasts.Vertex(vertices.Current())));
                    }
                }
            }
            Faces = compound;
        }

        public Shape Faces { get; }

        // Whether each of the points lies on a face of the other side on the same sphere, to the distance given: where that face
        // holds the pole, the two are one surface there
        public bool OnSameSphere(in Point3D centre, double radius, double within, List<Point3D> points)
        {
            if (points.Count == 0)
            {
                return false;
            }
            foreach (Point3D point in points)
            {
                bool held = false;
                foreach ((Face face, Point3D c, double r) in _spheres)
                {
                    if (c.DistanceTo(centre) > within || Math.Abs(r - radius) > within)
                    {
                        continue;
                    }
                    var projector = _context.ProjPS(face);
                    projector.Perform(point);
                    if (projector.IsDone && projector.NbPoints() > 0 && projector.LowerDistance() <= within)
                    {
                        projector.LowerDistanceParameters(out double u, out double v);
                        if (_context.IsPointInOnFace(face, new Point2D(u, v)))
                        {
                            held = true;
                            break;
                        }
                    }
                }
                if (!held)
                {
                    return false;
                }
            }
            return true;
        }

        // How far a point is outside a box, 0 inside it
        private static double Outside(BoundingBox box, in Point3D point)
        {
            double dx = Math.Max(0, Math.Max(box.Minimum.X - point.X, point.X - box.Maximum.X));
            double dy = Math.Max(0, Math.Max(box.Minimum.Y - point.Y, point.Y - box.Maximum.Y));
            double dz = Math.Max(0, Math.Max(box.Minimum.Z - point.Z, point.Z - box.Maximum.Z));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }

        public double Distance(in Point3D point)
        {
            double nearest = double.PositiveInfinity;
            foreach (Point3D vertex in _vertices)
            {
                nearest = Math.Min(nearest, vertex.DistanceTo(point));
            }
            foreach ((Edge edge, BoundingBox box) in _edges)
            {
                if (box.IsEmpty || Outside(box, point) >= nearest)
                {
                    continue;
                }
                var projector = _context.ProjPC(edge);
                projector.Perform(point);
                if (projector.NbPoints() > 0)
                {
                    nearest = Math.Min(nearest, projector.LowerDistance());
                }
            }
            foreach ((Face face, BoundingBox box) in _faces)
            {
                if (box.IsEmpty || Outside(box, point) >= nearest)
                {
                    continue;
                }
                var projector = _context.ProjPS(face);
                projector.Perform(point);
                if (projector.IsDone && projector.NbPoints() > 0 && projector.LowerDistance() < nearest)
                {
                    projector.LowerDistanceParameters(out double u, out double v);
                    if (_context.IsPointInOnFace(face, new Point2D(u, v)))
                    {
                        nearest = projector.LowerDistance();
                    }
                }
            }
            return nearest;
        }
    }

    // The input's faces on a sphere, each once, forward
    private static IEnumerable<Face> Spheres(Shape input)
    {
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face face = ShapeCasts.Face(faces.Current().Oriented(Orientation.Forward));
            if (seen.Add(face) && Tool.Surface(face) is SphericalSurface)
            {
                yield return face;
            }
        }
    }

    // The face as it is used: its edges other than the seam and the poles, each with its use, or null if it's of a kind not remade
    private static List<Edge>? RealEdges(Face face, out List<Vertex> vertices, out List<Point3D> poles)
    {
        vertices = [];
        poles = [];
        var times = new Dictionary<Shape, int>(ShapeHasher.Instance);
        for (var all = new Explorer(face, ShapeKind.Edge); all.More(); all.Next())
        {
            times[all.Current()] = times.GetValueOrDefault(all.Current()) + 1;
        }
        var uses = new List<Edge>();
        for (var wires = new Explorer(face, ShapeKind.Wire); wires.More(); wires.Next())
        {
            for (var edges = new Iterator(wires.Current()); edges.More(); edges.Next())
            {
                Edge edge = ShapeCasts.Edge(edges.Value());
                if (edge.Orientation is not (Orientation.Forward or Orientation.Reversed))
                {
                    return null;
                }
                if (Tool.Degenerated(edge))
                {
                    poles.Add(Tool.Pnt(Exploration.FirstVertex(edge)));
                    continue;
                }
                int count = times.GetValueOrDefault(edge);
                if (count == 2 && Tool.IsClosed(edge, face))
                {
                    continue;
                }
                if (count != 1)
                {
                    return null;
                }
                uses.Add(edge);
                Exploration.Vertices(edge, out Vertex a, out Vertex b);
                vertices.Add(a);
                vertices.Add(b);
            }
        }
        return uses;
    }

    // The face remade on its sphere turned, the replacements recorded in reshape; false if it needn't or couldn't be. Past is set
    // where it's turned for a pole further than the band, within the reach
    private static bool Turned(Face face, Others others, double tolerance, ReShape reshape, List<Direction3D> chosen, double reach, ref bool past)
    {
        if (Tool.Surface(face) is not SphericalSurface sphere || RealEdges(face, out List<Vertex> vertices, out List<Point3D> poles) is not { } uses)
        {
            return false;
        }

        // Only a face with a pole on the other inputs, inside the band of their tolerances
        double narrow = Band * (tolerance + Tool.Tolerance(face)), band = Math.Max(narrow, reach * sphere.Radius);
        double before = double.PositiveInfinity;
        var near = new List<Point3D>();
        foreach (Point3D pole in poles)
        {
            double distance = others.Distance(pole);
            before = Math.Min(before, distance);
            if (distance <= band)
            {
                near.Add(pole);
            }
        }
        if (!(before <= band))
        {
            return false;
        }
        // Nor one whose poles near the other inputs lie on a face of theirs on the same sphere, to their tolerances (not the band:
        // spheres 1e-6 apart are turned right): there the two are one surface, which the Boolean takes as one domain whatever its
        // frame, not two crossing near a pole, and turning one of them parts them. Only where that face holds the pole: a sphere
        // against its copy moved 1e-3, fused with a cap cut from the first, carried a face on the first's sphere far from the
        // crossing, and wasn't turned, 9% short (review 2 of the lane). A part fused with itself filleted (Too Tall Toby's light cap, a revolved crown on a sphere whose pole lies on its cut plane) claims
        // the one inside the other, rightly, and was made again turned, its edges 42 for 44 (decision 2820)
        if (others.OnSameSphere(sphere.Origin, sphere.Radius, tolerance + Tool.Tolerance(face), near))
        {
            return false;
        }

        Point3D centre = sphere.Origin;
        double radius = sphere.Radius;
        var context = new IntersectionContext();
        var boundary = new Others([EdgesOf(uses)]);

        // The axis: the one whose poles on the face lie furthest from the other inputs, both poles clear of the face's edges; or one
        // already chosen for another sphere, where its poles lie at least half as far: two spheres turned to one axis are
        // parametrised alike, and their crossing is exact, where axes 1e-10 apart grew a fuse's edges to 1.2e-6
        var scored = new List<(Direction3D Axis, double Score, bool Shared)>();
        foreach ((Direction3D axis, bool shared) in chosen.Select(c => (c, true)).Concat(Axes(centre, others.Faces).Select(a => (a, false))))
        {
            double worst = double.PositiveInfinity;
            bool clear = true;
            foreach (int sign in (ReadOnlySpan<int>)[1, -1])
            {
                Point3D pole = centre.Translated(new Vector3D(axis.X, axis.Y, axis.Z) * (sign * radius));
                if (uses.Count > 0 && !(boundary.Distance(pole) > ClearOfEdges * radius))
                {
                    clear = false;
                    break;
                }
                if (context.IsValidPointForFace(pole, face, Math.Max(1e-6 * radius, Tolerances.Linear)))
                {
                    worst = Math.Min(worst, others.Distance(pole));
                }
            }
            if (clear && worst > (double.IsPositiveInfinity(reach) ? Math.Min(before * Better, FarPole * radius) : before * Better))
            {
                scored.Add((axis, worst, shared));
            }
        }
        if (scored.Count == 0)
        {
            return false;
        }
        double most = scored.Max(static s => s.Score);
        Direction3D axisChosen = scored.FirstOrDefault(s => s.Shared && s.Score >= 0.5 * most) is { Shared: true } kept
            ? kept.Axis
            : scored.First(s => s.Score == most).Axis;
        if (!Remade(face, sphere, axisChosen, uses, vertices, others, context, reshape))
        {
            return false;
        }
        if (!chosen.Any(c => c.IsEqual(axisChosen, 0)))
        {
            chosen.Add(axisChosen);
        }
        past |= !(before <= narrow);
        return true;
    }

    // The candidate axes: the three of the world, their six diagonals in pairs and four in threes, and the way to the other inputs'
    // nearest point, which for a sphere moved a little is the way it moved
    private static IEnumerable<Direction3D> Axes(Point3D centre, Shape others)
    {
        var builder = new BrepBuilder();
        var vertex = new Vertex();
        builder.MakeVertex(ref vertex, centre, Tolerances.Linear);
        var distance = new DistanceShapeShape(vertex, others);
        if (distance.IsDone && distance.SolutionCount > 0)
        {
            Vector3D towards = new(centre, distance.PointOnShape2(1));
            if (towards.Magnitude > 0)
            {
                yield return Canonical(new Direction3D(towards));
            }
        }
        for (int x = -1; x <= 1; x++)
        {
            for (int y = -1; y <= 1; y++)
            {
                for (int z = -1; z <= 1; z++)
                {
                    // One of each pair of opposite directions, by the same rule as the way to the other inputs
                    if (x != 0 || y != 0 || z != 0)
                    {
                        var axis = new Direction3D(x, y, z);
                        if (Canonical(axis).IsEqual(axis, 1e-12))
                        {
                            yield return axis;
                        }
                    }
                }
            }
        }
    }

    // Of a direction and its opposite, which turn a sphere alike, the one whose largest component is positive, of components
    // within 1e-6 of the largest the first: two spheres turned the same way are parametrised alike, and their crossing is exact,
    // where turned opposite ways it was 1% off at 1e-5 apart. One rule for every candidate, so that a way to the other inputs
    // within 1e-6 of a diagonal of the world isn't turned opposite to it (review 1 of the lane)
    private static Direction3D Canonical(Direction3D axis)
    {
        double[] c = [axis.X, axis.Y, axis.Z];
        double largest = c.Max(Math.Abs);
        double lead = c.First(x => Math.Abs(x) > largest - 1e-6);
        return lead > 0 ? axis : new Direction3D(-axis.X, -axis.Y, -axis.Z);
    }

    private static Shape EdgesOf(List<Edge> uses)
    {
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (Edge edge in uses)
        {
            builder.Add(compound, edge);
        }
        return compound;
    }

    // Where a point lies about the axis, from x0 towards y0
    private static double Azimuth(in Point3D point, in Point3D centre, in Direction3D x0, in Direction3D y0)
    {
        Vector3D r = new(centre, point);
        return Math.Atan2(r.Dot(new Vector3D(y0.X, y0.Y, y0.Z)), r.Dot(new Vector3D(x0.X, x0.Y, x0.Z)));
    }

    private static bool Remade(Face face, SphericalSurface sphere, Direction3D axis, List<Edge> uses, List<Vertex> vertices, Others others,
                               IntersectionContext context, ReShape reshape)
    {
        const double turn = 2 * Math.PI;
        Point3D centre = sphere.Origin;
        double radius = sphere.Radius;
        double tolerance = Tool.Tolerance(face);
        var builder = new BrepBuilder();
        var replaced = new List<(Shape Old, Shape New)>();
        if (uses.Any(u => reshape.IsRecorded(u.Oriented(Orientation.Forward))))
        {
            return false; // an edge of a face turned already
        }

        // The seam: at the middle of the widest run of azimuth where no vertex lies and no edge turns back, of the runs tried the one
        // whose seam inside the face keeps furthest from the other inputs
        Direction3D x0 = Math.Abs(axis.X) < 0.9 ? axis.Cross(Direction3D.UnitX) : axis.Cross(Direction3D.UnitY);
        Direction3D y0 = axis.Cross(x0);
        var marks = new List<double>();
        foreach (Vertex vertex in vertices)
        {
            marks.Add(Azimuth(Tool.Pnt(vertex), centre, x0, y0));
        }
        var curves = new List<(Edge Edge, Curve3D Curve, double First, double Last)>();
        foreach (Edge use in uses)
        {
            Edge edge = ShapeCasts.Edge(use.Oriented(Orientation.Forward));
            if (curves.Any(c => c.Edge.IsSame(edge)))
            {
                return false;
            }
            if (Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                return false;
            }
            curves.Add((edge, curve, first, last));
            double previous = double.NaN, slope = 0;
            for (int i = 0; i <= Samples; i++)
            {
                double phi = Azimuth(curve.Value(first + (last - first) * i / Samples), centre, x0, y0);
                if (!double.IsNaN(previous))
                {
                    double step = Math.IEEERemainder(phi - previous, turn);
                    if (slope != 0 && Math.Sign(step) != Math.Sign(slope) && step != 0)
                    {
                        marks.Add(previous);
                    }
                    if (step != 0)
                    {
                        slope = step;
                    }
                }
                previous = phi;
            }
        }
        var order = marks.Select(m => m - turn * Math.Floor(m / turn)).Order().ToList();
        var runs = new List<(double Middle, double Width)>();
        if (order.Count == 0)
        {
            runs.Add((0, turn));
        }
        for (int i = 0; i < order.Count; i++)
        {
            double from = order[i], to = i + 1 < order.Count ? order[i + 1] : order[0] + turn;
            runs.Add((from + (to - from) / 2, to - from));
        }
        (double Middle, double Width)[] tried = [.. runs.OrderByDescending(r => r.Width).Take(4).Where(r => r.Width > 1e-3)];
        if (tried.Length == 0)
        {
            return false;
        }

        double azimuth = tried[0].Middle, far = -1;
        if (tried.Length > 1)
        {
            foreach ((double middle, _) in tried)
            {
                Direction3D xs = Turned(x0, y0, middle);
                double nearest = double.PositiveInfinity;
                for (int i = 1; i < 8; i++)
                {
                    double v = -Math.PI / 2 + Math.PI * i / 8;
                    Point3D on = OnSeam(centre, radius, xs, axis, v);
                    if (context.IsValidPointForFace(on, face, Math.Max(1e-6 * radius, Tolerances.Linear)))
                    {
                        nearest = Math.Min(nearest, others.Distance(on));
                    }
                }
                if (nearest > far)
                {
                    (azimuth, far) = (middle, nearest);
                }
            }
        }
        Direction3D xAxis = Turned(x0, y0, azimuth);
        Direction3D yAxis = axis.Cross(xAxis);

        // The surface turned, as direct or indirect as it was, so that the face's edges keep the side of it they bound
        var position = new CoordinateSystem(centre, axis, xAxis);
        if (!sphere.CoordinateSystem.IsRightHanded)
        {
            position = position.YReversed();
        }
        var surface = new SphericalSurface(position, radius);
        Made.AddOrUpdate(surface, Marker);
        var copy = new Face();
        builder.MakeFace(ref copy, surface, new Placement(), tolerance);
        var yVector = new Vector3D(yAxis.X, yAxis.Y, yAxis.Z);
        var xVector = new Vector3D(xAxis.X, xAxis.Y, xAxis.Z);
        var axisVector = new Vector3D(axis.X, axis.Y, axis.Z);

        // Each edge cut where it crosses the new seam, the half of the plane through the axis on the side of its x direction
        var cuts = new List<(double V, Vertex Vertex)>();
        var pieces = new Dictionary<Shape, List<Edge>>(ShapeHasher.Instance);
        foreach ((Edge edge, Curve3D curve, double first, double last) in curves)
        {
            double Side(double t) => new Vector3D(centre, curve.Value(t)).Dot(yVector);
            double Ahead(double t) => new Vector3D(centre, curve.Value(t)).Dot(xVector);
            var at = new List<double>();
            double t0 = first, s0 = Side(first);
            if (Math.Abs(s0) <= 1e-6 * radius && Ahead(first) > 0)
            {
                return false; // an end on the seam, which the run chosen keeps clear of
            }
            for (int i = 1; i <= Samples; i++)
            {
                double t1 = first + (last - first) * i / Samples, s1 = Side(t1);
                if (i == Samples && Math.Abs(s1) <= 1e-6 * radius && Ahead(t1) > 0)
                {
                    return false;
                }
                if (Math.Sign(s0) != Math.Sign(s1) && s0 != 0 && s1 != 0)
                {
                    double a = t0, b = t1, sa = s0;
                    for (int j = 0; j < 100 && b - a > 1e-15 * Math.Max(1, Math.Abs(b)); j++)
                    {
                        double m = 0.5 * (a + b), sm = Side(m);
                        if (Math.Sign(sm) == Math.Sign(sa))
                        {
                            (a, sa) = (m, sm);
                        }
                        else
                        {
                            b = m;
                        }
                    }
                    double root = 0.5 * (a + b);
                    if (Ahead(root) > 0)
                    {
                        at.Add(root);
                    }
                }
                (t0, s0) = (t1, s1);
            }

            Exploration.Vertices(edge, out Vertex start, out Vertex end);
            double edgeTolerance = Tool.Tolerance(edge);
            var list = new List<Edge>();
            Vertex from = start;
            double tFrom = first;
            for (int i = 0; i <= at.Count; i++)
            {
                double tTo = i < at.Count ? at[i] : last;
                Vertex to;
                if (i < at.Count)
                {
                    Point3D p = curve.Value(tTo);
                    to = new Vertex();
                    builder.MakeVertex(ref to, p, edgeTolerance);
                    double v = Math.Asin(Math.Clamp(new Vector3D(centre, p).Dot(axisVector) / radius, -1, 1));
                    cuts.Add((v, to));
                }
                else
                {
                    to = end;
                }
                Edge piece = ShapeCasts.Edge(edge.EmptyCopied());
                builder.Add(piece, from.Oriented(Orientation.Forward));
                builder.Add(piece, to.Oriented(Orientation.Reversed));
                builder.Range(piece, tFrom, tTo);
                if (OnSphere(curve, tFrom, tTo, surface, edgeTolerance) is not { } placed)
                {
                    return false;
                }
                builder.UpdateEdge(piece, placed, copy, edgeTolerance);
                builder.Range(piece, copy, tFrom, tTo);
                list.Add(piece);
                (from, tFrom) = (to, tTo);
            }
            pieces[edge] = list;
            if (list.Count == 1)
            {
                replaced.Add((edge, list[0]));
            }
            else
            {
                var wire = new Wire();
                builder.MakeWire(ref wire);
                foreach (Edge piece in list)
                {
                    builder.Add(wire, piece);
                }
                replaced.Add((edge, wire));
            }
        }

        // The seam's pieces between where edges cross it, and the poles, inside the face
        var seamPoints = cuts.OrderBy(c => c.V).ToList();
        var south = new Vertex();
        var north = new Vertex();
        builder.MakeVertex(ref south, OnSeam(centre, radius, xAxis, axis, -Math.PI / 2), tolerance);
        builder.MakeVertex(ref north, OnSeam(centre, radius, xAxis, axis, Math.PI / 2), tolerance);
        var stops = new List<(double V, Vertex Vertex)> { (-Math.PI / 2, south) };
        stops.AddRange(seamPoints);
        stops.Add((Math.PI / 2, north));
        for (int i = 1; i < stops.Count; i++)
        {
            if (stops[i].V - stops[i - 1].V < 1e-9)
            {
                return false; // two crossings in one place, or one at a pole
            }
        }
        double classifyTolerance = Math.Max(1e-6 * radius, Tolerances.Linear);
        var used = new List<(Edge Use, Point2D Start, Point2D End)>();
        foreach (Edge use in uses)
        {
            Edge edge = ShapeCasts.Edge(use.Oriented(Orientation.Forward));
            IEnumerable<Edge> inOrder = use.Orientation == Orientation.Reversed ? Enumerable.Reverse(pieces[edge]) : pieces[edge];
            foreach (Edge piece in inOrder)
            {
                Edge pieceUse = ShapeCasts.Edge(piece.Oriented(use.Orientation));
                used.Add((pieceUse, End(pieceUse, copy, true), End(pieceUse, copy, false)));
            }
        }
        var circle = new CircleCurve3D(new Frame3D(centre, new Direction3D(-yAxis.X, -yAxis.Y, -yAxis.Z), xAxis), radius);
        bool southIn = false, northIn = false;
        for (int i = 1; i < stops.Count; i++)
        {
            double va = stops[i - 1].V, vb = stops[i].V;
            if (!context.IsValidPointForFace(OnSeam(centre, radius, xAxis, axis, 0.5 * (va + vb)), face, classifyTolerance))
            {
                continue;
            }
            southIn |= i == 1;
            northIn |= i == stops.Count - 1;
            var seam = new Edge();
            builder.MakeEdge(ref seam, circle, tolerance);
            builder.Add(seam, stops[i - 1].Vertex.Oriented(Orientation.Forward));
            builder.Add(seam, stops[i].Vertex.Oriented(Orientation.Reversed));
            builder.UpdateEdge(seam, new LineCurve2D(new Point2D(turn, 0), new Direction2D(0, 1)), new LineCurve2D(new Point2D(0, 0), new Direction2D(0, 1)),
                               copy, tolerance);
            builder.Range(seam, va, vb);
            used.Add((seam, new Point2D(turn, va), new Point2D(turn, vb)));
            Edge back = ShapeCasts.Edge(seam.Reversed());
            used.Add((back, new Point2D(0, vb), new Point2D(0, va)));
        }
        foreach ((bool inside, Vertex pole, double v) in new[] { (southIn, south, -Math.PI / 2), (northIn, north, Math.PI / 2) })
        {
            if (!inside)
            {
                continue;
            }
            var degenerate = new Edge();
            builder.MakeEdge(ref degenerate);
            builder.Add(degenerate, pole.Oriented(Orientation.Forward));
            builder.Add(degenerate, pole.Oriented(Orientation.Reversed));
            builder.UpdateEdge(degenerate, new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0)), copy, tolerance);
            builder.Range(degenerate, 0, turn);
            builder.Degenerated(degenerate, true);
            Edge use = v < 0 ? degenerate : ShapeCasts.Edge(degenerate.Reversed());
            used.Add(v < 0 ? (use, new Point2D(0, v), new Point2D(turn, v)) : (use, new Point2D(turn, v), new Point2D(0, v)));
        }

        if (used.Count == 0)
        {
            return false; // a face needs a boundary, a whole sphere its seam
        }

        // The wires, each use followed by the one that starts where it ends, on the face and at the same vertex
        double gap = 1e-6 * turn;
        var pending = used.ToList();
        while (pending.Count > 0)
        {
            var wire = new Wire();
            builder.MakeWire(ref wire);
            var current = pending[0];
            pending.RemoveAt(0);
            Vertex origin = Exploration.FirstVertex(current.Use, true);
            Point2D start = current.Start;
            builder.Add(wire, current.Use);
            while (true)
            {
                Vertex last = Exploration.LastVertex(current.Use, true);
                if (last.IsSame(origin) && current.End.DistanceTo(start) < gap)
                {
                    break;
                }
                int next = -1;
                double nearest = gap;
                for (int i = 0; i < pending.Count; i++)
                {
                    double d = pending[i].Start.DistanceTo(current.End);
                    if (d < nearest && Exploration.FirstVertex(pending[i].Use, true).IsSame(last))
                    {
                        (next, nearest) = (i, d);
                    }
                }
                if (next < 0)
                {
                    return false;
                }
                current = pending[next];
                pending.RemoveAt(next);
                builder.Add(wire, current.Use);
            }
            wire.Closed(true);
            builder.Add(copy, wire);
        }
        foreach ((Shape old, Shape made) in replaced)
        {
            reshape.Replace(old, made);
        }
        reshape.Replace(face, copy);

        // The old seam and poles are gone from the solid, which their history says: each seam and degenerate edge, and each pole's
        // vertex that no other edge of the face ends at
        var kept = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Edge use in uses)
        {
            for (var ends = new Explorer(use, ShapeKind.Vertex); ends.More(); ends.Next())
            {
                kept.Add(ends.Current());
            }
        }
        var gone = new HashSet<Shape>(ShapeHasher.Instance);
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (uses.Any(u => u.IsSame(edge)) || !gone.Add(edge))
            {
                continue;
            }
            reshape.Remove(edge.Oriented(Orientation.Forward));
            for (var ends = new Explorer(edge, ShapeKind.Vertex); ends.More(); ends.Next())
            {
                if (!kept.Contains(ends.Current()) && gone.Add(ends.Current()))
                {
                    reshape.Remove(ends.Current().Oriented(Orientation.Forward));
                }
            }
        }
        return true;
    }

    // The curve of an edge on the sphere, in its parameters between from and to: its points' parameters on the sphere, the
    // longitude unwrapped, interpolated, as finely as it takes to keep to the edge's tolerance; its longitude in the sphere's first
    // turn (0 to 2 pi) at its middle. Null if it can't be kept to that
    private static Curve2D? OnSphere(Curve3D curve, double from, double to, SphericalSurface sphere, double tolerance)
    {
        const double turn = 2 * Math.PI;
        CoordinateSystem position = sphere.CoordinateSystem;
        Point3D centre = position.Origin;
        Vector3D x = new(position.XDirection.X, position.XDirection.Y, position.XDirection.Z);
        Vector3D y = new(position.YDirection.X, position.YDirection.Y, position.YDirection.Z);
        Vector3D z = new(position.ZDirection.X, position.ZDirection.Y, position.ZDirection.Z);
        (Point2D Point, Vector2D Tangent) At(double t, double previousU)
        {
            curve.D1(t, out Point3D at, out Vector3D d1);
            Vector3D p = new(centre, at);
            double px = p.Dot(x), py = p.Dot(y), pz = p.Dot(z);
            double dx = d1.Dot(x), dy = d1.Dot(y), dz = d1.Dot(z);
            double u = Math.Atan2(py, px);
            if (!double.IsNaN(previousU))
            {
                u = previousU + Math.IEEERemainder(u - previousU, turn);
            }
            double across = px * px + py * py;
            return (new Point2D(u, Math.Asin(Math.Clamp(pz / sphere.Radius, -1, 1))),
                    new Vector2D((px * dy - py * dx) / across, dz / Math.Sqrt(across)));
        }
        for (int count = 16; count <= 4096; count *= 2)
        {
            var points = new NCollection_HArray1<Point2D>(1, count + 1);
            var parameters = new NCollection_HArray1<double>(1, count + 1);
            var tangents = new NCollection_Array1<Vector2D>(1, count + 1);
            var flags = new NCollection_HArray1<bool>(1, count + 1, true);
            double previous = double.NaN;
            for (int i = 0; i <= count; i++)
            {
                double t = from + (to - from) * i / count;
                (Point2D uv, Vector2D tangent) = At(t, previous);
                previous = uv.X;
                points.SetValue(i + 1, uv);
                parameters.SetValue(i + 1, t);
                tangents.SetValue(i + 1, tangent);
            }
            var interpolate = new Interpolate2D(points, parameters, false, 1e-15);
            interpolate.Load(tangents, flags, false);
            interpolate.Perform();
            if (!interpolate.IsDone)
            {
                return null;
            }
            BSplineCurve2D fitted = interpolate.Curve();
            double worst = 0;
            for (int i = 0; i < 4 * count; i++)
            {
                double t = from + (to - from) * (i + 0.5) / (4 * count);
                Point2D uv = fitted.Value(t);
                worst = Math.Max(worst, sphere.Value(uv.X, uv.Y).DistanceTo(curve.Value(t)));
            }
            if (worst <= Fitted * tolerance)
            {
                double middle = fitted.Value(0.5 * (from + to)).X;
                return (Curve2D)fitted.Translated(new Vector2D(-turn * Math.Floor(middle / turn), 0));
            }
        }
        return null;
    }

    private static Direction3D Turned(in Direction3D x0, in Direction3D y0, double angle) =>
        new(x0.X * Math.Cos(angle) + y0.X * Math.Sin(angle), x0.Y * Math.Cos(angle) + y0.Y * Math.Sin(angle), x0.Z * Math.Cos(angle) + y0.Z * Math.Sin(angle));

    private static Point3D OnSeam(in Point3D centre, double radius, in Direction3D xAxis, in Direction3D axis, double v) =>
        new(centre.X + radius * (Math.Cos(v) * xAxis.X + Math.Sin(v) * axis.X),
            centre.Y + radius * (Math.Cos(v) * xAxis.Y + Math.Sin(v) * axis.Y),
            centre.Z + radius * (Math.Cos(v) * xAxis.Z + Math.Sin(v) * axis.Z));

    // Where an edge's use on a face starts or ends, on the face
    private static Point2D End(Edge use, Face face, bool start)
    {
        Curve2D curve = Tool.CurveOnSurface(use, face, out double first, out double last)!;
        bool forward = use.Orientation != Orientation.Reversed;
        return curve.Value(start == forward ? first : last);
    }
}
