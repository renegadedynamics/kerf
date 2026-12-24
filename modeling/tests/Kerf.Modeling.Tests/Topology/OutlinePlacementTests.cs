// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;

/// <summary>
/// The outline of a face that closes on itself runs along its seam twice, once each way (decisions 73001 and 73002). Every
/// member that takes a position along it is held to a walk of its edges in order, each by its own curve and orientation, and
/// every member that takes a point says so where the point is passed twice and the answers differ.
/// </summary>
public class OutlinePlacementTests
{
    /// <summary>A wire's edges one after another, the degenerate ones left out, each evaluated on its own curve.</summary>
    private sealed class Reference
    {
        private readonly List<(Edge Edge, double Before, double Length, double[] Along)> _edges = [];

        internal Reference(Wire wire)
        {
            foreach (var edge in wire.Edges())
            {
                if (edge.IsDegenerate)
                    continue;
                // The length to each of 400 parameters by Simpson's rule on the speed; a line's and a circle's are even
                var curve = edge.AsCurve();
                double min = curve.Range.Minimum, step = (curve.Range.Maximum - min) / Steps;
                var along = new double[Steps + 1];
                for (int i = 0; i < Steps; i++)
                {
                    double Speed(double at) => curve.Derivative(min + at * step, 1).Magnitude;
                    along[i + 1] = along[i] + step / 6 * (Speed(i) + 4 * Speed(i + 0.5) + Speed(i + 1));
                }
                _edges.Add((edge, Length, along[Steps], along));
                Length += along[Steps];
            }
        }

        private const int Steps = 400;

        internal double Length { get; }

        internal int Count => _edges.Count;

        internal double Before(int edge) => _edges[edge].Before;

        internal double LengthOf(int edge) => _edges[edge].Length;

        internal Edge Edge(int edge) => _edges[edge].Edge;

        /// <summary>The point and the unit tangent, as the wire runs, a share of the way along one of its edges.</summary>
        internal (Point3D Point, Vector3D Tangent) At(int edge, double share)
        {
            var (shape, _, length, along) = _edges[edge];
            bool forward = shape.Orientation == Orientation.Forward;
            double target = (forward ? share : 1 - share) * length;
            int i = Math.Clamp(Array.FindLastIndex(along, a => a <= target), 0, Steps - 1);
            var curve = shape.AsCurve();
            double t = curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * (i + (target - along[i]) / (along[i + 1] - along[i])) / Steps;
            var way = curve.Derivative(t, 1).Normalized();
            return (curve.Evaluate(t), forward ? way : -way);
        }
    }

    private static IEnumerable<Face> Faces(Random random)
    {
        double Size() => Math.Pow(10, random.NextDouble() * 4 - 1);
        double r = Size(), h = Size(), top = r * (0.1 + 0.8 * random.NextDouble()), ring = r * (0.1 + 0.8 * random.NextDouble());
        var part = Angle.FromDegrees(10 + 340 * random.NextDouble());
        IShape[] shapes =
        [
            new Cylinder(r, h), new Cylinder(r, h, sweepAngle: part),
            new Cone(r, 0, h), new Cone(0, r, h), new Cone(r, top, h), new Cone(top, r, h), new Cone(r, 0, h, sweepAngle: part),
            new Sphere(r), new Sphere(r, sweepAngle: part), new Torus(r, ring),
            // Faces with some of the seam, or none of its ends; bores, whose side faces inward; and rings of a sphere
            new Cylinder(r, h) - new Box(4 * r, 4 * r, h / 2).Moved(Placement.At(new Point3D(0, 0, h / 2))),
            new Box(4 * r, 4 * r, h) - new Cylinder(r, 2 * h),
            new Sphere(r) - new Cylinder(r / 3, 4 * r),
            new Torus(r, ring) - new Box(4 * r, 4 * r, 4 * r).Moved(Placement.At(new Point3D(0, 0, 2 * r))),
        ];
        foreach (var shape in shapes)
            foreach (var face in shape.Faces().Where(f => f.GeometryKind != GeometryKind.Plane))
                yield return face;
    }

    private static IEnumerable<Wire> Wires(Face face, Random random)
    {
        var placement = Placement.At(new Point3D(3, -7, 11), Angle.FromDegrees(360 * random.NextDouble()), Angle.FromDegrees(50), Angle.FromDegrees(-70));
        var mirrored = (Face)Operations.Mirror(face, new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 0.4, -0.3))).Faces().Single();
        foreach (var one in new[] { face, (Face)face.Reversed(), (Face)face.Moved(placement), mirrored })
            foreach (var wire in one.Wires())
            {
                yield return wire;
                yield return (Wire)wire.Reversed();
                // Started at each of its other edges
                var edges = wire.Edges().ToList();
                for (int k = 1; k < edges.Count; k++)
                    if (Wire.FromEdges([.. edges.Skip(k), .. edges.Take(k)]).TryGetValue(out var turned))
                        yield return turned;
            }
    }

    public static TheoryData<int> Seeds => [.. Enumerable.Range(1, 3)];

    [Theory]
    [MemberData(nameof(Seeds))]
    public void Every_position_along_an_outline_is_its_edges(int seed)
    {
        var random = new Random(seed);
        int places = 0, twice = 0;
        foreach (var face in Faces(random))
            foreach (var wire in Wires(face, random))
            {
                var walk = new Reference(wire);
                double size = walk.Length;
                twice += Enumerable.Range(0, walk.Count).Any(i => Enumerable.Range(0, i).Any(j => walk.Edge(i).IsSame(walk.Edge(j)))) ? 1 : 0;
                Assert.Equal(size, wire.Length, 1e-7 * size);
                for (int i = 0; i < walk.Count; i++)
                {
                    foreach (double share in new[] { 0, 1e-5, random.NextDouble(), random.NextDouble(), 0.5, 1 - 1e-5, 1 })
                    {
                        // A joint is the start of the edge after it, but at the wire's end
                        if (share == 1 && i < walk.Count - 1)
                            continue;
                        double length = walk.Before(i) + share * walk.LengthOf(i);
                        // On the joint, a last digit short of it is the edge before
                        if (share == 0 && i > 0)
                            length += 1e-8 * size;
                        if (share == 1)
                            length = wire.Length;
                        var (point, tangent) = walk.At(i, share == 0 && i > 0 ? 1e-8 * size / walk.LengthOf(i) : share);
                        string where = $"{face.GeometryKind} of {size:G4}, edge {i} of {walk.Count} at {share}";
                        void Same(Point3D p, Vector3D t, string what)
                        {
                            Assert.True((p - point).Magnitude < 1e-6 * size, $"{where}: {what} is {(p - point).Magnitude:G3} off");
                            Assert.True((t - tangent).Magnitude < 1e-5, $"{where}: {what} runs {t}, not {tangent}");
                        }
                        foreach (var mode in new[] { PositionMode.Length, PositionMode.Parameter })
                        {
                            double at = mode == PositionMode.Length ? length : length / wire.Length;
                            var position = wire.PositionAt(at, mode);
                            Same(position, wire.TangentAt(at, mode), "TangentAt");
                            foreach (var frameMode in new[] { CurveFrameMode.MinimalTwist, CurveFrameMode.Frenet })
                            {
                                var frame = wire.PlacementAt(at, mode, frameMode).Frame;
                                Same(frame.Origin, frame.ZDirection.ToVector(), $"PlacementAt, {frameMode}");
                            }
                            Same(position, wire.DerivativeAt(at, 1, mode).Normalized(), "DerivativeAt");
                        }
                        // The wire's own curve, by the parameter given for the position
                        double u = wire.ParameterAt(length / wire.Length);
                        Same(wire.AsCurve().Evaluate(u), wire.AsCurve().Derivative(u, 1).Normalized(), "ParameterAt on the wire's curve");
                        // The point's place needn't be this one, but it is one where the wire is at the point
                        double back = wire.ParameterAtPoint(point);
                        Assert.True((wire.PositionAt(back) - point).Magnitude < 1e-6 * size, $"{where}: ParameterAtPoint gives {back}");
                        Assert.True(back <= length / wire.Length + 1e-6, $"{where}: ParameterAtPoint gives {back}, not the first place");
                        places++;
                    }
                }
                // Those found by deflection run from one end to the other, each along the wire
                // (these edges, lines and circles, have even parameters, a unit of the wire's curve each)
                var all = wire.Placements(size / 100);
                var parameters = wire.AsCurve().Discretize(size / 100);
                Assert.Equal(parameters.Length, all.Count);
                Assert.Equal((0, walk.Count), (parameters[0], parameters[^1]));
                foreach (var (u, placed) in parameters.Zip(all))
                {
                    int i = Math.Min((int)u, walk.Count - 1);
                    var (point, tangent) = walk.At(i, u - i);
                    Assert.True((placed.Origin - point).Magnitude < 1e-6 * size, $"{face.GeometryKind}: at {u} by deflection");
                    Assert.True((placed.Frame.ZDirection.ToVector() - tangent).Magnitude < 1e-5, $"{face.GeometryKind}: backwards at {u} by deflection");
                }
            }
        Assert.True(twice > 100 && places > 5000, $"{twice} wires run an edge twice; {places} places");
    }

    [Theory]
    [MemberData(nameof(Seeds))]
    public void A_piece_of_an_outline_is_that_piece(int seed)
    {
        var random = new Random(100 + seed);
        foreach (var face in Faces(random))
            foreach (var wire in Wires(face, random))
            {
                double size = wire.Length;
                var walk = new Reference(wire);
                double a = random.NextDouble(), b = random.NextDouble();
                double joint = walk.Before(walk.Count - 1) / size;
                foreach (var (from, to) in new[] { (0.0, b), (a, 1.0), (Math.Min(a, b), Math.Max(a, b)), (0.0, 1.0), (0.0, joint), (joint, 1.0) })
                {
                    if (to - from < 1e-3)
                        continue;
                    var piece = wire.Trim(from, to);
                    string where = $"{face.GeometryKind} of {size:G4}, {string.Join(" ", wire.Edges().Select(e => $"{e.GeometryKind}{(e.IsForward ? "+" : "-")}"))}, {from} to {to}";
                    Assert.True(Math.Abs(piece.Length - (to - from) * size) < 1e-6 * size, $"{where}: {piece.Length / size}");
                    foreach (double share in new[] { 0.0, 0.17, 0.5, 0.83, 1.0 })
                    {
                        double at = from + share * (to - from);
                        Assert.True((piece.PositionAt(share) - wire.PositionAt(at)).Magnitude < 1e-5 * size, $"{where}: at {share}");
                        if (share is > 0 and < 1 && Enumerable.Range(0, walk.Count).All(i => Math.Abs(walk.Before(i) / size - at) > 1e-5))
                            Assert.True((piece.TangentAt(share) - wire.TangentAt(at)).Magnitude < 1e-4, $"{where}: backwards at {share}");
                    }
                }
                // Its edges in order, as it runs
                var ordered = wire.OrderEdges();
                Assert.Equal(wire.Edges().Count(), ordered.Count());
                Assert.True(ordered.Zip(wire.Edges()).All(p => p.First.IsSameAndOriented(p.Second)),
                    $"{face.GeometryKind} {string.Join(" ", wire.Edges().Select(e => $"{e.GeometryKind}{e.IsDegenerate}{e.IsForward}"))}: {string.Join(" ", ordered.Select(e => e.IsForward))}");
            }
    }

    [Fact]
    public void The_reported_cylinder_is_right_at_every_place()
    {
        var outline = new Cylinder(5, 10).Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder).OuterWire().Value;
        foreach (var wire in new[] { outline, (Wire)outline.Reversed() })
            for (int i = 0; i <= 40; i++)
                Check.AlmostEqual(wire.TangentAt(i / 40.0), wire.PlacementAt(i / 40.0).Frame.ZDirection.ToVector(), 9);
    }

    [Fact]
    public void The_twist_free_frame_is_carried_once_round_the_outline()
    {
        // Along a straight seam the frame doesn't turn, on either pass
        var wire = new Cylinder(5, 10).Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder).OuterWire().Value;
        var walk = new Reference(wire);
        foreach (int i in Enumerable.Range(0, walk.Count).Where(i => walk.Edge(i).GeometryKind == GeometryKind.Line))
        {
            Vector3D X(double share) => wire.PlacementAt(walk.Before(i) + share * walk.LengthOf(i), PositionMode.Length).Frame.XDirection.ToVector();
            foreach (double share in new[] { 0.3, 0.6, 0.99 })
                Check.AlmostEqual(X(0.01), X(share), 9);
        }
    }

    [Fact]
    public void A_point_on_the_seam_is_refused_where_the_two_passes_differ()
    {
        var wire = new Cylinder(5, 10).Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder).OuterWire().Value;
        var seam = wire.Edges().First(e => e.GeometryKind == GeometryKind.Line).PositionAt(0.3);
        foreach (Action act in new Action[]
        {
            () => wire.TangentAt(seam), () => wire.DerivativeAt(seam, 1), () => wire.Trim(0, seam), () => wire.Trim(seam, 1),
        })
        {
            var error = Assert.Throws<ModelingException>(act);
            Assert.Equal(ModelingDiagnostics.NotMeasurable, error.Error.Code);
            Assert.Contains("2 times", error.Message);
        }
        Assert.Equal(ModelingDiagnostics.NotMeasurable, ReferencePoints.Between(wire, seam, wire.PositionAt(0.1), 0.5).Error!.Code);
        // The second derivative of a straight seam is nought both ways, and a point off the seam is one place
        Check.AlmostEqual(new Vector3D(0, 0, 0), wire.DerivativeAt(seam), 12);
        Check.AlmostEqual(wire.TangentAt(0.1), wire.TangentAt(wire.PositionAt(0.1)), 7);
        // The first place, whichever way the wire runs
        foreach (var way in new[] { wire, (Wire)wire.Reversed() })
        {
            var walk = new Reference(way);
            var places = Enumerable.Range(0, 4).Where(i => walk.Edge(i).GeometryKind == GeometryKind.Line)
                .Select(i => (walk.Before(i) + (seam - walk.At(i, 0).Point).Magnitude) / walk.Length).ToList();
            Assert.Equal(2, places.Count);
            Assert.Equal(places[0], way.ParameterAtPoint(seam), 1e-9);
            Check.AlmostEqual(seam, way.AsCurve().Evaluate(way.ParameterAtPoint(seam, normalize: false)), 7);
        }
        // A bridge that takes the wire's direction there; not one that only meets the point
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => new BridgeCurve(
            new BridgeEnd(wire, seam), new BridgeEnd(Edge.Line(new Point3D(30, 0, 0), new Point3D(40, 0, 0)).Value, 0.0))).Error.Code);
        Assert.True(new BridgeCurve(new BridgeEnd(wire, seam) { Continuity = GeometricContinuity.G0 },
            new BridgeEnd(Edge.Line(new Point3D(30, 0, 0), new Point3D(40, 0, 0)).Value, 0.0)).Edge.Length > 1);
    }

    [Fact]
    public void A_curve_that_crosses_itself_is_refused_at_the_crossing()
    {
        // A loop, crossing itself on x = 0
        var edge = Edge.FromCurve(new BezierCurve3D([new(-4, 0, 0), new(8, 8, 0), new(-8, 8, 0), new(4, 0, 0)])).Value;
        var crossing = edge.FindIntersections().Single();
        foreach (IShape1D curve in new IShape1D[] { edge, edge.Reversed(), Wire.FromEdges([edge]).Value })
        {
            Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => curve.TangentAt(crossing)).Error.Code);
            Check.AlmostEqual(crossing, curve.PositionAt(curve.ParameterAtPoint(crossing)), 6);
            Assert.True(curve.ParameterAtPoint(crossing) < 0.5, "the first of the two places");
            Check.AlmostEqual(curve.TangentAt(0.3), curve.TangentAt(curve.PositionAt(0.3)), 5);
        }
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(() => edge.Trim(0, crossing)).Error.Code);
    }

    private static void Refused(Action act) =>
        Assert.Equal(ModelingDiagnostics.NotMeasurable, Assert.Throws<ModelingException>(act).Error.Code);

    [Fact]
    public void A_point_beside_the_start_of_the_seams_own_circle_is_on_both_passes()
    {
        // The projection onto a circle gives its parameter 0 for a point up to 1e-7 or so from it
        foreach (var (face, x) in new[] { (new Sphere(20).Faces().Single(), 20.0), (new Torus(30, 20).Faces().Single(), 50.0) })
            foreach (var wire in new[] { face.OuterWire().Value, (Wire)face.OuterWire().Value.Reversed() })
                foreach (double z in new[] { 1e-9, 3e-9, 1e-8, 5e-8, 9e-8, 1.1e-7, 3e-7, 1e-6, 1e-3 })
                    foreach (double side in new[] { 1, -1 })
                    {
                        var point = new Point3D(x - z * z / 40, 0, side * z);
                        Refused(() => wire.TangentAt(point));
                        Refused(() => wire.Trim(0, point));
                        double at = wire.ParameterAtPoint(point);
                        Assert.True(at < 0.5, $"{face.GeometryKind} at {point.Z}: {at}");
                        Assert.True((wire.PositionAt(at) - point).Magnitude < 1.01e-6);
                    }
    }

    [Fact]
    public void A_crossing_is_refused_as_rounded_too()
    {
        var random = new Random(3);
        double U() => 10 * random.NextDouble();
        int crossings = 0;
        for (int k = 0; k < 40; k++)
        {
            double a = 2 + U() / 3;
            var loop = Edge.FromCurve(new BezierCurve3D([new(-4, 0, 0), new(4 + a, 8 + U() / 10, 0), new(-4 - a, 8, 0), new(4, U() / 10, 0)])).Value;
            var bow = new Polyline(new Point3D(0, 0, 0), new Point3D(10 + U(), 10 + U(), 0), new Point3D(10 + U(), 0, 0), new Point3D(0, 10 + U(), 0)).SingleWire();
            foreach (var (curve, found) in new (IShape1D, List<Point3D>)[]
                     { (loop, loop.FindIntersections().ToList()), (bow, bow.Edges()[0].FindIntersections(bow.Edges()[2]).ToList()) })
            {
                if (found.Count != 1)
                    continue;
                crossings++;
                var crossing = found[0];
                foreach (int digits in new[] { 15, 9, 8, 7, 6 })
                {
                    var point = new Point3D(Math.Round(crossing.X, digits), Math.Round(crossing.Y, digits), 0);
                    Refused(() => curve.TangentAt(point));
                    double at = curve.ParameterAtPoint(point);
                    Assert.True((curve.PositionAt(at) - point).Magnitude <= 1.01e-6);
                    // The first of the two, whichever way it runs
                    IShape1D back = curve is Edge edge ? (Edge)edge.Reversed() : (Wire)((Wire)curve).Reversed();
                    Assert.True(back.ParameterAtPoint(point) < 1 - at - 0.01, $"{k}, {digits} digits: {at}");
                }
            }
        }
        Assert.True(crossings > 60, $"{crossings}");
    }

    [Fact]
    public void A_corner_and_a_point_beside_it_are_one_place()
    {
        foreach (double degrees in new[] { 8, 20, 45, 90, 135, 175, 180 })
        {
            double turn = degrees * Math.PI / 180;
            Point3D start = new(7, 0, 0), corner = new(0, 0, 0), end = new(9 * Math.Cos(turn), 9 * Math.Sin(turn), 0);
            var open = Wire.FromEdges([Edge.Line(start, corner).Value, Edge.Line(corner, end).Value]).Value;
            var closed = Wire.FromEdges([Edge.Line(corner, end).Value, Edge.Line(end, new Point3D(-3, -20, 0)).Value,
                                         Edge.Line(new Point3D(-3, -20, 0), start).Value, Edge.Line(start, corner).Value]).Value;
            Vector3D before = (corner - start).Normalized(), after = (end - corner).Normalized();
            // At the corner: the earlier edge; at a closed wire's start, its first
            Check.AlmostEqual(before, open.TangentAt(corner), 12);
            Check.AlmostEqual(after, closed.TangentAt(corner), 12);
            Assert.Equal(7.0 / 16, open.ParameterAtPoint(corner), 1e-12);
            Assert.Equal(0, closed.ParameterAtPoint(corner));
            foreach (double beside in new[] { 1e-8, 1e-7, 5e-7, 9e-7, 3e-6, 1e-5 })
            {
                // Beside it: the edge the point is on
                Point3D back = corner - before * beside, on = corner + after * beside;
                foreach (var wire in new[] { open, closed })
                {
                    Check.AlmostEqual(before, wire.TangentAt(back), 12);
                    Check.AlmostEqual(after, wire.TangentAt(on), 12);
                }
                // (a point within the tolerance of a vertex may be given as the vertex)
                Assert.Equal((7 - beside) / 16, open.ParameterAtPoint(back), 1.1e-6);
                Assert.Equal((7 - beside), open.Trim(0, back).Length, 1.1e-6);
                Assert.Equal(9 - beside, open.Trim(on, 1).Length, 1.1e-6);
            }
        }
    }

    [Fact]
    public void Beside_a_cones_tip_the_seams_two_passes_are_apart()
    {
        // The seam turns back on itself at the tip: no corner, though it is as near
        var wire = new Cone(3, 0, 4).Faces().Single(f => f.GeometryKind == GeometryKind.Cone).OuterWire().Value;
        var tip = new Point3D(0, 0, 2);
        var seam = wire.Edges().First(e => e.GeometryKind == GeometryKind.Line);
        var down = ((seam.StartPoint() - tip).Magnitude > 1 ? seam.StartPoint() : seam.EndPoint()) - tip;
        foreach (double from in new[] { 3e-6, 1e-5, 1e-3 })
        {
            var point = tip + down.Normalized() * from;
            Refused(() => wire.TangentAt(point));
            Assert.True((wire.PositionAt(wire.ParameterAtPoint(point)) - point).Magnitude < 1e-7);
        }
    }

    [Fact]
    public void A_wire_that_closes_within_the_tolerance_starts_at_one_place()
    {
        foreach (double gap in new[] { 0, 1e-8, 3e-7, 6e-7 })
        {
            Point3D start = new(0, 0, 0);
            var wire = Wire.FromEdges([Edge.Line(start, new Point3D(5, 0, 0)).Value, Edge.Line(new Point3D(5, 0, 0), new Point3D(5, 5, 0)).Value,
                                       Edge.Line(new Point3D(5, 5, 0), new Point3D(gap, gap, 0)).Value]).Value;
            Check.AlmostEqual(new Vector3D(1, 0, 0), wire.TangentAt(start), 12);
            Assert.Equal(0.5 * wire.Length, wire.Trim(start, 0.5).Length, 1e-9);
        }
    }

    [Fact]
    public void A_closed_curves_start_is_one_place()
    {
        foreach (double r in new[] { 0.01, 1, 40 })
        {
            var circle = Edge.Circle(new Circle3D(Frame3D.XY, r)).Value;
            foreach (var edge in new[] { circle, (Edge)circle.Reversed() })
            {
                var wire = Wire.FromEdges([edge]).Value;
                foreach (double beside in new[] { 0, 1e-8, 5e-7, -5e-7, 9e-7, -9e-7 })
                {
                    var point = new Point3D(r * Math.Cos(beside / r), r * Math.Sin(beside / r), 0);
                    var along = new Vector3D(-point.Y / r, point.X / r, 0) * (edge.IsForward ? 1 : -1);
                    foreach (IShape1D curve in new IShape1D[] { edge, wire })
                        Assert.True((curve.TangentAt(point) - along).Magnitude < 2e-6 / r, $"{r}, {beside}");
                }
                // Its start is its end: 0 on a wire, on an edge 1 or 0 by the way it runs
                Assert.Equal(0, wire.ParameterAtPoint(new Point3D(r, 0, 0)));
                Assert.Equal(edge.IsForward ? 1 : 0, edge.ParameterAtPoint(new Point3D(r, 0, 0)));
            }
            // A line up to it: the circle's two ends run the same way there
            var tail = Wire.FromEdges([circle, Edge.Line(new Point3D(r, 0, 0), new Point3D(r, 5 * r, 0)).Value]).Value;
            Check.AlmostEqual(new Vector3D(0, 1, 0), tail.TangentAt(new Point3D(r, 0, 0)), 6);
        }
    }

    [Fact]
    public void A_line_and_a_loop_are_walked_end_to_end_either_way()
    {
        var circle = Edge.Circle(new Circle3D(Frame3D.XY, 5)).Value;
        var inner = Edge.Circle(new Circle3D(Frame3D.At(new Point3D(2, 0, 0)), 3)).Value;
        Point3D at = new(5, 0, 0), b = new(9, 4, 0), c = new(9, -4, 0);
        var into = Edge.Line(new Point3D(15, 0, 0), at).Value;
        var away = Edge.Line(at, new Point3D(5, 0, 12)).Value;
        Edge[] triangle = [Edge.Line(at, b).Value, Edge.Line(b, c).Value, Edge.Line(c, at).Value];
        foreach (var edges in new Edge[][]
        {
            [into, circle], [into, (Edge)circle.Reversed()], [circle, away], [into, circle, away], [into, .. triangle], [.. triangle, away],
            [into, .. triangle, away], [into, circle, inner], [into, circle, inner, away], [into, circle, .. triangle, away], [circle, inner, .. triangle],
        })
        {
            var made = Wire.FromEdges(edges).Value;
            // Put together in any order too
            var random = new Random(edges.Length);
            var wires = new List<Wire> { made };
            for (int k = 0; k < 8; k++)
                wires.Add(Wire.Create(made.Edges().OrderBy(_ => random.Next())));
            foreach (var one in wires)
                foreach (var wire in new[] { one, (Wire)one.Reversed() })
                {
                    var walk = new Reference(wire);
                    Assert.Equal(edges.Length, walk.Count);
                    for (int i = 0; i < walk.Count; i++)
                    {
                        if (i > 0)
                            Check.AlmostEqual(walk.At(i - 1, 1).Point, walk.At(i, 0).Point, 9);
                        Check.AlmostEqual(walk.At(i, 0.3).Point, wire.AsCurve().Evaluate(i + 0.3), 9);
                        var frame = wire.PlacementAt(walk.Before(i) + 0.3 * walk.LengthOf(i), PositionMode.Length).Frame;
                        Check.AlmostEqual(walk.At(i, 0.3).Point, frame.Origin, 7);
                        Check.AlmostEqual(walk.At(i, 0.3).Tangent, frame.ZDirection.ToVector(), 7);
                    }
                }
            // Reversed, it runs back the way it came
            var (there, back) = (new Reference(made), new Reference((Wire)made.Reversed()));
            if (!made.IsClosed)
                for (int i = 0; i < there.Count; i++)
                    Check.AlmostEqual(there.At(i, 0.3).Point, back.At(there.Count - 1 - i, 0.7).Point, 9);
        }
    }

    [Fact]
    public void A_sweep_along_a_path_that_starts_with_a_reversed_circle_is_that_of_its_forward_twin()
    {
        // The same path twice: a circle reversed, and one made the other way round and forward
        var reversed = (Edge)Edge.Circle(new Circle3D(Frame3D.XY, 5)).Value.Reversed();
        var twin = Edge.Circle(new Circle3D(Frame3D.At(Point3D.Origin, zDirection: new Direction3D(0, 0, -1), xDirection: new Direction3D(1, 0, 0)), 5)).Value;
        static Wire Path(params Edge[] edges) => Wire.FromEdges(edges).Value;
        void SameSweep(Wire path, Wire other, double radius, double turned, SweepOptions options, double? volume)
        {
            double a = turned * Math.PI / 180;
            var frame = Frame3D.At(new Point3D(5, 0, 0), zDirection: new Direction3D(0, -1, 0), xDirection: new Direction3D(Math.Cos(a), 0, Math.Sin(a)));
            var profile = Path(Edge.Circle(new Circle3D(frame, radius)).Value);
            var (one, two) = (Sweeps.Sweep(profile, path, options), Sweeps.Sweep(profile, other, options));
            string where = $"{path.Edges().Count()} edges, {radius} turned {turned}, {options.Frame}, {options.MoveProfileToPath}";
            Assert.True(one.IsSuccess == two.IsSuccess, $"{where}: {one.Error?.Message} {two.Error?.Message}");
            if (one.IsSuccess)
                Assert.Equal(two.Value.Shape.Volume, one.Value.Shape.Volume, 1e-6 * two.Value.Shape.Volume);
            else
                Assert.Equal(two.Error!.Code, one.Error!.Code);
            if (volume is { } known)
                Assert.Equal(known, one.Value.Shape.Volume, 1e-5 * known);
        }
        // Alone, a ring
        foreach (var frame in new[] { SweepFrame.MinimalTwist, SweepFrame.Frenet, SweepFrame.CorrectedFrenet, SweepFrame.Discrete })
            SameSweep(Path(reversed), Path(twin), 0.3, 0, new SweepOptions { Frame = frame, MakeSolid = true }, 2 * Math.PI * Math.PI * 5 * 0.09);
        // With an edge after it, the path comes back to where it began, and most tubes along it are refused for running into
        // themselves: the same ones both ways
        foreach (var to in new[] { new Point3D(5, -12, 0), new Point3D(15, 0, 0), new Point3D(12, 0, 9) })
        {
            var line = Edge.Line(new Point3D(5, 0, 0), to).Value;
            var (path, other) = (Path(reversed, line), Path(twin, line));
            var (frames, others) = (Sweeps.PathFrames(path).Value, Sweeps.PathFrames(other).Value);
            Assert.Equal(2, frames.Edges.Length);
            for (int i = 0; i < 2; i++)
            {
                Assert.Equal(others.Edges[i].Length, frames.Edges[i].Length);
                foreach (var (a, b) in others.Edges[i].Zip(frames.Edges[i]))
                {
                    Check.AlmostEqual(a.Point, b.Point, 9);
                    Check.AlmostEqual(a.Tangent, b.Tangent, 9);
                }
            }
            foreach (double turned in new[] { 0, 45, 90, 180, 270 })
                foreach (bool move in new[] { false, true })
                    SameSweep(path, other, 0.3, turned, new SweepOptions { Transition = TransitionMode.RoundCorner, MakeSolid = true, MoveProfileToPath = move }, null);
        }
    }

    [Fact]
    public void A_cones_tip_is_on_the_seam_not_across_it()
    {
        var random = new Random(9);
        for (int k = 0; k < 120; k++)
        {
            double r = k < 40 ? 1 + k % 8 : 0.1 + 50 * random.NextDouble(), h = k < 40 ? 1 + k / 8 : 0.1 + 50 * random.NextDouble();
            foreach (var cone in new[] { new Cone(r, 0, h), new Cone(0, r, h) })
            {
                var outline = cone.Faces().Single(f => f.GeometryKind == GeometryKind.Cone).OuterWire().Value;
                foreach (var wire in new[] { outline, (Wire)outline.Reversed() })
                {
                    var tip = wire.Edges().Single(e => e.IsDegenerate).Vertices()[0].Point;
                    var edges = wire.Edges().Where(e => !e.IsDegenerate).ToList();
                    var first = edges.First(e => (e.StartPoint() - tip).Magnitude < 1e-6 || (e.EndPoint() - tip).Magnitude < 1e-6);
                    Check.AlmostEqual(first.TangentAt(0.5), wire.TangentAt(tip), 9);
                    Check.AlmostEqual(first.TangentAt(0.5), wire.DerivativeAt(tip, 1).Normalized(), 9);
                    double at = wire.ParameterAtPoint(tip);
                    Check.AlmostEqual(tip, wire.PositionAt(at), 7);
                    var piece = at < 0.5 ? wire.Trim(tip, 0.9) : wire.Trim(0.1, tip);
                    Assert.Equal(Math.Abs((at < 0.5 ? 0.9 : 0.1) - at) * wire.Length, piece.Length, 1e-6 * wire.Length);
                }
            }
        }
    }

    [Fact]
    public void A_wire_curve_that_starts_with_a_closed_edge_runs_as_its_edges_do()
    {
        // A circle and a line from its seam, either way round: the curve took the line first from its far end
        var circle = Edge.Circle(new Circle3D(Frame3D.XY, 5)).Value;
        var line = Edge.Line(new Point3D(5, 0, 0), new Point3D(15, 0, 0)).Value;
        foreach (var first in new[] { circle, (Edge)circle.Reversed() })
        {
            var wire = Wire.FromEdges([first, line]).Value;
            var walk = new Reference(wire);
            for (int i = 0; i < walk.Count; i++)
                Check.AlmostEqual(walk.At(i, 0.25).Point, wire.AsCurve().Evaluate(i + 0.25), 9);
        }
    }

    [Fact]
    public void A_closed_edge_gives_the_place_asked_for()
    {
        Edge[] closed =
        [
            Edge.Circle(new Circle3D(Frame3D.At(new Point3D(1, 2, 3)), 5)).Value,
            Edge.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 4, 2))).Value,
        ];
        foreach (var made in closed)
            foreach (var edge in new[] { made, (Edge)made.Reversed(), (Edge)Operations.Mirror(made, Frame3D.YZ).Edges().Single() })
                foreach (IShape1D curve in new IShape1D[] { edge, Wire.FromEdges([edge]).Value })
                    foreach (double at in new[] { 0, 1e-6, 0.2, 0.5, 0.77, 1 - 1e-6, 1 })
                        foreach (var frameMode in new[] { CurveFrameMode.MinimalTwist, CurveFrameMode.Frenet })
                        {
                            var frame = curve.PlacementAt(at, frameMode: frameMode).Frame;
                            Check.AlmostEqual(curve.PositionAt(at), frame.Origin, 7);
                            Check.AlmostEqual(curve.TangentAt(at), frame.ZDirection.ToVector(), 7);
                            Check.AlmostEqual(curve.TangentAt(at), curve.TangentAt(curve.PositionAt(at)), 5);
                        }
    }

    // The parameter as it was found before decision 73001: by projecting the point
    private static double Projected(Wire wire, double position)
    {
        var curve = wire.AsCurve();
        var target = wire.PositionAt(position);
        var extrema = curve.Project(target);
        var range = curve.Range;
        if (extrema.IsEmpty || (extrema[0].Point - target).Magnitude > Constants.Tolerance)
            return position <= 0 ? range.Minimum : position >= 1 ? range.Maximum : curve.ParameterAtLength(position * curve.Length, range.Minimum).Value;
        return curve.IsClosed && position > 0.5 && Math.Abs(extrema[0].Parameter - range.Minimum) <= 1e-9 ? range.Maximum : extrema[0].Parameter;
    }

    [Fact]
    public void Flat_outlines_and_open_wires_are_as_they_were_to_the_bit()
    {
        var random = new Random(4);
        double R() => 1 + 30 * random.NextDouble();
        var wires = new List<Wire>();
        for (int k = 0; k < 12; k++)
        {
            double w = R() + 10, h = R() + 10;
            IShape[] flat = [new Rectangle(w, h), new Circle(w), new Ellipse(w, h), new RectangleRounded(w, h, 2), new SlotOverall(w + 12, 8), new RegularPolygon(w, 3 + k)];
            wires.AddRange(flat.SelectMany(s => s.Faces()).Select(f => f.OuterWire().Value));
            var box = new Box(w, h, 10);
            wires.AddRange(box.Subtract(new Cylinder(4, 30)).Value.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).SelectMany(f => f.Wires()));
            var points = Enumerable.Range(0, 5).Select(i => new Point3D(4 * i, R(), R())).ToList();
            var spline = new Spline([.. points]).Edge;
            wires.Add(Wire.FromEdges([spline]).Value);
            wires.Add(Wire.FromEdges([spline, Edge.Line(points[^1], points[^1] + new Vector3D(R(), R(), 0)).Value]).Value);
            wires.Add(new Polyline([.. points]).SingleWire());
        }
        var block = new Box(30, 20, 10);
        wires.AddRange(Operations.Fillet(block, block.Edges(), 2).Value.Faces().Select(f => f.OuterWire().Value));
        int places = 0;
        var wrong = new List<string>();
        foreach (var made in wires)
            foreach (var wire in new[] { made, (Wire)made.Reversed() })
            {
                var joints = wire.Edges().Aggregate(new List<double> { 0 }, (all, e) => [.. all, all[^1] + e.Length / wire.Length]);
                foreach (double at in Enumerable.Range(0, 41).Select(i => i / 40.0).Concat(joints).Concat(Enumerable.Range(0, 10).Select(_ => random.NextDouble())))
                {
                    double was = Projected(wire, at), now = wire.ParameterAt(at);
                    if (BitConverter.DoubleToInt64Bits(was) != BitConverter.DoubleToInt64Bits(now)) wrong.Add($"{wire.Edges().Count()} edges {wire.Edges()[0].GeometryKind} {wire.Edges()[0].IsForward} at {at:R}: {was:R} is now {now:R}");
                    places++;
                }
            }
        Assert.True(wrong.Count == 0, $"{wrong.Count} of {places}: {string.Join("\n", wrong.Take(40))}");
        Assert.True(places > 10000, $"{places}");
    }
}
