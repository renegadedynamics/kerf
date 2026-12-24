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
