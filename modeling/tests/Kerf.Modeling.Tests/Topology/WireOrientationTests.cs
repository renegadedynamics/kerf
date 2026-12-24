// Positions along a wire follow its orientation (decision 3418): a reversed wire, or one with reversed edges, is walked as
// Edges() gives its edges, each the way it runs in the wire. Every member that walks a wire is checked against an
// independent walk of Edges(), forward and reversed, open and closed, with mixed edge orientations, periodic edges and
// single edges, at the ends, in between and across a closed wire's start, and after a rigid motion and a scale.
using Kerf.Construction;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class WireOrientationTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Edge L(Point3D a, Point3D b) => ShapeFactory.Line(a, b).Value;

    private static Wire Of(params Edge[] edges) => ShapeFactory.FromEdgesInAnyOrder(edges).Value;

    private static Edge Arc(Point3D centre, double radius, double from, double to) =>
        ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(Frame3D.At(centre), radius), Angle.FromDegrees(from), Angle.FromDegrees(to)).Value).Value;

    /// <summary>The wires, as made: forward, some holding reversed edges.</summary>
    private static Dictionary<string, Wire> Made() => new()
    {
        ["open L"] = Of(L(P(0, 0), P(10, 0)), L(P(10, 0), P(10, 30))),
        ["open L, first edge reversed"] = Of(L(P(10, 0), P(0, 0)), L(P(10, 0), P(10, 30))),
        ["open arc and line"] = Of(Arc(P(0, 0), 5, 0, 90), L(P(0, 5), P(-10, 5))),
        ["open, edges in both directions"] = Of(L(P(0, 0), P(4, 0)), L(P(4, 3), P(4, 0)), new ThreePointArc(P(4, 3), P(3, 5), P(1, 5)).Edge),
        ["open 3D, spline"] = Of(ShapeFactory.Line(P(0, 0, 0), P(3, 1, 2)).Value,
                                  new Spline([P(3, 1, 2), P(5, 4, 1), P(6, 2, -1), P(8, 3, 0)]).Edge),
        ["single line"] = Of(L(P(0, 0), P(4, 0))),
        ["single arc"] = Of(Arc(P(1, 2), 3, 30, 200)),
        ["closed square"] = Of(L(P(0, 0), P(10, 0)), L(P(10, 0), P(10, 10)), L(P(10, 10), P(0, 10)), L(P(0, 10), P(0, 0))),
        ["closed square, mixed edges"] = Of(L(P(0, 0), P(10, 0)), L(P(10, 10), P(10, 0)), L(P(10, 10), P(0, 10)), L(P(0, 0), P(0, 10))),
        ["closed, arc and lines"] = Of(Arc(P(0, 0), 5, 0, 90), L(P(0, 5), P(0, 0)), L(P(0, 0), P(5, 0))),
        ["circle (periodic)"] = Of(ShapeFactory.FromCurve(new CircleCurve3D(Frame3D.At(P(2, 1)), 5)).Value),
        ["ellipse (periodic), reversed edge"] = Of(ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 4, 2))).Value.Reversed()),
        ["rounded rectangle"] = new RectangleRounded(4, 3, 0.5).SingleWire(),
    };

    /// <summary>Every wire, forward and reversed.</summary>
    public static TheoryData<string, bool> Cases()
    {
        var data = new TheoryData<string, bool>();
        foreach (var name in Made().Keys)
        {
            data.Add(name, false);
            data.Add(name, true);
        }
        return data;
    }

    private static Wire Get(string name, bool reversed)
    {
        var wire = Made()[name];
        return reversed ? (Wire)wire.Reversed() : wire;
    }

    private static readonly double[] Fractions = [0.0, 1e-9, 0.1, 0.3, 0.37, 0.5, 0.63, 0.9, 1 - 1e-9, 1.0];

    /// <summary>The edge of <c>Edges()</c> a fraction of the wire's length falls on, and the fraction along it, by an
    /// independent walk: what the wire's members must agree with.</summary>
    private static (Edge Edge, double Local) Walk(Wire wire, double fraction)
    {
        var edges = wire.Edges();
        var lengths = edges.Select(e => e.Length).ToList();
        var total = lengths.Sum();
        var distance = fraction * total;
        for (int i = 0; i < edges.Count; i++)
        {
            // At a corner, the edge after it, as the wire's own walk takes it
            if (distance < lengths[i] || i == edges.Count - 1)
                return (edges[i], Math.Clamp(distance / lengths[i], 0, 1));
            distance -= lengths[i];
        }
        throw new InvalidOperationException("unreachable");
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void StartAndEndAreThoseOfTheEdgesAsTheyRun(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        var edges = wire.Edges();
        Check.AlmostEqual(edges[0].StartPoint(), wire.StartPoint(), 9);
        Check.AlmostEqual(edges[^1].EndPoint(), wire.EndPoint(), 9);
        Check.AlmostEqual(wire.StartPoint(), wire.PositionAt(0), 9);
        Check.AlmostEqual(wire.EndPoint(), wire.PositionAt(1), 9);
        Check.AlmostEqual(wire.StartPoint(), wire.PositionAt(0, PositionMode.Length), 9);
        Check.AlmostEqual(wire.EndPoint(), wire.PositionAt(wire.Length, PositionMode.Length), 9);
        // The edges join end to start as they run
        foreach (var (first, second) in edges.Zip(edges.Skip(1)))
            Check.AlmostEqual(first.EndPoint(), second.StartPoint(), 7);
        if (wire.IsClosed)
            Check.AlmostEqual(wire.PositionAt(0), wire.PositionAt(1), 9);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void PositionsTangentsAndAlongAgreeWithTheEdges(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        foreach (var f in Fractions)
        {
            var (edge, local) = Walk(wire, f);
            var point = wire.PositionAt(f);
            Check.AlmostEqual(edge.PositionAt(local), point, 8);
            Check.AlmostEqual(point, wire.PositionAt(f * wire.Length, PositionMode.Length), 8);
            Check.AlmostEqual(point, ReferencePoints.Along(wire, f).Value, 8);
            var tangent = wire.TangentAt(f);
            Check.AlmostEqual(edge.TangentAt(local), tangent, 7);
            // The tangent points the way the positions run
            if (f > 1e-3 && f < 1 - 1e-3)
            {
                var ahead = wire.PositionAt(f + 1e-4) - wire.PositionAt(f - 1e-4);
                Assert.True(ahead.Dot(tangent) > 0, $"{name} at {f}: the tangent runs against the positions");
            }
        }
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void PlacementsFrameThePositionsAlongTheTangent(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        foreach (var f in Fractions)
        {
            var point = wire.PositionAt(f);
            var tangent = wire.TangentAt(f);
            foreach (var frameMode in new[] { CurveFrameMode.Frenet, CurveFrameMode.MinimalTwist })
            {
                var placement = wire.PlacementAt(f, frameMode: frameMode);
                Check.AlmostEqual(point, placement.Origin, 7);
                Check.AlmostEqual(tangent, placement.Frame.ZDirection.ToVector(), 6);
                var byLength = wire.PlacementAt(f * wire.Length, PositionMode.Length, frameMode);
                Check.AlmostEqual(point, byLength.Origin, 7);
                Check.AlmostEqual(tangent, byLength.Frame.ZDirection.ToVector(), 6);
            }
        }
        // Those found by deflection run from the start to the end, framed the same way
        var placements = wire.Placements(0.01);
        Check.AlmostEqual(wire.StartPoint(), placements[0].Origin, 7);
        Check.AlmostEqual(wire.EndPoint(), placements[^1].Origin, 7);
        Check.AlmostEqual(wire.TangentAt(0), placements[0].Frame.ZDirection.ToVector(), 6);
        Check.AlmostEqual(wire.TangentAt(1), placements[^1].Frame.ZDirection.ToVector(), 6);
        var points = wire.Positions(0.01);
        Check.AlmostEqual(wire.StartPoint(), points[0], 7);
        Check.AlmostEqual(wire.EndPoint(), points[^1], 7);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void ParameterAtPointGivesBackThePosition(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        foreach (var f in new[] { 0.0, 0.1, 0.3, 0.37, 0.5, 0.63, 0.9 })
        {
            var point = wire.PositionAt(f);
            Check.AlmostEqual(f, wire.ParameterAtPoint(point), 6);
            var native = wire.ParameterAtPoint(point, normalize: false);
            Check.AlmostEqual(point, wire.AsCurve().Evaluate(native), 6);
        }
        // The end of an open wire is 1; a closed wire's start, which is its end too, is 0
        Check.AlmostEqual(wire.IsClosed ? 0 : 1, wire.ParameterAtPoint(wire.EndPoint()), 6);
        // Along the wire as it runs: a selection along it sorts its edges as Edges() gives them
        var sorted = wire.Edges().OrderBy(wire);
        Check.AlmostEqual(wire.StartPoint(), sorted[0].StartPoint(), 7);
        Check.AlmostEqual(wire.EndPoint(), sorted[^1].EndPoint(), 7);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void ReversingRunsThePositionsTheOtherWay(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        var other = (Wire)wire.Reversed();
        if (!wire.IsClosed)
        {
            Check.AlmostEqual(wire.StartPoint(), other.EndPoint(), 9);
            Check.AlmostEqual(wire.EndPoint(), other.StartPoint(), 9);
            foreach (var f in new[] { 0.0, 0.1, 0.37, 0.5, 0.9, 1.0 })
                Check.AlmostEqual(wire.PositionAt(f), other.PositionAt(1 - f), 8);
            foreach (var f in new[] { 0.1, 0.37, 0.9 })
                Check.AlmostEqual(-wire.TangentAt(f), other.TangentAt(1 - f), 6);
            return;
        }
        // Closed, both walk the same loop the opposite ways, each from its own start: s along this wire is that start
        var s = wire.ParameterAtPoint(other.StartPoint());
        foreach (var f in new[] { 0.1, 0.37, 0.5, 0.9 })
        {
            var g = s - f;
            g -= Math.Floor(g);
            Check.AlmostEqual(wire.PositionAt(g), other.PositionAt(f), 7);
            // Clear of the corners, where the tangent is the edge's after it either way
            if (f != 0.5)
                Check.AlmostEqual(-wire.TangentAt(g), other.TangentAt(f), 6);
        }
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void TrimKeepsTheWireRunning(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        foreach (var byPoint in new[] { false, true })
        {
            Point3D start = wire.PositionAt(0.2), end = wire.PositionAt(0.7);
            var trimmed = byPoint ? wire.Trim(start, end) : wire.Trim(0.2, 0.7);
            Check.AlmostEqual(wire.Length / 2, trimmed.Length, 6);
            Check.AlmostEqual(start, trimmed.PositionAt(0), 6);
            Check.AlmostEqual(end, trimmed.PositionAt(1), 6);
            Check.AlmostEqual(wire.PositionAt(0.45), trimmed.PositionAt(0.5), 6);
            Check.AlmostEqual(wire.TangentAt(0.45), trimmed.TangentAt(0.5), 6);
        }
        // The edges in order, each running on from the last, as the wire does
        var ordered = wire.OrderEdges();
        Check.AlmostEqual(wire.StartPoint(), ordered[0].StartPoint(), 7);
        foreach (var (first, second) in ordered.Zip(ordered.Skip(1)))
            Check.AlmostEqual(first.EndPoint(), second.StartPoint(), 7);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void ClosedWiresWrapAtTheirStart(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        if (!wire.IsClosed)
            return;
        var edges = wire.Edges();
        // At 1 the wire ends as its last edge does, not as it starts
        Check.AlmostEqual(edges[^1].TangentAt(1), wire.TangentAt(1), 7);
        Check.AlmostEqual(edges[0].TangentAt(0), wire.TangentAt(0), 7);
        foreach (var frameMode in new[] { CurveFrameMode.Frenet, CurveFrameMode.MinimalTwist })
        {
            Check.AlmostEqual(wire.TangentAt(1), wire.PlacementAt(1, frameMode: frameMode).Frame.ZDirection.ToVector(), 6);
            Check.AlmostEqual(wire.TangentAt(0), wire.PlacementAt(0, frameMode: frameMode).Frame.ZDirection.ToVector(), 6);
        }
        // Just either side of the start lie on the last and first edges
        Assert.True(edges[^1].DistanceTo(wire.PositionAt(1 - 1e-6)) < 1e-9);
        Assert.True(edges[0].DistanceTo(wire.PositionAt(1e-6)) < 1e-9);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void RigidMotionAndScaleCarryThePositions(string name, bool reversed)
    {
        var wire = Get(name, reversed);
        var placement = Placement.At(P(5, -3, 7), Angle.FromDegrees(30), Angle.FromDegrees(-20), Angle.FromDegrees(75));
        var moved = (Wire)wire.Moved(placement);
        var scaled = new Curve([wire]).Scaled(2.5, P(1, 1, 1)).SingleWire();
        Assert.Equal(wire.IsForward, moved.IsForward);
        foreach (var f in new[] { 0.0, 0.1, 0.37, 0.5, 0.9, 1.0 })
        {
            Check.AlmostEqual(wire.PositionAt(f).Transformed(placement.Transform), moved.PositionAt(f), 7);
            Check.AlmostEqual(wire.TangentAt(f).Transformed(placement.Transform), moved.TangentAt(f), 6);
            var expected = P(1, 1, 1) + (wire.PositionAt(f) - P(1, 1, 1)) * 2.5;
            Check.AlmostEqual(expected, scaled.PositionAt(f), 6);
            Check.AlmostEqual(wire.TangentAt(f), scaled.TangentAt(f), 6);
        }
        Check.AlmostEqual(wire.StartPoint().Transformed(placement.Transform), moved.StartPoint(), 7);
        Check.AlmostEqual(P(1, 1, 1) + (wire.EndPoint() - P(1, 1, 1)) * 2.5, scaled.EndPoint(), 6);
    }

    [Fact]
    public void AReversedWireIsWalkedFromItsOtherEnd()
    {
        // The case decision 3418 settles, by its numbers: an L of 10 along x then 30 up y, reversed
        var reversed = (Wire)Of(L(P(0, 0), P(10, 0)), L(P(10, 0), P(10, 30))).Reversed();
        Check.AlmostEqual(P(10, 30), reversed.StartPoint(), 12);
        Check.AlmostEqual(P(0, 0), reversed.EndPoint(), 12);
        Check.AlmostEqual(P(10, 20), reversed.PositionAt(0.25), 12);
        Check.AlmostEqual(new Vector3D(0, -1, 0), reversed.TangentAt(0.25), 12);
        Check.AlmostEqual(P(5, 0), reversed.PositionAt(0.875), 12);
        Check.AlmostEqual(new Vector3D(-1, 0, 0), reversed.TangentAt(0.875), 12);
        Check.AlmostEqual(0.25, reversed.ParameterAtPoint(P(10, 20)), 9);
        // A reversed square starts where Edges() does and runs clockwise, as its edges do
        var square = (Wire)Of(L(P(0, 0), P(10, 0)), L(P(10, 0), P(10, 10)), L(P(10, 10), P(0, 10)), L(P(0, 10), P(0, 0))).Reversed();
        Check.AlmostEqual(square.Edges()[0].StartPoint(), square.StartPoint(), 12);
        var start = square.StartPoint();
        var next = square.PositionAt(0.25);
        var turn = (start - P(5, 5)).Cross(next - P(5, 5));
        Assert.True(turn.Z < 0, "a reversed anticlockwise square runs clockwise");
    }

    [Fact]
    public void AWireWithAReversedEdgeIsFramedAlongIt()
    {
        // A forward wire whose first edge is reversed: its Frenet placements ran against the wire there before 0.12
        var wire = Of(L(P(10, 0), P(0, 0)), L(P(10, 0), P(10, 30)));
        Assert.True(wire.IsForward);
        Assert.False(wire.Edges()[0].IsForward);
        Check.AlmostEqual(P(10, 30), wire.StartPoint(), 12);
        Check.AlmostEqual(new Vector3D(0, -1, 0), wire.PlacementAt(0.25).Frame.ZDirection.ToVector(), 9);
        Check.AlmostEqual(new Vector3D(0, -1, 0), wire.TangentAt(0.25), 9);
    }

    [Fact]
    public void AnOffsetToOneSideOfAReversedWireIsToThatSideAsItRuns()
    {
        // Left is to the left as the curve runs, for a reversed wire as for a reversed edge
        var wire = Of(L(P(0, 0), P(10, 0)), L(P(10, 0), P(10, 10)));
        var reversed = (Wire)wire.Reversed();
        var leftOfReversed = reversed.Offset2D(1, side: Side.Left);
        var rightOfForward = wire.Offset2D(1, side: Side.Right);
        Check.AlmostEqual(rightOfForward.Length, leftOfReversed.Length, 6);
        var centre = rightOfForward.Center(CenterOf.Mass)!.Value;
        Check.AlmostEqual(centre, leftOfReversed.Center(CenterOf.Mass)!.Value, 6);
        // The right of a forward L (along +x then +y) lies below and beyond it
        Assert.True(centre.Y < 5 && centre.X > 5);
    }

    [Fact]
    public void ADegenerateEdgeAtAnEndIsPassedOver()
    {
        // A cone face's outer wire starts with the apex's degenerate edge: 0 and 1 gave NaN, and a placement there threw. (Its
        // length measures 0 here on Windows and Linux, and a last digit off it on macOS)
        const double none = 1e-12;
        var face = new Cone(5, 0, 10).Faces().Single(f => f.OuterWire().Value.Edges().Any(e => e.Length <= none));
        var made = face.OuterWire().Value;
        foreach (var wire in new[] { made, (Wire)made.Reversed() })
        {
            var edges = wire.Edges().Where(e => e.Length > none).ToList();
            Check.AlmostEqual(wire.StartPoint(), wire.PositionAt(0), 9);
            Check.AlmostEqual(wire.EndPoint(), wire.PositionAt(1), 9);
            Check.AlmostEqual(edges[0].TangentAt(0), wire.TangentAt(0), 9);
            Check.AlmostEqual(edges[^1].TangentAt(1), wire.TangentAt(1), 9);
            foreach (var f in new[] { 0.0, 1.0 })
                Check.AlmostEqual(wire.TangentAt(f), wire.PlacementAt(f).Frame.ZDirection.ToVector(), 7);
            Assert.Equal(3, wire.DistributePlacements(3).Count);
        }
    }

    // Decision 3729: a cone's apex edge measured 1e-15 long, not 0, for one cone in six, Cone(1, 0, 1) among them, and the wire
    // then started or ended with that edge's direction, across the cone's side, instead of along it
    [Fact]
    public void AConesOutlineStartsAndEndsAlongItsSideWhateverItsSize()
    {
        var random = new Random(1);
        int tried = 0, measured = 0;
        for (int k = 0; k < 300; k++)
        {
            double radius = k < 100 ? 1 + k % 10 : 0.1 + 50 * random.NextDouble(), height = k < 100 ? 1 + k / 10 : 0.1 + 50 * random.NextDouble();
            foreach (var cone in new[] { new Cone(radius, 0, height), new Cone(0, radius, height) })
            {
                var outline = cone.Faces().Where(GeometryKind.Cone).Single().OuterWire().Value;
                tried++;
                measured += outline.Edges().Count(e => e.IsDegenerate && e.Length > 0);
                foreach (var wire in new[] { outline, (Wire)outline.Reversed() })
                {
                    var edges = wire.Edges().Where(e => !e.IsDegenerate).ToList();
                    Assert.Equal(3, edges.Count);
                    Check.AlmostEqual(edges[0].TangentAt(0), wire.TangentAt(0), 9);
                    Check.AlmostEqual(edges[^1].TangentAt(1), wire.TangentAt(1), 9);
                    Check.AlmostEqual(edges[0].PositionAt(0), wire.PositionAt(0), 9);
                    Check.AlmostEqual(edges[^1].PositionAt(1), wire.PositionAt(1), 9);
                }
            }
        }
        Assert.Equal(600, tried);
        Assert.True(measured > 0, "no apex edge measures off 0, so this tests nothing");
    }

    [Fact]
    public void AReversedEdgeWalkedByDeflectionRunsFromItsStart()
    {
        // Before 0.12 a reversed edge's points and frames by deflection ran from its end (decision 3418)
        var arc = Arc(P(1, 2), 3, 30, 200);
        foreach (var edge in new[] { arc, arc.Reversed() })
        {
            var points = edge.Positions(0.05);
            Check.AlmostEqual(edge.StartPoint(), points[0], 9);
            Check.AlmostEqual(edge.EndPoint(), points[^1], 9);
            var placements = edge.Placements(0.05);
            Check.AlmostEqual(edge.StartPoint(), placements[0].Origin, 9);
            Check.AlmostEqual(edge.TangentAt(0), placements[0].Frame.ZDirection.ToVector(), 7);
            Check.AlmostEqual(edge.EndPoint(), placements[^1].Origin, 9);
            Check.AlmostEqual(edge.TangentAt(1), placements[^1].Frame.ZDirection.ToVector(), 7);
        }
    }

    [Fact]
    public void ATrimFromAClosedWiresStartIsTheFirstPiece()
    {
        // A forward wire of one reversed ellipse: its start's parameter was 1.0000000003, so a trim by points from the start
        // gave the piece from 0.6 to the end
        var wire = Of(ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.XY, 4, 2))).Value.Reversed());
        Assert.True(wire.IsForward);
        Assert.Equal(0, wire.ParameterAtPoint(wire.StartPoint()));
        var trimmed = wire.Trim(wire.PositionAt(0), wire.PositionAt(0.6));
        Check.AlmostEqual(0.6 * wire.Length, trimmed.Length, 6);
        Check.AlmostEqual(wire.PositionAt(0.3), trimmed.PositionAt(0.5), 6);
    }
}
