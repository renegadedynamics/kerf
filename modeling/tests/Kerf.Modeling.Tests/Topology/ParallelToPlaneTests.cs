using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// <c>ParallelTo(frame)</c>'s tolerance is an angle for every edge, and a separate distance says how nearly an edge must
/// lie in one plane (decision 3100). The ANG review's cases (F1): before, a line or circle tilted 1° wasn't selected at
/// 5°, and a spline wobbling 0.3 mm out of the plane was.
/// </summary>
public class ParallelToPlaneTests
{
    private static readonly double OneDegree = Math.PI / 180;

    private static Edge TiltedLine => global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 10 * Math.Tan(OneDegree))).Value;

    private static Edge TiltedCircle => global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY.Rotated(Angle.FromDegrees(1), Angle.Zero, Angle.Zero), 3)).Value;

    private static Edge WobblingSpline => new Spline([new Point3D(0, 0, 0), new Point3D(3, 1, 0.3), new Point3D(6, 0, 0), new Point3D(9, 1, 0)]).Edge;

    private static Edge FlatSpline => new Spline([new Point3D(0, 0, 2), new Point3D(3, 1, 2), new Point3D(6, 0, 2), new Point3D(9, 1, 2)]).Edge;

    private static int Count(Edge edge, Angle? tolerance = null, double planarTolerance = Constants.Tolerance) =>
        new ShapeList<Edge>([edge]).ParallelTo(Frame3D.XY, tolerance, planarTolerance).Count;

    [Fact]
    public void A_line_tilted_one_degree_is_parallel_at_five_and_not_at_half_a_degree()
    {
        Assert.Equal(1, Count(TiltedLine, Angle.FromDegrees(5)));
        Assert.Equal(0, Count(TiltedLine, Angle.FromDegrees(0.5)));
        Assert.Equal(0, Count(TiltedLine));
        // As ParallelTo(axis) judges it against the X axis
        Assert.Single(new ShapeList<Edge>([TiltedLine]).ParallelTo(Axis3D.XAxis, Angle.FromDegrees(5)));
    }

    [Fact]
    public void A_circle_tilted_one_degree_is_parallel_at_five_and_not_at_half_a_degree()
    {
        Assert.Equal(1, Count(TiltedCircle, Angle.FromDegrees(5)));
        Assert.Equal(1, Count(TiltedCircle, Angle.FromDegrees(1.001)));
        Assert.Equal(0, Count(TiltedCircle, Angle.FromDegrees(0.999)));
        Assert.Equal(0, Count(TiltedCircle));
    }

    [Fact]
    public void A_spline_wobbling_out_of_the_plane_isnt_parallel_at_any_angle()
    {
        Assert.Equal(0, Count(WobblingSpline, Angle.FromDegrees(5)));
        Assert.Equal(0, Count(WobblingSpline, Angle.FromDegrees(20)));
        Assert.Equal(0, Count(WobblingSpline, Angle.FromDegrees(89)));
        Assert.Equal(0, Count(WobblingSpline));
        // A distance that takes in its wobble finds it a plane: whether parallel then rests on that plane's tilt
        Assert.Equal(1, Count(WobblingSpline, Angle.FromDegrees(20), planarTolerance: 0.5));
    }

    [Fact]
    public void A_spline_in_a_plane_parallel_to_the_frame_is_parallel_by_default()
    {
        Assert.Equal(1, Count(FlatSpline));
        Assert.Equal(1, Count(FlatSpline.Rotated(Axis3D.XAxis, Angle.FromDegrees(1)), Angle.FromDegrees(1.001)));
        Assert.Equal(0, Count(FlatSpline.Rotated(Axis3D.XAxis, Angle.FromDegrees(1)), Angle.FromDegrees(0.999)));
    }

    [Fact]
    public void A_straight_spline_is_judged_by_its_direction()
    {
        var straight = new Spline([new Point3D(0, 0, 0), new Point3D(3, 0, 3 * Math.Tan(OneDegree)), new Point3D(10, 0, 10 * Math.Tan(OneDegree))]).Edge;
        Assert.Equal(1, Count(straight, Angle.FromDegrees(5)));
        Assert.Equal(0, Count(straight, Angle.FromDegrees(0.5)));
    }

    [Fact]
    public void A_wire_is_parallel_when_each_edge_is()
    {
        var wire = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([TiltedLine, global::Kerf.Construction.ShapeFactory.Line(TiltedLine.PositionAt(1), new Point3D(10, 5, 10 * Math.Tan(OneDegree))).Value]).Value;
        Assert.Single(new ShapeList<Wire>([wire]).ParallelTo(Frame3D.XY, Angle.FromDegrees(5)));
        Assert.Empty(new ShapeList<Wire>([wire]).ParallelTo(Frame3D.XY, Angle.FromDegrees(0.5)));
    }

    [Fact]
    public void A_negative_planar_tolerance_is_refused()
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Count(FlatSpline, planarTolerance: -1));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ShapeList<Edge>([FlatSpline]).NotParallelTo(Frame3D.XY, planarTolerance: double.NaN));
    }

    [Fact]
    public void The_step_carries_and_writes_its_planar_tolerance()
    {
        var step = new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(20), 0.5);
        Assert.Equal("ParallelTo(Frame3D.XY, tolerance: Angle.FromDegrees(20), planarTolerance: 0.5)", step.ToString());
        Assert.Equal("NotParallelTo(Frame3D.XY, planarTolerance: 0.001)", new Selector.NotParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5), 0.001).ToString());
        // Text without one, as written before, is the default
        Assert.Equal("ParallelTo(Frame3D.XY, tolerance: Angle.FromDegrees(5))", new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(5)).ToString());
        // The default distance is the query rule's (null), no longer a fixed 1e-6: a step given 1e-6 is a different step,
        // the same only on parts under 1 m (the tolerance policy)
        Assert.Equal(new Selector.ParallelToPlane(Frame3D.XY), new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5)));
        Assert.Null(new Selector.ParallelToPlane(Frame3D.XY).PlanarTolerance);
        Assert.NotEqual(new Selector.ParallelToPlane(Frame3D.XY), new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5), Constants.Tolerance));
        Assert.NotEqual(new Selector.ParallelToPlane(Frame3D.XY), new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5), 0.5));
        Assert.Single(new Selector(ShapeKind.Edge, [step]).Apply(WobblingSpline).Value);
    }

    // A spline from (0,0,0) to (9,1,0) with its second point lifted out of XY
    private static Edge Lifted(double z) => new Spline([new Point3D(0, 0, 0), new Point3D(3, 1, z), new Point3D(6, 0, 0), new Point3D(9, 1, 0)]).Edge;

    [Theory]
    [InlineData(5e-7, 1e-6, 1)]     // within the default distance of XY itself
    [InlineData(9e-7, 1e-6, 0)]     // a spline is judged by its poles, which stand further out than the curve passes
    [InlineData(9e-7, 2e-6, 1)]
    [InlineData(5e-7, 1e-3, 1)]
    [InlineData(1e-4, 1e-6, 0)]     // out of the plane by more than the distance
    [InlineData(1e-4, 1e-3, 1)]     // a looser distance takes it in at the default angle
    public void The_planar_tolerance_takes_in_a_lift(double lift, double planarTolerance, int expected)
    {
        Assert.Equal(expected, Count(Lifted(lift), planarTolerance: planarTolerance));
        // The same against a frame turned off XY, the lifted spline turned with it
        var frame = Frame3D.At(new Point3D(4, -2, 7), new Vector3D(1, 2, -1), new Vector3D(0.3, -0.5, 0.8));
        var placed = (Edge)(Placement.FromFrame(frame) * (Shape)Lifted(lift));
        Assert.Equal(expected, new ShapeList<Edge>([placed]).ParallelTo(frame, planarTolerance: planarTolerance).Count);
    }

    [Theory]
    [InlineData(100, 1e-3)]
    [InlineData(1000, 0.01)]
    [InlineData(1000, 1e-4)]
    [InlineData(1, 1)]
    public void A_short_arc_in_a_tilted_plane_is_parallel_to_it(double radius, double length)
    {
        var frame = Frame3D.At(new Point3D(13, -7, 2), new Vector3D(1, 2, -1), new Vector3D(0.3, -0.5, 0.8));
        var arc = global::Kerf.Construction.ShapeFactory.FromCurve(TrimmedCurve3D.Arc(new Circle3D(frame, radius), Angle.FromDegrees(0), Angle.FromDegrees(Angle.FromRadians(length / radius).Degrees)).Value).Value;
        Assert.Single(new ShapeList<Edge>([arc]).ParallelTo(frame));
        var off = frame.Rotated(Angle.FromDegrees(0.01), Angle.Zero, Angle.Zero);
        Assert.Empty(new ShapeList<Edge>([arc]).ParallelTo(off));
        Assert.Single(new ShapeList<Edge>([arc]).ParallelTo(off, Angle.FromDegrees(0.011)));
    }

    [Fact]
    public void A_negative_angle_is_refused()
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => Count(FlatSpline, Angle.FromDegrees(-1)));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ShapeList<Edge>([TiltedLine]).ParallelTo(Axis3D.XAxis, Angle.FromDegrees(-1)));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ShapeList<Edge>([TiltedLine]).NotParallelTo(Axis3D.XAxis, Angle.FromDegrees(-1)));
    }

    [Fact]
    public void A_step_that_cant_measure_a_shape_fails_without_throwing()
    {
        // Each shape is tried alone, with the list's origin, to name those the step can't measure: without it a
        // convexity step threw that the list wasn't selected from a shape
        var box = new Box(10, 10, 10);
        var filleted = Operations.Fillet(box, box.Edges(), 1).Value;
        foreach (var convexity in Enum.GetValues<Convexity>())
        {
            var result = new Selector(ShapeKind.Vertex, [new Selector.OfConvexity(convexity)]).Apply(filleted.Shape);
            Assert.True(result.IsSuccess || result.Error!.Code == ModelingDiagnostics.SelectorNotApplicable, result.Error?.ToString());
        }
    }
}
