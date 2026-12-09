using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// <c>ParallelTo(frame)</c>'s tolerance is an angle for every edge, and a separate distance says how nearly an edge must
/// lie in one plane (decision 53003). The ANG review's cases (F1): before, a line or circle tilted 1° wasn't selected at
/// 5°, and a spline wobbling 0.3 mm out of the plane was.
/// </summary>
public class ParallelToPlaneTests
{
    private static readonly double OneDegree = Math.PI / 180;

    private static Edge TiltedLine => Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(10, 0, 10 * Math.Tan(OneDegree)));

    private static Edge TiltedCircle => Edge.MakeCircle(3, Frame3D.XY.Rotated(Angle.FromDegrees(1), Angle.Zero, Angle.Zero));

    private static Edge WobblingSpline => Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(3, 1, 0.3), new Point3D(6, 0, 0), new Point3D(9, 1, 0)]);

    private static Edge FlatSpline => Edge.MakeSpline([new Point3D(0, 0, 2), new Point3D(3, 1, 2), new Point3D(6, 0, 2), new Point3D(9, 1, 2)]);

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
        var straight = Edge.MakeSpline([new Point3D(0, 0, 0), new Point3D(3, 0, 3 * Math.Tan(OneDegree)), new Point3D(10, 0, 10 * Math.Tan(OneDegree))]);
        Assert.Equal(1, Count(straight, Angle.FromDegrees(5)));
        Assert.Equal(0, Count(straight, Angle.FromDegrees(0.5)));
    }

    [Fact]
    public void A_wire_is_parallel_when_each_edge_is()
    {
        var wire = Wire.Make([TiltedLine, Edge.MakeLine(TiltedLine.PositionAt(1), new Point3D(10, 5, 10 * Math.Tan(OneDegree)))]);
        Assert.Single(new ShapeList<Wire>([wire]).ParallelTo(Frame3D.XY, Angle.FromDegrees(5)));
        Assert.Empty(new ShapeList<Wire>([wire]).ParallelTo(Frame3D.XY, Angle.FromDegrees(0.5)));
    }

    [Fact]
    public void A_negative_planar_tolerance_is_refused()
    {
        Assert.Throws<ArgumentOutOfRangeException>(() => Count(FlatSpline, planarTolerance: -1));
        Assert.Throws<ArgumentOutOfRangeException>(() => new ShapeList<Edge>([FlatSpline]).NotParallelTo(Frame3D.XY, planarTolerance: double.NaN));
    }

    [Fact]
    public void The_step_carries_and_writes_its_planar_tolerance()
    {
        var step = new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(20), 0.5);
        Assert.Equal("ParallelTo(Frame3D.XY, tolerance: Angle.FromDegrees(20), planarTolerance: 0.5)", step.ToString());
        Assert.Equal("NotParallelTo(Frame3D.XY, planarTolerance: 0.001)", new Selector.NotParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5), 0.001).ToString());
        // Text without one, as written before, is the default
        Assert.Equal("ParallelTo(Frame3D.XY, tolerance: Angle.FromDegrees(5))", new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(5)).ToString());
        Assert.Equal(new Selector.ParallelToPlane(Frame3D.XY), new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5), Constants.Tolerance));
        Assert.NotEqual(new Selector.ParallelToPlane(Frame3D.XY), new Selector.ParallelToPlane(Frame3D.XY, Angle.FromDegrees(1e-5), 0.5));
        Assert.Single(new Selector(ShapeKind.Edge, [step]).Apply(WobblingSpline).Value);
    }
}
