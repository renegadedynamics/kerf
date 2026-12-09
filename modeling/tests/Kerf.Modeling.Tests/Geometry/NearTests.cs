using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

/// <summary>
/// <c>IsNear</c> is a distance and angle test with named defaults (decision 53001), not the five-place rounding it was; the
/// rounded comparers key sets (decision 53002).
/// </summary>
public class NearTests
{
    [Fact]
    public void The_defaults_are_named()
    {
        Assert.Equal(1e-5, Constants.NearTolerance);
        Assert.Equal(1e-5, Constants.NearAngularTolerance.Radians);
    }

    [Fact]
    public void Points_are_near_within_a_distance()
    {
        var a = new Point3D(0, 0, 0);
        Assert.False(a.IsNear(new Point3D(0.6e-5, 0.6e-5, 0.6e-5)));    // 1.04e-5 apart: the distance, not each component
        Assert.True(a.IsNear(new Point3D(0.5e-5, 0.5e-5, 0.5e-5)));     // 0.87e-5
        Assert.True(a.IsNear(new Point3D(1e-5, 0, 0)));
        Assert.False(a.IsNear(new Point3D(1.1e-5, 0, 0)));
        Assert.True(a.IsNear(new Point3D(0.5, 0, 0), 0.5));
        Assert.False(a.IsNear(new Point3D(0.5, 0, 1e-6), 0.5));
        Assert.True(a.IsNear(a, 0));
    }

    [Fact]
    public void Points_either_side_of_a_rounding_boundary_are_near()
    {
        // The old test rounded each component to five places: these two, 2e-10 apart, rounded apart
        var a = new Point3D(1.0000049999, 0, 0);
        var b = new Point3D(1.0000050001, 0, 0);
        Assert.True(a.IsNear(b));
        Assert.False(PointComparer.Rounded.Equals(a, b));
    }

    [Fact]
    public void Points_that_round_alike_but_lie_apart_arent_near()
    {
        // Each component 9.8e-6 apart, rounding to the same five places: 1.7e-5 apart in all
        var a = new Point3D(5.1e-6, 5.1e-6, 5.1e-6);
        var b = new Point3D(14.9e-6, 14.9e-6, 14.9e-6);
        Assert.True(PointComparer.Rounded.Equals(a, b));
        Assert.Equal(PointComparer.Rounded.GetHashCode(a), PointComparer.Rounded.GetHashCode(b));
        Assert.False(a.IsNear(b));
    }

    [Fact]
    public void Near_isnt_transitive_and_the_comparer_is()
    {
        var a = new Point3D(0, 0, 0);
        var b = new Point3D(0.8e-5, 0, 0);
        var c = new Point3D(1.6e-5, 0, 0);
        Assert.True(a.IsNear(b));
        Assert.True(b.IsNear(c));
        Assert.False(a.IsNear(c));
        // The comparer keys a set: it is an equality, its hash agreeing
        var set = new HashSet<Point3D>(PointComparer.Rounded) { a, b, c };
        Assert.Equal(set.Count, new[] { a, b, c }.Select(p => p.Rounded(5)).Distinct().Count());
    }

    [Fact]
    public void Vectors_are_near_by_their_difference()
    {
        Assert.True(new Vector3D(1, 2, 3).IsNear(new Vector3D(1, 2, 3 + 0.9e-5)));
        Assert.False(new Vector3D(1, 2, 3).IsNear(new Vector3D(1, 2, 3 + 1.1e-5)));
        Assert.True(new Vector3D(1, 2, 3).IsNear(new Vector3D(1, 2, 3.1), 0.2));
    }

    [Fact]
    public void Directions_are_near_within_an_angle()
    {
        var x = new Direction3D(1, 0, 0);
        Assert.True(x.IsNear(new Direction3D(1, Math.Tan(0.9e-5), 0)));
        Assert.False(x.IsNear(new Direction3D(1, Math.Tan(1.1e-5), 0)));
        Assert.True(x.IsNear(new Direction3D(1, Math.Tan(Math.PI / 180), 0), Angle.FromDegrees(1.001)));
        Assert.False(x.IsNear(new Direction3D(1, Math.Tan(Math.PI / 180), 0), Angle.FromDegrees(0.999)));
        // Opposite directions aren't near, at any tolerance short of a half turn
        Assert.False(x.IsNear(new Direction3D(-1, 0, 0), Angle.FromDegrees(179)));
        // A direction and its unit vector are near alike
        var turned = new Direction3D(1, Math.Tan(0.9e-5), 0);
        Assert.Equal(x.IsNear(turned), x.ToVector().IsNear(turned.ToVector()));
    }

    [Fact]
    public void A_negative_or_NaN_tolerance_is_refused()
    {
        var a = new Point3D(0, 0, 0);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => a.IsNear(a, -1e-9));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => a.IsNear(a, double.NaN));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new Vector3D(1, 0, 0).IsNear(new Vector3D(1, 0, 0), -1));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Direction3D.UnitX.IsNear(Direction3D.UnitX, Angle.FromDegrees(-1)));
        // Both of a pair are checked, though the first test already fails
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Axis3D.ZAxis.IsNear(Axis3D.XAxis, 1e-5, Angle.FromDegrees(-1)));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Frame3D.XY.IsNear(Frame3D.XZ, double.NaN));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Placement.Identity.IsNear(Placement.Translation(5, 0, 0), -1));
    }

    [Fact]
    public void Axes_compare_origin_and_direction()
    {
        var z = Axis3D.ZAxis;
        Assert.True(z.IsNear(Axis3D.Through(new Point3D(0.9e-5, 0, 0), new Vector3D(Math.Tan(0.9e-5), 0, 1))));
        Assert.False(z.IsNear(Axis3D.Through(new Point3D(1.1e-5, 0, 0), new Vector3D(0, 0, 1))));
        Assert.False(z.IsNear(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(Math.Tan(1.1e-5), 0, 1))));
        // The same line elsewhere along it, or reversed, isn't the same axis
        Assert.False(z.IsNear(Axis3D.Through(new Point3D(0, 0, 1), new Vector3D(0, 0, 1))));
        Assert.False(z.IsNear(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(0, 0, -1))));
        Assert.True(z.IsNear(Axis3D.Through(new Point3D(0.5, 0, 0), new Vector3D(Math.Tan(0.01), 0, 1)), 0.5, Angle.FromRadians(0.0101)));
    }

    [Fact]
    public void Frames_compare_origin_and_X_and_Z()
    {
        Assert.True(Frame3D.XY.IsNear(Frame3D.At(new Point3D(0, 0, 0.9e-5))));
        Assert.False(Frame3D.XY.IsNear(Frame3D.At(new Point3D(0, 0, 1.1e-5))));
        // The same plane turned about its normal: Z agrees, X doesn't
        var turned = Frame3D.XY.Rotated(Angle.Zero, Angle.Zero, Angle.FromDegrees(1));
        Assert.False(Frame3D.XY.IsNear(turned));
        Assert.True(Frame3D.XY.IsNear(turned, angularTolerance: Angle.FromDegrees(1.001)));
        Assert.True(Frame3D.XY.IsNear(Frame3D.XY.Rotated(Angle.Zero, Angle.Zero, Angle.FromRadians(0.9e-5))));
    }

    [Fact]
    public void Placements_compare_origin_and_turn()
    {
        var p = Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30));
        Assert.True(p.IsNear(Placement.At(new Point3D(1, 2, 3 + 0.9e-5), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30))));
        Assert.False(p.IsNear(Placement.At(new Point3D(1, 2, 3 + 1.1e-5), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30))));
        Assert.True(p.IsNear(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30) + Angle.FromRadians(0.9e-5))));
        Assert.False(p.IsNear(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30) + Angle.FromRadians(1.1e-5))));
        Assert.True(p.IsNear(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(31)), angularTolerance: Angle.FromDegrees(1.001)));
        // A point mirror has the identity's rotation part and a scale of -1: the rounded key, which reads the quaternion
        // alone, called the two near
        var mirror = Placement.FromTransform(new Transform3D().WithScaleFactor(-1));
        Assert.False(Placement.Identity.IsNear(mirror));
        Assert.True(mirror.IsNear(Placement.FromTransform(new Transform3D().WithScaleFactor(-1))));
    }

    [Fact]
    public void The_placement_comparer_is_the_rounded_one()
    {
        var a = Placement.Translation(1.0000049999, 0, 0);
        var b = Placement.Translation(1.0000050001, 0, 0);
        Assert.True(a.IsNear(b));
        Assert.False(PlacementComparer.Rounded.Equals(a, b));
        Assert.Equal(2, new HashSet<Placement>(PlacementComparer.Rounded) { a, b }.Count);
        var c = Placement.Translation(1 + 1e-9, 0, 0);
        Assert.True(PlacementComparer.Rounded.Equals(Placement.Translation(1, 0, 0), c));
        Assert.Equal(PlacementComparer.Rounded.GetHashCode(Placement.Translation(1, 0, 0)), PlacementComparer.Rounded.GetHashCode(c));
    }

    [Fact]
    public void Placements_compare_scale()
    {
        var doubled = Placement.FromTransform(Transform3D.Scale(new Point3D(0, 0, 0), 2));
        Assert.False(doubled.IsNear(Placement.Identity));
        Assert.True(doubled.IsNear(Placement.FromTransform(Transform3D.Scale(new Point3D(0, 0, 0), 2 + 0.9e-5))));
        Assert.False(doubled.IsNear(Placement.FromTransform(Transform3D.Scale(new Point3D(0, 0, 0), 2 + 1.1e-5))));
    }

    [Fact]
    public void The_placement_comparer_tells_a_mirror()
    {
        // A point mirror's quaternion is the identity's; the scale's sign tells them apart
        var mirror = Placement.FromTransform(Transform3D.Mirror(new Point3D(0, 0, 0)));
        Assert.False(PlacementComparer.Rounded.Equals(Placement.Identity, mirror));
        Assert.Equal(2, new HashSet<Placement>(PlacementComparer.Rounded) { Placement.Identity, mirror }.Count);
        Assert.True(PlacementComparer.Rounded.Equals(mirror, Placement.FromTransform(Transform3D.Mirror(new Point3D(0, 0, 0)))));
    }

    [Fact]
    public void The_kernels_IsNear_is_the_tolerance_form()
    {
        // One name, one body: the layer's IsNear(other) is the kernel's IsNear(other, tolerance) at the default
        Assert.True(new Point2D(0, 0).IsNear(new Point2D(0.5, 0), 0.5));
        Assert.False(new Point2D(0, 0).IsNear(new Point2D(0.5, 1e-6), 0.5));
        Assert.True(new Direction2D(1, 0).IsNear(new Direction2D(1, Math.Tan(0.01)), Angle.FromRadians(0.0101)));
        Assert.False(new Direction2D(1, 0).IsNear(new Direction2D(-1, 0), Angle.FromDegrees(179)));
        Assert.True(new Vector2D(1, 2).IsNear(new Vector2D(1, 2.1), 0.2));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new Point2D(0, 0).IsNear(new Point2D(0, 0), double.NaN));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new Direction2D(1, 0).IsNear(new Direction2D(1, 0), Angle.FromDegrees(-1)));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new Vector2D(1, 0).IsNear(new Vector2D(1, 0), -1));
        var p = new Point3D(1, 2, 3);
        var q = new Point3D(1, 2, 3 + 0.9e-5);
        Assert.Equal(p.IsNear(q, Constants.NearTolerance), p.IsNear(q));
    }
}
