// Ported from build123d tests/test_direct_api/test_vector.py. Cases that need topology (Vertex, Solid)
// follow with the topology port.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class VectorTests
{
    [Fact]
    public void Constructors()
    {
        // A position and an offset convert to each other through the origin
        var gpVec = new Vector3D(1, 2, 3);
        var gpPnt = new Point3D(1, 2, 3);
        Point3D[] full = [new(1, 2, 3), gpVec.ToPoint(), gpPnt];
        foreach (var v in full)
            Check.AlmostEqual(new Point3D(1, 2, 3), v, 4);

        Check.AlmostEqual(new Point3D(0, 0, 0), new Point3D(), 4);
        Check.AlmostEqual(gpVec, gpPnt.ToVector(), 4);
        Check.AlmostEqual(new Vector3D(1, 0, 0), new Direction3D(5, 0, 0), 4);
        Check.AlmostEqual(new Vector3D(2, 0, 0), new Direction3D(1, 0, 0) * 2, 4);
    }

    [Fact]
    public void Rotate()
    {
        var x = new Vector3D(1, 0, 1).Rotated(Axis3D.XAxis, Angle.FromDegrees(45));
        var y = new Vector3D(1, 2, 1).Rotated(Axis3D.YAxis, Angle.FromDegrees(45));
        var z = new Vector3D(-1, -1, 3).Rotated(Axis3D.ZAxis, Angle.FromDegrees(45));
        Check.AlmostEqual(new Vector3D(1, -Math.Sqrt(2) / 2, Math.Sqrt(2) / 2), x, 7);
        Check.AlmostEqual(new Vector3D(Math.Sqrt(2), 2, 0), y, 7);
        Check.AlmostEqual(new Vector3D(0, -Math.Sqrt(2), 3), z, 7);
    }

    [Fact]
    public void SignedAngle()
    {
        double a = Math.PI / 3;
        var v1 = new Vector3D(1, 0, 0);
        var v2 = new Vector3D(Math.Cos(a), -Math.Sin(a), 0);
        Check.AlmostEqual(a * 180 / Math.PI, v1.SignedAngleTo(v2, new Vector3D(0, 0, -1)).Degrees);
        Check.AlmostEqual(-a * 180 / Math.PI, v1.SignedAngleTo(v2, new Vector3D(0, 0, 1)).Degrees);
    }

    [Fact]
    public void Center()
    {
        var v = new Point3D(1, 1, 1);
        Check.AlmostEqual(v, v);
    }

    [Fact]
    public void Dot() => Assert.Equal(2.0, new Vector3D(2, 2, 2).Dot(new Vector3D(1, -1, 1)));

    [Fact]
    public void Add() => Check.AlmostEqual(new Point3D(1, 2, 3), new Point3D(1, 2, 0) + new Vector3D(0, 0, 3), 3);

    [Fact]
    public void Operators()
    {
        Check.Near(new Point3D(3, 3, 3), new Point3D(1, 1, 1) + new Vector3D(2, 2, 2));
        Check.Near(new Vector3D(-2, 0, 2), new Point3D(1, 2, 3) - new Point3D(3, 2, 1));
        Check.Near(new Vector3D(2, 4, 6), new Vector3D(1, 2, 3) * 2);
        Check.Near(new Vector3D(3, 6, 9), 3 * new Vector3D(1, 2, 3));
        Check.Near(new Vector3D(1, 2, 3), new Vector3D(2, 4, 6) / 2);
        Check.Near(new Vector3D(-1, -1, -1), -new Vector3D(1, 1, 1));
        Assert.Equal(0, new Vector3D(0, 0, 0).Magnitude);
        Assert.Equal(1, new Vector3D(1, 0, 0).Magnitude);
        Assert.Equal(Math.Pow(1 + 4 + 9, 0.5), new Vector3D(1, 2, 3).Magnitude);
    }

    [Fact]
    public void Equality()
    {
        // The layer's tolerance has a name (Constants.NearTolerance, 1e-5); the kernel's equality is exact
        var a = new Point3D(1, 2, 3);
        Assert.True(a.IsNear(new Point3D(1, 2, 3)));
        Assert.True(a.IsNear(new Point3D(1, 2, 3.000001)));
        Assert.NotEqual(a, new Point3D(1, 2, 3.000001));
        Assert.False(a.IsNear(new Point3D(3, 2, 1)));
        Assert.False(a.Equals(new object()));
        Assert.True(new Vector3D(1, 2, 3).IsNear(new Vector3D(1, 2, 3.000001)));
        Assert.True(new Direction3D(1, 0, 0).IsNear(new Direction3D(1, 1e-7, 0)));
    }

    [Fact]
    public void EqualVectorsHashAlike()
    {
        // The rounded comparer's equality and hashing agree, so sets work; IsNear is the distance, 1e-5 by default
        var a = new Point3D(1, 2, 3);
        for (int i = 1; i < 8; i++)
        {
            var v = new Point3D(a.X + 1.0 / Math.Pow(10, i), a.Y, a.Z);
            bool same = PointComparer.Rounded.Equals(a, v);
            Assert.Equal(same ? 1 : 2, new HashSet<Point3D>(PointComparer.Rounded) { a, v }.Count);
            if (i != 5)   // 1 + 1e-5 is a hair more than 1e-5 from 1
                Assert.Equal(i > 5, v.IsNear(a));
        }
    }

    [Fact]
    public void DistanceToPlanes()
    {
        var v = new Point3D(1, 2, 3);
        Check.AlmostEqual(1, v.SignedDistanceTo(Frame3D.YZ));
        Check.AlmostEqual(2, v.SignedDistanceTo(Frame3D.ZX));
        Check.AlmostEqual(3, v.SignedDistanceTo(Frame3D.XY));
        Check.AlmostEqual(-1, v.SignedDistanceTo(Frame3D.ZY));
        Check.AlmostEqual(-2, v.SignedDistanceTo(Frame3D.XZ));
        Check.AlmostEqual(-3, v.SignedDistanceTo(Frame3D.YX));

        Check.AlmostEqual(1, v.DistanceTo(Frame3D.YZ));
        Check.AlmostEqual(2, v.DistanceTo(Frame3D.ZX));
        Check.AlmostEqual(3, v.DistanceTo(Frame3D.XY));
        Check.AlmostEqual(1, v.DistanceTo(Frame3D.ZY));
        Check.AlmostEqual(2, v.DistanceTo(Frame3D.XZ));
        Check.AlmostEqual(3, v.DistanceTo(Frame3D.YX));
    }

    [Fact]
    public void Project()
    {
        const int places = 9;
        var point = new Point3D(10, 11, 12).ProjectToPlane(Frame3D.At(new Point3D(5, 7, 9), new Vector3D(1, 0, 0), new Vector3D(1, 2, 3)));
        Check.AlmostEqual(new Point3D(59.0 / 7, 55.0 / 7, 51.0 / 7), point, places);

        var vec = new Vector3D(10, 10, 10);
        var line = new Vector3D(3, 4, 5);
        double angle = vec.AngleTo(line).Degrees * Math.PI / 180;
        var projection = vec.ProjectToLine(line);
        Check.AlmostEqual(line.Normalized(), projection.Normalized(), places);
        Check.AlmostEqual(vec.Magnitude * Math.Cos(angle), projection.Magnitude, places);
    }

    [Fact]
    public void Formatting()
    {
        Assert.Equal("(1.000, 2.000, 3.000)", new Point3D(1, 2, 3).Describe("F3"));
        Assert.Equal("(1, 2, 3)", new Point3D(1, 2, 3).Describe("G3"));
        Assert.Equal("(1, 2, 3)", new Point3D(1, 2, 3).Describe(null));
        Assert.Equal("Point: (X=1, Y=2, Z=3)", new Point3D(1, 2, 3).Describe());
        Assert.Equal("Vector: (X=10, Y=-23.65, Z=0)",
                     new Vector3D(9.99999999999999, -23.649999999999995, -7.37188088351e-15).Describe());
    }

    [Fact]
    public void Deconstruct()
    {
        var (x, y, z) = new Point3D(1, 2, 3);
        Assert.Equal(6, x + y + z);
    }

    [Fact]
    public void Reverse() => Check.AlmostEqual(new Vector3D(-1, -2, -3), new Vector3D(1, 2, 3).Reversed(), 7);

    [Fact]
    public void Sum()
    {
        Vector3D[] vectors = [new(1, 2, 3), new(4, 5, 6), new(7, 8, 9)];
        Check.AlmostEqual(new Vector3D(12, 15, 18), vectors.Aggregate((a, b) => a + b), 5);
    }

    [Fact]
    public void Hash()
    {
        Point3D[] vectors = [new(1, 2, 3), new(4, 5, 6), new(7, 8, 9), new(1, 2, 3)];
        Assert.Equal(3, vectors.ToHashSet(PointComparer.Rounded).Count);
    }

    [Fact]
    public void Transform()
    {
        var a = new Vector3D(1, 2, 3);
        var pxy = Frame3D.XY;
        var pxyO1 = Frame3D.XY.Offset(1);
        // A vector is turned, not moved (unit R1, as the kernel's Vector3D.Transformed): a plane's offset changes nothing
        Check.Near(a, a.Transformed(pxy.ForwardTransform));
        Check.Near(a, a.Transformed(pxyO1.ForwardTransform));
        Check.Near(a, a.Transformed(pxyO1.ReverseTransform));
        Check.Near(a, a.Transformed(new GeneralTransform3D(Transform3D.Translation(new Vector3D(10, 0, 0)))));
        // the kernel's own, on the same move
        Check.Near(a, a.Transformed(Transform3D.Translation(new Vector3D(10, 0, 0))));

        // Matrices that aren't similarities apply too, without their translation
        var stretch = GeneralTransform3D.FromValues(new double[,] { { 2, 0, 0, 1 }, { 0, 1, 0, 0 }, { 0, 0, 1, 0 } });
        Check.AlmostEqual(new Vector3D(2, 2, 3), a.Transformed(stretch), 7);
    }

    [Fact]
    public void Intersect()
    {
        var v1 = new Point3D(1, 2, 3);
        Check.AlmostEqual(new Point3D(1, 2, 3), (v1.Intersect(new Point3D(1, 2, 3)))!.Value, 5);
        Assert.Null(v1.Intersect(new Point3D(0, 0, 0)));

        Check.AlmostEqual(new Point3D(1, 2, 3), (v1.Intersect(Placement.At(new Point3D(1, 2, 3))))!.Value, 5);
        Assert.Null(v1.Intersect(Placement.Identity));

        Check.AlmostEqual(new Point3D(1, 2, 3), (v1.Intersect(Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(1, 0, 0))))!.Value, 5);
        Assert.Null(v1.Intersect(Axis3D.XAxis));

        Check.AlmostEqual(new Point3D(1, 2, 3), (v1.Intersect(Frame3D.At(new Point3D(1, 2, 3))))!.Value, 5);
        Assert.Null(v1.Intersect(Frame3D.XY));
    }

    [Fact]
    public void NormalizingZeroThrows() =>
        Assert.Throws<InvalidOperationException>(() => new Vector3D().Normalized());
}
