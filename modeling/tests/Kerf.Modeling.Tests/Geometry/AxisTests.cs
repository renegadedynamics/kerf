// Ported from build123d tests/test_direct_api/test_axis.py. Cases that need topology (Edge, Vertex)
// follow with the topology port.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class AxisTests
{
    [Fact]
    public void Constructors()
    {
        Axis3D axis = Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 0, 1));
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), axis.Direction, 5);

        axis = Axis3D.FromPoints(new Point3D(1, 2, 3), new Point3D(1, 2, 4));
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), axis.Direction, 5);

        axis = Axis3D.FromPoints(new Point3D(1, 2, 3), new Point3D(2, 3, 3));
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin, 5);
        Check.AlmostEqual(new Vector3D(1, 1, 0).Normalized(), axis.Direction, 5);

        Assert.Throws<ArgumentException>(() => Axis3D.FromPoints(new Point3D(1, 2, 3), new Point3D(1, 2, 3)));
    }

    [Fact]
    public void FromOcct()
    {
        var p = new Point3D(1, 1, 1);
        var d = new Direction3D(0, 1, 0);
        var occt = new Axis3D(p, d);
        Axis3D axis = occt;
        Check.AlmostEqual(new Point3D(1, 1, 1), axis.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 1, 0), axis.Direction, 5);
    }

    [Fact]
    public void ToLocation()
    {
        Placement location = Placement.FromFrame(Frame3D.At(Axis3D.XAxis.Origin, zDirection: Axis3D.XAxis.Direction));
        Check.AlmostEqual(new Point3D(0, 0, 0), location.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 90, 180), location.Orientation, 5);
    }

    [Fact]
    public void Located()
    {
        Axis3D yAxis = Axis3D.ZAxis.Located(Placement.At(new Point3D(0, 0, 1), Angle.FromDegrees((new Vector3D(-90, 0, 0)).X), Angle.FromDegrees((new Vector3D(-90, 0, 0)).Y), Angle.FromDegrees((new Vector3D(-90, 0, 0)).Z)));
        Check.AlmostEqual(new Point3D(0, 0, 1), yAxis.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 1, 0), yAxis.Direction, 5);
    }

    [Fact]
    public void FromLocation()
    {
        Axis3D axis = Axis3D.ZAxis.Located(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(-90, 0, 0)).X), Angle.FromDegrees((new Vector3D(-90, 0, 0)).Y), Angle.FromDegrees((new Vector3D(-90, 0, 0)).Z)));
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin, 6);
        Check.AlmostEqual(new Vector3D(0, 1, 0), axis.Direction, 6);
    }

    [Fact]
    public void IsCoaxial()
    {
        Assert.True(Axis3D.XAxis.IsCoaxial(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 0, 0)), Constants.AngularTolerance, 1e-5));
        Assert.False(Axis3D.XAxis.IsCoaxial(Axis3D.Through(new Point3D(0, 0, 1), new Vector3D(1, 0, 0)), Constants.AngularTolerance, 1e-5));
        Assert.False(Axis3D.XAxis.IsCoaxial(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(0, 1, 0)), Constants.AngularTolerance, 1e-5));
    }

    [Fact]
    public void IsNormal()
    {
        Assert.True(Axis3D.XAxis.IsNormal(Axis3D.YAxis, Constants.AngularTolerance));
        Assert.False(Axis3D.XAxis.IsNormal(Axis3D.XAxis, Constants.AngularTolerance));
    }

    [Fact]
    public void IsOpposite()
    {
        Assert.True(Axis3D.XAxis.IsOpposite(Axis3D.Through(new Point3D(1, 1, 1), new Vector3D(-1, 0, 0)), Constants.AngularTolerance));
        Assert.False(Axis3D.XAxis.IsOpposite(Axis3D.XAxis, Constants.AngularTolerance));
    }

    [Fact]
    public void IsParallel()
    {
        Assert.True(Axis3D.XAxis.IsParallel(Axis3D.Through(new Point3D(1, 1, 1), new Vector3D(1, 0, 0)), Constants.AngularTolerance));
        Assert.False(Axis3D.XAxis.IsParallel(Axis3D.YAxis, Constants.AngularTolerance));
    }

    [Fact]
    public void IsSkew()
    {
        Assert.True(Axis3D.XAxis.IsSkew(Axis3D.Through(new Point3D(0, 1, 1), new Vector3D(0, 0, 1)), Angle.FromDegrees(1e-5), 1e-5));          // skew
        Assert.False(Axis3D.XAxis.IsSkew(Axis3D.YAxis, Angle.FromDegrees(1e-5), 1e-5));                               // perpendicular, intersecting
        Assert.False(Axis3D.XAxis.IsSkew(Axis3D.XAxis, Angle.FromDegrees(1e-5), 1e-5));                               // coincident
        Assert.True(Axis3D.XAxis.IsSkew(Axis3D.Through(new Point3D(0, 1, 0), new Vector3D(1, 0, 0)), Angle.FromDegrees(1e-5), 1e-5));          // parallel but distinct
        Assert.True(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 0)).IsSkew(Axis3D.Through(new Point3D(0, 1, 0), new Vector3D(1, 1, 0)), Angle.FromDegrees(1e-5), 1e-5));   // coplanar, not meeting
    }

    [Fact]
    public void AngleBetween()
    {
        Check.AlmostEqual(90, Axis3D.XAxis.AngleTo(Axis3D.YAxis).Degrees, 5);
        Check.AlmostEqual(180, Axis3D.XAxis.AngleTo(Axis3D.Through(new Point3D(1, 1, 1), new Vector3D(-1, 0, 0))).Degrees, 5);
    }

    [Fact]
    public void Reverse()
    {
        Check.AlmostEqual(new Vector3D(-1, 0, 0), Axis3D.XAxis.Reversed().Direction, 5);
        Check.AlmostEqual(new Vector3D(-1, 0, 0), (Axis3D.XAxis.Reversed()).Direction, 5);
    }

    [Fact]
    public void Intersect()
    {
        Check.AlmostEqual(new Point3D(1, 0, 0), Assert.IsType<Point3D>(Axis3D.XAxis.Intersect(Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(0, 1, 0)))), 5);
        Assert.Equal(Axis3D.XAxis, Axis3D.XAxis.Intersect(Axis3D.Through(new Point3D(1, 0, 0), new Vector3D(1, 0, 0))));
        Assert.Null(Axis3D.XAxis.Intersect(Axis3D.Through(new Point3D(0, 1, 1), new Vector3D(0, 0, 1))));   // skew

        Check.AlmostEqual(new Point3D(1, 2, 0), Assert.IsType<Point3D>((Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 0, 1))).Intersect(Frame3D.XY)), 5);

        var point = (Axis3D.Through(new Point3D(0, 0, 1), new Vector3D(1, 1, 1))).Intersect(new Point3D(0.5, 0.5, 1.5));
        Check.AlmostEqual(new Point3D(0.5, 0.5, 1.5), Assert.IsType<Point3D>(point), 5);
        Assert.Null(Axis3D.YAxis.Intersect(new Point3D(2, 0, 0)));
    }

    [Fact]
    public void IntersectLocation()
    {
        // A location on the axis pointing along it, at the end of the line (0,0,1)-(0,0,2)
        Placement onAxis = Placement.At(new Point3D(0, 0, 2));
        Placement location = Assert.IsType<Placement>(Axis3D.ZAxis.Intersect(onAxis));
        Check.AlmostEqual(onAxis.Origin, location.Origin, 5);
        Check.AlmostEqual(onAxis.Orientation, location.Orientation, 5);

        // On the axis but pointing elsewhere: just the position
        Assert.IsType<Point3D>(Axis3D.ZAxis.Intersect(Placement.At(new Point3D(0, 0, 1), Angle.FromDegrees((new Vector3D(0, 90, 0)).X), Angle.FromDegrees((new Vector3D(0, 90, 0)).Y), Angle.FromDegrees((new Vector3D(0, 90, 0)).Z))));
        Assert.Null(Axis3D.ZAxis.Intersect(Placement.At(new Point3D(1, 0, 2))));
    }

    [Fact]
    public void Equality()
    {
        Assert.Equal(Axis3D.XAxis, Axis3D.XAxis);
        Assert.Equal(Axis3D.YAxis, Axis3D.YAxis);
        Assert.Equal(Axis3D.ZAxis, Axis3D.ZAxis);
        Assert.NotEqual(Axis3D.XAxis, Axis3D.YAxis);
        Assert.False(Axis3D.XAxis.Equals(new object()));
    }

    [Fact]
    public void EqualAxesHashAlike()
    {
        Axis3D a0 = Axis3D.Through(new Point3D(0, 1, 2), new Vector3D(3, 4, 5));
        for (int i = 1; i < 8; i++)
        {
            for (int j = 1; j < 8; j++)
            {
                Axis3D a1 = Axis3D.Through(new Point3D(a0.Origin.X + 1.0 / Math.Pow(10, i), a0.Origin.Y, a0.Origin.Z), new Vector3D(a0.Direction.X + 1.0 / Math.Pow(10, j), a0.Direction.Y, a0.Direction.Z));
                // The layer's equality, rounded to five places (IsNear), and its key agree
                Assert.Equal(a0.IsNear(a1) ? 1 : 2, new HashSet<object> { a0.Key, a1.Key }.Count);
            }
        }
    }

    [Fact]
    public void WithPosition()
    {
        Axis3D axis = Axis3D.XAxis.WithOrigin(new Point3D(1, 2, 3));
        Check.AlmostEqual(new Point3D(1, 2, 3), axis.Origin);
        axis = axis.WithOrigin(axis.Origin + new Vector3D(1, 2, 3));
        Check.AlmostEqual(new Point3D(2, 4, 6), axis.Origin);
        var ax1 = axis;
        Check.AlmostEqual(new Point3D(2, 4, 6), ax1.Origin);
        Check.AlmostEqual(new Point3D(0, 0, 0), Axis3D.XAxis.Origin);   // the original is unchanged
    }

    [Fact]
    public void WithDirection()
    {
        Axis3D axis = Axis3D.XAxis.WithDirection(new Vector3D(1, 2, 3));
        Check.AlmostEqual(new Vector3D(1, 2, 3).Normalized(), axis.Direction);
        axis = axis.WithDirection(axis.Direction + new Vector3D(5, 3, 1));
        var expected = (new Vector3D(1, 2, 3).Normalized() + new Vector3D(5, 3, 1)).Normalized();
        Check.AlmostEqual(expected, axis.Direction);
        var ax1 = axis;
        Check.AlmostEqual(expected, ax1.Direction);
    }

    [Fact]
    public void ADegenerateEdgeGivesNoAxisAndSaysWhy()
    {
        // A cone's apex is an edge with no curve in space; the message was the edge's own text, "EDGE FORWARD" (K-39)
        var apex = Solid.MakeCone(1, 0, 2).SubShapes<Edge>().Where(edge => !edge.TryGetCurve(out _, out _)).ToList();
        Assert.NotEmpty(apex);
        var e = Assert.Throws<ArgumentException>(() => Axis3D.Of(apex[0]));
        Assert.Equal("The edge has no curve in space (it is degenerate, a point), so it gives no axis.", e.Message);
    }
}
