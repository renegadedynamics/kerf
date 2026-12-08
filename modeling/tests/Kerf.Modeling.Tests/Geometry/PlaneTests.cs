// Ported from build123d tests/test_direct_api/test_plane.py. Cases that need topology (Face, Solid,
// Vertex) or builders follow with those ports. Python's origin/x_dir/y_dir setters and move() change the
// plane; the port's WithOrigin/WithXDir/WithYDir and Moved return new planes.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class PlaneTests
{
    static readonly double R2 = Math.Sqrt(2) / 2;

    public static TheoryData<string, Vector3D, Vector3D> StandardPlanes => new()
    {
        { "XY", new Vector3D(1, 0, 0), new Vector3D(0, 0, 1) },
        { "YZ", new Vector3D(0, 1, 0), new Vector3D(1, 0, 0) },
        { "ZX", new Vector3D(0, 0, 1), new Vector3D(0, 1, 0) },
        { "XZ", new Vector3D(1, 0, 0), new Vector3D(0, -1, 0) },
        { "YX", new Vector3D(0, 1, 0), new Vector3D(0, 0, -1) },
        { "ZY", new Vector3D(0, 0, 1), new Vector3D(-1, 0, 0) },
        { "Back", new Vector3D(-1, 0, 0), new Vector3D(0, 1, 0) },
        { "Left", new Vector3D(0, -1, 0), new Vector3D(-1, 0, 0) },
        { "Bottom", new Vector3D(1, 0, 0), new Vector3D(0, 0, -1) },
        { "Isometric", new Vector3D(1 / Math.Sqrt(2), 1 / Math.Sqrt(2), 0), new Vector3D(1 / Math.Sqrt(3), -1 / Math.Sqrt(3), 1 / Math.Sqrt(3)) },
    };

    [Theory]
    [MemberData(nameof(StandardPlanes))]
    public void StandardPlane(string name, Vector3D xDir, Vector3D zDir)
    {
        Frame3D plane = (Frame3D)typeof(Frame3D).GetProperty(name)!.GetValue(null)!;
        Check.AlmostEqual(xDir, plane.XDirection, 5);
        Check.AlmostEqual(zDir, plane.ZDirection, 5);
    }

    [Fact]
    public void FromOrigin()
    {
        Point3D o = new Point3D(0, 0, 0);
        Vector3D x = new Vector3D(1, 0, 0), y = new Vector3D(0, 1, 0), z = new Vector3D(0, 0, 1);
        Frame3D[] planes = [Frame3D.At(o), Frame3D.At(o, x), Frame3D.At(o, x, z), Frame3D.At(o, x, z), Frame3D.At(o, x), Frame3D.At(o, zDirection: z)];
        foreach (Frame3D p in planes)
        {
            Check.AlmostEqual(o, p.Origin, 6);
            Check.AlmostEqual(x, p.XDirection, 6);
            Check.AlmostEqual(y, p.YDirection, 6);
            Check.AlmostEqual(z, p.ZDirection, 6);
        }
    }

    [Fact]
    public void FromLocation()
    {
        // Rotated about Z
        Placement loc = Placement.At(new Point3D(0, 0, 0), Angle.FromDegrees((new Vector3D(0, 0, 45)).X), Angle.FromDegrees((new Vector3D(0, 0, 45)).Y), Angle.FromDegrees((new Vector3D(0, 0, 45)).Z));
        Frame3D p = loc.Frame;
        Check.AlmostEqual(new Point3D(0, 0, 0), p.Origin, 6);
        Check.AlmostEqual(new Vector3D(R2, R2, 0), p.XDirection, 6);
        Check.AlmostEqual(new Vector3D(-R2, R2, 0), p.YDirection, 6);
        Check.AlmostEqual(new Vector3D(0, 0, 1), p.ZDirection, 6);
        Check.AlmostEqual(loc.Origin, Placement.FromFrame(p).Origin, 6);
        Check.AlmostEqual(loc.Orientation, Placement.FromFrame(p).Orientation, 6);

        // Rotated about X, away from the origin
        loc = Placement.At(new Point3D(0, 2, -1), Angle.FromDegrees((new Vector3D(45, 0, 0)).X), Angle.FromDegrees((new Vector3D(45, 0, 0)).Y), Angle.FromDegrees((new Vector3D(45, 0, 0)).Z));
        p = loc.Frame;
        Check.AlmostEqual(new Point3D(0, 2, -1), p.Origin, 6);
        Check.AlmostEqual(new Vector3D(1, 0, 0), p.XDirection, 6);
        Check.AlmostEqual(new Vector3D(0, R2, R2), p.YDirection, 6);
        Check.AlmostEqual(new Vector3D(0, -R2, R2), p.ZDirection, 6);
        Check.AlmostEqual(loc.Origin, Placement.FromFrame(p).Origin, 6);
        Check.AlmostEqual(loc.Orientation, Placement.FromFrame(p).Orientation, 6);
    }

    [Fact]
    public void ThroughPoints()
    {
        Frame3D p = Frame3D.ThroughPoints(new Point3D(0, 1, 2), new Point3D(-3, 4, 5), new Point3D(6, 7, -8));
        Check.AlmostEqual(new Point3D(0, 1, 2), p.Origin, 6);
        Check.AlmostEqual(new Vector3D(-3, 3, 3).Normalized(), p.XDirection, 6);
        Check.AlmostEqual(new Vector3D(-3, 3, 3).Cross(new Vector3D(6, 6, -10)).Normalized(), p.ZDirection, 6);

        Assert.Throws<ArgumentException>(() => Frame3D.ThroughPoints(new Point3D(0, 0, 0), new Point3D(1, 1, 1), new Point3D(2, 2, 2)));
    }

    [Fact]
    public void FromAxis()
    {
        var origin = new Point3D(1, 2, 3);
        Frame3D plane = Frame3D.Of(Axis3D.Through(origin, new Vector3D(0, 0, 1)));
        Assert.Equal(origin, plane.Origin);
        Check.AlmostEqual(1.0, plane.XDirection.ToVector().Magnitude, 12);
        Check.AlmostEqual(1.0, plane.YDirection.ToVector().Magnitude, 12);
        Check.AlmostEqual(1.0, plane.ZDirection.ToVector().Magnitude, 12);

        plane = Frame3D.Of(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(0, 0, 1)), new Vector3D(1, 0, 0));
        Check.Near(new Point3D(0, 0, 0), plane.Origin);
        Check.Near(new Vector3D(0, 0, 1), plane.ZDirection);
        Check.Near(new Vector3D(1, 0, 0), plane.XDirection);
        Check.Near(new Vector3D(0, 0, 1).Cross(new Vector3D(1, 0, 0)).Normalized(), plane.YDirection);

        plane = Frame3D.Of(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(0, 1, 0)), new Vector3D(1, 0, 0));
        Check.Near(new Vector3D(0, 1, 0), plane.ZDirection);
        Check.Near(new Vector3D(1, 0, 0), plane.XDirection);

        plane = Frame3D.Of(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 0, 0)));
        Check.Near(new Vector3D(1, 0, 0), plane.ZDirection);
        Assert.True(plane.ZDirection.ToVector().Cross(plane.XDirection).Dot(plane.YDirection) > 0.99);

        Assert.Throws<ArgumentException>(() => Frame3D.Of(Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(0, 0, 1)), new Vector3D(0, 0, 0)));
        var zero = Assert.Throws<ArgumentException>(() => Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, 0)));
        Assert.Equal("A plane's directions can't have zero length", zero.Message);
    }

    [Fact]
    public void LeftHandedPlanesAreMadeRightHanded()
    {
        var mirrorAxes = new Frame3D();
        var xy = new Plane3D(new CoordinateSystem(Frame3D.XY));
        var mirrored = xy.Mirrored(mirrorAxes);
        var position = mirrored.CoordinateSystem;
        Assert.False(position.IsRightHanded);

        Frame3D p = Frame3D.Of(mirrored);
        var pln = new Plane3D(new CoordinateSystem(p));
        var fixedPosition = pln.CoordinateSystem;
        Assert.True(fixedPosition.IsRightHanded);
    }

    [Fact]
    public void WithOrigin()
    {
        Frame3D p0 = Frame3D.At(new Point3D(1, 2, 3), new Vector3D(4, 5, 6), new Vector3D(7, 8, 9));
        Frame3D p = p0.WithOrigin(new Point3D(10, 11, 12));
        Check.AlmostEqual(new Point3D(10, 11, 12), p.Origin);
        Check.AlmostEqual(p0.ZDirection, p.ZDirection);
        Check.AlmostEqual(p0.XDirection, p.XDirection);
    }

    [Fact]
    public void WithXDir()
    {
        Frame3D p0 = Frame3D.XY.Offset(-1);
        Frame3D p = p0.WithXDirection(new Vector3D(1, 2, 0));
        Check.AlmostEqual(new Vector3D(1, 2, 0).Normalized(), p.XDirection);
        Check.AlmostEqual(p0.Origin, p.Origin);
        Check.AlmostEqual(p0.ZDirection, p.ZDirection);
    }

    [Fact]
    public void WithYDir()
    {
        Frame3D p0 = Frame3D.XY.Offset(-1);
        Frame3D p = p0.WithYDirection(new Vector3D(-2, 1, 0));
        Check.AlmostEqual(new Vector3D(-2, 1, 0).Normalized(), p.YDirection);
        Check.AlmostEqual(p0.Origin, p.Origin);
        Check.AlmostEqual(p0.ZDirection, p.ZDirection);
    }

    [Fact]
    public void Negate()
    {
        Frame3D p = Frame3D.At(new Point3D(1, 2, 3), new Vector3D(1, 2, 3).Normalized(), new Vector3D(4, 5, 6).Normalized());
        foreach (Frame3D reversed in new[] { p.Reversed(), p.Reversed() })
        {
            Check.AlmostEqual(p.Origin, reversed.Origin, 6);
            Check.AlmostEqual(p.XDirection, reversed.XDirection, 6);
            Check.AlmostEqual(-p.ZDirection, reversed.ZDirection, 6);
            Check.AlmostEqual((-p.ZDirection).ToVector().Cross(p.XDirection).Normalized(), reversed.YDirection, 6);
        }
    }

    [Fact]
    public void MultiplyByLocation()
    {
        Frame3D p = Frame3D.At(new Point3D(1, 2, 3), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        Frame3D p2 = Placement.At(new Point3D(1, 2, -1), Angle.FromDegrees((new Vector3D(0, 0, 45)).X), Angle.FromDegrees((new Vector3D(0, 0, 45)).Y), Angle.FromDegrees((new Vector3D(0, 0, 45)).Z)) * p;
        Check.AlmostEqual(new Point3D(2, 4, 2), p2.Origin, 6);
        Check.AlmostEqual(new Vector3D(R2, R2, 0), p2.XDirection, 6);
        Check.AlmostEqual(new Vector3D(-R2, R2, 0), p2.YDirection, 6);
        Check.AlmostEqual(new Vector3D(0, 0, 1), p2.ZDirection, 6);

        p2 = Placement.At(new Point3D(1, 2, -1), Angle.FromDegrees((new Vector3D(0, 45, 0)).X), Angle.FromDegrees((new Vector3D(0, 45, 0)).Y), Angle.FromDegrees((new Vector3D(0, 45, 0)).Z)) * p;
        Check.AlmostEqual(new Point3D(2, 4, 2), p2.Origin, 6);
        Check.AlmostEqual(new Vector3D(R2, 0, -R2), p2.XDirection, 6);
        Check.AlmostEqual(new Vector3D(0, 1, 0), p2.YDirection, 6);
        Check.AlmostEqual(new Vector3D(R2, 0, R2), p2.ZDirection, 6);

        p2 = Placement.At(new Point3D(1, 2, -1), Angle.FromDegrees((new Vector3D(45, 0, 0)).X), Angle.FromDegrees((new Vector3D(45, 0, 0)).Y), Angle.FromDegrees((new Vector3D(45, 0, 0)).Z)) * p;
        Check.AlmostEqual(new Point3D(2, 4, 2), p2.Origin, 6);
        Check.AlmostEqual(new Vector3D(1, 0, 0), p2.XDirection, 6);
        Check.AlmostEqual(new Vector3D(0, R2, R2), p2.YDirection, 6);
        Check.AlmostEqual(new Vector3D(0, -R2, R2), p2.ZDirection, 6);
    }

    [Fact]
    public void MultiplyByLists()
    {
        Frame3D p = Frame3D.XY;
        Placement l1 = Placement.Translation(1, 2, 3), l2 = Placement.Translation(4, 5, 6);
        Assert.Equal([Placement.FromFrame(p) * l1, Placement.FromFrame(p) * l2], Placement.FromFrame(p) * (new[] { l1, l2 }));
        Assert.Equal([l1 * p, l2 * p], new[] { l1, l2 } * p);

        Frame3D p1 = Frame3D.XZ.Offset(1), p2 = Frame3D.ZY.Offset(-2);
        Assert.Equal([Placement.FromFrame(p1) * p, Placement.FromFrame(p2) * p], new[] { Placement.FromFrame(p1), Placement.FromFrame(p2) } * p);
    }

    [Fact]
    public void ShiftOriginByLocalCoordinates()
    {
        Frame3D plane = Frame3D.At(new Point3D(10, 20, 30), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0));
        foreach (var (point, expected) in new[] { (new Point3D(0.0, 0.0, 0), new Point3D(10, 20, 30)), (new Point3D(1, 2, 0), new Point3D(10, 21, 32)), (new Point3D(-2, 3, 0), new Point3D(10, 18, 33)) })
        {
            Frame3D shifted = plane.ShiftOriginBy(point.X, point.Y);
            Assert.Equal(expected, shifted.Origin);
            Assert.Equal(plane.XDirection, shifted.XDirection);
            Assert.Equal(plane.ZDirection, shifted.ZDirection);
        }
        Check.Near(new Point3D(10, 20, 30), plane.Origin);

        Frame3D iso = Frame3D.Isometric.Offset(10);
        Frame3D isoShifted = iso.ShiftOriginBy(1, 2);
        Assert.Equal(iso.Origin + iso.XDirection + 2 * iso.YDirection, isoShifted.Origin);
        Assert.Equal(iso.XDirection, isoShifted.XDirection);
        Assert.Equal(iso.ZDirection, isoShifted.ZDirection);

        Check.Near(new Point3D(2, 1, 0), Frame3D.YX.ShiftOriginBy(1, 2).Origin);
        Check.Near(new Point3D(1, 2, 0), Frame3D.XY.ShiftOriginBy(1, 2).Origin);
    }

    [Fact]
    public void ShiftOriginToGlobalPoints()
    {
        Frame3D plane = Frame3D.At(new Point3D(10, 20, 30), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0));
        Check.Near(new Point3D(10, 1, 2), plane.ShiftOrigin(new Point3D(10, 1, 2)).Origin);
        Assert.Throws<ArgumentException>(() => plane.ShiftOrigin(new Point3D(1, 2, 0)));
        Assert.Throws<ArgumentException>(() => plane.ShiftOrigin(new Point3D(1, 2, 0)));
    }

    [Fact]
    public void ShiftOriginErrors()
    {
        Assert.Throws<ArgumentException>(() => Frame3D.XY.ShiftOrigin(new Point3D(1, 1, 1)));
        Assert.Throws<ArgumentException>(() => Frame3D.XY.ShiftOrigin(Axis3D.Through(new Point3D(0, 0, 1), new Vector3D(0, 1, 0))));
    }

    [Fact]
    public void ShiftOriginToAnAxis()
    {
        Frame3D shifted = Frame3D.XY.Offset(2).ShiftOrigin(Axis3D.Through(new Point3D(1, 1, 0), new Vector3D(0, 0, 1)));
        Check.AlmostEqual(new Point3D(1, 1, 2), shifted.Origin, 6);
    }

    [Fact]
    public void Moved()
    {
        Frame3D original = Frame3D.XY;
        Frame3D pln = original.Moved(Placement.At(new Point3D(1, 2, 3)));
        Check.AlmostEqual(new Point3D(1, 2, 3), pln.Origin, 5);
        Check.AlmostEqual(new Point3D(0, 0, 0), original.Origin, 5);

        Assert.Equal(Frame3D.XY.Moved(Frame3D.XZ.Offset(1)), Frame3D.XY.Moved(Placement.FromFrame(Frame3D.XZ.Offset(1))));
    }

    [Fact]
    public void Rotated()
    {
        Frame3D rotated = Frame3D.XY.Offset(2).Rotated(Angle.FromDegrees((new Vector3D(45, 0, 0)).X), Angle.FromDegrees((new Vector3D(45, 0, 0)).Y), Angle.FromDegrees((new Vector3D(45, 0, 0)).Z));
        Check.AlmostEqual(new Vector3D(1, 0, 0), rotated.XDirection, 5);
        Check.AlmostEqual(new Vector3D(0, -R2, R2), rotated.ZDirection, 5);
        Check.AlmostEqual(new Point3D(0, 0, 2), rotated.Origin, 5);
    }

    [Fact]
    public void RotatedAboutThePlanesOwnAxes()
    {
        // A turn about the normal keeps the plane where it is
        Frame3D turned = Frame3D.XZ.Rotated(Angle.FromDegrees((new Vector3D(0, 0, 90)).X), Angle.FromDegrees((new Vector3D(0, 0, 90)).Y), Angle.FromDegrees((new Vector3D(0, 0, 90)).Z));
        Check.AlmostEqual(Frame3D.XZ.ZDirection, turned.ZDirection, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), turned.XDirection, 5);
        Check.AlmostEqual(new Vector3D(-1, 0, 0), turned.YDirection, 5);

        // A turn about the plane's x tips the normal towards the plane's y
        Frame3D tipped = Frame3D.YZ.Rotated(Angle.FromDegrees((new Vector3D(90, 0, 0)).X), Angle.FromDegrees((new Vector3D(90, 0, 0)).Y), Angle.FromDegrees((new Vector3D(90, 0, 0)).Z));
        Check.AlmostEqual(Frame3D.YZ.XDirection, tipped.XDirection, 5);
        Check.AlmostEqual(new Vector3D(0, 0, -1), tipped.ZDirection, 5);

        // The origin stays put
        Frame3D elsewhere = Frame3D.XZ.Offset(5).Rotated(Angle.FromDegrees((new Vector3D(0, 0, 90)).X), Angle.FromDegrees((new Vector3D(0, 0, 90)).Y), Angle.FromDegrees((new Vector3D(0, 0, 90)).Z));
        Check.AlmostEqual(Frame3D.XZ.Offset(5).Origin, elsewhere.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 1), elsewhere.XDirection, 5);

        // ZYX reads the angles as (z, y, x)
        Assert.Equal(Frame3D.XZ.Rotated(Angle.FromDegrees((new Vector3D(90, 0, 0)).X), Angle.FromDegrees((new Vector3D(90, 0, 0)).Y), Angle.FromDegrees((new Vector3D(90, 0, 0)).Z)), Frame3D.XZ.Rotated(Angle.FromDegrees((new Vector3D(0, 0, 90)).X), Angle.FromDegrees((new Vector3D(0, 0, 90)).Y), Angle.FromDegrees((new Vector3D(0, 0, 90)).Z), EulerSequence.IntrinsicZYX));

        foreach (EulerSequence ordering in new EulerSequence[] { EulerSequence.IntrinsicXYZ, EulerSequence.ExtrinsicXYZ, EulerSequence.IntrinsicZYX })
            Assert.Equal((Placement.FromFrame(Frame3D.YZ) * Placement.Rotation(Angle.FromDegrees(30), Angle.FromDegrees(20), Angle.FromDegrees(10), ordering)).Frame,
                         Frame3D.YZ.Rotated(Angle.FromDegrees((new Vector3D(30, 20, 10)).X), Angle.FromDegrees((new Vector3D(30, 20, 10)).Y), Angle.FromDegrees((new Vector3D(30, 20, 10)).Z), ordering));
    }

    [Fact]
    public void InvalidPlanes()
    {
        Assert.Throws<ArgumentException>(() => Frame3D.At(new Point3D(0, 0, 0), new Vector3D(0, 0, 0), new Vector3D(0, 1, 1)));
        Assert.Throws<ArgumentException>(() => Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 0)));
    }

    [Fact]
    public void Equality()
    {
        Assert.Equal(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)));
        Assert.Equal(Frame3D.At(new Point3D(2, 1, -1), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), Frame3D.At(new Point3D(2, 1, -1), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)));
        Assert.Equal(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 1, 0), new Vector3D(0, 0, 1)), Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 1, 0), new Vector3D(0, 0, 1)));
        Assert.Equal(Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 1)), Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 1)));

        Frame3D xy = Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        Assert.False(xy.Equals(null));
        Assert.NotEqual(xy, Frame3D.At(new Point3D(0, 0, 1), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)));
        Assert.NotEqual(xy, Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 1, 0), new Vector3D(0, 0, 1)));
        Assert.NotEqual(xy, Frame3D.At(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 1)));
    }

    [Fact]
    public void EqualPlanesHashAlike()
    {
        Frame3D plane = Frame3D.At(new Point3D(0, 1, 2), new Vector3D(1, 1, 0), new Vector3D(0, 0, 1));
        Frame3D equal = Frame3D.At(new Point3D(plane.Origin.X + 1e-7, plane.Origin.Y, plane.Origin.Z), new Vector3D(plane.XDirection.X + 1e-7, plane.XDirection.Y, plane.XDirection.Z), new Vector3D(plane.ZDirection.X + 1e-7, plane.ZDirection.Y, plane.ZDirection.Z));
        // The layer's equality is rounded to five places (IsNear); the kernel's == is exact
        Assert.True(plane.IsNear(equal));
        Assert.NotEqual(plane, equal);
        Assert.Equal(plane.Key.GetHashCode(), equal.Key.GetHashCode());

        Frame3D unequal = Frame3D.At(new Point3D(plane.Origin.X + 1e-4, plane.Origin.Y, plane.Origin.Z), new Vector3D(plane.XDirection.X + 1e-4, plane.XDirection.Y, plane.XDirection.Z), new Vector3D(plane.ZDirection.X + 1e-4, plane.ZDirection.Y, plane.ZDirection.Z));
        Assert.False(plane.IsNear(unequal));
        Assert.Equal(2, new HashSet<object> { plane.Key, unequal.Key }.Count);
    }

    [Fact]
    public void ToLocation()
    {
        Placement loc = Placement.FromFrame(Frame3D.At(new Point3D(1, 2, 3), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1)));
        Check.AlmostEqual(new Point3D(1, 2, 3), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 90), loc.Orientation, 5);
    }

    [Fact]
    public void Intersect()
    {
        Check.AlmostEqual(new Point3D(1, 2, 0), Assert.IsType<Point3D>(Frame3D.XY.Intersect(Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 0, -1)))), 5);
        Assert.Null(Frame3D.XY.Intersect(Axis3D.Through(new Point3D(1, 2, 3), new Vector3D(0, 1, 0))));
        Assert.Equal(Axis3D.XAxis, Frame3D.XY.Intersect(Frame3D.XZ));
        Assert.Null(Frame3D.XY.Intersect(Frame3D.XY.Offset(1)));

        Assert.Equal(Axis3D.XAxis, Frame3D.XY.Intersect(Frame3D.XZ));
        Check.AlmostEqual(new Point3D(1, 2, 0), (Frame3D.XY.Intersect(new Point3D(1, 2, 0)))!.Value, 5);

        Axis3D a = Axis3D.Through(new Point3D(0, 0, 0), new Vector3D(1, 1, 0));
        Assert.Equal(a, Assert.IsType<Axis3D>(Frame3D.XY.Intersect(a)));

        a = Axis3D.Through(new Point3D(1, 2, -1), new Vector3D(0, 0, 1));
        Check.AlmostEqual(new Point3D(1, 2, 0), Assert.IsType<Point3D>(Frame3D.XY.Intersect(a)), 5);
    }

    [Fact]
    public void FromXAndYDirections()
    {
        Frame3D p = Frame3D.FromXAndYDirections(new Point3D(1, 2, 3), new Vector3D(2, 0, 0), new Vector3D(0, 3, 0));   // not unit on purpose
        Check.AlmostEqual(new Point3D(1, 2, 3), p.Origin, 6);
        Check.AlmostEqual(new Vector3D(1, 0, 0), p.XDirection, 6);
        Check.AlmostEqual(new Vector3D(0, 1, 0), p.YDirection, 6);
        Check.AlmostEqual(new Vector3D(0, 0, 1), p.ZDirection, 6);
        Check.AlmostEqual(p.XDirection.ToVector().Cross(p.YDirection).Normalized(), p.ZDirection, 6);
        Check.AlmostEqual(p.ZDirection.ToVector().Cross(p.XDirection).Normalized(), p.YDirection, 6);

        Assert.Throws<ArgumentException>(() => Frame3D.FromXAndYDirections(new Point3D(0, 0, 0), new Vector3D(0, 0, 0), new Vector3D(0, 1, 0)));
        Assert.Throws<ArgumentException>(() => Frame3D.FromXAndYDirections(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 0)));
        Assert.Throws<ArgumentException>(() => Frame3D.FromXAndYDirections(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(2, 0, 0)));
    }

    [Fact]
    public void LocalCoordinates()
    {
        var random = new Random(42);
        double x = random.NextDouble(), y = random.NextDouble(), z = random.NextDouble();
        Check.AlmostEqual(new Point3D(y, z, x), Frame3D.YZ.ToLocalCoordinates(new Point3D(x, y, z)), 5);
        Check.AlmostEqual(new Point3D(x, y, z), Frame3D.YZ.FromLocalCoordinates(Frame3D.YZ.ToLocalCoordinates(new Point3D(x, y, z))), 9);
    }

    [Fact]
    public void AVertexOffThePlaneIsNamedByWhereItIs()
    {
        // The vertex's own text ("VERTEX FORWARD") was the message (K-39)
        var e = Assert.Throws<ArgumentException>(() => Frame3D.XY.ShiftOrigin(Vertex.Make(1, 2, 3)));
        Assert.StartsWith("The vertex at (1, 2, 3) isn't in the plane, so the plane's origin can't be moved to it.", e.Message);
    }
}
