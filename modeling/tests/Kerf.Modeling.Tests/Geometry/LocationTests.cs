// Ported from build123d tests/test_direct_api/test_location.py and test_rotation.py. Cases that need
// topology (Edge, Solid) or builders (GridLocations) follow with those ports; argument-type validation
// is the compiler's job in C#.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class LocationTests
{
    static Point3D Translation(Placement loc)
    {
        return loc.Transform.TranslationPart.ToPoint();
    }

    static double RotationAngle(Placement loc)
    {
        var trsf = loc.Transform;
        var q = trsf.GetRotation();
        return q.GetRotationAngle() * 180 / Math.PI;
    }

    [Fact]
    public void Constructors()
    {
        Placement loc0 = Placement.Identity;
        Check.AlmostEqual(new Point3D(0, 0, 0), Translation(loc0), 5);
        Check.AlmostEqual(0, RotationAngle(loc0));

        Check.AlmostEqual(new Point3D(0, 0, 1), Translation(Placement.At(new Point3D(0, 0, 1))), 5);
        Placement loc1 = Placement.At(new Point3D(0, 0, 1));
        Check.AlmostEqual(new Point3D(0, 0, 1), Translation(loc1), 5);

        // Rotation and translation
        Placement loc2 = Placement.At(new Point3D(0, 0, 1)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(0, 0, 1)).ToDirection()), Angle.FromDegrees(45));
        Check.AlmostEqual(45, RotationAngle(loc2));

        // gp_Trsf
        var t = new Transform3D();
        var tz = new Vector3D(0, 0, 1);
        t = t.WithTranslation(tz);
        Placement loc3 = Placement.FromTransform(t);
        Assert.Equal(Translation(loc1).Z, Translation(loc3).Z);

        var identity = new Transform3D();
        var (position, orientation) = (Placement.FromTransform(identity).Origin, Placement.FromTransform(identity).Orientation);
        Check.AlmostEqual(new Point3D(0, 0, 0), position, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 0), orientation, 5);
    }

    [Fact]
    public void Composition()
    {
        Placement loc1 = Placement.At(new Point3D(0, 0, 1));
        Placement loc4 = Placement.At(new Point3D(0, 0, 0)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(0, 0, 1)).ToDirection()), Angle.FromDegrees(15));

        Placement loc5 = loc1 * loc4;
        Check.AlmostEqual(new Point3D(0, 0, 1), Translation(loc5), 5);
        Check.AlmostEqual(15, RotationAngle(loc5));
        Check.AlmostEqual(30, RotationAngle(loc4 * loc4));
        Check.AlmostEqual(30, RotationAngle(loc4.Power(2)));
    }

    [Fact]
    public void EulerAnglesMatchTheRotationMatrix()
    {
        var random = new Random(1234);
        for (int n = 0; n < 20; n++)
        {
            double aboutX = random.NextDouble() * 4 * Math.PI - 2 * Math.PI;
            double aboutY = random.NextDouble() * 4 * Math.PI - 2 * Math.PI;
            double aboutZ = random.NextDouble() * 4 * Math.PI - 2 * Math.PI;

            var origin = new Point3D(0, 0, 0);
            var rotX = Rotate(origin, new Vector3D(1, 0, 0), aboutX);
            var rotY = Rotate(origin, new Vector3D(0, 1, 0), aboutY);
            var rotZ = Rotate(origin, new Vector3D(0, 0, 1), aboutZ);
            var xy = rotX.Multiplied(rotY);
            var xyz = xy.Multiplied(rotZ);
            Placement loc1 = Placement.FromTransform(xyz);

            var t = Transform3D.Rotation(EulerSequence.IntrinsicXYZ, Angle.FromRadians(aboutX), Angle.FromRadians(aboutY), Angle.FromRadians(aboutZ));
            Placement loc2 = Placement.FromTransform(t);

            Check.AlmostEqual(loc1.Origin, loc2.Origin, 5);
            Check.AlmostEqual(loc1.Orientation, loc2.Orientation, 5);
        }

        static Transform3D Rotate(Point3D origin, Vector3D dir, double angle)
        {
            var trsf = new Transform3D();
            var d = dir.ToDirection();
            var ax = new Axis3D(origin, d);
            trsf = trsf.WithRotation(ax, Angle.FromRadians(angle));
            return trsf;
        }
    }

    [Fact]
    public void PositionAndAngle()
    {
        Placement loc1 = Placement.At(new Point3D(1, 2, 0), z: Angle.FromDegrees(34));
        Check.AlmostEqual(new Point3D(1, 2, 0), loc1.Origin, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 34), loc1.Orientation, 5);

        var angles = new Vector3D(-115.00, 35.00, -135.00);
        Placement loc2 = Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees(angles.X), Angle.FromDegrees(angles.Y), Angle.FromDegrees(angles.Z));
        Check.AlmostEqual(new Point3D(1, 2, 3), loc2.Origin, 5);
        Check.AlmostEqual(angles, loc2.Orientation, 5);

        Placement loc3 = loc2;
        Check.AlmostEqual(new Point3D(1, 2, 3), loc3.Origin, 5);
        Check.AlmostEqual(angles, loc3.Orientation, 5);
    }

    [Fact]
    public void Parameters()
    {
        Check.AlmostEqual(new Point3D(10, 20, 30), Placement.At(new Point3D(10, 20, 30)).Origin, 5);

        Placement loc = Placement.At(new Point3D(10, 20, 30), Angle.FromDegrees((new Vector3D(10, 20, 30)).X), Angle.FromDegrees((new Vector3D(10, 20, 30)).Y), Angle.FromDegrees((new Vector3D(10, 20, 30)).Z));
        Check.AlmostEqual(new Point3D(10, 20, 30), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), loc.Orientation, 5);

        loc = Placement.At(new Point3D(10, 20, 30), Angle.FromDegrees((new Vector3D(10, 20, 30)).X), Angle.FromDegrees((new Vector3D(10, 20, 30)).Y), Angle.FromDegrees((new Vector3D(10, 20, 30)).Z), EulerSequence.IntrinsicXYZ);
        Check.AlmostEqual(new Vector3D(10, 20, 30), loc.Orientation, 5);

        loc = Placement.At(new Point3D(10, 20, 30), Angle.FromDegrees((new Vector3D(30, 20, 10)).X), Angle.FromDegrees((new Vector3D(30, 20, 10)).Y), Angle.FromDegrees((new Vector3D(30, 20, 10)).Z), EulerSequence.ExtrinsicZYX);
        Check.AlmostEqual(new Point3D(10, 20, 30), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), loc.Orientation, 5);

        loc = Placement.At(new Point3D(10, 20, 30), Angle.FromDegrees((new Vector3D(90, 0, 90)).X), Angle.FromDegrees((new Vector3D(90, 0, 90)).Y), Angle.FromDegrees((new Vector3D(90, 0, 90)).Z), EulerSequence.ExtrinsicXYZ);
        Check.AlmostEqual(new Vector3D(0, 90, 90), loc.Orientation, 5);

        loc = Placement.FromFrame(Frame3D.Isometric);
        Check.AlmostEqual(new Point3D(0, 0, 0), loc.Origin, 5);
        Check.AlmostEqual(new Vector3D(45.00, 35.26, 30.00), loc.Orientation, 2);

        Check.AlmostEqual(new Point3D(0, 0, 0), Placement.Identity.Origin, 5);
    }

    [Fact]
    public void Inverse() => Check.AlmostEqual(new Vector3D(-90, 0, 0), Placement.FromFrame(Frame3D.XZ).Inverted().Orientation, 6);

    [Fact]
    public void Pow_refuses_a_power_the_location_cant_hold_rather_than_wrap_it()
    {
        // The kernel's decision 2699 (review 3's S1): (a^65536)^65536 wrapped to the identity, and int.MinValue threw
        // OverflowException or overflowed the stack; each is now the kernel's refusal of the argument
        Placement step = Placement.At(new Point3D(1, 0, 0));
        Check.AlmostEqual(new Point3D(65536, 0, 0), step.Power(65536).Origin, 6);
        Assert.True(Failures.IsKernelFailure(Assert.ThrowsAny<ArgumentException>(() => step.Power(65536).Power(65536))));
        Assert.True(Failures.IsKernelFailure(Assert.ThrowsAny<ArgumentOutOfRangeException>(() => step.Power(int.MinValue))));
        Assert.True(Failures.IsKernelFailure(Assert.ThrowsAny<ArgumentOutOfRangeException>(() => (step * Placement.At(new Point3D(0, 1, 0))).Power(int.MinValue))));
    }

    [Fact]
    public void WithPosition()
    {
        Placement original = Placement.FromFrame(Frame3D.XZ);
        Placement loc = original.WithOrigin(new Point3D(1, 2, 3));
        Check.AlmostEqual(new Point3D(1, 2, 3), loc.Origin, 6);
        Check.AlmostEqual(new Vector3D(90, 0, 0), loc.Orientation, 6);
        Check.AlmostEqual(new Point3D(0, 0, 0), original.Origin, 6);   // unchanged
    }

    [Fact]
    public void WithOrientation()
    {
        Placement loc = Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(90, 0, 0)).X), Angle.FromDegrees((new Vector3D(90, 0, 0)).Y), Angle.FromDegrees((new Vector3D(90, 0, 0)).Z)).WithEulerAngles(Angle.FromDegrees((new Vector3D(-90, 0, 0)).X), Angle.FromDegrees((new Vector3D(-90, 0, 0)).Y), Angle.FromDegrees((new Vector3D(-90, 0, 0)).Z));
        Check.AlmostEqual(new Point3D(1, 2, 3), loc.Origin, 6);
        Check.AlmostEqual(new Vector3D(-90, 0, 0), loc.Orientation, 6);
    }

    [Fact]
    public void Equality()
    {
        Assert.Equal(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(4, 5, 6)).X), Angle.FromDegrees((new Vector3D(4, 5, 6)).Y), Angle.FromDegrees((new Vector3D(4, 5, 6)).Z)), Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(4, 5, 6)).X), Angle.FromDegrees((new Vector3D(4, 5, 6)).Y), Angle.FromDegrees((new Vector3D(4, 5, 6)).Z)));

        Placement loc = Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(40, 50, 60)).X), Angle.FromDegrees((new Vector3D(40, 50, 60)).Y), Angle.FromDegrees((new Vector3D(40, 50, 60)).Z));
        Assert.NotEqual(loc, Placement.At(new Point3D(3, 2, 1), Angle.FromDegrees((new Vector3D(40, 50, 60)).X), Angle.FromDegrees((new Vector3D(40, 50, 60)).Y), Angle.FromDegrees((new Vector3D(40, 50, 60)).Z)));
        Assert.NotEqual(loc, Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(60, 50, 40)).X), Angle.FromDegrees((new Vector3D(60, 50, 40)).Y), Angle.FromDegrees((new Vector3D(60, 50, 40)).Z)));
        Assert.False(loc.Equals(new object()));
    }

    [Fact]
    public void EqualLocationsHashAlike()
    {
        Placement l0 = Placement.At(new Point3D(0, 1, 2), Angle.FromDegrees((new Vector3D(3, 4, 5)).X), Angle.FromDegrees((new Vector3D(3, 4, 5)).Y), Angle.FromDegrees((new Vector3D(3, 4, 5)).Z));
        for (int i = 1; i < 8; i++)
        {
            for (int j = 1; j < 8; j++)
            {
                Placement l1 = Placement.At(new Point3D(l0.Origin.X + 1.0 / Math.Pow(10, i), l0.Origin.Y, l0.Origin.Z), Angle.FromDegrees((new Vector3D(l0.Orientation.X + 1.0 / Math.Pow(10, j), l0.Orientation.Y, l0.Orientation.Z)).X), Angle.FromDegrees((new Vector3D(l0.Orientation.X + 1.0 / Math.Pow(10, j), l0.Orientation.Y, l0.Orientation.Z)).Y), Angle.FromDegrees((new Vector3D(l0.Orientation.X + 1.0 / Math.Pow(10, j), l0.Orientation.Y, l0.Orientation.Z)).Z));
                // The layer's equality, rounded to five places (IsNear), and its comparer agree
                Assert.Equal(l0.IsNear(l1) ? 1 : 2, new HashSet<Placement>(PlacementComparer.Near) { l0, l1 }.Count);
            }
        }
    }

    [Fact]
    public void Negate()
    {
        // A placement turned over: the same origin, Z reversed (was the unary minus of Location)
        Placement negated = Turned(Placement.At(new Point3D(1, 2, 3), Angle.FromDegrees((new Vector3D(0, 35, 127)).X), Angle.FromDegrees((new Vector3D(0, 35, 127)).Y), Angle.FromDegrees((new Vector3D(0, 35, 127)).Z)));
        Check.AlmostEqual(new Point3D(1, 2, 3), negated.Origin, 5);
        Check.AlmostEqual(new Vector3D(180, -35, -127), negated.Orientation, 5);
    }

    [Fact]
    public void Intersect()
    {
        // The end of the line (0,0,0)-(1,1,1), pointing along it
        Placement l1 = Placement.FromFrame(Frame3D.At(Axis3D.FromPoints(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).WithOrigin(new Point3D(1, 1, 1)).Origin, zDirection: Axis3D.FromPoints(new Point3D(0, 0, 0), new Point3D(1, 1, 1)).WithOrigin(new Point3D(1, 1, 1)).Direction));
        Placement l0 = l1.WithOrigin(new Point3D(0, 0, 0));
        Assert.Null(l0.Intersect(l1));
        Assert.Equal(l1, l1.Intersect(l1));

        Check.AlmostEqual(new Point3D(1, 1, 1), Assert.IsType<Point3D>(l1.Intersect(new Point3D(1, 1, 1))), 5);
        Assert.Equal(l1, Assert.IsType<Placement>(l1.Intersect(Axis3D.Through(new Point3D(0.5, 0.5, 0.5), new Vector3D(1, 1, 1)))));

        Frame3D p = Frame3D.XY.Rotated(Angle.FromDegrees((new Vector3D(45, 0, 0)).X), Angle.FromDegrees((new Vector3D(45, 0, 0)).Y), Angle.FromDegrees((new Vector3D(45, 0, 0)).Z)).ShiftOrigin(new Point3D(1, 0, 0));
        Placement l = Placement.At(new Point3D(1, 0, 0)) * Placement.Rotation(new Axis3D(Point3D.Origin, (new Vector3D(1, 0, 0)).ToDirection()), Angle.FromDegrees(45));
        Placement i = Assert.IsType<Placement>(l.Intersect(p));
        Check.AlmostEqual(new Point3D(1, 0, 0), i.Origin, 5);
        Check.AlmostEqual(l.Orientation, i.Orientation, 5);
    }

    [Fact]
    public void Pos()
    {
        Check.Near(new Point3D(1, 2, 3), Placement.Translation(1, 2, 3).Origin);
        Check.Near(new Point3D(1, 2, 3), Placement.At(new Point3D(1, 2, 3)).Origin);
        Check.Near(new Point3D(1, 2, 3), Placement.Translation(1, 2, 3).Origin);
        Check.Near(new Point3D(1, 2, 3), Placement.At(new Point3D(1, 2, 3)).Origin);
    }

    [Fact]
    public void Center() => Check.Near(new Point3D(2, 4, 8), Placement.At(new Point3D(2, 4, 8), Angle.FromDegrees((new Vector3D(1, 2, 3)).X), Angle.FromDegrees((new Vector3D(1, 2, 3)).Y), Angle.FromDegrees((new Vector3D(1, 2, 3)).Z)).Origin);

    [Fact]
    public void Mirror()
    {
        Placement mirrored = Placement.At(new Point3D(10, 0, 5), Angle.FromDegrees((new Vector3D(30, 45, 60)).X), Angle.FromDegrees((new Vector3D(30, 45, 60)).Y), Angle.FromDegrees((new Vector3D(30, 45, 60)).Z)).Mirrored(Frame3D.YZ);
        Check.Near(new Point3D(-10, 0, 5), mirrored.Origin);

        // Still right-handed
        Frame3D plane = mirrored.Frame;
        Assert.True(plane.XDirection.ToVector().Cross(plane.YDirection).Dot(plane.ZDirection) > 0.999);
    }

    [Fact]
    public void SameInstanceSharesOcctIdentity()
    {
        // OCCT compares locations by identity: copies of one Location share it, separate equal ones don't
        Placement loc = Placement.At(new Point3D(1, 2, 3));
        var a = loc;
        var b = loc;
        var c = Placement.At(new Point3D(1, 2, 3));
        Assert.True(a.IsEqual(b));
        Assert.False(a.IsEqual(c));
    }
    static Placement Turned(Placement placement) => Placement.FromFrame(placement.Frame.Reversed());
}

public class RotationTests
{
    [Fact]
    public void Parameters()
    {
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)).Orientation, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30)).Orientation, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30), EulerSequence.IntrinsicXYZ).Orientation, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees((new Vector3D(10, 20, 30)).X), Angle.FromDegrees((new Vector3D(10, 20, 30)).Y), Angle.FromDegrees((new Vector3D(10, 20, 30)).Z)).Orientation, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees(10), Angle.FromDegrees(20), Angle.FromDegrees(30), EulerSequence.IntrinsicXYZ).Orientation, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees((new Vector3D(30, 20, 10)).X), Angle.FromDegrees((new Vector3D(30, 20, 10)).Y), Angle.FromDegrees((new Vector3D(30, 20, 10)).Z), EulerSequence.ExtrinsicZYX).Orientation, 5);
        Check.AlmostEqual(new Vector3D(10, 20, 30), Placement.Rotation(Angle.FromDegrees((new Vector3D(30, 20, 10)).X), Angle.FromDegrees((new Vector3D(30, 20, 10)).Y), Angle.FromDegrees((new Vector3D(30, 20, 10)).Z), EulerSequence.ExtrinsicZYX).Orientation, 5);
    }

    [Fact]
    public void AboutAxis()
    {
        Placement r = Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(45));
        Check.AlmostEqual(new Vector3D(0, 0, 45), r.Orientation, 5);
        Check.AlmostEqual(new Vector3D(0, 0, 0), Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(0)).Orientation, 5);
    }

}
