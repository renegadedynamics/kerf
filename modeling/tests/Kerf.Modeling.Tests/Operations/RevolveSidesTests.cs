// A revolution's two sides, and one up to a target (lane PFA, decision 81205). The profile is 5 to 10 from the axis and 4 high, so it
// sweeps 150 for each radian; up to a plane x = c, its volume is 4 times the integral of r acos(c / r)
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class RevolveSidesTests
{
    private static Sketch Profile(double from, double to, double height, double s) =>
        Placement.FromFrame(new Frame3D(new Point3D((from + to) / 2 * s, 0, 0), new Direction3D(new Vector3D(0, -1, 0)), new Direction3D(new Vector3D(1, 0, 0))))
        * new Rectangle((to - from) * s, height * s);

    private static Axis3D Z(Placement at) => Axis3D.Through(at.Frame.Origin, at.Frame.ZDirection);

    private static double Radians(double degrees) => degrees * Math.PI / 180;

    private static ModelRevolveOptions Second(double degrees) => new() { SecondAngle = Angle.FromDegrees(degrees) };

    // Up to the plane x = c: 4 times the integral from 5 to 10 of r acos(c / r)
    private static double UpTo(double c)
    {
        static double F(double r, double c) => (r * r * Math.Acos(c / r) - c * Math.Sqrt(r * r - c * c)) / 2;
        return 4 * (F(10, c) - F(5, c));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Two_sides_are_one_revolution(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * Profile(5, 10, 4, s);
        var made = Made(Revolve(profile, Z(at), Angle.FromDegrees(30), Second(50)), 150 * Radians(80) * v);
        Assert.Equal(6, made.Faces().Count);
        Assert.Equal(AssuranceClass.Exact, made.Assurance.StepClass);
        // From -50 to 30 degrees: its end faces' centers
        double[] ends = [.. made.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Area - 20 * s * s) < 1e-6 * s * s)
                                .Select(f => at.Frame.ToLocalCoordinates(f.Center())).Select(p => Math.Atan2(p.Y, p.X) * 180 / Math.PI).Order()];
        Assert.Equal(2, ends.Length);
        Assert.Equal(-50, ends[0], 6);
        Assert.Equal(30, ends[1], 6);
        Made(Revolve(profile, Z(at), Angle.FromDegrees(-30), Second(50)), 150 * Radians(80) * v);
        Made(Revolve(profile, Z(at), Angle.FromDegrees(40), new ModelRevolveOptions { BothDirections = true }), 150 * Radians(80) * v);
        // A full turn of two halves is a ring
        Assert.Equal(4, Made(Revolve(profile, Z(at), Angle.FromDegrees(180), new ModelRevolveOptions { BothDirections = true }), 300 * Math.PI * v).Faces().Count);
        Made(Revolve(profile, Z(at), Angle.FromDegrees(300), Second(59.9)), 150 * Radians(359.9) * v);
    }

    [Fact]
    public void More_than_a_turn_and_contradictions_are_misuse()
    {
        var profile = Profile(5, 10, 4, 1);
        Assert.ThrowsAny<ArgumentException>(() => Revolve(profile, Axis3D.ZAxis, Angle.FromDegrees(300), Second(60.1)));
        Assert.ThrowsAny<ArgumentException>(() => Revolve(profile, Axis3D.ZAxis, null, Second(1)));
        Assert.ThrowsAny<ArgumentException>(() => Revolve(profile, Axis3D.ZAxis, Angle.FromDegrees(10), Second(1) with { BothDirections = true }));
        Assert.ThrowsAny<ArgumentException>(() => Revolve(profile, Axis3D.ZAxis, Until.Next, new Part()));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Second(-1));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Up_to_the_faces_of_a_wall(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        var profile = at * Profile(5, 10, 4, s);
        // A wall 2 thick, x from -1 to 1, on the +y side: its near face is met first, its far one last
        var wall = at * (Placement.Translation(0, 11 * s, 0) * new Box(2 * s, 20 * s, 10 * s));
        Made(Revolve(profile, Z(at), Until.Next, wall), UpTo(1) * v, 1e-6);
        Made(Revolve(profile, Z(at), Until.Last, wall), UpTo(-1) * v, 1e-6);
        Made(Revolve(profile, Z(at), Until.Previous, wall), (300 * Math.PI - UpTo(-1)) * v, 1e-6);
        Made(Revolve(profile, Z(at), Until.First, wall), (300 * Math.PI - UpTo(1)) * v, 1e-6);
        Made(Revolve(profile, Z(at), Until.Next, wall, Second(20)), (UpTo(1) + 150 * Radians(20)) * v, 1e-6);
        Made(Revolve(profile, Z(at), Until.Next, wall, new ModelRevolveOptions { BothDirections = true }), (UpTo(1) + 300 * Math.PI - UpTo(-1)) * v, 1e-6);
    }

    [Fact]
    public void Up_to_a_loose_face_and_from_the_target_itself()
    {
        // A plane face at x = 0, y from 0 to 40: a quarter turn
        Shape face = Placement.FromFrame(Frame3D.At(new Point3D(0, 20, 0), zDirection: new Vector3D(1, 0, 0))) * new Rectangle(40, 40).Faces()[0];
        Made(Revolve(Profile(5, 10, 4, 1), Axis3D.ZAxis, Until.Next, face), 75 * Math.PI, 1e-6);
        // The profile on a block's face, turning away from it all round to its other side; and into it, to where it comes out
        var block = Placement.Translation(0, -6, 0) * new Box(40, 12, 10);
        Made(Revolve(Profile(5, 10, 4, 1), Axis3D.ZAxis, Until.Next, block), 150 * Math.PI, 1e-6);
    }

    [Fact]
    public void A_profile_on_the_axis()
    {
        var quarter = Placement.Translation(-10, 10, 0) * new Box(20, 20, 10);
        Made(Revolve(Profile(0, 10, 4, 1), Axis3D.ZAxis, Until.Next, quarter), 100 * Math.PI, 1e-6);
        Made(Revolve(Profile(0, 10, 4, 1), Axis3D.ZAxis, Angle.FromDegrees(20), Second(70)), 100 * Math.PI);
    }

    [Theory]
    [InlineData(20, 1.9)]     // the wall a hair too low
    [InlineData(20, 1.0)]
    [InlineData(8, 5)]        // too short to reach across it
    public void A_target_that_covers_part_of_the_profile_does_not_stop_it(double length, double top)
    {
        var wall = Placement.Translation(0, length / 2, top / 2 - 5) * new Box(2, length, top + 10);
        Refused(Revolve(Profile(5, 10, 4, 1), Axis3D.ZAxis, Until.Next, wall), ModelingDiagnostics.ExtentNotReached, "beside it");
        Refused(Revolve(Profile(5, 10, 4, 1), Axis3D.ZAxis, Until.Last, wall), ModelingDiagnostics.ExtentNotReached, "beside it");
    }

    [Fact]
    public void Other_ways_not_to_be_stopped()
    {
        var profile = Profile(5, 10, 4, 1);
        Refused(Revolve(profile, Axis3D.ZAxis, Until.Next, Placement.Translation(0, 50, 0) * new Box(2, 20, 10)), ModelingDiagnostics.ExtentNotReached);
        var holed = (Placement.Translation(0, 11, 0) * new Box(2, 20, 10)).Subtract(Placement.FromFrame(Frame3D.At(new Point3D(0, 7.5, 0), zDirection: new Vector3D(1, 0, 0))) * new Cylinder(1, 10)).Value;
        Refused(Revolve(profile, Axis3D.ZAxis, Until.Next, holed), ModelingDiagnostics.ExtentNotReached, "hole");
        // The profile half in the target
        Refused(Revolve(profile, Axis3D.ZAxis, Until.Next, Placement.Translation(5, 0, 0) * new Box(5, 5, 10)), ModelingDiagnostics.ExtentNotReached, "partly inside");
        // Both ways to the last face: each runs through the wall the other stopped at
        Refused(Revolve(profile, Axis3D.ZAxis, Until.Last, Placement.Translation(0, 11, 0) * new Box(2, 20, 10), new ModelRevolveOptions { BothDirections = true }), ModelingDiagnostics.RevolveFailed);
        Refused(Revolve(profile, Axis3D.ZAxis, Until.Next, Placement.Translation(0, 11, 0) * new Box(2, 20, 10), Second(300)), ModelingDiagnostics.RevolveFailed, "full turn");
        Refused(Revolve(new Line(new Point3D(5, 0, 0), new Point3D(10, 0, 0)), Axis3D.ZAxis, Until.Next, new Box(1, 1, 1)), ModelingDiagnostics.NoFaces);
    }
}
