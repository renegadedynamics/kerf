// An extrusion's two sides, start and end offsets (lane PFA, decisions 81203 and 81204), against volumes and extents worked by hand
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class ExtrudeSidesTests
{
    // A w x h rectangle extruded by length, its sides narrowing at the angle: the integral of (w - 2 z tan)(h - 2 z tan)
    private static double Frustum(double w, double h, double length, double degrees)
    {
        var d = length * Math.Tan(degrees * Math.PI / 180);
        return length * (w * h - (w + h) * d + 4 * d * d / 3);
    }

    // How far a part reaches along the world's Z: its lowest and highest vertices
    private static (double Low, double High) Reach(Part part, Placement at)
    {
        var heights = part.Vertices().Select(v => at.Frame.ToLocalCoordinates(v.Point).Z).ToList();
        return (heights.Min(), heights.Max());
    }

    private static void Reaches(Part part, Placement at, double low, double high, double scale)
    {
        var (l, h) = Reach(part, at);
        Assert.True(Math.Abs(l - low) <= 1e-9 * scale + 2e-11 * 1e2, $"low {l:R}, expected {low:R}");
        Assert.True(Math.Abs(h - high) <= 1e-9 * scale + 2e-11 * 1e2, $"high {h:R}, expected {high:R}");
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Two_sides_are_one_prism(string world)
    {
        var (s, at) = Of(world);
        var made = Made(Extrude(at * new Rectangle(40 * s, 30 * s), 7 * s, new ModelExtrudeOptions { SecondAmount = 3 * s }), 12000 * s * s * s);
        Assert.Equal((6, 12, 8), (made.Faces().Count, made.Edges().Count, made.Vertices().Count));
        Reaches(made, at, -3 * s, 7 * s, s);
        Assert.Equal(AssuranceClass.Exact, made.Assurance.StepClass);
        // The first side the other way, by its sign: the second then runs along the normal
        Reaches(Made(Extrude(at * new Rectangle(40 * s, 30 * s), -7 * s, new ModelExtrudeOptions { SecondAmount = 3 * s }), 12000 * s * s * s), at, -7 * s, 3 * s, s);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void Each_side_takes_its_own_taper(string world)
    {
        var (s, at) = Of(world);
        var options = new ModelExtrudeOptions { SecondAmount = 6 * s, Taper = Angle.FromDegrees(10), SecondTaper = Angle.FromDegrees(-5) };
        var made = Made(Extrude(at * new Rectangle(40 * s, 30 * s), 9 * s, options), (Frustum(40, 30, 9, 10) + Frustum(40, 30, 6, -5)) * s * s * s, 1e-6);
        Reaches(made, at, -6 * s, 9 * s, s);
        // One side straight, the other tapered; and the first's taper the second's where none is given
        Made(Extrude(at * new Rectangle(40 * s, 30 * s), 9 * s, options with { Taper = default }), (10800 + Frustum(40, 30, 6, -5)) * s * s * s, 1e-6);
        Made(Extrude(at * new Rectangle(40 * s, 30 * s), 9 * s, options with { SecondTaper = null }), (Frustum(40, 30, 9, 10) + Frustum(40, 30, 6, 10)) * s * s * s, 1e-6);
    }

    [Fact]
    public void Both_directions_take_two_tapers() =>
        Made(Extrude(new Rectangle(40, 30), 5, new ModelExtrudeOptions { BothDirections = true, Taper = Angle.FromDegrees(5), SecondTaper = Angle.FromDegrees(20) }),
             Frustum(40, 30, 5, 5) + Frustum(40, 30, 5, 20), 1e-6);

    [Fact]
    public void A_second_side_whose_taper_collapses_it_is_refused_and_one_just_short_builds()
    {
        // 30 wide narrows to nothing at 15 / tan 45 = 15
        var options = new ModelExtrudeOptions { SecondTaper = Angle.FromDegrees(45) };
        var refused = Extrude(new Rectangle(40, 30), 5, options with { SecondAmount = 15.1 });
        Assert.True(refused.IsFailure);
        Assert.Equal(ModelingDiagnostics.TaperChangesShape, refused.Error!.Code);
        Made(Extrude(new Rectangle(40, 30), 5, options with { SecondAmount = 14.9 }), 6000 + Frustum(40, 30, 14.9, 45), 1e-6);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_start_offset_moves_where_it_starts(string world)
    {
        var (s, at) = Of(world);
        var profile = at * new Rectangle(4 * s, 3 * s);
        Reaches(Made(Extrude(profile, 5 * s, new ModelExtrudeOptions { StartOffset = 2 * s }), 60 * s * s * s), at, 2 * s, 7 * s, s);
        Reaches(Made(Extrude(profile, 5 * s, new ModelExtrudeOptions { StartOffset = -2 * s }), 60 * s * s * s), at, -2 * s, 3 * s, s);
        Reaches(Made(Extrude(profile, -5 * s, new ModelExtrudeOptions { StartOffset = 2 * s, SecondAmount = s }), 72 * s * s * s), at, -3 * s, 3 * s, s);
        Reaches(Made(Extrude(profile, 5 * s, new ModelExtrudeOptions { StartOffset = 2 * s, BothDirections = true }), 120 * s * s * s), at, -3 * s, 7 * s, s);
        Reaches(Made(Extrude(profile, 2 * s, new ModelExtrudeOptions { StartOffset = 2 * s, Taper = Angle.FromDegrees(10) }), Frustum(4, 3, 2, 10) * s * s * s, 1e-6), at, 2 * s, 4 * s, s);
    }

    [Fact]
    public void Rounded_corners_are_found_from_a_start_offset()
    {
        var profile = new Rectangle(40, 30);
        var options = new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), TaperCorners = TaperCorners.Rounded, RoundedCorners = [.. profile.Vertices().Take(1)] };
        var plain = Extrude(profile, 5, options).Value;
        Made(Extrude(profile, 5, options with { StartOffset = 3 }), plain.Volume, 1e-9);
    }

    // A slab whose underside is a plane tilted about Y, at height + slope x over the origin
    private static Part SlabOver(double height, double slope, double size, double s)
    {
        var under = Frame3D.At(new Point3D(0, 0, height * s), zDirection: new Vector3D(-slope, 0, 1));
        return Placement.FromFrame(under) * (Placement.Translation(0, 0, 5 * s) * new Box(size * s, size * s, 10 * s));
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void An_end_offset_stops_short_of_or_past_a_tilted_face(string world)
    {
        var (s, at) = Of(world);
        var target = at * SlabOver(20, 0.25, 200, s);
        var profile = at * new Rectangle(4 * s, 6 * s);
        // Centered under the slope, the mean height is 20
        Made(Extrude(profile, Until.Next, target), 24 * 20 * s * s * s, 1e-6);
        Made(Extrude(profile, Until.Next, target, new ModelExtrudeOptions { EndOffset = 2.5 * s }), 24 * 22.5 * s * s * s, 1e-6);
        Made(Extrude(profile, Until.Next, target, new ModelExtrudeOptions { EndOffset = -2.5 * s }), 24 * 17.5 * s * s * s, 1e-6);
        Made(Extrude(profile, Until.Next, target, new ModelExtrudeOptions { SecondAmount = 3 * s }), 24 * 23 * s * s * s, 1e-6);
        Made(Extrude(profile, Until.Next, target, new ModelExtrudeOptions { StartOffset = 3 * s }), 24 * 17 * s * s * s, 1e-6);
        // Its nearest is at x = -2, 19.5 up: short of it by a hair less builds, by a hair more doesn't, and the limit says so
        Made(Extrude(profile, Until.Next, target, new ModelExtrudeOptions { EndOffset = -19.4 * s }), 24 * 0.6 * s * s * s, 1e-4);
        var limit = Refused(Extrude(profile, Until.Next, target, new ModelExtrudeOptions { EndOffset = -19.6 * s }), ModelingDiagnostics.ExtentNotReached, "from the profile");
        Assert.InRange(limit!.Value, -19.5 * s, -19.49 * s);
    }

    [Fact]
    public void An_end_offset_carries_a_curved_face_with_it()
    {
        // Up to the underside of a ball of radius 10 centred 30 up: a disc of radius 6 sees z = 30 - sqrt(100 - r^2)
        var ball = Placement.Translation(0, 0, 30) * new Sphere(10);
        var under = Math.PI * 36 * 30 - 2 * Math.PI / 3 * (1000 - 512);
        Made(Extrude(new Circle(6), Until.Next, ball), under, 1e-6);
        Made(Extrude(new Circle(6), Until.Next, ball, new ModelExtrudeOptions { EndOffset = 1 }), under + 36 * Math.PI, 1e-6);
        Made(Extrude(new Circle(6), Until.Next, ball, new ModelExtrudeOptions { EndOffset = -1 }), under - 36 * Math.PI, 1e-6);
        Made(Extrude(new Circle(6), Until.Last, ball, new ModelExtrudeOptions { EndOffset = -1 }),
             Math.PI * 36 * 29 + 2 * Math.PI / 3 * (1000 - 512), 1e-6);
        // From above, the other way
        Made(Extrude(Placement.Translation(0, 0, 60) * new Circle(6), Until.Previous, ball, new ModelExtrudeOptions { EndOffset = 1 }), under + 36 * Math.PI, 1e-6);
    }

    [Theory]
    [InlineData(1.9)]   // half covered, and a sliver uncovered
    [InlineData(0)]
    public void A_face_that_covers_part_of_the_profile_does_not_stop_it(double edge)
    {
        var target = Placement.Translation(edge - 50, 0, 20) * new Box(100, 100, 10);
        Refused(Extrude(new Rectangle(4, 6), Until.Next, target, new ModelExtrudeOptions { EndOffset = 1 }), ModelingDiagnostics.ExtentNotReached, "only part");
        Refused(Extrude(new Rectangle(4, 6), Until.Next, target, new ModelExtrudeOptions { SecondAmount = 1 }), ModelingDiagnostics.ExtentNotReached, "only part");
        // A hair more than covered builds
        Made(Extrude(new Rectangle(4, 6), Until.Next, Placement.Translation(2.001 - 50, 0, 20) * new Box(100, 100, 10), new ModelExtrudeOptions { EndOffset = 1 }), 24 * 16);
    }

    [Fact]
    public void A_target_with_a_hole_over_the_profile_does_not_stop_it()
    {
        var holed = (Placement.Translation(0, 0, 20) * new Box(100, 100, 10)).Subtract(Placement.Translation(0, 0, 20) * new Cylinder(1, 30)).Value;
        Refused(Extrude(new Rectangle(4, 6), Until.Next, holed, new ModelExtrudeOptions { SecondAmount = 1 }), ModelingDiagnostics.ExtentNotReached, "hole in it");
    }

    [Fact]
    public void Options_that_contradict_are_misuse()
    {
        var profile = new Rectangle(4, 3);
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, 1, new ModelExtrudeOptions { SecondAmount = 1, BothDirections = true }));
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, 1, new ModelExtrudeOptions { SecondTaper = Angle.FromDegrees(3) }));
        Assert.ThrowsAny<ArgumentException>(() => Extrude(profile, 1, new ModelExtrudeOptions { EndOffset = 1 }));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelExtrudeOptions { SecondAmount = -1 });
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelExtrudeOptions { StartOffset = double.NaN });
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new ModelExtrudeOptions { EndOffset = double.PositiveInfinity });
    }
}
