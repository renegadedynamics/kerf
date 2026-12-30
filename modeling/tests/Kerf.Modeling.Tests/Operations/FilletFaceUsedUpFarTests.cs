using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// A fillet that uses a face up exactly, on a part turned and placed from the origin (kernel decisions 95851 and 95852). The ring between a hub's rim and its
/// bore's is as wide as the two rounds together. Between 110 and 155 m away a Boolean lost the bore's round: the part was given with that edge sharp,
/// 43.49 and 67.76 mm³ too large, valid and without a word, where 0.13.1 refused it. Volumes by Pappus.
/// </summary>
public class FilletFaceUsedUpFarTests
{
    private static readonly Alignment Standing = new(Align.Center, Align.Center, Align.Minimum);

    private static readonly Placement Turned = Placement.At(default, Angle.FromDegrees(31), Angle.FromDegrees(-17), Angle.FromDegrees(52));

    private static Part Rod(double r, double h, double z = 0) => Placement.Translation(0, 0, z) * (Part)new Cylinder(r, h, align: Standing);

    // What a round of radius s takes off a rim of radius r, the rim round a bore or round a rod
    private static double Ring(double s, double r, bool bore)
    {
        double area = s * s * (1 - Math.PI / 4), middle = s * (5.0 / 6 - Math.PI / 4) / (1 - Math.PI / 4);
        return 2 * Math.PI * (bore ? r + middle : r - middle) * area;
    }

    private static (Part Part, Edge[] Rims, double Volume) Flange(int which, Placement at)
    {
        (double d, double t, double r, double hole, int holes) = which == 0 ? (35.0, 8.0, 17.0, 3.3, 7) : (50.0, 12.0, 25.0, 2.75, 5);
        const double h = 20, wall = 3, round = wall / 2;
        double bore = r - wall;
        Part part = at * (Rod(d, t) + Rod(r, h, t) - Rod(bore, t + h) - new PolarPlacements((d + r) / 2, holes) * Rod(hole, t));
        Point3D top = at.Transform * new Point3D(0, 0, t + h);
        Edge[] rims = [.. part.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && e.ArcCenter is { } c && c.DistanceTo(top) < 1e-6)];
        Assert.Equal(2, rims.Length);
        double sharp = Math.PI * (d * d * t + r * r * h - bore * bore * (t + h) - holes * hole * hole * t);
        return (part, rims, sharp - Ring(round, r, false) - Ring(round, bore, true));
    }

    public static TheoryData<int, bool, double, double, double> Places()
    {
        var places = new TheoryData<int, bool, double, double, double>();
        foreach (int which in new[] { 0, 1 })
        {
            places.Add(which, false, 0, 0, 0);
            places.Add(which, true, 0, 0, 0);
            places.Add(which, true, 50_000, -25_000, 10_000);
            places.Add(which, true, 100_000, 0, 0);
            places.Add(which, true, 150_000, 0, 0);
            places.Add(which, true, 150_000, -75_000, 30_000);
            places.Add(which, false, 150_000, -75_000, 30_000);
            places.Add(which, true, 300_000, -150_000, 60_000);
        }
        return places;
    }

    [Theory]
    [MemberData(nameof(Places))]
    public void Both_rims_of_a_hub_rounded_to_meet(int which, bool turned, double x, double y, double z)
    {
        (Part part, Edge[] rims, double volume) = Flange(which, Placement.Translation(x, y, z) * (turned ? Turned : Placement.Identity));
        Part made = Fillet(part, rims, 1.5).Value;
        Assert.True(made.IsValid);
        Assert.Equal(volume, made.Volume, 1e-6 * volume);
        Assert.Equal(2, made.Faces().Count(f => f.GeometryKind == GeometryKind.Torus));
        Assert.Equal(part.Faces().Count + 1, made.Faces().Count); // two rounds for the ring between them
        Assert.DoesNotContain(made.Warnings, w => w.Severity == Severity.Warning);
    }

    /// <summary>What's left of a tube's wall between its two rounds is as wide as the tolerance (kernel decisions 95853 and 95854): it ran for minutes, and couldn't be cancelled.</summary>
    [Theory]
    [InlineData(3e-7, 0)]
    [InlineData(3e-7, 50_000)]
    [InlineData(3.1e-7, 50_000)]
    [InlineData(5e-7, 50_000)]
    [InlineData(3e-7, 150_000)]
    public void Rims_rounded_to_leave_next_to_nothing_between_them(double left, double away)
    {
        const double r = 18.2, bore = 15.2, h = 20;
        Placement at = Placement.Translation(away, 0, 0) * Turned;
        Part tube = at * (Rod(r, h) - Rod(bore, h));
        Point3D top = at.Transform * new Point3D(0, 0, h);
        Edge[] rims = [.. tube.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && e.ArcCenter is { } c && c.DistanceTo(top) < 1e-6)];
        double round = (r - bore - left) / 2, volume = Math.PI * (r * r - bore * bore) * h - Ring(round, r, false) - Ring(round, bore, true);
        using var stop = new CancellationTokenSource(TimeSpan.FromMinutes(2));
        using Cancellation.Scope heard = Cancellation.Use(stop.Token);
        Part made = Fillet(tube, rims, round).Value;
        Assert.True(made.IsValid);
        Assert.Equal(volume, made.Volume, 1e-6 * volume);
    }

    /// <summary>One of those refused far out that build at the origin: a foot whose ball turns about the upright edges.</summary>
    [Theory]
    [InlineData(0, 0)]
    [InlineData(1, 1.5e5)]
    public void A_square_boss_s_foot_far_out_is_what_it_is_at_the_origin(int turned, double away)
    {
        Placement at = Placement.Translation(away, -away / 2, away / 5) * (turned == 1 ? Turned : Placement.Identity);
        const double a = 20, h = 12, t = 10, r = 2;
        Part part = at * ((Part)new Box(60, 50, t, align: Standing) + Placement.Translation(0, 0, t) * (Part)new Box(a, a, h, align: Standing));
        Transform3D back = at.Inverted().Transform;
        Edge[] foot = [.. part.Edges().Where(e => new[] { e.PositionAt(0), e.PositionAt(1) }.All(p =>
            (back * p) is var q && Math.Abs(q.Z - t) < 1e-6 && Math.Max(Math.Abs(q.X), Math.Abs(q.Y)) < a / 2 + 1e-6))];
        Assert.Equal(4, foot.Length);
        Part made = Fillet(part, foot, r).Value;

        // Four straight runs, and a quarter turn of the section at each corner
        double volume = 60 * 50 * t + a * a * h + 4 * a * r * r * (1 - Math.PI / 4) + 2 * Math.PI * r * r * r * (5.0 / 6 - Math.PI / 4);
        Assert.Equal(volume, made.Volume, 1e-6 * volume);
        Assert.True(made.IsValid);
    }
}
