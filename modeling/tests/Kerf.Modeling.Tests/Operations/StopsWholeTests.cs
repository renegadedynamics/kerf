// The third review's findings on where an extrusion and a rib stop (lane PFA, decisions 87201 to 87203): domes and bowls whose pole has no normal, and what is kept
// and what is dropped being the whole of the way there. Truths are sums over rays or worked by hand
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class StopsWholeTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // ---- Domes and bowls ----

    // What a spline from the axis, turned about it, is the top (or the underside) of: a body between it and a flat 20 (or 32) up
    private static (Part Body, Func<double, double> Height) Spun(Point3D[] points, double flat)
    {
        var curve = new Spline(points).Edges()[0];
        var (from, to) = (points[0], points[^1]);
        var section = FaceExtensions.MakeFromWires(WireExtensions.MakeWire([curve, .. new Polyline([to, P(to.X, 0, flat), P(0, 0, flat), from]).Edges()]), null, null);
        var at = Enumerable.Range(0, 20001).Select(i => curve.PositionAt(i / 20000.0)).ToArray();
        return (Revolve(section, Axis3D.ZAxis).ValueOrFailure(), radius =>
        {
            int i = Array.FindIndex(at, p => p.X >= radius);
            return i <= 0 ? at[0].Z : at[i - 1].Z + (at[i].Z - at[i - 1].Z) * (radius - at[i - 1].X) / (at[i].X - at[i - 1].X);
        });
    }

    // Over a rectangle, the mean height at a radius from the axis
    private static double Mean(double length, double width, double x, Func<double, double> height)
    {
        const int n = 160;
        double total = 0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                total += height(Math.Sqrt(Math.Pow(x + length * ((i + 0.5) / n - 0.5), 2) + Math.Pow(width * ((j + 0.5) / n - 0.5), 2)));
        return total / (n * n);
    }

    public static TheoryData<string, double> Poles => new() { { "bowl", 0 }, { "bowl", 1.5 }, { "dome", 0 }, { "dome", 1.5 }, { "point", 0 }, { "point", -1.5 } };

    [Theory, MemberData(nameof(Poles))]
    public void Up_to_a_spun_dome_or_bowl_over_its_pole(string kind, double x)
    {
        // Its lowest or highest point on the axis, or a point like a pencil's there
        var (body, height) = kind switch
        {
            "bowl" => Spun([P(0, 0, 20), P(3, 0, 20.5), P(6, 0, 22), P(10, 0, 26)], 32),
            "dome" => Spun([P(0, 0, 25), P(3, 0, 24.5), P(6, 0, 23), P(10, 0, 20)], 32),
            _ => Spun([P(0, 0, 20), P(3, 0, 23), P(6, 0, 24), P(10, 0, 25)], 32),
        };
        var profile = Placement.Translation(x, 0, 0) * new Rectangle(6, 4);
        foreach (var target in new[] { body, (Part)body.Mirrored(Frame3D.YZ) })
        {
            Is(Extrude(profile, Until.Next, target), 24 * Mean(6, 4, x, height));
            Is(Extrude(profile, Until.Last, target), 24 * 32);
            // From above: its flat top, and through to the spun side
            var above = Placement.Translation(x, 0, 60) * new Rectangle(6, 4);
            Is(Extrude(above, Until.Previous, target), 24 * 28);
            Is(Extrude(above, Until.First, target), 24 * (60 - Mean(6, 4, x, height)));
        }
    }

    [Fact]
    public void A_rib_onto_a_spun_dome()
    {
        var (dome, height) = Spun([P(0, 0, 25), P(3, 0, 24.5), P(6, 0, 23), P(10, 0, 20)], 10);
        var ribbed = Rib(dome, new Line(P(-5, 0, 30), P(5, 0, 30)), new Vector3D(0, 0, -1), 1);
        Is(ribbed, dome.Volume + 10 * (30 - Mean(10, 1, 0, height)));
    }

    private static void Is(Result<Part> result, double volume, double relative = 1e-4)
    {
        Assert.True(result.IsSuccess, result.IsFailure ? result.Error!.Message : "");
        Assert.True(result.Value.IsValid);
        Assert.True(Math.Abs(result.Value.Volume - volume) <= relative * volume, $"expected {volume:R}, was {result.Value.Volume:R}");
    }

    // ---- Kept and dropped are the whole ----

    [Theory, InlineData(1.0), InlineData(0.01), InlineData(0.001)]
    public void A_corner_of_the_profile_inside_the_target_is_never_left_out(double deep)
    {
        var target = (Part)(Placement.Translation(15 - deep, 13 - deep, 0) * new Box(20, 20, 2) + Placement.Translation(0, 0, 10) * new Box(60, 60, 2));
        var made = Extrude(new Rectangle(10, 6), Until.Next, target);
        Assert.True(made.IsFailure, made.IsSuccess ? $"{made.Value.Volume:R}" : "");
    }

    [Fact]
    public void A_strip_under_a_small_undercut_is_right_or_refused()
    {
        // A slab whose underside is one long spline with a fold in it. The kernel's cut loses where the strip crosses it, and says only that it was made again
        Point3D[] under = 
        [
            P(-30, 0, 20), P(-26, 0, 19.980283540897204), P(-22, 0, 20.01846484037045), P(-18, 0, 20.009048113463933),
            P(-14, 0, 19.997788833350775), P(-10, 0, 19.99444368385451), P(-6, 0, 19.989736400605057), P(-2, 0, 19.981730197594377),
            P(-0.405085073515037, 0, 20), P(-0.10249886056645788, 0, 19.975973051026532), P(0.09329221840026977, 0, 19.9279191530796), P(0.11109140739724499, 0, 19.9098989413495),
            P(-0.08469967156948266, 0, 19.879865255132668), P(-0.06690048257250741, 0, 19.843824831672467), P(0.21788654137909647, 0, 19.8558383061592), P(0.5738703213186013, 0, 19.9279191530796),
            P(3.5738703213186014, 0, 20), P(7.573870321318601, 0, 20), P(11.573870321318601, 0, 20), P(15.573870321318601, 0, 20),
            P(19.5738703213186, 0, 20), P(23.5738703213186, 0, 20), P(27.5738703213186, 0, 20), P(30, 0, 20),
        ];
        var section = FaceExtensions.MakeFromWires(WireExtensions.MakeWire([new Spline(under).Edges()[0], .. new Polyline([P(30, 0, 20), P(30, 0, 30), P(-30, 0, 30), P(-30, 0, 20)]).Edges()]), null, null);
        var slab = Extrude(section, 30, new ModelExtrudeOptions { BothDirections = true }).ValueOrFailure();
        var made = Extrude(Placement.Rotation(Axis3D.ZAxis, Angle.FromRadians(-0.22641205267347958)) * new Rectangle(40, 0.04691159893351758), Until.Next, slab);
        if (made.IsSuccess)
            Is(made, 37.5169, 1e-4);
    }

    private static Part Placed(Part part, double x, double y, double z, double ax, double ay, double az) =>
        (Part)(Placement.FromFrame(Frame3D.At(P(x, y, z), zDirection: new Vector3D(ax, ay, az).Normalized())) * part);

    // The random scenes that came out wrong or invalid: a disc under (or over) a round target, with small ones tilted beside it
    public static TheoryData<int, Until, double, double> Scenes => new()
    {
        { 149, Until.Last, 3.05131241, 568.447159 }, { 40, Until.Previous, 1.99019467, 564.63231 }, { 40, Until.First, 1.99019467, 589.5064 },
        { 82, Until.First, 1.84860701, 527.467319 }, { 161, Until.Last, 1.29657308, 84.7320622 }, { 224, Until.First, 3.08419158, 1409.97092 },
        { 161, Until.Previous, 1.29657308, 232.148151 }, { 224, Until.Next, 3.08419158, 383.043652 },
    };

    [Theory, MemberData(nameof(Scenes))]
    public void Past_a_round_target_with_tilted_obstacles_it_is_right_and_valid_or_refused(int scene, Until until, double radius, double volume)
    {
        Part target = scene switch
        {
            149 => Placed(new Sphere(4.56682708), 0, 0, 15.0647209, -0.29567272, -0.526490383, 0.797110732)
                   + Placed(new Cone(1.18263704, 0, 2.36527408), -2.48056623, 0.719148708, 22.2979488, -0.500345812, -0.835025778, 0.228879922),
            40 => Placed(new Cone(1.99019467, 1.14257593, 3), 0, 0, 14.2169384, 0, 0, 1)
                  + Placed(new Box(0.641518307, 1.28303661, 0.641518307), -2.75627655, -0.453117721, 12.9445916, 0.367125737, 0.0656409624, 0.927852336)
                  + Placed(new Sphere(1.19304287), 1.71653338, -1.76184992, 12.2130975, -0.601885624, 0.0491651618, -0.797067427),
            82 => Placed(new Cone(2.73199629, 0.210245749, 3), 0, 0, 14.0665427, 0, 0, 1)
                  + Placed(new Sphere(1.61853284), -1.06269957, -1.68407541, 7.41929168, 0.6818399, -0.218752376, 0.69802704),
            161 => Placed(new Sphere(2.40452419), 0, 0, 12.7360364, 0.816470485, 0.560009624, 0.140588647)
                   + Placed(new Cone(0.468096895, 0, 0.93619379), -0.485264579, 2.1775281, 9.16318732, 0.669494562, -0.0517496343, -0.741012151)
                   + Placed(new Sphere(1.67918861), 1.38920969, 1.50579733, 18.189164, 0.398725252, 0.917070243, -0.000585614992),
            _ => Placed(new Cylinder(3.08419158, 3), 0, 0, 14.5104429, 0, 0, 1)
                 + Placed(new Cone(0.463815007, 0, 0.927630013), 1.55312267, -2.96599561, 23.2025982, 0.751745465, -0.542239348, -0.375306868)
                 + Placed(new Sphere(1.27922069), -3.11024789, 1.76665711, 8.88201268, -0.703482145, -0.119479305, 0.700598007),
        };
        var made = Extrude(Placement.Translation(0, 0, until is Until.Previous or Until.First ? 60 : 0) * new Circle(radius), until, target);
        // Right answers that were refused, until lines along the way could vouch for them
        if ((scene, until) is (161, Until.Previous) or (224, Until.Next))
            Assert.True(made.IsSuccess);
        if (made.IsFailure)
            Assert.Contains(made.Error!.Code, new[] { ModelingDiagnostics.ExtrudeFailed, ModelingDiagnostics.ExtentNotReached });
        else
            Is(made, volume, 1e-4);
    }

    // ---- Askew, thin and free-form (the fourth review) ----

    [Fact]
    public void Askew_up_to_the_last_what_stands_to_the_side_counts()
    {
        // A loose ball past the disc, on the way but not over the profile
        var way = new ModelExtrudeOptions { Direction = new Direction3D(0, -0.4, 1) };
        var target = (Part)(Placement.Translation(0, -7.6, 19) * new Cylinder(8, 3) + Placement.Translation(0, -10.8, 27) * new Sphere(0.4));
        // Over the ball's round of 0.4 the way goes on from the disc's top, at 20.5, to the ball's back
        Is(Extrude(new Rectangle(8, 2), Until.Last, target, way), 331.652712, 1e-5);
        // A plate past a slab: 8 up, and over the plate's shadow to its top or its far side
        foreach (var z in new[] { 20, 30 })
        {
            var plates = (Part)(Placement.Translation(0, -6, 7) * new Box(60, 60, 2) + Placement.Translation(0, -z * 0.7, z) * new Box(3, 3, 2));
            Is(Extrude(new Rectangle(4, 4), Until.Last, plates, new ModelExtrudeOptions { Direction = new Direction3D(0, -0.7, 1) }), z == 20 ? 280.914286 : 400.914286, 1e-6);
            Is(Extrude(new Rectangle(4, 4), Until.First, plates, new ModelExtrudeOptions { Direction = new Direction3D(0, 0.7, -1) }), z == 20 ? 280.914286 : 400.914286, 1e-6);
        }
    }

    [Theory, InlineData(0.005, 0.0015), InlineData(0.005, 0.01), InlineData(0.005, 0.03), InlineData(0.01, 0.0015), InlineData(0.01, 0.01), InlineData(0.01, 0.03), InlineData(1, 0.0015)]
    public void A_strip_a_few_hundred_tolerances_wide_past_a_ball_is_right_or_refused(double size, double width)
    {
        // The ball is beside the middle of the strip, which passes over 1.4 to 3.9 of it: the cut took no notice of it, and said nothing
        var target = ((Part)(Placement.Translation(0, 0, 41) * new Box(120, 120, 2) + Placement.Translation(4.3880862, -1.11661281, 19.1699826) * new Sphere(2.04987051))).Scaled(size, P(0, 0, 0));
        var strip = Placement.Rotation(Axis3D.ZAxis, Angle.FromRadians(2.95389328)) * new Rectangle(40 * size, width * size);
        // Along the middle line the ball hides what is over its underside
        var (sin, cos) = Math.SinCos(2.95389328);
        double sum = 0;
        const int n = 200000;
        for (int i = 0; i < n; i++)
        {
            var a = 40 * ((i + 0.5) / n - 0.5);
            var left = 2.04987051 * 2.04987051 - Math.Pow(a * cos - 4.3880862, 2) - Math.Pow(a * sin + 1.11661281, 2);
            sum += left > 0 ? 19.1699826 - Math.Sqrt(left) : 40;
        }
        var made = Extrude(strip, Until.Next, target);
        if (made.IsSuccess)
            Is(made, sum / n * 40 * width * size * size * size, 2e-4);
        else
            Assert.Equal(ModelingDiagnostics.ExtrudeFailed, made.Error!.Code);
    }

    [Fact]
    public void A_free_form_face_that_may_have_an_undercut_is_warned_of()
    {
        // A prism on a spline: one that waves, and one that turns up like a quarter of a round, all but along the way at its end
        static Part Under(double to, params Point3D[] points) => Extrude(FaceExtensions.MakeFromWires(WireExtensions.MakeWire([new Spline(points).Edges()[0],
            .. new Polyline([points[^1], P(to, 0, 40), P(points[0].X, 0, 40), points[0]]).Edges()]), null, null), 30, new ModelExtrudeOptions { BothDirections = true }).ValueOrFailure();
        var waved = Extrude(new Rectangle(30, 4), Until.Next, Under(30, P(-30, 0, 20), P(-10, 0, 22), P(10, 0, 18), P(30, 0, 20)));
        Assert.True(waved.IsSuccess);
        Assert.DoesNotContain(waved.Diagnostics, d => d.Code == ModelingDiagnostics.ExtentSampled);
        // Nor of a dome over its pole, where it has no normal
        Assert.DoesNotContain(Extrude(new Rectangle(6, 4), Until.Next, Spun([P(0, 0, 20), P(3, 0, 20.5), P(6, 0, 22), P(10, 0, 26)], 32).Body).Diagnostics, d => d.Code == ModelingDiagnostics.ExtentSampled);
        var quarter = Enumerable.Range(0, 9).Select(i => P(10 * Math.Sin(i * Math.PI / 16), 0, 30 - 10 * Math.Cos(i * Math.PI / 16))).ToArray();
        var steep = Extrude(Placement.Translation(5.995, 0, 0) * new Rectangle(8, 4), Until.Next, Under(10, quarter));
        Is(steep, 4 * (8 * 30 - (Quarter(9.995) - Quarter(1.995))), 1e-4);
        Assert.Contains(steep.Diagnostics, d => d.Code == ModelingDiagnostics.ExtentSampled);

        // Under the round of 10, from its axis to x
        static double Quarter(double x) => (x * Math.Sqrt(100 - x * x) + 100 * Math.Asin(x / 10)) / 2;
    }

    // ---- A face given alone ----

    [Fact]
    public void A_grooves_face_alone_ends_an_extrusion_on_its_own_side()
    {
        var rod = (Part)(Placement.FromFrame(Frame3D.At(P(0, 0, 20), zDirection: new Vector3D(0, 1, 0))) * new Cylinder(10, 60));
        Face Round(Part part) => part.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        // Over the groove's middle, 20 up at its axis and 10 across: over a profile 10 by 6
        var over = 6 * (5 * Math.Sqrt(75) + 100 * Math.Asin(0.5));
        var extend = new ModelExtrudeOptions { ExtendTarget = true };
        foreach (var from in new[] { -10.0, 50 })
        {
            // A groove whose face the profile meets, and one 50 along that it misses
            var groove = Round((Part)(Placement.Translation(0, from < 0 ? 0 : 55, 30) * new Box(40, from < 0 ? 20 : 10, 20)) - (Part)(Placement.Translation(0, from < 0 ? 0 : 55, 0) * rod));
            foreach (var until in new[] { Until.Next, Until.Last })
                Is(Extrude(new Rectangle(10, 6), until, groove, extend), 1200 + over, 1e-6);
        }
        // All of a rod's face has both
        var whole = Round((Part)(Placement.Translation(0, 100, 0) * rod));
        Is(Extrude(new Rectangle(10, 6), Until.Next, whole, extend), 1200 - over, 1e-6);
        Is(Extrude(new Rectangle(10, 6), Until.Last, whole, extend), 1200 + over, 1e-6);
    }

    // ---- Records ----

    [Fact]
    public void Round_and_holed_profiles_up_to_a_target_are_recorded()
    {
        var slab = (Part)(Placement.Translation(0, 0, 7) * new Box(40, 20, 2));
        var both = new ModelExtrudeOptions { BothDirections = true };
        foreach (var (profile, inside) in new (Sketch, int)[] { (new Circle(3), 1), (new Rectangle(10, 6) - new Circle(1), 5) })
        {
            foreach (var until in new[] { Until.Next, Until.Last })
            {
                var made = Extrude(profile, until, slab).ValueOrFailure();
                Assert.Equal(made.Faces().Count - 1, made.Faces(Select.New).ValueOrFailure().Count);
                Assert.Equal(made.Edges().Count - inside, made.Edges(Select.New).ValueOrFailure().Count);
            }
            var twice = Extrude(profile, Until.Next, slab + (Part)(Placement.Translation(0, 0, -7) * new Box(40, 20, 2)), both).ValueOrFailure();
            Assert.Equal(twice.Faces().Count, twice.Faces(Select.New).ValueOrFailure().Count);
        }
    }
}
