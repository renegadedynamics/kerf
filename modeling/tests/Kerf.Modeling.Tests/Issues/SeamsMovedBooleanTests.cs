using Kerf.Booleans;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>
/// Booleans of curved parts whose crossing ran by a seam or a pole, or whose tools lost a crossing given together: refused, or
/// wrong with nothing said, and right made again with the seams moved, or the tools in turn (decisions 87401 to 87403 and 87407). What two
/// parts share is worked out from the shapes' formulas, with no Kerf in it.
/// </summary>
public class SeamsMovedBooleanTests
{
    private static readonly Alignment Up = new(Align.Center, Align.Center, Align.Minimum);

    private static Part At(Part part, Point3D at, Direction3D axis, Direction3D seam) =>
        (Part)(Placement.FromFrame(Frame3D.At(at, xDirection: seam, zDirection: axis)) * part);

    private static Part Oval => Extrude(new Ellipse(15, 10), 12).Value;

    /// <summary>What a pair shares, to within: its cut, union and common are all right.</summary>
    private static void AllRight(Part body, Part tool, double shared, double within)
    {
        double a = body.Volume, b = tool.Volume;
        Right(a - shared, within, body.Subtract(tool));
        Right(a + b - shared, within, body.Add(tool));
        Right(shared, within, body.Intersect(tool));
    }

    private static void Right(double volume, double within, Result<Part> made)
    {
        Assert.Equal(volume, made.Value.Volume, within);
        Assert.True(made.Value.IsValid);
        Assert.Single(made.Value.Solids());
    }

    /// <summary>Issue 234: a ball of 1 centred on the flat end of an oval bar, its pole tilted 0.02.</summary>
    [Fact]
    public void A_ball_on_an_oval_bar_s_end() =>
        AllRight(Oval, At(new Sphere(1), new Point3D(15, 0, 6), new Direction3D(0.02, 0, 1), new Direction3D(1, 0, 0)), 2.0358, 0.003);

    /// <summary>
    /// Issue 234: rings of 5 and 8 by 1 that graze an oval bar's end and its side, whose common once had a negative volume, and a
    /// ball of 5 in a ring's tube of 5, 0.5 along, all but 0.014 of it inside.
    /// </summary>
    [Fact]
    public void Rings_that_graze_an_oval_bar_and_a_ball_in_a_ring_s_tube()
    {
        AllRight(Oval, At(new Torus(5, 1), new Point3D(7.5, -2.5, 11), new Direction3D(0, 0, 1), new Direction3D(0.3, 1, 0)), 96.62314, 0.0005);
        AllRight(Oval, At(new Torus(8, 1), new Point3D(4.5, 0.25, 1), new Direction3D(0, 0, 1), new Direction3D(1, 1, 0)), 157.83620, 0.0005);
        AllRight(new Torus(20, 5), At(new Sphere(5), new Point3D(20, 0.5, 0), new Direction3D(0.1, 0, 1), new Direction3D(1, 0, 0)), 523.57879, 0.0005);
    }

    /// <summary>A ball by a round bar's seam, whose sections are fitted to 4.2e-5: right, and once refused for that (decision 87401).</summary>
    [Fact]
    public void A_ball_by_a_round_bar_s_seam()
    {
        var bar = (Part)Extrude(new Ellipse(8.791552788480908, 8.791552788480908), 12.30620652823998).Value;
        AllRight(bar, At(new Sphere(2.4670362532367403), new Point3D(8.816223151013276, 0.02888623727533671, 2.572523884319936), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 29.32132, 0.0005);
    }

    /// <summary>Issue 241: the ball 0.5 along, tilted 0.001 and 0.02.</summary>
    [Theory]
    [InlineData(0.001)]
    [InlineData(0.02)]
    public void A_ball_by_an_oval_bar_s_end(double tilt) =>
        Right(5652.8894, 0.003, Oval.Subtract(At(new Sphere(1), new Point3D(15, 0.5, 6), new Direction3D(tilt, 0, 1), new Direction3D(1, 0, 0))));

    /// <summary>Issue 242: a ball of 4 in the side of a bar of 5, its pole 0.1 and 0.001 from the bar's side.</summary>
    [Theory]
    [InlineData(0.1, 118.3605)]
    [InlineData(0.001, 113.7021)]
    public void A_ball_half_in_a_bar(double inside, double shared) =>
        AllRight(new Cylinder(5, 20), At(new Sphere(4), new Point3D(-(5 - inside), 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), shared, 0.05);

    /// <summary>Issue 248: a ring with a shank as thick as its tube.</summary>
    [Theory]
    [InlineData(8, 2, 20.6853)]
    [InlineData(12, 3, 69.8128)]
    public void A_ring_and_its_shank(double ring, double tube, double shared) =>
        AllRight(new Torus(ring, tube), At(new Cylinder(tube, 30, align: Up), new Point3D(ring, 0, 0), new Direction3D(1, 0, 0), new Direction3D(0, 0, -1)), shared, 0.03);

    /// <summary>Issue 236: a cone and a ball by its rim, alone and with a pin given together, the crossing by the ball's seam.</summary>
    [Fact]
    public void A_ball_by_a_cone_s_rim_with_a_pin()
    {
        Part cone = new Cone(10, 5, 20, align: Up), ball = At(new Sphere(5), new Point3D(-5, -5, 20), new Direction3D(1, 1, 1), new Direction3D(-1, -1, 2));
        AllRight(cone, ball, 56.689, 0.03);
        var pin = (Part)(Placement.Translation(7, 0, -15) * new Cylinder(1, 50, align: Up));
        double shared = cone.Intersect(pin).Value.Volume;
        Right(cone.Volume + ball.Volume - 56.689 + pin.Volume - shared, 0.03, cone.Add([ball, pin]));
        Right(cone.Volume - 56.689 - shared, 0.03, cone.Subtract([pin, ball]));
    }

    /// <summary>Issue 244: four ball feet given together, refused where one after another they were right.</summary>
    [Fact]
    public void Four_ball_feet_given_together()
    {
        Part box = new Cylinder(15, 30, align: Up);
        Right(22809.335, 0.05, box.Add([.. new[] { (15, 0), (0, 15), (-15, 0), (0, -15) }.Select(p => (Part)(Placement.Translation(p.Item1, p.Item2, 0) * new Sphere(5)))]));
    }

    /// <summary>The history of a union whose tools were taken one after another knows each input's faces (decision 87402).</summary>
    [Fact]
    public void The_history_runs_through_the_tools_taken_in_turn()
    {
        Shape cone = new Cone(10, 5, 20, align: Up).Shape, ball = At(new Sphere(5), new Point3D(-5, -5, 20), new Direction3D(1, 1, 1), new Direction3D(-1, -1, 2)).Shape;
        Shape pin = ((Part)(Placement.Translation(7, 0, -15) * new Cylinder(1, 50, align: Up))).Shape;
        Result<ShapeWithHistory<Shape>> made = BooleanOperations.Fuse([cone], [ball, pin]);
        Assert.Contains(made.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedOneAfterAnother);
        Knows(made.Value, cone, ball, pin);
    }

    /// <summary>Every face of a result is an input's, by the history.</summary>
    private static void Knows(ShapeWithHistory<Shape> made, params Shape[] inputs)
    {
        var known = new List<Shape>();
        foreach (Face face in inputs.SelectMany(s => s.SubShapes<Face>()))
            known.AddRange(made.History.IsRemoved(face) ? [] : made.History.Modified(face) is { Count: > 0 } now ? now : [face]);
        Assert.All(made.Shape.SubShapes<Face>(), f => Assert.Contains(known, k => k.IsSame(f)));
    }

    /// <summary>
    /// A cut that passed the check with nothing said: a ball whose pole is 5e-5 from a tube's seam, cut along an edge of tolerance
    /// 0.39 (0.0163 of 0.1854 left in; decision 87403).
    /// </summary>
    [Fact]
    public void A_result_too_loose_to_check_is_made_again()
    {
        Part tube = Extrude(new Ellipse(5.755858454273948, 5.755858454273948), 13.614578413597577).Value;
        AllRight(tube, At(new Sphere(0.45728539673576973), new Point3D(5.755904182813622, 0.45728539673576973, 6.19479245769985), new Direction3D(0, -1, 0),
                          new Direction3D(0.009999500037496877, 0, 0.9999500037496877)), 0.18537, 0.0005);
    }

    /// <summary>
    /// And one that nothing makes right: a cone whose tip is on a ring's side, whose cut took nothing off under a vertex of 1.98
    /// (0.0741 is shared). It is refused, not given (decision 87403).
    /// </summary>
    [Fact]
    public void A_result_too_loose_that_points_say_is_wrong_is_refused()
    {
        Part ring = new Torus(9.373300361620867, 3.13015549124991);
        Part cone = At(new Cone(2.844807222027303, 0, 8.53442166608191), new Point3D(12.503458697678, 0, -4.267210833040955), new Direction3D(0, 0, 1),
                       new Direction3D(0.7759048097823875, -0.6308500028981193, 0));
        Assert.False(ring.Subtract(cone).IsSuccess);
        Assert.False(ring.Add(cone).IsSuccess);
    }

    /// <summary>
    /// The same ball cut from bodies 20 to 600 times its size, where the edge that hid up to 60% of what it takes was under a
    /// thousandth of the body's size, and so not looked at (decision 87407).
    /// </summary>
    [Theory]
    [InlineData(27, 0)]
    [InlineData(450, 0)]
    [InlineData(1000, 0)]
    [InlineData(13.614578413597577, 600)]
    public void A_small_ball_on_a_large_body(double height, double plate)
    {
        Part body = Extrude(new Ellipse(5.755858454273948, 5.755858454273948), height).Value;
        if (plate > 0)
            body = ((Part)(Placement.Translation(0, 0, -2) * new Box(plate, plate, 4))).Add(body).Value;
        AllRight(body, At(new Sphere(0.45728539673576973), new Point3D(5.755904182813622, 0.45728539673576973, 6.19479245769985), new Direction3D(0, -1, 0),
                          new Direction3D(0.009999500037496877, 0, 0.9999500037496877)), 0.18537, 0.0005);
    }

    /// <summary>And the cone's tip on the side of a ring that stands on a plate of 1500, refused as on the ring alone (decision 87407).</summary>
    [Fact]
    public void A_cone_s_tip_on_a_ring_on_a_large_plate_is_refused()
    {
        Part post = (Part)(Placement.Translation(-9.3733, 0, 10) * new Cylinder(1.5, 20)), plate = (Part)(Placement.Translation(0, 0, 21) * new Box(1500, 1500, 4));
        Part body = new Torus(9.373300361620867, 3.13015549124991).Add([post, plate]).Value;
        Part cone = At(new Cone(2.844807222027303, 0, 8.53442166608191), new Point3D(12.503458697678, 0, -4.267210833040955), new Direction3D(0, 0, 1),
                       new Direction3D(0.7759048097823875, -0.6308500028981193, 0));
        Assert.False(body.Subtract(cone).IsSuccess);
        Assert.False(body.Add(cone).IsSuccess);
    }

    /// <summary>A result that is loose and right is given as made: the points are asked before anything is made again (decision 87407).</summary>
    [Fact]
    public void A_loose_result_that_is_right_is_kept_as_made()
    {
        Part ring = new Torus(11.250176187982674, 5.368588886395371);
        Result<Part> cut = ring.Subtract(At(new Sphere(1.0504510132365166), new Point3D(16.618765074378047, 0.00020763916045923454, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        Right(ring.Volume - 2.3098, 0.0005, cut);
        Assert.Contains(cut.Value.Vertices().Select(v => v.Tolerance).Concat(cut.Value.Edges().Select(e => e.Tolerance)), t => t > 0.01);
        Assert.Empty(cut.Diagnostics);
    }

    /// <summary>One wrong, or perhaps wrong, by far less than what the operation changes is given, and says by how much (decision 87407).</summary>
    [Fact]
    public void A_loose_result_that_is_wrong_by_very_little_says_so()
    {
        Part bar = new Cylinder(7.202967722063404, 20.85), cone = At(new Cone(0.37660468075266323, 0.12553489358422107, 1.1298140422579896),
            new Point3D(7.202967722063404, 0.3704038980998777, 4.549636216054036), new Direction3D(0.009480483052617334, 0, 0.9999550592107073), new Direction3D(0, 1, 0));
        Result<Part> cut = bar.Subtract(cone);
        Right(bar.Volume - 0.11531, 0.0001, cut);
        Assert.Contains(cut.Diagnostics, d => d.Code == BooleanDiagnostics.ToleranceGrown);
    }

    /// <summary>
    /// A ball whose pole is 3e-6 from a round bar's side: an attempt meets a curve that runs away, and what is proved is spoilt by
    /// the clean, but made again and proved again it is right (decision 87407). Shared: lenses summed along the bar.
    /// </summary>
    [Fact]
    public void A_ball_whose_pole_is_by_a_bar_s_side_is_made_again_after_its_clean()
    {
        Part bar = new Cylinder(9.404066123256491, 9.321807444711126, align: Up);
        AllRight(bar, At(new Sphere(3.193091370881007), new Point3D(9.404069316347863, 3.193091370881007, 1.7276444079029138), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 41.64964, 0.0005);
    }

    /// <summary>
    /// Four balls that share 0.0019 each with a cone's tip, a curve running away on the way: refused where the proof asked only at
    /// points spread over the boxes, as none of 512 hit what they share, and proved by points under the faces (decision 87401).
    /// </summary>
    [Fact]
    public void Four_balls_that_share_a_sliver_with_a_cone_s_tip()
    {
        Part cone = new Cone(12.502765118844232, 0, 14.86871671437692, align: Up);
        Part ball = At(new Sphere(0.9334064210658126), new Point3D(-0.5055214229643058, -0.6970515314559538, 15.234615363148578),
                       new Direction3D(0.541587685230486, 0.7467824473073836, -0.38600356941390945), new Direction3D(0.22661831379960257, 0.3124786319908989, 0.9224972869335286));
        Part[] balls = [.. Enumerable.Range(0, 4).Select(i => (Part)(Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(90 * i)) * ball))];
        Result<Part> cut = cone.Subtract(balls), fuse = cone.Add(balls);
        Assert.Equal(2433.95699497, cut.Value.Volume, 1e-6);
        Assert.Equal(2445.40621851, fuse.Value.Volume, 1e-6);
        Assert.True(cut.Value.IsValid && fuse.Value.IsValid);
    }

    /// <summary>The seams moved are the old ones' images, and the faces the inputs' own, in the history.</summary>
    [Fact]
    public void The_history_runs_through_the_seams_moved()
    {
        Part ring = new Torus(8, 2);
        Shape shank = At(new Cylinder(2, 30, align: Up), new Point3D(8, 0, 0), new Direction3D(1, 0, 0), new Direction3D(0, 0, -1)).Shape;
        Result<ShapeWithHistory<Shape>> made = BooleanOperations.Fuse([ring.Shape], [shank]);
        Assert.Contains(made.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithSeamsTurned);
        Knows(made.Value, ring.Shape, shank);
    }
}
