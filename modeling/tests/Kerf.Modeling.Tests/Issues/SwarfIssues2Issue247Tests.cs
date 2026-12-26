using Kerf.Booleans;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Issues;

/// <summary>GitHub issue 247: a ball whose pole comes within 0.01 of a bar's side, cut from it or made common with it, ran for days (decisions 86701 to 86703).</summary>
public class SwarfIssues2Issue247Tests
{
    [Theory]
    [InlineData(5.0, 0, 1, -2, 3551.7913, 10.7747)]
    [InlineData(5.01, 0, 1, -2, 3551.8531, 10.7130)]
    [InlineData(5.0, 0, 0, 1, 3551.7913, 10.7747)]
    public async Task A_ball_with_its_pole_by_a_bar_s_side_ends(double y, double axisX, double axisY, double axisZ, double cut, double common)
    {
        Part bar = Extrude(new Ellipse(9, 9), 14).Value;
        var ball = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(8, y, 7), xDirection: new Direction3D(-1, 0, 0), zDirection: new Direction3D(axisX, axisY, axisZ))) * new Sphere(2));
        Task<(Result<Part> Cut, Result<Part> Common)> both = Task.Run(() => (bar.Subtract(ball), bar.Intersect(ball)));
        Assert.Same(both, await Task.WhenAny(both, Task.Delay(TimeSpan.FromSeconds(120))));
        (Result<Part> cutMade, Result<Part> commonMade) = await both;
        Assert.Equal(cut, cutMade.Value.Volume, 1e-3);
        Assert.Equal(common, commonMade.Value.Volume, 1e-3);
    }

    /// <summary>
    /// A ball two fifths in a ring, one of its poles by the ring's side: every Boolean of it with its sphere turned loses the same
    /// crossing, so the common came out the whole ball (1.2696) and agreed with the cut. It is asked for at points, and right or
    /// refused (decision 86703).
    /// </summary>
    [Fact]
    public void A_ball_turned_that_loses_a_crossing_is_not_kept()
    {
        var ring = new Torus(7.041811576132575, 3.1990583807408686);
        var ball = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(10.240937129438604, 0.11503082177372762, -0.6717256516221274), xDirection: new Direction3D(1, 0, 0), zDirection: new Direction3D(0, 0, 1))) * new Sphere(0.6717256516221274));
        Result<Part> common = ring.Intersect(ball), cut = ring.Subtract(ball);
        Assert.True(common.IsFailure || Math.Abs(common.Value.Volume - 0.504) < 0.02);
        Assert.True(cut.IsFailure || Math.Abs(ring.Volume - cut.Value.Volume - 0.504) < 0.02);
    }

    private static Part Ball(double radius, Point3D centre, Direction3D axis, Direction3D seam) =>
        (Part)(Placement.FromFrame(Frame3D.At(centre, xDirection: seam, zDirection: axis)) * new Sphere(radius));

    // Refused, or right: the volume the body and the balls share, by points sampled in the balls
    private static void RefusedOr(double shared, double within, double alone, Result<Part> made)
    {
        if (!made.IsFailure)
        {
            Assert.Equal(shared, alone - made.Value.Volume, within);
        }
    }

    /// <summary>A sheet has no inside for points to prove, so its cut isn't made with the ball turned: it removed nothing, valid (decision 86703).</summary>
    [Fact]
    public void A_sheet_is_not_cut_by_a_ball_turned()
    {
        Shape sheet = new Torus(14.76, 7.53).Faces().Single();
        Part ball = Ball(2.85, new Point3D(14.37, -2.15, -5.67), new Direction3D(0.03, 0.75, -0.66), new Direction3D(0, -0.66, -0.75));
        Result<ShapeWithHistory<Shape>> cut = BooleanOperations.Cut([sheet], [ball.Shape]);
        if (!cut.IsFailure)
        {
            Assert.Equal(17.1, ((Face)sheet).Area - cut.Value.Shape.SubShapes<Face>().Sum(f => f.Area), 0.2);
            Assert.DoesNotContain(cut.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithSpheresTurned);
        }
    }

    /// <summary>Four balls about a ring or a bar, a pole of each near its side: one was lost, or a quarter of what they share (decisions 86702 and 86703).</summary>
    [Fact]
    public void Four_balls_are_all_cut_and_joined_or_refused()
    {
        Part ring = new Torus(5.714057037008022, 1.9398541217214782);
        Part ball = Ball(1.499453444591171, new Point3D(6.820474913969094, -0.07233599471721543, 1.2383193591012238),
                         new Direction3D(0.5618266898960931, 0.048241574273710106, -0.8258471535532429), new Direction3D(0.8229464482957054, 0.06916194951599722, 0.5638934012529588));
        Four(ring, ball, 30.94, 0.4);

        Part bar = Extrude(new Ellipse(14.24952051567357, 14.24952051567357), 16.81265364997678).Value;
        ball = Ball(3.4489475711366087, new Point3D(13.027496662060656, 1.348514517793388, 0.6105757139362757),
                    new Direction3D(0.3541178979697255, -0.39099304642342875, 0.8495439670705864), new Direction3D(-0.9209697759228727, 0.012072887848845495, 0.38944693761225435));
        Four(bar, ball, 309.77, 4);

        static void Four(Part body, Part ball, double shared, double within)
        {
            Part[] balls = [.. Enumerable.Range(0, 4).Select(i => (Part)(Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(90 * i)) * ball))];
            RefusedOr(shared, within, body.Volume, body.Subtract(balls));
            RefusedOr(shared, within, body.Volume + 4 * ball.Volume, body.Add(balls));
        }
    }

    /// <summary>Two unions the base refused, whose older ways of making again passed a wrong result when an end beside a pole was moved with held steps (decision 86701).</summary>
    [Fact]
    public void A_union_with_a_ball_s_pole_near_is_right_or_refused()
    {
        const double a = 13.16097329285041, h = 17.056153268113803;
        IShape[] sides = [new Spline(new Point3D(a, 0, 0), new Point3D(a * (1 - 0.30131274606162345), 0, h / 2), new Point3D(a * 0.8, 0, h)), new Line(new Point3D(a * 0.8, 0, h), new Point3D(0, 0, h)),
                          new Line(new Point3D(0, 0, h), new Point3D(0, 0, 0)), new Line(new Point3D(0, 0, 0), new Point3D(a, 0, 0))];
        Part vase = Revolve(FillOutline(sides).Value, Axis3D.ZAxis).Value;
        Part ball = Ball(0.8515442168358928, new Point3D(9.947375407201998, 0.35957175521607715, 8.343115455784467),
                         new Direction3D(-0.8800676119886653, -0.4222584665681228, 0.2172067810638182), new Direction3D(0.1977433272311305, 0.0899722186741769, 0.9761160670752266));
        RefusedOr(0.0396, 1e-3, vase.Volume + ball.Volume, vase.Add(ball));

        Part bar = Extrude(new Ellipse(6.726748729928746, 5.173829761959429), 13.88183651393365).Value;
        ball = Ball(0.9739694728571308, new Point3D(5.906022023934261, 0.45601762853539757, 6.222041392004267),
                    new Direction3D(0.8424616324913043, -0.468205258217872, 0.2665374907160759), new Direction3D(-0.2305183531166897, 0.13389262415180703, 0.963827));
        RefusedOr(3.759, 0.02, bar.Volume + ball.Volume, bar.Add(ball));
    }

    /// <summary>GitHub issue 241's cut: an attempt whose section ended 5.6 turns round the pole ran past 100 s, and it's refused now, so the next way is reached (decision 86701).</summary>
    [Fact]
    public void An_end_moved_many_turns_round_a_pole_is_refused_and_the_cut_made_another_way()
    {
        Part bar = Extrude(new Ellipse(15, 10), 12).Value;
        Part ball = Ball(1, new Point3D(15, 0.5, 6), new Direction3D(0.02, 0, 1), new Direction3D(1, 0, -0.02));
        using (Cancellation.Within(TimeSpan.FromSeconds(90)))
        {
            Assert.Equal(5652.88956, bar.Subtract(ball).Value.Volume, 1e-4);
        }
    }

    /// <summary>A cut made right before is made the same way still, by an attempt whose section ends 1.8 turns round the pole (decision 86701).</summary>
    [Fact]
    public void A_cut_right_before_is_unchanged()
    {
        Part bar = new Cylinder(9.188442795625162, 4935.173136003806 / (Math.PI * 9.188442795625162 * 9.188442795625162), align: new Alignment(Align.Center, Align.Center, Align.Minimum));
        Part ball = Ball(2.4794329126306653, new Point3D(10.345804626064517, 0.28077023921955635, 9.006324734811704),
                         new Direction3D(-0.4667858944585482, -0.11323970000933019, -0.8770904737119941), new Direction3D(0.8843703572228849, -0.059769862507672286, -0.46294344665550774));
        Assert.Equal(4924.936556462581, bar.Subtract(ball).Value.Volume, 1e-6);
    }

    /// <summary>
    /// A rod and sets of four balls whose Booleans ran for days on 0.13.1, and then came out valid and wrong: an attempt was refused for a curve
    /// that ran away, and what was given after it removed nothing, or half, or three quarters, or lost a sliver. It's proved right now, or refused
    /// (decision 86705).
    /// </summary>
    [Fact]
    public void A_cut_given_after_a_curve_ran_away_is_right_or_refused()
    {
        Part bar = Extrude(new Ellipse(9.24041180137564, 6.568519981222265), 3439.9578768171596 / (Math.PI * 9.24041180137564 * 6.568519981222265)).Value;
        const double q = 1.5497046543354127, length = 23.349263233743656;
        Part rod = new Sphere(q) + (Part)(Placement.Translation(0, 0, -length / 2) * new Cylinder(q, length)) + (Part)(Placement.Translation(0, 0, -length) * new Sphere(q));
        rod = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(9.705255955620421, 0.2469319126767332, 8.984146369800378), xDirection: new Direction3D(-0.34445903967959207, -0.9013150889812122, 0.26263868785425126),
                                                    zDirection: new Direction3D(-0.30015660976067027, -0.15934127318126265, -0.9404873036240069))) * rod);
        RefusedOr(5.321, 0.1, bar.Volume, bar.Subtract(rod));
        // The union had an edge of 0.32, which hid what was missing from the points
        RefusedOr(5.321, 0.02, bar.Volume + rod.Volume, bar.Add(rod));

        bar = Extrude(new Ellipse(9.061525866417924, 7.911607621984474), (2033.0828304546355 + 1.799695) / (Math.PI * 9.061525866417924 * 7.911607621984474)).Value;
        RefusedOr(3.595, 0.03, bar.Volume, bar.Subtract(Turned(Ball(0.9196523390654417, new Point3D(8.951946956480901, 0.6394414918036379, 3.0626170685683993),
            new Direction3D(0.12215253763001055, -0.6953078512837183, -0.7082554267308988), new Direction3D(0.992511338751628, 0.08557445658525668, 0.08716796905738462)))));

        bar = Extrude(new Ellipse(7.71525136321562, 7.71525136321562), (2659.8941257995666 + 42.858627) / (Math.PI * 7.71525136321562 * 7.71525136321562)).Value;
        Fourth();
        RefusedOr(57.125, 0.3, bar.Volume, bar.Subtract(Turned(Ball(1.606969953704444, new Point3D(6.9261662811893565, 0.41318401686897266, 12.782400592390418),
            new Direction3D(0.4912391013890687, -0.2571199392474553, -0.8322099988030937), new Direction3D(0.8710247673094379, 0.14501007622927933, 0.4693484127229134)))));
        // Two moved by up to 1e-5 of their size, refused by the other limit (decision 86701), which the proof wasn't asked after
        RefusedOr(57.125, 0.02, bar.Volume, bar.Subtract(Turned(Ball(1.6069832919315912, new Point3D(6.926164005671377, 0.4131628008388656, 12.782402609813111),
            new Direction3D(0.49123977128007124, -0.25711403660971255, -0.8322114270370017), new Direction3D(0.8710243895050835, 0.1450070079080305, 0.46935006183536093)))));

        // The first result has an edge of 0.166, over the part of a ball that is missing, so points in its tolerance prove nothing
        void Fourth()
        {
            Part ball = Ball(0.34350265512472467, new Point3D(5.209109348797105, -0.13168511233342786, 9.986187697357533),
                             new Direction3D(-0.07592950997684589, 0.3833598092149053, -0.9204726862831876), new Direction3D(-0.1540534435959836, 0.9075431410870834, 0.3906827147213061));
            Part oval = Extrude(new Ellipse(5.183370863172864, 5.183370863172864), (1076.8414056 - 4 * ball.Volume) / (Math.PI * 5.183370863172864 * 5.183370863172864)).Value;
            RefusedOr(0.2944, 0.003, oval.Volume + 4 * ball.Volume, oval.Add(Turned(ball)));

            ball = Ball(0.3435052451711825, new Point3D(5.209122992081548, -0.1316698259454648, 9.986201919787812),
                        new Direction3D(-0.07595435976598947, 0.38330111587877996, -0.920495078639001), new Direction3D(-0.15413792259132728, 0.9075515070019198, 0.3906299565545048));
            RefusedOr(0.2944, 0.003, oval.Volume + 4 * ball.Volume, oval.Add(Turned(ball)));
        }

        static Part[] Turned(Part ball) => [.. Enumerable.Range(0, 4).Select(i => (Part)(Placement.Rotation(Axis3D.ZAxis, Angle.FromDegrees(90 * i)) * ball))];
    }

    /// <summary>A Boolean that takes seconds stops soon after its limit (decision 86704).</summary>
    [Fact]
    public void A_limit_stops_a_long_cut()
    {
        Part bar = Extrude(new Ellipse(9, 9), 14).Value;
        var ball = (Part)(Placement.FromFrame(Frame3D.At(new Point3D(8, 5, 7), xDirection: new Direction3D(-1, 0, 0), zDirection: new Direction3D(0, 1, -2))) * new Sphere(2));
        var clock = System.Diagnostics.Stopwatch.StartNew();
        Assert.Throws<TimeLimitExceededException>(() =>
        {
            using (Cancellation.Within(TimeSpan.FromMilliseconds(100)))
            {
                bar.Subtract(ball);
            }
        });
        Assert.InRange(clock.Elapsed.TotalSeconds, 0, 20);
    }
}
