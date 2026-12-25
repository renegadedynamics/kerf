// A part turned from an arc that ends on the axis of turn, its centre off the axis, written to STEP and read back
// (GitHub issue 148; decisions 79101 and 79102). The file holds the whole circle, which goes on through the axis, and the
// reader looked for a pole only where a surface's range ends: the domed face came back with no area and no diagnostic.
// Volumes are checked against closed forms or a quadrature of the meridian.
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Healing;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class StepTurnedArcsTests
{
    private const double Rim = 6;

    // The frame of a curve in the plane y = 0, its parameter going from x to z, its X axis turned from x by the angle
    private static Frame3D In(double x, double z, double degrees)
    {
        double angle = degrees * Math.PI / 180;
        return new Frame3D(new Point3D(x, 0, z), new Direction3D(0, -1, 0), new Direction3D(Math.Cos(angle), 0, Math.Sin(angle)));
    }

    // The parameter between two at which the curve is at x from the axis
    private static double Where(Curve3D curve, double from, double to, double x)
    {
        bool above = curve.Value(from).X > x;
        for (int i = 0; i < 100; i++)
        {
            double middle = (from + to) / 2;
            (from, to) = curve.Value(middle).X > x == above ? (middle, to) : (from, middle);
        }
        return (from + to) / 2;
    }

    // Turned about Z: the curve from its rim to its end by the axis, down the axis to z = 0, out, and up to the rim
    private static (Part Part, double Volume) Capped(Curve3D curve, double rim, double end, double degrees = 360)
    {
        Point3D outer = curve.Value(rim), tip = curve.Value(end);
        var profile = new Curve(Edge.FromCurve(curve, new Interval(Math.Min(rim, end), Math.Max(rim, end))).Value)
            + new Curve(new Line(tip, new Point3D(tip.X, 0, 0)).Edge) + new Curve(new Line(new Point3D(tip.X, 0, 0), new Point3D(outer.X, 0, 0)).Edge)
            + new Curve(new Line(new Point3D(outer.X, 0, 0), outer).Edge);
        return (Revolve(FillOutline(profile).Value, Axis3D.ZAxis, Angle.FromDegrees(degrees)).Value, Under(curve, rim, end, 0) * degrees / 360);
    }

    // Twice pi times the integral of x z dx along the curve, by Simpson's rule, out from a distance of the axis
    private static double Under(Curve3D curve, double rim, double end, double least)
    {
        if (least > 0)
        {
            end = Where(curve, rim, end, least);
        }

        const int n = 4000;
        double Height(double v)
        {
            Point3D p = curve.Value(v);
            return p.X * p.Z;
        }

        double sum = 0;
        double before = curve.Value(end).X;
        for (int i = 0; i < n; i++)
        {
            double a = end + (rim - end) * i / n, b = end + (rim - end) * (i + 1) / n, next = curve.Value(b).X;
            sum += (Height(a) + 4 * Height((a + b) / 2) + Height(b)) / 6 * (next - before);
            before = next;
        }
        return 2 * Math.PI * sum;
    }

    // An arc from (6, 2) to the axis, centred at (c, -9); the circle's own parameters begin at an angle, so its range may
    // pass their beginning
    private static (CircleCurve3D Circle, double Rim, double End) Arc(double c, double beginning, double end = 0)
    {
        var circle = new CircleCurve3D(In(c, -9, beginning), Math.Sqrt((Rim - c) * (Rim - c) + 121));
        double from = Math.Atan2(11, Rim - c), first = from - beginning * Math.PI / 180;
        first -= 2 * Math.PI * Math.Floor(first / (2 * Math.PI));
        return (circle, first, Where(circle, first, first + Math.PI - from, end));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(0.5)]
    [InlineData(2)]
    [InlineData(5)]
    [InlineData(-0.5)]
    [InlineData(-2)]
    [InlineData(-5)]
    public void A_dome_turned_from_an_arc_comes_back_as_it_was(double centre)
    {
        foreach (double beginning in new[] { 0.0, 100, 200, 300 })
        {
            foreach (double degrees in new[] { 360, 90, 200, 359.0 })
            {
                var (circle, rim, end) = Arc(centre, beginning);
                var (part, volume) = Capped(circle, rim, end, degrees);
                Same(part.Shape, volume, $"from {beginning}, through {degrees}", noSeam: degrees == 360);
            }
        }
    }

    // A tip within tolerance of the axis is a pole; turned back before the axis or on past it
    [Theory]
    [InlineData(1e-9)]
    [InlineData(5e-8)]
    [InlineData(-5e-8)]
    public void An_arc_that_ends_within_tolerance_of_the_axis_comes_back_as_it_was(double end)
    {
        foreach (double centre in new[] { 2.0, -5 })
        {
            var (circle, rim, tip) = Arc(centre, 0, end);
            var (part, volume) = Capped(circle, rim, tip);
            Same(part.Shape, volume, $"centre {centre}", noSeam: true);
        }
    }

    [Theory]
    [InlineData("ellipse")]
    [InlineData("ellipse aslant")]
    [InlineData("ellipse on the far side")]
    [InlineData("hollow")]
    [InlineData("spline past the axis")]
    [InlineData("spline to the axis")]
    [InlineData("line")]
    [InlineData("parabola")]
    [InlineData("hyperbola")]
    public void Other_meridians_that_end_on_the_axis_come_back_as_they_were(string name)
    {
        (Curve3D Curve, double Rim, double End) Ellipse(double x, double turned)
        {
            var curve = new EllipseCurve3D(In(x, 6, turned), 9, 5);
            double from = 2 * Math.PI - turned * Math.PI / 180, to = from;
            while (curve.Value(to).X > 0)
            {
                to += 0.01;
            }
            return (curve, from, Where(curve, from, to, 0));
        }

        (Curve3D Curve, double Rim, double End) Pulled(params Point3D[] poles)
        {
            var curve = new BezierCurve3D(poles);
            return (curve, 0, poles[^1].X == 0 ? 1 : Where(curve, 0, 1, 0));
        }

        (Curve3D Curve, double Rim, double End) Conic(Curve3D curve, double from) => (curve, from, Where(curve, from, -3, 0));

        (Curve3D curve, double rim, double end) = name switch
        {
            "ellipse" => Ellipse(1, 0),
            "ellipse aslant" => Ellipse(1, 30),
            "ellipse on the far side" => Ellipse(-1, -40),
            // the circle's centre above, its lower side turned
            "hollow" => (new CircleCurve3D(In(2, 13, 90), Math.Sqrt(97)), Math.Atan2(-9, 4) + 1.5 * Math.PI, 0.0),
            "spline past the axis" => Pulled(new(6, 0, 2), new(4, 0, 6), new(-1, 0, 6), new(-4, 0, 1)),
            "spline to the axis" => Pulled(new(6, 0, 2), new(4, 0, 6), new(2, 0, 7), new(0, 0, 7)),
            "line" => (new LineCurve3D(new Point3D(6, 0, 2), new Direction3D(-2, 0, 1)), 0, 3 * Math.Sqrt(5)),
            "parabola" => Conic(new ParabolaCurve3D(In(1, 9, -90), 2), 5),
            _ => Conic(new HyperbolaCurve3D(In(1, 15, -90), 3, 4), 1.1),
        };
        if (name == "hollow")
        {
            end = Where(curve, rim, Math.PI / 2, 0);
        }

        var (part, volume) = Capped(curve, rim, end);
        Same(part.Shape, volume, name, noSeam: false);
        Same(Capped(curve, rim, end, 200).Part.Shape, volume * 200 / 360, name + " through 200", noSeam: false);
    }

    // An arc from the axis to the axis, bounded by nothing else: a lemon where its centre is past the axis, an apple where
    // it is before it. The file said only that the face was the whole of its surface, which is both (decision 79102):
    // 170.9 and 2,302.7 both came back as 2,131.8, valid, with no diagnostic
    [Theory]
    [InlineData(-3)]
    [InlineData(-5)]
    [InlineData(-0.01)]
    [InlineData(0.01)]
    [InlineData(3)]
    [InlineData(5)]
    public void An_arc_from_the_axis_to_the_axis_comes_back_as_it_was(double centre)
    {
        const double radius = 6;
        double half = Math.Acos(-centre / radius), high = Math.Sqrt(radius * radius - centre * centre);
        double area = Math.PI * radius * radius - (radius * radius * Math.Acos(centre / radius) - centre * high);
        double volume = 2 * Math.PI * (centre * area + 2.0 / 3 * high * high * high);
        foreach (double beginning in new[] { 0.0, 100, 180, 270 })
        {
            double middle = 2 * Math.PI - beginning * Math.PI / 180;
            var circle = new CircleCurve3D(In(centre, 0, beginning), radius);
            var profile = new Curve(Edge.FromCurve(circle, new Interval(middle - half, middle + half)).Value)
                + new Curve(new Line(new Point3D(0, 0, high), new Point3D(0, 0, -high)).Edge);
            Face face = FillOutline(profile).Value.Faces().Single();
            Same(Revolve(face, Axis3D.ZAxis).Value.Shape, volume, $"from {beginning}", noSeam: false);
            Same(Revolve(face, Axis3D.ZAxis, Angle.FromDegrees(130)).Value.Shape, volume * 130 / 360, $"from {beginning} through 130", noSeam: false);
        }
    }

    [Theory]
    [InlineData("hole")]
    [InlineData("half")]
    [InlineData("quarter")]
    [InlineData("slot")]
    [InlineData("slot to the pole")]
    [InlineData("drilled aside")]
    [InlineData("drilled through the pole")]
    [InlineData("drilled over the pole")]
    public void A_cut_dome_comes_back_as_it_was(string name)
    {
        static Placement At(double x, double y, double z) => Placement.Translation(x, y, z);
        foreach (double centre in new[] { 2.0, -5 })
        {
            var (circle, rim, end) = Arc(centre, 100);
            var (dome, whole) = Capped(circle, rim, end);
            (Part part, double? closed) = name switch
            {
                "hole" => (dome - new Cylinder(1, 60), Under(circle, rim, end, 1)),
                "half" => (dome - At(10, 0, 0) * new Box(20, 40, 60), whole / 2),
                "quarter" => (dome - At(10, 10, 0) * new Box(20, 20, 60), whole * 3 / 4),
                "slot" => (dome - At(0, 0, 6) * new Box(30, 2, 8), null),
                "slot to the pole" => (dome - At(6, 0, 0) * new Box(12, 2, 40), (double?)null),
                "drilled aside" => (dome - At(3, 1, 0) * new Cylinder(0.8, 60), null),
                "drilled through the pole" => (dome - At(1, 0, 0) * new Cylinder(1, 60), null),
                _ => (dome - At(0.3, 0.2, 0) * new Cylinder(1, 60), null),
            };
            double volume = part.Volume;
            if (closed is { } known)
            {
                Assert.Equal(known, volume, 1e-6 * known);
            }
            Same(part.Shape, volume, $"centre {centre}", noSeam: false);
        }
    }

    // A hole whose edge touches the pole, in a file without seams: its loop, closed at the pole, looks like a hole that
    // touches the face's boundary, and the face goes round the pole outside it. At several angles, as the reading turned on
    // where the hole lies from the surface's own beginning
    [Theory]
    [InlineData(-4.5)]
    [InlineData(-3)]
    [InlineData(-1.5)]
    [InlineData(1.5)]
    [InlineData(3)]
    public void A_lemon_or_an_apple_drilled_up_to_the_axis_comes_back_without_seams(double centre)
    {
        const double radius = 6;
        double half = Math.Acos(-centre / radius), high = Math.Sqrt(radius * radius - centre * centre), hole = Math.Min(1, (radius + centre) / 4);
        var circle = new CircleCurve3D(In(centre, 0, 0), radius);
        var profile = new Curve(Edge.FromCurve(circle, new Interval(2 * Math.PI - half, 2 * Math.PI + half)).Value)
            + new Curve(new Line(new Point3D(0, 0, high), new Point3D(0, 0, -high)).Edge);
        Part whole = Revolve(FillOutline(profile).Value, Axis3D.ZAxis).Value;
        // the hole takes twice the integral, over its disc, of the height of the arc above it
        const int n = 2000;
        double taken = 0;
        for (int i = 0; i < n; i++)
        {
            // r = 2 h sin(t): the disc spans 2 acos(r / 2h) = pi - 2t at the radius r
            double t = Math.PI / 2 * (i + 0.5) / n, r = 2 * hole * Math.Sin(t);
            taken += 2 * Math.Sqrt(radius * radius - (r - centre) * (r - centre)) * r * (Math.PI - 2 * t) * 2 * hole * Math.Cos(t) * (Math.PI / 2 / n);
        }

        foreach (double angle in new[] { 0.0, 40, 135, 180, 250 })
        {
            Part part = whole - Around(hole, angle) * new Cylinder(hole, 60);
            Assert.Equal(whole.Volume - taken, part.Volume, 1e-4 * whole.Volume);
            Seamless(part.Shape, part.Volume, $"hole at {angle}");
        }
    }

    [Theory]
    [InlineData("arc", 0.5)]
    [InlineData("arc", 2)]
    [InlineData("arc", -5)]
    [InlineData("parabola", 0)]
    [InlineData("hyperbola", 0)]
    public void A_dome_drilled_up_to_the_axis_comes_back_without_seams(string name, double centre)
    {
        Curve3D conic = name == "parabola" ? new ParabolaCurve3D(In(1, 9, -90), 2) : new HyperbolaCurve3D(In(1, 15, -90), 3, 4);
        double from = name == "parabola" ? 5 : 1.1;
        (Curve3D curve, double rim, double end) = name == "arc" ? Arc(centre, 100) : (conic, from, Where(conic, from, -3, 0));
        Part whole = Capped(curve, rim, end).Part;
        foreach (double hole in new[] { 0.5, 1, 1.5 })
        {
            foreach (double angle in new[] { 0.0, 45, 90, 180, 250 })
            {
                Part part = whole - Around(hole, angle) * new Cylinder(hole, 60);
                Seamless(part.Shape, part.Volume, $"hole of {hole} at {angle}");
            }
        }
    }

    // A hole at one pole that doesn't go through: the face's one bound is the hole's loop, and only the way it goes round says
    // that the face is what lies outside it, on to the other pole. Turned round, the hole's own disc passed for the face
    [Theory]
    [InlineData(-3, 1)]
    [InlineData(-3, -1)]
    [InlineData(3, 1)]
    [InlineData(3, -1)]
    [InlineData(0.5, 1)]
    public void A_lemon_or_an_apple_with_a_blind_hole_at_one_pole_comes_back_without_seams(double centre, int side)
    {
        const double radius = 6;
        double half = Math.Acos(-centre / radius), high = Math.Sqrt(radius * radius - centre * centre), hole = Math.Min(1, (radius + centre) / 4);
        var circle = new CircleCurve3D(In(centre, 0, 0), radius);
        var profile = new Curve(Edge.FromCurve(circle, new Interval(2 * Math.PI - half, 2 * Math.PI + half)).Value)
            + new Curve(new Line(new Point3D(0, 0, high), new Point3D(0, 0, -high)).Edge);
        Part whole = Revolve(FillOutline(profile).Value, Axis3D.ZAxis).Value;
        foreach (double angle in new[] { 0.0, 40, 135, 180, 250 })
        {
            Part part = whole - Placement.Translation(0, 0, side * 50) * Around(hole, angle) * new Cylinder(hole, 100);
            Assert.True(part.Volume < whole.Volume * 0.999);
            Seamless(part.Shape, part.Volume, $"hole at {angle}");
        }
    }

    // A hole whose edge passes the pole within a file's uncertainty isn't at the pole: the pole is a feature of the surface,
    // and a tolerance doesn't move the hole's edge to it
    [Theory]
    [InlineData(-3)]
    [InlineData(3)]
    [InlineData(0.5)]
    public void A_hole_that_passes_the_pole_within_the_uncertainty_comes_back_as_it_was(double centre)
    {
        const double radius = 6;
        double half = Math.Acos(-centre / radius), high = Math.Sqrt(radius * radius - centre * centre);
        var circle = new CircleCurve3D(In(centre, 0, 0), radius);
        var profile = new Curve(Edge.FromCurve(circle, new Interval(2 * Math.PI - half, 2 * Math.PI + half)).Value)
            + new Curve(new Line(new Point3D(0, 0, high), new Point3D(0, 0, -high)).Edge);
        Part whole = Revolve(FillOutline(profile).Value, Axis3D.ZAxis).Value;
        foreach (double angle in new[] { 0.0, 40, 180 })
        {
            Part part = whole - Around(0.6 - 1e-3, angle) * new Cylinder(0.6, 60);
            var stream = new MemoryStream();
            Assert.True(Step.Write(ModelNode.Part(part.Shape), stream).IsSuccess);
            string text = Regex.Replace(Without2D(Encoding.Latin1.GetString(stream.ToArray())), @"LENGTH_MEASURE\([^)]*\)(,#\d+,'distance_accuracy_value')", "LENGTH_MEASURE(1.E-3)$1");
            Assert.Contains("LENGTH_MEASURE(1.E-3)", text);
            Shape back = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(text))).Value.ToShape().Value;
            double got = back.IntegrateVolume().Value;
            Assert.True(Math.Abs(got / part.Volume - 1) < 1e-4 && back.IsValid, $"hole at {angle}: {got:G9} for {part.Volume:G9}, valid {back.IsValid}");
        }
    }

    // A hole 1E-6 from the pole, whose loop's corner by the pole can be read at any angle: right, or said to be wrong. On the
    // hyperbola the reading never ended (decision 79103)
    [Theory]
    [InlineData("spline", true)]
    [InlineData("arc", true)]
    [InlineData("hyperbola", false)]
    [InlineData("hyperbola", true)]
    public async Task A_hole_a_hair_from_the_pole_is_read_right_or_reported(string name, bool isSeamless)
    {
        var hyperbola = new HyperbolaCurve3D(In(1, 15, -90), 3, 4);
        (CircleCurve3D arc, double rim, double end) = Arc(2, 100);
        Part whole = name switch
        {
            "arc" => Capped(arc, rim, end).Part,
            "hyperbola" => Capped(hyperbola, 1.1, Where(hyperbola, 1.1, -3, 0)).Part,
            _ => Capped(new BezierCurve3D([new(6, 0, 2), new(4, 0, 6), new(2, 0, 7), new(0, 0, 7)]), 0, 1).Part,
        };
        int made = 0;
        foreach (double hole in new[] { 0.6, 1.0 })
        {
            foreach (double angle in new[] { 0.0, 45, 90, 180, 250 })
            {
                Part part;
                try
                {
                    part = whole - Around(hole + 1e-6, angle) * new Cylinder(hole, 60);
                }
                catch (ModelingException)
                {
                    continue; // the cut itself is refused, at some angles
                }
                made++;
                var stream = new MemoryStream();
                Assert.True(Step.Write(ModelNode.Part(part.Shape), stream).IsSuccess);
                string text = Without2D(Encoding.Latin1.GetString(stream.ToArray()));
                byte[] file = Encoding.Latin1.GetBytes(isSeamless ? WithoutSeam(text) : text);
                Result<ModelNode> read = await Task.Run(() => Step.Read(new MemoryStream(file)))
                    .WaitAsync(TimeSpan.FromSeconds(120));
                Assert.True(read.IsSuccess);
                Shape back = read.Value.ToShape().Value;
                double got = back.IntegrateVolume().Match(value => value, _ => double.NaN);
                bool right = Math.Abs(got / part.Volume - 1) < 1e-5 && back.IsValid;
                Assert.True(right || read.Diagnostics.Any(), $"{name}, hole of {hole} at {angle}: {got:G9} for {part.Volume:G9}, valid {back.IsValid}, and not said");
            }
        }
        Assert.True(made >= 4, $"{made} of 10 made");
    }

    // Written, read, and what was read written again: a face read is on the whole curve turned, not on an arc of it
    [Theory]
    [InlineData("lemon")]
    [InlineData("apple")]
    [InlineData("flat ellipsoid")]
    [InlineData("tall ellipsoid")]
    [InlineData("ellipse off the axis")]
    [InlineData("parabola")]
    [InlineData("spline")]
    [InlineData("dome")]
    [InlineData("hyperbola")]
    [InlineData("ball")]
    [InlineData("ring")]
    public void A_part_written_again_after_reading_is_the_same(string name)
    {
        // turned from the curve between two of its points on the axis, and the axis
        static Part Whole(Curve3D curve, double middle, double reach)
        {
            double first = Where(curve, middle, middle - reach, 0), last = Where(curve, middle, middle + reach, 0);
            var profile = new Curve(Edge.FromCurve(curve, new Interval(first, last)).Value) + new Curve(new Line(curve.Value(last), curve.Value(first)).Edge);
            return Revolve(FillOutline(profile).Value, Axis3D.ZAxis).Value;
        }

        double middle = 2 * Math.PI;
        var (circle, rim, end) = Arc(2, 0);
        var parabola = new ParabolaCurve3D(In(1, 9, -90), 2);
        var hyperbola = new HyperbolaCurve3D(In(1, 15, -90), 3, 4);
        Part part = name switch
        {
            "lemon" => Whole(new CircleCurve3D(In(-3, 0, 0), 6), middle, 2),
            "apple" => Whole(new CircleCurve3D(In(3, 0, 0), 6), middle, 3),
            "flat ellipsoid" => Whole(new EllipseCurve3D(In(0, 0, 0), 8, 5), middle, 3),
            "tall ellipsoid" => Whole(new EllipseCurve3D(In(0, 0, 90), 8, 5), 1.5 * Math.PI, 3),
            "ellipse off the axis" => Whole(new EllipseCurve3D(In(-1, 0, 30), 8, 5), middle, 2.5),
            // its branches meet the axis on both sides of its tip
            "parabola" => Whole(new ParabolaCurve3D(In(5, 0, 180), 1), 0, 10),
            "spline" => Whole(new BezierCurve3D([new(0, 0, 0), new(6, 0, -2), new(6, 0, 8), new(0, 0, 6)]), 0.5, 0.5),
            "dome" => Capped(circle, rim, end).Part,
            "hyperbola" => Capped(hyperbola, 1.1, Where(hyperbola, 1.1, -3, 0)).Part,
            "ball" => new Sphere(5),
            _ => new Torus(6, 2),
        };
        double? closed = name switch
        {
            "flat ellipsoid" => 4.0 / 3 * Math.PI * 8 * 8 * 5,
            "tall ellipsoid" => 4.0 / 3 * Math.PI * 8 * 5 * 5,
            // x = 5 - z^2 / 4 between z = -h and h, h^2 = 20
            "parabola" => 16.0 / 15 * Math.PI * 25 * Math.Sqrt(20),
            _ => null,
        };
        double volume = closed ?? part.Volume;
        Shape shape = part.Shape;
        for (int trip = 0; trip <= 3; trip++)
        {
            double got = shape.IntegrateVolume().Value;
            Assert.True(Math.Abs(got / volume - 1) < 1e-5, $"{name}, trip {trip}: {got:G9} for {volume:G9}");
            Assert.True(shape.IsValid, $"{name}, trip {trip}: not valid");
            var stream = new MemoryStream();
            Assert.True(Step.Write(ModelNode.Part(shape), stream).IsSuccess);
            stream.Position = 0;
            shape = Step.Read(stream).Value.ToShape().Value;
        }
    }

    // A place at the distance from the axis, at the angle
    private static Placement Around(double distance, double degrees)
        => Placement.Translation(distance * Math.Cos(degrees * Math.PI / 180), distance * Math.Sin(degrees * Math.PI / 180), 0);

    private static void Seamless(Shape shape, double volume, string name)
    {
        var stream = new MemoryStream();
        Assert.True(Step.Write(ModelNode.Part(shape), stream).IsSuccess);
        string text = WithoutSeam(Without2D(Encoding.Latin1.GetString(stream.ToArray())));
        Shape back = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(text))).Value.ToShape().Value;
        double got = back.IntegrateVolume().Value;
        Assert.True(Math.Abs(got / volume - 1) < 1e-5, $"{name}: {got:G9} for {volume:G9}");
        Assert.True(back.IsValid, $"{name}: not valid");
    }

    // The part as it is, about X and Y, away from the origin, askew, mirrored, and from a hundredth to a thousand times its
    // size; through STEP with the faces' 2D curves and without, without its seam where the dome is a rim's, and through BREP
    private static void Same(Shape shape, double volume, string name, bool noSeam, bool no2D = true)
    {
        Assert.True(Math.Abs(shape.IntegrateVolume().Value / volume - 1) < 1e-6, $"{name}: made {shape.IntegrateVolume().Value:G9} for {volume:G9}");
        Transform3D askew = (Placement.Translation(30, -20, 10) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(130), Angle.FromDegrees(75))).Transform;
        (string Name, Transform3D Transform, double Scale)[] places =
        [
            ("as made", new Transform3D(), 1),
            ("about X", Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)).Transform, 1),
            ("about Y", Placement.Rotation(Angle.FromDegrees(90), Angle.FromDegrees(0), Angle.FromDegrees(0)).Transform, 1),
            ("away", Placement.Translation(500, -300, 200).Transform, 1),
            ("askew", askew, 1),
            ("mirrored", Transform3D.Mirror(new Frame3D(new Point3D(1, 2, 3), new Direction3D(1, 0.4, -0.3))) * askew, 1),
            ("small", Transform3D.Scale(new Point3D(0, 0, 0), 0.01) * askew, 0.01),
            ("large", Transform3D.Scale(new Point3D(0, 0, 0), 1000) * askew, 1000),
        ];
        foreach (var (place, transform, scale) in places)
        {
            Shape placed = place == "as made" ? shape : ShapeTransforms.Apply(shape, transform).Shape;
            var stream = new MemoryStream();
            Assert.True(Step.Write(ModelNode.Part(placed), stream).IsSuccess);
            string text = Encoding.Latin1.GetString(stream.ToArray());
            Check(text, "2D curves");
            if (no2D)
            {
                Check(Without2D(text), "3D curves only");
            }
            // a rim of 0.06 is by the healing's largest tolerance taken for a point
            if (noSeam && no2D && place != "small")
            {
                Check(WithoutSeam(Without2D(text)), "no seam");
            }

            var brep = new MemoryStream();
            Brep.Write(placed, brep);
            brep.Position = 0;
            Right(Brep.Read(brep).Value, "BREP");

            void Check(string file, string way)
            {
                Result<ModelNode> read = Step.Read(new MemoryStream(Encoding.Latin1.GetBytes(file)));
                Assert.True(read.IsSuccess, $"{name}, {place}, {way}: not read");
                Right(read.Value.ToShape().Value, way);
            }

            void Right(Shape back, string way)
            {
                double right = volume * scale * scale * scale, got = back.IntegrateVolume().Value;
                Assert.True(Math.Abs(got / right - 1) < 1e-5, $"{name}, {place}, {way}: {got:G9} for {right:G9}");
                Assert.True(back.IsValid, $"{name}, {place}, {way}: not valid");
            }
        }
    }

    private static string Unfolded(string text) => Regex.Replace(text, @"\r?\n(?!#|ENDSEC|DATA|HEADER|END-|FILE)\s*", "");

    // The file with each edge's surface curve or seam curve replaced by the 3D curve it holds
    private static string Without2D(string text)
    {
        text = Unfolded(text);
        var curves = Regex.Matches(text, @"(#\d+) ?= ?(?:SEAM|SURFACE)_CURVE\('[^']*',(#\d+),").ToDictionary(m => m.Groups[1].Value, m => m.Groups[2].Value);
        return Regex.Replace(text, @"(EDGE_CURVE\('[^']*',#\d+,#\d+,)(#\d+)", m => m.Groups[1].Value + curves.GetValueOrDefault(m.Groups[2].Value, m.Groups[2].Value));
    }

    // The file with the seams taken out of the loops, as other systems write a turned face: the edges left are joined end to
    // end, and each closed loop of them is a bound of its own, going the way it went
    private static string WithoutSeam(string text)
    {
        var uses = Regex.Matches(text, @"\n(#\d+) ?= ?ORIENTED_EDGE\('[^']*',\*,\*,(#\d+),\.([TF])\.").ToDictionary(m => m.Groups[1].Value, m => (Edge: m.Groups[2].Value, Forward: m.Groups[3].Value == "T"));
        var ends = Regex.Matches(text, @"\n(#\d+) ?= ?EDGE_CURVE\('[^']*',(#\d+),(#\d+),").ToDictionary(m => m.Groups[1].Value, m => (First: m.Groups[2].Value, Last: m.Groups[3].Value));
        string From(string use) => uses[use].Forward ? ends[uses[use].Edge].First : ends[uses[use].Edge].Last;
        string To(string use) => uses[use].Forward ? ends[uses[use].Edge].Last : ends[uses[use].Edge].First;
        var added = new StringBuilder();
        int id = 8000000, taken = 0;
        foreach (Match loop in Regex.Matches(text, @"\n(#\d+)( ?= ?EDGE_LOOP\('[^']*',\()([^)]*)\)"))
        {
            string[] all = [.. loop.Groups[3].Value.Split(',').Select(u => u.Trim())];
            List<string> left = [.. all.Where(u => all.Count(v => uses[v].Edge == uses[u].Edge) == 1)];
            if (left.Count == all.Length || left.Count == 0)
            {
                continue;
            }

            taken++;
            var loops = new List<string>();
            while (left.Count > 0)
            {
                List<string> joined = [left[0]];
                left.RemoveAt(0);
                while (To(joined[^1]) != From(joined[0]))
                {
                    string next = left.Find(u => From(u) == To(joined[^1])) ?? throw new InvalidOperationException("a loop without its seam is open");
                    left.Remove(next);
                    joined.Add(next);
                }
                loops.Add(string.Join(",", joined));
            }

            string number = loop.Groups[1].Value;
            Match bound = Regex.Match(text, $@"\n(#\d+) ?= ?FACE_(?:OUTER_)?BOUND\('[^']*',{number},\.([TF])\.");
            string more = "";
            foreach (string other in loops[1..])
            {
                added.Append(FormattableString.Invariant($"#{id}=EDGE_LOOP('',({other}));\n#{id + 1}=FACE_BOUND('',#{id},.{bound.Groups[2].Value}.);\n"));
                more += FormattableString.Invariant($",#{id + 1}");
                id += 2;
            }
            text = text.Replace(loop.Value, $"\n{number}{loop.Groups[2].Value}{loops[0]})", StringComparison.Ordinal);
            text = Regex.Replace(text, $@"(ADVANCED_FACE\('[^']*',\([^)]*{bound.Groups[1].Value})(?!\d)", "$1" + more);
        }
        Assert.True(taken > 0);
        return text.Insert(text.LastIndexOf("ENDSEC;", StringComparison.Ordinal), added.ToString());
    }
}
