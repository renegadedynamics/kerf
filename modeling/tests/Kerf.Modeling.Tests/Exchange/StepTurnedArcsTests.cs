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
        // without 2D curves in the file, a point near the axis isn't found on a surface turned from a conic without ends
        // (the read says so): the same before 79101, and not to do with the pole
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

    // The file with the seams taken out of the loops, as other systems write a turned face: each circle left is a bound of
    // its own
    private static string WithoutSeam(string text)
    {
        var edge = Regex.Matches(text, @"\n(#\d+) ?= ?ORIENTED_EDGE\('[^']*',\*,\*,(#\d+)").ToDictionary(m => m.Groups[1].Value, m => m.Groups[2].Value);
        var added = new StringBuilder();
        var more = new Dictionary<string, string>();
        int id = 8000000, taken = 0;
        text = Regex.Replace(text, @"\n(#\d+)( ?= ?EDGE_LOOP\('[^']*',\()([^)]*)\)", m =>
        {
            string[] uses = [.. m.Groups[3].Value.Split(',').Select(u => u.Trim())];
            string[] left = [.. uses.Where(u => uses.Count(v => edge[v] == edge[u]) == 1)];
            if (left.Length == uses.Length)
            {
                return m.Value;
            }
            taken++;
            foreach (string circle in left[1..])
            {
                added.Append(FormattableString.Invariant($"#{id}=EDGE_LOOP('',({circle}));\n#{id + 1}=FACE_BOUND('',#{id},.T.);\n"));
                more[m.Groups[1].Value] = more.GetValueOrDefault(m.Groups[1].Value) + FormattableString.Invariant($",#{id + 1}");
                id += 2;
            }
            return $"\n{m.Groups[1].Value}{m.Groups[2].Value}{left[0]})";
        });
        Assert.True(taken > 0);
        foreach (var (loop, bounds) in more)
        {
            string bound = Regex.Match(text, $@"\n(#\d+) ?= ?FACE_(?:OUTER_)?BOUND\('[^']*',{loop},").Groups[1].Value;
            text = Regex.Replace(text, $@"(ADVANCED_FACE\('[^']*',\([^)]*{bound})(?!\d)", "$1" + bounds);
        }
        return text.Insert(text.LastIndexOf("ENDSEC;", StringComparison.Ordinal), added.ToString());
    }
}
