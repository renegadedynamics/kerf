// Differential tests: results from Python build123d (tests/reference/geometry_reference.py) recomputed
// by the port. These hold the port to build123d's numbers far more tightly than the ported unit tests.
using System.Text.Json;
using Xunit.Sdk;

namespace Kerf.Modeling.Tests.Geometry;

using Kerf.Modeling;

public class ReferenceTests
{
    static readonly JsonElement Data = JsonDocument.Parse(
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "geometry.json"))).RootElement;

    static IEnumerable<JsonElement> Cases(string name) => Data.GetProperty(name).EnumerateArray();

    static Vector3D V(JsonElement e) => new(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble());

    static Point3D P(JsonElement e) => new(e[0].GetDouble(), e[1].GetDouble(), e[2].GetDouble());

    // The reference's kind ("Intrinsic" or "Extrinsic") and order ("XYZ") name the sequence
    static EulerSequence Order(JsonElement c) => Enum.Parse<EulerSequence>(c.GetProperty("kind").GetString() + c.GetProperty("order").GetString());

    static void Close(Point3D expected, Point3D actual, double tolerance, string what) => Close(expected.ToVector(), actual.ToVector(), tolerance, what);

    static void Close(Vector3D expected, Vector3D actual, double tolerance, string what)
    {
        double[] e = [expected.X, expected.Y, expected.Z], a = [actual.X, actual.Y, actual.Z];
        for (int i = 0; i < 3; i++)
            if (Math.Abs(e[i] - a[i]) > tolerance * Math.Max(1, Math.Abs(e[i])))
                throw new XunitException($"{what}: expected {expected.Describe("R")} got {actual.Describe("R")}");
    }

    // Euler angles can legitimately differ at a gimbal-lock singularity; compare the rotation instead
    static void SameRotation(Vector3D expectedAngles, Vector3D actualAngles, string what)
    {
        Frame3D e = Placement.At(new Point3D(0, 0, 0), Angle.FromDegrees(expectedAngles.X), Angle.FromDegrees(expectedAngles.Y), Angle.FromDegrees(expectedAngles.Z)).Frame;
        Frame3D a = Placement.At(new Point3D(0, 0, 0), Angle.FromDegrees(actualAngles.X), Angle.FromDegrees(actualAngles.Y), Angle.FromDegrees(actualAngles.Z)).Frame;
        Close(e.XDirection, a.XDirection, 1e-9, what + " x");
        Close(e.ZDirection, a.ZDirection, 1e-9, what + " z");
    }

    static void SamePlane(JsonElement expected, Frame3D actual, double tolerance, string what)
    {
        Close(P(expected.GetProperty("origin")), actual.Origin, tolerance, what + " origin");
        Close(V(expected.GetProperty("x")), actual.XDirection, tolerance, what + " x");
        Close(V(expected.GetProperty("y")), actual.YDirection, tolerance, what + " y");
        Close(V(expected.GetProperty("z")), actual.ZDirection, tolerance, what + " z");
    }

    [Fact]
    public void LocationsFromEulerAngles()
    {
        foreach (var c in Cases("location_euler"))
        {
            Placement loc = Placement.At(P(c.GetProperty("pos")), Angle.FromDegrees(V(c.GetProperty("angles")).X), Angle.FromDegrees(V(c.GetProperty("angles")).Y), Angle.FromDegrees(V(c.GetProperty("angles")).Z), Order(c));
            string what = $"{Order(c)} {V(c.GetProperty("angles"))}";
            Close(P(c.GetProperty("position")), loc.Origin, 1e-12, what);
            Close(V(c.GetProperty("orientation")), loc.Orientation, 1e-9, what);
            SamePlane(c.GetProperty("plane"), loc.Frame, 1e-12, what);
        }
    }

    [Fact]
    public void LocationOperations()
    {
        foreach (var c in Cases("location_ops"))
        {
            Placement a = Placement.At(P(c.GetProperty("a_pos")), Angle.FromDegrees(V(c.GetProperty("a_orient")).X), Angle.FromDegrees(V(c.GetProperty("a_orient")).Y), Angle.FromDegrees(V(c.GetProperty("a_orient")).Z));
            Placement b = Placement.At(P(c.GetProperty("b_pos")), Angle.FromDegrees(V(c.GetProperty("b_orient")).X), Angle.FromDegrees(V(c.GetProperty("b_orient")).Y), Angle.FromDegrees(V(c.GetProperty("b_orient")).Z));
            int n = c.GetProperty("n").GetInt32();
            void Same(string name, Placement actual)
            {
                var expected = c.GetProperty(name);
                Close(P(expected[0]), actual.Origin, 1e-9, name);
                SameRotation(V(expected[1]), actual.Orientation, name);
            }
            Same("product", a * b);
            Same("inverse", a.Inverted());
            Same("power", a.Power(n));
            Same("negated", Placement.FromFrame(a.Frame.Reversed()));
        }
    }

    [Fact]
    public void MirroredLocations()
    {
        foreach (var c in Cases("location_mirror"))
        {
            Placement loc = Placement.At(P(c.GetProperty("pos")), Angle.FromDegrees(V(c.GetProperty("orient")).X), Angle.FromDegrees(V(c.GetProperty("orient")).Y), Angle.FromDegrees(V(c.GetProperty("orient")).Z));
            Placement mirrored = loc.Mirrored(Frame3D.At(P(c.GetProperty("plane_origin")), zDirection: V(c.GetProperty("plane_z"))));
            Close(P(c.GetProperty("position")), mirrored.Origin, 1e-9, "mirror position");
            SameRotation(V(c.GetProperty("orientation")), mirrored.Orientation, "mirror orientation");
        }
    }

    [Fact]
    public void PlanesFromMirroringTransformations()
    {
        foreach (var c in Cases("plane_from_mirror"))
        {
            var p = P(c.GetProperty("point"));
            var d = V(c.GetProperty("dir")).ToDirection();
            var ax2 = new Kerf.Geometry.Frame3D(p, d);
            var trsf = new Kerf.Geometry.Transform3D();
            trsf = trsf.WithMirror(ax2);
            SamePlane(c.GetProperty("plane"), Placement.FromTransform(trsf).Frame, 1e-12, "mirror plane");
        }
    }

    [Fact]
    public void PlanesFromDirections()
    {
        foreach (var c in Cases("plane_dirs"))
        {
            var o = P(c.GetProperty("origin"));
            var z = V(c.GetProperty("z"));
            SamePlane(c.GetProperty("plane"), Frame3D.At(o, V(c.GetProperty("x")), z), 1e-12, "plane");
            SamePlane(c.GetProperty("no_x"), Frame3D.At(o, zDirection: z), 1e-12, "plane without x");
        }
    }

    [Fact]
    public void RotatedPlanes()
    {
        foreach (var c in Cases("plane_rotated"))
        {
            Frame3D p = Frame3D.At(P(c.GetProperty("origin")), V(c.GetProperty("x")), V(c.GetProperty("z"))).Rotated(Angle.FromDegrees(V(c.GetProperty("angles")).X), Angle.FromDegrees(V(c.GetProperty("angles")).Y), Angle.FromDegrees(V(c.GetProperty("angles")).Z), Order(c));
            SamePlane(c.GetProperty("plane"), p, 1e-12, $"rotated {Order(c)}");
        }
    }

    [Fact]
    public void VectorAngles()
    {
        foreach (var c in Cases("vector_angles"))
        {
            var a = V(c.GetProperty("a"));
            var b = V(c.GetProperty("b"));
            Assert.Equal(c.GetProperty("angle").GetDouble(), a.AngleTo(b).Degrees, 12);
            Assert.Equal(c.GetProperty("signed").GetDouble(), a.SignedAngleTo(b, new Vector3D(0, 0, -1)).Degrees, 12);
            Assert.Equal(c.GetProperty("signed_n").GetDouble(), a.SignedAngleTo(b, V(c.GetProperty("n"))).Degrees, 12);
        }
    }

    [Fact]
    public void AxisIntersections()
    {
        foreach (var c in Cases("axis_intersect"))
        {
            var hit = (Axis3D.Through(P(c.GetProperty("p1")), V(c.GetProperty("d1")))).Intersect(Axis3D.Through(P(c.GetProperty("p2")), V(c.GetProperty("d2"))));
            Close(P(c.GetProperty("point")), Assert.IsType<Point3D>(hit), 1e-9, "axis intersection");
        }
    }

    static double[] Doubles(JsonElement e) => e.EnumerateArray().Select(x => x.GetDouble()).ToArray();

    [Fact]
    public void ColorsFromComponents()
    {
        foreach (var c in Cases("colors_rgb"))
        {
            var input = Doubles(c.GetProperty("in"));
            var color = new Color(input[0], input[1], input[2], input[3]);
            Assert.Equal(Doubles(c.GetProperty("out")), Check.Of(color));
            // Python's repr printed whole numbers as "1.0"; .NET's invariant text is "1" (unit 10M1)
            Assert.Equal(System.Text.RegularExpressions.Regex.Replace(c.GetProperty("str").GetString()!, @"(?<=\d)\.0(?=\D)", ""), color.Describe());
        }
    }

    [Fact]
    public void ColorsFromNames()
    {
        foreach (var c in Cases("colors_named"))
        {
            var color = Color.Parse(c.GetProperty("name").GetString()!);
            Assert.Equal(Doubles(c.GetProperty("out")), Check.Of(color));
            // Python's repr printed whole numbers as "1.0"; .NET's invariant text is "1" (unit 10M1)
            Assert.Equal(System.Text.RegularExpressions.Regex.Replace(c.GetProperty("str").GetString()!, @"(?<=\d)\.0(?=\D)", ""), color.Describe());
        }
    }

    [Fact]
    public void CategoricalSets()
    {
        foreach (var c in Cases("colors_categorical"))
        {
            var colors = Color.CategoricalSet(c.GetProperty("count").GetInt32(), c.GetProperty("hue").GetDouble());
            var expected = c.GetProperty("out").EnumerateArray().Select(Doubles).ToArray();
            Assert.Equal(expected.Length, colors.Count);
            for (int i = 0; i < expected.Length; i++)
                Assert.Equal(expected[i], Check.Of(colors[i]));
        }
    }
}
