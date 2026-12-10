// Every face's mesh is measured against its surface once made, whatever kind of surface it is (kernel, branch
// fix/silent-wrongs): only spheres and tori were, so a B-spline extrusion meshed at 0.001 mm came out 0.0107 mm off, 10.7
// times, with no warning. A mesh that misses its tolerance now warns, mesh.deflection-exceeded, with the largest
// distance and the tolerance as its values; one that keeps to it says nothing. Each figure here is checked against an
// independent measure of the triangles.
using Kerf.Meshing;
using Kerf.Modeling.Tests.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;
using FaceMesh = Kerf.Meshing.FaceMesh;
using ShapeMesh = Kerf.Meshing.ShapeMesh;

public class MeshToleranceTests
{
    private const string Code = "mesh.deflection-exceeded";

    private static Point3D P(double x, double y) => new(x, y, 0);

    // A closed cubic B-spline through eight points (the exactness audit's blob)
    private static Wire Blob()
    {
        (double X, double Y)[] points = [(13, 1), (5, 7), (-2, 20), (-6, 8), (-8, -2), (-10, -8), (0, -16), (16, -12)];
        var middle = P((points[0].X + points[^1].X) / 2, (points[0].Y + points[^1].Y) / 2);
        List<Point3D> poles = [middle, .. points.Select(p => P(p.X, p.Y)), middle];
        int spans = poles.Count - 3;
        List<double> knots = [0, 0, 0, .. Enumerable.Range(0, spans + 1).Select(i => (double)i), spans, spans, spans];
        return global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new BSpline(poles, knots, 3).Edge]).Value;
    }

    private static Result<ShapeMesh> Meshed(Shape shape, double tolerance) =>
        shape.Mesh(new MeshOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(15 * Math.PI / 180), IsRelative = false });

    // The weights of the points measured on each triangle: its middle, between it and each corner, the sides' midpoints and
    // nearer each corner
    private static readonly (int A, int B, int C)[] Weights =
        [(4, 4, 4), (6, 3, 3), (3, 6, 3), (3, 3, 6), (6, 6, 0), (0, 6, 6), (6, 0, 6), (8, 2, 2), (2, 8, 2), (2, 2, 8)];

    // The furthest the curved faces' triangles are from the surface, by the distance given, every step-th triangle measured
    private static double Worst(ShapeMesh mesh, Func<FaceMesh, Point3D, double> distance, int step = 1)
    {
        double worst = 0;
        foreach (var face in mesh.Faces)
        {
            if (face.Kind == SurfaceKind.Plane)
                continue;
            var nodes = face.ToNodeArray();
            var triangles = face.ToTriangleArray();
            for (int t = 0; t < triangles.Length; t += step)
            {
                var (a, b, c) = (nodes[triangles[t].A], nodes[triangles[t].B], nodes[triangles[t].C]);
                foreach (var (i, j, k) in Weights)
                {
                    double s = i + j + k;
                    var p = new Point3D((i * a.X + j * b.X + k * c.X) / s, (i * a.Y + j * b.Y + k * c.Y) / s, (i * a.Z + j * b.Z + k * c.Z) / s);
                    worst = Math.Max(worst, distance(face, p));
                }
            }
        }
        return worst;
    }

    private static double ToFace(FaceMesh face, Point3D p) => ((Shape)face.Face).DistanceTo(global::Kerf.Construction.ShapeFactory.VertexAt(p));

    private static double Value(Diagnostic warning, string name) => warning.Values.Single(v => v.Name == name).Value;

    [Theory]
    [InlineData(0.005)]
    [InlineData(0.002)]
    [InlineData(0.001)]
    public void A_B_spline_extrusion_that_misses_its_tolerance_warns_with_how_far(double tolerance)
    {
        var made = Meshed(Extrude([global::Kerf.Construction.ShapeFactory.FromWire(Blob()).Value], 5).Value.Shape, tolerance);
        Assert.True(made.IsSuccess);
        // The side's distance from its surface is the distance across from the blob, its points at any height
        var blob = (Shape)Blob();
        double worst = Worst(made.Value, (_, p) => blob.DistanceTo(global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(p.X, p.Y, 0))));
        Assert.True(worst > tolerance, $"The extrusion now keeps to {tolerance}: {worst}");
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        Assert.Equal(tolerance, Value(warning, "tolerance"), 15);
        // The bound is never under what the independent measure finds, and the furthest point measured is about it
        Assert.True(Value(warning, "largest") >= worst * (1 - 1e-6), $"{Value(warning, "largest")} for {worst}");
        Assert.InRange(Value(warning, "measured"), 0.95 * worst, 1.05 * worst);
    }

    [Fact]
    public void A_revolved_spline_that_misses_its_tolerance_warns()
    {
        // Found by measuring every triangle: 1.037 times its tolerance of 0.01, which a sample of 600 triangles had missed
        var made = Meshed(Vase(), 0.01);
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        double measured = Value(warning, "measured");
        Assert.InRange(measured, 0.0101, 0.0110);
        double worst = Worst(made.Value, ToFace);
        Assert.InRange(worst, 0.95 * measured, 1.05 * measured);
        Assert.True(Value(warning, "largest") >= worst * (1 - 1e-6));
    }

    private static Shape Vase()
    {
        var profile = global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Spline([new Point3D(5, 0, 0), new Point3D(8, 0, 5), new Point3D(4, 0, 12), new Point3D(6, 0, 20)]).Edge,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(6, 0, 20), new Point3D(0, 0, 20)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 20), new Point3D(0, 0, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 0, 0)).Value]).Value;
        return Revolve([global::Kerf.Construction.ShapeFactory.FromWire(profile).Value], Axis3D.ZAxis, Angle.FromDegrees(360)).Value.Shape;
    }

    // The review's cases, meshed at Swarf's angle of 0.1: two over their tolerance by a little, between the seven points the
    // first measure took, and a box's corner spheres it overstated (decision 2868)
    private static Result<ShapeMesh> Fine(Shape shape, double tolerance) =>
        shape.Mesh(new MeshOptions { LinearDeflection = tolerance, AngularDeflection = Angle.FromRadians(0.1), IsRelative = false });

    [Theory]
    [InlineData("duct", 0.01)]
    [InlineData("filleted cylinder", 0.001)]
    public void A_mesh_a_little_over_between_samples_warns(string name, double tolerance)
    {
        Shape shape = name == "duct"
            ? ((Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value, global::Kerf.Construction.ShapeFactory.Polygon([new Point3D(8, 8, 20), new Point3D(-8, 8, 20), new Point3D(-8, -8, 20), new Point3D(8, -8, 20)], closed: true).Value]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape)
            : FilletedCylinder();
        var made = Fine(shape, tolerance);
        double worst = Worst(made.Value, ToFace, Math.Max(1, made.Value.TriangleCount / 20000));
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        // Never understated: at least the independent measure, and the furthest point measured past the tolerance too
        Assert.True(Value(warning, "largest") >= worst * (1 - 1e-6), $"{Value(warning, "largest")} for {worst}");
        Assert.True(Value(warning, "measured") > tolerance);
    }

    // Whether the mesh is off or only may be, as a value a caller can read without the words: the duct at 0.01 has a point
    // proven past its tolerance, so it "is further", 1; the bump loft (a cubic with knot spans of 0.01) at 0.001 has only
    // a bound that can't confirm it within, so it "may be", 0
    [Theory]
    [InlineData("duct", 0.01, 1)]
    [InlineData("bump loft", 0.001, 0)]
    public void The_warning_says_whether_the_mesh_is_off_or_may_be(string name, double tolerance, double proven)
    {
        static Point3D Q(double x, double y, double z) => new(x, y, z);
        double[] knots = [0, 0, 0, 0, 1, 1.01, 1.02, 2, 2, 2, 2];
        Shape shape = name == "duct"
            ? ((Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 10)).Value]).Value, global::Kerf.Construction.ShapeFactory.Polygon([Q(8, 8, 20), Q(-8, 8, 20), Q(-8, -8, 20), Q(8, -8, 20)], closed: true).Value]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape)
            : global::Kerf.Construction.Sweeps.Loft([
                global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new BSpline([Q(-10, 0, 0), Q(-5, 0, 0), Q(-0.05, 0, 0), Q(0, 3, 0), Q(0.05, 0, 0), Q(5, 0, 0), Q(10, 0, 0)], knots, 3).Edge]).Value,
                global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new BSpline([Q(-10, 0, 10), Q(-5, 0, 10), Q(-0.5, 0, 10), Q(0, 1, 10), Q(0.5, 0, 10), Q(5, 0, 10), Q(10, 0, 10)], knots, 3).Edge]).Value],
                new global::Kerf.Construction.LoftOptions { MakeSolid = false }).Value.Shape;
        var made = Fine(shape, tolerance);
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        Assert.Equal(proven, Value(warning, "proven"));
        // As the words say: the duct's three curved faces "are further", the bump's face "may be"
        Assert.Matches(proven == 1 ? @"\b(is|are) further from" : @"\bmay be further from", warning.Message);
        // The value agrees with the figures: a point past the tolerance only where it's proven
        if (proven == 1)
        {
            Assert.True(Value(warning, "measured") > tolerance);
        }
        else
        {
            Assert.True(Value(warning, "largest") > tolerance);
        }
    }

    private static Shape FilletedCylinder()
    {
        var cylinder = new Cylinder(10, 20);
        return Fillet(cylinder, cylinder.Edges().Where(GeometryKind.Circle).GroupBy(Axis3D.ZAxis).Last(), 1).Value.Shape;
    }

    [Theory]
    [InlineData(0.002)]
    [InlineData(0.00242)]
    [InlineData(0.002662)]
    public void A_filleted_boxs_corner_spheres_within_their_tolerance_say_nothing(double tolerance)
    {
        // A sphere's triangle is bounded exactly, R less the least distance from the centre: the first bound, a tangent plane,
        // said 1.37 times too much
        var box = new Box(30, 20, 10);
        var made = Fine(Fillet(box, box.Edges(), 2).Value.Shape, tolerance);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code.Value == Code);
        Assert.InRange(Worst(made.Value, ToFace, Math.Max(1, made.Value.TriangleCount / 4000)), 0, tolerance);
    }

    public static TheoryData<string, double> Holding => new()
    {
        { "cylinder", 0.01 }, { "cylinder", 0.001 }, { "small cylinder", 0.001 },
        { "sphere", 0.1 }, { "sphere", 0.01 },
        { "torus", 0.1 }, { "torus", 0.01 },
        { "cone", 0.01 }, { "cone", 0.001 },
        { "S", 0.01 }, { "S", 0.001 },
        { "vase", 0.001 },
        { "M3 sleeve", 0.01 }, { "M3 sleeve", 0.001 },
    };

    [Theory]
    [MemberData(nameof(Holding))]
    public void A_mesh_that_keeps_to_its_tolerance_isnt_said_to_be_over_it(string name, double tolerance)
    {
        // Each surface's distance in closed form where it has one, else Kerf's distance to the face, on every triangle or,
        // for the larger meshes, a spread of them
        Func<FaceMesh, Point3D, double> distance = name switch
        {
            "cylinder" => (_, p) => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 10),
            "small cylinder" => (_, p) => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 1.5),
            "sphere" => (_, p) => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y + p.Z * p.Z) - 10),
            "torus" => (_, p) => Math.Abs(Math.Sqrt(Math.Pow(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 10, 2) + p.Z * p.Z) - 3),
            _ => ToFace,
        };
        Shape shape = name switch
        {
            "cylinder" => new Cylinder(10, 20).Shape,
            "small cylinder" => new Cylinder(1.5, 3).Shape,
            "sphere" => new Sphere(10).Shape,
            "torus" => new Torus(10, 3).Shape,
            "cone" => new Cone(10, 4, 10).Shape,
            "S" => Extrude([Text.Make("S", 10, new ModelTextOptions { Font = "Liberation Sans" }).Value.Faces()[0]], 2).Value.Shape,
            "vase" => Vase(),
            _ => Sleeve(),
        };
        var made = Meshed(shape, tolerance);
        Assert.True(made.IsSuccess);
        // Nothing said, or, where the furthest point is within a part in a thousand of the tolerance and the bound can't
        // confirm it (the S at 0.001, 0.9989 times), only that it couldn't be confirmed: its furthest point within
        if (made.Diagnostics.FirstOrDefault(d => d.Code.Value == Code) is { } warning)
        {
            Assert.Contains("couldn't be confirmed within the deflection", warning.Message);
            Assert.InRange(Value(warning, "measured"), 0.99 * tolerance, tolerance);
            Assert.InRange(Value(warning, "largest"), tolerance, 1.01 * tolerance);
        }
        int step = distance == ToFace ? Math.Max(1, made.Value.TriangleCount / 3000) : 1;
        Assert.InRange(Worst(made.Value, distance, step), 0, tolerance);
    }

    // A figure stated as fact must be true (decision 2869). A torus's guard's figure is the mesh's before its last pass: the
    // filleted cylinder at 0.002928 said 0.005061 where the torus is 0.003556 off, and at 0.004716 said 0.006973 for 0.004736.
    // Only the mesh's own measure is said now: a torus's points are footed in closed form, so its point is its distance
    [Theory]
    [InlineData(0.002928)]
    [InlineData(0.004716)]
    public void A_guards_stale_figure_isnt_said(double tolerance)
    {
        var made = Fine(FilletedCylinder(), tolerance);
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        double worst = Worst(made.Value, (face, p) => face.Kind == SurfaceKind.Torus ? ToFace(face, p) : 0, Math.Max(1, made.Value.TriangleCount / 20000));
        double measured = Value(warning, "measured");
        Assert.InRange(measured, worst * 0.98, worst * 1.02);
        Assert.InRange(Value(warning, "largest"), measured, measured * 1.05);
        Assert.Contains($"a point of it is {measured:G4} from it", warning.Message);
    }

    // A rational dome (its middle pole weighted 30) meshed by four triangles at 0.1: Newton's method finds no foot for its
    // furthest points, whose distance to the point of the surface it reached was said as their distance ("a point of it is
    // 2.55 from it", where none is further than 0.39). A point that isn't footed is said only as at most that far, and a
    // point footed only after its nearest over the whole surface is searched for from the poles, as at least that far
    [Fact]
    public void A_point_that_cant_be_footed_isnt_said_as_its_distance()
    {
        Point3D[] poles = [new(-10, -10, 0), new(0, -10, 0), new(10, -10, 0), new(-10, 0, 0), new(0, 0, 10), new(10, 0, 0), new(-10, 10, 0), new(0, 10, 0), new(10, 10, 0)];
        double[] weights = [1, 1, 1, 1, 30, 1, 1, 1, 1];
        var dome = global::Kerf.Construction.ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(poles, 3, 3), new Grid<double>(weights, 3, 3)), checkResult: true).Value;
        var made = Fine(dome, 0.1);
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        Assert.Contains("a point that couldn't be footed on the surface is at most 2.55 from it", warning.Message);
        // The point said is proven at least that far from the whole surface: no more than the furthest of a dense spread
        // of the four triangles' points from the face, a part in a hundred allowed for the spread
        Assert.Contains("is at least", warning.Message);
        double densest = 0;
        var nodes = made.Value.Faces[0].ToNodeArray();
        foreach (var triangle in made.Value.Faces[0].ToTriangleArray())
        {
            var (a, b, c) = (nodes[triangle.A], nodes[triangle.B], nodes[triangle.C]);
            for (int i = 0; i <= 40; i++)
            {
                for (int j = 0; i + j <= 40; j++)
                {
                    double x = i / 40.0, y = j / 40.0, z = 1 - x - y;
                    var p = new Point3D(x * a.X + y * b.X + z * c.X, x * a.Y + y * b.Y + z * c.Y, x * a.Z + y * b.Z + z * c.Z);
                    densest = Math.Max(densest, ToFace(made.Value.Faces[0], p));
                }
            }
        }

        Assert.InRange(Value(warning, "measured"), 0, densest * 1.01);
    }

    // Rational arcs bounded from their poles (decision 2869): an extrusion's and a revolution's bounds are never under the
    // independent measure, and a revolution's point past its tolerance is said as at least its distance
    [Theory]
    [InlineData("extruded", 20, 0.01)]
    [InlineData("extruded", 100, 0.001)]
    [InlineData("revolved", 20, 0.01)]
    public void A_rational_arcs_bound_from_its_poles_holds(string how, double weight, double tolerance)
    {
        bool extruded = how == "extruded";
        var arc = extruded ? new Bezier([P(-10, 0), P(0, 10), P(10, 0)], [1, weight, 1]).Edge
                           : new Bezier([new Point3D(2, 0, 0), new Point3D(12, 0, 10), new Point3D(2, 0, 20)], [1, weight, 1]).Edge;
        Shape shape = extruded
            ? Extrude([global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([arc, global::Kerf.Construction.ShapeFactory.Line(P(10, 0), P(-10, 0)).Value]).Value).Value], 5).Value.Shape
            : Revolve([global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([arc, global::Kerf.Construction.ShapeFactory.Line(new Point3D(2, 0, 20), new Point3D(0, 0, 20)).Value, global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 20), new Point3D(0, 0, 0)).Value,
                global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(2, 0, 0)).Value]).Value).Value], Axis3D.ZAxis, Angle.FromDegrees(360)).Value.Shape;
        var made = Fine(shape, tolerance);
        // The arc's face's distance in closed form from the arc: across the extrusion, or in the point's half-plane through
        // the axis of the revolution
        var profile = (Shape)arc;
        double worst = Worst(made.Value, (face, p) => face.Kind is SurfaceKind.SurfaceOfExtrusion or SurfaceKind.SurfaceOfRevolution
            ? profile.DistanceTo(global::Kerf.Construction.ShapeFactory.VertexAt(extruded ? new Point3D(p.X, p.Y, 0) : new Point3D(Math.Sqrt(p.X * p.X + p.Y * p.Y), 0, p.Z)))
            : 0, Math.Max(1, made.Value.TriangleCount / 4000));
        if (made.Diagnostics.FirstOrDefault(d => d.Code.Value == Code) is not { } warning)
        {
            Assert.InRange(worst, 0, tolerance);
            return;
        }

        Assert.True(Value(warning, "largest") >= worst * (1 - 1e-6), $"{Value(warning, "largest")} for {worst}");
        Assert.DoesNotContain("sampled, not proven", warning.Message);
        if (worst > tolerance)
        {
            Assert.StartsWith("Face 0 is further from its surface than the deflection: a point of it is at least", warning.Message);
        }
    }

    // An M3 × 0.5 sleeve cut through 6, as Swarf cuts a threaded hole
    private static Shape Sleeve()
    {
        var sleeve = new ThreadSleeve(3, 0.5, 0.2, 6, Through: true, LeftHanded: false);
        return sleeve.Blank().Subtract(sleeve.Tools()).Value.Shape;
    }
}
