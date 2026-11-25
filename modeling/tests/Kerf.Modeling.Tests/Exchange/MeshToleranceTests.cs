// Every face's mesh is measured against its surface once made, whatever kind of surface it is (kernel, branch
// fix/silent-wrongs): only spheres and tori were, so a B-spline extrusion meshed at 0.001 mm came out 0.0107 mm off, 10.7
// times, with no warning. A mesh that misses its tolerance now warns, meshing.deflection-exceeded, with the largest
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
    private const string Code = "meshing.deflection-exceeded";

    private static Point3D P(double x, double y) => new(x, y, 0);

    // A closed cubic B-spline through eight points (the exactness audit's blob)
    private static Wire Blob()
    {
        (double X, double Y)[] points = [(13, 1), (5, 7), (-2, 20), (-6, 8), (-8, -2), (-10, -8), (0, -16), (16, -12)];
        var middle = P((points[0].X + points[^1].X) / 2, (points[0].Y + points[^1].Y) / 2);
        List<Point3D> poles = [middle, .. points.Select(p => P(p.X, p.Y)), middle];
        int spans = poles.Count - 3;
        List<double> knots = [0, 0, 0, .. Enumerable.Range(0, spans + 1).Select(i => (double)i), spans, spans, spans];
        return Wire.Make([Edge.MakeBSpline(poles, knots, 3)]);
    }

    private static Result<ShapeMesh> Meshed(Shape shape, double tolerance) =>
        shape.Mesh(new MeshOptions { LinearDeflection = tolerance, AngularDeflection = 15 * Math.PI / 180, Relative = false });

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
            var nodes = face.GetNodes();
            var triangles = face.GetTriangles();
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

    private static double ToFace(FaceMesh face, Point3D p) => ((Shape)face.Face).DistanceTo(Vertex.Make(p));

    private static double Value(Diagnostic warning, string name) => warning.Values.Single(v => v.Name == name).Value;

    [Theory]
    [InlineData(0.005)]
    [InlineData(0.002)]
    [InlineData(0.001)]
    public void A_B_spline_extrusion_that_misses_its_tolerance_warns_with_how_far(double tolerance)
    {
        var made = Meshed(Extrude([Face.Make(Blob())], 5).Value.Shape, tolerance);
        Assert.True(made.IsSuccess);
        // The side's distance from its surface is the distance across from the blob, its points at any height
        var blob = (Shape)Blob();
        double worst = Worst(made.Value, (_, p) => blob.DistanceTo(Vertex.Make(new Point3D(p.X, p.Y, 0))));
        Assert.True(worst > tolerance, $"The extrusion now keeps to {tolerance}: {worst}");
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        Assert.Equal(tolerance, Value(warning, "tolerance"), 15);
        // The figure is the mesh's: at least what the independent measure finds, and not much more
        Assert.InRange(Value(warning, "largest"), 0.98 * worst, 1.1 * worst);
    }

    [Fact]
    public void A_revolved_spline_that_misses_its_tolerance_warns()
    {
        // Found by measuring every triangle: 1.037 times its tolerance of 0.01, which a sample of 600 triangles had missed
        var made = Meshed(Vase(), 0.01);
        var warning = Assert.Single(made.Diagnostics, d => d.Code.Value == Code);
        double largest = Value(warning, "largest");
        Assert.InRange(largest, 0.0101, 0.0110);
        Assert.InRange(Worst(made.Value, ToFace), 0.98 * largest, largest * (1 + 1e-6));
    }

    private static Shape Vase()
    {
        var profile = Wire.Make([Edge.MakeSpline([new Point3D(5, 0, 0), new Point3D(8, 0, 5), new Point3D(4, 0, 12), new Point3D(6, 0, 20)]),
            Edge.MakeLine(new Point3D(6, 0, 20), new Point3D(0, 0, 20)), Edge.MakeLine(new Point3D(0, 0, 20), new Point3D(0, 0, 0)),
            Edge.MakeLine(new Point3D(0, 0, 0), new Point3D(5, 0, 0))]);
        return Revolve([Face.Make(profile)], Axis.Z, 360).Value.Shape;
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
    public void A_mesh_that_keeps_to_its_tolerance_says_nothing(string name, double tolerance)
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
            "S" => Extrude([MakeText("S", 10, "Liberation Sans").Value.Faces()[0]], 2).Value.Shape,
            "vase" => Vase(),
            _ => Sleeve(),
        };
        var made = Meshed(shape, tolerance);
        Assert.True(made.IsSuccess);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code.Value == Code);
        int step = distance == ToFace ? Math.Max(1, made.Value.TriangleCount / 3000) : 1;
        Assert.InRange(Worst(made.Value, distance, step), 0, tolerance);
    }

    // An M3 × 0.5 sleeve cut through 6, as Swarf cuts a threaded hole
    private static Shape Sleeve()
    {
        var sleeve = new ThreadSleeve(3, 0.5, 0.2, 6, Through: true, LeftHanded: false);
        return sleeve.Blank().Subtract(sleeve.Tools()).Value.Shape;
    }
}
