// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Drawing;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A mesh whose sphere or torus faces their guards leave further from the surface than the deflection succeeds with a
/// warning, <c>mesh.deflection-exceeded</c>, naming the faces and giving the furthest (decision 2071). The mesh is
/// the one it was without the warning: the warning only reads what the guards measured.
/// </summary>
public class MeshDeflectionWarningTests
{
    // A cylinder of radius 10 and height 40, its top edge filleted at 0.3: at a relative deflection of 0.005 and an angle
    // of 0.5 its fillet, a torus, is 1.005 times its deflection by its guard's measure
    internal static Shape FilletedCylinder()
    {
        Shape cylinder = new ApiMakeCylinder(10, 40).Shape();
        var fillet = new MakeFillet(cylinder);
        foreach (Shape edge in MeshExtraction.Edges(cylinder))
        {
            var curve = new EdgeCurveAdaptor(ShapeCasts.Edge(edge));
            if (curve.GetType() == CurveKind.Circle && curve.Value(curve.FirstParameter()).Z > 39)
            {
                fillet.Add(0.3, ShapeCasts.Edge(edge));
            }
        }

        return fillet.Shape();
    }

    internal static MeshOptions Relative(double coefficient, double angle) =>
        new() { LinearDeflection = coefficient, AngularDeflection = Angle.FromRadians(angle), IsRelative = true };

    [Fact]
    public void A_fillet_torus_of_Bottom_over_its_deflection_gives_the_warning_with_its_figures()
    {
        // data/occ's Bottom at a relative deflection of 0.005: three fillet tori over, by 13O's survey and by their
        // guards, face 123 1.129 times its deflection. Bounded on every face once meshed (decisions 2860, 2868), more are
        // over or can't be confirmed within: a cylinder, face 275, the furthest, a point of it 1.458 times out, confirmed by
        // Kerf's distance to the face, and faces the bound can't confirm within (a B-spline face whose second derivative
        // runs to 1e5 on a short knot span, its points within). Bounded from their poles, with the small triangles still
        // undecided halved (decision 2869), 14: thirteen confirmed within are no longer named, and two B-spline faces
        // the sampled bound had passed can't be confirmed (faces 33 and 34, 22 triangles each, their points 0.04 from them)
        Shape shape = BrepTools.Cleaned(BRepMeshModelKit.ReadDataOcc("Bottom.brep"));
        Result<ShapeMesh> meshed = Mesher.Mesh(shape, Relative(0.005, 0.5));

        Assert.True(meshed.IsSuccess);
        Diagnostic warning = Assert.Single(meshed.Diagnostics);
        Assert.Equal(MeshDiagnostics.DeflectionExceeded, warning.Code);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.StartsWith("14 faces (faces 31, 33, 34, 49, 71, 123, 150, 152, 187, 197 and 4 more) are, or may be, further from their surfaces than the "
                          + "deflection: the furthest, face 275: a point of it is 0.1021 from it, 1.458 times the deflection of 0.07 (relative mode's for that face)",
                          warning.Message);
        Assert.Equal(0.1021, warning.Values.Single(v => v.Name == "measured").Value, 4);
        Assert.Equal(0.07, warning.Values.Single(v => v.Name == "tolerance").Value, 4);

        // The faces named are the mesh's own, by index: the three tori among them
        List<Shape> faces = MeshExtraction.Faces(shape);
        foreach (int torusFace in new[] { 49, 71, 123 })
        {
            Assert.Contains(faces[torusFace], warning.Shapes.ToArray(), ShapeComparer.Same);
            Assert.Equal(SurfaceKind.Torus, new FaceSurfaceAdaptor(ShapeCasts.Face(faces[torusFace])).GetType());
        }

        // The figures are the mesh's: measured from the torus at 13 points a triangle, face 123 is 0.1421 from it, as its
        // guard says; from the cylinder, face 275 is as far as the warning says
        FaceMesh face = meshed.Value.Faces[123];
        Assert.True(face.Face.IsSame(faces[123]));
        Torus3D torus = new FaceSurfaceAdaptor(face.Face).Torus();
        Assert.InRange(Furthest(torus, face), 0.1421 * 0.995, 0.1421 * 1.005);
        FaceMesh side = meshed.Value.Faces[275];
        Cylinder3D cylinder = new FaceSurfaceAdaptor(side.Face).Cylinder();
        Assert.InRange(Furthest(cylinder, side), 0.1021 * 0.995, 0.1021 * 1.000001);
    }

    // The furthest distance from the cylinder over each triangle's 12 points on a grid of quarters (its corners left out)
    // and its centroid
    private static double Furthest(Cylinder3D cylinder, FaceMesh face)
    {
        Point3D o = cylinder.Origin;
        Direction3D z = cylinder.Axis.Direction;
        double worst = 0;
        Point3D[] nodes = face.ToNodeArray();
        foreach (Kerf.Meshing.MeshTriangle t in face.ToTriangleArray())
        {
            Point3D a = nodes[t.A], b = nodes[t.B], c = nodes[t.C];
            foreach ((double i, double j, double k) in Quarters)
            {
                double x = (i * a.X + j * b.X + k * c.X) / 4 - o.X, y = (i * a.Y + j * b.Y + k * c.Y) / 4 - o.Y, w = (i * a.Z + j * b.Z + k * c.Z) / 4 - o.Z;
                double h = x * z.X + y * z.Y + w * z.Z;
                double rx = x - h * z.X, ry = y - h * z.Y, rz = w - h * z.Z;
                worst = Math.Max(worst, Math.Abs(Math.Sqrt(rx * rx + ry * ry + rz * rz) - cylinder.Radius));
            }
        }

        return worst;
    }

    // The weights, in quarters, of a triangle's points on a grid of quarters, its corners left out, and its centroid
    private static readonly (double, double, double)[] Quarters =
    [
        .. from i in Enumerable.Range(0, 5) from j in Enumerable.Range(0, 5 - i) let k = 4 - i - j where i < 4 && j < 4 && k < 4 select ((double)i, (double)j, (double)k),
        (4.0 / 3, 4.0 / 3, 4.0 / 3),
    ];

    [Fact]
    public void A_mesh_within_its_deflection_gives_no_warning()
    {
        // A torus and a sphere at relative deflections, and the filleted cylinder at an absolute one: all within
        Assert.Empty(Mesher.Mesh(new MakeTorus(10, 2).Shape(), Relative(0.01, 0.5)).Diagnostics);
        Assert.Empty(Mesher.Mesh(new MakeSphere(10).Shape(), Relative(0.001, 0.5)).Diagnostics);
        Assert.Empty(Mesher.Mesh(FilletedCylinder(), new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.5) }).Diagnostics);
        Assert.Empty(Mesher.Mesh(FilletedCylinder(), Relative(0.01, 0.5)).Diagnostics);
    }

    [Fact]
    public void A_face_a_little_over_inside_its_triangles_is_refined_within_and_the_bound_confirms_it()
    {
        // data/occ's MODERN_Cooker_1 at a relative deflection of 0.002: four fillet tori were 1.035 times their deflection
        // at the midpoints of their triangles' medians, where the guard measured nothing, with no warning (decision 2071's
        // 25 faces); the guard now measures there and refines them within (decision 2102). The bound on each mesh once made
        // (decision 2868) couldn't confirm four of them within, by three parts in a thousand; halving the small triangles
        // still undecided at the finest division (decision 2869) confirms them, and nothing is said
        Shape shape = BrepTools.Cleaned(BRepMeshModelKit.ReadDataOcc("MODERN_Cooker_1.brep"));
        Result<ShapeMesh> meshed = Mesher.Mesh(shape, Relative(0.002, 0.5));

        Assert.True(meshed.IsSuccess);
        Assert.Empty(meshed.Diagnostics);
        ToolParameters parameters = BRepMeshModelKit.Params(0.002, 0.5, isRelative: true);
        ModelModel model = BRepMeshModelKit.Model(shape, parameters, BRepMeshModelKit.Stage.Healed);
        List<Shape> faces = MeshExtraction.Faces(shape);
        int tori = 0;
        for (int i = 0; i < model.FacesNb(); i++)
        {
            Face face = model.GetFace(i).GetFace();
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Torus)
            {
                continue;
            }

            int index = faces.FindIndex(f => f.IsSame(face));
            double furthest = Furthest(surface.Torus(), meshed.Value.Faces[index]);
            Assert.True(furthest <= model.GetFace(i).GetDeflection() * 1.001, $"face {index}: {furthest:G4} for {model.GetFace(i).GetDeflection():G4}");
            tori++;
        }

        Assert.Equal(12, tori);
    }

    [Fact]
    public void Meshes_at_an_absolute_deflection_are_unchanged_by_the_measure_inside()
    {
        // The measure inside a triangle, taken once the control has nothing left to add, finds nothing on a mesh within
        // its deflection (decision 2102): the same triangles and nodes as before it, at an absolute deflection. Taken
        // beside the centre's measure instead, the pin's fillet, 0.84 of its deflection, got 1,300 triangles
        ShapeMesh torus = Mesher.Mesh(new MakeTorus(10, 2).Shape(), new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.5) }).Value;
        Assert.Equal((2548, 1350), (torus.TriangleCount, torus.NodeCount));
        ShapeMesh pin = Mesher.Mesh(FilletedCylinder(), new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.5) }).Value;
        Assert.Equal((1206, 749), (pin.TriangleCount, pin.NodeCount));
    }

    [Fact]
    public void The_filleted_cylinder_gives_the_warning_and_the_same_mesh_serially_and_in_parallel()
    {
        Result<ShapeMesh> parallel = Mesher.Mesh(FilletedCylinder(), Relative(0.005, 0.5));
        Result<ShapeMesh> serial = Mesher.Mesh(FilletedCylinder(), Relative(0.005, 0.5) with { Parallel = false });
        Diagnostic warning = Assert.Single(parallel.Diagnostics);
        Assert.Equal(MeshDiagnostics.DeflectionExceeded, warning.Code);
        // The torus's guard reads 1.005 times at its medians' midpoints; the bound on every face's mesh once made (decisions
        // 2860, 2868) finds a point 1.032 times out, and bounds the mesh at 1.039
        Assert.StartsWith("Face 2 is further from its surface than the deflection: a point of it is 0.05586 from it, 1.032 times the deflection of 0.05412", warning.Message);
        Assert.Equal(warning.Message, Assert.Single(serial.Diagnostics).Message);
        Assert.Equal(parallel.Value.Triangles.ToArray(), serial.Value.Triangles.ToArray());
        Assert.Equal(parallel.Value.NodePositions.ToArray(), serial.Value.NodePositions.ToArray());
    }

    // A figure the warning states as fact is true (decision 2869): a point's distance is said exactly from a closed form,
    // as at least where its nearest over the whole surface was searched for from the poles, and from its foot only
    // elsewhere, where the face only "may be" further; a point with no foot only as at most; a bound sampled says so
    [Theory]
    [InlineData((int)FootKind.Exact, true, "Face 0 is further from its surface than the deflection: a point of it is 0.012 from it, 1.200 times the deflection of 0.01, and the mesh up to 0.013.")]
    [InlineData((int)FootKind.AtLeast, true, "Face 0 is further from its surface than the deflection: a point of it is at least 0.012 from it, 1.200 times the deflection of 0.01, and the mesh up to 0.013.")]
    [InlineData((int)FootKind.Local, false, "Face 0 may be further from its surface than the deflection: it couldn't be confirmed within the deflection of 0.01: its furthest point measured is 0.012 from its foot on it, the nearest point about it, though not proven the nearest of all, 1.200 times the deflection, but the bound on the mesh is 0.013, a bound from the surface's curvature sampled, not proven, on this kind of surface.")]
    public void The_warning_says_each_figure_as_it_is_known(int kind, bool proven, string expected)
    {
        Shape face = new MakeSphere(10).Shape();
        Diagnostic warning = Mesher.DeflectionWarning([new ExceededFace(0, face, 0.01, 0.013, 0.012, 0.0, proven, (FootKind)kind)], relative: false, part: null);
        Assert.StartsWith(expected, warning.Message);
        // The value `proven` says the same as the words: 1 for "is further", 0 for "may be"
        Assert.Equal(expected.Contains(" is further", StringComparison.Ordinal) ? 1 : 0, Proven(warning));
    }

    private static double Proven(Diagnostic warning) => warning.Values.Single(v => v.Name == "proven").Value;

    // Of several faces, the value is 1 where any is proven past its deflection, as the furthest named is then that one
    [Theory]
    [InlineData((int)FootKind.Local, (int)FootKind.Local, 0, "2 faces (faces 0, 1) may be further")]
    [InlineData((int)FootKind.Local, (int)FootKind.AtLeast, 1, "2 faces (faces 0, 1) are, or may be, further")]
    [InlineData((int)FootKind.Exact, (int)FootKind.AtLeast, 1, "2 faces (faces 0, 1) are further")]
    public void The_proven_value_of_several_faces_follows_the_words(int first, int second, double proven, string expected)
    {
        Shape face = new MakeSphere(10).Shape();
        Diagnostic warning = Mesher.DeflectionWarning([new ExceededFace(0, face, 0.01, 0.013, 0.012, 0.0, true, (FootKind)first),
                                                       new ExceededFace(1, face, 0.01, 0.02, 0.011, 0.0, true, (FootKind)second)], relative: false, part: null);
        Assert.StartsWith(expected, warning.Message);
        Assert.Equal(proven, Proven(warning));
    }

    [Fact]
    public void A_point_with_no_foot_is_said_only_as_at_most()
    {
        Shape face = new MakeSphere(10).Shape();
        Diagnostic warning = Mesher.DeflectionWarning([new ExceededFace(0, face, 0.1, 10.0, 0.03, 2.55, true, FootKind.AtLeast)], relative: false, part: null);
        Assert.StartsWith("Face 0 may be further from its surface than the deflection: it couldn't be confirmed within the deflection of 0.1: its furthest point "
                          + "measured is at least 0.03 from it, 0.300 times the deflection, and a point that couldn't be footed on the surface is at most 2.55 from "
                          + "it, but the bound on the mesh is 10.", warning.Message);
        Assert.Equal(0, Proven(warning));
    }

    [Fact]
    public void Rendering_a_shape_passes_the_warning_on()
    {
        Result<RgbaImage> picture = FilletedCylinder().Render(Camera.Isometric, new RenderOptions { Width = 40, Height = 30 },
                                                              meshOptions: Relative(0.005, 0.5));
        Assert.True(picture.IsSuccess);
        Assert.Equal(MeshDiagnostics.DeflectionExceeded, Assert.Single(picture.Diagnostics).Code);
    }

    // The furthest distance from the torus over each triangle's 12 points on a grid of quarters (its corners left out)
    // and its centroid
    private static double Furthest(Torus3D torus, FaceMesh face)
    {
        Point3D o = torus.Origin;
        Direction3D z = torus.Axis.Direction;
        double Distance(double x, double y, double w)
        {
            x -= o.X; y -= o.Y; w -= o.Z;
            double h = x * z.X + y * z.Y + w * z.Z;
            double rx = x - h * z.X, ry = y - h * z.Y, rz = w - h * z.Z;
            double rho = Math.Sqrt(rx * rx + ry * ry + rz * rz) - torus.MajorRadius;
            return Math.Abs(Math.Sqrt(rho * rho + h * h) - torus.MinorRadius);
        }

        Point3D[] nodes = face.ToNodeArray();
        double worst = 0;
        const int n = 4;
        foreach (Kerf.Meshing.MeshTriangle t in face.ToTriangleArray())
        {
            Point3D a = nodes[t.A], b = nodes[t.B], c = nodes[t.C];
            for (int i = 0; i <= n; i++)
            {
                for (int j = 0; i + j <= n; j++)
                {
                    int k = n - i - j;
                    if (i < n && j < n && k < n)
                    {
                        worst = Math.Max(worst, Distance((i * a.X + j * b.X + k * c.X) / n, (i * a.Y + j * b.Y + k * c.Y) / n, (i * a.Z + j * b.Z + k * c.Z) / n));
                    }
                }
            }

            worst = Math.Max(worst, Distance((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3, (a.Z + b.Z + c.Z) / 3));
        }

        return worst;
    }
}
