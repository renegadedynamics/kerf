// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Fillets.Planar;
using Kerf.Engine.Foundation;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Measurement;

/// <summary>
/// Lane FAR: shapes placed and baked far from the origin are meshed, measured, bounded and checked as near it (decisions
/// 83011 to 83015), and the calls that dropped a face's or an edge's placement (83012). Lengths are millimetres; the parts
/// are about 30 across.
/// </summary>
public class FarFromOriginTests
{
    private static readonly Vector3D Way = new(0.62, -0.48, 0.62);

    // Turned, so that no face lies along an axis, and moved
    private static Placement At(double far) =>
        Placement.Translation(Way * far) * Placement.Rotation(Angle.FromDegrees(31), Angle.FromDegrees(17), Angle.FromDegrees(53));

    private static Shape Cylinder(double r, double h) => Solid.Cylinder(r, h).Value.Shape.AsShape();

    private static Shape Put(Shape shape, double far, bool baked) =>
        baked ? shape.Transformed(At(far).Transform, copyGeometry: true).Value.Shape : shape.Moved(At(far));

    // A cone and a torus crossing it at a slant: curves of intersection, trimmed curved faces
    private static Shape Crossed() =>
        BooleanOperations.Cut(Solid.Cone(11, 5, 22).Value.Shape.AsShape(),
            Solid.Cylinder(4, 44).Value.Shape.AsShape().Moved(Placement.Translation(2.3, 1.1, -10) * Placement.Rotation(Angle.FromDegrees(31), Angle.FromDegrees(12), Angle.FromDegrees(5)))).Value.Shape;

    // Two shapes crossing at a slant, about the origin, and what is done to them: the audit's own cases
    private static (Shape A, Shape B, Func<Shape, Shape, Shape> Do) Pair(string name)
    {
        Shape box = Solid.Box(24, 20, 16).Value.Shape.AsShape().Moved(Placement.Translation(-12, -10, -8)), rod = Cylinder(9, 24).Moved(Placement.Translation(0, 0, -12));
        Shape ball = Solid.Sphere(7).Value.Shape.AsShape().Moved(Placement.Translation(8, 3, 4));
        Shape ring = Solid.Torus(8, 3).Value.Shape.AsShape().Moved(Placement.Translation(1.7, 0.4, 1) * Placement.Rotation(Angle.FromDegrees(12), Angle.FromDegrees(7), Angle.Zero));
        Func<Shape, Shape, Shape> cut = static (a, b) => BooleanOperations.Cut(a, b).Value.Shape, common = static (a, b) => BooleanOperations.Intersect(a, b).Value.Shape;
        return name switch
        {
            "box cut ball" => (box, ball, cut),
            "box common ball" => (box, ball, common),
            "box common ring" => (box, ring, common),
            "rod common ring" => (rod, ring, common),
            "rod cut ring" => (rod, ring, cut),
            _ => (Solid.Cone(11, 5, 22).Value.Shape.AsShape(), Cylinder(4, 44).Moved(Placement.Translation(2.3, 1.1, -10) * Placement.Rotation(Angle.FromDegrees(31), Angle.FromDegrees(12), Angle.FromDegrees(5))), cut),
        };
    }

    private static Shape Part(string name) => name.Contains(' ') ? Made(Pair(name)) : name switch
    {
        "block" => Solid.Box(24, 20, 16).Value.Shape.AsShape(),
        "rod" => Cylinder(9, 24),
        "cone" => Solid.Cone(11, 5, 22).Value.Shape.AsShape(),
        "ball" => Solid.Sphere(10).Value.Shape.AsShape(),
        "ring" => Solid.Torus(11, 4).Value.Shape.AsShape(),
        _ => Crossed(),
    };

    private static Shape Made((Shape A, Shape B, Func<Shape, Shape, Shape> Do) pair) => pair.Do(pair.A, pair.B);

    public static TheoryData<string, double> PartsAndDistances()
    {
        var data = new TheoryData<string, double>();
        foreach (string part in new[] { "block", "rod", "cone", "ball", "ring", "crossed", "box cut ball", "box common ball", "box common ring" })
        {
            foreach (double far in new[] { 1e3, 1e6, 1e8 })
            {
                data.Add(part, far);
            }
        }

        return data;
    }

    private static double MeshVolume(ShapeMesh mesh, Vector3D shift)
    {
        Point3D[] p = mesh.ToPointArray();
        Vector3D Of(int i) => new(p[i].X - shift.X, p[i].Y - shift.Y, p[i].Z - shift.Z);
        return mesh.ToPointTriangleArray().Sum(t => Of(t.A).Dot(Of(t.B).Cross(Of(t.C))) / 6);
    }

    [Theory]
    [InlineData("box cut ball", 3e5)]
    [InlineData("box cut ball", 1e6)]
    [InlineData("box common ring", 3e5)]
    [InlineData("rod cut ring", 1e6)]
    [InlineData("cone cut rod", 1e3)]
    [InlineData("cone cut rod", 1e8)]
    public void A_placed_booleans_result_is_meshed(string name, double far)
    {
        // The tools placed, so the result's faces keep their own frames, and its edges are split against them. From about
        // 100 m the guard on the split took curved faces for torn (mesh.faces-refused)
        var pair = Pair(name);
        var options = new MeshOptions { LinearDeflection = 0.03, AngularDeflection = Angle.FromRadians(0.2) };
        Result<ShapeMesh> drawn = Made(pair).Mesh(options);
        double near = MeshVolume(drawn.Value, default);
        Result<ShapeMesh> mesh = pair.Do(pair.A.Moved(At(far)), pair.B.Moved(At(far))).Mesh(options);
        Assert.True(mesh.IsSuccess, mesh.Error?.Message);
        Assert.Equal(drawn.Diagnostics.Select(static d => d.Code), mesh.Diagnostics.Select(static d => d.Code));
        Assert.Equal(1, MeshVolume(mesh.Value, Way * far) / near, 1e-3);
    }

    [Theory]
    [MemberData(nameof(PartsAndDistances))]
    public void Moments_are_the_origins(string part, double far)
    {
        Shape shape = Part(part);
        foreach (bool baked in new[] { false, true })
        {
            Shape there = Put(shape, far, baked);
            foreach (Dimension dimension in new[] { Dimension.Length, Dimension.Area, Dimension.Volume })
            {
                Near(shape.Measure(dimension).Value, there.Measure(dimension).Value, far, $"{dimension}, baked {baked}");
                if (baked)
                {
                    // Baked far off and brought near by a placement: the placement's origin is as far from the part as before
                    Near(shape.Measure(dimension).Value, there.Moved(Placement.Translation(Way * -far)).Measure(dimension).Value, far, $"{dimension}, brought back");
                }
            }
        }

        static void Near(MassProperties near, MassProperties there, double far, string what)
        {
            double scale = Math.Max(near.PrincipalMoments.I1, Math.Max(near.PrincipalMoments.I2, near.PrincipalMoments.I3));
            double[] a = [near.PrincipalMoments.I1, near.PrincipalMoments.I2, near.PrincipalMoments.I3], b = [there.PrincipalMoments.I1, there.PrincipalMoments.I2, there.PrincipalMoments.I3];
            Array.Sort(a);
            Array.Sort(b);
            // The coordinates are known to about 1e-16 of the distance, on a part of 10: 1e-8 at 100 km, and the integration to 1e-9
            double allowed = Math.Max(2e-9, 4 * 2.2e-16 * far / 10);
            for (int i = 0; i < 3; i++)
            {
                Assert.True(Math.Abs(a[i] - b[i]) <= allowed * scale, $"{what}: moment {i} {b[i]:R}, not {a[i]:R}");
            }
        }
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(1e8)]
    public void A_mesh_and_a_solids_moments_are_the_origins(double far)
    {
        // Each mesh's sums are about its own middle; the parts' were added about the world's origin
        Shape alone = Cylinder(9, 24).Mesh(new MeshOptions { LinearDeflection = 0.1 }).Value.ToTriangleMesh()!.ToFace().AsShape();
        Shape mesh = Compound.Create([alone, Solid.Box(24, 20, 16).Value.Shape.AsShape().Moved(Placement.Translation(40, 0, 0))]).AsShape();
        MassProperties near = mesh.Measure(Dimension.Volume).Value, there = mesh.Moved(At(far)).Measure(Dimension.Volume).Value;
        double[] a = [near.PrincipalMoments.I1, near.PrincipalMoments.I2, near.PrincipalMoments.I3], b = [there.PrincipalMoments.I1, there.PrincipalMoments.I2, there.PrincipalMoments.I3];
        Array.Sort(a);
        Array.Sort(b);
        for (int i = 0; i < 3; i++)
        {
            Assert.Equal(1, b[i] / a[i], 1e-7);
        }
    }

    [Fact]
    public void An_open_shells_volume_is_as_it_was()
    {
        // It bounds nothing, so its figure depends on the point it's taken about, which hasn't moved
        Shape box = Solid.Box(24, 20, 16).Value.Shape.AsShape();
        Shape open = Compound.Create(box.AllFaces().Take(5).Select(static f => f.AsShape())).AsShape();
        Assert.Equal(open.IntegrateVolume().Value, open.Measure(Dimension.Volume).Value.Mass, 1e-9);
        Assert.Equal(open.IntegrateVolume().Value, open.Moved(At(1e6)).IntegrateVolume().Value, 1e-5);
    }

    [Theory]
    [MemberData(nameof(PartsAndDistances))]
    public void Bounds_hold_the_shape_and_are_the_origins_size(string part, double far)
    {
        Shape shape = Part(part);
        foreach (bool baked in new[] { false, true })
        {
            BoundingBox near = Put(shape, 0, baked).Bounds().Value;
            Shape there = Put(shape, far, baked);
            BoundingBox box = there.Bounds().Value;
            // The search for a curved face's extreme stops within about 1e-4; the boxes were 0.1 to 2.5 too large
            double allowed = 1e-3;
            Assert.True((box.Minimum - (near.Minimum + Way * far)).Magnitude < allowed, $"baked {baked}: minimum {(box.Minimum - (near.Minimum + Way * far)).Magnitude:G3} off");
            Assert.True((box.Maximum - (near.Maximum + Way * far)).Magnitude < allowed, $"baked {baked}: maximum {(box.Maximum - (near.Maximum + Way * far)).Magnitude:G3} off");
            Assert.Equal(box, there.CheckedBounds().Box);
            // Never smaller than the shape: its faces' own points, where it is
            foreach (Face face in there.AllFaces())
            {
                Surface surface = Tool.Surface(face)!;
                BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
                foreach (Kerf.Topology.Vertex vertex in face.AsShape().SubShapes<Kerf.Topology.Vertex>())
                {
                    Assert.True(box.Contains(Tool.Pnt(vertex)), $"baked {baked}: a vertex is outside");
                }

                if (part == "crossed" || part.Contains(' ') || surface is PlaneSurface)
                {
                    continue; // trimmed: a point of the surface may be off the part
                }

                for (int i = 0; i <= 40; i++)
                {
                    for (int j = 0; j <= 40; j++)
                    {
                        Assert.True(box.Contains(surface.Value(u0 + (u1 - u0) * i / 40, v0 + (v1 - v0) * j / 40)), $"baked {baked}: a point is outside");
                    }
                }
            }
        }
    }

    [Theory]
    [InlineData(1e4, false)]
    [InlineData(1e4, true)]
    [InlineData(1e6, false)]
    [InlineData(1e6, true)]
    public void A_far_box_is_known_as_it_was(double far, bool baked)
    {
        // A cone's tip offset: its box is measured from a mesh, to 0.000448, and says so wherever it is
        ShapeBox near = Put(MeasuredBoxTests.ApexOnItsEdge().AsShape(), 0, baked).CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Measured, near.Kind);
        Shape there = Put(MeasuredBoxTests.ApexOnItsEdge().AsShape(), far, baked);
        ShapeBox box = there.CheckedBounds(optimal: true);
        Assert.Equal(ShapeBoxKind.Measured, box.Kind);
        Assert.Equal(near.Tolerance, box.Tolerance, 0.01 * near.Tolerance);
        Assert.Equal(MeasurementDiagnostics.BoxMeasured, box.Reason!.Code);
        Assert.Single(there.Bounds().Diagnostics, static d => d.Code == MeasurementDiagnostics.BoxMeasured);
        Assert.True((box.Box.Size - near.Box.Size).Magnitude < 1e-7);
        // The loose box is known, near and far
        Assert.Equal(ShapeBoxKind.Known, there.CheckedBounds(optimal: false).Kind);
    }

    [Theory]
    [InlineData(1e4)]
    [InlineData(1e5)]
    [InlineData(1e6)]
    [InlineData(1e7)]
    public void Bounds_are_never_short_by_the_last_digit(double far)
    {
        // Placed within placed within placed, each rounding: they were short by 1 unit in the last place
        Placement At(double f, bool turned) => Placement.Translation(new Vector3D(0.62, -0.48, 0.62) * f)
            * (turned ? Placement.Rotation(Angle.FromDegrees(31), Angle.FromDegrees(17), Angle.FromDegrees(53)) : new Placement());
        Shape block = Solid.Box(24, 20, 16).Value.Shape.AsShape(), rod = Solid.Cylinder(9, 24).Value.Shape.AsShape();
        foreach (Shape part in new[] { block, rod })
        {
            Shape two = Compound.Create([part.Moved(At(far, true)), part.Moved(At(far, true)).Moved(Placement.Translation(60, 0, 0))]).AsShape();
            Shape deep = Compound.Create([part.Moved(At(far, true)), part.Reversed().Moved(At(far, false)).Moved(Placement.Translation(80, 0, 0))]).AsShape()
                .Moved(Placement.Translation(5, 6, 7) * Placement.Rotation(Angle.FromDegrees(5), Angle.FromDegrees(6), Angle.FromDegrees(7)));
            foreach (Shape shape in new[] { part.Moved(At(far, true)), two, deep })
            {
                BoundingBox box = shape.Bounds().Value;
                // The mesh's points are on the edges and faces where they are, the corners among them
                ReadOnlySpan<double> points = shape.Mesh().Value.ToTriangleMesh()!.PointPositions.Span;
                for (int i = 0; i < points.Length; i += 3)
                {
                    var point = new Point3D(points[i], points[i + 1], points[i + 2]);
                    Assert.True(Holds(box, point), $"{point} is outside {box}");
                }

                foreach (Face face in shape.AllFaces())
                {
                    Surface surface = Tool.Surface(face)!;
                    var inside = new Kerf.Engine.Topology.Adaptors.FClass2d(face, 1e-9);
                    BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
                    for (int i = 0; i <= 24; i++)
                    {
                        for (int j = 0; j <= 24; j++)
                        {
                            var uv = new Point2D(u0 + (u1 - u0) * i / 24, v0 + (v1 - v0) * j / 24);
                            Assert.True(inside.Perform(uv) != Containment.In || Holds(box, surface.Value(uv.X, uv.Y)), $"{surface.Value(uv.X, uv.Y)} is outside {box}");
                        }
                    }
                }
            }
        }

        static bool Holds(in BoundingBox b, in Point3D p) =>
            p.X >= b.Minimum.X && p.Y >= b.Minimum.Y && p.Z >= b.Minimum.Z && p.X <= b.Maximum.X && p.Y <= b.Maximum.Y && p.Z <= b.Maximum.Z;
    }

    [Fact]
    public void Bounds_near_the_origin_are_worked_out_in_place()
    {
        // To the bit: the frame is taken only past LocalFrame.FarFactor times the size
        Shape shape = Crossed().Moved(At(500));
        ShapeBox box = ShapeBoxes.Compute(shape, optimal: true, useTriangulation: false);
        Assert.Equal(shape.BoundsOrThrow(), box.Box);
    }

    [Theory]
    [InlineData(1e3)]
    [InlineData(1e6)]
    [InlineData(1e8)]
    public void A_placed_valid_shape_is_valid(double far)
    {
        // A 1 mm part: from 100 m the check's own rounding took it for wrong
        var small = Transform3D.Scale(Point3D.Origin, 1.0 / 30);
        foreach (string part in new[] { "block", "rod", "cone", "ball", "ring", "crossed", "rod common ring", "rod cut ring", "box common ball" })
        {
            Assert.True(Part(part).Moved(At(far)).Validate().IsValid, part);
            Shape shape = Part(part).Transformed(small, copyGeometry: true).Value.Shape;
            Assert.True(shape.Validate().IsValid, part);
            ValidationReport there = shape.Moved(At(far)).Validate();
            Assert.True(there.IsValid, $"{part}: {string.Join(", ", there.Problems.Select(static p => p.Message).Distinct())}");
            Assert.Null(Validity.Problem(shape.Moved(At(far)), part));
        }
    }

    [Theory]
    [InlineData(1e6)]
    [InlineData(1e7)]
    [InlineData(1e8)]
    public void A_sound_booleans_result_is_valid_wherever_it_is_placed(double far)
    {
        // Drawn turned near the origin, then only moved: 38 of 576 such results were called wrong from 1 km, by the check's
        // own rounding (check.invalid-same-parameter-flag). Every one of these four turns failed at one of the distances
        (Shape rod, Shape ring, _) = Pair("rod cut ring");
        for (int k = 0; k < 4; k++)
        {
            Transform3D turn = Placement.Rotation(Angle.FromDegrees(31 * k), Angle.FromDegrees(17 * k), Angle.FromDegrees(53 * k)).Transform;
            Shape drawn = BooleanOperations.Fuse(rod.Transformed(turn, copyGeometry: true).Value.Shape, ring.Transformed(turn, copyGeometry: true).Value.Shape).Value.Shape;
            Assert.True(drawn.Validate().IsValid);
            foreach (Placement at in new[] { Placement.Translation(Way * far), At(far) })
            {
                ValidationReport there = drawn.Moved(at).Validate();
                Assert.True(there.IsValid, $"turn {k}: {string.Join(", ", there.Problems.Select(static p => p.Code).Distinct())}");
            }
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e8)]
    public void A_placed_wrong_shapes_problems_name_its_own_sub_shapes(double far)
    {
        // A box without a face, held as a closed solid: found wherever it is, and by the sub-shapes of the shape asked
        Shape box = Solid.Box(24, 20, 16).Value.Shape.AsShape();
        var builder = new BrepBuilder();
        Shell shell = new();
        builder.MakeShell(ref shell);
        foreach (Face face in box.AllFaces().Take(5))
        {
            builder.Add(shell, face);
        }

        shell.Closed(true);
        Solid solid = new();
        builder.MakeSolid(ref solid);
        builder.Add(solid, shell);
        Shape there = solid.AsShape().Moved(At(far));
        ValidationReport report = there.Validate();
        Assert.False(report.IsValid);
        Assert.NotEmpty(report.Problems);
        var own = new HashSet<Shape>(LocalFrame.SubShapes(there), ShapeHasher.Instance);
        Assert.All(report.Problems, p => Assert.Contains(p.Shape, own));
        Assert.All(report.Problems.Where(static p => !p.Context.IsDefault), p => Assert.Contains(p.Context, own));
    }

    // Decision 83012: the calls that dropped a placement

    private static Face Square()
    {
        var polygon = new MakePolygon();
        foreach (Point3D p in new[] { new Point3D(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0) })
        {
            polygon.Add(p);
        }

        polygon.Close();
        return new MakeFace(polygon.Wire(), true).Face();
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_placed_faces_fillet_or_chamfer_is_taken_off_it(bool chamfer)
    {
        // Between two others, so that the corner's edges are made again, not the square's put back: they were made from the
        // edges' curves in their own frames and the vertices in the world's, and placed again
        Shape placed = Square().AsShape().Moved(At(100));
        Face face = ShapeCasts.Face(placed);
        // Each corner once: the wire's edges each have their own
        var corners = new HashSet<Shape>(placed.SubShapes<Kerf.Topology.Vertex>().Select(static v => v.AsShape()), ShapeHasher.Instance).Select(static v => ShapeCasts.Vertex(v)).ToList();
        var maker = new MakeFillet2D(face);
        maker.AddFillet(corners[0], 2);
        Assert.Equal(ConstructionError.IsDone, maker.Status());
        maker.AddFillet(corners[2], 2);
        Assert.Equal(ConstructionError.IsDone, maker.Status());
        Edge taken;
        if (chamfer)
        {
            var at = placed.SubShapes<Kerf.Topology.Edge>().Where(e => e.AsShape().SubShapes<Kerf.Topology.Vertex>().Any(v => v.AsShape().IsSame(corners[1]))).ToList();
            taken = maker.AddChamfer(at[0], at[1], 1.5, 1.5);
        }
        else
        {
            taken = maker.AddFillet(corners[1], 1.5);
        }

        Assert.Equal(ConstructionError.IsDone, maker.Status());
        maker.Build();
        _ = chamfer ? maker.RemoveChamfer(taken) : maker.RemoveFillet(taken);
        maker.Build();
        Shape result = maker.Shape();
        Assert.Equal(100 - 2 * 4 * (1 - Math.PI / 4), result.IntegrateArea().Value, 1e-9);
        Assert.True(result.Validate().IsValid);
    }

    [Fact]
    public void A_finished_face_that_was_moved_has_its_fillet_taken_off()
    {
        // The filleted face moved as a whole, so that every edge has the placement
        Face square = Square();
        var corners = new HashSet<Shape>(square.AsShape().SubShapes<Kerf.Topology.Vertex>().Select(static v => v.AsShape()), ShapeHasher.Instance).Select(static v => ShapeCasts.Vertex(v)).ToList();
        var maker = new MakeFillet2D(square);
        foreach (int k in new[] { 0, 2, 1 })
        {
            maker.AddFillet(corners[k], k == 1 ? 1.5 : 2);
            Assert.Equal(ConstructionError.IsDone, maker.Status());
        }

        maker.Build();
        var builder = new PlanarBuilder();
        builder.Init(ShapeCasts.Face(square.AsShape().Moved(At(100))), ShapeCasts.Face(maker.Shape().Moved(At(100))));
        Assert.Equal(3, builder.FilletCount);
        Edge between = builder.FilletEdges().Select(static e => ShapeCasts.Edge(e)).Single(static e => Math.Abs(e.AsShape().IntegrateLength().Value - 1.5 * Math.PI / 2) < 1e-9);
        builder.RemoveFillet(between);
        Shape result = builder.Result().AsShape();
        Assert.Equal(100 - 2 * 4 * (1 - Math.PI / 4), result.IntegrateArea().Value, 1e-9);
        Assert.True(result.Validate().IsValid);
    }
}
