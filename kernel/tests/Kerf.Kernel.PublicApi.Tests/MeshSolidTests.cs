// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Swarf's request 38 (decisions 3801 to 3805): a closed mesh measured in closed form, and made a solid of flat faces
/// that Kerf's own Booleans cut and join; every mesh that doesn't bound a solid refused with its code, and what can be
/// turned round turned and said.
/// </summary>
public class MeshSolidTests(Xunit.Abstractions.ITestOutputHelper output)
{
    // ---- meshes ----

    /// <summary>A box's 8 corners and 12 triangles, wound anticlockwise seen from outside.</summary>
    internal static (double[] Points, int[] Corners) Box(double lx, double ly, double lz, double x = 0, double y = 0, double z = 0)
    {
        double[] p =
        [
            x, y, z, x + lx, y, z, x + lx, y + ly, z, x, y + ly, z,
            x, y, z + lz, x + lx, y, z + lz, x + lx, y + ly, z + lz, x, y + ly, z + lz,
        ];
        int[] c =
        [
            0, 2, 1, 0, 3, 2, // bottom, facing −z
            4, 5, 6, 4, 6, 7, // top
            0, 1, 5, 0, 5, 4, // front, −y
            1, 2, 6, 1, 6, 5, // right, +x
            2, 3, 7, 2, 7, 6, // back, +y
            3, 0, 4, 3, 4, 7, // left, −x
        ];
        return (p, c);
    }

    // A matrix's entry, from 1, row by row
    private static double At(Matrix3x3 m, int i, int j)
    {
        Span<double> values = stackalloc double[9];
        m.CopyTo(values);
        return values[3 * (i - 1) + j - 1];
    }

    private static double ValueOf(Diagnostic d, string name) => d.TryGetValue(name, out double value) ? value : double.NaN;

    private static TriangleMesh Mesh((double[] Points, int[] Corners) m) => new(m.Points, m.Corners);

    /// <summary>Two meshes as one, the second's points after the first's.</summary>
    internal static (double[] Points, int[] Corners) Join((double[] Points, int[] Corners) a, (double[] Points, int[] Corners) b) =>
        ([.. a.Points, .. b.Points], [.. a.Corners, .. b.Corners.Select(c => c + a.Points.Length / 3)]);

    private static (double[] Points, int[] Corners) Reversed((double[] Points, int[] Corners) m)
    {
        int[] c = (int[])m.Corners.Clone();
        for (int t = 0; t < c.Length; t += 3)
        {
            (c[t + 1], c[t + 2]) = (c[t + 2], c[t + 1]);
        }

        return (m.Points, c);
    }

    /// <summary>A UV sphere of radius <paramref name="r"/>: poles and rings, every quad split in two.</summary>
    internal static (double[] Points, int[] Corners) Sphere(double r, int rings, int segments)
    {
        var p = new List<double> { 0, 0, r };
        for (int i = 1; i < rings; i++)
        {
            double th = Math.PI * i / rings;
            for (int j = 0; j < segments; j++)
            {
                double ph = 2 * Math.PI * j / segments;
                p.AddRange([r * Math.Sin(th) * Math.Cos(ph), r * Math.Sin(th) * Math.Sin(ph), r * Math.Cos(th)]);
            }
        }

        p.AddRange([0, 0, -r]);
        int bottom = p.Count / 3 - 1;
        int Ring(int ring, int j) => 1 + (ring - 1) * segments + ((j % segments) + segments) % segments;
        var c = new List<int>();
        for (int j = 0; j < segments; j++)
        {
            c.AddRange([0, Ring(1, j), Ring(1, j + 1)]);
        }

        for (int i = 1; i < rings - 1; i++)
        {
            for (int j = 0; j < segments; j++)
            {
                c.AddRange([Ring(i, j), Ring(i + 1, j), Ring(i + 1, j + 1), Ring(i, j), Ring(i + 1, j + 1), Ring(i, j + 1)]);
            }
        }

        for (int j = 0; j < segments; j++)
        {
            c.AddRange([bottom, Ring(rings - 1, j + 1), Ring(rings - 1, j)]);
        }

        return ([.. p], [.. c]);
    }

    private static Shape SolidOf((double[] Points, int[] Corners) m, MeshSolidOptions? options = null)
    {
        Result<Shape> made = Mesh(m).ToSolid(options);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics.Select(d => d.Code + ": " + d.Message)));
        Assert.True(made.Value.Validate().IsValid);
        return made.Value;
    }

    private static Diagnostic Fails((double[] Points, int[] Corners) m, DiagnosticCode code)
    {
        Result<Shape> made = Mesh(m).ToSolid();
        Assert.False(made.IsSuccess);
        Diagnostic d = Assert.Single(made.Diagnostics, x => x.Code == code);
        Assert.True(d.IsError);
        // A volume of the same mesh is refused for the same reason: none is made up
        Result<MassProperties> volume = Mesh(m).Measure(Dimension.Volume);
        Assert.False(volume.IsSuccess);
        Assert.Contains(volume.Diagnostics, x => x.Code == code);
        return d;
    }

    // ---- request 38's example, and measuring ----

    [Fact]
    public void Request_38s_box_of_12_triangles_encloses_6000_and_is_a_solid_of_6_faces()
    {
        TriangleMesh box = Mesh(Box(10, 20, 30));
        MassProperties volume = box.Measure(Dimension.Volume).Value;
        Assert.Equal(6000, volume.Mass, 12);
        Assert.Equal(new Point3D(5, 10, 15), volume.CentreOfMass);
        Assert.InRange(volume.Error!.Value, 0, 1e-9);
        // A box's inertia about its centre: V (b² + c²) / 12 on the diagonal, nothing off it
        Assert.Equal(6000 * (400 + 900) / 12.0, At(volume.Inertia, 1, 1), 7);
        Assert.Equal(6000 * (100 + 900) / 12.0, At(volume.Inertia, 2, 2), 7);
        Assert.Equal(6000 * (100 + 400) / 12.0, At(volume.Inertia, 3, 3), 7);
        Assert.Equal(0, At(volume.Inertia, 1, 2), 7);
        Assert.Equal(2 * (200 + 600 + 300), box.Area, 12);
        Assert.Equal(new BoundingBox(new Point3D(0, 0, 0), new Point3D(10, 20, 30)), box.Bounds);

        Shape solid = SolidOf(Box(10, 20, 30));
        Assert.Equal(ShapeType.Solid, solid.Type);
        Assert.Equal(6, solid.AllFaces().Length);
        Assert.Equal(12, solid.AllEdges().Length);
        Assert.Equal(8, solid.AllVertices().Length);
        Assert.Equal(6000, solid.IntegrateVolume(), 9);
    }

    [Fact]
    public void A_tetrahedrons_measures_are_its_exact_ones_and_the_same_as_its_solids()
    {
        TriangleMesh tetrahedron = new([0, 0, 0, 10, 0, 0, 0, 10, 0, 0, 0, 10], [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3]);
        MassProperties mesh = tetrahedron.Measure(Dimension.Volume).Value;
        Assert.Equal(1000 / 6.0, mesh.Mass, 12);
        Assert.Equal(2.5, mesh.CentreOfMass.X, 12);
        Shape solid = tetrahedron.ToSolid().Value;
        MassProperties integrated = solid.MassProperties(Dimension.Volume);
        for (int i = 1; i <= 3; i++)
        {
            for (int j = 1; j <= 3; j++)
            {
                Assert.Equal(At(integrated.Inertia, i, j), At(mesh.Inertia, i, j), 8);
            }
        }

        // Its area too: three right triangles of 50 and an equilateral one of side 10√2
        Assert.Equal(150 + Math.Sqrt(3) / 4 * 200, tetrahedron.Area, 11);
        MassProperties area = tetrahedron.Measure(Dimension.Area).Value;
        Assert.Equal(solid.MassProperties(Dimension.Area).CentreOfMass.Y, area.CentreOfMass.Y, 9);
    }

    [Theory]
    [InlineData(8, 16)]
    [InlineData(40, 80)]
    public void A_spheres_mesh_is_within_its_own_chord_error_of_the_sphere(int rings, int segments)
    {
        const double r = 20;
        var sphere = Sphere(r, rings, segments);
        TriangleMesh mesh = Mesh(sphere);
        double volume = mesh.Measure(Dimension.Volume).Value.Mass;
        // The triangles are inside the sphere, the furthest a triangle's plane is from it its sagitta
        double sagitta = 0;
        for (int t = 0; t < sphere.Corners.Length; t += 3)
        {
            Point3D a = mesh.GetPoint(sphere.Corners[t]), b = mesh.GetPoint(sphere.Corners[t + 1]), c = mesh.GetPoint(sphere.Corners[t + 2]);
            Vector3D n = new Vector3D(a, b).Crossed(new Vector3D(a, c)).Normalized();
            sagitta = Math.Max(sagitta, r - Math.Abs(n.Dot(new Vector3D(a.X, a.Y, a.Z))));
        }

        double exact = 4 / 3.0 * Math.PI * r * r * r;
        output.WriteLine($"{rings}x{segments}: {volume} against {exact}, sagitta {sagitta}");
        Assert.InRange(exact - volume, 0, 4 * Math.PI * r * r * sagitta);
        // And the solid's volume is the mesh's, to its merged faces' slack (here only the quads, flat to rounding)
        Assert.Equal(volume, SolidOf(sphere).IntegrateVolume(), 6);
    }

    [Fact]
    public void A_part_far_from_the_origin_is_measured_as_exactly_as_one_at_it()
    {
        MassProperties near = Mesh(Box(10, 20, 30)).Measure(Dimension.Volume).Value;
        MassProperties far = Mesh(Box(10, 20, 30, 1e5, -2e5, 3e5)).Measure(Dimension.Volume).Value;
        Assert.Equal(near.Mass, far.Mass, 9);
        Assert.Equal(1e5 + 5, far.CentreOfMass.X, 9);
        Assert.Equal(At(near.Inertia, 1, 1), At(far.Inertia, 1, 1), 4);
    }

    [Fact]
    public void A_mesh_in_inches_scaled_to_millimetres_measures_25_4_cubed_times_as_much()
    {
        var inches = Box(1, 2, 3);
        var mm = (inches.Points.Select(x => x * 25.4).ToArray(), inches.Corners);
        Assert.Equal(6 * Math.Pow(25.4, 3), Mesh(mm).Measure(Dimension.Volume).Value.Mass, 8);
        // The planar tolerance follows the size: four single-precision units of the largest coordinate
        Assert.Equal(Math.ScaleB(3 * 25.4, -22), Mesh(mm).PlanarTolerance, 15);
        Assert.Equal(1e-7, Mesh(Box(0.1, 0.1, 0.1)).PlanarTolerance);
        // By its size, wherever it sits: the same part at 1e5 merges as it does at the origin
        Assert.Equal(Mesh(Box(10, 20, 30)).PlanarTolerance, Mesh(Box(10, 20, 30, 1e5, 0, 0)).PlanarTolerance);
        Assert.Equal(Math.ScaleB(30, -22), Mesh(Box(10, 20, 30, 1e5, 0, 0)).PlanarTolerance);
        Assert.Equal(6 * Math.Pow(25.4, 3), SolidOf(mm).IntegrateVolume(), 7);
    }

    [Fact]
    public void An_open_mesh_has_an_area_but_no_volume()
    {
        var box = Box(10, 20, 30);
        var open = (box.Points, box.Corners[3..]);
        Diagnostic d = Fails(open, MeshDiagnostics.Open);
        Assert.Equal(3.0, ValueOf(d, "count"));
        output.WriteLine(d.Message);
        Assert.Equal(2 * (200 + 600 + 300) - 100, Mesh(open).Area, 12);
        Assert.Equal(2 * (200 + 600 + 300) - 100, Mesh(open).Measure(Dimension.Area).Value.Mass, 12);
    }

    // ---- what is refused ----

    [Fact]
    public void A_triangle_three_times_on_an_edge_is_refused()
    {
        var box = Box(10, 20, 30);
        Diagnostic d = Fails((box.Points, [.. box.Corners, 0, 2, 1]), MeshDiagnostics.NonManifold);
        output.WriteLine(d.Message);
    }

    [Fact]
    public void Two_boxes_meeting_at_a_corner_or_an_edge_are_refused()
    {
        // At a corner: one point, two fans
        var corner = Join(Box(1, 1, 1), Box(1, 1, 1, 1, 1, 1));
        output.WriteLine(Fails(corner, MeshDiagnostics.NonManifold).Message);
        // Along an edge: four triangles on it
        var edge = Join(Box(1, 1, 1), Box(1, 1, 1, 1, 1, 0));
        output.WriteLine(Fails(edge, MeshDiagnostics.NonManifold).Message);
    }

    [Fact]
    public void Points_at_one_place_are_one_point_and_points_a_hair_apart_are_not()
    {
        // The second box's corners repeated as new points at the same numbers (and −0 for 0): one place each
        var box = Box(10, 20, 30);
        double[] doubled = [.. box.Points, .. box.Points.Select(x => x == 0 ? -0.0 : x)];
        int[] corners = [.. box.Corners[..6], .. box.Corners[6..].Select(c => c + 8)];
        Assert.Equal(6000, Mesh((doubled, corners)).Measure(Dimension.Volume).Value.Mass, 9);
        // One corner a hair away: two points, and the mesh open there
        double[] apart = (double[])doubled.Clone();
        apart[3 * 8] += 1e-12;
        Fails((apart, corners), MeshDiagnostics.Open);
    }

    [Fact]
    public void A_triangle_of_no_area_is_refused()
    {
        // A box's front-bottom edge split at its middle on one side only, the gap closed by a triangle of no area
        var box = Box(10, 20, 30);
        double[] p = [.. box.Points, 5, 0, 0];
        // The bottom's triangle 0, 2, 1 uses edge 1→0 ... replace the front's 0, 1, 5 by 0, 8, 5 and 8, 1, 5
        var c = box.Corners.ToList();
        int front = 12;
        c.RemoveRange(front, 3);
        c.InsertRange(front, [0, 8, 5, 8, 1, 5]);
        c.AddRange([0, 1, 8]);
        Diagnostic d = Fails((p, [.. c]), MeshDiagnostics.Degenerate);
        output.WriteLine(d.Message);
    }

    [Fact]
    public void Crossing_and_touching_pieces_are_refused()
    {
        // Overlapping
        output.WriteLine(Fails(Join(Box(10, 10, 10), Box(10, 10, 10, 5, 5, 5)), MeshDiagnostics.SelfIntersecting).Message);
        // Face to face, touching only
        Fails(Join(Box(10, 10, 10), Box(10, 10, 10, 10, 2, 2)), MeshDiagnostics.SelfIntersecting);
        // A corner of one exactly on a face of the other
        var tip = (new double[] { 20, 5, 5, 25, 0, 0, 25, 10, 0, 25, 5, 10 }, new[] { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 });
        var shifted = (tip.Item1.Select((x, i) => i % 3 == 0 ? x - 10 : x).ToArray(), tip.Item2);
        Fails(Join(Box(10, 10, 10), shifted), MeshDiagnostics.SelfIntersecting);
        // The same a hair off the face: apart, two solids
        var hair = (shifted.Item1.Select((x, i) => i == 0 ? x + 1e-12 : x).ToArray(), shifted.Item2);
        Shape two = SolidOf(Join(Box(10, 10, 10), hair));
        Assert.Equal(2, two.AllSolids().Length);
    }

    [Fact]
    public void A_fold_is_refused()
    {
        // A tetrahedron with one corner pushed through the opposite face's plane folds two triangles onto each other
        var folded = (new double[] { 0, 0, 0, 10, 0, 0, 0, 10, 0, 2, 2, 0 }, new[] { 0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3 });
        Result<Shape> made = Mesh(folded).ToSolid();
        Assert.False(made.IsSuccess);
        output.WriteLine(string.Join("; ", made.Diagnostics.Select(d => d.Code + ": " + d.Message)));
    }

    [Fact]
    public void A_solid_too_large_for_the_memory_limit_is_refused_saying_so()
    {
        Result<Shape> made = Mesh(Sphere(20, 8, 16)).ToSolid(new MeshSolidOptions { MemoryLimit = 10_000 });
        Diagnostic d = Assert.Single(made.Diagnostics);
        Assert.Equal(MeshDiagnostics.LimitExceeded, d.Code);
        output.WriteLine(d.Message);
    }

    // ---- what is turned round, and said ----

    [Fact]
    public void A_triangle_wound_against_its_neighbours_is_turned_round_with_a_warning()
    {
        var box = Box(10, 20, 30);
        var c = (int[])box.Corners.Clone();
        (c[7], c[8]) = (c[8], c[7]);
        Result<MassProperties> volume = Mesh((box.Points, c)).Measure(Dimension.Volume);
        Assert.Equal(6000, volume.Value.Mass, 9);
        Diagnostic d = Assert.Single(volume.Diagnostics);
        Assert.Equal(MeshDiagnostics.Flipped, d.Code);
        Assert.False(d.IsError);
        Assert.Equal(1.0, ValueOf(d, "count"));
        Assert.Equal(3.0, ValueOf(d, "triangle"));
        Result<Shape> solid = Mesh((box.Points, c)).ToSolid();
        Assert.Equal(MeshDiagnostics.Flipped, Assert.Single(solid.Diagnostics).Code);
        Assert.Equal(6000, solid.Value.IntegrateVolume(), 9);
    }

    [Fact]
    public void An_inside_out_mesh_is_turned_round_with_a_warning()
    {
        Result<MassProperties> volume = Mesh(Reversed(Box(10, 20, 30))).Measure(Dimension.Volume);
        Assert.Equal(6000, volume.Value.Mass, 9);
        Assert.Equal(MeshDiagnostics.InsideOut, Assert.Single(volume.Diagnostics).Code);
    }

    [Fact]
    public void A_mobius_band_closed_up_can_t_face_one_way_and_is_refused()
    {
        // A strip of four quads whose ends join with a half twist: closed along its length, open at its sides, and with
        // one side; the open edges are refused too, but the twist is said
        double[] p = [0, 0, 0, 0, 0, 1, 1, 0, 0, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 0, 0, 1, 1];
        int[] c = [0, 2, 1, 1, 2, 3, 2, 4, 3, 3, 4, 5, 4, 6, 5, 5, 6, 7, 6, 1, 7, 7, 1, 0];
        Result<Shape> made = Mesh((p, c)).ToSolid();
        Assert.Contains(made.Diagnostics, d => d.Code == MeshDiagnostics.NonOrientable);
    }

    // ---- pieces ----

    [Fact]
    public void A_box_with_a_cavity_is_one_solid_of_two_shells()
    {
        var hollow = Join(Box(10, 10, 10), Reversed(Box(4, 4, 4, 3, 3, 3)));
        Assert.Equal(1000 - 64, Mesh(hollow).Measure(Dimension.Volume).Value.Mass, 9);
        Shape solid = SolidOf(hollow);
        Assert.Equal(ShapeType.Solid, solid.Type);
        Assert.Equal(2, solid.AllShells().Length);
        Assert.Equal(1000 - 64, solid.IntegrateVolume(), 9);
        // A box inside a box, both facing out: a cavity or a second solid? The triangles don't say, so it is refused
        Diagnostic nestedOut = Fails(Join(Box(10, 10, 10), Box(4, 4, 4, 3, 3, 3)), MeshDiagnostics.Nested);
        Assert.Equal(13.0, ValueOf(nestedOut, "triangle"));
        Assert.Equal(1.0, ValueOf(nestedOut, "other"));
        output.WriteLine(nestedOut.Message);
        // The whole of it inside out (outer facing in, cavity facing out) is turned round as a whole, and said
        Result<MassProperties> reversed = Mesh(Reversed(hollow)).Measure(Dimension.Volume);
        Assert.Equal(1000 - 64, reversed.Value.Mass, 9);
        Assert.Equal(MeshDiagnostics.InsideOut, Assert.Single(reversed.Diagnostics).Code);
        // A solid inside the cavity is a solid of its own
        Shape nested = SolidOf(Join(hollow, Box(2, 2, 2, 4, 4, 4)));
        Assert.Equal(2, nested.AllSolids().Length);
        Assert.Equal(1000 - 64 + 8, nested.IntegrateVolume(), 9);
    }

    // ---- merging flat triangles, and the tolerance ----

    [Fact]
    public void A_box_whose_faces_are_grids_of_triangles_is_still_6_faces()
    {
        // Each side a 4 by 4 grid of quads
        var p = new List<double>();
        var c = new List<int>();
        var index = new Dictionary<(int, int, int), int>();
        int Corner((int I, int J, int K) at)
        {
            var (i, j, k) = at;
            if (!index.TryGetValue((i, j, k), out int v))
            {
                v = index[(i, j, k)] = p.Count / 3;
                p.AddRange([i * 2.5, j * 5.0, k * 7.5]);
            }

            return v;
        }

        void Side(Func<int, int, (int, int, int)> place)
        {
            for (int u = 0; u < 4; u++)
            {
                for (int v = 0; v < 4; v++)
                {
                    int a = Corner(place(u, v)), b = Corner(place(u + 1, v)), d = Corner(place(u + 1, v + 1)), e = Corner(place(u, v + 1));
                    c.AddRange([a, b, d, a, d, e]);
                }
            }
        }

        // Each side's two directions taken so the triangles face out
        Side((u, v) => (v, u, 0));
        Side((u, v) => (u, v, 4));
        Side((u, v) => (u, 0, v));
        Side((u, v) => (v, 4, u));
        Side((u, v) => (0, v, u));
        Side((u, v) => (4, u, v));
        Shape solid = SolidOf(([.. p], [.. c]));
        Assert.Equal(6, solid.AllFaces().Length);
        Assert.Equal(6000, solid.IntegrateVolume(), 9);
    }

    [Theory]
    [InlineData(0.4, true)]
    [InlineData(2.0, false)]
    public void A_top_raised_at_its_middle_merges_within_the_tolerance_and_not_past_it(double share, bool merged)
    {
        // A box whose top is a fan of four triangles about its middle, raised by a share of the planar tolerance
        var box = Box(10, 20, 30);
        TriangleMesh plain = Mesh(box);
        double t = plain.PlanarTolerance;
        double rise = share * t;
        double[] p = [.. box.Points, 5, 10, 30 + rise];
        var c = box.Corners.ToList();
        c.RemoveRange(6, 6);
        c.InsertRange(6, [4, 5, 8, 5, 6, 8, 6, 7, 8, 7, 4, 8]);
        Shape solid = SolidOf((p, [.. c]));
        Assert.Equal(merged ? 6 : 9, solid.AllFaces().Length);
        // Valid by Kerf's own check, its tolerances holding the rise, never more than the tolerance allows
        double largest = solid.AllVertices().Max(v => v.Tolerance);
        output.WriteLine($"rise {rise:G3}, t {t:G3}, faces {solid.AllFaces().Length}, largest vertex tolerance {largest:G3}");
        Assert.InRange(largest, 1e-7, Math.Max(1e-7, merged ? 1.01 * 2 * rise : 1e-7 * 1.01));
        double meshVolume = Mesh((p, [.. c])).Measure(Dimension.Volume).Value.Mass;
        Assert.InRange(Math.Abs(solid.IntegrateVolume() - meshVolume), 0, 200 * 2 * rise + 1e-9);
        // With no merging asked, every triangle is a face
        Assert.Equal(c.Count / 3, SolidOf((p, [.. c]), new MeshSolidOptions { PlanarTolerance = 0 }).AllFaces().Length);
    }

    [Fact]
    public void A_face_with_a_hole_through_it_is_one_face_with_two_loops()
    {
        // A square plate 30 × 30 × 5 with a square hole 10 × 10 through its middle, its top and bottom each one face
        var outer = new[] { (0.0, 0.0), (30.0, 0.0), (30.0, 30.0), (0.0, 30.0) };
        var inner = new[] { (10.0, 10.0), (20.0, 10.0), (20.0, 20.0), (10.0, 20.0) };
        var p = new List<double>();
        foreach (double z in new[] { 0.0, 5.0 })
        {
            foreach (var (x, y) in outer.Concat(inner))
            {
                p.AddRange([x, y, z]);
            }
        }

        // Points: bottom outer 0–3, bottom inner 4–7, top outer 8–11, top inner 12–15
        var c = new List<int>();
        for (int i = 0; i < 4; i++)
        {
            int j = (i + 1) % 4;
            // The top ring between outer and inner, facing up; the bottom the other way
            c.AddRange([8 + i, 8 + j, 12 + j, 8 + i, 12 + j, 12 + i]);
            c.AddRange([i, 4 + j, j, i, 4 + i, 4 + j]);
            // Outer walls facing out, inner walls facing into the hole
            c.AddRange([i, j, 8 + j, i, 8 + j, 8 + i]);
            c.AddRange([4 + i, 12 + j, 4 + j, 4 + i, 12 + i, 12 + j]);
        }

        Shape solid = SolidOf(([.. p], [.. c]));
        Assert.Equal(10, solid.AllFaces().Length);
        Assert.Equal((900 - 100) * 5, solid.IntegrateVolume(), 9);
        Assert.Contains(solid.AllFaces(), f => f.AllWires().Length == 2);
    }

    // ---- Booleans with Kerf's own ----

    [Fact]
    public void Request_38s_box_is_cut_by_a_cylinder_and_joined_and_cut_flush_with_boxes()
    {
        Shape box = SolidOf(Box(10, 20, 30));
        Solid pin = Solid.Cylinder(2, 100, new Frame3D(new Point3D(5, 10, -35), Direction3D.UnitZ)).Value;
        Shape cut = box.Cut(pin).Value.Shape;
        Assert.True(cut.Validate().IsValid);
        Assert.Equal(6000 - Math.PI * 4 * 30, cut.IntegrateVolume(), 6);
        // A B-rep box on its top, face to face: one solid of both
        Solid lid = Solid.Box(10, 20, 5, new Frame3D(new Point3D(0, 0, 30), Direction3D.UnitZ)).Value;
        Shape joined = box.Fuse(lid).Value.Shape;
        Assert.True(joined.Validate().IsValid);
        Assert.Equal(7000, joined.IntegrateVolume(), 6);
        Assert.Single(joined.AllSolids());
        // Cut flush: its top 10 taken off by a box whose top is its top's plane
        Solid top = Solid.Box(10, 20, 10, new Frame3D(new Point3D(0, 0, 20), Direction3D.UnitZ)).Value;
        Shape lower = box.Cut(top).Value.Shape;
        Assert.Equal(4000, lower.IntegrateVolume(), 6);
        // Cut by its own equal: nothing left
        Shape none = box.Cut(Solid.Box(10, 20, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitZ)).Value.Shape).Value.Shape;
        Assert.Equal(0, none.IsNull ? 0 : none.IntegrateVolume(), 9);
        // Touching a B-rep cylinder along a line on its side
        Solid touching = Solid.Cylinder(3, 30, new Frame3D(new Point3D(13, 10, 0), Direction3D.UnitZ)).Value;
        Shape both = box.Fuse(touching).Value.Shape;
        Assert.Equal(6000 + Math.PI * 9 * 30, both.IntegrateVolume(), 5);
    }

    // ---- the kernel's measures of a mesh-only face ----

    [Fact]
    public void A_mesh_only_faces_area_volume_and_box_read_its_triangles_placed_as_the_face_is()
    {
        Face face = Mesh(Box(10, 20, 30)).ToFace();
        Assert.Equal(6000, face.IntegrateVolume(), 9);
        Assert.Equal(2200, face.IntegrateArea(), 9);
        Assert.Equal(6000, face.Measure(Dimension.Volume).Value.Mass, 9);
        BoundingBox box = face.BoundingBox();
        Assert.InRange(box.Max.Z, 30, 30 + 1e-6);
        Shape moved = face.Moved(new Placement(Transform3D.Translation(new Vector3D(100, 0, 0))));
        Assert.Equal(105, moved.MassProperties(Dimension.Volume).CentreOfMass.X, 9);
        Assert.Equal(6000, moved.IntegrateVolume(), 9);
        // Mirrored, it still faces out
        Shape mirrored = face.Moved(new Placement(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitX))));
        Result<MassProperties> m = mirrored.Measure(Dimension.Volume);
        Assert.Equal(6000, m.Value.Mass, 9);
        Assert.Empty(m.Diagnostics);
        // An open mesh's face has no volume: the measure fails saying so
        var open = Box(10, 20, 30);
        Face openFace = new TriangleMesh(open.Points, open.Corners[3..]).ToFace();
        Assert.Equal(MeshDiagnostics.Open, Assert.Single(openFace.Measure(Dimension.Volume).Diagnostics).Code);
        Assert.ThrowsAny<ArithmeticException>(() => openFace.IntegrateVolume());
        Assert.Equal(2100, openFace.IntegrateArea(), 9);
    }

    // ---- the review's cases (3 December 2026) ----

    /// <summary>A 10 × 20 × 30 box at <paramref name="x"/> whose top's half is a fan about a point raised <paramref name="rise"/>.</summary>
    private static (double[] Points, int[] Corners) RaisedFan(double x, double rise)
    {
        var box = Box(10, 20, 30, x);
        double[] p = [.. box.Points, x + 7, 5, 30 + rise];
        var c = box.Corners.ToList();
        c.RemoveRange(6, 3);
        c.AddRange([4, 5, 8, 5, 6, 8, 6, 4, 8]);
        return (p, [.. c]);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1e5)]
    public void A_merged_faces_inner_points_are_held_by_its_tolerance_and_said(double x)
    {
        // The raised point is inside the merged top, on no outline: the face's tolerance must hold it all the same
        double t = Mesh(Box(10, 20, 30, x)).PlanarTolerance;
        var fan = RaisedFan(x, 0.9 * t);
        Result<Shape> made = Mesh(fan).ToSolid();
        Shape solid = made.Value;
        Assert.True(solid.Validate().IsValid);
        Assert.Equal(6, solid.AllFaces().Length);
        double face = solid.AllFaces().Max(f => f.Tolerance);
        double edge = solid.AllEdges().Max(e => e.Tolerance);
        double vertex = solid.AllVertices().Max(v => v.Tolerance);
        output.WriteLine($"x {x}: t {t:G3}, tolerances face {face:G3}, edge {edge:G3}, vertex {vertex:G3}");
        Assert.InRange(face, 0.9 * t, 0.9 * t * 1.001);
        Assert.True(edge >= face && vertex >= edge);
        // Far below a thousandth of a millimetre: said by the figures alone, not warned (the owner, 4 December 2026)
        Assert.Empty(made.Diagnostics);
        MeshSolid figures = Mesh(fan).MakeSolid().Value;
        Assert.Equal(Mesh(fan).PlanarTolerance, figures.PlanarTolerance);
        Assert.Equal(face, figures.LargestTolerance, 12);
        Assert.Equal(1, figures.RaisedFaces);
        // Past a threshold below it, warned, with the same figures
        Diagnostic said = Assert.Single(Mesh(fan).ToSolid(new MeshSolidOptions { MergeWarningThreshold = 0.5 * face }).Diagnostics);
        Assert.Equal(MeshDiagnostics.FacesMerged, said.Code);
        Assert.Equal(Mesh(fan).PlanarTolerance, ValueOf(said, "tolerance"));
        Assert.Empty(Mesh(fan).ToSolid(new MeshSolidOptions { MergeWarningThreshold = 2 * face }).Diagnostics);
        // The volume differs from the triangles' by no more than the top's area times its stated tolerance
        double meshVolume = Mesh(fan).Measure(Dimension.Volume).Value.Mass;
        Assert.InRange(Math.Abs(solid.IntegrateVolume() - meshVolume), 0, 200 * face + 1e-9 * meshVolume);
    }

    [Fact]
    public void An_areas_error_bound_holds_for_a_sliver_far_from_the_box_centre()
    {
        // A sliver spanning the box, and a small right triangle near one end (the review's case)
        double x0 = -1000.3, x1 = 1000.0;
        double sx = 777.123456789, sy = 0.37, h = 1e-6;
        double sx1 = sx + h, sy1 = sy + h;
        double[] p = [x0, 0, 0, x1, 0, 0, x1, 1e-12, 0, sx, sy, 0.25, sx1, sy, 0.25, sx, sy1, 0.25];
        MassProperties m = new TriangleMesh(p, [0, 1, 2, 3, 4, 5]).Measure(Dimension.Area).Value;
        // Exactly: each a right triangle along the axes, every number an integer times 2^-100
        static System.Numerics.BigInteger I(double x) => new(Math.ScaleB(x, 100));
        System.Numerics.BigInteger twice = (I(x1) - I(x0)) * I(1e-12) + (I(sx1) - I(sx)) * (I(sy1) - I(sy));
        double exact = Math.ScaleB((double)twice, -200) / 2;
        double error = Math.Abs(m.Mass - exact);
        output.WriteLine($"area {m.Mass:R}, exact {exact:R}, error {error:G3}, bound {m.Error:G3}");
        Assert.InRange(error, 0, m.Error!.Value);
    }

    /// <summary>Tetrahedron A, and a tetrahedron B whose apex lies exactly on A's face ABC (d = A/2 + B/4 + C/4).</summary>
    internal static (double[] Points, int[] Corners) Touching()
    {
        double[] a = [8.730689653805712, 0.7190815312469567, 0.33920116749141016];
        double[] b = [0.5012036580519634, 9.697679469403738, 0.07268281928645592];
        double[] c = [0.745896076079589, 0.7266697064669643, 11.388203183289988];
        double[] d = [4.677119760435744, 2.965628059591154, 3.034822084389816];
        double[] p = [.. a, .. b, .. c, 0, 0, 0, .. d, d[0] + 6, d[1] + 4, d[2] + 4, d[0] + 4, d[1] + 6, d[2] + 4, d[0] + 4, d[1] + 4, d[2] + 6];
        return (p, [0, 1, 2, 3, 1, 0, 3, 2, 1, 3, 0, 2, 4, 5, 6, 4, 6, 7, 4, 7, 5, 5, 7, 6]);
    }

    [Fact]
    public void A_corner_exactly_on_a_face_where_floating_point_says_apart_is_refused()
    {
        var (p, c) = Touching();
        double ux = p[3] - p[0], uy = p[4] - p[1], uz = p[5] - p[2], vx = p[6] - p[0], vy = p[7] - p[1], vz = p[8] - p[2];
        double wx = p[12] - p[0], wy = p[13] - p[1], wz = p[14] - p[2];
        double naive = ux * (vy * wz - vz * wy) + uy * (vz * wx - vx * wz) + uz * (vx * wy - vy * wx);
        output.WriteLine($"floating point's determinant {naive:R}, where it is 0");
        Assert.NotEqual(0, naive);
        Fails((p, c), MeshDiagnostics.SelfIntersecting);
    }

    [Fact]
    public void A_flat_region_whose_outline_touches_itself_is_left_as_its_triangles()
    {
        // A 20 × 20 × 10 box whose top carries a tent on a diamond touching the top's front edge at (10, 0): the flat
        // top round the tent is one region whose outline passes (10, 0) twice, so it can't be one face
        var box = Box(20, 20, 10);
        double[] p = [.. box.Points, 10, 0, 10, 15, 5, 10, 10, 10, 10, 5, 5, 10, 10, 5, 13];
        var c = box.Corners.ToList();
        c.RemoveRange(6, 12);
        c.AddRange([0, 1, 5, 0, 5, 8, 0, 8, 4]);
        c.AddRange([4, 8, 11, 8, 5, 9, 5, 6, 9, 9, 6, 10, 10, 6, 7, 7, 11, 10, 4, 11, 7]);
        c.AddRange([8, 9, 12, 9, 10, 12, 10, 11, 12, 11, 8, 12]);
        Shape solid = SolidOf((p, [.. c]));
        // Bottom, three sides, the front (its three triangles one face), the tent's four, and the top's seven triangles
        Assert.Equal(16, solid.AllFaces().Length);
        Assert.Equal(4000 + 50, solid.IntegrateVolume(), 9);
    }

    [Fact]
    public void A_solid_far_from_the_origin_has_the_meshs_inertia_closely()
    {
        var far = Box(10, 20, 30, 1e5, -2e5, 3e5);
        Shape solid = SolidOf(far);
        MassProperties integrated = solid.MassProperties(Dimension.Volume);
        MassProperties mesh = Mesh(far).Measure(Dimension.Volume).Value;
        Assert.Equal(6000, integrated.Mass, 7);
        Assert.Equal(1e5 + 5, integrated.CentreOfMass.X, 7);
        double[] diagonal = [6000 * 1300 / 12.0, 6000 * 1000 / 12.0, 6000 * 500 / 12.0];
        for (int i = 1; i <= 3; i++)
        {
            Assert.InRange(Math.Abs(At(integrated.Inertia, i, i) - diagonal[i - 1]), 0, 1e-9 * diagonal[i - 1]);
            Assert.InRange(Math.Abs(At(mesh.Inertia, i, i) - diagonal[i - 1]), 0, 1e-9 * diagonal[i - 1]);
        }
    }

    [Fact]
    public void A_mesh_placed_past_any_file_is_refused_before_it_is_measured()
    {
        // Finite, but past what any file holds (a face scaled hugely): refused before the exact signs are asked
        var box = Box(10, 20, 30);
        var huge = new TriangleMesh([.. box.Points.Select(x => x * 1e300)], box.Corners);
        Result<MassProperties> m = huge.Measure(Dimension.Volume);
        Assert.False(m.IsSuccess);
        Assert.Equal("exchange.out-of-range", m.Error!.Code.Value);
        Assert.False(huge.ToSolid().IsSuccess);
        output.WriteLine(string.Join("; ", m.Diagnostics.Select(d => d.Code + ": " + d.Message)));
    }

    [Fact]
    public void A_compound_of_a_mesh_and_a_solid_measures_both()
    {
        Solid cube = Solid.Box(5, 5, 5, new Frame3D(new Point3D(-20, 0, 0), Direction3D.UnitZ)).Value;
        Compound both = Compound.Create([cube, Mesh(Box(10, 20, 30)).ToFace()]);
        Assert.Equal(6125, both.IntegrateVolume(), 6);
        Assert.Equal(150 + 2200, both.IntegrateArea(), 6);
        // An open mesh beside it fails the volume, never counting as nothing
        var open = Box(10, 20, 30);
        Compound withOpen = Compound.Create([cube, new TriangleMesh(open.Points, open.Corners[3..]).ToFace()]);
        Assert.ThrowsAny<ArithmeticException>(() => withOpen.IntegrateVolume());
        Assert.Equal(MeshDiagnostics.Open, Assert.Single(withOpen.Measure(Dimension.Volume).Diagnostics).Code);
    }

    [Fact]
    public void A_cavity_with_half_its_triangles_each_way_is_refused_saying_its_facing_can_t_be_decided()
    {
        var cavity = Reversed(Box(4, 4, 4, 3, 3, 3));
        int[] c = (int[])cavity.Corners.Clone();
        for (int t = 0; t < 18; t += 3)
        {
            (c[t + 1], c[t + 2]) = (c[t + 2], c[t + 1]);
        }

        Diagnostic d = Fails(Join(Box(10, 10, 10), (cavity.Points, c)), MeshDiagnostics.Nested);
        Assert.Contains("can't be decided", d.Message);
        output.WriteLine(d.Message);
    }
}

