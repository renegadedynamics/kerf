// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// Decision 84406's guard, on a face of OCCT's tests whose outline truly crosses itself: more points on it bring no whole
/// mesh, only triangles turned over against the surface, so the face keeps the mesh it had.
/// </summary>
public class CrossedOutlineMeshTests
{
    [Fact]
    public void A_face_whose_outline_truly_crosses_itself_is_meshed_as_it_was()
    {
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", "OCC935_1.brep");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return;
        }

        using FileStream data = File.OpenRead(path);
        Shape face = Brep.Read(data).Value;
        ShapeMesh mesh = face.Mesh(new MeshOptions { LinearDeflection = 0.0169, AngularDeflection = Angle.FromRadians(0.5), LooseFacesToAsked = false }).Value;
        Assert.Equal(76, mesh.TriangleCount);
    }

    [Fact]
    public void A_face_meshed_in_part_isnt_lost_to_mend_another()
    {
        // OCCT's bug31430, an invalid solid: made again it has fewer open faces, but the largest had no mesh at all
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", "bug31430.brep");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return;
        }

        using FileStream data = File.OpenRead(path);
        Shape solid = Brep.Read(data).Value;
        ShapeMesh mesh = solid.Mesh(new MeshOptions { LinearDeflection = 0.2571, AngularDeflection = Angle.FromRadians(0.5), LooseFacesToAsked = false }).Value;
        Assert.Equal(238, mesh.TriangleCount);
    }

    [Theory]
    [InlineData(0.398)]
    [InlineData(1.99)]
    public void A_face_whose_edges_leave_a_vertex_along_each_other_is_meshed_whole(double deflection)
    {
        // The nodes beside the vertex lie on each other's links however often those are halved, so the outline is never clear of
        // itself
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", "shading_014.brep");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return;
        }

        using FileStream data = File.OpenRead(path);
        Shape solid = Brep.Read(data).Value;
        Result<ShapeMesh> meshed = solid.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5) });
        int open = meshed.Value.ToPointTriangleArray().SelectMany(q => new[] { (q.A, q.B), (q.B, q.C), (q.C, q.A) })
            .CountBy(e => (Math.Min(e.Item1, e.Item2), Math.Max(e.Item1, e.Item2))).Count(e => e.Value % 2 == 1);
        Assert.Equal(0, open);
        Assert.DoesNotContain(meshed.Diagnostics, d => d.Code.Value is "mesh.open" or "mesh.faces-not-meshed");
    }

    [Theory]
    [InlineData(0.028, 1.1)]
    [InlineData(0.56, 1.6)]
    public void A_ring_far_narrower_than_the_deflection_is_covered(double deflection, double most)
    {
        // OCCT's bug28377: a ring 0.00005 wide round half a circle of radius 14, a lone face, so nothing says it if its mesh
        // is a triangle or two across the circle. It needs over sixteen times the points it had. The points of one side may be
        // closer than the other's (decision 84452), and the strip between the chords is then wider than the ring: by just what the
        // chords of its inner side take in and those of its outer side leave out
        string path = Path.Combine(RWStlNativeTests.OcctTestDataDir, "brep", "bug28377_problemface.brep");
        if (!File.Exists(path))
        {
            // The corpus (tools/get-occt-testdata.ps1) isn't here
            return;
        }

        using FileStream data = File.OpenRead(path);
        Shape face = Brep.Read(data).Value;
        ShapeMesh mesh = face.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5) }).Value;
        Point3D[] at = [.. mesh.ToPointArray()];
        double area = mesh.ToPointTriangleArray().Sum(t => (at[t.B] - at[t.A]).Cross(at[t.C] - at[t.A]).Magnitude / 2), own = face.IntegrateArea().Value;
        Assert.InRange(area, own, most * own);
        // Every node on one closed outline, and no triangle turned over: the triangles' areas add up to that of the whole
        Vector3D whole = mesh.ToPointTriangleArray().Aggregate(default(Vector3D), (sum, t) => sum + (at[t.B] - at[t.A]).Cross(at[t.C] - at[t.A]) * 0.5);
        Assert.Equal(area, whole.Magnitude, area * 1e-6);
        Assert.Equal(at.Length - 2, mesh.TriangleCount);
        // By formula: a chord s long cuts s^3 / 12r off a circle of radius r, as good as exactly where it is so short
        double Cut((int A, int B) side) =>
            Math.Pow(at[side.A].DistanceTo(at[side.B]), 3) / (12 * 14) * (at[side.A].DistanceTo(Point3D.Origin) > 14.000025 && at[side.B].DistanceTo(Point3D.Origin) > 14.000025 ? -1 : 1);
        double between = own + mesh.ToPointTriangleArray().SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
            .GroupBy(side => (Math.Min(side.Item1, side.Item2), Math.Max(side.Item1, side.Item2))).Where(side => side.Count() == 1).Sum(side => Cut(side.Key));
        Assert.Equal(between, area, 0.001 * own);
    }
}
