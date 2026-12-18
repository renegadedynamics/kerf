// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 2703: a Boolean check finds the result's planes parallel to an input's planar face from cells of their normals,
/// not by scanning every plane: the same planes, in the same order, as the scan keeps.
/// </summary>
public sealed class ResultBoundaryCellsTests : IDisposable
{
    public void Dispose() => BooleanVolumes.ResultBoundary.s_scanAllPlanes = false;

    // The planes the face's points are asked against, by the cells and by the scan
    private static (IReadOnlyList<BooleanVolumes.ResultPlane> Cells, IReadOnlyList<BooleanVolumes.ResultPlane> Scan) Both(BooleanVolumes.ResultBoundary boundary, Face face)
    {
        var surface = new FaceSurfaceAdaptor(face);
        BooleanVolumes.ResultBoundary.s_scanAllPlanes = false;
        IReadOnlyList<BooleanVolumes.ResultPlane> cells = boundary.Near(face, surface).Planes;
        BooleanVolumes.ResultBoundary.s_scanAllPlanes = true;
        IReadOnlyList<BooleanVolumes.ResultPlane> scan = boundary.Near(face, surface).Planes;
        BooleanVolumes.ResultBoundary.s_scanAllPlanes = false;
        return (cells, scan);
    }

    private static void AssertSame(IReadOnlyList<BooleanVolumes.ResultPlane> scan, IReadOnlyList<BooleanVolumes.ResultPlane> cells, string what)
    {
        Assert.True(scan.Count == cells.Count, $"{what}: the scan kept {scan.Count} planes, the cells {cells.Count}");
        for (int i = 0; i < scan.Count; i++)
        {
            Assert.True(ReferenceEquals(scan[i], cells[i]), $"{what}: plane {i} differs");
        }
    }

    public static IEnumerable<object[]> Cases() => ClassifierSweep.Names();

    /// <summary>Each solid of the classifier's sweep as a result, asked by its own faces and by a polyhedral sphere's.</summary>
    [Theory]
    [MemberData(nameof(Cases))]
    public void The_cells_keep_the_planes_the_scan_keeps(string name)
    {
        Shape result = ClassifierSweep.Shape(name);
        var boundary = new BooleanVolumes.ResultBoundary(result);
        Shape mesh = ClassifierSweep.MeshSphere(7, 10, 3);
        int asked = 0;
        foreach (Shape asker in new[] { result, mesh, Solid.Box(3, 4, 5).Value.Shape })
        {
            foreach (Face face in asker.AllFaces())
            {
                (IReadOnlyList<BooleanVolumes.ResultPlane> cells, IReadOnlyList<BooleanVolumes.ResultPlane> scan) = Both(boundary, face);
                AssertSame(scan, cells, name);
                asked++;
            }
        }
        Assert.True(asked > 0);
    }

    /// <summary>
    /// Normals just inside and just outside 1e-9 of a face's, either way, on the axes, at 0 and -0, and with a coordinate on a
    /// cell's edge: the cells keep what the scan keeps, and the scan keeps some and leaves some.
    /// </summary>
    [Fact]
    public void Normals_by_the_tolerance_and_the_cells_edges_are_kept_as_the_scan_keeps_them()
    {
        var bases = new List<Vector3D>
        {
            new(0, 0, 1), new(1, 0, 0), new(0, -1, 0), new(-0.0, 0.0, -1),
            new(0.36, 0.48, 0.8),
            // A coordinate on a cell's edge, and one a hair either side of it
            new(3e-6, 0.6, 0.8), new(3e-6 + 1e-12, 0.6, 0.8), new(3e-6 - 1e-12, 0.6, 0.8),
            new(1e-6, -1e-6, 1), new(-1e-6, 1e-6, -1),
        };
        double[] angles = [0, 1e-12, 5e-10, 0.9e-9, 0.999e-9, 1.001e-9, 1.1e-9, 2e-9, 1e-8, 1e-7, 9.9e-7, 1e-6, 1.01e-6, 3e-6];
        int kept = 0, left = 0;
        foreach (Vector3D b in bases)
        {
            var normal = new Direction3D(b);
            // A direction across the normal, to turn it about
            var across = new Direction3D(Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0).Cross(new Vector3D(normal.X, normal.Y, normal.Z)) : new Vector3D(0, 1, 0).Cross(new Vector3D(normal.X, normal.Y, normal.Z)));
            var faces = new List<Shape>();
            foreach (double angle in angles)
            {
                foreach (double way in new[] { 1.0, -1.0 })
                {
                    foreach (Direction3D about in new[] { across, new Direction3D(new Vector3D(normal.X, normal.Y, normal.Z).Cross(new Vector3D(across.X, across.Y, across.Z))) })
                    {
                        Direction3D turned = normal.Rotated(new Axis3D(Point3D.Origin, about), Angle.FromRadians(angle));
                        Direction3D d = way > 0 ? turned : turned.Reversed();
                        faces.Add(Face.FromPlane(new Plane3D(new Point3D(faces.Count, 0, 0), d)).Value);
                    }
                }
            }
            var boundary = new BooleanVolumes.ResultBoundary(BrepBuilder.MakeCompound([.. faces]));
            Face asker = Face.FromPlane(new Plane3D(Point3D.Origin, normal)).Value;
            (IReadOnlyList<BooleanVolumes.ResultPlane> cells, IReadOnlyList<BooleanVolumes.ResultPlane> scan) = Both(boundary, asker);
            AssertSame(scan, cells, $"normal ({b.X:R}, {b.Y:R}, {b.Z:R})");
            kept += scan.Count;
            left += faces.Count - scan.Count;
        }
        Assert.True(kept > 0 && left > 0, $"{kept} kept, {left} left");
    }

    /// <summary>
    /// Lane PRF3 (decision 94103): the planes found for a normal are found once and given again to every face with the
    /// same normal, bit for bit. Faces with that normal, asked again and in any order, get what the scan keeps for each;
    /// a normal a bit apart is found afresh, and gets what the scan keeps for it.
    /// </summary>
    [Fact]
    public void Faces_with_the_same_normal_are_given_the_planes_found_for_it()
    {
        // A perforated plate's kind of result: many planes on six normals, and a few turned a hair
        var planes = new List<Shape>();
        foreach (Vector3D n in new Vector3D[] { new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1) })
        {
            for (int k = 0; k < 40; k++)
            {
                planes.Add(Face.FromPlane(new Plane3D(new Point3D(k, 2 * k, 3 * k), new Direction3D(n))).Value);
            }
        }
        var hair = new Direction3D(new Vector3D(1, 0, 0)).Rotated(new Axis3D(Point3D.Origin, new Direction3D(new Vector3D(0, 0, 1))), Angle.FromRadians(5e-10));
        planes.Add(Face.FromPlane(new Plane3D(new Point3D(7, 0, 0), hair)).Value);
        var boundary = new BooleanVolumes.ResultBoundary(BrepBuilder.MakeCompound([.. planes]));

        var askers = new List<Face>();
        foreach (Shape plane in planes)
        {
            askers.Add((Face)plane);
        }
        askers.Add(Face.FromPlane(new Plane3D(new Point3D(-5, 0, 0), new Direction3D(new Vector3D(1, 0, 0)))).Value);
        askers.Add(Face.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(new Vector3D(1, 1e-12, 0)))).Value);
        var given = new Dictionary<(long, long, long), IReadOnlyList<BooleanVolumes.ResultPlane>>();
        // Twice over, the second pass backwards
        foreach (Face face in askers.Concat(Enumerable.Reverse(askers)))
        {
            (IReadOnlyList<BooleanVolumes.ResultPlane> cells, IReadOnlyList<BooleanVolumes.ResultPlane> scan) = Both(boundary, face);
            AssertSame(scan, cells, $"face {askers.IndexOf(face)}");
            Direction3D normal = new FaceSurfaceAdaptor(face).Plane().Axis.Direction;
            var key = (BitConverter.DoubleToInt64Bits(normal.X), BitConverter.DoubleToInt64Bits(normal.Y), BitConverter.DoubleToInt64Bits(normal.Z));
            if (given.TryGetValue(key, out IReadOnlyList<BooleanVolumes.ResultPlane>? before))
            {
                Assert.Same(before, cells);
            }
            else
            {
                given[key] = cells;
            }
        }
        // The six normals, the hair's and the 1e-12's: each found once
        Assert.Equal(8, given.Count);
    }
}
