using Kerf.Meshing;
using System.Diagnostics;
using Ops = Kerf.Modeling.Operations;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class ShapeMeshTests
{
    private static Point3D Node(ReadOnlyMemory<float> xyz, int i) => new(xyz.Span[3 * i], xyz.Span[3 * i + 1], xyz.Span[3 * i + 2]);

    private static Point3D Centroid(ViewerFaceMesh face) =>
        Enumerable.Range(0, face.NodeCount).Aggregate(Vector3D.Zero, (sum, i) => sum + Node(face.NodePositions, i).ToVector()).ToPoint().Scaled(1.0 / face.NodeCount, Point3D.Origin);

    [Fact]
    public void ABoxHasAMeshPerFaceEdgeAndVertex()
    {
        var box = new Box(10, 20, 30);
        var mesh = box.Triangulate(0.1);
        Assert.Equal(6, mesh.Faces.Count);
        Assert.Equal(12, mesh.Edges.Count);
        Assert.Equal(8, mesh.VertexPositions.Count);
        Assert.All(mesh.Faces, f => Assert.Equal((4, 2, GeometryKind.Plane), (f.NodeCount, f.TriangleCount, f.Kind)));
        Assert.All(mesh.Edges, e => Assert.Equal((2, GeometryKind.Line), (e.PointCount, e.Kind)));
        Assert.Equal(12, mesh.TriangleCount);
    }

    [Fact]
    public void TheOrderIsTheShapes()
    {
        var box = new Box(10, 10, 10);
        var part = Ops.Fillet(box, box.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value - new Cylinder(2, 20);
        var mesh = part.Triangulate(0.01);
        var faces = part.Faces();
        Assert.Equal(faces.Count, mesh.Faces.Count);
        for (int i = 0; i < faces.Count; i++)
        {
            // Every node of face i lies on face i
            var face = faces[i];
            Assert.Equal(face.GeometryKind, mesh.Faces[i].Kind);
            for (int n = 0; n < mesh.Faces[i].NodeCount; n += 7)
                Assert.True(face.DistanceTo(Node(mesh.Faces[i].NodePositions, n)) < 1e-3, $"face {i} node {n}");
        }
        var edges = part.Edges();
        Assert.Equal(edges.Count, mesh.Edges.Count);
        for (int i = 0; i < edges.Count; i++)
        {
            // Polylines run the way their edges do
            var points = mesh.Edges[i];
            Assert.Equal(edges[i].GeometryKind, points.Kind);
            Check.AlmostEqual(edges[i].StartPoint(), Node(points.Positions, 0), 4);
            Check.AlmostEqual(edges[i].EndPoint(), Node(points.Positions, points.PointCount - 1), 4);
        }
        Assert.Equal(part.Vertices().Select(v => v.Point), mesh.VertexPositions);
    }

    [Fact]
    public void NormalsAndWindingFaceOut()
    {
        var part = new Box(10, 10, 10) - new Sphere(4).Moved(Placement.At(new Point3D(5.0, 5.0, 5.0)));
        var center = new Point3D(0, 0, 0);
        foreach (var face in part.Triangulate(0.05).Faces)
        {
            var tri = face.Triangles.Span;
            for (int t = 0; t < face.TriangleCount; t++)
            {
                Point3D a = Node(face.NodePositions, tri[3 * t]), b = Node(face.NodePositions, tri[3 * t + 1]), c = Node(face.NodePositions, tri[3 * t + 2]);
                var wound = (b - a).Cross(c - a);
                if (wound.Magnitude < 1e-9)
                    continue;   // a degenerate triangle, at a pole, has no winding
                var normal = Node(face.Normals, tri[3 * t]).ToVector() + Node(face.Normals, tri[3 * t + 1]).ToVector() + Node(face.Normals, tri[3 * t + 2]).ToVector();
                Assert.True(wound.Dot(normal) > 0, "the winding agrees with the normals");
            }
            // Out of the solid: away from its centre on the box's sides, into the spherical pocket at the corner
            var outward = face.Kind == GeometryKind.Plane ? Centroid(face) - center : new Point3D(5, 5, 5) - Centroid(face);
            Assert.True(Node(face.Normals, 0).ToVector().Dot(outward) > 0, $"{face.Kind} faces out");
        }
    }

    [Fact]
    public void AReversedFaceIsFlipped()
    {
        var face = global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-4 * 0.5, 4 * 0.5), new Interval(-4 * 0.5, 4 * 0.5)), checkResult: true).Value;
        Check.AlmostEqual(new Point3D(0, 0, 1), Node(face.Triangulate(0.1).Faces[0].Normals, 0), 6);
        Check.AlmostEqual(new Point3D(0, 0, -1), Node((-face).Triangulate(0.1).Faces[0].Normals, 0), 6);
    }

    [Fact]
    public void NormalsAreTheSurfacesSoShadingIsSmooth()
    {
        var mesh = new Sphere(3).Triangulate(0.01);
        var face = Assert.Single(mesh.Faces);
        Assert.Equal(GeometryKind.Sphere, face.Kind);
        for (int i = 0; i < face.NodeCount; i++)
            Check.AlmostEqual(Node(face.NodePositions, i).ToVector().Normalized(), Node(face.Normals, i).ToVector(), 5);
    }

    [Fact]
    public void EdgesLieOnTheFaceMeshes()
    {
        var mesh = new Cylinder(5, 10).Triangulate(0.01);
        var nodes = mesh.Faces.SelectMany(f => Enumerable.Range(0, f.NodeCount).Select(i => Node(f.NodePositions, i))).ToHashSet();
        foreach (var edge in mesh.Edges)
            for (int i = 0; i < edge.PointCount; i++)
                Assert.Contains(Node(edge.Positions, i), nodes);
    }

    [Fact]
    public void FreeEdgesHavePolylines()
    {
        var mesh = global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 5)).Value.Triangulate(0.01);
        Assert.Empty(mesh.Faces);
        var circle = Assert.Single(mesh.Edges);
        Assert.Equal(GeometryKind.Circle, circle.Kind);
        Assert.True(circle.PointCount > 20);
        for (int i = 0; i < circle.PointCount; i++)
            Assert.Equal(5, Node(circle.Positions, i).ToVector().Magnitude, 4);
    }

    [Fact]
    public void AnEmptyShapeHasAnEmptyMesh()
    {
        Assert.Same(ViewerMesh.Empty, Compound.Create([]).Triangulate(0.1));
        Assert.Equal(0, new Part().Triangulate().TriangleCount);
    }

    [Fact]
    public void PositionsAreLocated()
    {
        var box = new Box(2, 2, 2).Moved(Placement.At(new Point3D(10.0, 20.0, 30.0), Angle.FromDegrees(0.0), Angle.FromDegrees(0.0), Angle.FromDegrees(45.0)));
        var mesh = box.Triangulate(0.1);
        var points = mesh.Faces.SelectMany(f => Enumerable.Range(0, f.NodeCount).Select(i => Node(f.NodePositions, i))).ToList();
        var bounds = box.Bounds().Value;
        Assert.All(points, p => Assert.True(p.X >= bounds.Minimum.X - 1e-4 && p.X <= bounds.Maximum.X + 1e-4 && p.Y >= bounds.Minimum.Y - 1e-4 && p.Y <= bounds.Maximum.Y + 1e-4 && p.Z >= bounds.Minimum.Z - 1e-4 && p.Z <= bounds.Maximum.Z + 1e-4));
        Check.AlmostEqual(box.Center().ToVector(), points.Aggregate(Vector3D.Zero, (s, p) => s + p.ToVector()) * (1.0 / points.Count), 4);
    }

    [Fact]
    public void TheSameShapeAndTolerancesGiveTheSameMesh()
    {
        var box = new Box(10, 10, 10);
        var part = Ops.Fillet(box, box.Edges(), 1).Value;
        var a = part.Triangulate(0.01);
        var b = part.Triangulate(0.01);
        Assert.Equal(a.Faces.Count, b.Faces.Count);
        for (int i = 0; i < a.Faces.Count; i++)
        {
            Assert.True(a.Faces[i].NodePositions.Span.SequenceEqual(b.Faces[i].NodePositions.Span));
            Assert.True(a.Faces[i].Triangles.Span.SequenceEqual(b.Faces[i].Triangles.Span));
        }
    }

    [Fact]
    public void ShapesSharingGeometryTriangulateConcurrently()
    {
        var box = new Box(10, 10, 10);
        var part = Ops.Fillet(box, box.Edges(), 1).Value;
        var copies = Enumerable.Range(0, 16).Select(i => part.Moved(Placement.At(new Point3D(i * 20.0, 0.0, 0.0)))).ToList();
        var expected = part.Triangulate(0.01).TriangleCount;
        var counts = new int[copies.Count];
        Parallel.For(0, copies.Count, i => counts[i] = copies[i].Triangulate(0.01).TriangleCount);
        Assert.All(counts, c => Assert.Equal(expected, c));
    }

    [Fact]
    public void DefaultTolerancesFollowTheShapesSize()
    {
        var small = MeshOptions.For(new Box(1, 1, 1));
        var large = MeshOptions.For(new Box(1000, 1000, 1000));
        Assert.Equal(1000, large.LinearDeflection!.Value / small.LinearDeflection!.Value, 6);
        Assert.Equal(Math.Sqrt(3) * 0.1 / 100, small.LinearDeflection!.Value, 9);
        var mesh = new Sphere(50).Triangulate();
        Assert.Equal(MeshOptions.For(new Sphere(50)), mesh.Options);
        Assert.True(mesh.TriangleCount > 100);
    }

    [Fact]
    public void TheOptimalBoxIsItsFacesTogether()
    {
        // The tolerance's box leaves out faces that can't enlarge it (unit 11E): planes, cylinders, spheres and tori here
        Part block = new Box(30, 20, 10);
        Part filleted = Ops.Fillet(block, block.Edges(), radius: 2).Value;
        Part cylinder = new Cylinder(8, 6);
        Part disc = Ops.Fillet(cylinder, cylinder.Edges(), radius: 1).Value;
        Shape shape = filleted + Placement.Translation(0, 0, 7) * disc;
        var whole = shape.Bounds().Value;
        var faces = shape.Faces().Select(f => f.Bounds().Value).Aggregate((a, b) => a.Union(b));
        Assert.Equal(faces.Minimum.X, whole.Minimum.X, 1e-12);
        Assert.Equal(faces.Minimum.Y, whole.Minimum.Y, 1e-12);
        Assert.Equal(faces.Minimum.Z, whole.Minimum.Z, 1e-12);
        Assert.Equal(faces.Maximum.X, whole.Maximum.X, 1e-12);
        Assert.Equal(faces.Maximum.Y, whole.Maximum.Y, 1e-12);
        Assert.Equal(faces.Maximum.Z, whole.Maximum.Z, 1e-12);
    }

    [Fact]
    public void AWireTriangulates()
    {
        // It threw until unit 10B: the binding wrapped the meshed copy as a plain shape, which a wire's edges couldn't cast
        var wire = global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 4 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / 2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 4 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(2 / -2.0, 4 / 2.0, 0))], closed: true).Value;
        var mesh = wire.Triangulate();
        Assert.Empty(mesh.Faces);
        Assert.Equal(4, mesh.Edges.Count);
        Assert.Equal(4, wire.TriangulateTree().Mesh!.Edges.Count);
    }

    [Fact]
    public void ABigMeshComesOutQuickly()
    {
        // Meshing itself is OCCT's: what's timed is copying the mesh out, the part that is the library's
        var sphere = new Sphere(100);
        var meshed = sphere.Shape.MeshedCopy(0.01, 0.2, relative: false);
        var faces = meshed.Faces().Select(f => (Shape)f).ToList();
        var edges = meshed.Edges().Select(e => (Shape)e).ToList();
        // Kerf (unit 10H6): one cold wall-clock sample (the first call, with its JIT) failed in merge gates on a loaded
        // machine (1,200 ms against about 12 ms warm), so the test checks what the copy allocates, which load doesn't
        // change, and the best of five runs. The copy writes the normals straight into its buffer: it computed them on a
        // copy of each triangulation, 6.5 MB of allocation for 2.4 MB of buffers, now 2.7 MB.
        Kerf.Engine.Meshing.MeshBuffers buffers = null!;
        var best = TimeSpan.MaxValue;
        long allocated = long.MaxValue;
        for (int run = 0; run < 5; run++)
        {
            long before = GC.GetAllocatedBytesForCurrentThread();
            var clock = Stopwatch.StartNew();
            buffers = Kerf.Engine.Meshing.MeshExtraction.Extract(meshed, faces, edges, 0.01, 0.2);
            clock.Stop();
            allocated = Math.Min(allocated, GC.GetAllocatedBytesForCurrentThread() - before);
            best = clock.Elapsed < best ? clock.Elapsed : best;
        }
        var triangles = buffers.Triangles.Length / 3;
        Assert.True(triangles > 100_000, $"{triangles} triangles");
        long bufferBytes = 4L * (buffers.Positions.Length + buffers.Normals.Length + buffers.Triangles.Length);
        Assert.True(allocated < 2 * bufferBytes, $"copying out {triangles} triangles allocated {allocated:N0} bytes for {bufferBytes:N0} of buffers, best {best.TotalMilliseconds:F1} ms");
        Assert.True(best < TimeSpan.FromMilliseconds(100), $"{triangles} triangles took {best.TotalMilliseconds:F0} ms at best to copy out");
    }

    [Fact]
    public void AnAssemblyTreeSharesTheMeshOfInstances()
    {
        var bolt = new Cylinder(1, 10).WithLabel("bolt").WithColor(Color.Rgb(0.5, 0.5, 0.5, 0.8));
        var plate = new Box(20, 20, 2).WithLabel("plate");
        var assembly = new Assembly(
            [plate, bolt.Moved(Placement.At(new Point3D(-5.0, 0.0, 0.0))), bolt.Moved(Placement.At(new Point3D(5.0, 0.0, 0.0)))], label: "joint");

        var tree = assembly.TriangulateTree();
        Assert.Equal("joint", tree.Label);
        Assert.Null(tree.Mesh);
        Assert.Equal(3, tree.Children.Count);
        var (first, second) = (tree.Children[1], tree.Children[2]);
        Assert.Equal(("bolt", 0.8), (first.Label, first.Color!.Value.A));
        Assert.Same(first.Mesh, second.Mesh);
        Assert.NotSame(tree.Children[0].Mesh, first.Mesh);
        Check.AlmostEqual(new Point3D(-5, 0, 0), first.Placement.Origin, 6);
        Check.AlmostEqual(new Point3D(5, 0, 0), second.Placement.Origin, 6);
        // An instance's mesh is in its own coordinates
        var cylinder = first.Mesh!.Faces.Single(f => f.Kind == GeometryKind.Cylinder);
        var nodes = Enumerable.Range(0, cylinder.NodeCount).Select(i => Node(cylinder.NodePositions, i)).ToList();
        Assert.All(nodes, n => Assert.Equal(1, Math.Sqrt(n.X * n.X + n.Y * n.Y), 4));   // about its own axis, not at x = ±5
    }

    [Fact]
    public void APartIsALeaf()
    {
        var tree = new Box(1, 1, 1).Moved(Placement.At(new Point3D(1.0, 2.0, 3.0))).TriangulateTree();
        Assert.Empty(tree.Children);
        Assert.Equal(6, tree.Mesh!.Faces.Count);
        Check.AlmostEqual(new Point3D(1, 2, 3), tree.Placement.Origin, 6);
    }
}
