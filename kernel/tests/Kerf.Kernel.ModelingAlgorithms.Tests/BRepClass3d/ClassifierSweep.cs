// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Exchange.Brep.Binary;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// A sweep that classifies the same points two ways and says where they differ: the solids of the repository's shape files
/// and generated ones, at points on, near and far from their faces, edges and vertices and on their axes. Each point is
/// classified by a kept classifier of each way, in turn, and every fifth by new ones too; the state, whether it failed, the
/// deciding face, the undecided message and the route (each line, how it ended) must be the same (decisions 2701, 2702).
/// </summary>
internal static class ClassifierSweep
{
    /// <summary>The names of the cases, for a theory: the shape files by path, and the generated solids.</summary>
    public static IEnumerable<object[]> Names() => Files().Select(f => f.Name).Concat(Generated.Keys).Select(n => new object[] { n });

    /// <summary>The case's shape.</summary>
    public static Shape Shape(string name) => Generated.TryGetValue(name, out Func<Shape>? make)
        ? make()
        : Read(Files().Single(f => f.Name == name).Path);

    // The shape files: brep in text or binary, below the repository's test folders
    private static IEnumerable<(string Name, string Path)> Files()
    {
        string root = RepositoryRoot();
        string[] folders =
        [
            Path.Combine("modeling", "tests", "Kerf.Modeling.Tests", "Reference"),
            Path.Combine("kernel", "tests", "Kerf.Kernel.PublicApi.Tests", "Fixtures"),
            Path.Combine("kernel", "tests", "Kerf.Kernel.ModelingAlgorithms.Tests", "BOPAlgo", "Issues"),
            Path.Combine("kernel", "tests", "Kerf.Kernel.ModelingAlgorithms.Tests", "BRepFilletAPI", "Issues"),
            Path.Combine("kernel", "tests", "Kerf.Kernel.ModelingAlgorithms.Tests", "BRepClass3d", "Issues"),
        ];
        var files = new List<(string, string)>();
        foreach (string folder in folders)
        {
            string full = Path.Combine(root, folder);
            if (!Directory.Exists(full))
            {
                continue;
            }
            foreach (string file in Directory.EnumerateFiles(full, "*", SearchOption.AllDirectories)
                         .Where(f => f.EndsWith(".brep", StringComparison.Ordinal) || f.EndsWith(".bbrep", StringComparison.Ordinal)))
            {
                files.Add((Path.GetRelativePath(root, file).Replace('\\', '/'), file));
            }
        }
        // Sorted, so the cases don't hang on the order a directory lists them in
        return files.OrderBy(f => f.Item1, StringComparer.Ordinal);
    }

    private static Shape Read(string path)
    {
        if (path.EndsWith(".bbrep", StringComparison.Ordinal))
        {
            using Stream stream = File.OpenRead(path);
            BinTools.Read(out Shape binary, stream);
            return binary;
        }
        using var reader = new StreamReader(path);
        BrepTools.Read(out Shape shape, reader);
        return shape;
    }

    private static string RepositoryRoot()
    {
        for (string? dir = AppContext.BaseDirectory; dir is not null; dir = Path.GetDirectoryName(dir))
        {
            if (File.Exists(Path.Combine(dir, "Kerf.slnx")))
            {
                return dir;
            }
        }
        throw new InvalidOperationException("Kerf.slnx wasn't found above " + AppContext.BaseDirectory);
    }

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    /// <summary>A prism of planar faces on an n-gon, n + 2 faces, through <c>Shell.FromPolygons</c>.</summary>
    public static Shape Prism(int sides, double radius, double height)
    {
        var points = new List<Point3D>();
        for (int k = 0; k < sides; k++)
        {
            double a = 2 * Math.PI * k / sides;
            points.Add(new Point3D(radius * Math.Cos(a), radius * Math.Sin(a), 0));
        }
        for (int k = 0; k < sides; k++)
        {
            double a = 2 * Math.PI * k / sides;
            points.Add(new Point3D(radius * Math.Cos(a), radius * Math.Sin(a), height));
        }
        var polygons = new List<(Plane3D, int[])>
        {
            (new Plane3D(points[0], new Direction3D(0, 0, -1)), Enumerable.Range(0, sides).Reverse().ToArray()),
            (new Plane3D(points[sides], new Direction3D(0, 0, 1)), Enumerable.Range(sides, sides).ToArray()),
        };
        for (int k = 0; k < sides; k++)
        {
            int[] quad = [k, (k + 1) % sides, sides + ((k + 1) % sides), sides + k];
            polygons.Add((Plane(points, quad), quad));
        }
        return FromPolygons(points, polygons);
    }

    /// <summary>A polyhedral sphere of 2 · lon · (lat − 1) triangles, as a meshed STL makes one.</summary>
    public static Shape MeshSphere(int lat, int lon, double radius)
    {
        var points = new List<Point3D> { new(0, 0, radius) };
        for (int i = 1; i < lat; i++)
        {
            double th = Math.PI * i / lat;
            for (int j = 0; j < lon; j++)
            {
                double ph = 2 * Math.PI * j / lon;
                points.Add(new Point3D(radius * Math.Sin(th) * Math.Cos(ph), radius * Math.Sin(th) * Math.Sin(ph), radius * Math.Cos(th)));
            }
        }
        points.Add(new Point3D(0, 0, -radius));
        int bottom = points.Count - 1;
        int Index(int ring, int j) => 1 + (ring - 1) * lon + ((j % lon) + lon) % lon;
        var triangles = new List<int[]>();
        for (int j = 0; j < lon; j++)
        {
            triangles.Add([0, Index(1, j), Index(1, j + 1)]);
        }
        for (int i = 1; i < lat - 1; i++)
        {
            for (int j = 0; j < lon; j++)
            {
                triangles.Add([Index(i, j), Index(i + 1, j), Index(i + 1, j + 1)]);
                triangles.Add([Index(i, j), Index(i + 1, j + 1), Index(i, j + 1)]);
            }
        }
        for (int j = 0; j < lon; j++)
        {
            triangles.Add([bottom, Index(lat - 1, j + 1), Index(lat - 1, j)]);
        }
        return FromPolygons(points, triangles.Select(t => (Plane(points, t), t)).ToList());
    }

    private static Plane3D Plane(List<Point3D> points, int[] corners)
    {
        Point3D a = points[corners[0]], b = points[corners[1]], c = points[corners[2]];
        return new Plane3D(a, new Direction3D(new Vector3D(a, b).Cross(new Vector3D(a, c))));
    }

    private static Shape FromPolygons(List<Point3D> points, List<(Plane3D, int[])> polygons) =>
        Solid.FromShells([Shell.FromPolygons(points, polygons).Value], checkResult: false).Value;

    // The plate of KeptClassifiersTests: holes and a boss, planes, cylinders and edges a ray can pass through
    private static Shape Plate()
    {
        Shape plate = Solid.Box(40, 30, 6).Value.Shape;
        for (int i = 0; i < 4; i++)
        {
            plate = plate.Cut(Moved(Solid.Cylinder(2, 10).Value.Shape, 6 + 9 * i, 8, -2)).Value.Shape;
        }
        return plate.Fuse(Moved(Solid.Cylinder(5, 6).Value.Shape, 20, 20, 6)).Value.Shape;
    }

    // The plate with every vertex, edge and face given a large tolerance, in a working overlay: tolerant boxes
    private static Shape Tolerant()
    {
        Shape plate = Plate();
        var builder = new BrepBuilder();
        using var overlay = WorkingOverlay.Begin(plate);
        for (var e = new Explorer(plate, ShapeKind.Vertex); e.More(); e.Next())
        {
            builder.UpdateVertex(ShapeCasts.Vertex(e.Current()), 2e-2);
        }
        for (var e = new Explorer(plate, ShapeKind.Edge); e.More(); e.Next())
        {
            builder.UpdateEdge(ShapeCasts.Edge(e.Current()), 1e-2);
        }
        for (var e = new Explorer(plate, ShapeKind.Face); e.More(); e.Next())
        {
            builder.UpdateFace(ShapeCasts.Face(e.Current()), 5e-3);
        }
        // Frozen, as a shape is when an operation returns it, so that a classifier may keep its index
        return TestShapes.Frozen(overlay.Finish(plate));
    }

    // A cylinder placed with a scale, as data can bring one (decision 2452): the internal move, which the public one refuses
    private static Shape Scaled()
    {
        Shape cylinder = Solid.Cylinder(2, 5).Value.Shape;
        cylinder.Move(new Placement(new Transform3D().WithScale(new Point3D(1, 1, 1), 2.5)), false);
        return cylinder;
    }

    private static readonly Dictionary<string, Func<Shape>> Generated = new(StringComparer.Ordinal)
    {
        ["generated:box"] = () => Solid.Box(10, 7, 4).Value.Shape,
        ["generated:cylinder"] = () => Solid.Cylinder(3, 8).Value.Shape,
        ["generated:cone-apex"] = () => Solid.Cone(4, 0, 6).Value.Shape,
        ["generated:cone-frustum"] = () => Solid.Cone(4, 1.5, 6).Value.Shape,
        ["generated:sphere"] = () => Solid.Sphere(5).Value.Shape,
        ["generated:torus"] = () => Solid.Torus(6, 1.5).Value.Shape,
        ["generated:plate"] = Plate,
        ["generated:tolerant-plate"] = Tolerant,
        ["generated:cavity"] = () => Solid.Box(10, 10, 10).Value.Shape.Cut(Moved(Solid.Box(4, 4, 4).Value.Shape, 3, 3, 3)).Value.Shape,
        ["generated:sphere-cavity"] = () => Solid.Box(12, 12, 12).Value.Shape.Cut(Moved(Solid.Sphere(3).Value.Shape, 6, 6, 6)).Value.Shape,
        ["generated:compound"] = () => BrepBuilder.MakeCompound(Solid.Box(5, 5, 5).Value.Shape, Moved(Solid.Sphere(2).Value.Shape, 9, 2, 2)),
        ["generated:compound-overlapping"] = () => BrepBuilder.MakeCompound(Solid.Box(5, 5, 5).Value.Shape, Moved(Solid.Box(5, 5, 5).Value.Shape, 2.5, 2.5, 0)),
        ["generated:reversed-box"] = () => Solid.Box(6, 6, 6).Value.Shape.Reversed(),
        ["generated:scaled-cylinder"] = Scaled,
        ["generated:prism-31-faces"] = () => Prism(29, 5, 3),
        ["generated:prism-32-faces"] = () => Prism(30, 5, 3),
        ["generated:prism-33-faces"] = () => Prism(31, 5, 3),
        ["generated:mesh-sphere-480"] = () => MeshSphere(13, 20, 6),
        ["generated:mesh-sphere-cut"] = () => MeshSphere(13, 20, 6).Cut(Moved(Solid.Cylinder(1.2, 20).Value.Shape, 0.3, 0.2, -10)).Value.Shape,
    };

    /// <summary>One point's classification, everything a caller can read of it, and its route.</summary>
    public readonly record struct Outcome(Containment State, bool Rejected, bool OnFace, Face Face, string? Undecided, string Route, string? Thrown)
    {
        public bool SameAs(in Outcome other) =>
            State == other.State && Rejected == other.Rejected && OnFace == other.OnFace && Undecided == other.Undecided
            && Route == other.Route && Thrown == other.Thrown && Face.IsDefault == other.Face.IsDefault
            && (Face.IsDefault || Face.IsSameAndOriented(other.Face));

        public override string ToString() =>
            $"{State}{(Rejected ? " rejected" : "")}{(OnFace ? " on a face" : "")}{(Face.IsDefault ? "" : $" face {Face.TShape()?.GetHashCode()}/{Face.Orientation}")}{(Thrown is null ? "" : " threw " + Thrown)}{(Undecided is null ? "" : " undecided: " + Undecided)} route {Route}";
    }

    /// <summary>The point classified by <paramref name="classifier"/>, its route recorded.</summary>
    public static Outcome Classify(SolidClassifier classifier, in Point3D point, double tolerance)
    {
        var route = new List<string>();
        SClassifier.s_route = route;
        try
        {
            classifier.Perform(point, tolerance);
            Containment state = classifier.StateOrUnknown();
            return new Outcome(state, classifier.Rejected(), classifier.IsOnAFace, classifier.Face(),
                state == Containment.Unknown ? classifier.Undecided().Message : null, string.Join(" | ", route), null);
        }
        catch (Exception e)
        {
            return new Outcome(Containment.Unknown, false, false, new Face(), null, string.Join(" | ", route), e.GetType().Name + ": " + e.Message);
        }
        finally
        {
            SClassifier.s_route = null;
        }
    }

    /// <summary>What a comparison found: the points compared, the differences, and what the routes went through.</summary>
    public sealed record Report(int Points, List<string> Differences, int On, int Retried, int Fallback, int Unknown, double SecondsA, double SecondsB);

    /// <summary>
    /// Each point of the shape classified both ways, <paramref name="way"/>(false) then <paramref name="way"/>(true) set on
    /// this thread before each: kept classifiers of each way, and every fifth point new ones too. The caller sets its
    /// switches back afterwards.
    /// </summary>
    public static Report Compare(Shape shape, Action<bool> way, int seed = 1, int cap = 16)
    {
        List<(Point3D Point, double Tolerance)> points = Points(shape, seed, cap);
        var keptA = new SolidClassifier(shape);
        var keptB = new SolidClassifier(shape);
        var differences = new List<string>();
        int on = 0, retried = 0, fallback = 0, unknown = 0;
        var clockA = new System.Diagnostics.Stopwatch();
        var clockB = new System.Diagnostics.Stopwatch();
        for (int i = 0; i < points.Count; i++)
        {
            (Point3D p, double tol) = points[i];
            way(false);
            clockA.Start();
            Outcome a = Classify(keptA, p, tol);
            clockA.Stop();
            way(true);
            clockB.Start();
            Outcome b = Classify(keptB, p, tol);
            clockB.Stop();
            if (!a.SameAs(b) && differences.Count < 20)
            {
                differences.Add($"kept, point {i} ({p.X:R}, {p.Y:R}, {p.Z:R}) tol {tol:R}:\n  first  {a}\n  second {b}");
            }
            on += a.State == Containment.On ? 1 : 0;
            unknown += a.State == Containment.Unknown ? 1 : 0;
            retried += a.Route.Split(" | ").Count(s => s.StartsWith("line ", StringComparison.Ordinal)) > 1 ? 1 : 0;
            fallback += a.Route.Contains("no more lines", StringComparison.Ordinal) ? 1 : 0;

            if (i % 5 == 0)
            {
                way(false);
                Outcome freshA = Classify(new SolidClassifier(shape), p, tol);
                way(true);
                Outcome freshB = Classify(new SolidClassifier(shape), p, tol);
                if (!freshA.SameAs(freshB) && differences.Count < 20)
                {
                    differences.Add($"new, point {i} ({p.X:R}, {p.Y:R}, {p.Z:R}) tol {tol:R}:\n  first  {freshA}\n  second {freshB}");
                }
            }
        }
        return new Report(points.Count, differences, on, retried, fallback, unknown, clockA.Elapsed.TotalSeconds, clockB.Elapsed.TotalSeconds);
    }

    /// <summary>
    /// Points of the shape: on and off its faces along their normals, by its edges and vertices, on the z axis (where
    /// solids of revolution put their apexes and seams) and through its box, each with the tolerance to classify it with.
    /// </summary>
    public static List<(Point3D, double)> Points(Shape shape, int seed, int cap)
    {
        var box = new Box();
        Bounds.Add(shape, ref box);
        if (box.IsVoid || box.IsOpen)
        {
            return [];
        }
        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        double size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
        double fine = 1e-7, coarse = 1e-4 * size;
        double[] offsets = [0, 0.5 * fine, -0.5 * fine, 2 * fine, -2 * fine, coarse, -coarse, 1e-2 * size, -1e-2 * size];
        var random = new Random(seed);
        var points = new List<(Point3D, double)>();
        void Add(in Point3D p) => points.Add((p, points.Count % 3 == 2 ? coarse : fine));
        // A direction off every axis and diagonal, and one across it
        var skew = new Vector3D(0.36, 0.48, 0.8);
        var across = new Vector3D(0.8, -0.6, 0);

        foreach (Shape f in Spread(shape, ShapeKind.Face, cap))
        {
            Face face = ShapeCasts.Face(f);
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!double.IsFinite(u0) || !double.IsFinite(u1) || !double.IsFinite(v0) || !double.IsFinite(v1))
            {
                continue;
            }
            Surface? surface = Tool.Surface(face);
            if (surface is null)
            {
                continue;
            }
            foreach ((double su, double sv) in new[] { (0.5, 0.5), (0.27, 0.71) })
            {
                double u = u0 + su * (u1 - u0), v = v0 + sv * (v1 - v0);
                surface.D1(u, v, out Point3D at, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                Vector3D along = normal.Magnitude > 1e-12 ? normal.Normalized() : skew;
                foreach (double d in offsets)
                {
                    Add(at.Translated(along * d));
                }
            }
        }

        foreach (Shape e in Spread(shape, ShapeKind.Edge, cap))
        {
            Edge edge = ShapeCasts.Edge(e);
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            foreach (double s in new[] { 0.5, 0.23 })
            {
                Point3D at = curve.Value(first + s * (last - first));
                foreach (double d in new[] { 0, 0.5 * fine, 2 * fine, coarse, 1e-2 * size })
                {
                    Add(at.Translated(skew * d));
                    if (d != 0)
                    {
                        Add(at.Translated(across * -d));
                    }
                }
            }
        }

        foreach (Shape v in Spread(shape, ShapeKind.Vertex, cap))
        {
            Point3D at = Tool.Pnt(ShapeCasts.Vertex(v));
            foreach (double d in new[] { 0, 0.5 * fine, 2 * fine, coarse, -coarse, 1e-2 * size })
            {
                Add(at.Translated(skew * d));
            }
        }

        // The z axis, where a cone's apex, a sphere's poles and a revolved seam put the lines' trouble, and the axes' planes
        for (int k = 0; k <= 8; k++)
        {
            double z = z0 + (z1 - z0) * (k / 8.0);
            Add(new Point3D(0, 0, z));
            Add(new Point3D((x0 + x1) / 2, (y0 + y1) / 2, z));
            Add(new Point3D(x0 + (x1 - x0) * 0.25, 0, z));
        }

        // Through the box and past it
        for (int k = 0; k < 24; k++)
        {
            Add(new Point3D(x0 + (x1 - x0) * (random.NextDouble() * 1.6 - 0.3), y0 + (y1 - y0) * (random.NextDouble() * 1.6 - 0.3),
                            z0 + (z1 - z0) * (random.NextDouble() * 1.6 - 0.3)));
        }
        return points;
    }

    // At most `cap` of the shape's sub-shapes of a kind, spread evenly over them
    private static List<Shape> Spread(Shape shape, ShapeKind type, int cap)
    {
        var all = new List<Shape>();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        for (var e = new Explorer(shape, type); e.More(); e.Next())
        {
            if (seen.Add(e.Current()))
            {
                all.Add(e.Current());
            }
        }
        if (all.Count <= cap)
        {
            return all;
        }
        return [.. Enumerable.Range(0, cap).Select(k => all[(int)((long)k * all.Count / cap)])];
    }
}
