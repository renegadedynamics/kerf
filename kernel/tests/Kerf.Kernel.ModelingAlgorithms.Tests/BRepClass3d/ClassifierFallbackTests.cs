// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// The classifier's fallback (decision 2796), where every line the explorer offered failed: lines in 8 fixed and 32
/// spiral directions, one clean line deciding on a solid of analytic faces and three that agree on any other, each line's
/// crossings entering and leaving in turn; then the winding number of a mesh kept within a quarter of the point's proved
/// distance, judged before it is made against its budget; then undecided. Never a wrong side: the review's solids and
/// points, its bitten sphere and hourglass, and points by where no normal is.
/// </summary>
public class ClassifierFallbackTests(ITestOutputHelper output)
{
    private const int In = 3, Out = 4, Undecided = 5;

    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Primitives.Box(x1 - x0, y1 - y0, z1 - z0, new Frame3D(P(x0, y0, z0), Direction3D.UnitZ)).Value.Shape;

    private static Shape Cut(Shape a, Shape b) => BooleanOperations.Cut([a], [b]).Value.Shape;

    private static Shape Fuse(Shape a, Shape b) => BooleanOperations.Fuse([a], [b]).Value.Shape;

    private static bool InBox(Point3D p, double x0, double y0, double z0, double x1, double y1, double z1) =>
        p.X >= x0 && p.X <= x1 && p.Y >= y0 && p.Y <= y1 && p.Z >= z0 && p.Z <= z1;

    // A solid, which points are inside it, the box points are drawn from, and the points near which more are drawn
    private sealed record Known(string Name, Shape Shape, Func<Point3D, bool> Inside, Point3D Lo, Point3D Hi, Point3D[] Features);

    private static Shape Hourglass() =>
        Fuse(Primitives.Cone(4, 0, 6).Value.Shape, Primitives.Cone(0, 4, 6, new Frame3D(P(0, 0, 6), Direction3D.UnitZ)).Value.Shape);

    private static Shape Knife(double angle) =>
        Cut(Box(0, 0, 0, 10, 10, 1),
            Primitives.Box(30, 30, 10, new Frame3D(P(-5, 0, 0), new Direction3D(0, -Math.Sin(angle), Math.Cos(angle)), Direction3D.UnitX)).Value.Shape);

    // The review's fourteen solids: concave edges and corners, a knife edge, a sliver, curved faces meeting planes, apexes,
    // seams, periodic faces both ways, six planes meeting at a point, and a B-spline extrusion
    private static List<Known> Solids()
    {
        var list = new List<Known>
        {
            new("L-corner", Cut(Box(0, 0, 0, 10, 10, 10), Box(5, 5, 5, 11, 11, 11)),
                p => InBox(p, 0, 0, 0, 10, 10, 10) && !InBox(p, 5, 5, 5, 11, 11, 11), P(-1, -1, -1), P(11, 11, 11),
                [P(5, 5, 5), P(5, 5, 7.5), P(5, 7.5, 5), P(10, 10, 5), P(5, 10, 10)]),
            new("crossed-slots", Cut(Cut(Box(0, 0, 0, 10, 10, 10), Box(4, -1, 5, 6, 11, 11)), Box(-1, 4, -1, 11, 6, 5)),
                p => InBox(p, 0, 0, 0, 10, 10, 10) && !InBox(p, 4, -1, 5, 6, 11, 11) && !InBox(p, -1, 4, -1, 11, 6, 5), P(-1, -1, -1), P(11, 11, 11),
                [P(4, 4, 5), P(6, 6, 5), P(4, 6, 5), P(6, 4, 5), P(5, 5, 5), P(4, 0, 5)]),
            new("stairs", Fuse(Fuse(Box(0, 0, 0, 10, 10, 2), Box(0, 0, 0, 2, 10, 10)), Box(0, 0, 0, 10, 2, 10)),
                p => InBox(p, 0, 0, 0, 10, 10, 2) || InBox(p, 0, 0, 0, 2, 10, 10) || InBox(p, 0, 0, 0, 10, 2, 10), P(-1, -1, -1), P(11, 11, 11),
                [P(2, 2, 2), P(2, 2, 6), P(2, 6, 2), P(6, 2, 2)]),
        };

        // A knife edge: a box cut by a plane 2 degrees off its bottom face
        double a = 2 * Math.PI / 180;
        list.Add(new("knife", Knife(a),
            p => InBox(p, 0, 0, 0, 10, 10, 1) && !(p.Z * Math.Cos(a) - p.Y * Math.Sin(a) >= 0 && p.Z * Math.Cos(a) - p.Y * Math.Sin(a) <= 10),
            P(-1, -1, -1), P(11, 11, 2), [P(5, 0, 0), P(0, 0, 0), P(5, 5, 5 * Math.Tan(a))]));
        list.Add(new("sliver", Box(0, 0, 0, 10, 10, 0.01), p => InBox(p, 0, 0, 0, 10, 10, 0.01), P(-1, -1, -1), P(11, 11, 1),
            [P(5, 5, 0.005), P(10, 5, 0.005), P(10, 10, 0.005)]));
        list.Add(new("holed", Cut(Box(-5, -5, 0, 5, 5, 4), Primitives.Cylinder(2, 6, new Frame3D(P(0, 0, -1), Direction3D.UnitZ)).Value.Shape),
            p => InBox(p, -5, -5, 0, 5, 5, 4) && !(p.X * p.X + p.Y * p.Y <= 4), P(-6, -6, -1), P(6, 6, 5),
            [P(2, 0, 0), P(0, 2, 4), P(0, 0, 2), P(Math.Sqrt(2), Math.Sqrt(2), 0)]));
        list.Add(new("bitten", Cut(Primitives.Sphere(4).Value.Shape, Box(0, 0, 0, 5, 5, 5)),
            p => p.X * p.X + p.Y * p.Y + p.Z * p.Z <= 16 && !InBox(p, 0, 0, 0, 5, 5, 5), P(-5, -5, -5), P(5, 5, 5),
            [P(0, 0, 0), P(0, 0, 4), P(4, 0, 0), P(0, 2, 0)]));
        list.Add(new("cone", Primitives.Cone(4, 0, 6).Value.Shape,
            p => p.Z >= 0 && p.Z <= 6 && Math.Sqrt(p.X * p.X + p.Y * p.Y) <= 4 * (6 - p.Z) / 6, P(-5, -5, -1), P(5, 5, 7),
            [P(0, 0, 6), P(0, 0, 0), P(4, 0, 0)]));
        list.Add(new("hourglass", Hourglass(),
            p => (p.Z >= 0 && p.Z <= 6 && Math.Sqrt(p.X * p.X + p.Y * p.Y) <= 4 * (6 - p.Z) / 6)
                 || (p.Z >= 6 && p.Z <= 12 && Math.Sqrt(p.X * p.X + p.Y * p.Y) <= 4 * (p.Z - 6) / 6),
            P(-5, -5, -1), P(5, 5, 13), [P(0, 0, 6)]));
        list.Add(new("torus", Primitives.Torus(5, 1.5).Value.Shape,
            p => { double q = Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5; return q * q + p.Z * p.Z <= 2.25; }, P(-7, -7, -2), P(7, 7, 2),
            [P(6.5, 0, 0), P(5, 0, 1.5), P(3.5, 0, 0), P(5, 0, -1.5), P(0, 6.5, 0)]));
        list.Add(new("bitten torus", Cut(Primitives.Torus(5, 1.5).Value.Shape, Box(4, -1, -3, 8, 1, 0)),
            p => { double q = Math.Sqrt(p.X * p.X + p.Y * p.Y) - 5; return q * q + p.Z * p.Z <= 2.25 && !InBox(p, 4, -1, -3, 8, 1, 0); },
            P(-7, -7, -2), P(7, 7, 2), [P(6.5, 0, 0), P(5, 0, 0), P(4, 1, 0), P(6.5, 1, 0), P(3.5, 0, 0), P(5, -1, -1.2)]));
        list.Add(new("cylinder seam", Primitives.Cylinder(3, 6).Value.Shape,
            p => p.Z >= 0 && p.Z <= 6 && p.X * p.X + p.Y * p.Y <= 9, P(-4, -4, -1), P(4, 4, 7),
            [P(3, 0, 3), P(3, 0, 6), P(3, 0, 0)]));

        // A hexagonal pyramid: six planes meeting at its apex (0, 0, 6), cut from a big box
        Shape pyramid = Box(-10, -10, 0, 10, 10, 20);
        var halves = new List<(Point3D O, Vector3D N)>();
        for (int i = 0; i < 6; i++)
        {
            double t = i * Math.PI / 3 + 0.2;
            var n = new Vector3D(Math.Cos(t) * 6, Math.Sin(t) * 6, 4);
            n /= n.Magnitude;
            var x = new Vector3D(-Math.Sin(t), Math.Cos(t), 0);
            Vector3D y = n.Cross(x);
            Point3D o = P(0, 0, 6);
            halves.Add((o, n));
            var frame = new Frame3D(o.Translated(x * -40).Translated(y * -40), new Direction3D(n.X, n.Y, n.Z), new Direction3D(x.X, x.Y, x.Z));
            pyramid = Cut(pyramid, Primitives.Box(80, 80, 40, frame).Value.Shape);
        }
        list.Add(new("hex pyramid", pyramid, p => InBox(p, -10, -10, 0, 10, 10, 20) && halves.All(h => new Vector3D(h.O, p).Dot(h.N) <= 0),
            P(-6, -6, -1), P(6, 6, 8), [P(0, 0, 6), P(0, 0, 0)]));
        list.Add(SplineExtrusion());
        return list;
    }

    // A wobbly periodic B-spline round the z axis, extruded 4: its inside by a fine polygon of its curve
    private static Known SplineExtrusion()
    {
        Point3D[] points = [.. Enumerable.Range(0, 8).Select(i =>
        {
            double t = i * Math.PI / 4, r = 3 + (i % 2 == 0 ? 0.7 : -0.4);
            return P(r * Math.Cos(t), r * Math.Sin(t), 0);
        })];
        BSplineCurve3D curve = BSplineCurve3D.Interpolate(points, new InterpolationOptions { Periodic = true }).Value;
        Face face = Face.FromWire(Wire.FromEdges([Edge.FromCurve(curve).Value]).Value).Value;
        Shape solid = new global::Kerf.Engine.Construction.Api.ApiMakePrism(face, new Vector3D(0, 0, 4)).Shape();
        const int n = 20_000;
        var polygon = new (double X, double Y)[n];
        double first = curve.FirstParameter, last = curve.LastParameter;
        for (int i = 0; i < n; i++)
        {
            Point3D q = curve.Evaluate(first + (last - first) * i / n);
            polygon[i] = (q.X, q.Y);
        }

        bool InPolygon(double x, double y)
        {
            bool inside = false;
            for (int i = 0, j = n - 1; i < n; j = i++)
            {
                if ((polygon[i].Y > y) != (polygon[j].Y > y)
                    && x < (polygon[j].X - polygon[i].X) * (y - polygon[i].Y) / (polygon[j].Y - polygon[i].Y) + polygon[i].X)
                {
                    inside = !inside;
                }
            }
            return inside;
        }

        Point3D[] features = [.. Enumerable.Range(0, 8).Select(i =>
        {
            Point3D q = curve.Evaluate(first + (last - first) * (i + 0.37) / 8);
            return P(q.X, q.Y, i % 3 == 0 ? 0 : i % 3 == 1 ? 2 : 4);
        })];
        return new("spline extrusion", solid, p => p.Z >= 0 && p.Z <= 4 && InPolygon(p.X, p.Y), P(-4, -4, -1), P(4, 4, 5), features);
    }

    // The review's points: half near a feature, from 1e-6 to 1 away in a random direction, half anywhere in the box; those
    // the truth can't settle (within 1e-6 of the boundary) left out
    private static IEnumerable<Point3D> Points(Known known, int count, int seed)
    {
        var random = new Random(seed);
        for (int i = 0; i < count; i++)
        {
            Point3D p;
            if (i % 2 == 0)
            {
                Point3D f = known.Features[random.Next(known.Features.Length)];
                Vector3D d;
                do
                {
                    d = new Vector3D(random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1, random.NextDouble() * 2 - 1);
                } while (d.Magnitude is < 0.1 or > 1);
                p = f.Translated(d / d.Magnitude * Math.Pow(10, -6 + 6 * random.NextDouble()));
            }
            else
            {
                p = P(known.Lo.X + (known.Hi.X - known.Lo.X) * random.NextDouble(), known.Lo.Y + (known.Hi.Y - known.Lo.Y) * random.NextDouble(),
                      known.Lo.Z + (known.Hi.Z - known.Lo.Z) * random.NextDouble());
            }

            const double e = 1e-6;
            bool inside = known.Inside(p);
            Vector3D[] steps = [new(e, 0, 0), new(-e, 0, 0), new(0, e, 0), new(0, -e, 0), new(0, 0, e), new(0, 0, -e)];
            if (steps.All(v => known.Inside(p.Translated(v)) == inside))
            {
                yield return p;
            }
        }
    }

    [Fact]
    public void The_fallback_never_gives_the_review_points_the_wrong_side()
    {
        int total = 0, undecided = 0;
        var wrong = new List<string>();
        foreach (Known known in Solids())
        {
            int here = 0, unsure = 0;
            foreach (Point3D p in Points(known, 300, 1))
            {
                here++;
                int state = SClassifier.ByFallback(known.Shape, p, 1e-7, out _);
                if (state == Undecided)
                {
                    unsure++;
                }
                else if (state is In or Out && (state == In) != known.Inside(p))
                {
                    wrong.Add($"{known.Name} ({p.X:R}, {p.Y:R}, {p.Z:R}) read {(state == In ? "in" : "out")}");
                }
            }
            output.WriteLine($"{known.Name}: {here} points, {unsure} undecided");
            total += here;
            undecided += unsure;
        }

        Assert.True(wrong.Count == 0, string.Join("; ", wrong));
        Assert.True(total > 4000, $"{total} points");
        Assert.True(undecided <= total / 100, $"{undecided} of {total} undecided");
    }

    // The review of 00656e80d: by an hourglass's waist, 1e-6 from where its cones meet, a line found one of the two
    // crossings there (the other's parameter rounded past the apex) and read the point IN. Its crossings out of turn, the
    // line isn't read
    [Fact]
    public void A_line_missing_a_crossing_by_an_hourglass_waist_isnt_read()
    {
        int state = SClassifier.ByFallback(Hourglass(), P(-9.776206137033436E-07, 5.406880679205923E-07, 6.000000655372627), 1e-7, out _);
        Assert.True(state is Out or Undecided, $"{state}");
    }

    // The review's bitten sphere: a point 3.9e-6 outside the sphere by its seam, read IN by a nearest point found in
    // error before
    [Fact]
    public void A_point_by_a_bitten_spheres_seam_isnt_read_inside()
    {
        Shape bitten = Cut(Primitives.Sphere(4).Value.Shape, Box(0, 0, 0, 5, 5, 5));
        int state = SClassifier.ByFallback(bitten, P(4.0000038907086735, -1.3784297707158712E-05, 2.032688256199527E-05), 1e-7, out _);
        Assert.True(state is Out or Undecided, $"{state}");
    }

    [Theory]
    // A cone's curved side, its base, beyond its apex, and on its axis below the apex, where every explorer's line runs
    // through the apex's vertex
    [InlineData(0, 0, 5.5, In)]
    [InlineData(3, 0, 3, Out)]
    [InlineData(0, 0, 6.5, Out)]
    [InlineData(1, 0, 1, In)]
    [InlineData(0, 0, 4, In)]
    public void A_cone_is_decided_where_no_normal_is(double x, double y, double z, int expected) =>
        Assert.Equal(expected, SClassifier.ByFallback(Primitives.Cone(4, 0, 6).Value.Shape, P(x, y, z), 1e-7, out _));

    // A point the review's third seed left undecided by the knife's edge, 1e-6 from it: every line from it passes an edge
    // or a vertex before it crosses a face, and the mesh to read its winding number would be past its budget. Undecided,
    // and saying why
    [Fact]
    public void An_undecided_point_says_why()
    {
        int state = SClassifier.ByFallback(Knife(2 * Math.PI / 180), P(1.0584752748890913E-06, -3.8740978614491206E-07, -4.6047693248919784E-08),
                                           1e-7, out string? why);
        Assert.True(state is Out or Undecided, $"{state}");
        if (state == Undecided)
        {
            Assert.Contains("of the 40 lines tried from it", why, StringComparison.Ordinal);
        }
    }

    // The reviews of f7c483590, 00656e80d and f476fc251: the winding number's mesh, a quarter of the point's distance from
    // the boundary, has a lower bound on its triangles from the mesher's own steps; past the budget the point is
    // undecided at once, before any mesh is made. Measured by what it allocates, not by the clock: 722 MB once by a cone's
    // apex
    [Theory]
    [InlineData("cone", 3e-5)]
    [InlineData("hourglass", 2.2e-5)]
    [InlineData("holed", 1e-6)]
    public void A_winding_number_past_its_budget_is_undecided_at_once(string name, double offset)
    {
        Known known = Solids().First(k => k.Name == name);
        var direction = new Vector3D(0.31, -0.52, 0.27);
        Point3D near = known.Features[0].Translated(direction / direction.Magnitude * offset);
        long before = GC.GetAllocatedBytesForCurrentThread();
        int state = SClassifier.ByWindingNumber(known.Shape, near, out string? why);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(Undecided, state);
        Assert.Contains("past the 20,000 allowed", why, StringComparison.Ordinal);
        Assert.True(allocated < 5_000_000, $"{allocated} bytes");
    }

    // A B-spline face's triangles have no lower bound the estimate can count, so the spline extrusion 1e-5 from its side
    // is meshed, and the mesher's own budget stops it: undecided, cheaply (4.6 s once)
    [Fact]
    public void A_winding_number_whose_mesh_runs_past_its_budget_is_undecided_cheaply()
    {
        Known known = SplineExtrusion();
        var direction = new Vector3D(0.31, -0.52, 0.27);
        Point3D near = known.Features[0].Translated(direction / direction.Magnitude * 1e-5);
        long before = GC.GetAllocatedBytesForCurrentThread();
        int state = SClassifier.ByWindingNumber(known.Shape, near, out _);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(Undecided, state);
        Assert.True(allocated < 40_000_000, $"{allocated} bytes");
    }

    // The review of f476fc251: the estimate, area over 8 r δ, was 35 times the real count on a holed block, so meshes that
    // fit were skipped, and a fifth of it on a bitten sphere. Now a lower bound from the mesher's own steps: never above an
    // unbudgeted mesh's count, and within a factor of 2 of it on these solids (a B-spline face's triangles aren't counted)
    [Theory]
    [InlineData("holed", 0.01)]
    [InlineData("holed", 0.001)]
    [InlineData("bitten", 0.03)]
    [InlineData("bitten", 0.01)]
    [InlineData("cone", 0.01)]
    [InlineData("hourglass", 0.003)]
    [InlineData("torus", 0.03)]
    [InlineData("bitten torus", 0.03)]
    [InlineData("cylinder seam", 0.001)]
    [InlineData("L-corner", 0.001)]
    [InlineData("spline extrusion", 0.01)]
    public void The_triangles_expected_are_no_more_than_the_mesh_has(string name, double deflection)
    {
        Known known = name == "spline extrusion" ? SplineExtrusion() : Solids().First(k => k.Name == name);
        double expected = SClassifier.ExpectedTriangles(known.Shape, deflection);
        ShapeMesh mesh = known.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5), IsRelative = false, Parallel = false }).Value;
        output.WriteLine($"{name} at {deflection}: expected {expected}, the mesh {mesh.TriangleCount}");
        Assert.True(expected <= mesh.TriangleCount, $"{expected} expected, {mesh.TriangleCount} made");
        if (name != "spline extrusion")
        {
            Assert.True(mesh.TriangleCount <= 2 * expected, $"{expected} expected, {mesh.TriangleCount} made");
        }
    }

    // The review of f476fc251: a mesh whose distance from its surface is a bound sampled from the surface's curvature
    // (an offset surface's) isn't proved within its deflection, so the winding number doesn't read it
    [Fact]
    public void A_mesh_whose_bounds_are_sampled_says_so()
    {
        var basis = new BSplineSurface(new Grid<Point3D>(new Point3D[] { new(0, 0, 0), new(0, 5, 1), new(5, 0, 1), new(5, 5, 0) }, 2, 2),
                                       [0.0, 1.0], [0.0, 1.0], [2, 2], [2, 2], 1, 1);
        Face offset = Face.FromSurface(new OffsetSurface(basis, 0.5)).Value;
        ShapeMesh sampled = offset.Mesh(new MeshOptions { LinearDeflection = 0.01, IsRelative = false }).Value;
        Assert.True(sampled.UnprovenFaces > 0);
        ShapeMesh sphere = Primitives.Sphere(3).Value.Shape.Mesh(new MeshOptions { LinearDeflection = 0.01, IsRelative = false }).Value;
        Assert.Equal(0, sphere.UnprovenFaces);
    }

    // The mesher's own refinement stops at its budget too: the spline extrusion meshed 1e-5 from its surface took 135 MB
    // and 3.3 s before its boundary's triangulation was done and its 12,000 nodes inside were counted
    [Fact]
    public void A_mesh_past_its_budget_stops_before_its_boundary_is_triangulated()
    {
        Shape solid = SplineExtrusion().Shape;
        long before = GC.GetAllocatedBytesForCurrentThread();
        Result<ShapeMesh> mesh = solid.Mesh(new MeshOptions
        {
            LinearDeflection = 1e-5, AngularDeflection = Angle.FromRadians(0.5), IsRelative = false, Parallel = false, MaxTriangles = 20_000,
        });
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(MeshDiagnostics.TooLarge, mesh.Error?.Code);
        Assert.True(allocated < 40_000_000, $"{allocated} bytes");
    }
}
