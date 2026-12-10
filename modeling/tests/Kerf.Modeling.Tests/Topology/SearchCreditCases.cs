// Kernel decision 2852: pairs of shapes of many kinds, each with a reference distance worked out without the kernel, from
// the shapes' own parametrisations: closed forms where the pair has one, else a dense search over both shapes' patches,
// refined to 1e-14. Shared by SearchCreditTests and the lane's probe, which runs them against the kernel before and after.
namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

// A shape's point set as patches over the unit square (a curve's ignores its second parameter, a point's both)
internal sealed record Reference(IReadOnlyList<Func<double, double, Point3D>> Patches)
{
    public static Reference Of(params Func<double, double, Point3D>[] patches) => new(patches);

    public Reference Moved(Vector3D by) => new([.. Patches.Select(p => (Func<double, double, Point3D>)((s, t) => p(s, t).Translated(by)))]);

    // The least distance between two references: each pair of patches sampled on a grid, the nearest few sampled pairs
    // refined by a pattern search over both patches' parameters until its steps are under 1e-14
    public static double Distance(Reference a, Reference b) => Nearest(a, b).Distance;

    // As Distance, with the nearest pair's parameters on its two patches
    public static (double Distance, double[] At) Nearest(Reference a, Reference b)
    {
        const int N = 40;
        double best = double.PositiveInfinity;
        double[] where = [];
        foreach (var pa in a.Patches)
        {
            foreach (var pb in b.Patches)
            {
                var gridA = Grid(pa, N);
                var gridB = Grid(pb, N);
                var candidates = new List<(double D, int I, int J)>();
                for (int i = 0; i < gridA.Length; i++)
                {
                    double least = double.PositiveInfinity;
                    int at = 0;
                    for (int j = 0; j < gridB.Length; j++)
                    {
                        double d = gridA[i].DistanceSquaredTo(gridB[j]);
                        if (d < least)
                        {
                            (least, at) = (d, j);
                        }
                    }

                    candidates.Add((least, i, at));
                }

                candidates.Sort((x, y) => x.D.CompareTo(y.D));
                foreach (var (_, i, j) in candidates.Take(10))
                {
                    double[] x = [(double)(i / (N + 1)) / N, (double)(i % (N + 1)) / N, (double)(j / (N + 1)) / N, (double)(j % (N + 1)) / N];
                    double d = Refine(pa, pb, ref x, 1.0 / N);
                    if (d < best)
                    {
                        (best, where) = (d, x);
                    }
                }
            }
        }

        return (best, where);
    }

    private static Point3D[] Grid(Func<double, double, Point3D> p, int n)
    {
        var grid = new Point3D[(n + 1) * (n + 1)];
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= n; j++)
            {
                grid[i * (n + 1) + j] = p((double)i / n, (double)j / n);
            }
        }

        return grid;
    }

    private static double Refine(Func<double, double, Point3D> pa, Func<double, double, Point3D> pb, ref double[] x, double h0)
    {
        double F(double[] y) => pa(y[0], y[1]).DistanceTo(pb(y[2], y[3]));
        double f = F(x);
        double[] h = [h0, h0, h0, h0];
        for (int iteration = 0; iteration < 400000 && h.Max() > 1e-14; iteration++)
        {
            bool moved = false;
            for (int c = 0; c < 4 && !moved; c++)
            {
                foreach (double sign in new[] { 1.0, -1.0 })
                {
                    var y = (double[])x.Clone();
                    y[c] = Math.Clamp(y[c] + sign * h[c], 0, 1);
                    double fy = F(y);
                    if (fy < f)
                    {
                        (x, f, moved) = (y, fy, true);
                        h[c] *= 1.5;
                        break;
                    }
                }
            }

            for (int c = 0; c < 4 && !moved; c++)
            {
                for (int e = c + 1; e < 4 && !moved; e++)
                {
                    foreach (var (s1, s2) in new[] { (1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0) })
                    {
                        var y = (double[])x.Clone();
                        y[c] = Math.Clamp(y[c] + s1 * h[c], 0, 1);
                        y[e] = Math.Clamp(y[e] + s2 * h[e], 0, 1);
                        double fy = F(y);
                        if (fy < f)
                        {
                            (x, f, moved) = (y, fy, true);
                            break;
                        }
                    }
                }
            }

            if (!moved)
            {
                for (int c = 0; c < 4; c++)
                {
                    h[c] /= 2;
                }
            }
        }

        return f;
    }
}

// A frame: an origin and three orthonormal directions, Y = Z × X
internal readonly record struct Frame(Point3D O, Vector3D X, Vector3D Z)
{
    public Vector3D Y => Z.Cross(X);

    public static Frame Of(Point3D o, Vector3D z, Vector3D towardsX)
    {
        Vector3D zz = z / z.Magnitude;
        Vector3D x = towardsX - zz * towardsX.Dot(zz);
        return new Frame(o, x / x.Magnitude, zz);
    }

    public Frame3D Plane => Frame3D.At(O, X, Z);

    public Point3D At(double x, double y, double z) => O.Translated(X * x + Y * y + Z * z);
}

// One case: two shapes, their references, and how the reference was worked out
internal sealed record CreditCase(string Name, Func<Shape> A, Func<Shape> B, Reference RefA, Reference RefB, double? Closed = null)
{
    public double Truth() => Closed ?? Reference.Distance(RefA, RefB);

    public CreditCase Far(Vector3D by) => new(Name + " far", () => A().Moved(Placement.At(Point3D.Origin.Translated(by))),
                                              () => B().Moved(Placement.At(Point3D.Origin.Translated(by))), RefA.Moved(by), RefB.Moved(by), Closed);
}

internal static class SearchCreditCases
{
    // ---- The shapes, each with its own parametrisation ----

    private static (Func<Shape>, Reference) Box(Frame f, double dx, double dy, double dz)
    {
        Point3D P(double x, double y, double z) => f.At(x * dx, y * dy, z * dz);
        return (() => global::Kerf.Construction.Primitives.Box(dx, dy, dz, f.Plane).Value.Shape,
                Reference.Of((s, t) => P(s, t, 0), (s, t) => P(s, t, 1), (s, t) => P(s, 0, t), (s, t) => P(s, 1, t),
                             (s, t) => P(0, s, t), (s, t) => P(1, s, t)));
    }

    // A cylinder or cone from its base, turned through `turn` degrees from X, with its caps and, part turned, its sides
    private static (Func<Shape>, Reference) Cone(Frame f, double r0, double r1, double h, double turn = 360)
    {
        double w = turn * Math.PI / 180;
        Point3D P(double rho, double u, double z) => f.At(rho * Math.Cos(u), rho * Math.Sin(u), z);
        double R(double t) => r0 + (r1 - r0) * t;
        var patches = new List<Func<double, double, Point3D>>
        {
            (s, t) => P(R(t), w * s, h * t),
            (s, t) => P(r0 * t, w * s, 0),
        };
        if (r1 > 0)
        {
            patches.Add((s, t) => P(r1 * t, w * s, h));
        }

        if (turn < 360)
        {
            patches.Add((s, t) => P(R(t) * s, 0, h * t));
            patches.Add((s, t) => P(R(t) * s, w, h * t));
        }

        return (r0 == r1 ? () => global::Kerf.Construction.Primitives.Cylinder(r0, h, f.Plane, sweepAngle: Angle.FromDegrees(turn)).Value.Shape : () => global::Kerf.Construction.Primitives.Cone(r0, r1, h, f.Plane, sweepAngle: Angle.FromDegrees(turn)).Value.Shape, new Reference(patches));
    }

    private static (Func<Shape>, Reference) Ball(Point3D c, double r) =>
        (() => global::Kerf.Construction.Primitives.Sphere(r, Frame.Of(c, new Vector3D(0, 0, 1), new Vector3D(1, 0, 0)).Plane).Value.Shape,
         Reference.Of((s, t) =>
         {
             double u = 2 * Math.PI * s, v = Math.PI * (t - 0.5);
             return c.Translated(new Vector3D(r * Math.Cos(v) * Math.Cos(u), r * Math.Cos(v) * Math.Sin(u), r * Math.Sin(v)));
         }));

    // A torus, turned through `turn` degrees about its axis and its tube from `from` to `to` degrees; only its torus patch
    private static (Func<Shape>, Reference) Ring(Frame f, double big, double small, double turn = 360, double from = 0, double to = 360) =>
        (() => global::Kerf.Construction.Primitives.Torus(big, small, f.Plane, new global::Kerf.Construction.TorusOptions { MinorStartAngle = Angle.FromDegrees(from), MinorEndAngle = Angle.FromDegrees(to), MajorAngle = Angle.FromDegrees(turn) }).Value.Shape,
         Reference.Of((s, t) =>
         {
             double u = turn * Math.PI / 180 * s, v = (from + (to - from) * t) * Math.PI / 180;
             double rho = big + small * Math.Cos(v);
             return f.At(rho * Math.Cos(u), rho * Math.Sin(u), small * Math.Sin(v));
         }));

    // A shape's one face of a kind, with the shape's first patch (its side)
    private static (Func<Shape>, Reference) FaceOf((Func<Shape> Make, Reference Ref) shape, GeometryKind kind) =>
        (() => shape.Make().Faces().First(f => f.GeometryKind == kind), new Reference([shape.Ref.Patches[0]]));

    // A cylinder's side, radius 1 about z from 0 to 3, with the window x ≥ 0.5, y ≥ 0.05, z in [1, 2] cut out by a box:
    // angles from asin 0.05 to 60° are gone between those heights
    private static (Func<Shape>, Reference) Windowed()
    {
        double t1 = Math.Asin(0.05), t2 = Math.PI / 3;
        Point3D P(double a, double z) => new(Math.Cos(a), Math.Sin(a), z);
        return (() => (global::Kerf.Construction.Primitives.Cylinder(1, 3).Value.Shape - global::Kerf.Construction.Primitives.Box(1.5, 1.95, 1, Frame3D.At(new Point3D(0.5, 0.05, 1), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape)
                    .Faces().First(f => f.GeometryKind == GeometryKind.Cylinder),
                Reference.Of((s, t) => P(t2 + (t1 + 2 * Math.PI - t2) * s, 3 * t), (s, t) => P(t1 + (t2 - t1) * s, t), (s, t) => P(t1 + (t2 - t1) * s, 2 + t)));
    }

    // A cylinder's side, radius 1 about z from 0 to 3, drilled along x by a hole of radius 0.3 at z 1.5; its reference the
    // whole side, seamed at angle π away from the hole (the nearest pairs these cases make are outside the hole)
    private static (Func<Shape>, Reference) Drilled() =>
        (() => (global::Kerf.Construction.Primitives.Cylinder(1, 3).Value.Shape - global::Kerf.Construction.Primitives.Cylinder(0.3, 3, Frame3D.At(new Point3D(-1.5, 0, 1.5), new Vector3D(0, 1, 0), new Vector3D(1, 0, 0))).Value.Shape)
                .Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).OrderByDescending(f => f.Area).First(),
         Reference.Of((s, t) => new Point3D(Math.Cos(2 * Math.PI * s - Math.PI), Math.Sin(2 * Math.PI * s - Math.PI), 3 * t)));

    // A patch facing the side at x ≈ 1.04, its nearest point at height 1.5 + dz on y = 0, just above the hole's rim at 1.8
    private static Point3D[][] Over(double dz) =>
        [.. Enumerable.Range(0, 3).Select(i => Enumerable.Range(0, 3).Select(j =>
            new Point3D(i == 1 && j == 1 ? 1.0 : 1.08, -0.3 + 0.3 * i, 1.5 + dz - 0.3 + 0.3 * j)).ToArray())];

    // A unit sphere with everything at x > 0.2 bitten away by a box; its reference the whole sphere, seamed away from the
    // bite (the nearest pairs these cases make are outside it)
    private static (Func<Shape>, Reference) Bitten() =>
        (() => (global::Kerf.Construction.Primitives.Sphere(1).Value.Shape - global::Kerf.Construction.Primitives.Box(2, 3, 3, Frame3D.At(new Point3D(0.2, -1.5, -1.5), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape)
                .Faces().First(f => f.GeometryKind == GeometryKind.Sphere),
         Reference.Of((s, t) =>
         {
             double u = 2 * Math.PI * s - Math.PI, v = Math.PI * (t - 0.5);
             return new Point3D(Math.Cos(v) * Math.Cos(u), Math.Cos(v) * Math.Sin(u), Math.Sin(v));
         }));

    // A patch 0.05 below the sphere along its normal at angle asin 0.2 less `gap` from −z towards +x, bulging towards it
    private static Point3D[][] Under(double gap)
    {
        double a = Math.Asin(0.2) - gap;
        var n = new Vector3D(Math.Sin(a), 0, -Math.Cos(a));
        Point3D below = Point3D.Origin.Translated(n * 1.05);
        var u = new Vector3D(Math.Cos(a), 0, Math.Sin(a));
        var v = new Vector3D(0, 1, 0);
        return [.. Enumerable.Range(0, 3).Select(i => Enumerable.Range(0, 3).Select(j =>
            below.Translated(u * (0.15 * (i - 1)) + v * (0.15 * (j - 1)) - n * (i == 1 && j == 1 ? 0.02 : -0.02))).ToArray())];
    }

    // A patch facing the cylinder's side at x ≈ 1.04, its nearest point by y = 0.04, short of the window's edge at 0.05
    private static Point3D[][] Facing() =>
        [.. Enumerable.Range(0, 3).Select(i => Enumerable.Range(0, 3).Select(j =>
            new Point3D(i == 1 && j == 1 ? 1.0 : 1.08, -0.26 + 0.3 * i, 1.2 + 0.3 * j)).ToArray())];

    // A Bézier patch by its control grid, evaluated by de Casteljau's algorithm
    private static (Func<Shape>, Reference) Patch(Point3D[][] grid) =>
        (() => global::Kerf.Construction.ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(grid.SelectMany(r => r).ToArray(), grid.Length, grid[0].Length)), checkResult: true).Value,
         Reference.Of((s, t) => Casteljau(grid.Select(row => Casteljau(row, t)).ToArray(), s)));

    private static (Func<Shape>, Reference) Bezier(params Point3D[] poles) =>
        (() => new global::Kerf.Modeling.Bezier(poles).Edge, Reference.Of((s, _) => Casteljau(poles, s)));

    private static (Func<Shape>, Reference) Circle(Frame f, double r) =>
        (() => global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(f.Plane, r)).Value, Reference.Of((s, _) => f.At(r * Math.Cos(2 * Math.PI * s), r * Math.Sin(2 * Math.PI * s), 0)));

    private static (Func<Shape>, Reference) Line(Point3D p, Point3D q) =>
        (() => global::Kerf.Construction.ShapeFactory.Line(p, q).Value, Reference.Of((s, _) => p.Translated(new Vector3D(p, q) * s)));

    private static (Func<Shape>, Reference) Point(Point3D p) => (() => global::Kerf.Construction.ShapeFactory.VertexAt(p), Reference.Of((_, _) => p));

    private static Point3D Casteljau(Point3D[] poles, double t)
    {
        var work = (Point3D[])poles.Clone();
        for (int k = work.Length - 1; k > 0; k--)
        {
            for (int i = 0; i < k; i++)
            {
                work[i] = new Point3D(work[i].X + (work[i + 1].X - work[i].X) * t, work[i].Y + (work[i + 1].Y - work[i].Y) * t,
                                      work[i].Z + (work[i + 1].Z - work[i].Z) * t);
            }
        }

        return work[0];
    }

    // A wavy patch over [x0, x0 + 4] × [y0, y0 + 4] at height z, bulging by `bulge` in its middle
    private static Point3D[][] Wavy(double x0, double y0, double z, double bulge, bool down = false) =>
        [.. Enumerable.Range(0, 4).Select(i => Enumerable.Range(0, 4).Select(j =>
            new Point3D(x0 + 4 * i / 3.0, y0 + 4 * j / 3.0, z + (down ? -1 : 1) * bulge * (i is 1 or 2 ? 1 : 0) * (j is 1 or 2 ? 1 : 0.3)
                        + 0.2 * Math.Sin(i + 2 * j))).ToArray())];

    // z = x² − y² over [−1.2, 1.2]², exactly, as a biquadratic Bézier patch
    private static Point3D[][] Saddle()
    {
        double[] at = [-1.2, 0, 1.2], square = [1.44, -1.44, 1.44];
        return [.. Enumerable.Range(0, 3).Select(i => Enumerable.Range(0, 3).Select(j => new Point3D(at[i], at[j], square[i] - square[j])).ToArray())];
    }

    private static readonly Vector3D Up = new(0, 0, 1), East = new(1, 0, 0), North = new(0, 1, 0);

    private static CreditCase Case(string name, (Func<Shape> Make, Reference Ref) a, (Func<Shape> Make, Reference Ref) b, double? closed = null) =>
        new(name, a.Make, b.Make, a.Ref, b.Ref, closed);

    // ---- The cases ----

    public static IReadOnlyList<CreditCase> All { get; } = Build();

    private static List<CreditCase> Build()
    {
        Frame flat = Frame.Of(Point3D.Origin, Up, East);
        var cases = new List<CreditCase>
        {
            // Planes: face to face, and a tilted box's corner over a face
            Case("plane-plane parallel", Box(flat, 4, 4, 1), Box(Frame.Of(new Point3D(1, 1, 1.05), Up, East), 2, 2, 1), 0.05),
            Case("plane-plane corner", Box(flat, 4, 4, 1),
                 Box(Frame.Of(new Point3D(2, 2, 1.03), new Vector3D(0.3, 0.2, 1), new Vector3D(1, 0.4, 0)), 1, 1, 1)),
            // A cylinder lying on its side over a plate, and leaning against one
            Case("plane-cylinder", Box(flat, 6, 6, 1), Cone(Frame.Of(new Point3D(1, 3, 1.53), East, Up), 0.5, 0.5, 4), 0.03),
            Case("plane-cylinder leaning", Box(flat, 6, 6, 1), Cone(Frame.Of(new Point3D(3, 3, 1.02), new Vector3D(0.4, 0.1, 1), East), 0.7, 0.7, 2)),
            // Two cylinders: parallel, skew at 60°, crossed square, and 0.5° from parallel
            Case("cylinder-cylinder parallel", Cone(flat, 1, 1, 3), Cone(Frame.Of(new Point3D(2.02, 0, 0.5), Up, East), 1, 1, 3), 0.02),
            Case("cylinder-cylinder skew", Cone(Frame.Of(new Point3D(0, -2, 0), North, East), 0.6, 0.6, 4),
                 Cone(Frame.Of(new Point3D(-1.2 * Math.Cos(Math.PI / 3), -1.2 * Math.Sin(Math.PI / 3), 1.24), new Vector3D(Math.Cos(Math.PI / 3), Math.Sin(Math.PI / 3), 0), Up), 0.6, 0.6, 2.4), 0.04),
            Case("cylinder-cylinder crossed", Cone(Frame.Of(new Point3D(-2, 0, 0), East, Up), 0.5, 0.5, 4),
                 Cone(Frame.Of(new Point3D(0, -2, 1.01), North, Up), 0.5, 0.5, 4), 0.01),
            Case("cylinder-cylinder near parallel", Cone(flat, 1, 1, 4),
                 Cone(Frame.Of(new Point3D(2.05, 0, 0), new Vector3D(Math.Sin(0.5 * Math.PI / 180), 0, Math.Cos(0.5 * Math.PI / 180)), North), 1, 1, 4)),
            // A sphere against a sphere, a cylinder, a cone, a torus and a Bézier patch
            Case("sphere-sphere", Ball(Point3D.Origin, 1), Ball(new Point3D(1.3, 1.1, 0.7), 0.6), Math.Sqrt(1.3 * 1.3 + 1.1 * 1.1 + 0.7 * 0.7) - 1.6),
            Case("sphere-cylinder", Ball(new Point3D(0, 1.84, 1.5), 0.8), Cone(flat, 1, 1, 3), 0.04),
            Case("sphere-cone", Ball(new Point3D(1.4, 0.3, 1.2), 0.5), Cone(flat, 1.5, 0.4, 3)),
            Case("sphere-torus", Ball(new Point3D(0, 0, 0.9), 0.6), Ring(flat, 1.5, 0.4)),
            Case("sphere-bezier", Ball(new Point3D(2, 2, 1.4), 0.5), Patch(Wavy(0, 0, 0, 0.6))),
            // A cone tilted by a cylinder
            Case("cone-cylinder", Cone(Frame.Of(new Point3D(2.6, 0.2, 0), new Vector3D(-0.3, 0.1, 1), East), 1.2, 0.3, 3), Cone(flat, 1, 1, 3)),
            // A torus tilted 20° over a plate, its lowest point 0.05 above it, and two tori side by side
            Case("torus-plane", Box(flat, 8, 8, 1),
                 Ring(Frame.Of(new Point3D(4, 4, 1 + 0.05 + 0.4 + 1.5 * Math.Sin(20 * Math.PI / 180)), new Vector3D(Math.Sin(20 * Math.PI / 180), 0, Math.Cos(20 * Math.PI / 180)), North), 1.5, 0.4), 0.05),
            Case("torus-torus", Ring(flat, 1.5, 0.4), Ring(Frame.Of(new Point3D(3.83, 0.4, 0.3), new Vector3D(0.2, 0.1, 1), East), 1.5, 0.4)),
            // Bézier patches: facing, against a cylinder
            Case("bezier-bezier", Patch(Wavy(0, 0, 0, 0.5)), Patch(Wavy(0.3, 0.2, 1.4, 0.5, down: true))),
            Case("bezier-cylinder", Patch(Wavy(0, 0, 0, 0.5)), Cone(Frame.Of(new Point3D(-1, 2, 1.25), East, Up), 0.4, 0.4, 6)),
            // A saddle (z = x² − y², a Bézier patch) under a cylinder lying along y, 1.2 above it: across the saddle's middle
            // the distance has a local most (the patch curves up towards the axis faster than it can follow), so its two
            // nearest pairs are off the middle, at x = ±√0.7, and a box over the middle isn't convex: the case a bound
            // that left out the distance's second derivative gets wrong
            Case("saddle-cylinder", Patch(Saddle()), Cone(Frame.Of(new Point3D(0, -2, 1.2), North, East), 0.5, 0.5, 4), Math.Sqrt(0.95) - 0.5),
            // The review of feature/search-credit: a whole sphere round a torus face (either way round, and part turned), and
            // a small ball on the axis of a torus face cut in v. The sphere's closed form isn't proved there (the torus is
            // inside the ball; the centre is on the axis, its extrema not worked out), and its unproved figure, the limit
            // less the tolerance, was taken as a floor when combined with the core's search
            Case("sphere round a torus", FaceOf(Ball(new Point3D(0.3, 0.2, 0.5), 2), GeometryKind.Sphere), FaceOf(Ring(flat, 1, 0.3), GeometryKind.Torus)),
            Case("torus in a sphere", FaceOf(Ring(flat, 1, 0.3), GeometryKind.Torus), FaceOf(Ball(new Point3D(0.3, 0.2, 0.5), 2), GeometryKind.Sphere)),
            Case("sphere round a part torus", FaceOf(Ball(new Point3D(0.3, 0.2, 0.5), 2), GeometryKind.Sphere),
                 FaceOf(Ring(Frame.Of(Point3D.Origin, Up, new Vector3D(-1, -0.2, 0)), 1, 0.3, turn: 120), GeometryKind.Torus)),
            Case("ball on a cut torus's axis", FaceOf(Ball(new Point3D(0, 0, 0.1), 0.2), GeometryKind.Sphere),
                 FaceOf(Ring(flat, 1, 0.4, from: -120, to: 120), GeometryKind.Torus)),
            // A cylinder's side with a window cut out of it (x ≥ 0.5, y ≥ 0.05, z from 1 to 2) and a patch facing it whose
            // nearest pair is inside the side just short of the window's edge: boxes there straddle the trim
            Case("patch by a cylinder's window", Windowed(), Patch(Facing())),
            // The re-review's: a cylinder's side drilled across by a hole of radius 0.3 at z 1.5 (its rim a B-spline pcurve,
            // curved in the side's parameters) and a patch whose nearest point is just above the rim, inside the side; and a
            // patch below a sphere with a box bitten out of it, its nearest point just short of the bite
            Case("patch over a drilled cylinder's rim", Patch(Over(0.3005)), Drilled()),
            Case("patch nearer a drilled cylinder's rim", Patch(Over(0.302)), Drilled()),
            Case("patch under a bitten sphere", Patch(Under(0.01)), Bitten()),
            // Edges and vertices against them
            Case("bezier edge-bezier face", Bezier(new Point3D(0, 1, 1.6), new Point3D(1.5, 2, 0.3), new Point3D(3, 1.5, 1.4), new Point3D(4, 3, 1.2)), Patch(Wavy(0, 0, 0, 0.5))),
            Case("circle-torus", Circle(Frame.Of(new Point3D(0, 0, 0.47), Up, East), 1.5), Ring(flat, 1.5, 0.4), 0.07),
            Case("line-cone", Line(new Point3D(-2, 1.33, 1), new Point3D(2, 1.33, 2)), Cone(flat, 1.5, 0.4, 3)),
            Case("bezier edge-sphere", Bezier(new Point3D(-1, -1.2, 0), new Point3D(0, -0.9, 0.4), new Point3D(1, -1.4, 0.2)), Ball(Point3D.Origin, 0.8)),
            Case("circle-bezier edge", Circle(Frame.Of(new Point3D(0, 0, 0), new Vector3D(0.2, 1, 0.1), East), 1),
                 Bezier(new Point3D(-1, 0.6, 1.2), new Point3D(0, 0.2, 0.9), new Point3D(1.1, 0.5, 1.3))),
            Case("vertex-bezier face", Point(new Point3D(2.1, 1.9, 1.3)), Patch(Wavy(0, 0, 0, 0.5))),
            Case("vertex-torus", Point(new Point3D(0.2, 0.1, 0.3)), Ring(flat, 1.5, 0.4)),
            Case("vertex-bezier edge", Point(new Point3D(0.4, 0.1, 0.6)), Bezier(new Point3D(-1, 0, 0), new Point3D(0, 0.4, 0.3), new Point3D(1, -0.2, 0.1), new Point3D(2, 0.5, 0))),
            // Trimmed faces whose nearest point is on a boundary: a part-turned cylinder's cut edge over a plate, a sphere
            // by a box's edge, and a patch's edge by a sphere
            Case("trimmed cylinder's cut", Box(flat, 6, 6, 1), Cone(Frame.Of(new Point3D(2, 3, 1.2), East, new Vector3D(0, 1, 1)), 0.7, 0.7, 2, 150)),
            Case("sphere by a box's edge", Box(flat, 2, 2, 2), Ball(new Point3D(2.3, 1, 2.3), 0.4), Math.Sqrt(0.18) - 0.4),
            Case("patch's edge by a sphere", Patch(Wavy(0, 0, 0, 0.5)), Ball(new Point3D(-0.5, 2, 0.4), 0.3)),
            // Near tangent and touching
            Case("touching spheres", Ball(Point3D.Origin, 1), Ball(new Point3D(1.5, 0, 0), 0.5), 0),
            Case("cylinder on a plate", Box(flat, 6, 6, 1), Cone(Frame.Of(new Point3D(1, 3, 1.500001), East, Up), 0.5, 0.5, 4), 1e-6),
            Case("near tangent patches", Patch(Wavy(0, 0, 0, 0.5)), Patch(Wavy(0, 0, 0.05, 0.5))),
        };

        // Far from the origin: a few of the kinds moved 1e4 away
        var far = new Vector3D(1e4, -1e4, 0.7e4);
        foreach (string name in new[] { "cylinder-cylinder skew", "sphere-bezier", "bezier-bezier", "vertex-bezier edge", "torus-plane", "cone-cylinder" })
        {
            cases.Add(cases.Single(c => c.Name == name).Far(far));
        }

        return cases;
    }
}
