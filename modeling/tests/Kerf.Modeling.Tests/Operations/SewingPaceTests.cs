// Lane patch-seam of 0.14.0 (decision 95351): an edge sewn from two that run along one curve at different paces, as an arc and
// the edge of an exact patch of arcs do, comes out as near to its own faces as the edges given; and edges that truly lie
// apart are warned of or refused as before. Every distance is measured here on the solid returned, and volumes are held to
// integrals of the patch's own formula or to closed forms.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

public class SewingPaceTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    // Upright walls round a 40 x 30 box 10 high, their tops arched by up; and the patch over tops arched by over (up if null)
    private static (List<Face> Walls, Face Patch) Roofed(double[] up, Func<Point3D, Point3D> place, double[]? over = null)
    {
        Point3D[] p = [P(0, 0, 10), P(40, 0, 10), P(40, 30, 10), P(0, 30, 10)];
        var walls = new List<Face>();
        Edge Top(int i, double rise)
        {
            Point3D a = p[i], b = p[(i + 1) % 4], m = a + (b - a) * 0.5;
            ModelShape top = rise == 0 ? new Line(place(a), place(b)) : new ThreePointArc(place(a), place(P(m.X, m.Y, m.Z + rise)), place(b));
            return top.Edges()[0];
        }
        for (int i = 0; i < 4; i++)
        {
            Point3D a = p[i], b = p[(i + 1) % 4];
            walls.Add(FillOutline((Edge[])[Top(i, up[i]), .. new Polyline(place(b), place(P(b.X, b.Y, 0)), place(P(a.X, a.Y, 0)), place(a)).Edges()]).Value.Faces()[0]);
        }
        walls.Add(FillOutline(new Polyline([.. p.Select(q => place(P(q.X, q.Y, 0)))], close: true)).Value.Faces()[0]);
        return (walls, Patch.Make(Enumerable.Range(0, 4).Select(i => (IShape)Top(i, (over ?? up)[i]))).Value.Faces()[0]);
    }

    // The volume under the Coons formula of decision 84301, each arc run by the tangent of a quarter of its angle: two
    // meshes of the formula, their error taken out
    private static double Under(double[] up)
    {
        static (double, double) Run(double length, double rise, double t)
        {
            if (rise == 0)
                return (length * t, 0);
            double r = (length * length / 4 + rise * rise) / (2 * rise), a = 4 * Math.Atan((2 * t - 1) * Math.Tan(Math.Asin(length / 2 / r) / 4));
            return (length / 2 + r * Math.Sin(a), r * Math.Cos(a) - r + rise);
        }
        double Mesh(int n)
        {
            Point3D At(int i, int j)
            {
                double u = (double)i / n, v = (double)j / n;
                var (x0, z0) = Run(40, up[0], u);
                var (y1, z1) = Run(30, up[1], v);
                var (x2, z2) = Run(40, up[2], u);
                var (y3, z3) = Run(30, up[3], v);
                return P((1 - v) * x0 + v * x2, (1 - u) * y3 + u * y1, 10 + (1 - v) * z0 + v * z2 + (1 - u) * z3 + u * z1);
            }
            static double Piece(Point3D a, Point3D b, Point3D c) => ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X)) / 2 * (a.Z + b.Z + c.Z) / 3;
            double sum = 0;
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n; j++)
                    sum += Piece(At(i, j), At(i + 1, j), At(i + 1, j + 1)) + Piece(At(i, j), At(i + 1, j + 1), At(i, j + 1));
            return sum;
        }
        double coarse = Mesh(100), fine = Mesh(200);
        return fine + (fine - coarse) / 3;
    }

    // The furthest an edge lies from one of its faces, its curve on the face at the same parameter; and no edge states less
    private static double Furthest(Shape shape)
    {
        double most = 0;
        foreach (var face in shape.SubShapes<Face>())
        {
            var surface = face.ToSurface().Value;
            foreach (var edge in face.SubShapes<Edge>().Where(e => !e.IsDegenerate))
            {
                var (c2, r2) = edge.CurveOnFace(face).Value!.Value;
                Assert.True(edge.TryGetCurve(out var c, out var r));
                double here = 0;
                for (int i = 0; i <= 4000; i++)
                {
                    var uv = c2.Evaluate(r2.Minimum + (r2.Maximum - r2.Minimum) * i / 4000);
                    here = Math.Max(here, c!.Evaluate(r.Minimum + (r.Maximum - r.Minimum) * i / 4000).DistanceTo(surface.Evaluate(uv.X, uv.Y)));
                }
                Assert.True(here <= Math.Max(edge.Tolerance, edge.Vertices().Max(v => v.Tolerance)), $"{here} past {edge.Tolerance}");
                most = Math.Max(most, here);
            }
        }
        return most;
    }

    private static Result<Part> Closed(IEnumerable<Face> faces, double? tolerance = null) =>
        Enclose(faces.Select(f => (IShape)f), tolerance is null ? null : new EncloseOptions { Tolerance = tolerance });

    private static Diagnostic? Raised<T>(Result<T> made) => made.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.SewToleranceRaised);

    [Theory]
    [InlineData(2, 2, 0, 0)]
    [InlineData(2, 1, 3, 1.5)]
    [InlineData(4, 4, 4, 4)]
    [InlineData(5, 0, 5, 0)]
    [InlineData(8, 6, 0, 3)]
    public void Walls_with_arched_tops_and_their_patch_close_at_the_default_tolerance(double a, double b, double c, double d)
    {
        double[] up = [a, b, c, d];
        double cos = Math.Cos(0.7), sin = Math.Sin(0.7);
        foreach (var place in new Func<Point3D, Point3D>[] { p => p, p => P(p.X + 1000, p.Y * cos - p.Z * sin + 300, p.Y * sin + p.Z * cos - 200) })
        {
            var (walls, patch) = Roofed(up, place);
            var made = Closed([.. walls, patch]);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.IsValid);
            // Within the tolerance asked, 1e-6, with the tenth that the check adds; and what is warned of is the fit, not a gap
            Assert.InRange(Furthest(made.Value.Shape), 0, 1e-6 / 1.1);
            if (Raised(made) is { } raised)
                Assert.True(raised.TryGetValue("gap", out double gap) && gap <= 1e-9, $"a gap of {gap}");
            Assert.Equal(Under(up), made.Value.Volume, 1e-3);
        }
    }

    // The patch over arches higher in the middle by off, their ends shared; or the whole patch moved up by off
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Edges_that_truly_lie_apart_are_still_warned_of_or_refused(bool middle)
    {
        foreach (double[] up in new double[][] { [2, 2, 0, 0], [4, 4, 4, 4] })
            foreach (double off in new[] { 5e-7, 8e-7, 9.5e-7, 9.9e-7, 1.1e-6, 1.3e-6, 2e-6, 4e-6, 1e-5, 5e-5 })
            {
                var (walls, patch) = Roofed(up, p => p, middle ? [.. up.Select(u => u == 0 ? 0 : u + off)] : null);
                if (!middle)
                    patch = patch.Located(Placement.Translation(new Vector3D(0, 0, off)));
                var made = Closed([.. walls, patch]);
                string which = $"{string.Join(" ", up)} off by {off}";
                // A tenth over the distance must be within the tolerance asked (decision 3713)
                Assert.True(made.IsSuccess == off < 1e-6 / 1.1, which);
                if (made.IsSuccess)
                {
                    Assert.True(Raised(made) is { } raised && raised.TryGetValue("gap", out double gap) && Math.Abs(gap - off) <= 0.02 * off, which);
                    Assert.True(Furthest(made.Value.Shape) >= 0.98 * off, which);
                }
            }
    }

    [Theory]
    [InlineData(1e-9)]
    [InlineData(1e-8)]
    [InlineData(1e-7)]
    [InlineData(3e-7)]
    public void A_tolerance_finer_than_an_edge_can_state_is_held_to_what_it_can(double tolerance)
    {
        foreach (double[] up in new double[][] { [2, 2, 0, 0], [2, 1, 3, 1.5], [4, 4, 4, 4] })
        {
            var (walls, patch) = Roofed(up, p => p);
            var made = Closed([.. walls, patch], tolerance);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.InRange(Furthest(made.Value.Shape), 0, Math.Max(1e-7, tolerance));
            Assert.Equal(Under(up), made.Value.Volume, 1e-3);
        }
    }

    // A network's edge circles run at another pace than the caps', which start elsewhere: no gap, and none is warned of
    [Theory]
    [InlineData(1, 4)]
    [InlineData(5, 3)]
    [InlineData(5, 4)]
    [InlineData(20, 4)]
    public void A_tube_capped_by_circles_that_start_elsewhere_closes_without_a_warning(double radius, int rails)
    {
        Edge Ring(double z, double start) => ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, z), new Vector3D(Math.Cos(start), Math.Sin(start), 0), new Vector3D(0, 0, 1)), radius)).Value;
        double high = 2 * radius;
        var tube = NetworkSurface.Make(
            new[] { 0, 0.4 * high, high }.Select(z => (IShape)Ring(z, 0)),
            Enumerable.Range(0, rails).Select(i => 2 * Math.PI * i / rails).Select(a => (IShape)new Line(P(radius * Math.Cos(a), radius * Math.Sin(a), 0), P(radius * Math.Cos(a), radius * Math.Sin(a), high)).Edges()[0])).Value;
        var made = Closed([.. tube.Faces(), .. Patch.Make([Ring(0, 0.3)]).Value.Faces(), .. Patch.Make([Ring(high, 0.3)]).Value.Faces()]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(Raised(made));
        Assert.True(made.Value.IsValid);
        Assert.InRange(Furthest(made.Value.Shape), 0, 1e-6 / 1.1);
        double right = Math.PI * radius * radius * high;
        Assert.Equal(right, made.Value.Volume, 1e-8 * right);
    }
}
