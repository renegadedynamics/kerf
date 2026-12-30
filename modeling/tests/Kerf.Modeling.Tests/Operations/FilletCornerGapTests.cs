// Two rounds that meet at a corner and touch the upright edge there at heights a little apart (kernel decision 86501,
// placeholder). A gap of 10 to about 30 times the fit tolerance was refused, or built with a face too many.
namespace Kerf.Modeling.Tests;

using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class FilletCornerGapTests
{
    private const double Half = 5;

    // A square block, h = 5 from its middle to a side, whose top is z = 10 + 0.2 (x-h) + (0.2 + tilt) (y-h) - 0.01 (x-h)^2
    // - 0.01 (y-h)^2: with no tilt the corner at (h, h) is symmetric and its two rounds touch the upright edge at one height; with
    // a tilt they are about tilt x radius apart. The sides are extrusions of the top's outline, or planes 4 from the middle
    internal static Part Block(double tilt, bool flatSides)
    {
        double[] x = [-Half, 0, Half], xx = [Half * Half, -Half * Half, Half * Half]; // the blossoms of x and x^2
        double h = flatSides ? 4 : Half;
        var poles = new Point3D[9];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                double Fall(int k) => 0.01 * (xx[k] - 2 * h * x[k] + h * h);
                poles[3 * i + j] = new(x[i], x[j], 10 + 0.2 * (x[i] - h) + (0.2 + tilt) * (x[j] - h) - Fall(i) - Fall(j));
            }
        }
        var top = new global::Kerf.Engine.Construction.Api.MakeFace(new BezierSurface(new Grid<Point3D>(poles, 3, 3)), 1e-7).Face();
        Part prism = Extrude((Sketch)top, 10, new ModelExtrudeOptions { Direction = new Vector3D(0, 0, -1) }).Value;
        return flatSides ? prism.Intersect(new Box(8, 8, 60)).Value : prism;
    }

    internal static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> Round(Part block, double radius, double tolerance, bool flatSides)
    {
        double half = flatSides ? 4 : Half;
        var edges = block.Edges().Where(e => e.PositionAt(0.5) is var c && c.Z > 5
            && ((Math.Abs(c.X - half) < 1e-6 && Math.Abs(c.Y) < 2) || (Math.Abs(c.Y - half) < 1e-6 && Math.Abs(c.X) < 2))).ToList();
        Assert.Equal(2, edges.Count);
        return FilletOperations.Fillet((global::Kerf.Topology.Shape)block, edges.Select(e => new EdgeFillet((global::Kerf.Topology.Edge)e, radius)),
                                       new FilletOptions { Tolerances = new FilletTolerances { Approximation3D = tolerance } });
    }

    // How far the new faces near a corner are from a ball of radius r that rests on two of the body's own faces, with nothing taken
    // from the fillet but its points and normals (or on two of rests: the body's faces carried on past their edges, for a ball that
    // rests on a face beyond where another cuts it off). A filled patch in place of the corner stands off by a tenth of the radius or more
    internal static double OffTheBall(Part before, Part after, Point3D corner, double r, IEnumerable<Face>? rests = null)
    {
        var own = before.Faces().ToList();
        var carried = rests?.ToList() ?? own;
        double worst = 0;
        int seen = 0;
        foreach (Face face in after.Faces())
        {
            var near = face.Tessellate(r * 0.05).Value.Vertices.Where(p => p.DistanceTo(corner) < 3 * r).ToList();
            if (own.Any(o => near.All(p => o.DistanceTo(p) < 1e-5))) continue; // a face of the body, cut back
            for (int k = 0; k < near.Count; k += Math.Max(1, near.Count / 40))
            {
                var n = face.NormalAt(near[k]);
                double Off(int side) => carried.Select(o => Math.Abs(o.DistanceTo(near[k] + side * r * new Vector3D(n.X, n.Y, n.Z)) - r)).Order().ElementAt(1);
                worst = Math.Max(worst, Math.Min(Off(-1), Off(1)));
                seen++;
            }
        }
        Assert.True(seen > 20, "nothing was looked at");
        return worst;
    }

    [Theory]
    [InlineData(10.5e-6, 1e-6, 1)]
    [InlineData(12e-6, 1e-6, 0.5)]
    [InlineData(15e-6, 1e-6, 2)]
    [InlineData(25e-6, 1e-6, 1)]
    [InlineData(12e-5, 1e-5, 1)]
    [InlineData(20e-5, 1e-5, 0.5)]
    [InlineData(15e-4, 1e-4, 2)]
    [InlineData(0, 1e-6, 1)] // the same corner either side of the band
    [InlineData(5e-6, 1e-6, 1)]
    [InlineData(1e-3, 1e-6, 1)]
    public void Two_rounds_a_little_apart_on_the_upright_edge_meet_in_a_miter(double gap, double tolerance, double radius)
    {
        foreach (bool flatSides in new[] { false, true })
        {
            Part block = Block(gap / radius, flatSides);
            var made = Round(block, radius, tolerance, flatSides);
            Assert.True(made.IsSuccess, made.Error?.Message);
            var after = new Part(made.Value.Shape);
            double half = flatSides ? 4 : Half;
            Assert.Equal(8, after.Faces().Count);
            Assert.InRange(OffTheBall(block, after, new(half, half, 10), radius), 0, 0.01 * radius);
        }
    }

    // Counted from the rolling ball itself, without Kerf's fillets: the envelope of the balls resting on the top and a side. The
    // corner built with a patch took off 0.0057 mm^3 too little, and nothing said so
    [Theory]
    [InlineData(true, 5.481773)]
    [InlineData(false, 6.924718)]
    public void The_miter_takes_off_the_counted_volume(bool flatSides, double counted)
    {
        Part block = Block(12e-6, flatSides);
        var made = Round(block, 1, 1e-6, flatSides);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(counted, block.Volume - new Part(made.Value.Shape).Volume, 2e-5);
    }

    // A block under z = 10 + 0.08 x (10 - x), with a top edge and the upright edge at its end rounded. The contact line of the round
    // along the top is as long as the block, and the upright round crosses it twice, close together at its end: past about 30 radii
    // both were missed, and a patch standing off by up to a quarter of the radius was put there. What the rounds take off grows evenly
    // with the depth, so two short blocks, right before, give the figure for a long one
    [Theory]
    [InlineData(0.3)]
    [InlineData(0.5)]
    [InlineData(1)]
    public void A_corner_at_the_end_of_a_long_edge_is_not_patched(double radius)
    {
        double at8 = Off(8, radius), at10 = Off(10, radius);
        foreach (double depth in new[] { 20.0, 50, 80, 400 })
        {
            Assert.Equal(at10 + (depth - 10) * (at10 - at8) / 2, Off(depth, radius), 1e-4 * depth);
        }

        double Off(double depth, double r)
        {
            Part block = LongBlock(depth);
            var edges = block.Edges().Where(e => e.PositionAt(0.5) is var c && Math.Abs(c.X - 10) < 1e-6
                && (Math.Abs(c.Z - 10) < 1e-6 || Math.Abs(c.Y - Front(block)) < 1e-6 && c.Z > 1)).ToList();
            Assert.Equal(2, edges.Count);
            var made = Fillet(block, edges, r, new ModelFilletOptions { Tolerance = 1e-6 });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(8, made.Value.Faces().Count);
            var rests = Rests(depth);
            Assert.InRange(OffTheBall(block, made.Value, new(10, Front(block), 10), r, rests), 0, 0.01 * r);
            return block.Volume - made.Value.Volume;
        }
    }

    // The block's walls and top, each carried on past the others
    private static IEnumerable<Face> Rests(double depth) =>
        [.. LongBlock(depth, 5).Faces().Where(f => Math.Abs(f.NormalAt(f.Center()).Z) > 0.5),
         .. Extrude(FillOutline(new Polyline([new(0, 0, -20), new(0, 0, 40), new(10, 0, 40), new(10, 0, -20)], true)).Value, depth).Value.Faces()];

    private static double Front(Part block) => block.Bounds(false).Value.Minimum.Y;

    internal static Part LongBlock(double depth, double wider = 0)
    {
        double a = -wider, b = 10 + wider, foot = 10 + 0.08 * a * (10 - a);
        Point3D P(double x, double z) => new(x, 0, z);
        var outline = FillOutline(new IShape[] { new Bezier(P(a, foot), P(5, foot + (0.8 - 0.16 * a) * (5 - a)), P(b, foot)), new Line(P(b, foot), P(b, 0)),
                                                 new Line(P(b, 0), P(a, 0)), new Line(P(a, 0), P(a, foot)) }).Value;
        return Extrude(outline, depth).Value;
    }

    // A box under a cylinder has four corners alike, so rounds of two sizes take the same off each. At one of them the contact line,
    // a circle in the wall, starts again just short of the crossing, which was lost there, and a patch was put in
    [Theory]
    [InlineData(1, 1.5)]
    [InlineData(1.5, 1)]
    [InlineData(1, 1)]
    public void Alike_corners_under_a_cylinder_are_rounded_alike(double alongArc, double alongStraight)
    {
        var body = new Box(16, 38, 60).Intersect((Part)(Placement.Translation(0, 0, -60) * Placement.Rotation(Angle.FromDegrees(90), default, default) * new Cylinder(80, 200))).Value;
        var taken = new List<double>();
        foreach (var corner in body.Vertices().Where(v => v.Center().Z > 0).ToList())
        {
            var at = corner.Center();
            var top = body.Edges().Where(e => e.Vertices().Any(v => v.IsSame(corner)) && e.PositionAt(0.5).Z > at.Z - 1).ToList();
            Assert.Equal(2, top.Count);
            var made = FilletOperations.Fillet((global::Kerf.Topology.Shape)body, top.Select(e => new EdgeFillet((global::Kerf.Topology.Edge)e,
                Math.Abs(e.PositionAt(0.5).X) < 1 ? alongArc : alongStraight)), new FilletOptions { Tolerances = new FilletTolerances { Approximation3D = 1e-6 } });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var after = new Part(made.Value.Shape);
            Assert.Equal(body.Faces().Count + 2, after.Faces().Count);
            taken.Add(body.Volume - after.Volume);
        }
        Assert.Equal(4, taken.Count);
        Assert.InRange(taken.Max() - taken.Min(), 0, 1e-4);
    }

    // A cylinder of 10.9 cut by a plane leaning 3 degrees: rounds of 2.5 on the cut's upright edge and the rim end on different edges
    // at the corner, where the patch put in was 0.7 of the radius off the ball. No way to build it is known here, so it's refused; the
    // pair whose patch lies on the ball builds (decision 86505)
    [Fact]
    public void A_patch_off_the_ball_is_refused_and_one_on_it_is_kept()
    {
        Part body = new Cylinder(10.9, 47.8) - (Part)(Placement.Rotation(default, Angle.FromDegrees(3), default) * Placement.Translation(58.4, 0, 0) * new Box(100, 100, 100));
        foreach (var corner in body.Vertices().Where(v => v.Center().Z > 20).ToList())
        {
            var edges = body.Edges().Where(e => e.Vertices().Any(v => v.IsSame(corner))).ToList();
            Assert.Equal(3, edges.Count);
            var results = Enumerable.Range(0, 3).Select(k => Fillet(body, edges.Where((_, i) => i != k), 2.5)).ToList();
            Assert.Single(results, r => !r.IsSuccess);
            Assert.Equal([body.Faces().Count + 2, body.Faces().Count + 4], results.Where(r => r.IsSuccess).Select(r => r.Value.Faces().Count).Order());
        }
    }

    // What two chamfers take off grows evenly with the tilt; at 0.005 another construction stood in for the corner and took 0.0009
    // too little, without a word
    [Fact]
    public void Two_chamfers_take_off_evenly_more_as_the_top_tilts()
    {
        double Off(double tilt)
        {
            Part block = Block(tilt, flatSides: false);
            var edges = block.Edges().Where(e => e.PositionAt(0.5) is var c && c.Z > 5
                && ((Math.Abs(c.X - Half) < 1e-6 && Math.Abs(c.Y) < 2) || (Math.Abs(c.Y - Half) < 1e-6 && Math.Abs(c.X) < 2))).ToList();
            return block.Volume - Chamfer(block, edges, 1).Value.Volume;
        }
        Assert.Equal(Off(0.003) + (Off(0.01) - Off(0.003)) * 2 / 7, Off(0.005), 2e-5);
    }

    // Slabs under a surface fitted in patches with creases between. Where the walk of a round ends on the corner it is known to about
    // 5e-4 only, and the two contacts there are 2e-5 to 2e-4 apart: they are taken as one point (decision 86506). At the default
    // tolerance the corner had a patch too many
    [Theory]
    [InlineData("bump-7x7-creased", 0.1, new[] { 2, 5 }, 799.95653, 1e-4)]
    [InlineData("bump-6x6-creased", 0.75, new[] { 5, 8 }, 797.50722, 1e-4)]
    [InlineData("dome-4x4-creased", 0.1, new[] { 2, 5, 8, 10 }, 799.97755, 1e-4)]
    public void Contacts_nearer_than_their_own_tolerance_are_one_point(string body, double radius, int[] rounded, double volume, double within)
    {
        Part slab = new(Importers.ImportBrep(Path.Combine(AppContext.BaseDirectory, "Reference", "Fillets", body + ".brep")).Value.Solids().Single());
        var edges = slab.Edges();
        var made = Fillet(slab, rounded.Select(i => edges[i]), radius);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(6 + rounded.Length, made.Value.Faces().Count);
        Assert.Equal(volume, made.Value.Volume, within);
    }

    private static Part Read(string body) =>
        new(Importers.ImportBrep(Path.Combine(AppContext.BaseDirectory, "Reference", "Fillets", body + ".brep")).Value.Solids().Single());

    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> RoundEach(Part body, double tolerance, params EdgeFillet[] edges) =>
        FilletOperations.Fillet((global::Kerf.Topology.Shape)body, edges, new FilletOptions { Tolerances = new FilletTolerances { Approximation3D = tolerance } });

    // All three edges of a triangle on a hull of seven points: at 0.0589 the mitre at its corner of three edges was mended, and OCCT's
    // blends at its two corners of six edges came with it, 0.2 of the radius off, where the fillet had been refused (decision 86508).
    // They can't be mitred (decision 87302): one of the rounds ends in a patch there alone too
    [Fact]
    public void A_mended_miter_does_not_let_through_a_wrong_corner_of_six_edges()
    {
        Part hull = Read("hull-7");
        var loop = hull.Faces().Where(f => f.Edges().Count >= 3).ElementAt(1).Edges();
        Assert.Equal(3, loop.Count);
        double r = 0.01 * loop.Min(e => e.Length);
        Assert.Equal(0.058878, r, 1e-6);
        var made = RoundEach(hull, 1e-5 * r, [.. loop.Select(e => new EdgeFillet((global::Kerf.Topology.Edge)e, r))]);
        Assert.False(made.IsSuccess);
        Assert.StartsWith("fillet.", made.Error!.Code.ToString(), StringComparison.Ordinal);
        Assert.Contains("the patch that fills the corner is about", made.Error.Message, StringComparison.Ordinal);
    }

    // The patch where one of two big rounds ends alone was 0.73 of the radius off (0.10 off the round's own cylinder on the hull): no mitre of
    // them is right either (decisions 86505, 87306), and the refusal says why
    [Theory]
    [InlineData("cone-cut-tilted", 3, 7.969010038750083, 5, 10.359713050375108, 1.0, 5.7e-6)]
    [InlineData("hull-7", 5, 0.7060162664743919, 10, 0.7060162664743919, 1.0, 1.34e-6)]
    public void Patches_at_one_round_are_checked(string body, int first, double r1, int second, double r2, double widens, double tolerance)
    {
        Part part = Read(body);
        var edges = part.Edges();
        EdgeFillet Of(int edge, double r) => new((global::Kerf.Topology.Edge)edges[edge], r) { EndRadius = widens == 1 ? null : r * widens };
        var refused = RoundEach(part, tolerance, Of(first, r1), Of(second, r2));
        Assert.False(refused.IsSuccess);
        Assert.Contains(refused.Diagnostics, d => d.Message.Contains("off what a ball rolling along the edges leaves, and this case can't be built yet. A smaller radius helps only where", StringComparison.Ordinal));
        Assert.True(RoundEach(part, tolerance, Of(first, r1 / 20), Of(second, r2 / 20)).IsSuccess);
    }

    // Two rounds that widen by 1.4 along their edges, whose corner's patch was 3.9 of the radius off: their mitre now (decision 87306). Every
    // point of each round near the corner has a ball, of a radius that round has, that touches it and rests on the two faces beside its edge. The
    // big round goes on past its edge's end as far as the mitre, where its radius keeps growing as it did: up to 1.45 (decision 81125)
    [Fact]
    public void Widening_rounds_meet_in_the_miter()
    {
        Part part = Read("two-cylinders");
        var edges = part.Edges();
        const double small = 0.038278160668992915, big = 0.07655632133798583, widens = 1.4;
        var made = RoundEach(part, 2.5e-7, new((global::Kerf.Topology.Edge)edges[7], small) { EndRadius = small * widens },
                                           new((global::Kerf.Topology.Edge)edges[8], big) { EndRadius = big * widens });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Part after = new(made.Value.Shape);
        var corner = edges[7].Vertices().Single(v => edges[8].Vertices().Any(w => w.IsSame(v))).Position;
        var rests = new[] { (Edge: edges[7], R: small), (Edge: edges[8], R: big) }
            .Select(e => (Faces: part.Faces().Where(f => f.Edges().Any(g => g.IsSame(e.Edge))).ToList(), e.R)).ToList();
        int seen = 0;
        foreach (Face face in after.Faces())
        {
            var near = face.Tessellate(small * 0.05).Value.Vertices.Where(p => p.DistanceTo(corner) < 5 * big).ToList();
            if (part.Faces().Any(o => near.All(p => o.DistanceTo(p) < 1e-5))) continue; // a face of the body, cut back
            for (int k = 0; k < near.Count; k += Math.Max(1, near.Count / 60))
            {
                var n = face.NormalAt(near[k]);
                double off = rests.SelectMany(r => Enumerable.Range(0, 101).Select(i => r.R * (0.99 + 0.46 * i / 100)).SelectMany(q => new[] { -q, q })
                                                             .Select(q => r.Faces.Max(f => Math.Abs(FromSurface(f, near[k] + q * new Vector3D(n.X, n.Y, n.Z)) - Math.Abs(q))) / Math.Abs(q))).Min();
                Assert.InRange(off, 0, 0.01);
                seen++;
            }
        }
        Assert.True(seen > 60);
    }

    // The distance to a face's plane or cylinder, carried on past the face
    private static double FromSurface(Face face, Point3D p)
    {
        var surface = new global::Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor((global::Kerf.Topology.Face)face);
        if (surface.GetType() == SurfaceKind.Cylinder)
        {
            var cylinder = surface.Cylinder();
            return Math.Abs(new Vector3D(cylinder.Origin, p).Cross(new Vector3D(cylinder.Axis.Direction)).Magnitude - cylinder.Radius);
        }
        return Math.Abs(new Vector3D(surface.Plane().Origin, p).Dot(new Vector3D(surface.Plane().Axis.Direction)));
    }

    // An upright edge 1,000 radii long beside a round half as big: the right mitre, found on the shorter stretches, not the patch
    [Fact]
    public void A_corner_at_the_end_of_a_thousand_radii_is_a_miter()
    {
        Part part = Read("long-thin-notched");
        var edges = part.Edges();
        var made = RoundEach(part, 1.13e-7, new EdgeFillet((global::Kerf.Topology.Edge)edges[20], 0.011276567197967092),
                          new EdgeFillet((global::Kerf.Topology.Edge)edges[21], 0.022553134395934184));
        Assert.True(made.IsSuccess, made.Error?.ToString());
        Assert.Equal(part.Faces().Count + 2, new Part(made.Value.Shape).Faces().Count);
    }

    // Two chamfers a and b along the top of a cube take off (a^2 + b^2) L / 2 less what they share, a^2 b / 2 - a^3 / 6. Contacts a
    // few 1e-4 apart were joined at the first chamfer's, which the second cuts away or not, by their order: a fifth of a off (decision 86507)
    [Theory]
    [InlineData(0.0014, 0.0018, false)]
    [InlineData(0.0014, 0.0018, true)]
    [InlineData(0.002, 0.0026, false)]
    [InlineData(0.002, 0.0026, true)]
    [InlineData(0.01, 0.0104, false)]
    [InlineData(0.1, 0.1004, true)]
    public void Small_chamfers_of_unequal_distances_meet_where_the_deeper_one_ends(double a, double b, bool deeperFirst)
    {
        const double L = 0.5;
        Part cube = new Box(L, L, L);
        var top = cube.Edges().Where(e => e.PositionAt(0.5).Z > 0.249).ToList();
        global::Kerf.Topology.Edge At(Func<Point3D, double> along) => (global::Kerf.Topology.Edge)top.Single(e => along(e.PositionAt(0.5)) > 0.249);
        EdgeChamfer[] both = [EdgeChamfer.Symmetric(At(p => p.X), a), EdgeChamfer.Symmetric(At(p => p.Y), b)];
        var made = FilletOperations.Chamfer((global::Kerf.Topology.Shape)cube, deeperFirst ? [both[1], both[0]] : both);
        Assert.True(made.IsSuccess, made.Error?.ToString());
        var solid = new Part(made.Value.Shape);
        double off = 0;
        foreach (Point3D p in solid.Vertices().Select(v => v.Center()))
        {
            double x = L / 2 - p.X, y = L / 2 - p.Y, z = L / 2 - p.Z; // from the corner's three faces
            off = Math.Max(off, Math.Max(a - x - z, b - y - z));      // past a chamfer's plane
        }
        Assert.InRange(off, 0, 1e-3 * a);
        double shared = a * a * b / 2 - a * a * a / 6;
        Assert.Equal((a * a + b * b) * L / 2 - shared, L * L * L - solid.Volume, 1e-3 * a * a * a + 1e-12);
    }

    // Chamfers find their corner the same way
    [Theory]
    [InlineData(12e-6)]
    [InlineData(20e-6)]
    [InlineData(1e-3)]
    public void Two_chamfers_a_little_apart_meet_in_a_miter(double gap)
    {
        foreach (bool flatSides in new[] { false, true })
        {
            var (none, some) = (Chamfered(0), Chamfered(gap));
            Assert.Equal(none, some, 0.02 * gap / 1e-3 + 2e-5);

            double Chamfered(double tilt)
            {
                Part block = Block(tilt, flatSides);
                double half = flatSides ? 4 : Half;
                var edges = block.Edges().Where(e => e.PositionAt(0.5) is var c && c.Z > 5
                    && ((Math.Abs(c.X - half) < 1e-6 && Math.Abs(c.Y) < 2) || (Math.Abs(c.Y - half) < 1e-6 && Math.Abs(c.X) < 2))).ToList();
                var made = Chamfer(block, edges, 1);
                Assert.True(made.IsSuccess, made.Error?.Message);
                Assert.Equal(8, made.Value.Faces().Count);
                return block.Volume - made.Value.Volume;
            }
        }
    }
}
