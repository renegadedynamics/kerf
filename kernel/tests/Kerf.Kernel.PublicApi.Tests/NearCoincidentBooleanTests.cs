// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Booleans of a solid and its copy moved a little (decisions 2952 and 2820; OCCT #1766): right, or refused, never an empty
/// cut or a common of the whole first solid passed as a success; spheres crossing near their poles right, made with the spheres
/// turned. Exact figures: two spheres of radius r, d apart, differ by
/// π r² d − π d³ / 12; a box moved along its diagonal keeps a cube of its side less the move along each axis; tori moved
/// along their axis keep, by Pappus, their circle's lens with its copy times 2π R.
/// </summary>
public class NearCoincidentBooleanTests
{
    private static Shape Sphere(double r, Vector3D at) => Solid.Sphere(r, new Frame3D(new Point3D(at.X, at.Y, at.Z), Direction3D.UnitZ)).Value.Shape;

    private static double SphereCut(double r, double d) => Math.PI * r * r * d - Math.PI * d * d * d / 12;

    private static double Lens(double r, double d) => 2 * r > d ? 2 * r * r * Math.Acos(d / (2 * r)) - d / 2 * Math.Sqrt(4 * r * r - d * d) : 0;

    private static double Volume(Result<ShapeWithHistory<Shape>> made) => made.Value.Shape.Children.Any() ? made.Value.Shape.IntegrateVolume().Value : 0;

    private static double LargestEdgeTolerance(Shape shape) => shape.SubShapes<Edge>().Max(static e => e.Tolerance);

    // Gauss-Legendre, five points on each of 4000 panels
    private static double Integrate(Func<double, double> f, double from, double to)
    {
        double[] x = [-0.9061798459386640, -0.5384693101056831, 0, 0.5384693101056831, 0.9061798459386640];
        double[] w = [0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891];
        const int panels = 4000;
        double h = (to - from) / panels, sum = 0;
        for (int i = 0; i < panels; i++)
        {
            double middle = from + (i + 0.5) * h;
            for (int k = 0; k < 5; k++)
            {
                sum += w[k] * f(middle + x[k] * h / 2);
            }
        }
        return sum * h / 2;
    }

    // Spheres moved along x or y: the circle where they cross passes within d / 2 of both spheres' poles, which lie on the other
    // sphere within its tolerance; along y, each sphere's seam lies on the other too. OCCT grew the section to d / 2 over the
    // poles and split the faces along their meridians: the cut came back empty, then refused, the common and fuse right only to
    // that tolerance (5000 times the inputs'), and along y every Boolean refused or a common of the whole sphere. Made with the
    // spheres turned, their poles along the move, each is right to the crescent's closed form with the inputs' tolerance
    // (decision 2820). Along z the poles lie on the line of the move already, and nothing is turned
    [Theory]
    [InlineData(1.0, 1e-3, 'x')]
    [InlineData(1.0, 1e-4, 'x')]
    [InlineData(1.0, 1e-5, 'x')]
    [InlineData(100.0, 1e-3, 'x')]
    [InlineData(100.0, 1e-4, 'x')]
    [InlineData(100.0, 1e-5, 'x')]
    [InlineData(1.0, 1e-3, 'y')]
    [InlineData(1.0, 1e-4, 'y')]
    [InlineData(1.0, 1e-5, 'y')]
    [InlineData(100.0, 1e-3, 'y')]
    [InlineData(100.0, 1e-4, 'y')]
    [InlineData(100.0, 1e-5, 'y')]
    [InlineData(1.0, 1e-3, 'z')]
    [InlineData(100.0, 1e-3, 'z')]
    [InlineData(100.0, 1e-5, 'z')]
    public void Spheres_moved_past_their_poles_are_right(double r, double d, char along)
    {
        Vector3D move = along switch { 'x' => new Vector3D(d, 0, 0), 'y' => new Vector3D(0, d, 0), _ => new Vector3D(0, 0, d) };
        Shape a = Sphere(r, new Vector3D(0, 0, 0)), b = Sphere(r, move);
        double cut = SphereCut(r, d), whole = 4.0 / 3 * Math.PI * r * r * r;
        foreach ((Result<ShapeWithHistory<Shape>> made, double exact) in new[] { (BooleanOperations.Cut([a], [b]), cut), (BooleanOperations.Intersect([a], [b]), whole - cut),
                                                                       (BooleanOperations.Fuse([a], [b]), whole + cut) })
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(exact, Volume(made), 1e-5 * cut);
            Assert.DoesNotContain(made.Diagnostics, w => w.Code == BooleanDiagnostics.ToleranceGrown);
            Assert.True(LargestEdgeTolerance(made.Value.Shape) < 1e-6, $"edges' tolerance {LargestEdgeTolerance(made.Value.Shape)}");
            // Turned where OCCT's own was wrong: not along z, nor the small spheres 1e-3 apart along x, whose poles lie 5e-7 from
            // the other, outside its tolerance
            Assert.Equal(along != 'z' && !(r == 1 && d == 1e-3 && along == 'x'), made.Diagnostics.Any(w => w.Code == BooleanDiagnostics.RetriedWithSpheresTurned));
        }
    }

    // The same pairs turned and moved together, 0.7 about (1, 2, 3) through (1, -2, 3): the poles keep their place against the
    // crossing, and the spheres are turned alike, to one axis
    [Theory]
    [InlineData(1.0, 1e-3)]
    [InlineData(1.0, 1e-4)]
    [InlineData(1.0, 1e-5)]
    [InlineData(100.0, 1e-3)]
    [InlineData(100.0, 1e-4)]
    [InlineData(100.0, 1e-5)]
    public void Spheres_moved_past_their_poles_and_posed_are_right(double r, double d)
    {
        Transform3D pose = Transform3D.Rotation(new Axis3D(new Point3D(1, -2, 3), new Direction3D(1, 2, 3)), Angle.FromRadians(0.7));
        Shape a = Sphere(r, new Vector3D(0, 0, 0)).Transformed(pose).Value.Shape, b = Sphere(r, new Vector3D(d, 0, 0)).Transformed(pose).Value.Shape;
        double cut = SphereCut(r, d), whole = 4.0 / 3 * Math.PI * r * r * r;
        Assert.Equal(cut, Volume(BooleanOperations.Cut([a], [b])), 1e-5 * cut);
        Assert.Equal(whole - cut, Volume(BooleanOperations.Intersect([a], [b])), 1e-5 * cut);
        Assert.Equal(whole + cut, Volume(BooleanOperations.Fuse([a], [b])), 1e-5 * cut);
    }

    // A sphere cut by the plane z = r / 2, its face keeping its south pole and part of its seam, and its copy moved along x: the
    // face, bounded by the plane's circle, is remade on its sphere turned, and the Boolean is right by Cavalieri: each slice is
    // two discs of the sphere's radius there, d apart
    [Theory]
    [InlineData(1.0, 1e-4)]
    [InlineData(1.0, 1e-5)]
    [InlineData(100.0, 1e-3)]
    [InlineData(100.0, 1e-4)]
    [InlineData(100.0, 1e-5)]
    public void A_cut_sphere_moved_past_its_pole_is_right(double r, double d)
    {
        Shape slab = Solid.Box(new Point3D(-2 * r, -2 * r, r / 2), new Point3D(2 * r, 2 * r, 2 * r)).Value.Shape;
        Shape a = BooleanOperations.Cut([Sphere(r, new Vector3D(0, 0, 0))], [slab]).Value.Shape;
        Shape b = a.Transformed(Transform3D.Translation(new Vector3D(d, 0, 0))).Value.Shape;
        double whole = Integrate(z => Math.PI * (r * r - z * z), -r, r / 2);
        double common = Integrate(z => Lens(Math.Sqrt(r * r - z * z), d), -r, r / 2);
        double less = whole - common;
        foreach ((Result<ShapeWithHistory<Shape>> made, double exact) in new[] { (BooleanOperations.Cut([a], [b]), less), (BooleanOperations.Intersect([a], [b]), common),
                                                                       (BooleanOperations.Fuse([a], [b]), whole + less) })
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            // To a ten-thousandth of what they differ by, or, for the common and fuse of the large ones, 2e-11 of their volume, the
            // precision their volume is integrated to
            Assert.Equal(exact, Volume(made), Math.Max(1e-4 * less, 1e-10 * whole));
            Assert.Contains(made.Diagnostics, w => w.Code == BooleanDiagnostics.RetriedWithSpheresTurned);
            Assert.True(LargestEdgeTolerance(made.Value.Shape) < 1e-6);
        }
    }

    // The turned spheres' history stands for the shapes given: every face, edge and vertex of both inputs is in the result, or
    // modified, or removed, as the old seams and poles are, gone with the turning; none is left unaccounted for (decision 2820;
    // review 1 found 8 edges of each pair of spheres neither removed, nor modified, nor in the result)
    [Theory]
    [InlineData(1e-3, 'x', false)]
    [InlineData(1e-4, 'y', false)]
    [InlineData(1e-3, 'x', true)]
    public void A_Boolean_made_with_its_spheres_turned_keeps_its_history(double d, char along, bool cutByPlane)
    {
        Shape a = Sphere(100, new Vector3D(0, 0, 0));
        if (cutByPlane)
        {
            a = BooleanOperations.Cut([a], [Solid.Box(new Point3D(-200, -200, 50), new Point3D(200, 200, 200)).Value.Shape]).Value.Shape;
        }
        Shape b = a.Transformed(Transform3D.Translation(along == 'x' ? new Vector3D(d, 0, 0) : new Vector3D(0, d, 0))).Value.Shape;
        foreach (Result<ShapeWithHistory<Shape>> made in new[] { BooleanOperations.Cut([a], [b]), BooleanOperations.Fuse([a], [b]) })
        {
            Assert.Contains(made.Diagnostics, w => w.Code == BooleanDiagnostics.RetriedWithSpheresTurned);
            Shape result = made.Value.Shape;
            ShapeHistory history = made.Value.History;
            var inResult = result.SubShapes<Face>().Select(static f => (Shape)f).Concat(result.SubShapes<Edge>().Select(static e => (Shape)e))
                .Concat(result.SubShapes<Vertex>().Select(static v => (Shape)v)).ToList();
            int removed = 0;
            foreach (Shape input in new[] { a, b })
            {
                foreach (Shape given in input.SubShapes<Face>().Select(static f => (Shape)f).Concat(input.SubShapes<Edge>().Select(static e => (Shape)e))
                             .Concat(input.SubShapes<Vertex>().Select(static v => (Shape)v)))
                {
                    if (history.IsRemoved(given))
                    {
                        removed++;
                        continue;
                    }
                    IReadOnlyList<Shape> images = history.Modified(given);
                    if (images.Count == 0)
                    {
                        Assert.True(inResult.Exists(s => s.IsSame(given)), $"{given.Type} unaccounted for");
                        continue;
                    }
                    // A face's images are the result's faces; an edge's may have been merged further by the simplification, as
                    // made as given too (a cut sphere's circle, base and head alike)
                    if (given.Type == ShapeKind.Face || !cutByPlane)
                    {
                        Assert.All(images, image => Assert.True(inResult.Exists(s => s.IsSame(image)), $"{given.Type}'s image isn't in the result"));
                    }
                }
            }
            Assert.True(removed > 0);
        }
    }

    // Spheres moved along (1, 1, 0) cross d / 2 from their poles too: their edges stayed at 1e-7 but a vertex grew to 1.2e-3,
    // which excused the common of the whole first sphere from the check. The vertex now triggers the turning, and the claim is
    // decided by the inputs alone (decisions 2820, 2822). And spheres of radius 1 moved along -x cut to nothing, a claim of
    // containment, are made again turned
    [Theory]
    [InlineData(100.0, 1e-3, 1.0, 1.0)]
    [InlineData(100.0, 1e-4, 1.0, 1.0)]
    [InlineData(100.0, 1e-5, 1.0, 1.0)]
    [InlineData(1.0, 1e-5, 1.0, 1.0)]
    [InlineData(1.0, 1e-4, -1.0, 0.0)]
    public void Spheres_crossing_near_their_poles_off_the_axes_are_right(double r, double d, double x, double y)
    {
        Vector3D move = new Vector3D(x, y, 0) * (d / Math.Sqrt(x * x + y * y));
        Shape a = Sphere(r, new Vector3D(0, 0, 0)), b = Sphere(r, move);
        double cut = SphereCut(r, d), whole = 4.0 / 3 * Math.PI * r * r * r;
        foreach ((Result<ShapeWithHistory<Shape>> made, double exact) in new[] { (BooleanOperations.Cut([a], [b]), cut), (BooleanOperations.Intersect([a], [b]), whole - cut),
                                                                       (BooleanOperations.Fuse([a], [b]), whole + cut) })
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(exact, Volume(made), 1e-5 * cut);
        }
    }

    // A lens of spheres of radius 10 made with them turned, then less a third sphere moved d along z: by slices the difference
    // is a layer d max(0, -n_z - max(0, -n_y)) thick over the sphere, pi d r^2 / sqrt 2. Its faces on turned spheres made the
    // next Boolean's simplification move its boundary, up to 70% of that (review 1 of the lane); a simplification that moves a
    // valid result's boundary is now left out (decision 2823)
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void The_next_Boolean_on_a_turned_lens_is_right(double d)
    {
        const double r = 10;
        Result<ShapeWithHistory<Shape>> lens = BooleanOperations.Intersect([Sphere(r, new Vector3D(0, 0, 0))], [Sphere(r, new Vector3D(0, d, 0))]);
        Assert.True(lens.IsSuccess, lens.Error?.Message);
        Result<ShapeWithHistory<Shape>> less = BooleanOperations.Cut([lens.Value.Shape], [Sphere(r, new Vector3D(0, 0, d))]);
        Assert.True(less.IsSuccess, less.Error?.Message);
        double exact = Math.PI * d * r * r / Math.Sqrt(2);
        Assert.Equal(exact, Volume(less), 1e-3 * exact);
    }

    // A sphere's south cap, z < -r / 2, fused with its copy moved along y: made with the spheres turned, it was simplified to a
    // fuse 1.46 short at radius 100 (2.2e-6 of it, which no check of the whole can see), where made as given it was right; a
    // simplification that moves a valid result's boundary is now left out (decision 2823), and these are right or refused
    [Theory]
    [InlineData(1.0, 1e-3)]
    [InlineData(1.0, 1e-4)]
    [InlineData(1.0, 1e-5)]
    [InlineData(100.0, 1e-3)]
    [InlineData(100.0, 1e-4)]
    [InlineData(100.0, 1e-5)]
    public void A_cap_moved_along_its_cut_plane_is_right_or_refused(double r, double d)
    {
        Shape a = BooleanOperations.Cut([Sphere(r, new Vector3D(0, 0, 0))], [Solid.Box(new Point3D(-2 * r, -2 * r, -r / 2), new Point3D(2 * r, 2 * r, 2 * r)).Value.Shape]).Value.Shape;
        Shape b = a.Transformed(Transform3D.Translation(new Vector3D(0, d, 0))).Value.Shape;
        double whole = Integrate(z => Math.PI * (r * r - z * z), -r, -r / 2);
        double common = Integrate(z => Lens(Math.Sqrt(r * r - z * z), d), -r, -r / 2);
        foreach ((Result<ShapeWithHistory<Shape>> made, double exact) in new[] { (BooleanOperations.Cut([a], [b]), whole - common), (BooleanOperations.Intersect([a], [b]), common),
                                                                       (BooleanOperations.Fuse([a], [b]), 2 * whole - common) })
        {
            double volume = made.IsSuccess && made.Value.Shape.Children.Any() ? made.Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-11 }).Value : 0;
            Assert.True(!made.IsSuccess || Math.Abs(volume - exact) <= 1e-3 * (whole - common), $"{volume} for {exact}");
        }
    }

    // The turned lens moved, or written to STEP and read back, then less the third sphere moved along z: the faces' mark as
    // turned is lost by the copy, and the next Boolean's simplification moved the boundary again, 0.62% to 70% of the difference
    // out (review 3 of the lane); the spheres near-coincident with each other are now found by their geometry (decision 2823)
    [Theory]
    [InlineData(1e-3, false)]
    [InlineData(1e-3, true)]
    [InlineData(1e-5, false)]
    [InlineData(1e-5, true)]
    public void The_next_Boolean_on_a_turned_lens_moved_or_saved_is_right(double d, bool throughStep)
    {
        const double r = 10;
        Result<ShapeWithHistory<Shape>> lens = BooleanOperations.Intersect([Sphere(r, new Vector3D(0, 0, 0))], [Sphere(r, new Vector3D(0, d, 0))]);
        Assert.True(lens.IsSuccess, lens.Error?.Message);
        Shape copy;
        var shift = new Vector3D(1, 2, 3);
        if (throughStep)
        {
            using var written = new MemoryStream();
            Assert.True(Kerf.Exchange.Step.Write(lens.Value.Shape, written).IsSuccess);
            written.Position = 0;
            copy = Kerf.Exchange.Step.Read(written).Value.ToShape().Value;
            shift = new Vector3D(0, 0, 0);
        }
        else
        {
            copy = lens.Value.Shape.Transformed(Transform3D.Translation(shift)).Value.Shape;
        }
        Result<ShapeWithHistory<Shape>> less = BooleanOperations.Cut([copy], [Sphere(r, shift + new Vector3D(0, 0, d))]);
        double exact = Math.PI * d * r * r / Math.Sqrt(2);
        double volume = less.IsSuccess && less.Value.Shape.Children.Any() ? less.Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-11 }).Value : 0;
        Assert.True(!less.IsSuccess || Math.Abs(volume - exact) <= 1e-3 * exact, $"{volume} for {exact}");
    }

    // What the turning doesn't make right is refused, never a success that's wrong (decisions 2821, 2822): a sphere cut by the
    // plane z = r / 2 and moved along y, whose caps' circles cross nearly tangentially at their own vertices, gave a common of the
    // whole first solid made with a fuzzy value as large as the move, and a fuse with a vertex of 205, a third of it missing; a
    // box of 10, every edge filleted at 2, moved 1e-5 along its diagonal, a common of the whole box
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void A_cut_sphere_moved_along_its_cut_plane_is_refused_where_it_isnt_right(double d)
    {
        const double r = 100;
        Shape a = BooleanOperations.Cut([Sphere(r, new Vector3D(0, 0, 0))], [Solid.Box(new Point3D(-2 * r, -2 * r, r / 2), new Point3D(2 * r, 2 * r, 2 * r)).Value.Shape]).Value.Shape;
        Shape b = a.Transformed(Transform3D.Translation(new Vector3D(0, d, 0))).Value.Shape;
        double whole = Integrate(z => Math.PI * (r * r - z * z), -r, r / 2);
        double common = Integrate(z => Lens(Math.Sqrt(r * r - z * z), d), -r, r / 2);
        foreach ((Result<ShapeWithHistory<Shape>> made, double exact) in new[] { (BooleanOperations.Cut([a], [b]), whole - common), (BooleanOperations.Intersect([a], [b]), common),
                                                                       (BooleanOperations.Fuse([a], [b]), 2 * whole - common) })
        {
            Assert.True(!made.IsSuccess || Math.Abs(Volume(made) - exact) <= 1e-3 * (whole - common) || made.Diagnostics.Any(w => w.Code == BooleanDiagnostics.ToleranceGrown),
                        made.IsSuccess ? $"{Volume(made)} for {exact}" : "");
        }
    }

    [Fact]
    public void A_filleted_box_moved_along_its_diagonal_is_not_its_own_common()
    {
        Shape block = Solid.Box(10, 10, 10).Value.Shape;
        Shape a = block.Fillet(block.SubShapes<Edge>().ToList(), 2).Value.Shape;
        double s = 1e-5 / Math.Sqrt(3);
        Shape b = a.Transformed(Transform3D.Translation(new Vector3D(s, s, s))).Value.Shape;
        double difference = 1e-5 * (36 * Math.Sqrt(3) + 2 * 36 * Math.Sqrt(2.0 / 3) + 4 * Math.PI);
        Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([a], [b]);
        Assert.True(!common.IsSuccess || Math.Abs(Volume(common) - (a.IntegrateVolume().Value - difference)) <= 0.05 * difference, common.IsSuccess ? $"{Volume(common)}" : "");
    }

    // A ball of radius 2 on a box's corner patch, every edge filleted at 2, moved 1e-5 out along the diagonal: its cut by the box
    // was nothing, and its fuse the box, with only `boolean.empty-result`; one point of the ball's grid was out of the box by 9.7e-6
    // and no other, so the claim passed. A claimed face with one point out is now asked again on the finer grid (decision
    // 2822). The bulge is sqrt 3 pi d to first order
    [Fact]
    public void A_ball_on_a_filleted_corner_moved_out_is_not_inside_it()
    {
        Shape block = Solid.Box(10, 10, 10).Value.Shape;
        Shape a = block.Fillet(block.SubShapes<Edge>().ToList(), 2).Value.Shape;
        double s = 1e-5 / Math.Sqrt(3), bulge = Math.Sqrt(3) * Math.PI * 1e-5;
        Shape ball = Sphere(2, new Vector3D(2 - s, 2 - s, 2 - s));
        Result<ShapeWithHistory<Shape>> cut = BooleanOperations.Cut([ball], [a]);
        Assert.True(!cut.IsSuccess || Math.Abs(Volume(cut) - bulge) <= 0.05 * bulge, cut.IsSuccess ? $"{Volume(cut)}" : "");
        Result<ShapeWithHistory<Shape>> fuse = BooleanOperations.Fuse([a], [ball]);
        var precise = new MassOptions { Tolerance = 1e-11 };
        Assert.True(!fuse.IsSuccess || Math.Abs(fuse.Value.Shape.IntegrateVolume(precise).Value - (a.IntegrateVolume(precise).Value + bulge)) <= 0.05 * bulge,
                    fuse.IsSuccess ? $"{fuse.Value.Shape.IntegrateVolume(precise).Value - a.IntegrateVolume(precise).Value}" : "");
    }

    // Ordinary Booleans of one input inside another, right as made, are returned as made, whatever they say of the inputs: made
    // again with their spheres turned, a ball inscribed in a box had its vertices 11 for 14 and its axis turned, and a filleted
    // box with its box 192 for 208, at up to sixteen times the cost (review 2 of the lane). The counts and volumes are the base's
    // (integration 0391034c0) to the bit, and its warnings, none of them the turning's
    [Theory]
    [InlineData("ball in box common", 11, 4, 1, 523.5987755982987)]
    [InlineData("ball in box fuse", 54, 24, 6, 999.9999999999999)]
    [InlineData("ball in box cut", 65, 28, 7, 476.40122440170103)]
    [InlineData("ball in cylinder common", 8, 4, 1, 523.5987755982991)]
    [InlineData("ball in cylinder fuse", 12, 6, 3, 1570.796326794897)]
    [InlineData("ball in cylinder cut", 36, 18, 6, 1047.197551196598)]
    [InlineData("ball inside ball common", 8, 4, 1, 523.5987755982991)]
    [InlineData("ball inside ball fuse", 8, 4, 1, 4188.790204786393)]
    [InlineData("ball inside ball cut", 16, 8, 2, 3665.191429188091)]
    [InlineData("filleted box common box", 208, 104, 26, 907.7049927101461)]
    [InlineData("filleted box fuse box", 48, 24, 6, 999.9999999999999)]
    [InlineData("box cut filleted box", 256, 128, 26, 92.29500728985482)] // the base's bits again: its edges at 1e-7 but for rounding are taken as within it (decision 3407, review 1's S2)
    public void Ordinary_Booleans_of_one_input_inside_another_are_made_as_given(string name, int vertices, int edges, int faces, double volume)
    {
        Shape box = Solid.Box(10, 10, 10).Value.Shape;
        Shape ball = Sphere(5, new Vector3D(5, 5, 5));
        Shape cylinder = Solid.Cylinder(5, 20).Value.Shape;
        Shape ballInCylinder = Sphere(5, new Vector3D(0, 0, 10));
        Shape big = Sphere(10, new Vector3D(0, 0, 0)), small = Sphere(5, new Vector3D(0, 0, 5));
        Shape filleted = box.Fillet(box.SubShapes<Edge>().ToList(), 2).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = name switch
        {
            "ball in box common" => BooleanOperations.Intersect([ball], [box]),
            "ball in box fuse" => BooleanOperations.Fuse([box], [ball]),
            "ball in box cut" => BooleanOperations.Cut([box], [ball]),
            "ball in cylinder common" => BooleanOperations.Intersect([ballInCylinder], [cylinder]),
            "ball in cylinder fuse" => BooleanOperations.Fuse([cylinder], [ballInCylinder]),
            "ball in cylinder cut" => BooleanOperations.Cut([cylinder], [ballInCylinder]),
            "ball inside ball common" => BooleanOperations.Intersect([small], [big]),
            "ball inside ball fuse" => BooleanOperations.Fuse([big], [small]),
            "ball inside ball cut" => BooleanOperations.Cut([big], [small]),
            "filleted box common box" => BooleanOperations.Intersect([filleted], [box]),
            "filleted box fuse box" => BooleanOperations.Fuse([box], [filleted]),
            _ => BooleanOperations.Cut([box], [filleted]),
        };
        Assert.True(made.IsSuccess, made.Error?.Message);
        Shape shape = made.Value.Shape;
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == BooleanDiagnostics.RetriedWithSpheresTurned || d.Code == BooleanDiagnostics.NotSimplified);
        Assert.Equal((vertices, edges, faces), (shape.SubShapes<Vertex>().Count(), shape.SubShapes<Edge>().Count(), shape.SubShapes<Face>().Count()));
        // To the bit on Windows; off it the platform's sines may give another last bit (Linux gives 523.59877559829897 for the
        // ball in a cylinder; kernel/docs/ci.md). A Boolean made again has other counts
        Assert.Equal(volume, shape.IntegrateVolume().Value, OperatingSystem.IsWindows() ? 0 : volume * 1e-12);
    }

    // A sphere of radius 100 less its copy moved d along x fused with a cap (z < -90) cut from the first: the tool has a face on
    // the first's sphere, far from where they cross, which kept the first from being turned, and the cut was 9% short (review 2
    // of the lane). The cut by slices: above -90 the disc less its copy moved d, below it nothing
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    public void A_sphere_less_a_copy_carrying_a_face_on_its_own_sphere_is_right_or_refused(double d)
    {
        const double r = 100;
        Shape a = Sphere(r, new Vector3D(0, 0, 0));
        Shape cap = BooleanOperations.Cut([a], [Solid.Box(new Point3D(-2 * r, -2 * r, -90), new Point3D(2 * r, 2 * r, 2 * r)).Value.Shape]).Value.Shape;
        Shape tool = BooleanOperations.Fuse([Sphere(r, new Vector3D(d, 0, 0))], [cap]).Value.Shape;
        double exact = Integrate(z => Math.PI * (r * r - z * z) - Lens(Math.Sqrt(r * r - z * z), d), -90, r);
        Result<ShapeWithHistory<Shape>> cut = BooleanOperations.Cut([a], [tool]);
        double volume = cut.IsSuccess && cut.Value.Shape.Children.Any() ? cut.Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-11 }).Value : 0;
        Assert.True(!cut.IsSuccess || Math.Abs(volume - exact) <= 1e-3 * exact, $"{volume} for {exact}");
    }

    // Spheres of radius 100, the second moved 1e-6 to 5e-6 along x and built with its axis along y: their common was a solid of
    // 9e-10 that passed, a claim that the inputs barely overlap, which the check now asks as it asks one of containment (review 2
    // of the lane; decision 2822)
    [Theory]
    [InlineData(1e-6, 1.0)]
    [InlineData(2e-6, 1.0)]
    [InlineData(5e-6, 1.0)]
    [InlineData(1e-6, -1.0)]
    [InlineData(2e-6, -1.0)]
    [InlineData(5e-6, -1.0)]
    public void Spheres_a_hair_apart_are_not_said_to_barely_overlap(double d, double seam)
    {
        const double r = 100;
        Shape a = Sphere(r, new Vector3D(0, 0, 0));
        // The second's axis along y, its seam at +z or, the review's case, at -z
        Shape b = Solid.Sphere(r, new Frame3D(new Point3D(d, 0, 0), Direction3D.UnitY, new Direction3D(0, 0, seam))).Value.Shape;
        Result<ShapeWithHistory<Shape>> common = BooleanOperations.Intersect([a], [b]);
        double whole = 4.0 / 3 * Math.PI * r * r * r, exact = whole - SphereCut(r, d);
        double volume = common.IsSuccess && common.Value.Shape.Children.Any() ? common.Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-12 }).Value : 0;
        Assert.True(!common.IsSuccess || Math.Abs(volume - exact) <= 0.05 * SphereCut(r, d), $"{volume} for {exact}");
    }

    // A hemisphere of radius 100 fused with its copy moved 1e-4 along (1, 1, 1) had its edges and vertices at 199, a third of it
    // missing, and passed with only `boolean.tolerance-grown`; a result whose grown tolerance passes a hundredth of its size is
    // refused (review 2 of the lane; decision 2821)
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void A_result_whose_tolerance_is_its_size_is_refused(double d)
    {
        const double r = 100;
        Shape hemisphere = BooleanOperations.Cut([Sphere(r, new Vector3D(0, 0, 0))], [Solid.Box(new Point3D(0, -2 * r, -2 * r), new Point3D(2 * r, 2 * r, 2 * r)).Value.Shape]).Value.Shape;
        double s = d / Math.Sqrt(3);
        Shape moved = hemisphere.Transformed(Transform3D.Translation(new Vector3D(s, s, s))).Value.Shape;
        Result<ShapeWithHistory<Shape>> fuse = BooleanOperations.Fuse([hemisphere], [moved]);
        double half = 2.0 / 3 * Math.PI * r * r * r;
        Assert.True(!fuse.IsSuccess || (Math.Abs(fuse.Value.Shape.IntegrateVolume().Value - half) <= 1e-3 * half && fuse.Value.Shape.SubShapes<Edge>().Max(e => e.Tolerance) < 1),
                    fuse.IsSuccess ? $"{fuse.Value.Shape.IntegrateVolume().Value}" : "");
    }

    // A ball of radius 25, 5e-6 or 2e-5 off a box's face, cut by the box: the first result was right by volume, with edges at
    // 50, two thirds of its size, and nothing after it was: a hole drilled through removed nothing, a block fused to its bottom
    // lost their overlap, 33724.9 for 33258.6 (review 3 of the lane). Such a result is refused (decision 2821) and made again,
    // right; then the hole and the block are right. The hole by Gauss-Legendre over its disc in polar parameters, the block's
    // overlap by slices of the ball against the block's square
    [Theory]
    [InlineData(5e-6)]
    [InlineData(2e-5)]
    public void A_half_ball_cut_off_near_its_middle_takes_a_hole_and_a_block_right(double y)
    {
        const double r = 25;
        Shape ball = Sphere(r, new Vector3D(0, y, 0));
        Result<ShapeWithHistory<Shape>> half = BooleanOperations.Cut([ball], [Solid.Box(new Point3D(-60, 0, -60), new Point3D(60, 60, 60)).Value.Shape]);
        Assert.True(half.IsSuccess, half.Error?.Message);
        double halfVolume = 4.0 / 3 * Math.PI * r * r * r - Math.PI * (r + y) * (r + y) * (3 * r - (r + y)) / 3;
        var precise = new MassOptions { Tolerance = 1e-11 };
        // Made again with a tolerance of 1e-5 to 4e-5, it's right to that over its faces, 4e-7 of it
        Assert.Equal(1, half.Value.Shape.IntegrateVolume(precise).Value / halfVolume, 1e-6);

        // A hole of radius 2 along x through (y, z) = (-10, 0): the chord 2 sqrt(r^2 - y^2 - z^2) over its disc
        double[] x = [-0.9061798459386640, -0.5384693101056831, 0, 0.5384693101056831, 0.9061798459386640];
        double[] w = [0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891];
        const int panels = 40;
        double hole = 0;
        for (int i = 0; i < panels; i++)
        {
            for (int a = 0; a < 5; a++)
            {
                double rho = 2.0 * (i + 0.5 + x[a] / 2) / panels;
                for (int j = 0; j < panels; j++)
                {
                    for (int b = 0; b < 5; b++)
                    {
                        double t = 2 * Math.PI * (j + 0.5 + x[b] / 2) / panels;
                        double yy = -10 + rho * Math.Cos(t) - y, zz = rho * Math.Sin(t);
                        hole += w[a] * w[b] * 2 * Math.Sqrt(r * r - yy * yy - zz * zz) * rho;
                    }
                }
            }
        }
        hole *= 2.0 / panels / 2 * (2 * Math.PI / panels) / 2;
        Result<ShapeWithHistory<Shape>> holed = BooleanOperations.Cut([half.Value.Shape], [Solid.Cylinder(2, 100, new Frame3D(new Point3D(-50, -10, 0), Direction3D.UnitX)).Value.Shape]);
        Assert.True(!holed.IsSuccess || Math.Abs(holed.Value.Shape.IntegrateVolume(precise).Value - (halfVolume - hole)) <= 1e-3 * hole,
                    holed.IsSuccess ? $"{holed.Value.Shape.IntegrateVolume(precise).Value} for {halfVolume - hole}" : "");

        // A block 10 by 10 across, y from -30 to -20, fused to its bottom: the ball's disc in each slice against the square
        static double DiscInSquare(double rho, double a)
        {
            if (rho <= a)
            {
                return Math.PI * rho * rho;
            }
            if (rho >= a * Math.Sqrt(2))
            {
                return 4 * a * a;
            }
            return Math.PI * rho * rho - 4 * (rho * rho * Math.Acos(a / rho) - a * Math.Sqrt(rho * rho - a * a));
        }
        double overlap = Integrate(yy => DiscInSquare(Math.Sqrt(Math.Max(0, r * r - (yy - y) * (yy - y))), 5), -r + y, -20);
        Result<ShapeWithHistory<Shape>> fused = BooleanOperations.Fuse([half.Value.Shape], [Solid.Box(new Point3D(-5, -30, -5), new Point3D(5, -20, 5)).Value.Shape]);
        double exact = halfVolume + 1000 - overlap;
        Assert.True(!fused.IsSuccess || Math.Abs(fused.Value.Shape.IntegrateVolume(precise).Value - exact) <= 2e-6 * exact,
                    fused.IsSuccess ? $"{fused.Value.Shape.IntegrateVolume(precise).Value} for {exact}" : "");
    }

    // Spheres whose poles lie away from the other input, or which only touch it, are made as given: a block cut by a ball at its
    // corner, a ball fused on a block's face at its pole, a ball cut by a slab through its middle
    [Fact]
    public void Spheres_whose_poles_lie_off_the_other_input_are_made_as_given()
    {
        Shape block = Solid.Box(40, 40, 20).Value.Shape;
        foreach (Result<ShapeWithHistory<Shape>> made in new[]
        {
            BooleanOperations.Cut([block], [Sphere(8, new Vector3D(40, 40, 20))]),
            BooleanOperations.Fuse([block], [Sphere(5, new Vector3D(20, 20, 25))]),
            BooleanOperations.Cut([Sphere(10, new Vector3D(0, 0, 0))], [Solid.Box(new Point3D(-20, -20, -1), new Point3D(20, 20, 1)).Value.Shape]),
        })
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, w => w.Code == BooleanDiagnostics.RetriedWithSpheresTurned);
        }
    }

    // Cones of radius 10 at 20 high, apex at the origin: the second moved sideways, their crossing passing within d of both
    // apexes; apex to apex, the second upside down with its apex d above the first's (the common is a double cone); and one apex
    // d into a block's top face. An apex is a point of the surface, not of its parameters, and these are right as OCCT makes them
    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    public void Cones_near_their_apexes_are_right(double d)
    {
        Shape a = Solid.Cone(0, 10, 20).Value.Shape;
        double whole = Math.PI * 100 * 20 / 3;
        Shape side = Solid.Cone(0, 10, 20, new Frame3D(new Point3D(d, 0, 0), Direction3D.UnitZ)).Value.Shape;
        double common = Integrate(z => Lens(0.5 * z, d), 0, 20);
        Assert.Equal(whole - common, Volume(BooleanOperations.Cut([a], [side])), 1e-4 * (whole - common));
        Assert.Equal(common, Volume(BooleanOperations.Intersect([a], [side])), 1e-4 * (whole - common));
        Assert.Equal(2 * whole - common, Volume(BooleanOperations.Fuse([a], [side])), 1e-4 * (whole - common));

        Shape over = Solid.Cone(0, 10, 20, new Frame3D(new Point3D(0, 0, d), new Direction3D(0, 0, -1))).Value.Shape;
        double both = Math.PI * d * d * d / 48;
        Assert.Equal(both, Volume(BooleanOperations.Intersect([a], [over])), 1e-6 * both);
        Assert.Equal(2 * whole - both, Volume(BooleanOperations.Fuse([a], [over])), 1e-9 * whole);

        Shape block = Solid.Box(new Point3D(-20, -20, -10), new Point3D(20, 20, 0)).Value.Shape;
        Shape dipped = Solid.Cone(0, 10, 20, new Frame3D(new Point3D(0, 0, -d), Direction3D.UnitZ)).Value.Shape;
        double tip = Math.PI * d * d * d / 12;
        Assert.Equal(tip, Volume(BooleanOperations.Intersect([dipped], [block])), 1e-6 * tip);
        Assert.Equal(whole - tip, Volume(BooleanOperations.Cut([dipped], [block])), 1e-9 * whole);
    }

    // Tori whose minor radius nearly reaches their axis, R 20 and r 19.99, the hole 0.01 across, moved along their axis: right as
    // OCCT makes them, by Pappus, and the same turned and moved together. (A torus has seams but no poles, and isn't turned)
    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Tori_nearly_closed_on_their_axis_are_right(double d)
    {
        Transform3D pose = Transform3D.Rotation(new Axis3D(new Point3D(1, -2, 3), new Direction3D(1, 2, 3)), Angle.FromRadians(0.7));
        foreach (Transform3D? at in new Transform3D?[] { null, pose })
        {
            Shape a = Solid.Torus(20, 19.99).Value.Shape;
            Shape b = Solid.Torus(20, 19.99, new Frame3D(new Point3D(0, 0, d), Direction3D.UnitZ)).Value.Shape;
            if (at is { } t)
            {
                (a, b) = (a.Transformed(t).Value.Shape, b.Transformed(t).Value.Shape);
            }
            double common = 2 * Math.PI * 20 * Lens(19.99, d), whole = 2 * Math.PI * 20 * Math.PI * 19.99 * 19.99;
            Assert.Equal(whole - common, Volume(BooleanOperations.Cut([a], [b])), 1e-4 * (whole - common));
            Assert.Equal(common, Volume(BooleanOperations.Intersect([a], [b])), 1e-4 * (whole - common));
            Assert.Equal(2 * whole - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-4 * (whole - common));
        }
    }

    // Moved along their diagonal, the circle keeps clear of the poles, and every Boolean is right down to 1e-6
    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(1e-6)]
    public void Spheres_moved_along_their_diagonal_are_right(double d)
    {
        double s = d / Math.Sqrt(3);
        Shape a = Sphere(100, new Vector3D(0, 0, 0)), b = Sphere(100, new Vector3D(s, s, s));
        double cut = SphereCut(100, d), whole = 4.0 / 3 * Math.PI * 1e6;
        Assert.Equal(cut, Volume(BooleanOperations.Cut([a], [b])), 2e-3 * cut);
        Assert.Equal(whole - cut, Volume(BooleanOperations.Intersect([a], [b])), 2e-3 * cut);
        Assert.Equal(whole + cut, Volume(BooleanOperations.Fuse([a], [b])), 2e-3 * cut);
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Boxes_moved_along_their_diagonal_are_right(double d)
    {
        double s = d / Math.Sqrt(3);
        Shape a = Solid.Box(10, 10, 10).Value.Shape;
        Shape b = Solid.Box(10, 10, 10, new Frame3D(new Point3D(s, s, s), Direction3D.UnitZ)).Value.Shape;
        double common = Math.Pow(10 - s, 3);
        Assert.Equal(1000 - common, Volume(BooleanOperations.Cut([a], [b])), 1e-9);
        Assert.Equal(common, Volume(BooleanOperations.Intersect([a], [b])), 1e-9);
        Assert.Equal(2000 - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-9);
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(1e-6)]
    public void Tori_moved_along_their_axis_are_right(double d)
    {
        Shape a = Solid.Torus(20, 5).Value.Shape;
        Shape b = Solid.Torus(20, 5, new Frame3D(new Point3D(0, 0, d), Direction3D.UnitZ)).Value.Shape;
        double common = 2 * Math.PI * 20 * Lens(5, d), whole = 2 * Math.PI * 20 * Math.PI * 25;
        Assert.Equal(whole - common, Volume(BooleanOperations.Cut([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(common, Volume(BooleanOperations.Intersect([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(2 * whole - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-3 * (whole - common));
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Cylinders_moved_across_and_along_their_axis_are_right(double d)
    {
        double s = d / Math.Sqrt(2);
        Shape a = Solid.Cylinder(10, 50).Value.Shape;
        Shape b = Solid.Cylinder(10, 50, new Frame3D(new Point3D(s, 0, s), Direction3D.UnitZ)).Value.Shape;
        double common = Lens(10, s) * (50 - s), whole = Math.PI * 100 * 50;
        Assert.Equal(whole - common, Volume(BooleanOperations.Cut([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(common, Volume(BooleanOperations.Intersect([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(2 * whole - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-3 * (whole - common));
    }

    // Within ten times their tolerances (1e-7) the inputs are the same solid to every rule, and an empty cut stands: the
    // check says nothing there, as the margin of tolerance says nothing
    [Fact]
    public void Inputs_within_ten_times_their_tolerances_are_one_solid()
    {
        Shape a = Sphere(100, new Vector3D(0, 0, 0)), b = Sphere(100, new Vector3D(1e-7, 0, 0));
        Result<ShapeWithHistory<Shape>> cut = BooleanOperations.Cut([a], [b]);
        Assert.True(cut.IsSuccess);
        Assert.Equal(0, Volume(cut));
    }

    // An ordinary Boolean says nothing of its tolerance (decision 2955): a T of two cylinders grows a vertex to 5.3e-4 where
    // its crossings meet, which says only where that point is, and a hole widened from a tube's bore has B-spline sections
    // approximated to 1.3e-4, their approximation's error, not a growth
    [Fact]
    public void An_ordinary_cut_and_fuse_say_nothing_of_their_tolerance()
    {
        Shape block = Solid.Box(100, 60, 20).Value.Shape;
        Shape hole = Solid.Cylinder(5, 40, new Frame3D(new Point3D(30, 30, -10), Direction3D.UnitZ)).Value.Shape;
        Shape boss = Solid.Cylinder(3, 5, new Frame3D(new Point3D(70, 30, 20), Direction3D.UnitZ)).Value.Shape;
        Shape ball = Solid.Sphere(8, new Frame3D(new Point3D(100, 60, 20), Direction3D.UnitZ)).Value.Shape;
        Shape rod = Solid.Cylinder(10, 100).Value.Shape;
        Shape branch = Solid.Cylinder(6, 50, new Frame3D(new Point3D(0, -40, 50), Direction3D.UnitY)).Value.Shape;
        Shape tube = BooleanOperations.Cut([Solid.Cylinder(20, 60).Value.Shape], [Solid.Cylinder(15, 80, new Frame3D(new Point3D(0, 0, -10), Direction3D.UnitZ)).Value.Shape]).Value.Shape;
        Shape radial = Solid.Cylinder(3, 30, new Frame3D(new Point3D(0, 0, 30), Direction3D.UnitY)).Value.Shape;
        foreach (Result<ShapeWithHistory<Shape>> made in new[] { BooleanOperations.Cut([block], [hole]), BooleanOperations.Fuse([block], [boss]),
                                                       BooleanOperations.Cut([block], [ball]), BooleanOperations.Fuse([rod], [branch]),
                                                       BooleanOperations.Cut([tube], [radial]) })
        {
            Assert.True(made.IsSuccess);
            Assert.DoesNotContain(made.Diagnostics, w => w.Code == BooleanDiagnostics.ToleranceGrown);
        }
    }
}
