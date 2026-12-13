// A split by a plane through a torus's axis within a few tolerances of its seam (kernel decision 90301, placeholder): from the
// review of the loft's ends (round 11, F1). The kernel's split, unchecked as the layer runs it, gave a whole torus 5e-8 rad from
// its seam as one sliver of 3e-17 of it, and a half torus 2e-7 rad from it whole, each a success whichever side was kept. A
// split's pieces are now proved the solid divided, whatever is kept, or it fails. Each half here is π²Rr² exactly (the plane
// passes through the axis), half that of the half torus.
using Kerf.Healing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitNearSeamTests
{
    // The plane through the z axis, phi from the xz plane where the torus's seam lies; its top is towards -x sin phi + y cos phi
    private static Frame3D Plane(double phi) =>
        Frame3D.At(new Point3D(0, 0, 0), new Vector3D(Math.Cos(phi), Math.Sin(phi), 0), new Vector3D(-Math.Sin(phi), Math.Cos(phi), 0));

    private static Part Body(bool half) =>
        half ? (Part)Split(new Torus(6, 4), Frame3D.XY, Keep.Bottom).Value : new Torus(6, 4);

    [Theory]
    [InlineData(false, 5e-8, Keep.Top)]
    [InlineData(false, 5e-8, Keep.Bottom)]
    [InlineData(false, 5e-8, Keep.Both)]
    [InlineData(false, 5e-8, Keep.All)]
    [InlineData(true, 2e-7, Keep.Top)]
    [InlineData(true, 2e-7, Keep.Bottom)]
    [InlineData(true, 2e-7, Keep.Both)]
    [InlineData(true, 2e-7, Keep.All)]
    [InlineData(true, -3e-7, Keep.Top)]
    public void A_plane_a_few_tolerances_from_a_tori_seam_splits_it_right_or_fails(bool half, double phi, Keep keep)
    {
        double whole = 2 * Math.PI * Math.PI * 6 * 16 * (half ? 0.5 : 1);
        var plane = Plane(phi);
        var split = Split(Body(half), plane, keep);
        if (!split.IsSuccess)
        {
            Assert.Equal(DiagnosticCode.InvalidResult, split.Error!.Code);
            return;
        }
        // Right: the half on the side asked for, or both
        var solids = split.Value.Solids();
        Assert.Equal(keep is Keep.Both or Keep.All ? 2 : 1, solids.Count);
        foreach (var solid in solids)
        {
            Assert.Equal(whole / 2, solid.Volume, whole * 1e-6);
            double side = plane.ToLocalCoordinates(solid.Center(CenterOf.Mass)!.Value).Z;
            if (keep == Keep.Top)
                Assert.True(side > 0);
            if (keep == Keep.Bottom)
                Assert.True(side < 0);
        }
    }

    [Theory]
    [InlineData(false, 1e-3)]
    [InlineData(true, 1e-3)]
    [InlineData(false, 0)]
    [InlineData(true, 0)]
    public void Further_from_the_seam_or_on_it_the_halves_are_right(bool half, double phi)
    {
        double whole = 2 * Math.PI * Math.PI * 6 * 16 * (half ? 0.5 : 1);
        var plane = Plane(phi);
        foreach (var keep in new[] { Keep.Top, Keep.Bottom })
        {
            var split = Split(Body(half), plane, keep);
            Assert.True(split.IsSuccess, split.Error?.Message);
            Assert.Equal(whole / 2, split.Value.Volume, whole * 1e-9);
            double side = plane.ToLocalCoordinates(split.Value.Center(CenterOf.Mass)!.Value).Z;
            Assert.True(keep == Keep.Top ? side > 0 : side < 0);
        }
    }

    // A ring revolved from a closed periodic spline profile in the xz plane, x in about [3, 7], a full turn about z
    private static Part SplineRing()
    {
        var points = Enumerable.Range(0, 8).Select(i => { double t = 2 * Math.PI * i / 8; return new Point3D(5 + 2 * Math.Cos(t) + 0.3 * Math.Cos(2 * t), 0, 2.5 * Math.Sin(t)); }).ToList();
        var wire = Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Spline(points, periodic: true).Edges().First()]).Value;
        var face = Kerf.Construction.ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 1, 0)), wire).Value;
        return Revolve(face, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value;
    }

    public static TheoryData<string, Keep> Offsets()
    {
        var data = new TheoryData<string, Keep>();
        foreach (var part in new[] { "box", "sphere", "cylinder", "torus", "spline ring" })
            foreach (var keep in new[] { Keep.Both, Keep.Top, Keep.Bottom })
                data.Add(part, keep);
        return data;
    }

    // An outward offset's solid is reversed, its shell reversed in it, so its volume is positive; its pieces lie forward in the
    // split. The check measured the history's images, which carry the reversed solid's orientation, as inside out, and refused
    // every split of an outward offset (decision 90304, placeholder, from the split near a seam's review, round 1, M1)
    [Theory]
    [MemberData(nameof(Offsets))]
    public void A_split_of_an_outward_offset_is_right(string name, Keep keep)
    {
        IShape part = name switch
        {
            "box" => new Box(20, 10, 5),
            "sphere" => new Sphere(5),
            "cylinder" => new Cylinder(5, 10),
            "torus" => new Torus(6, 2),
            _ => SplineRing(),
        };
        var offset = (Part)Offset(part, 1).Value;
        double whole = offset.Volume;
        Assert.True(whole > 0);
        var plane = Frame3D.At(new Point3D(0.3, 0.2, 0.1), new Vector3D(1, 0, 0), new Vector3D(0.1, 1, 0.2));
        var both = Split(offset, plane, Keep.Both);
        Assert.True(both.IsSuccess, both.Error?.Message);
        var halves = both.Value.Solids();
        Assert.Equal(2, halves.Count);
        Assert.All(halves, h => Assert.True(h.Volume > 0));
        Assert.Equal(whole, halves.Sum(h => h.Volume), whole * 1e-9);
        if (keep == Keep.Both)
            return;
        var kept = Split(offset, plane, keep);
        Assert.True(kept.IsSuccess, kept.Error?.Message);
        var solid = Assert.Single(kept.Value.Solids());
        double side = plane.ToLocalCoordinates(solid.Center(CenterOf.Mass)!.Value).Z;
        Assert.True(keep == Keep.Top ? side > 0 : side < 0);
        Assert.Contains(halves, h => Math.Abs(h.Volume - solid.Volume) <= whole * 1e-9);
    }

    // Kernel decision 90321 (placeholder): the seams near the plane are moved away from it first, so the splits made loud are
    // right now, whatever is kept. Each body through its axis, phi from its seam: halves of its volume, analytic (the ring's
    // measured whole)
    private static (Part Part, double Whole) Revolved(string name) => name switch
    {
        "torus" => (new Torus(6, 4), 2 * Math.PI * Math.PI * 6 * 16),
        "half torus" => (Body(true), Math.PI * Math.PI * 6 * 16),
        "sphere" => (new Sphere(10), 4.0 / 3 * Math.PI * 1000),
        "cone" => (new Cone(10, 4, 10), Math.PI * 10 / 3 * (100 + 40 + 16)),
        "cylinder" => (new Cylinder(10, 10), Math.PI * 1000),
        _ => (SplineRing(), SplineRing().Volume),
    };

    public static TheoryData<string, double, Keep> NearSeams()
    {
        var data = new TheoryData<string, double, Keep>();
        foreach (var (name, phi) in new[] { ("torus", 5e-8), ("torus", 1e-7), ("half torus", 2e-7), ("half torus", -3e-7), ("cone", 2e-7),
                                             ("sphere", 1e-7), ("spline ring", 3e-7), ("spline ring", -1e-6), ("cylinder", 1e-7) })
            foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both })
                data.Add(name, phi, keep);
        return data;
    }

    [Theory]
    [MemberData(nameof(NearSeams))]
    public void A_plane_a_few_tolerances_from_a_seam_splits_right_its_seam_moved(string name, double phi, Keep keep)
    {
        var (part, whole) = Revolved(name);
        var plane = Plane(phi);
        var split = Split(part, plane, keep);
        Assert.True(split.IsSuccess, split.Error?.Message);
        var solids = split.Value.Solids();
        Assert.Equal(keep == Keep.Both ? 2 : 1, solids.Count);
        foreach (var solid in solids)
        {
            Assert.Equal(whole / 2, solid.Volume, whole * 1e-7);
            double side = plane.ToLocalCoordinates(solid.Center(CenterOf.Mass)!.Value).Z;
            if (keep == Keep.Top)
                Assert.True(side > 0);
            if (keep == Keep.Bottom)
                Assert.True(side < 0);
        }
    }

    // The residual of kernel decision 90305: a sphere split through its axis by a B-spline square near its seam kept a wedge of
    // about 1.14 phi / 2 pi of it, inside tolerances grown to 3e-3, a success, whatever was kept. The sphere is turned first
    [Theory]
    [InlineData(3e-5, Keep.Top)]
    [InlineData(3e-5, Keep.Bottom)]
    [InlineData(-1e-4, Keep.Both)]
    public void A_sphere_split_by_a_bspline_square_through_its_poles_is_right(double phi, Keep keep)
    {
        double whole = 4.0 / 3 * Math.PI * 1000;
        double c = Math.Cos(phi), s = Math.Sin(phi);
        Kerf.Topology.Shape square = Kerf.Construction.ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(-s, c, 0)),
            Kerf.Construction.ShapeFactory.Polygon([new(-1000 * c, -1000 * s, -1000), new(1000 * c, 1000 * s, -1000), new(1000 * c, 1000 * s, 1000), new(-1000 * c, -1000 * s, 1000)],
                                                  closed: true).Value).Value;
        square = square.ConvertToBSpline(new BSplineConversionOptions { ConvertPlanes = true }).Value.Shape;
        var split = Split(new Sphere(10), (Kerf.Topology.Face)square.AllFaces().First(), keep);
        Assert.True(split.IsSuccess, split.Error?.Message);
        var solids = split.Value.Solids();
        Assert.Equal(keep == Keep.Both ? 2 : 1, solids.Count);
        // Five in a million: the sphere turned has its faces' curves fitted, and its halves measure 1.7e-6 under in both alike
        Assert.All(solids, solid => Assert.Equal(whole / 2, solid.Volume, whole * 5e-6));
    }

    // A plane a few tolerances from the ring's seam along v, the circle its profile starts on (z = 0, x = 7.3): what lies below
    // is what lies below z = 0 and the slab to z, which to first order is z times the slope between planes 1e-3 either side.
    // From 3 to 10 tolerances: within one (1e-7) the plane is on the circle, and cut along it, the slab a tolerance thick
    [Theory]
    [InlineData(3e-7)]
    [InlineData(-3e-7)]
    [InlineData(-1e-6)]
    public void A_plane_a_few_tolerances_from_a_ring_s_start_circle_splits_right(double z)
    {
        var ring = SplineRing();
        double Below(double at)
        {
            var split = Split(ring, Frame3D.At(new Point3D(0, 0, at), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), Keep.Bottom);
            Assert.True(split.IsSuccess, split.Error?.Message);
            return split.Value.Volume;
        }
        double whole = ring.Volume, slope = (Below(1e-3) - Below(-1e-3)) / 2e-3;
        Assert.Equal(Below(0) + z * slope, Below(z), whole * 1e-8);
    }
    // Kernel decision 90322 (placeholder): a subtraction, intersection or union with a box whose face passes through a
    // torus's or cone's axis 1e-4 rad from its seam, at scale 1e-3, lost the sliver between them, φ/2π of the solid, silently
    [Theory]
    [InlineData("torus", 1e-4)]
    [InlineData("torus", -1e-4)]
    [InlineData("cone", 1e-4)]
    public void A_boolean_with_a_box_a_few_tolerances_from_a_seam_is_right(string name, double phi)
    {
        const double s = 1e-3;
        (Part part, double whole) = name == "torus" ? ((Part)new Torus(6 * s, 4 * s), 2 * Math.PI * Math.PI * 6 * 16 * s * s * s)
            : (new Cone(10 * s, 4 * s, 10 * s), Math.PI * 10 / 3 * (100 + 40 + 16) * s * s * s);
        double c = Math.Cos(phi), sn = Math.Sin(phi), length = 12 * s;
        var box = new Box(2 * length, length, 2 * length,
                          placement: Placement.FromFrame(Frame3D.At(new Point3D(-sn * length / 2, c * length / 2, 0), new Vector3D(c, sn, 0), new Vector3D(0, 0, 1))));
        // Measured to 1e-10, as the default measure at this scale is 4e-6 of the whole short
        static double Measured(Part made) => Kerf.Measurement.MeasureOperations.IntegrateVolume(((Shape)made).AsShape(), new Kerf.Measurement.MassOptions { Tolerance = 1e-10 }).Value;
        Assert.Equal(whole / 2, Measured(part.Subtract(box).Value), whole * 1e-7);
        Assert.Equal(whole / 2, Measured(part.Intersect(box).Value), whole * 1e-7);
        // The union is the layer's fuzzy one (1e-6, as build123d's): the box's face lies within 1e-6 of the seam along all of
        // it, coincident to that, so the union lands on the seam, off by up to the fuzzy value times the section (decision
        // 90324); 1e-3 rad off, ten times further, it's right
        double section = name == "torus" ? 2 * Math.PI * 16 * s * s : (10 + 4) * s * 10 * s;
        Assert.Equal(whole / 2 + 4 * length * length * length, Measured(part.Add(box).Value), 1e-6 * section);
        var further = new Box(2 * length, length, 2 * length, placement: Placement.FromFrame(Frame3D.At(new Point3D(-Math.Sin(10 * phi) * length / 2, Math.Cos(10 * phi) * length / 2, 0),
                                                                                                      new Vector3D(Math.Cos(10 * phi), Math.Sin(10 * phi), 0), new Vector3D(0, 0, 1))));
        Assert.Equal(whole / 2 + 4 * length * length * length, Measured(part.Add(further).Value), whole * 1e-7);
    }

    // Review 3's F2: a box whose face is the plane y = d, along the torus's seam (at +x), moves the seam away before the
    // subtraction or union (kernel decision 90322). Its history said only that the old seam was removed, so the new seam read
    // as made by the operation: Select.New and Select.Last listed it, a circle of the tube's (2π·4) at -2 in y. It is the old
    // seam moved, recorded as its image, and the operation's new edges are only the two section circles on y = d, as where
    // the seam is left in place
    [Theory]
    [InlineData(3e-6, false)]
    [InlineData(1e-5, false)]
    [InlineData(1e-4, false)]
    [InlineData(3e-6, true)]
    [InlineData(1e-5, true)]
    [InlineData(1e-4, true)]
    public void A_cut_near_a_torus_seam_names_only_its_section_edges_new(double d, bool fuse)
    {
        Part torus = new Torus(6, 4);
        var box = new Box(40, 20, 40, placement: Placement.FromFrame(Frame3D.At(new Point3D(0, 10 + d, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))));
        Part made = fuse ? torus + box : torus - box;
        var fresh = made.Edges(Select.New);
        Assert.True(fresh.IsSuccess, fresh.Error?.Message);
        Assert.Equal(2, fresh.Value.Count);
        Assert.All(fresh.Value, e => Assert.True(Math.Abs(e.Center().Y - d) < 1e-3, $"a new edge at {e.Center()}, off the plane y = {d}"));
        // The last operation brought the box in: what it made, and for the union the box's own edges, all on the box, none
        // the torus's moved seam (y = d to 20 + d)
        var last = made.Edges(Select.Last);
        Assert.True(last.IsSuccess, last.Error?.Message);
        Assert.All(last.Value, e => Assert.True(e.Center().Y > d - 1e-3, $"a last edge at {e.Center()}, off the box"));
        if (!fuse)
            Assert.Equal(2, last.Value.Count);
    }

    // Review 4's F3 (kernel decision 90325): a pocket whose face y = 3e-6 runs along a trimmed cylinder's seam moves the seam,
    // which restarts both rim circles. Round 4 made each old seam end the image of both new ends, so the bottom rim's vertex
    // was credited to the trim and the trimmed top's to the cylinder. Each rim vertex is now its own end's, as at the base
    [Fact]
    public void A_pocket_along_a_trimmed_cylinder_seam_credits_each_rim_vertex_to_its_own_step()
    {
        var x = new Vector3D(1, 0, 0);
        var z = new Vector3D(0, 0, 1);
        Part cyl = new Cylinder(5, 10);
        Part step1 = cyl - new Box(20, 20, 4, placement: Placement.FromFrame(Frame3D.At(new Point3D(0, 0, 5), x, z)));
        Part made = step1 - new Box(2, 1, 4, placement: Placement.FromFrame(Frame3D.At(new Point3D(5, 0.5 + 3e-6, 0), x, z)));
        foreach (MadeByIncluding including in new[] { MadeByIncluding.Own, MadeByIncluding.Shared })
        {
            foreach ((Part step, double height) in new[] { (step1, 3.0), (cyl, -5.0) })
            {
                var vertices = made.VerticesMadeBy(step, including);
                Assert.True(vertices.IsSuccess, vertices.Error?.Message);
                Assert.Single(vertices.Value);
                Assert.Equal(height, vertices.Value[0].Center().Z, 1e-6);
                // And the edges: each step's on its own rim or along the seam, never the other rim
                var edges = made.EdgesMadeBy(step, including);
                Assert.True(edges.IsSuccess, edges.Error?.Message);
                Assert.NotEmpty(edges.Value);
                Assert.DoesNotContain(edges.Value, e => Math.Abs(e.Center().Z - (height == 3.0 ? -5.0 : 3.0)) < 1e-6);
            }
        }
    }

    // The split lane's review 5, M1: the layer's Boolean, made unchecked, is made again with its spheres turned where a pole
    // lies on the other input (kernel decision 2820); a bug met in that turning failed silently, the layer keeping its first
    // result (spheres 1e-3 apart along (1, 1, 0): the whole first sphere for their common). Now it fails with
    // kerf.engine-fault. The kernel's test hook is internal, so it is set by reflection
    [Fact]
    public void A_common_of_spheres_whose_turning_meets_a_bug_fails_with_the_fault()
    {
        double d = 1e-3 / Math.Sqrt(2);
        var a = new Sphere(100);
        var b = new Sphere(100, placement: Placement.FromFrame(Frame3D.At(new Point3D(d, d, 0))));
        Assert.True(a.Intersect(b).IsSuccess);
        var hook = typeof(Kerf.Booleans.BooleanOperations).Assembly.GetType("Kerf.Booleans.TurnedSpheres", throwOnError: true)!
            .GetField("s_looking", System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic)!;
        hook.SetValue(null, (Action<Kerf.Topology.Face>)(static _ => throw new NullReferenceException("planted by the test")));
        try
        {
            var common = a.Intersect(b);
            Assert.True(common.IsFailure, "the bug was swallowed: the first result kept");
            Assert.Contains(common.Diagnostics, x => x.IsError && x.Code == DiagnosticCode.EngineFault);
        }
        finally
        {
            hook.SetValue(null, null);
        }
    }
}
