using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Kernel decision 90651 (lane FBX, from SC4's SolidCraft oracle): a trimmed face's optimal box is its own, or said not to
/// be. A side whose surface's extreme lay in the face's parameter range but out of the face (in a hole, or cut away by a
/// trim) was the untrimmed surface's, called known: a 40 mm cube intersected with a sphere of radius 25 was ±25 in x and y.
/// The reference is independent of the box code: every edge sampled 4,000 times, plus the closed-form interior critical
/// points of each sphere and torus face kept where the face holds them (<c>IsInside</c>), or for a free-form face the
/// planes that trim it.
/// </summary>
public class TrimmedFaceBoundsTests
{
    private static Part Rx(Part p) => Placement.Rotation(new Axis3D(Point3D.Origin, new Direction3D(0, 1, 0)), Angle.FromDegrees(90)) * p;

    private static Part Slab() => new Box(20, 200, 200);

    private static Edge L(Point3D a, Point3D b) => global::Kerf.Construction.ShapeFactory.Line(a, b).Value;

    private static Point3D P(double x, double z) => new(x, 0, z);

    private static Shape Profile(params Edge[] edges) =>
        global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder(edges).Value).Value;

    private static Part Bulge() =>
        Loft([new Circle(10), Placement.Translation(0, 0, 10) * new Circle(20), Placement.Translation(0, 0, 20) * new Circle(10)]).Value.Part;

    private static Part RevolvedSpline() =>
        Revolve([Profile(new Spline(P(0, -10), P(8, -6), P(12, 0), P(7, 6), P(0, 10)).Edge, L(P(0, 10), P(0, -10)))], Axis3D.ZAxis, Angle.FromDegrees(360)).Value;

    private static Part RevolvedBezier() =>
        Revolve([Profile(new Bezier([P(2, 0), P(14, 10), P(2, 20)], [1, 3, 1]).Edge, L(P(2, 20), P(0, 20)), L(P(0, 20), P(0, 0)), L(P(0, 0), P(2, 0)))],
                Axis3D.ZAxis, Angle.FromDegrees(360)).Value;

    public static TheoryData<string> AnalyticCases => ["cube & sphere", "sphere & tall box", "sphere - x hole", "tilted sphere & cube", "moved sphere & box",
                                                        "sphere & slab", "revolved half-disk & slab", "torus & slab", "sphere - z hole", "box - sphere corner",
                                                        "hemisphere", "cylinder & sphere", "cone & sphere", "torus part"];

    private static Part Make(string name) => name switch
    {
        "cube & sphere" => new Box(40, 40, 40) & new Sphere(25),
        "sphere & tall box" => new Sphere(25) & new Box(40, 40, 50),
        "sphere - x hole" => new Sphere(25) - Rx(new Cylinder(5, 60)),
        "tilted sphere & cube" => Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(30), Angle.FromDegrees(10)) * new Sphere(25) & new Box(40, 40, 40),
        "moved sphere & box" => Placement.Translation(3, 4, 5) * new Sphere(25) & new Box(40, 44, 46),
        "sphere & slab" => new Sphere(25) & Slab(),
        "revolved half-disk & slab" => Revolve([Profile(new ThreePointArc([P(0, -15), P(15, 0), P(0, 15)]).Edge, L(P(0, 15), P(0, -15)))], Axis3D.ZAxis, Angle.FromDegrees(360)).Value & Slab(),
        "torus & slab" => new Torus(20, 5) & Slab(),
        "sphere - z hole" => new Sphere(25) - new Cylinder(5, 60),
        "box - sphere corner" => new Box(40, 40, 40) - Placement.Translation(20, 20, 20) * new Sphere(10),
        "hemisphere" => new Sphere(25) - Placement.Translation(0, 0, 20) * new Box(60, 60, 40),
        "cylinder & sphere" => new Cylinder(10, 40) & new Sphere(15),
        "cone & sphere" => new Cone(15, 5, 30) & new Sphere(14),
        "torus part" => new Torus(10, 3, majorAngle: Angle.FromDegrees(200)),
        "torus - x hole" => new Torus(20, 5) - Rx(new Cylinder(3, 80)),
        "torus & box" => new Torus(20, 5) & new Box(44, 44, 20),
        "tilted torus & box" => Placement.Rotation(Angle.FromDegrees(35), Angle.FromDegrees(10), Angle.FromDegrees(0)) * new Torus(20, 5) & new Box(44, 44, 20),
        _ => throw new ArgumentException(name),
    };

    // The reference box: edges sampled, and the closed-form critical points of sphere and torus faces that the face holds
    private static double[] Reference(Part part)
    {
        var b = new[] { double.MaxValue, double.MaxValue, double.MaxValue, double.MinValue, double.MinValue, double.MinValue };
        void Add(Point3D p)
        {
            double[] c = [p.X, p.Y, p.Z];
            for (int k = 0; k < 3; k++)
            {
                (b[k], b[k + 3]) = (Math.Min(b[k], c[k]), Math.Max(b[k + 3], c[k]));
            }
        }
        foreach (Edge e in part.Edges())
        {
            for (int i = 0; i <= 4000; i++)
            {
                Add(e.PositionAt(i / 4000.0));
            }
        }
        Vector3D[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
        foreach (Face f in part.Faces())
        {
            var points = new List<Point3D>();
            switch (f.AsSurface())
            {
                case SphericalSurface sphere:
                    foreach (Vector3D d in axes)
                    {
                        points.Add(sphere.CoordinateSystem.Origin + sphere.Radius * d);
                        points.Add(sphere.CoordinateSystem.Origin - sphere.Radius * d);
                    }
                    break;
                case ToroidalSurface torus:
                    Direction3D zd = torus.CoordinateSystem.ZDirection;
                    var z = new Vector3D(zd.X, zd.Y, zd.Z);
                    foreach (Vector3D d in axes)
                    {
                        Vector3D radial = d - d.Dot(z) * z;
                        if (radial.Magnitude < 1e-12)
                        {
                            continue;   // the tube's top and bottom circles: on the seam edges of these faces
                        }
                        radial /= radial.Magnitude;
                        foreach (int a in new[] { -1, 1 })
                        {
                            foreach (int r in new[] { -1, 1 })
                            {
                                points.Add(torus.CoordinateSystem.Origin + r * torus.MajorRadius * radial + a * torus.MinorRadius * d);
                            }
                        }
                    }
                    break;
            }
            foreach (Point3D p in points.Where(p => f.IsInside(p, 1e-6)))
            {
                Add(p);
            }
        }
        return b;
    }

    private static double[] Sides(BoundingBox box) => [box.Minimum.X, box.Minimum.Y, box.Minimum.Z, box.Maximum.X, box.Maximum.Y, box.Maximum.Z];

    [Theory]
    [MemberData(nameof(AnalyticCases))]
    public void A_trimmed_sphere_or_torus_has_its_own_tight_box(string name)
    {
        Part part = Make(name);
        double[] reference = Reference(part), sides = Sides(part.Bounds().Value);
        Assert.Equal(ShapeBoxKind.Known, part.CheckedBounds().Kind);
        for (int side = 0; side < 6; side++)
        {
            // Never short (beyond the edges' sampling), and tight to a millionth of the size
            double over = side < 3 ? reference[side] - sides[side] : sides[side] - reference[side];
            Assert.True(over >= -1e-9 && over <= 2e-6 * Math.Max(1, Math.Abs(reference[side])), $"{name} side {side}: {sides[side]} against {reference[side]}");
        }
    }

    [Fact]
    public void The_reported_case_is_twenty_each_way()
    {
        BoundingBox box = (new Box(40, 40, 40) & new Sphere(25)).Bounds().Value;
        foreach (double side in Sides(box))
        {
            Assert.Equal(20, Math.Abs(side), 5);
        }
        BoundingBox tall = (new Sphere(25) & new Box(40, 40, 50)).Bounds().Value;
        Assert.Equal(20, tall.Maximum.X, 5);
        Assert.Equal(20, tall.Maximum.Y, 5);
        Assert.Equal(25, tall.Maximum.Z, 5);
    }

    // Free-form and revolved faces cut by the slab |x| <= 10 (or holed through their widest point): the slab's planes give x,
    // the box is known
    [Theory]
    [InlineData("bulge loft & slab")]
    [InlineData("revolved spline & slab")]
    [InlineData("revolved rational bezier & slab")]
    public void A_free_form_or_revolved_face_cut_by_a_slab_is_ten_each_way(string name)
    {
        Part part = name switch
        {
            "bulge loft & slab" => Bulge() & Slab(),
            "revolved spline & slab" => RevolvedSpline() & Slab(),
            _ => RevolvedBezier() & Slab(),
        };
        ShapeBox checkedBox = part.CheckedBounds();
        Assert.Equal(ShapeBoxKind.Known, checkedBox.Kind);
        BoundingBox box = checkedBox.Box;
        Assert.InRange(box.Maximum.X, 10 - 1e-9, 10 + 2e-5);
        Assert.InRange(box.Minimum.X, -10 - 2e-5, -10 + 1e-9);
    }

    [Fact]
    public void A_hole_through_a_free_form_faces_widest_point_narrows_its_box()
    {
        Part bulge = Bulge() - Placement.Translation(0, 0, 10) * Rx(new Cylinder(3, 60));
        double reference = Reference(bulge)[3];   // the hole's rim: its edges
        Assert.Equal(ShapeBoxKind.Known, bulge.CheckedBounds().Kind);
        Assert.InRange(bulge.Bounds().Value.Maximum.X, reference - 1e-9, reference + 2e-5);
        Assert.True(reference < 19.8);

        Part spline = RevolvedSpline() - Rx(new Cylinder(3, 60));
        double rim = Reference(spline)[3];
        Assert.Equal(ShapeBoxKind.Known, spline.CheckedBounds().Kind);
        Assert.InRange(spline.Bounds().Value.Maximum.X, rim - 1e-9, rim + 2e-5);
        Assert.True(rim < 11.7);
    }

    // A torus face that wraps round both its periods (a hole through its tube, or a box leaving its inner side whole) has no
    // parameter a ray can run along without wrapping: its uncut sides aren't proved, so the box is said not to be known
    // (measured from a mesh, or an enclosure), and still holds the part
    [Theory]
    [InlineData("torus - x hole")]
    [InlineData("torus & box")]
    [InlineData("tilted torus & box")]
    public void A_torus_face_wrapping_both_ways_is_said_not_tight(string name)
    {
        Part part = Make(name);
        ShapeBox checkedBox = part.CheckedBounds();
        Assert.NotEqual(ShapeBoxKind.Known, checkedBox.Kind);
        double[] reference = Reference(part), sides = Sides(checkedBox.Enclosure);
        for (int side = 0; side < 6; side++)
        {
            double over = side < 3 ? reference[side] - sides[side] : sides[side] - reference[side];
            Assert.True(over >= -1e-9, $"{name} side {side}: {sides[side]} short of {reference[side]}");
        }
    }
}
