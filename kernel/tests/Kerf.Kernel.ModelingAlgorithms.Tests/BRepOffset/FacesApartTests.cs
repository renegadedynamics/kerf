// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>The proof that two flat or round faces lie apart (decision 86604): it finds the pairs that do, and never one that meets.</summary>
public class FacesApartTests(ITestOutputHelper output)
{
    private const double Reach = 2e-7;

    private static Shape Ring(double z, double round, double tube) => Solid.Torus(round, tube, new Frame3D(new Point3D(0, 0, z), Direction3D.D.Z)).Value.Shape;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    [Theory]
    [InlineData(1, true)]
    [InlineData(0.1, true)]
    // More cells than are tried, three million and more: nothing is said, and the distance is asked for
    [InlineData(1e-3, false)]
    [InlineData(0, false)]
    [InlineData(-1e-3, false)]
    public void A_torus_and_a_plane_are_told_apart_by_their_gap(double gap, bool apart)
    {
        Face ring = Ring(0, 7, 2).AllFaces()[0];
        foreach (Face side in Box(-20, -20, 2 + gap, 20, 20, 9).AllFaces().Where(f => f.AllVertices().All(v => v.Point.Z < 5)))
        {
            Assert.Equal(apart, FacesApart.Proved(ring, side, Reach));
            Assert.Equal(apart, FacesApart.Proved(side, ring, Reach));
        }
    }

    // Where the surfaces cross but the faces, cut short of there, don't: a rod through a plate's hole, and a ring through it
    [Fact]
    public void A_hole_s_plate_is_apart_from_what_goes_through_the_hole()
    {
        Shape plate = Box(-20, -20, -1, 20, 20, 1).Cut(Solid.Cylinder(6, 9, new Frame3D(new Point3D(0, 0, -4), Direction3D.D.Z)).Value.Shape).Value.Shape;
        Face top = plate.AllFaces().Single(static f => f.AllVertices().All(static v => v.Point.Z > 0.5));
        Shape rod = Solid.Cylinder(5, 20, new Frame3D(new Point3D(0, 0, -10), new Direction3D(0.05, 0, 1))).Value.Shape;
        Shape ring = Solid.Torus(5, 1, new Frame3D(new Point3D(5, 0, 0), Direction3D.D.Y)).Value.Shape, clear = Solid.Torus(4, 1, new Frame3D(new Point3D(0, 0, 1), Direction3D.D.Z)).Value.Shape;
        foreach (Face face in rod.AllFaces())
        {
            Assert.True(FacesApart.Proved(top, face, Reach));
        }
        Assert.True(FacesApart.Proved(top, clear.AllFaces()[0], Reach));
        Assert.False(FacesApart.Proved(top, ring.AllFaces()[0], Reach));
    }

    // Faces that end on a hyperbola or a parabola, a cone's side cut by a plane along its axis or along its side: no edge of either had a bound,
    // and the distance was asked for, at 2.5 s a pair and more
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_cone_s_side_cut_to_a_hyperbola_or_a_parabola_is_told_apart(bool along)
    {
        Shape cone = Solid.Cone(10, 0, 20, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z)).Value.Shape;
        // (the side falls 2 for each 1 out)
        var frame = along ? new Frame3D(new Point3D(3, 0, 0), new Direction3D(2, 0, 1)) : new Frame3D(new Point3D(3, 0, 0), Direction3D.D.X);
        Shape cut = cone.Cut(Solid.Cylinder(40, 40, frame).Value.Shape).Value.Shape;
        Face side = cut.AllFaces().Single(static f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Cone);
        CurveKind ends = along ? CurveKind.Parabola : CurveKind.Hyperbola;
        Assert.Contains(side.AllEdges(), e => new EdgeCurveAdaptor(e).GetType() == ends);
        Face near = Box(-20, -20, -2, 20, 20, -0.1).AllFaces().Single(static f => f.AllVertices().All(static v => v.Point.Z > -1));
        Face across = Box(-20, -20, -2, 20, 20, 5).AllFaces().Single(static f => f.AllVertices().All(static v => v.Point.Z > 4));
        Assert.True(FacesApart.Proved(side, near, Reach));
        Assert.True(FacesApart.Proved(near, side, Reach));
        Assert.False(FacesApart.Proved(side, across, Reach));
    }

    // Every pair of faces of random solids, near each other: none proved apart that points of the two come within a hundredth of the truth of
    [Fact]
    public void No_faces_that_meet_are_proved_apart()
    {
        var random = new Random(7);
        double U(double a, double b) => a + (b - a) * random.NextDouble();
        Shape Any()
        {
            var frame = new Frame3D(new Point3D(U(-4, 4), U(-4, 4), U(-4, 4)), new Direction3D(U(-1, 1), U(-1, 1), U(0.1, 1)));
            Shape one = random.Next(5) switch
            {
                0 => Solid.Torus(U(3, 6), U(0.5, 2.5), frame).Value.Shape,
                1 => Solid.Sphere(U(1, 5), frame).Value.Shape,
                2 => Solid.Cylinder(U(1, 4), U(2, 8), frame).Value.Shape,
                3 => Solid.Cone(U(1, 4), U(0, 4) + 0.5, U(2, 8), frame).Value.Shape,
                _ => Box(U(-6, -1), U(-6, -1), U(-6, -1), U(1, 6), U(1, 6), U(1, 6)),
            };
            double at = U(-2, 2);
            return random.Next(3) > 0 && one.Cut(Box(at, -30, -30, 40, 30, 30)).TryGetValue(out ShapeWithHistory<Shape>? cut) && cut.Shape.AllFaces().Length > 0 ? cut.Shape : one;
        }
        int proved = 0, near = 0, met = 0;
        for (int i = 0; i < 150; i++)
        {
            Shape one = Any(), two = Any();
            foreach (Face a in one.AllFaces())
            {
                foreach (Face b in two.AllFaces())
                {
                    bool apart = FacesApart.Proved(a, b, Reach);
                    // Whether they meet, by their Boolean's section
                    bool meet = BooleanOperations.Section([a], [b]).TryGetValue(out ShapeWithHistory<Shape>? section) && section.Shape.AllEdges().Length > 0;
                    Assert.False(apart && meet, $"{i}: proved apart, and they cross");
                    (proved, met, near) = (proved + (apart ? 1 : 0), met + (meet ? 1 : 0), near + (!apart && !meet ? 1 : 0));
                }
            }
        }
        output.WriteLine($"apart and proved so {proved}, crossing {met}, apart by the section but not proved {near}");
        Assert.True(proved > 20 * near, $"{near} of {proved + near} pairs apart weren't proved so");
    }
}
