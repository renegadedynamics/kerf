// Kerf: tests of the work a distance leaves out and of what is kept from one point or line to the next (decisions 84201 to
// 84203): counts of the work, not times, and the same bits as a tool made afresh.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Runtime.CompilerServices;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Collections;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Measurement.Distance;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Issues 153, 168 and 169: a distance that classified a point of a pierced cylinder for each of 20,000 boxes, and a grid and a
/// polyhedron of one surface made again for every point projected onto it.
/// </summary>
public class WorkKeptBetweenPointsTests
{
    private static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    // A height field of nu by nv poles, bent in both directions
    private static BSplineSurface Wavy(int nu, int nv, double phase = 0)
    {
        static NCollection_Array1<double> Knots(int n)
        {
            var knots = new NCollection_Array1<double>(1, n - 2);
            for (int i = 1; i <= n - 2; i++)
            {
                knots[i] = i - 1;
            }
            return knots;
        }
        static NCollection_Array1<int> Mults(int n)
        {
            var mults = new NCollection_Array1<int>(1, n - 2);
            for (int i = 1; i <= n - 2; i++)
            {
                mults[i] = i == 1 || i == n - 2 ? 4 : 1;
            }
            return mults;
        }
        var poles = new NCollection_Array2<Point3D>(1, nu, 1, nv);
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                poles[i + 1, j + 1] = new Point3D(2.0 * i, 2.0 * j, Math.Sin(0.7 * i + phase) + 0.8 * Math.Cos(0.5 * j));
            }
        }
        return new BSplineSurface(poles, Knots(nu), Knots(nv), Mults(nu), Mults(nv), 3, 3);
    }

    private static Face WavyFace(int nu, int nv, double phase = 0) => Face.FromSurface(Wavy(nu, nv, phase)).Value;

    private static Surface SurfaceOf(Face face)
    {
        Assert.True(face.TryGetSurface(out Surface? surface));
        return surface;
    }

    private static Point3D Asked(int i) => new(1.3 + 0.37 * i, 2.1 + 0.23 * i, 6.0 - 0.41 * i);

    // --- Distances

    [Theory]
    [InlineData(1, 41)]
    [InlineData(3, 41)]
    [InlineData(2, 27)]
    public void A_distance_from_a_pierced_cylinder_classifies_only_the_points_that_could_be_nearest(int pegs, double height)
    {
        // The hub's side, pierced by pegs, against a small plate above its cap: the pair's search along the hub's axis finds
        // only points off the side
        Shape hub = Solid.Cylinder(6, 10).Value.Shape;
        for (int i = 0; i < pegs; i++)
        {
            double a = 0.3 + 2 * Math.PI * i / pegs;
            var frame = new Frame3D(new Point3D(4 * Math.Cos(a), 4 * Math.Sin(a), 5), new Direction3D(Math.Cos(a), Math.Sin(a), 0));
            hub = hub.Fuse(Solid.Cylinder(2, 8, frame).Value.Shape).Value.Shape;
        }
        Shape plate = Moved(Solid.Box(3, 3, 2).Value.Shape, -1.5, -1.5, height - 1);

        PairNearest.s_sidesClassified = 0;
        DistanceResult distance = hub.Distance(plate).Value;

        Assert.Equal(height - 11, distance.Value, 1e-12);
        Assert.InRange(PairNearest.s_sidesClassified, 0, 2000);
    }

    [Theory]
    [InlineData(0.8, 0, 0.3)]
    [InlineData(2.1, 0, 0.3)]
    [InlineData(0.8, 0.12, 0.18)]
    public void A_pin_in_a_bore_crossed_by_a_round_hole_is_as_near_as_the_bores_side(double hole, double aside, double expected)
    {
        // Issue 229: the pin's side is as near all along the hole's rim, and the hole's whole side runs through the pin
        var across = new Frame3D(new Point3D(-20, 0, 0), new Direction3D(1, 0, 0));
        Shape body = Moved(Solid.Box(18, 18, 22).Value.Shape, -9, -9, -11)
            .Cut(Moved(Solid.Cylinder(4.5, 40).Value.Shape, 0, 0, -20)).Value.Shape
            .Cut(Solid.Cylinder(hole, 40, across).Value.Shape).Value.Shape;
        Shape pin = Moved(Solid.Cylinder(4.2, 17).Value.Shape, aside, 0, -8.5);

        PairNearest.s_sidesClassified = 0;
        Result<DistanceResult> distance = pin.Distance(body);

        Assert.Empty(distance.Diagnostics);
        Assert.InRange(PairNearest.s_sidesClassified, 0, 2000);
        // The hole's rim is a spline within 1e-7 of where the sides cross
        Assert.Equal(expected, distance.Value.Value, 1e-7);
        Assert.InRange(Math.Abs(distance.Value.Value - expected), 0, distance.Value.Uncertainty);
    }

    [Fact]
    public void Cylinders_whose_sides_cross_are_still_found_to_touch()
    {
        // A rod through the middle of a tube's wall, neither's edge near the crossing
        Face side = Solid.Cylinder(5, 30).Value.Shape.SubShapes<Face>().First(f => SurfaceOf(f) is CylindricalSurface);
        var across = new Frame3D(new Point3D(-20, 1, 15), new Direction3D(1, 0.2, 0.1));
        Face rod = Solid.Cylinder(2, 40, across).Value.Shape.SubShapes<Face>().First(f => SurfaceOf(f) is CylindricalSurface);

        Assert.Equal(0, side.Distance(rod).Value.Value, 1e-6);
        Assert.Equal(0, rod.Distance(side).Value.Value, 1e-6);
    }

    // A band of 2.5 round a cylinder of 5, rising by 4 a turn, in one face
    private static Face Band(double turns)
    {
        var surface = new CylindricalSurface(CoordinateSystem.World, 5);
        double u = 2 * Math.PI * turns, rise = 4 * turns;
        Edge Line(double u0, double v0, double u1, double v1)
        {
            var along = new Vector2D(u1 - u0, v1 - v0);
            return ShapeFactory.FromCurve(new LineCurve2D(new Point2D(u0, v0), new Direction2D(along.X, along.Y)), surface,
                                          new Interval(0, along.Magnitude)).Value;
        }

        Wire boundary = ShapeFactory.FromEdges([Line(0, 0, u, rise), Line(u, rise, u, rise + 2.5), Line(u, rise + 2.5, 0, 2.5), Line(0, 2.5, 0, 0)]).Value;
        return ShapeFactory.FromSurface(surface, boundary: boundary).Value;
    }

    [Theory]
    [InlineData(0.9, 0.3)]
    [InlineData(0.9, 0.7)]
    [InlineData(1.5, 1.25)]
    [InlineData(3, 1.7)]
    [InlineData(3, 2.4)]
    public void A_crossing_inside_both_faces_is_never_proved_away(double turns, double at)
    {
        // Decision 84205: the rod dips 0.3 into the band's middle, in its first turn or a later one, and each one's boundary is
        // more than 0.3 from the other. Distance itself finds the crossing later, by a section, so the search is asked here
        double angle = 2 * Math.PI * at;
        var across = new Direction3D(-Math.Sin(angle), Math.Cos(angle), 0);
        var middle = new Point3D(5.7 * Math.Cos(angle), 5.7 * Math.Sin(angle), 4 * at + 1.25);
        var frame = new Frame3D(middle.Translated(new Vector3D(across) * -4), across);
        Face band = Band(turns);
        Face rod = Solid.Cylinder(1, 8, frame).Value.Shape.SubShapes<Face>().First(f => SurfaceOf(f) is CylindricalSurface);

        foreach ((Shape a, Shape b) in new (Shape, Shape)[] { (band, rod), (rod, band) })
        {
            PairNearest.Outcome found = PairNearest.Search(a, b, 0.3, 1e-7, 0);
            double least = found.Proven ? found.Distance : found.Lower;
            Assert.True(least <= 1e-7, $"proved no nearer than {least}, but they cross");
        }
    }

    // --- Points onto a surface

    [Fact]
    public void Points_projected_onto_one_frozen_spline_give_a_fresh_projectors_bits_from_one_grid()
    {
        Surface surface = SurfaceOf(WavyFace(11, 9));
        LentToolCounts.s_projectorsMade = 0;
        for (int i = 0; i < 40; i++)
        {
            Point3D p = Asked(i % 23);
            Same(Fresh(surface, p), surface.Project(p));
        }
        Assert.Equal(1, LentToolCounts.s_projectorsMade);
    }

    [Fact]
    public void Points_projected_from_many_threads_and_surfaces_give_a_fresh_projectors_bits()
    {
        // More surfaces than are kept, so tools are lent, dropped and made again
        Surface[] surfaces = [.. Enumerable.Range(0, 11).Select(i => SurfaceOf(WavyFace(6 + i % 4, 7, 0.1 * i)))];
        Parallel.For(0, 400, i => Same(Fresh(surfaces[i * 7 % 11], Asked(i % 31)), surfaces[i * 7 % 11].Project(Asked(i % 31))));
    }

    [Fact]
    public void A_surface_that_can_still_change_keeps_no_projector()
    {
        BSplineSurface surface = Wavy(7, 7);
        LentToolCounts.s_projectorsMade = 0;
        surface.Project(Asked(1));
        surface.Project(Asked(2));
        Assert.Equal(0, LentToolCounts.s_projectorsMade);
    }

    private static ImmutableArray<SurfacePoint> Fresh(Surface surface, Point3D p)
    {
        var projection = new ProjectPointOnSurface(p, surface);
        return [.. Enumerable.Range(1, projection.NbPoints()).Select(i =>
        {
            projection.Parameters(i, out double u, out double v);
            return new SurfacePoint(u, v, projection.Point(i), projection.Distance(i));
        }).OrderBy(static s => s.Distance)];
    }

    private static void Same(ImmutableArray<SurfacePoint> expected, ImmutableArray<SurfacePoint> found)
    {
        Assert.Equal(expected.Length, found.Length);
        for (int i = 0; i < expected.Length; i++)
        {
            Assert.Equal((Bits(expected[i].U), Bits(expected[i].V), Bits(expected[i].Distance)), (Bits(found[i].U), Bits(found[i].V), Bits(found[i].Distance)));
        }
    }

    // --- Lines through a shape

    private static Line3D Through(int i) => new(new Point3D(2.2 + 0.31 * i, 1.7 + 0.27 * i, 9), new Direction3D(0.02 * i, 0.1, -1));

    private static List<(long, long, long, Containment)> Fresh(Shape shape, Line3D line, double tolerance)
    {
        var found = new List<(long, long, long, Containment)>();
        var inter = new CurveShapeIntersector();
        for (inter.Init(shape, line, tolerance); inter.More(); inter.Next())
        {
            found.Add((Bits(inter.W()), Bits(inter.U()), Bits(inter.V()), inter.State()));
        }
        return [.. found.OrderBy(static h => BitConverter.Int64BitsToDouble(h.Item1))];
    }

    private static List<(long, long, long, Containment)> Kept(Shape shape, Line3D line, double tolerance) =>
        [.. shape.Intersect(line, tolerance).Value.Select(static h => (Bits(h.LineParameter), Bits(h.U), Bits(h.V), h.Containment))];

    [Fact]
    public void Lines_through_one_frozen_face_give_a_fresh_intersectors_bits_from_one_polyhedron()
    {
        Shape face = WavyFace(12, 10);
        ThePolyhedronOfHInter.s_made = 0;
        var kept = Enumerable.Range(0, 30).Select(i => Kept(face, Through(i), 1e-7)).ToList();
        Assert.Equal(1, ThePolyhedronOfHInter.s_made);
        Assert.Contains(kept, static k => k.Count > 0);
        for (int i = 0; i < 30; i++)
        {
            Assert.Equal(Fresh(face, Through(i), 1e-7), kept[i]);
        }
    }

    [Fact]
    public void One_shape_at_other_placements_orientations_and_tolerances_gives_a_fresh_intersectors_bits()
    {
        Shape face = WavyFace(12, 10);
        Shape[] shapes = [face, Moved(face, 0.5, -0.4, 1), face.Reversed(), face];
        for (int i = 0; i < 60; i++)
        {
            double tolerance = i % 5 == 0 ? 1e-4 : 1e-7;
            Assert.Equal(Fresh(shapes[i * 3 % 4], Through(i % 28), tolerance), Kept(shapes[i * 3 % 4], Through(i % 28), tolerance));
        }
    }

    // --- What is kept

    [Fact]
    public void Lent_tools_are_lent_once_and_only_the_last_few_that_fit_are_kept()
    {
        var lent = new LentTools<object, string>(3, 100);
        object[] keys = [.. Enumerable.Range(0, 6).Select(static _ => new object())];

        lent.Give(keys[0], "a", 10);
        Assert.Equal("a", lent.Take(keys[0]));
        Assert.Null(lent.Take(keys[0]));

        // The oldest gives way to a fourth
        for (int i = 0; i < 4; i++)
        {
            lent.Give(keys[i], $"{i}", 10);
        }
        Assert.Null(lent.Take(keys[0]));
        Assert.Equal("3", lent.Take(keys[3]));

        // and as many as it takes to one that is large; one larger than all is not kept, nor drops what is
        lent.Give(keys[4], "large", 95);
        Assert.Null(lent.Take(keys[1]));
        Assert.Null(lent.Take(keys[2]));
        lent.Give(keys[5], "too large", 101);
        Assert.Null(lent.Take(keys[5]));
        Assert.Equal("large", lent.Take(keys[4]));
        Assert.InRange(lent.Bytes, 0, 100);
    }

    [Fact]
    public void A_tool_goes_with_its_object()
    {
        var lent = new LentTools<object, object>(3, 100);
        WeakReference tool = Lend(lent);
        for (int i = 0; i < 10 && tool.IsAlive; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.False(tool.IsAlive);

        [MethodImpl(MethodImplOptions.NoInlining)]
        static WeakReference Lend(LentTools<object, object> lent)
        {
            object key = new(), tool = new();
            lent.Give(key, tool, 1);
            return new WeakReference(tool);
        }
    }
}
