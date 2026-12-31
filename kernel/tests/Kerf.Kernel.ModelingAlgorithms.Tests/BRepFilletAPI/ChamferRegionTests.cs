// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Chamfers as wide as a face beside them, and at corners whose walls lean differently, cut as the region they take (lane CRN; decisions 189601
/// to 189604). Volumes are closed forms, or of convex cells counted apart from Kerf.
/// </summary>
public class ChamferRegionTests
{
    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Wire Rectangle(double x0, double y0, double x1, double y1, double z) =>
        Wire.Polygon([new(x0, y0, z), new(x1, y0, z), new(x1, y1, z), new(x0, y1, z)], closed: true).Value;

    // A 100 x 60 x 30 slab with a basin 20 deep, its mouth (20, rim) to (80, 50) and its floor the rectangle given. Lofted: its walls and their edges
    // are splines, though flat and straight, as SolidCore's cases 1080 and 5835 have them
    private static Shape Basin(double rim, double x0, double y0, double x1, double y1, bool lofted)
    {
        Shape hollow;
        if (lofted)
        {
            hollow = Sweeps.Loft([Rectangle(x0, y0, x1, y1, 10), Rectangle(20, rim, 80, 50, 30)], new LoftOptions { Ruled = true }).Value.Shape;
        }
        else
        {
            Point3D[] p = [new(x0, y0, 10), new(x1, y0, 10), new(x1, y1, 10), new(x0, y1, 10), new(20, rim, 30), new(80, rim, 30), new(80, 50, 30), new(20, 50, 30)];
            hollow = ChamferConvexTests.Polyhedron(p, [0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]);
        }
        return Block(0, 0, 0, 100, 60, 30).Cut(hollow).Value.Shape;
    }

    private static Edge At(Shape shape, double x, double y, double z) =>
        shape.AllEdges().First(e => e.AllVertices() is [var a, var b] && Math.Abs(((a.Point.X + b.Point.X) / 2) - x) < 1e-6 && Math.Abs(((a.Point.Y + b.Point.Y) / 2) - y) < 1e-6
                                    && Math.Abs(((a.Point.Z + b.Point.Z) / 2) - z) < 1e-6);

    private static Edge[] Rim(Shape basin, double rim, string which) =>
        [.. which.Select(c => c switch { 'f' => At(basin, 50, rim, 30), 'r' => At(basin, 80, (rim + 50) / 2, 30), 'b' => At(basin, 50, 50, 30), _ => At(basin, 20, (rim + 50) / 2, 30) })];

    private static Shape Right(Result<ShapeWithHistory<Shape>> made, double volume, int faces, double tolerance = 1e-6)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Shape shape = made.Value.Shape;
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(shape).IsValid());
        Assert.Single(shape.AllSolids());
        Assert.Equal(volume, shape.IntegrateVolume().Value, tolerance);
        Assert.Equal(faces, shape.AllFaces().Length);

        // No sliver where a face went
        Assert.All(shape.AllEdges().Where(static e => e.AllVertices().Length == 2), e => Assert.True(e.AllVertices()[0].Point.DistanceTo(e.AllVertices()[1].Point) > 1e-3));
        return shape;
    }

    private static void Refused(Shape shape, Edge[] edges, double length, double fits)
    {
        Result<ShapeWithHistory<Shape>> past = shape.Chamfer(edges, length);
        Assert.True(past.IsFailure);

        // The most that fits is looked for on one edge only: on several a try costs too much (189604)
        double limit = fits;
        if (edges.Length == 1 || past.Error!.Code == FilletDiagnostics.TooLarge)
        {
            Assert.Equal(FilletDiagnostics.TooLarge, past.Error!.Code);
            Assert.True(past.Error.TryGetValue(DiagnosticValue.Limit, out limit));
            Assert.Equal(fits, limit, 1e-7);
        }
        Assert.True(shape.Chamfer(edges, limit).IsSuccess);
    }

    // rim, floor, edges, length, volume, faces: SolidCore's cases 1080 and 5835 and their neighbours, by the prisms and mitres each chamfer takes
    [Theory]
    [InlineData(1, 30, 20, 70, 40, "f", 1, 144511.670954, 12)]
    [InlineData(1, 30, 20, 70, 40, "frbl", 0.5, 144510.166177, 15)]
    [InlineData(1, 30, 20, 70, 40, "fr", 1, 144489.686266, 13)]
    [InlineData(1, 30, 20, 70, 40, "frbl", 1, 144440.405811, 15)]
    [InlineData(1, 30, 11, 70, 40, "frbl", 1, 140235.181533, 15)]
    [InlineData(4, 30, 20, 70, 40, "fr", 2, 145957.326945, 13)]
    [InlineData(4, 30, 20, 70, 40, "fr", 4, 145429.248461, 13)]
    public void A_sloped_basins_rim_is_chamfered_up_to_its_width_whether_its_walls_are_planes_or_flat_splines(double rim, double x0, double y0, double x1, double y1, string edges, double length,
                                                                                                                double volume, int faces)
    {
        foreach (bool lofted in new[] { false, true })
        {
            Shape basin = Basin(rim, x0, y0, x1, y1, lofted);
            Right(basin.Chamfer(Rim(basin, rim, edges), length), volume, faces);
        }
    }

    [Fact]
    public void A_hair_off_the_rims_width_is_the_width_within_the_tolerance_and_past_it_is_refused_with_what_fits()
    {
        Shape basin = Basin(1, 30, 20, 70, 40, lofted: false);
        Edge[] front = Rim(basin, 1, "f");
        foreach (double hair in new[] { -5e-8, -1e-9, 1e-9, 5e-8 })
        {
            Right(basin.Chamfer(front, 1 + hair), 144511.670954, 12, 5e-6);
        }
        Refused(basin, front, 1 + 2e-7, 1);
        Refused(basin, front, 1.001, 1);
    }

    // Past a rim that ends at a convex edge, at corners, leaning walls or a shared face: what's right there isn't decided, and 3183 doesn't cover it (decision 189602).
    // The region would build each of these by itself
    [Theory]
    [InlineData(1, 30, 20, 70, 40, "f", 2)]
    [InlineData(1, 30, 11, 70, 40, "frbl", 2)]
    [InlineData(1, 30, 20, 70, 40, "fr", 2)]
    [InlineData(4, 30, 20, 70, 40, "frbl", 5)]
    public void Past_the_rims_width_it_stays_refused_and_what_it_says_fits_does(double rim, double x0, double y0, double x1, double y1, string edges, double length)
    {
        foreach (bool lofted in new[] { false, true })
        {
            Shape basin = Basin(rim, x0, y0, x1, y1, lofted);
            Refused(basin, Rim(basin, rim, edges), length, rim);
        }
    }

    // The dearest most that fits that is told, by the work its trial takes: at least a sixth of the limit is left, for what later changes to the engine add
    [Fact]
    public void The_dearest_size_told_leaves_room_in_a_trials_work()
    {
        Shape basin = Basin(1, 30, 11, 70, 40, lofted: true);
        long work = 0;
        ChamferMeet.TrialWorkForTests.Value = w => Interlocked.Add(ref work, w);
        try
        {
            Assert.True(basin.Chamfer(Rim(basin, 1, "frbl"), 2).Error!.TryGetValue(DiagnosticValue.Limit, out double most));
            Assert.Equal(1, most, 1e-7);
            Assert.InRange(work, 1000, ChamferMeet.MostTrialWork * 5 / 6);
        }
        finally
        {
            ChamferMeet.TrialWorkForTests.Value = null;
        }
    }

    // Told to go on past the rim, each chamfer is its own plane, cut where the slab is, and at a corner both: volumes by inclusion and exclusion of convex cells,
    // apart from Kerf. The first two are SolidCore's 1080 past the rim and its 5835 with two edges (decision 89624)
    [Theory]
    [InlineData(1, 30, 20, 70, 40, "f", 2, 144459.882858)]
    [InlineData(1, 30, 20, 70, 40, "fr", 2, 144372.054184)]
    [InlineData(1, 30, 11, 70, 40, "frbl", 2, 139957.660264)]
    [InlineData(4, 30, 20, 70, 40, "frbl", 5, 143793.931731)]
    public void Told_to_go_on_past_the_rim_a_basins_chamfers_are_cut_where_the_part_is(double rim, double x0, double y0, double x1, double y1, string edges, double length, double volume)
    {
        foreach (bool lofted in new[] { false, true })
        {
            Shape basin = Basin(rim, x0, y0, x1, y1, lofted);
            Result<ShapeWithHistory<Shape>> made = basin.Chamfer(Rim(basin, rim, edges), length, new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-4);
            Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        }
    }

    // A 60 x 40 x 10 plate, a 30 x 20 pocket 5 deep: a chamfer d long takes d²/2 along each edge and a corner of d³/3 at each corner of two
    [Theory]
    [InlineData(4, 19583.333333333333)]
    [InlineData(1, 20625)]
    [InlineData(2, 20333.333333333333)]
    public void A_pockets_rim_is_chamfered_down_to_its_floor_and_not_past_it(int count, double volume)
    {
        Shape plate = Block(0, 0, 0, 60, 40, 10).Cut(Block(15, 10, 5, 45, 30, 11)).Value.Shape;
        Edge[] rim = [.. new[] { At(plate, 30, 10, 10), At(plate, 45, 20, 10), At(plate, 30, 30, 10), At(plate, 15, 20, 10) }.Take(count)];
        Shape made = Right(plate.Chamfer(rim, 5), volume, 11);
        Assert.Equal(volume, made.IntegrateVolume().Value, 1e-7);

        // Past the floor, a concave edge: refused, with the most that fits (the owner's ruling, 28 December 2026; decision 189602)
        Refused(plate, rim, 5.5, 5);
        Refused(plate, rim, 5 + 1e-6, 5);
    }

    [Fact]
    public void Two_chamfers_that_use_up_the_face_between_them_are_built()
    {
        // SolidCore's 20450: rails 2 high, their end faces' long edges chamfered 1
        Shape block = Block(-5, -20, 0, 5, 20, 8).Cut(Block(-5, -20, 2, -3, 20, 6)).Value.Shape.Cut(Block(3, -20, 2, 5, 20, 6)).Value.Shape.Cut(Block(4.9, -20, 0, 5, 20, 2)).Value.Shape
            .Cut(Block(4.9, -20, 6, 5, 20, 8)).Value.Shape;
        Right(block.Chamfer([At(block, 4.9, 0, 8), At(block, 4.9, 0, 6), At(block, 4.9, 0, 2), At(block, 4.9, 0, 0)], 1), 2464, 16);
    }

    // SolidCore's 1113: a plate with a concave wall of radius 21, square to its front and running out tangent to its back, its arc chamfered the wall's whole
    // height. The volume by the shells it takes at each radius, integrated in the angle
    [Theory]
    [InlineData(10, 8287.993768)]
    [InlineData(4, 3613.777627)]
    public void An_arcs_chamfer_down_the_whole_of_its_wall_is_built_without_a_sliver(double height, double volume)
    {
        const double width = 62.0 + (1.0 / 6);
        Shape plate = Block(0, -21, 0, width, 0, height).Cut(Solid.Cylinder(21, height, new Frame3D(new Point3D(width, -21, 0), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        Edge arc = plate.AllEdges().Single(e => e.AllVertices() is [var a, var b] && a.Point.Z == height && b.Point.Z == height && Math.Abs(a.Point.X - b.Point.X) > 1 && Math.Abs(a.Point.Y - b.Point.Y) > 1);
        foreach (double hair in new[] { 0, -5e-8, -1e-9, 1e-9, 5e-8 })
        {
            Right(plate.Chamfer([arc], height + hair), volume, 6, 1e-5);
        }
        Assert.True(plate.Chamfer([arc], height + 0.01).IsFailure);
    }

    // A rounded rectangle's loop, 20 x 14 with corners of radius 2, 1.5 high: at a depth t the section is stepped in (a boss) or out (a pocket) by 1.5 - t, and its area
    // changes by the perimeter times that and the corners' part, which adds up to one circle
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_rounded_loop_is_chamfered_the_whole_height_of_its_wall(bool boss)
    {
        const double r = 2, high = 1.5;
        double area = (20 * 14) - ((4 - Math.PI) * r * r), round = 68 - ((8 - (2 * Math.PI)) * r);
        var up = new Direction3D(0, 0, 1);
        Edge Arc(double x, double y, double from) => Edge.Arc(new Circle3D(new Frame3D(new Point3D(x, y, 0), up, new Direction3D(1, 0, 0)), r), Angle.FromRadians(from), Angle.FromRadians(from + (Math.PI / 2))).Value;
        Edge Line(double x0, double y0, double x1, double y1) => Edge.Line(new Point3D(x0, y0, 0), new Point3D(x1, y1, 0)).Value;
        Shape pad = Face.FromWire(Wire.FromEdges([Line(r, 0, 20 - r, 0), Arc(20 - r, r, -Math.PI / 2), Line(20, r, 20, 14 - r), Arc(20 - r, 14 - r, 0), Line(20 - r, 14, r, 14),
                                                  Arc(r, 14 - r, Math.PI / 2), Line(0, 14 - r, 0, r), Arc(r, r, Math.PI)]).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, high)).Value.Shape;
        Shape part = boss ? Block(-10, -10, -5, 30, 24, 0).Fuse(pad).Value.Shape : Block(-10, -10, -5, 30, 24, high).Cut(pad).Value.Shape;
        Edge[] loop = [.. part.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - high) < 1e-9 && v.Point.X is > -1 and < 21 && v.Point.Y is > -1 and < 15))];
        Assert.Equal(8, loop.Length);
        double step = high * high / 2, corners = Math.PI * high * high * high / 3;
        double volume = boss ? (40 * 34 * 5) + (area * high) - (round * step) + corners : (40 * 34 * (5 + high)) - (area * high) - (round * step) - corners;
        Right(part.Chamfer(loop, high), volume, 15, 1e-5);
    }

    [Fact]
    public void A_pin_on_the_rim_is_never_cut_under()
    {
        // The front rim, 3 wide, chamfered its whole width with a pin on it: nothing right is there to build, and the pin mustn't go
        Shape basin = Basin(3, 30, 20, 70, 40, lofted: false);
        Shape part = basin.Fuse(Block(45, 1, 30, 47, 2, 34)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer(Rim(part, 3, "f"), 3);
        Assert.True(made.IsFailure);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void The_history_names_each_chamfer_and_what_became_of_each_face(bool lofted)
    {
        Shape basin = Basin(1, 30, 20, 70, 40, lofted);
        Edge[] edges = Rim(basin, 1, "fr");
        ShapeWithHistory<Shape> made = basin.Chamfer(edges, 1).Value;
        foreach (Edge edge in edges)
        {
            Assert.Contains(Assert.Single(made.History.Generated(edge)), made.Shape.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
            Assert.True(made.History.IsRemoved(edge));
        }

        // Every other face is one of the part's: itself, or what became of it
        var known = new HashSet<Shape>(edges.SelectMany(e => made.History.Generated(e)), ShapeHasher.Instance);
        foreach (Face face in basin.AllFaces())
        {
            known.Add(face);
            known.UnionWith(made.History.Modified(face));
        }
        Assert.All(made.Shape.AllFaces(), f => Assert.Contains(f, known));
    }

    // A box from x and z 0 to 10 s, its front at y = 10 s and its back slanting through (10 s, 10 s - thick, 10 s), y falling by nx and nz as x and z do; and the front's
    // two edges that meet there
    private static (Shape Part, Edge[] Edges) Leaning(double thick, double nx, double nz, double s = 1)
    {
        double w = 10 * s;
        Point3D Back(double x, double z) => new(x, w - thick + (nx * (x - w)) + (nz * (z - w)), z);
        Point3D[] p = [Back(0, 0), Back(w, 0), new(w, w, 0), new(0, w, 0), Back(0, w), Back(w, w), new(w, w, w), new(0, w, w)];
        Shape part = ChamferConvexTests.Polyhedron(p, [0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]);
        return (part, [At(part, w, w, w / 2), At(part, w / 2, w, w)]);
    }

    private static double LeaningLess(double thick, double nx, double nz, double d, double s = 1) =>
        (100 * s * s * thick) + (500 * s * s * s * (nx + nz)) - ((10 * s * d * d) - (d * d * d / 3));

    // Before, the size and a nanometre built with the corner of the two edges still standing, 1.3 too much (attack 1; decision 189605)
    [Theory]
    [InlineData(0.2, 0.2, 8)]
    [InlineData(0.4, 0.1, 8)]
    [InlineData(0.5, 0, 7)]
    public void Two_chamfers_that_reach_a_leaning_backs_corner_take_theirs_away(double nx, double nz, int faces)
    {
        (Shape part, Edge[] edges) = Leaning(2, nx, nz);
        double volume = LeaningLess(2, nx, nz, 2);
        foreach (double hair in new[] { 0, 1e-9, 1e-8, 5e-8 })
        {
            Right(part.Chamfer(edges, 2 + hair), volume, faces, 5e-6);
        }

        // Never a wrong part at any size near it
        foreach (double hair in new[] { 1.5e-7, 1e-6, 1.01e-6, 1e-4 })
        {
            Assert.True(part.Chamfer(edges, 2 + hair).IsFailure);
        }
    }

    [Fact]
    public void What_a_refusal_says_fits_is_right_where_its_text_is_rounded_up()
    {
        const double thick = 2000.000000006;
        (Shape part, Edge[] edges) = Leaning(thick, 0.2, 0.2, 1000);
        Refused(part, edges, 2500, thick);
        double volume = LeaningLess(thick, 0.2, 0.2, thick, 1000);
        Right(part.Chamfer(edges, thick + 4e-9), volume, 8, volume * 1e-12);
    }

    // How far a size is past the face is measured in the face, whatever the slant beyond it hides (attack 1; decision 189602).
    // From a slant of 10 up the chamfers there before build these by themselves, unchanged
    [Theory]
    [InlineData(0.5)]
    [InlineData(3)]
    [InlineData(6)]
    public void Past_a_face_with_a_leaning_back_it_is_refused_by_more_than_the_tolerance(double nx)
    {
        (Shape part, Edge[] edges) = Leaning(2, nx, 0);
        foreach (double past in new[] { 2e-7, 1.01e-6, 1.5e-6, 3e-6, 1e-5 })
        {
            Assert.True(part.Chamfer(edges, 2 + past).IsFailure, $"{past}");
        }
        const double loose = 1e-3;
        Shape rough = part.RaiseTolerances([.. part.AllVertices().Select(static v => ((Shape)v, loose)), .. part.AllEdges().Select(static e => ((Shape)e, loose)), .. part.AllFaces().Select(static f => ((Shape)f, loose))]).Value.Shape;
        edges = [At(rough, 10, 10, 5), At(rough, 5, 10, 10)];
        foreach (double past in new[] { 0.0015, 0.0102, 0.015, 0.03 })
        {
            Assert.True(rough.Chamfer(edges, 2 + past).IsFailure, $"{past} loose");
        }
    }

    [Theory]
    [InlineData(1, "")]
    [InlineData(2, "")]
    [InlineData(2, "nested")]
    [InlineData(1, "composite")] // came back untouched, and said done
    [InlineData(2, "composite")]
    public void Each_solid_of_a_compound_is_chamfered_by_itself(int pockets, string kind)
    {
        // 20 x 20 x 5 blocks with a 10 x 10 pocket 2 deep, each rim chamfered 2; the second a copy of the first in another place
        Shape one = Block(0, 0, 0, 20, 20, 5).Cut(Block(5, 5, 3, 15, 15, 6)).Value.Shape.AllSolids()[0];
        Shape two = one.Transformed(Transform3D.Translation(new Vector3D(30, 0, 0))).Value.Shape;
        Shape both = kind switch
        {
            "nested" => Compound.Create([one, Compound.Create([two])]),
            "composite" => Compound.Create([CompositeSolid.Create([one.AllSolids()[0]]), two]),
            _ => Compound.Create([one, two]),
        };
        Edge[] rims = [.. Enumerable.Range(0, pockets).SelectMany(k => new[] { At(both, (30 * k) + 10, 5, 5), At(both, (30 * k) + 15, 10, 5), At(both, (30 * k) + 10, 15, 5), At(both, (30 * k) + 5, 10, 5) })];
        ShapeWithHistory<Shape> made = both.Chamfer(rims, 2).Value;
        Assert.Equal(ShapeKind.Compound, made.Shape.Type);
        Assert.Equal(2, made.Shape.AllSolids().Length);
        Assert.Equal(3600 - (pockets * (80 + (32.0 / 3))), made.Shape.IntegrateVolume().Value, 1e-8);
        Assert.All(rims, e => Assert.Contains(Assert.Single(made.History.Generated(e)), made.Shape.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance));
    }

    // Two blocks side by side, the second set back by 1 and standing out by 1 behind: the front edge ends at a face, x = 5, and the back one runs into the wall in the
    // same plane. Down the whole height the front chamfer leaves a step there, which was taken for the back one's wall carried on
    [Fact]
    public void Another_chamfers_wall_in_the_same_plane_doesnt_excuse_a_step()
    {
        Shape both = Block(0, 0, 0, 5, 5, 2).Fuse(Block(5, 1, 0, 9, 6, 2)).Value.Shape.AllSolids()[0];
        Edge front = At(both, 2.5, 0, 2), back = At(both, 2.5, 5, 2);
        Assert.True(both.Chamfer([front], 2).IsFailure);
        Assert.True(both.Chamfer([front, back], 2).IsFailure);
        ShapeWithHistory<Shape> made = both.Chamfer([back], 2).Value; // it stops at the wall
        Assert.Equal(90 - 10, made.Shape.IntegrateVolume().Value, 1e-8);
    }

    // A tooth 2 wide at the top on a bar, its end's whole rim chamfered: the top's chamfer closes at 1.618, where its two flanks' meet. The region can't be shown
    // for lengths past 0.894, where the flanks' wedges overlap, but ChFi3d builds them: no most that fits is said that isn't
    [Fact]
    public void The_most_that_fits_isnt_said_where_more_builds()
    {
        Point3D[] section = [new(0, 0, 0), new(20, 0, 0), new(20, 4, 0), new(13, 4, 0), new(11, 8, 0), new(9, 8, 0), new(7, 4, 0), new(0, 4, 0)];
        Shape tooth = Face.FromWire(Wire.Polygon(section, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 5)).Value.Shape;
        Edge[] rim = [.. tooth.AllEdges().Where(static e => e.AllVertices().All(static v => v.Point.Z > 4.9))];
        Assert.Equal(8, rim.Length);
        Assert.Equal(417.692665, tooth.Chamfer(rim, 1.6).Value.Shape.IntegrateVolume().Value, 1e-6);
        Result<ShapeWithHistory<Shape>> refused = tooth.Chamfer(rim, 1.7);
        Assert.True(refused.IsFailure);
        Assert.DoesNotContain(refused.Diagnostics, static d => d.TryGetValue(DiagnosticValue.Limit, out double most) && most < 1.6);
    }

    // A closed space in a 20 x 10 x 4 block, partly in the wedge a chamfer of 4 takes, which would be left open. Pockets from the top and the front, or a lug behind, have
    // their walls in the planes of its own, and that made it known
    [Theory]
    [InlineData(8, 10, "")]
    [InlineData(8, 10, "top")]
    [InlineData(8, 10, "top front")]
    [InlineData(8, 10, "lug")]
    [InlineData(8, 10, "top front lug")]
    [InlineData(5, 15, "")]
    [InlineData(5, 15, "top")]
    [InlineData(5, 15, "top front")]
    public void A_chamfer_that_opens_a_closed_space_is_refused_whatever_is_level_with_its_walls(double from, double to, string beside)
    {
        Shape part = Cavity(from, to, beside, hollow: true);
        Assert.True(part.Chamfer([At(part, 10, 0, 4)], 4).IsFailure);
    }

    // With the front pocket alone 3185 opens the space, as before, and says so
    [Theory]
    [InlineData(8, 10, 637)]
    [InlineData(5, 15, 625)]
    public void Where_it_was_opened_before_it_comes_with_the_warning(double from, double to, double volume)
    {
        Shape part = Cavity(from, to, "front", hollow: true);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([At(part, 10, 0, 4)], 4);
        Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-7);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.ThroughWall);
    }

    // The same parts without the space, whose pockets the chamfer takes away whole
    [Theory]
    [InlineData("")]
    [InlineData("top")]
    [InlineData("front")]
    [InlineData("top front")]
    [InlineData("top front lug")]
    public void And_with_no_space_there_it_builds(string beside)
    {
        Shape part = Cavity(8, 10, beside, hollow: false);
        ShapeWithHistory<Shape> made = part.Chamfer([At(part, 10, 0, 4)], 4).Value;
        Assert.Equal(640 + (beside.Contains("lug") ? 4 : 0), made.Shape.IntegrateVolume().Value, 1e-7);
    }

    // A pocket that leans back under the top as it goes down: its rim is past the contact, and the chamfer breaks into it below
    [Fact]
    public void A_pocket_that_leans_under_the_contact_isnt_broken_into()
    {
        Point3D[] section = [new(8, 6 - (1.0 / 6), 5), new(8, 0.5, 1), new(8, 6, 1), new(8, 6, 5)];
        Shape pocket = Face.FromWire(Wire.Polygon(section, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(2, 0, 0)).Value.Shape;
        Shape part = Block(0, 0, 0, 20, 10, 4).Cut(pocket).Value.Shape.AllSolids()[0];
        Assert.True(part.Chamfer([At(part, 10, 0, 4)], 4).IsFailure);
    }

    // A space with a wall on the chamfer's own plane, closed or out through the back: the chamfer takes nothing of it, but would leave it open
    [Theory]
    [InlineData(false, 0)]
    [InlineData(false, 1e-8)]
    [InlineData(true, 0)]
    [InlineData(true, 1e-8)]
    public void A_space_with_a_wall_on_the_chamfers_own_plane_is_not_opened(bool back, double gap)
    {
        Point3D[] section = back ? [new(8, 1.5 + gap, 1.5), new(8, 11, 1.5), new(8, 11, 3), new(8, 3 + gap, 3)] : [new(8, 1.5 + gap, 1.5), new(8, 3 + gap, 1.5), new(8, 3 + gap, 3)];
        Shape space = Face.FromWire(Wire.Polygon(section, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(4, 0, 0)).Value.Shape;
        Shape part = Block(0, 0, 0, 20, 10, 4).Cut(space).Value.Shape.AllSolids()[0];
        Assert.True(part.Chamfer([At(part, 10, 0, 4)], 4).IsFailure);
        double was = part.IntegrateVolume().Value;
        Assert.Equal(was - (20 * 3.5 * 3.5 / 2), part.Chamfer([At(part, 10, 0, 4)], 3.5).Value.Shape.IntegrateVolume().Value, 1e-7);
    }

    // A closed space that touches a face beside the edge from inside: along a line in it, along its outline, with a corner on it, or with a corner on the edge's own end.
    // The chamfer would leave it open, and it isn't round that face
    [Theory]
    [InlineData("line")]
    [InlineData("outline")]
    [InlineData("corner")]
    [InlineData("end")]
    public void A_space_that_touches_a_face_beside_the_edge_is_not_opened(string where)
    {
        Shape space = where switch
        {
            "line" => Prism([new(8, 1.5, 2), new(8, 3.5, 2), new(8, 3.5, 4)], new Vector3D(2, 0, 0)),
            "outline" => Prism([new(0, 1, 4), new(1, 1, 2), new(2, 1, 2)], new Vector3D(0, 2, 0)),
            "corner" => Prism([new(8, 3, 4), new(8, 2, 2), new(8, 3.5, 2)], new Vector3D(2, 0, 0)).Intersect(Prism([new(9, 0, 4), new(8, 0, 2), new(10, 0, 2)], new Vector3D(0, 5, 0))).Value.Shape,
            _ => Prism([new(-1, 0, 4), new(-1, 1, 2), new(-1, 2, 2)], new Vector3D(5, 0, 0)).Intersect(Prism([new(0, -1, 4), new(1, -1, 2), new(2, -1, 2)], new Vector3D(0, 5, 0))).Value.Shape,
        };
        Shape part = Block(0, 0, 0, 20, 10, 4).Cut(space).Value.Shape;
        Assert.True(part.IntegrateVolume().Value < 800 - 0.1);
        Assert.True(part.Chamfer([At(part, 10, 0, 4)], 4).IsFailure);

        static Shape Prism(Point3D[] section, Vector3D way) => Face.FromWire(Wire.Polygon(section, closed: true).Value, planarOnly: true).Value.Extrude(way).Value.Shape;
    }

    // Blocks fused without simplifying, whose seams between faces in one plane meet in a corner of three planar faces, or run out at the chamfered edge: a seam
    // asked with the edges takes nothing, and its ends stay
    [Theory]
    [InlineData(false, "front", 1, 790)]
    [InlineData(false, "front and seam", 1, 790)]
    [InlineData(false, "front and seam", 2, 760)]
    [InlineData(false, "front and stem", 1, 790)]
    [InlineData(false, "front and stem", 2, 760)]
    [InlineData(false, "top", 1, 800 - 30 + (4.0 / 3))]
    [InlineData(false, "top", 2, 800 - 120 + (32.0 / 3))]
    [InlineData(false, "all", 1, 737.3333333333)]
    [InlineData(true, "front", 1, 790)]
    [InlineData(true, "front and seam", 2, 760)]
    [InlineData(true, "front and stem", 1, 790)]
    [InlineData(true, "top", 1, 800 - 30 + (4.0 / 3))]
    [InlineData(true, "top", 2, 800 - 120 + (32.0 / 3))]
    public void Seams_between_faces_in_one_plane_are_no_corners(bool stemInFront, string which, double size, double volume)
    {
        var raw = new Kerf.Booleans.BooleanOptions { Simplify = false };
        (double bar, double stem) = stemInFront ? (5, 0) : (0, 5);
        Shape part = Block(0, bar, 0, 20, bar + 5, 4).Fuse(Block(0, stem, 0, 10, stem + 5, 4), raw).Value.Shape.Fuse(Block(10, stem, 0, 20, stem + 5, 4), raw).Value.Shape;
        bool On(Edge edge, Func<Point3D, bool> at) => edge.AllVertices() is { Length: 2 } ends && ends.All(v => at(v.Point));
        bool Front(Edge edge) => On(edge, static p => p.Y == 0 && p.Z == 4);
        Edge[] edges = [.. part.AllEdges().Where(e => which switch
        {
            "front" => Front(e),
            "front and seam" => Front(e) || On(e, static p => p.Y == 5 && p.Z == 4),
            "front and stem" => Front(e) || On(e, static p => p.X == 10 && p.Z == 4),
            "top" => On(e, static p => p.Z == 4),
            _ => true,
        })];
        Assert.Equal(volume, part.Chamfer(edges, size).Value.Shape.IntegrateVolume().Value, 1e-7);
    }

    // Two edges in one line, a slot between them, and an end that slants: their chamfers are in one plane, and each edge is said to have made its own
    [Fact]
    public void Chamfers_in_one_plane_are_each_their_own_edges()
    {
        Shape end = Face.FromWire(Wire.Polygon([new(-1, -4, -1), new(3, 12, -1), new(-1, 12, -1)], closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 6)).Value.Shape;
        Shape part = Block(0, 0, 0, 20, 10, 4).Cut(Block(8, -1, -1, 12, 5, 5)).Value.Shape.Cut(end).Value.Shape.AllSolids()[0];
        Edge[] edges = [At(part, 4, 0, 4), At(part, 16, 0, 4)];
        ShapeWithHistory<Shape> made = part.Chamfer(edges, 4).Value;
        Assert.Equal(800 - 80 - 50 - (8 * (8 - (1.0 / 3))) - 64, made.Shape.IntegrateVolume().Value, 1e-8);
        Assert.False(Assert.Single(made.History.Generated(edges[0])).IsSame(Assert.Single(made.History.Generated(edges[1]))));
    }

    private static Shape Cavity(double from, double to, string beside, bool hollow)
    {
        Shape part = Block(0, 0, 0, 20, 10, 4);
        if (beside.Contains("lug"))
        {
            part = part.Fuse(Block(from, 10, 1, to, 12, 2)).Value.Shape;
        }
        if (hollow)
        {
            part = part.Cut(Block(from, 0.5, 1, to, 3, 2)).Value.Shape;
        }
        if (beside.Contains("top"))
        {
            part = part.Cut(Block(from, 0.5, 3.7, to, 1, 5)).Value.Shape;
        }
        if (beside.Contains("front"))
        {
            part = part.Cut(Block(12, -1, 1, 14, 0.2, 2)).Value.Shape;
        }
        return part.AllSolids()[0];
    }

    // Part of a disc 1 high, y from c up, its arc chamfered: the end's plane leans away under the chamfer where c is below the middle. By shells at each radius
    [Theory]
    [InlineData(12, -8.7, 1)]
    [InlineData(12, -4, 1)]
    [InlineData(12, 4, 1)]
    [InlineData(5, -3.5, 1)]
    public void An_arcs_chamfer_goes_on_to_the_plane_it_ends_at(double r, double c, double d)
    {
        Shape disc = Solid.Cylinder(r, 1, new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape.Cut(Block(-40, -40, -1, 40, c, 2)).Value.Shape;
        double half = Math.Acos(c / r), volume = r * r * (half - (Math.Sin(half) * Math.Cos(half)));
        const int n = 20000;
        for (int i = 0; i < n; i++)
        {
            double u = d * (i + 0.5) / n, at = r - u;
            volume -= (d - u) * 2 * Math.Acos(c / at) * at * d / n;
        }
        Right(disc.Chamfer([Arc(disc)], d), volume, 5 - 1, 1e-6 * volume);

        static Edge Arc(Shape disc) => disc.AllEdges().Single(e => e.AllVertices().All(static v => v.Point.Z == 1) && new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);
    }

    [Fact]
    public void An_arcs_chamfer_that_only_touches_the_plane_it_ends_at_is_refused()
    {
        Shape disc = Solid.Cylinder(5, 1, new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape.Cut(Block(-40, -40, -1, 40, -4, 2)).Value.Shape;
        Edge arc = disc.AllEdges().Single(e => e.AllVertices().All(static v => v.Point.Z == 1) && new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);
        Assert.True(disc.Chamfer([arc], 1).IsFailure);
    }

    // A 10 x 10 pocket with upright walls and a floor that slopes, 1.5 deep at y = 5 and 2.5 at y = -5: the chamfer ends at the walls (87801). With the walls splines
    // it ran on past the edge's end into the block, 9 too much, and the refusal of 1.7 sent the caller there (attack 2)
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_chamfer_down_to_a_sloping_floors_high_corner_stops_at_the_walls(bool lofted)
    {
        Point3D[] p = [new(-5, -5, 7.5), new(5, -5, 7.5), new(5, 5, 8.5), new(-5, 5, 8.5), new(-5, -5, 10), new(5, -5, 10), new(5, 5, 10), new(-5, 5, 10)];
        Shape hollow = lofted
            ? Sweeps.Loft([Wire.Polygon(p[..4], closed: true).Value, Wire.Polygon(p[4..], closed: true).Value], new LoftOptions { Ruled = true }).Value.Shape
            : ChamferConvexTests.Polyhedron(p, [0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]);
        Shape part = Block(-12, -12, 0, 12, 12, 10).Cut(hollow).Value.Shape;
        Edge[] rim = [At(part, 5, 0, 10)];
        Assert.Equal(5548.75, part.Chamfer(rim, 1.5).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Empty(part.Chamfer(rim, 1.5).Diagnostics);
        if (lofted)
        {
            Refused(part, rim, 1.7, 1.5); // between planes 1.7 was built before, as far as the floor, and still is
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void The_arcs_of_one_circle_are_chamfered_each_to_its_own_ends(double d)
    {
        // A disc of radius 10, 2 high, cut square at 7.5: each arc's cut by shells
        Shape part = Solid.Cylinder(10, 2, new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape;
        foreach (Shape off in new[] { Block(7.5, -20, -1, 20, 20, 3), Block(-20, -20, -1, -7.5, 20, 3), Block(-20, 7.5, -1, 20, 20, 3), Block(-20, -20, -1, 20, -7.5, 3) })
        {
            part = part.Cut(off).Value.Shape;
        }
        double whole = 2 * ((100 * Math.PI) - (4 * ((100 * Math.Acos(0.75)) - (7.5 * Math.Sqrt(100 - 56.25))))), one = 0;
        const int n = 20000;
        for (int i = 0; i < n; i++)
        {
            double u = d * (i + 0.5) / n, at = 10 - u;
            one += (d - u) * ((Math.PI / 2) - (2 * Math.Acos(7.5 / at))) * at * d / n;
        }
        Edge[] arcs = [.. part.AllEdges().Where(e => e.AllVertices().All(static v => v.Point.Z == 2) && new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e).GetType() == CurveKind.Circle)];
        foreach (int count in new[] { 1, 2, 4 }.Where(k => k <= arcs.Length))
        {
            Assert.Equal(whole - (count * one), part.Chamfer(arcs[..count], d).Value.Shape.IntegrateVolume().Value, 1e-5);
        }
    }

    [Theory]
    [InlineData(2.5)]
    [InlineData(3)]
    [InlineData(4)]
    public void An_arc_past_the_end_of_its_wall_is_refused_beside_another_of_its_circle_that_fits(double d)
    {
        // A disc 4 high between two planes that meet under its left arc, whose wall is 2 deep there
        Shape part = Solid.Cylinder(10, 4, new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape;
        foreach (int side in new[] { 1, -1 })
        {
            Point3D At(double x, double z, double? y = null) => new(x, side * (y ?? ((0.5 * z) + (0.1 * x))), z);
            Point3D[] p = [At(-20, -1), At(20, -1), At(20, -1, 40), At(-20, -1, 40), At(-20, 5), At(20, 5), At(20, 5, 40), At(-20, 5, 40)];
            int[][] faces = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
            part = part.Cut(ChamferConvexTests.Polyhedron(p, side > 0 ? faces : [.. faces.Select(static f => f.Reverse().ToArray())])).Value.Shape;
        }
        Edge[] arcs = [.. part.AllEdges().Where(e => e.AllVertices().All(static v => Math.Abs(v.Point.Z - 4) < 1e-9) && new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e).GetType() == CurveKind.Circle)];
        Assert.True(arcs.Length >= 2);
        Assert.True(part.Chamfer(arcs, d).IsFailure);
    }

    private static Edge[] Arcs(Shape shape, double radius, double z) =>
        [.. shape.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - z) < 1e-9 && Math.Abs(Math.Sqrt((v.Point.X * v.Point.X) + (v.Point.Y * v.Point.Y)) - radius) < 1e-7)
                                        && new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e).GetType() == CurveKind.Circle)];

    // A disc of radius 10, 2 high, cut by a plane through y = 5 at its bottom, upright or leaning, its arc chamfered 2, the wall's whole height: a flat, a cone, the top and the
    // bottom, and nothing between them, also far from the origin (attack 3)
    [Theory]
    [InlineData(0)]
    [InlineData(0.1)]
    [InlineData(-0.1)]
    [InlineData(0.3)]
    [InlineData(-0.3)]
    public void An_arcs_chamfer_leaves_no_seams_where_it_goes_on_to_its_end(double lean)
    {
        Point3D[] p = [new(-40, 5 - lean, -1), new(40, 5 - lean, -1), new(40, 40, -1), new(-40, 40, -1), new(-40, 5 + (3 * lean), 3), new(40, 5 + (3 * lean), 3), new(40, 40, 3), new(-40, 40, 3)];
        Shape part = Solid.Cylinder(10, 2, new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(1.2), -Math.Sin(1.2), 0))).Value.Shape
            .Cut(ChamferConvexTests.Polyhedron(p, [0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7])).Value.Shape;
        var far = new Vector3D(1e5, -7e4, 3e4);
        Edge arc = Assert.Single(Arcs(part, 10, 2));
        int at = Array.FindIndex([.. part.AllEdges()], e => e.IsSame(arc));
        Shape moved = part.Transformed(Transform3D.Translation(far)).Value.Shape;
        double volume = 0;
        const int n = 400;
        for (int i = 0; i < n; i++)
        {
            // The section at each height: a circle's segment
            double z = 2 * (i + 0.5) / n, r = 10 - z, c = 5 + (lean * z), half = Math.Acos(-c / r);
            volume += ((r * r * half) + (c * Math.Sqrt((r * r) - (c * c)))) * 2 / n;
        }
        foreach ((Shape shape, Edge edge) in new[] { (part, arc), (moved, moved.AllEdges()[at]) })
        {
            Shape made = shape.Chamfer([edge], 2).Value.Shape;
            Assert.Equal((4, 6, 4), (made.AllFaces().Length, made.AllEdges().Length, made.AllVertices().Length));
            Assert.Equal(volume, made.IntegrateVolume().Value, 1e-3);
        }
    }

    // The same cone cut from two shapes with a slot 2 wide from x = -5 out: a disc's rim 2 high chamfered 2, its cylinder's seam anywhere and its faces split there, and two
    // steps' rims chamfered 1 each
    [Theory]
    [InlineData(0.3)]
    [InlineData(1)]
    [InlineData(0)]
    [InlineData(-1)]
    [InlineData(-2)]
    public void Arcs_that_share_a_cone_are_chamfered_together(double seam)
    {
        Shape Cylinder(double r, double z, double h) => Solid.Cylinder(r, h, new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(seam), Math.Sin(seam), 0))).Value.Shape;
        Shape slot = Block(-20, -1, -1, -5, 1, 3);
        Shape disc = Cylinder(10, 0, 2).Cut(slot, new Kerf.Booleans.BooleanOptions { Simplify = false }).Value.Shape;
        Shape steps = Cylinder(10, 0, 1).Fuse(Cylinder(9, 1, 1)).Value.Shape.Cut(slot).Value.Shape;
        double volume = 0;
        const int n = 20000;
        for (int i = 0; i < n; i++)
        {
            // By rings, each with the slot's share out: full height inside radius 8, falling to none at 10
            double r = 10 * (i + 0.5) / n, free = r * r <= 26 ? (r <= 5 ? 0 : 2 * Math.Acos(5 / r)) : 2 * Math.Asin(1 / r);
            volume += ((2 * Math.PI) - free) * r * Math.Min(2, 10 - r) * 10 / n;
        }
        Assert.Equal(volume, disc.Chamfer(Arcs(disc, 10, 2), 2).Value.Shape.IntegrateVolume().Value, 1e-4);
        Assert.Equal(volume, steps.Chamfer([.. Arcs(steps, 10, 1), .. Arcs(steps, 9, 2)], 1).Value.Shape.IntegrateVolume().Value, 1e-4);
    }
}
