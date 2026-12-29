// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Chamfers on faces too narrow for them (lane CRN2; the owner's ruling of 28 December 2026, decision 89621). Parts stand on z = 0, and the edge chamfered is
/// the one along y = 0 at their top but where said. Volumes are the section's, integrated along the edge.
/// </summary>
public class ChamferNarrowTests
{
    private static Shape Prism(double height, params (double X, double Y)[] outline) =>
        Face.FromWire(Wire.Polygon([.. outline.Select(static p => new Point3D(p.X, p.Y, 0))], closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Bore(double x, double y, double radius) => Solid.Cylinder(radius, 60, new Frame3D(new Point3D(x, y, -20), new Direction3D(0, 0, 1))).Value.Shape;

    // 30 long, its top as wide as given at the two ends
    private static Shape Tapered(double from, double to, double height) => Prism(height, (0, 0), (30, 0), (30, to), (0, from));

    private static Edge Near(Shape shape, double x, double y, double z) => shape.AllEdges().MinBy(e =>
    {
        Vertex[] ends = [.. e.AllVertices()];
        Point3D a = ends[0].Point, b = ends[^1].Point;
        return Math.Abs(((a.X + b.X) / 2) - x) + Math.Abs(((a.Y + b.Y) / 2) - y) + Math.Abs(((a.Z + b.Z) / 2) - z);
    });

    // What a chamfer takes along a 30 long edge of a top from one width to another, on a part this high
    private static double Taken(double from, double to, double height, double d)
    {
        const int n = 3000;
        double taken = 0;
        for (int i = 0; i < n; i++)
        {
            double wide = from + ((to - from) * (i + 0.5) / n), past = Math.Max(0, d - wide), below = Math.Max(0, d - height);
            taken += ((d * d) - (past * past) - (below * below)) / 2 * 30 / n;
        }
        return taken;
    }

    private static readonly ChamferOptions GoOn = new() { NarrowFaces = NarrowFaceChamfer.Continue };

    // Has room: built with no word of a face's end, whatever the option says. Hasn't: refused with the most that fits, or built with the warning, as asked
    private static Diagnostic? Judged(Func<ChamferOptions, Result<ShapeWithHistory<Shape>>> chamfer, double? limit, double? volume = null, double tolerance = 1e-6)
    {
        Result<ShapeWithHistory<Shape>> asked = chamfer(ChamferOptions.Default), made = chamfer(GoOn);
        Assert.Equal(limit is null, asked.IsSuccess);
        if (limit is { } fitting)
        {
            Assert.Equal(FilletDiagnostics.TooLarge, asked.Error!.Code);
            Assert.True(asked.Error.TryGetValue(DiagnosticValue.Limit, out double said1), asked.Error.Message);
            Assert.Equal(fitting, said1, 1e-6);
            Assert.True(asked.Error.Message.Contains("ChamferOptions.NarrowFaces = Continue", StringComparison.Ordinal), asked.Error.Message);
        }
        else
        {
            Assert.DoesNotContain(asked.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
            Assert.Equal(made.Value.Shape.IntegrateVolume().Value, asked.Value.Shape.IntegrateVolume().Value, 1e-9);
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(volume ?? made.Value.Shape.IntegrateVolume().Value, made.Value.Shape.IntegrateVolume().Value, tolerance);
        Diagnostic[] said = [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.PastFaceEnd)];
        if (limit is not { } most)
        {
            Assert.Empty(said);
            return null;
        }
        Diagnostic warning = Assert.Single(said);
        Assert.True(warning.TryGetValue(DiagnosticValue.Limit, out double fits));
        Assert.Equal(most, fits, 1e-6);
        return warning;
    }

    // The owner's drawings: a top 10 wide, 4 wide, 8 to 2 and 8 to 5.5, and a plate 4 thick, chamfered 6
    [Theory]
    [InlineData(10, 10, 12, 3060, null)]
    [InlineData(4, 4, 12, 960, 4.0)]
    [InlineData(8, 2, 12, 1313.33333333, 2.0)]
    [InlineData(8, 5.5, 12, 1890.25, 5.5)]
    [InlineData(14, 14, 4, 1200, 4.0)]
    public void The_owners_drawings(double from, double to, double height, double volume, double? limit)
    {
        Shape part = Tapered(from, to, height);
        Judged(o => part.Chamfer([Near(part, 15, 0, height)], 6, o), limit, volume);
    }

    // From both sides of each limit, and a hair off it, within the tolerance or not
    [Theory]
    [InlineData(4, 4)]
    [InlineData(8, 2)]
    [InlineData(2, 8)]
    [InlineData(8, 5.5)]
    public void Either_side_of_the_limit(double from, double to)
    {
        double limit = Math.Min(from, to);
        Shape part = Tapered(from, to, 12);
        foreach ((double d, bool fits) in new[] { (0.5, true), (limit - 0.01, true), (limit, true), (limit + 5e-8, true), (limit + 1e-5, false), (limit + 0.01, false), (limit + 1.5, false) })
        {
            Judged(o => part.Chamfer([Near(part, 15, 0, 12)], d, o), fits ? null : limit, (15 * (from + to) * 12) - Taken(from, to, 12, d), 1e-3);
        }
    }

    // The warning says which edge, which face, and from where to where along the edge
    [Fact]
    public void The_warning_says_which_edge_and_where_the_face_runs_out()
    {
        foreach ((double from, double to, string where) in new[] { (8.0, 2.0, "from (10, 0, 12) to (30, 0, 12)"), (8.0, 5.5, "from (24, 0, 12) to (30, 0, 12)"), (2.0, 8.0, "from (0, 0, 12) to (20, 0, 12)") })
        {
            Shape part = Tapered(from, to, 12);
            Edge edge = Near(part, 15, 0, 12);
            Diagnostic warning = Judged(o => part.Chamfer([edge], 6, o), Math.Min(from, to))!;
            Assert.True(warning.Message.Contains("the edge at (15, 0, 12)", StringComparison.Ordinal), warning.Message);
            Assert.True(warning.Message.Contains("the flat face facing (0, 0, 1)", StringComparison.Ordinal), warning.Message);
            Assert.True(warning.Message.Contains(where, StringComparison.Ordinal), warning.Message);
            Assert.Contains(warning.Shapes, s => s.IsSame(edge));
        }
    }

    // Each face against its own length
    [Fact]
    public void Two_lengths_are_each_held_to_their_own_face()
    {
        Shape part = Tapered(8, 2, 12);
        Edge edge = Near(part, 15, 0, 12);
        Face top = part.AllFaces().First(static f => f.AllVertices().All(static v => v.Point.Z > 11)), front = part.AllFaces().First(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Y) < 1e-9));
        Judged(o => part.Chamfer([EdgeChamfer.Distances(edge, 1.5, 6, top)], o), null);
        Judged(o => part.Chamfer([EdgeChamfer.Distances(edge, 6, 1.5, top)], o), 2);
        Judged(o => part.Chamfer([EdgeChamfer.Distances(edge, 1.5, 6, front)], o), 2);

        // At 30 degrees from the front, 6 there is 6 tan 30 = 3.4641 on the top, which is 2 where the front's length is 2 / tan 30
        Judged(o => part.Chamfer([EdgeChamfer.DistanceAngle(edge, 6, Angle.FromDegrees(30), front)], o), 2 / Math.Tan(Math.PI / 6));
        Judged(o => part.Chamfer([EdgeChamfer.DistanceAngle(edge, 3, Angle.FromDegrees(30), front)], o), null);
        Judged(o => part.Chamfer([EdgeChamfer.DistanceAngle(edge, 3, Angle.FromDegrees(30), top)], o), 2);
    }

    // An ordinary acute corner has no width at the corner itself, and room as far as the edges there go
    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    [InlineData(4.99)]
    [InlineData(5)]
    public void A_triangles_edge_has_room_up_to_its_apex(double d)
    {
        Shape part = Prism(12, (0, 0), (20, 0), (10, 5));
        Judged(o => part.Chamfer([Near(part, 10, 0, 12)], d, o), null);
    }

    // An acute corner's edge in two pieces on one line is still that corner's edge
    [Fact]
    public void An_acute_corner_whose_edge_is_split_has_room()
    {
        Shape part = Prism(12, (0, 0), (30, 0), (30, 10), (10, 10), (2, 2));
        Judged(o => part.Chamfer([Near(part, 15, 0, 12)], 5, o), null);
    }

    // What a chamfer of d takes from a part 12 high whose outline is this wide at each y
    private static double Beside(double d, Func<double, double> width)
    {
        const int n = 200000;
        return Enumerable.Range(0, n).Sum(k => (d - (d * (k + 0.5) / n)) * width(d * (k + 0.5) / n)) * d / n;
    }

    // A corner of 60 degrees with its upright edge broken, by a flat, a bite of a circle and two flats in a row: the chamfer takes the whole of the break,
    // and the side beyond it, which turns away by 60, is then the corner's own edge
    [Fact]
    public void An_acute_corner_that_is_broken_has_room()
    {
        double lean = Math.Tan(Math.PI / 3), rise = Math.Sin(Math.PI / 3);
        Shape sharp = Prism(12, (0, 0), (30, 0), (30, 10), (10 / lean, 10));
        Shape flat = Prism(12, (0.5, 0), (30, 0), (30, 10), (10 / lean, 10), (0.25, 0.5 * rise));
        Shape bite = Solid.Cylinder(0.5, 60, new Frame3D(new Point3D(0, 0, -20), Direction3D.UnitZ, -Direction3D.UnitX)).Value.Shape; // its seam away from the edge, where no chamfer ends
        Shape twice = Prism(12, (1, 0), (30, 0), (30, 10), (10 / lean, 10), (0.5, rise), (0.6, 0.3));
        foreach ((Shape part, Func<double, double> left) in new (Shape, Func<double, double>)[]
        {
            (sharp, y => y / lean), (flat, y => Math.Max(y / lean, 0.5 - (y / lean))),
            (sharp.Cut(bite).Value.Shape, y => Math.Max(y / lean, Math.Sqrt(Math.Max(0, 0.25 - (y * y))))),
            (twice, y => y < 0.3 ? 1 - (y * 4 / 3) : y < rise ? 0.6 - ((y - 0.3) * 0.1 / (rise - 0.3)) : y / lean),
        })
        {
            double whole = part.IntegrateVolume().Value;
            foreach (double d in new[] { 0.4, 1, 2, 5 })
            {
                Judged(o => part.Chamfer([Near(part, 15, 0, 12)], d, o), null, whole - Beside(d, y => 30 - left(y)), 1e-4);
            }
        }
    }

    // The side has to turn away by 45 degrees: at a hair less the broken corner has run out where the side comes over the edge, and a sharper corner so too
    [Theory]
    [InlineData(45, true)]
    [InlineData(44.9, false)]
    [InlineData(30, false)]
    [InlineData(75, true)]
    public void A_broken_corners_side_counts_from_45_degrees(double degrees, bool room)
    {
        double angle = degrees * Math.PI / 180;
        Shape part = Prism(12, (0.5, 0), (30, 0), (30, 10), (10 / Math.Tan(angle), 10), (0.5 * Math.Cos(angle), 0.5 * Math.Sin(angle)));
        Judged(o => part.Chamfer([Near(part, 15, 0, 12)], 2, o), room ? null : 0.5 * Math.Tan(angle));
    }

    // A wall rises at the far edge of a top 8 wide to 2: the face ends at a concave edge there, and a chamfer past it
    // is refused whatever the option says. As built before with nothing said, cut off at the wall's plane, the volumes were 7665.83333333 at 3 and 7313.33333333 at 6
    [Theory]
    [InlineData(3)]
    [InlineData(6)]
    public void Past_a_face_that_ends_at_a_wall_nothing_is_built(double d)
    {
        Shape part = Tapered(8, 2, 12).Fuse(Prism(20, (0, 8), (30, 2), (30, 15), (0, 15))).Value.Shape;
        foreach (ChamferOptions options in new[] { ChamferOptions.Default, GoOn })
        {
            Diagnostic refused = part.Chamfer([Near(part, 15, 0, 12)], d, options).Error!;
            Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
            Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double fits), refused.Message);
            Assert.Equal(2, fits, 1e-6);
            Assert.True(refused.Message.Contains("against what stands there", StringComparison.Ordinal) && refused.Message.Contains("NarrowFaces doesn't help here", StringComparison.Ordinal), refused.Message);
        }
        Judged(o => part.Chamfer([Near(part, 15, 0, 12)], 2, o), null);
    }

    // A top 8 wide in pieces, fused without simplifying: a seam between two faces in one plane is no end of either, along the edge, aslant or across
    [Theory]
    [InlineData("along")]
    [InlineData("aslant")]
    [InlineData("across")]
    public void A_face_split_by_a_seam_is_as_wide_as_the_whole(string seam)
    {
        var raw = new BooleanOptions { Simplify = false };
        Shape part = seam switch
        {
            "along" => Block(0, 0, 0, 30, 3, 12).Fuse(Block(0, 3, 0, 30, 8, 12), raw).Value.Shape,
            "aslant" => Tapered(1, 6, 12).Fuse(Prism(12, (0, 1), (30, 6), (30, 8), (0, 8)), raw).Value.Shape,
            _ => Block(0, 0, 0, 14, 8, 12).Fuse(Block(14, 0, 0, 30, 8, 12), raw).Value.Shape,
        };
        Assert.Equal(2, part.AllFaces().Count(static f => f.AllVertices().All(static v => v.Point.Z > 11.9)));
        foreach (double d in new[] { 2.0, 5, 8 })
        {
            Judged(o => part.Chamfer(Top(part), d, o), null, 2880 - (15 * d * d));
        }
    }

    // And a top that does narrow is found so through a seam across it
    [Fact]
    public void A_seam_across_a_top_that_narrows_hides_nothing()
    {
        Shape part = Prism(12, (0, 0), (15, 0), (15, 5), (0, 8)).Fuse(Prism(12, (15, 0), (30, 0), (30, 2), (15, 5)), new BooleanOptions { Simplify = false }).Value.Shape;
        Judged(o => part.Chamfer(Top(part), 2, o), null, 1800 - 60);
        Judged(o => part.Chamfer(Top(part), 6, o), 2, 1800 - Taken(8, 2, 12, 6), 1e-3);
    }

    // An edge along y = 0 at the top: a chamfer runs on over a seam that parts it from the next. (Both asked at once don't build past 2 or at 8, on 0.13.1 either)
    private static Edge[] Top(Shape part) => [part.AllEdges().First(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Y) < 1e-9 && v.Point.Z > 11.9))];

    // Two flats at a right angle, the lying one's front face narrowing to 1: its front edge chamfered with the root, which ends there too, and the front's other edge left sharp.
    // The corner is a patch and the face runs out, and each is said
    [Fact]
    public void A_patched_corner_and_a_face_that_runs_out_are_both_warned_of()
    {
        Shape part = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(40, 0, 0), new(40, 0, -1), new(-8, 0, -8), new(-8, 0, 40), new(0, 0, 40)], closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, -30, 0)).Value.Shape;
        Edge[] edges = [Near(part, 20, 0, 0), Near(part, 0, -15, 0)];
        Diagnostic refused = part.Chamfer(edges, 2).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double fits), refused.Message);
        Assert.Equal(1, fits, 1e-6);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer(edges, 2, GoOn);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
    }

    // Past a pocket's floor, whatever its shape: 5 deep and flat, 5 falling to 8, 5 and then 10, and round. All by the one rule, and refused either way
    [Theory]
    [InlineData("flat", 5.01, 5)]
    [InlineData("flat", 5.5, 5)]
    [InlineData("flat", 9, 5)]
    [InlineData("falling", 5.5, 5)]
    [InlineData("falling", 7, 5)]
    [InlineData("stepped", 5.01, 5)]
    [InlineData("stepped", 7, 5)]
    [InlineData("round", 5.5, 5)]
    public void Past_a_pockets_floor_nothing_is_built(string floor, double d, double limit)
    {
        Shape slab = Block(-20, -20, 0, 50, 40, 20);
        Shape part = floor switch
        {
            "flat" => slab.Cut(Block(0, 0, 15, 30, 20, 30)).Value.Shape,
            "falling" => slab.Cut(Face.FromWire(Wire.Polygon([new(0, 0, 15), new(30, 0, 12), new(30, 0, 30), new(0, 0, 30)], closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 20, 0)).Value.Shape).Value.Shape,
            "stepped" => slab.Cut(Block(0, 0, 15, 30, 20, 30)).Value.Shape.Cut(Block(15, 0, 10, 30, 20, 30)).Value.Shape,
            _ => slab.Cut(Solid.Cylinder(8, 15, new Frame3D(new Point3D(15, 8, 15), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape,
        };
        Edge edge = floor == "round" ? part.AllEdges().First(static e => e.AllVertices() is [{ Point.Z: > 19.9 }]) : Near(part, 15, 0, 20);
        foreach (ChamferOptions options in new[] { ChamferOptions.Default, GoOn })
        {
            Diagnostic refused = part.Chamfer([edge], d, options).Error!;
            Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
            Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double fits), refused.Message);
            Assert.Equal(limit, fits, 1e-6);
            Assert.True(refused.Message.Contains("against what stands there", StringComparison.Ordinal) && refused.Message.Contains("doesn't help here", StringComparison.Ordinal), refused.Message);
        }
    }

    // A void behind the back of a bar 4 wide, where a chamfer of 6 told to go on would open it: refused, or built with the void left shut. And a hole
    // drilled into the back, which the chamfer runs over as it does over one in the top
    [Theory]
    [InlineData(1, 2.5, 7, 8, 9)]
    [InlineData(0.5, 3.5, 8.5, 10, 10.9)]
    public void A_void_under_a_narrow_face_isnt_opened(double y0, double y1, double z0, double x0, double z1)
    {
        Shape bar = Block(0, 0, 0, 30, 4, 12), hollow = bar.Cut(Block(x0, y0, z0, x0 + 5, y1, z1)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = hollow.Chamfer([Near(hollow, 15, 0, 12)], 6, GoOn);
        Assert.True(made.IsFailure, "built");
        Assert.True(made.Error!.Message.Contains("closed space", StringComparison.Ordinal), made.Error.Message);
        Shape deep = bar.Cut(Block(8, 1, 2, 13, 3, 5)).Value.Shape;
        made = deep.Chamfer([Near(deep, 15, 0, 12)], 6, GoOn);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(960 - 30, made.Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void A_hole_in_the_face_a_chamfer_goes_on_over_is_cut_too()
    {
        Shape bar = Block(0, 0, 0, 30, 4, 12), drilled = bar.Cut(Block(12, 3, 9, 15, 5, 11)).Value.Shape;

        // What is left is behind y = z - 6: of the hole, half of its lower 3 x 1 x 1
        Judged(o => drilled.Chamfer([Near(drilled, 15, 0, 12)], 6, o), 4, 960 - 1.5);
    }

    // A face is judged along the edge, not beyond its ends: with its upright corners cut by 1, 2 or 3 a plate has room for 2
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void Corners_cut_off_at_the_edges_ends_leave_room(double cut)
    {
        Shape part = Prism(12, (cut, 0), (30 - cut, 0), (30, cut), (30, 20), (0, 20), (0, cut));
        Judged(o => part.Chamfer([Near(part, 15, 0, 12)], 2, o), null);
        Judged(o => part.Chamfer([Near(part, 15, 0, 12), Near(part, 30, 10 + (cut / 2), 12)], 2, o), null);
    }

    // The limit is what the face is wide along the edge: at its end where the far corners are cut or rounded, and where a corner's cut leans in over it
    [Fact]
    public void Cuts_that_narrow_the_face_along_the_edge()
    {
        Shape far = Prism(12, (0, 0), (30, 0), (30, 7), (25, 10), (5, 10), (0, 7));
        Judged(o => far.Chamfer([Near(far, 15, 0, 12)], 7, o), null);
        Judged(o => far.Chamfer([Near(far, 15, 0, 12)], 8, o), 7);

        // Cut at 45 degrees, the far corners are the ends' own edges once the ends are taken whole
        Shape even = Prism(12, (0, 0), (30, 0), (30, 7), (27, 10), (3, 10), (0, 7));
        Judged(o => even.Chamfer([Near(even, 15, 0, 12)], 8, o), null, even.IntegrateVolume().Value - Beside(8, static y => 30 - (2 * Math.Max(0, y - 7))), 1e-4);
        Shape leaning = Prism(12, (0, 0), (30, 0), (30, 10), (20, 10), (0, 1));
        Judged(o => leaning.Chamfer([Near(leaning, 15, 0, 12)], 1, o), null);
        Judged(o => leaning.Chamfer([Near(leaning, 15, 0, 12)], 2, o), 1);
    }

    // A tray's wall 4 thick: its opening takes 22 of the 30 of the contact, more than half. With end walls 8 it takes 14, and that's a hole's
    [Fact]
    public void An_opening_is_the_faces_end_where_it_takes_more_than_half_the_contact()
    {
        foreach ((double end, bool room) in new[] { (4.0, false), (7.49, false), (7.5, true), (7.51, true), (8.0, true) })
        {
            Shape tray = Block(0, 0, 0, 30, 20, 12).Cut(Block(end, 4, 4, 30 - end, 16, 13)).Value.Shape;
            Judged(o => tray.Chamfer([Near(tray, 15, 0, 12)], 4, o), null);
            Result<ShapeWithHistory<Shape>> made = tray.Chamfer([Near(tray, 15, 0, 12)], 6, GoOn);
            Assert.Equal(room, tray.Chamfer([Near(tray, 15, 0, 12)], 6).IsSuccess);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.ThroughWall);
            Diagnostic[] past = [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.PastFaceEnd && d.Message.Contains("runs out from", StringComparison.Ordinal))];
            Assert.Equal(room ? 0 : 1, past.Length);
            Assert.True(room || (past[0].TryGetValue(DiagnosticValue.Limit, out double fits) && Math.Abs(fits - 4) < 1e-6));
        }
    }

    // A plate 14 long with a hole centred 8 from the edge. Of radius 3 it never takes more than 6 of the contact; of radius 5 its chord is 7 where
    // (8 - d)^2 = 25 - 3.5^2
    [Fact]
    public void A_hole_has_run_the_face_out_where_its_chord_is_more_than_half_the_contact()
    {
        Shape small = Block(0, 0, 0, 14, 20, 12).Cut(Bore(7, 8, 3)).Value.Shape;
        Judged(o => small.Chamfer([Near(small, 7, 0, 12)], 6, o), null);
        Judged(o => small.Chamfer([Near(small, 7, 0, 12)], 8, o), null);
        Shape wide = Block(0, 0, 0, 14, 20, 12).Cut(Bore(7, 8, 5)).Value.Shape;
        double limit = 8 - Math.Sqrt(25 - (3.5 * 3.5));
        Judged(o => wide.Chamfer([Near(wide, 7, 0, 12)], limit - 0.01, o), null);
        Judged(o => wide.Chamfer([Near(wide, 7, 0, 12)], limit + 0.01, o), limit);
        Judged(o => wide.Chamfer([Near(wide, 7, 0, 12)], 6, o), limit);
    }

    // A hole of radius 3 that breaks out through the end x = 30: over the contact at 5 its side leaves the end at y = 6 - sqrt(9 - e^2), its centre e inside or outside the
    // end. The end below it is taken whole, and the hole's side is the end's own edge if it turns away by 45 degrees there: a centre outside by more than 3 / sqrt(2)
    [Theory]
    [InlineData(32.5, true)]
    [InlineData(31, false)]
    public void A_hole_that_breaks_out_through_the_end(double x, bool room)
    {
        Shape part = Block(0, 0, 0, 30, 20, 12).Cut(Bore(x, 6, 3)).Value.Shape;
        double end = 6 - Math.Sqrt(9 - ((x - 30) * (x - 30)));
        double volume = part.IntegrateVolume().Value - Beside(5, y => y < end ? 30 : x - Math.Sqrt(9 - ((y - 6) * (y - 6))));
        Judged(o => part.Chamfer([Near(part, 15, 0, 12)], 5, o), room ? null : end, volume, 1e-4);
    }

    // Holes in a row are added up: three of radius 3 on 30 take 18 of it through their middles, and two take 12
    [Fact]
    public void Holes_in_a_row_are_added_up()
    {
        Shape two = Block(0, 0, 0, 30, 20, 12).Cut(Bore(6, 6, 3)).Value.Shape.Cut(Bore(24, 6, 3)).Value.Shape;
        Judged(o => two.Chamfer([Near(two, 15, 0, 12)], 6, o), null);
        Shape three = two.Cut(Bore(15, 6, 3)).Value.Shape;
        Judged(o => three.Chamfer([Near(three, 15, 0, 12)], 6, o), 6 - Math.Sqrt(9 - (2.5 * 2.5)));
    }

    // A tube's rim is all taken by its bore; an off-centre bore takes a part of the way round
    [Fact]
    public void Rims()
    {
        static Edge Rim(Shape part) => part.AllEdges().First(static e => e.AllVertices() is [var v] && v.Point.Z > 11 && Math.Abs(Math.Sqrt((v.Point.X * v.Point.X) + (v.Point.Y * v.Point.Y)) - 10) < 1e-6);
        Shape tube = Solid.Cylinder(10, 12).Value.Shape.Cut(Bore(0, 0, 6)).Value.Shape;
        Judged(o => tube.Chamfer([Rim(tube)], 3.9, o), null);
        Judged(o => tube.Chamfer([Rim(tube)], 5, o), 4);
        Shape eccentric = Solid.Cylinder(10, 12).Value.Shape.Cut(Bore(3, 0, 4)).Value.Shape;
        Judged(o => eccentric.Chamfer([Rim(eccentric)], 4, o), null);
    }

    // Two chamfers that face each other on one face: 8 wide at one end and 2 at the other, they meet at the narrow end past about 1
    [Fact]
    public void Chamfers_that_pass_each_other_on_a_face_have_run_it_out()
    {
        Shape part = Tapered(8, 2, 12);
        Edge[] both = [Near(part, 15, 0, 12), Near(part, 15, 5, 12)];
        Judged(o => part.Chamfer(both, 0.9, o), null);

        // The far edge leans by atan(1 / 5): its contact is d / cos of that from it, along the way across at the near end
        double limit = 2 / (1 + Math.Sqrt(1.04));
        Judged(o => part.Chamfer(both, 1.5, o), limit);
        Shape even = Tapered(10, 10, 12);
        Judged(o => even.Chamfer([Near(even, 15, 0, 12), Near(even, 15, 10, 12)], 5, o), null);
    }

    // A tab 2 wide at its top, 4 high, on a bar, its front's whole rim chamfered: the tab's sides close up at the top's contact at d where
    // 2 + d = 2 d sqrt(1.25), at the golden ratio, though nearer the tab's end the sides' contacts would cross at 2 / sqrt(5). Without the top's edge they do
    [Fact]
    public void Chamfers_round_a_tab_have_room_till_its_sides_meet_short_of_its_ends()
    {
        Shape tab = Prism(5, (0, 0), (20, 0), (20, 4), (13, 4), (11, 8), (9, 8), (7, 4), (0, 4));
        Edge[] rim = [.. tab.AllEdges().Where(static e => e.AllVertices().All(static v => v.Point.Z > 4.9))];
        Judged(o => tab.Chamfer(rim, 1.6, o), null, 417.692665);
        Edge[] sides = [Near(tab, 12, 6, 5), Near(tab, 8, 6, 5)];
        Judged(o => tab.Chamfer(sides, 0.89, o), null);
    }
}
