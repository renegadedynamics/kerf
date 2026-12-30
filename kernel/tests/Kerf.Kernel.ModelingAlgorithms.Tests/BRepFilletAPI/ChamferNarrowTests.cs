// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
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

    private static Edge Near(Shape shape, double x, double y, double z, Func<Edge, bool>? which = null) => shape.AllEdges().Where(which ?? (static _ => true)).MinBy(e =>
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
        string said = Judged(o => part.Chamfer([EdgeChamfer.DistanceAngle(edge, 6, Angle.FromDegrees(30), front)], o), 2 / Math.Tan(Math.PI / 6))!.Message;

        // Its distance is what the limit is of; the length the angle makes of it, on the top, is said as that face's own
        Assert.Contains("The chamfer with a length of 6 on", said, StringComparison.Ordinal);
        Assert.Contains("which a length of 3.46410161514 uses up", said, StringComparison.Ordinal);
        Assert.Contains("The angle makes that 3.4641 on the face that runs out, where the most is 2.", said, StringComparison.Ordinal);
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
    // The face runs out, and is said once; the corner is as the convex edge chamfered first and the root over it, not a patch (decision 95102)
    [Fact]
    public void A_corner_of_both_kinds_beside_a_face_that_runs_out_is_built_in_turn()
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
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
        Shape first = part.Chamfer([edges[0]], 2, GoOn).Value.Shape, second = first.Chamfer([Near(first, 0, -16, 0)], 2, GoOn).Value.Shape;
        Assert.Equal(second.IntegrateVolume().Value, made.Value.Shape.IntegrateVolume().Value, 1e-6);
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
    // end. The end below it is taken whole, and there is room for it whichever it is: it takes much less than half of the edge
    [Theory]
    [InlineData(32.5)]
    [InlineData(31)]
    public void A_hole_that_breaks_out_through_the_end(double x)
    {
        Shape part = Block(0, 0, 0, 30, 20, 12).Cut(Bore(x, 6, 3)).Value.Shape;
        double end = 6 - Math.Sqrt(9 - ((x - 30) * (x - 30)));
        double volume = part.IntegrateVolume().Value - Beside(5, y => y < end ? 30 : x - Math.Sqrt(9 - ((y - 6) * (y - 6))));
        Judged(o => part.Chamfer([Near(part, 15, 0, 12)], 5, o), null, volume, 1e-4);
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

    // A plate's rounded corner with a hole or a boss across the corner's centre from it, nowhere near the contact, which is 8.5 about that centre
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void What_lies_across_an_arcs_centre_is_not_beside_it(bool boss)
    {
        static Shape Round(Shape plate, double x, double y) => plate.Fuse(Solid.Cylinder(10, 12, new Frame3D(new Point3D(x, y, 0), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        Shape plate = Round(Round(Round(Round(Block(10, 0, 0, 50, 40, 12).Fuse(Block(0, 10, 0, 60, 30, 12)).Value.Shape, 10, 10), 50, 10), 10, 30), 50, 30);
        Shape part = boss ? plate.Fuse(Solid.Cylinder(3, 20, new Frame3D(new Point3D(14, 14, 0), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape : plate.Cut(Bore(14, 14, 3)).Value.Shape;
        double corner = 10 - (10 / Math.Sqrt(2)), taken = 1.5 * 1.5 / 2 * (120 + (2 * Math.PI * (10 - (1.5 / 3))));
        Judged(o => part.Chamfer([Near(part, corner, corner, 12)], 1.5, o), null, part.IntegrateVolume().Value - taken);
        Assert.True(part.ChamferDistanceBound([Near(part, corner, corner, 12)]).Value is not { } most || most.Value > 7);
    }

    // Arcs of 80 to 300 degrees, the face inside or outside, with a hole, a boss or a notch in the arc's end all the way round. What has run out is worked out from
    // distances to centres alone: the contact is an arc about the same centre, and what of it is on the feature is counted along it
    [Theory]
    [InlineData(80)]
    [InlineData(180)]
    [InlineData(250)]
    [InlineData(300)]
    public void Arcs_with_something_all_the_way_round_them(double degrees)
    {
        const int n = 4000;
        double half = degrees * Math.PI / 360, chord = 10 * Math.Cos(half);
        Shape disc = Solid.Cylinder(10, 12).Value.Shape.Intersect(Block(chord, -20, -1, 20, 20, 13)).Value.Shape;
        int room = 0, narrow = 0;
        var wrong = new List<string>();
        foreach (bool outer in new[] { true, false })
        {
            Shape whole = outer ? disc : Block(-30, -30, 0, 30, 30, 12).Cut(disc).Value.Shape;
            foreach (double away in outer ? new[] { 0, 4, 6.5 } : new[] { 13.0, 15.5, 18 })
            {
                foreach (double radius in new[] { 1.5, 3, 5 })
                {
                    for (int turn = 0; turn < (away == 0 ? 1 : 9); turn++)
                    {
                        double at = turn * 40 * Math.PI / 180, x = away * Math.Cos(at), y = away * Math.Sin(at);
                        if (outer ? away + radius > 9.7 || x + radius < chord + 0.3 : away - radius < 10.3)
                        {
                            continue;
                        }
                        bool notch = outer && x - radius < chord + 0.3;
                        foreach (bool boss in notch ? new[] { false } : new[] { false, true })
                        {
                            Shape part = boss ? whole.Fuse(Solid.Cylinder(radius, 20, new Frame3D(new Point3D(x, y, 0), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape : whole.Cut(Bore(x, y, radius)).Value.Shape;
                            Edge edge = Near(part, 10, 0, 12, static e => new Kerf.Engine.Topology.Adaptors.EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Circle().Radius - 10) < 1e-9);
                            foreach (double d in new[] { 1.5, 4 })
                            {
                                double contact = outer ? 10 - d : 10 + d;
                                double[] off = [.. Enumerable.Range(0, n).Select(k => half * ((2 * (k + 0.5) / n) - 1)).Where(a => !outer || contact * Math.Cos(a) > chord)
                                    .Select(a => Math.Sqrt(Math.Pow((contact * Math.Cos(a)) - x, 2) + Math.Pow((contact * Math.Sin(a)) - y, 2)) - radius)];
                                double share = off.Count(static o => o < 0) / Math.Max(1.0, off.Length);
                                if (off.Length < n / 10 || (notch && share > 0) || Math.Abs(share - 0.5) < 0.02 || Math.Abs(off[0]) < 0.05 || Math.Abs(off[^1]) < 0.05)
                                {
                                    continue; // too near a change, or a notch the contact comes to, which other tests are of
                                }
                                bool runsOut = share > 0.5 || (boss && (off[0] < 0 || off[^1] < 0)); // a hole closed inside the face counts by the half at the arc's ends too
                                (room, narrow) = runsOut ? (room, narrow + 1) : (room + 1, narrow);
                                Face top = part.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)));
                                FilletLimits.Narrow? found = FilletLimits.NarrowFaces(part, [EdgeChamfer.Symmetric(edge, d)], [top], ChamferOptions.Default)?.Narrow;
                                if (found is not null != runsOut || (found is not null && found.Walled != boss))
                                {
                                    wrong.Add($"{(outer ? "outer" : "inner")} {(boss ? "boss" : notch ? "notch" : "hole")} {radius} at {away}, {turn * 40} chamfer {d}: {share:F3} of it off, and {(found is null ? "room" : "none past " + found.Limit)}");
                                }
                            }
                        }
                    }
                }
            }
        }
        Assert.True(wrong.Count == 0, $"{wrong.Count} of {room + narrow}: {string.Join("; ", wrong.Take(8))}");
        Assert.True(room > 40 && narrow > 3, $"{room} with room, {narrow} without");
    }

    // An edge in two pieces, as the front beside it is, over a hole that takes more than half of the one and less than half of both. The top is one face
    [Fact]
    public void An_edge_in_pieces_is_judged_as_one()
    {
        Point3D[] points = [new(0, 0, 0), new(12, 0, 0), new(30, 0, 0), new(30, 20, 0), new(0, 20, 0), new(0, 0, 12), new(12, 0, 12), new(30, 0, 12), new(30, 20, 12), new(0, 20, 12)];
        Plane3D Plane(double x, double y, double z, double nx, double ny, double nz) => new(new Point3D(x, y, z), new Direction3D(nx, ny, nz));
        Shell shell = Shell.FromPolygons(points, [(Plane(0, 0, 0, 0, 0, -1), [0, 4, 3, 2, 1]), (Plane(0, 0, 12, 0, 0, 1), [5, 6, 7, 8, 9]), (Plane(0, 0, 0, 0, -1, 0), [0, 1, 6, 5]), (Plane(0, 0, 0, 0, -1, 0), [1, 2, 7, 6]),
                                                       (Plane(30, 0, 0, 1, 0, 0), [2, 3, 8, 7]), (Plane(0, 20, 0, 0, 1, 0), [3, 4, 9, 8]), (Plane(0, 0, 0, -1, 0, 0), [4, 0, 5, 9])]).Value;
        Shape split = Solid.FromShells([shell]).Value, whole = Block(0, 0, 0, 30, 20, 12);
        Assert.Equal(7200, split.IntegrateVolume().Value, 1e-9);
        var raw = new BooleanOptions { Simplify = false };
        foreach (double radius in new[] { 4.0, 5.9 })
        {
            Shape one = whole.Cut(Bore(6, 7, radius)).Value.Shape, two = split.Cut(Bore(6, 7, radius), raw).Value.Shape;
            Edge[] pieces = [Near(two, 6, 0, 12), Near(two, 21, 0, 12)];
            Assert.False(pieces[0].IsSame(pieces[1]));
            Assert.Equal(2, pieces[0].AllVertices().Length);
            Judged(o => one.Chamfer([Near(one, 15, 0, 12)], 6, o), null);
            foreach (Edge[] asked in new[] { pieces, [pieces[0]], [pieces[1]] })
            {
                Judged(o => two.Chamfer(asked, 6, o), null, one.Chamfer([Near(one, 15, 0, 12)], 6).Value.Shape.IntegrateVolume().Value, 1e-5);
            }
        }

        // And one that has run out is said for both
        Shape wide = split.Cut(Block(2, 5, -1, 28, 9, 13), raw).Value.Shape;
        Judged(o => wide.Chamfer([Near(wide, 6, 0, 12), Near(wide, 21, 0, 12)], 6, o), 5);
    }

    // An acute corner has room as far as its sides go, but where the edge there is in pieces the contact may end before the last of them starts, and what is built then stops
    // short: 451.440 was taken for 462.862, without a word. So it has run out, and up to there it's as the whole edge's
    [Theory]
    [InlineData(20)]
    [InlineData(30)]
    [InlineData(45)]
    public void An_acute_corner_whose_edge_is_in_pieces(double degrees)
    {
        double slope = Math.Tan(degrees * Math.PI / 180);
        Shape whole = Prism(12, (0, 0), (30, 0), (0, 30 * slope));
        foreach (double[] at in new double[][] { [3], [10], [20], [26], [29], [8, 22], [22, 26] })
        {
            Shape part = Prism(12, [(0, 0), .. at.Select(static x => (x, 0.0)), (30, 0), (0, 30 * slope)]);
            double fits = (30 - at[^1]) * slope;
            foreach (double d in new[] { 0.4, 0.98 * fits, 1.02 * fits, 5.9 }.Where(d => d < 0.7 * 30 * slope && d < 11))
            {
                double right = whole.Chamfer([Near(whole, 15, 0, 12)], d).Value.Shape.IntegrateVolume().Value;
                foreach (double beside in new[] { at[0] / 2, (30 + at[^1]) / 2 })
                {
                    if (d <= fits)
                    {
                        Judged(o => part.Chamfer([Near(part, beside, 0, 12)], d, o), null, right, 1e-5);
                        continue;
                    }
                    Diagnostic refused = part.Chamfer([Near(part, beside, 0, 12)], d).Error!;
                    Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
                    Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double said), refused.Message);
                    Assert.Equal(fits, said, 1e-6);

                    // Told to go on, it's the whole edge's, with the warning
                    Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, beside, 0, 12)], d, GoOn);
                    if (made.IsSuccess)
                    {
                        Assert.Equal(right, made.Value.Shape.IntegrateVolume().Value, 1e-5);
                        Diagnostic warning = Assert.Single(made.Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
                        Assert.True(warning.TryGetValue(DiagnosticValue.Limit, out double most));
                        Assert.Equal(fits, most, 1e-6);
                    }
                }
            }
        }
    }

    // An inside arc in pieces, its corner acute: its chamfer is built whole where the contact ends before the last piece starts, so there is room. The foot of a round boss as wide as the
    // bar, at the bar's end or in the middle of it, its seam a little past the bar's side or not. In the middle the bar's top is a face on each side of the boss, which meet only where
    // the boss touches the bar's sides: past 8 (sqrt 2 - 1) = 3.31 more than half of the whole contact is past those sides, as it is at the bar's end
    [Theory]
    [InlineData(40, 100, 1)]
    [InlineData(40, 100, 4.5)]
    [InlineData(40, 95, 4.5)]
    [InlineData(40, 250, 9)]
    [InlineData(80, 0, 4.5)]
    [InlineData(80, 90, 4.5)]
    [InlineData(80, 100, 4.5)]
    [InlineData(80, 250, 9)]
    public void The_foot_of_a_boss_as_wide_as_its_bar_has_room_up_to_the_bars_sides(double length, double seam, double d)
    {
        double turn = seam * Math.PI / 180;
        Shape boss = Solid.Cylinder(8, 20, new Frame3D(new Point3D(40, 8, 0), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape;
        Shape part = Block(0, 0, 0, length, 16, 10).Fuse(boss).Value.Shape;
        Edge[] foot = [.. part.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z - 10) < 1e-9 && Math.Abs(Math.Sqrt(((v.Point.X - 40) * (v.Point.X - 40)) + ((v.Point.Y - 8) * (v.Point.Y - 8))) - 8) < 1e-9))];
        Assert.Equal((length == 80 ? 1 : 0) + (seam is 90 ? 1 : 2), foot.Length);
        Judged(o => part.Chamfer(foot, d, o), null, part.IntegrateVolume().Value + (length / 40 * Beside(d, x => 2 * (8 + x) * Math.Asin(8 / (8 + x)))), 1e-3);
    }

    // On a bar a little wider than its boss the land beside the boss is narrower than the chamfer at both ends of the foot, and has run out: the refusal says how wide, where, and that
    // it can be built past that
    [Theory]
    [InlineData(0.01)]
    [InlineData(1.5)]
    public void The_foot_of_a_boss_a_little_narrower_than_its_bar_says_how_wide_the_land_is(double land)
    {
        double half = 8 + land;
        Shape boss = Solid.Cylinder(8, 20, new Frame3D(new Point3D(40, half, 0), new Direction3D(0, 0, 1))).Value.Shape;
        Shape part = Block(0, 0, 0, 40, 2 * half, 10).Fuse(boss).Value.Shape;
        Edge foot = Near(part, 32, half, 10);
        Judged(o => part.Chamfer([foot], 2, o), land, part.IntegrateVolume().Value + Beside(2, x => 2 * (8 + x) * Math.Asin(Math.Min(1, half / (8 + x)))), 1e-3);
        string said = part.Chamfer([foot], 2).Error!.Message;
        Assert.Contains(string.Create(CultureInfo.InvariantCulture, $"the most that fits is {land:G12}, "), said, StringComparison.Ordinal);
        Assert.Contains(string.Create(CultureInfo.InvariantCulture, $"runs out from (40, {half + 8:G12}, 10) to "), said, StringComparison.Ordinal);
        Assert.Contains("This holds for an inside edge too. ChamferOptions.NarrowFaces = Continue builds it", said, StringComparison.Ordinal);
    }

    // A post at the end of a pocket 30 long and 10 deep, or of a channel, cut flush with the end: its foot, on the floor, is an inside edge, and beside it the floor is narrower than the
    // chamfer, ending at the pocket's side. What stands there stops no chamfer that adds: 0.13.1 built these, and with Continue they go on over it. The first four by the section
    // integrated round the post; the rounded pockets' by the same integral over the drawing, its crossings worked out exactly
    [Theory]
    [InlineData(false, 16, 0, 8, 7, 0, 2, 45.97221, 1.0)]
    [InlineData(false, 16, 0, 8, 7, 0, 4, 173.21468, 1.0)]
    [InlineData(true, 16, 0, 8, 7, 0, 4, 173.21468, 1.0)]
    [InlineData(false, 30, 0, 8, 7, 0, 4, 191.32710, 1.0)]
    [InlineData(false, 30, 4, 7, 7, 0, 2, 41.24765, 1.0622577483)]
    [InlineData(false, 30, 4, 7, 7, 0, 4, 171.36289, 1.0622577483)]
    [InlineData(false, 30, 4, 6, 6, 90, 2, 35.28771, 1.2111025509)]
    [InlineData(false, 30, 4, 6, 6, 90, 4, 148.14384, 1.2111025509)]
    [InlineData(false, 16, 0, 8, 5, 0, 2, 35.60472, null)]
    [InlineData(false, 16, 0, 8, 5, 0, 4, 156.97516, 3.0)]
    public void The_foot_of_a_post_beside_a_pockets_side_goes_on_over_it(bool channel, double width, double corner, double y, double radius, double seam, double d, double taken, double? most)
    {
        Shape room = Block(0, 0, 5, 30, width, 16), past = channel ? Block(-9, 0, 5, 39, width, 16) : room;
        if (corner > 0)
        {
            room = past = room.Fillet([.. room.AllEdges().Where(static e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[^1].Point.Z) > 1)], corner).Value.Shape;
        }
        double turn = seam * Math.PI / 180;
        Shape post = Solid.Cylinder(radius, 10, new Frame3D(new Point3D(0, y, 5), new Direction3D(0, 0, 1), new Direction3D(Math.Cos(turn), Math.Sin(turn), 0))).Value.Shape.Intersect(room).Value.Shape;
        Shape part = Block(channel ? 0 : -8, -8, 0, channel ? 30 : 38, width + 8, 15).Cut(past).Value.Shape.Fuse(post).Value.Shape;
        Edge[] foot = [.. part.AllEdges().Where(e => new EdgeCurveAdaptor(e) is var curve && curve.GetType() == CurveKind.Circle && Math.Abs(curve.Circle().Radius - radius) < 1e-9
            && e.AllVertices().All(static v => Math.Abs(v.Point.Z - 5) < 1e-9))];
        Assert.NotEmpty(foot);
        Judged(o => part.Chamfer(foot, d, o), most, part.IntegrateVolume().Value + taken, 1e-4);
        if (most is not null)
        {
            Assert.Contains("This holds for an inside edge too. ChamferOptions.NarrowFaces = Continue builds it", part.Chamfer(foot, d).Error!.Message, StringComparison.Ordinal);
        }
    }

    // An inside edge that is straight does fail there, so it has run out as an outer one: a wall along a triangle's side, its foot in pieces
    [Theory]
    [InlineData(20)]
    [InlineData(30)]
    [InlineData(45)]
    public void The_foot_of_a_wall_on_an_acute_corner_in_pieces(double degrees)
    {
        double slope = Math.Tan(degrees * Math.PI / 180);
        foreach (double[] at in new double[][] { [10], [20], [26], [8, 22] })
        {
            Shape part = Prism(12, [(0, 0), .. at.Select(static x => (x, 0.0)), (30, 0), (0, 30 * slope)])
                .Fuse(Prism(30, [(0, -5), (30, -5), (30, 0), .. at.Reverse().Select(static x => (x, 0.0)), (0, 0)]), new BooleanOptions { Simplify = false }).Value.Shape;
            Edge[] foot = [.. part.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z - 12) + Math.Abs(v.Point.Y) < 1e-9))];
            Assert.Equal(at.Length + 1, foot.Length);
            double fits = (30 - at[^1]) * slope, volume = part.IntegrateVolume().Value;
            foreach (double d in new[] { 0.98 * fits, 5.9 }.Where(d => d < Math.Min(7, fits)))
            {
                Judged(o => part.Chamfer(foot, d, o), null, volume + Beside(d, y => 30 - (y / slope)), 1e-3);
            }
            if (fits < 5.9)
            {
                Diagnostic refused = part.Chamfer(foot, 5.9).Error!;
                Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
                Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double said), refused.Message);
                Assert.Equal(fits, said, 1e-6);
            }
        }
    }

    // A chamfer by two lengths, or an angle, goes on to the edges its edge runs on to with the same length on the same side, and those are judged as well: a top 8 wide to 2
    // with its front in two pieces, the wide one asked, is as narrow as with the front whole
    [Theory]
    [InlineData(4, 3, 0)]
    [InlineData(3, 4, 0)]
    [InlineData(4, 0, 40)]
    [InlineData(1.5, 4, 0)]
    public void What_a_chamfer_runs_on_to_is_judged_by_its_own_two_lengths(double top, double front, double degrees)
    {
        Shape whole = Tapered(8, 2, 12), part = Prism(12, (0, 0), (10, 0), (30, 0), (30, 2), (0, 8));
        foreach (bool onTop in new[] { true, false })
        {
            EdgeChamfer Of(Shape shape, double x)
            {
                Edge edge = Near(shape, x, 0, 12);
                Face on = shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(static v => v.Point.Z > 11) == onTop);
                return degrees > 0 ? EdgeChamfer.DistanceAngle(edge, top, Angle.FromDegrees(degrees), on) : onTop ? EdgeChamfer.Distances(edge, top, front, on) : EdgeChamfer.Distances(edge, front, top, on);
            }
            Result<ShapeWithHistory<Shape>> right = whole.Chamfer([Of(whole, 15)], GoOn);
            Assert.True(right.IsSuccess, right.Error?.Message);
            Diagnostic? said = right.Diagnostics.SingleOrDefault(static d => d.Code == FilletDiagnostics.PastFaceEnd);
            Assert.Equal(top > 2, said is not null);
            Judged(o => part.Chamfer([Of(part, 5)], o), said is null ? null : said.TryGetValue(DiagnosticValue.Limit, out double most) ? most : -1, right.Value.Shape.IntegrateVolume().Value, 1e-5);
        }
    }

    // Round a corner, onto a side of the top that a slot leaves 3 wide: the length on the top is what counts there. 33 of that side's 35 is over the slot, or 25, more than half; with one 17 long it has room
    [Theory]
    [InlineData(4, 2, 5, 38, 3.0)]
    [InlineData(2, 4, 5, 38, null)]
    [InlineData(4, 2, 10, 35, 3.0)]
    [InlineData(4, 2, 14, 31, null)]
    public void What_a_chamfer_runs_on_to_round_a_corner_is_judged_too(double top, double side, double from, double to, double? limit)
    {
        Shape plate = Block(0, 0, 0, 30, 40, 12);
        Shape rounded = plate.Fillet([Near(plate, 30, 0, 6)], 5).Value.Shape.Cut(Block(20, from, -1, 27, to, 13)).Value.Shape;
        Edge edge = Near(rounded, 12.5, 0, 12);
        Face on = rounded.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(static v => v.Point.Z > 11));

        // The section on the straights, turned round the corner's axis on the arc, and less what of it is over the slot
        double taken = (top * side / 2 * 60) + (Math.PI / 2 * side * ((5 * top / 2) - (top * top / 6))) - ((to - from) * side * Math.Pow(Math.Max(0, top - 3), 2) / (2 * top));
        Judged(o => rounded.Chamfer([EdgeChamfer.Distances(edge, top, side, on)], o), limit, rounded.IntegrateVolume().Value - taken, 1e-5);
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

    // A plate 4 thick, two edges of its top or all four chamfered 5: the sides run out at 4, and it's said however many edges are asked
    [Theory]
    [InlineData(2)]
    [InlineData(4)]
    public void The_most_that_fits_is_said_on_several_edges(int count)
    {
        Shape plate = Block(0, 0, 0, 30, 20, 4);
        Edge[] edges = [.. new[] { Near(plate, 15, 0, 4), Near(plate, 15, 20, 4), Near(plate, 0, 10, 4), Near(plate, 30, 10, 4) }.Take(count)];
        Result<ShapeWithHistory<Shape>> refused = plate.Chamfer(edges, 5);
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Error?.Code);
        Assert.True(refused.Error!.TryGetValue(DiagnosticValue.Limit, out double most), refused.Error.Message);
        Assert.Equal(4, most, 1e-9);
        Assert.True(plate.Chamfer(edges, most).IsSuccess);
    }

    // A rib's foot and a hole's rim 2 apart, level with the rib's end: at more than 1 their contacts cross on the flat, but the foot's chamfer ends at its corner's, before
    // it comes to the rim's, and each is as it is alone (decision 88712). That's not a face that has run out
    [Theory]
    [InlineData(1.01)]
    [InlineData(1.1)]
    public void A_foot_and_a_rim_that_cross_on_the_flat_between_them_have_not_run_it_out(double d)
    {
        Shape plate = Block(0, 0, 0, 40, 30, 10).Fuse(Block(5, 0, 9, 15, 10, 16)).Value.Shape.Cut(Bore(19, 10, 2)).Value.Shape;
        Edge rim = plate.AllEdges().First(static e => e.AllVertices() is [var v] && Math.Abs(v.Point.Z - 10) < 1e-9);
        Edge[] edges = [Near(plate, 15, 5, 10), Near(plate, 10, 10, 10), Near(plate, 15, 10, 13), rim];
        Face on = plate.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(rim)) && f.AllVertices().All(static v => Math.Abs(v.Point.Z - 10) < 1e-9));
        Assert.Null(FilletLimits.NarrowFaces(plate, [.. edges.Select(e => EdgeChamfer.Symmetric(e, d))], [.. edges.Select(_ => on)], ChamferOptions.Default)?.Narrow);
    }

    // Refused, with no size as the most that fits doesn't build here; the warning says it where the chamfer goes on
    private static Shape NoSizeSaid(Func<ChamferOptions, Result<ShapeWithHistory<Shape>>> chamfer, double most)
    {
        Result<ShapeWithHistory<Shape>> asked = chamfer(ChamferOptions.Default), made = chamfer(GoOn);
        Assert.Equal(FilletDiagnostics.TooLarge, asked.Error?.Code);
        Assert.Contains("too narrow for it", asked.Error!.Message, StringComparison.Ordinal);
        Assert.False(asked.Error.TryGetValue(DiagnosticValue.Limit, out _), asked.Error.Message);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd).TryGetValue(DiagnosticValue.Limit, out double said));
        Assert.Equal(most, said, 1e-6);
        return made.Value.Shape;
    }

    // A top in two faces, a seam across it: a hole takes more than half of the one piece's contact and less than half of the whole edge's, and the edge is judged whole
    [Fact]
    public void A_top_that_a_seam_parts_across_the_edge_is_judged_as_one()
    {
        Shape far = Block(40, 0, 0, 60, 30, 12).Cut(Bore(50, 10, 6)).Value.Shape;
        Shape two = Block(0, 0, 0, 40, 30, 12).Fuse(far, new BooleanOptions { Simplify = false }).Value.Shape, one = Block(0, 0, 0, 60, 30, 12).Cut(Bore(50, 10, 6)).Value.Shape;
        double whole = one.Chamfer([Near(one, 30, 0, 12)], 8).Value.Shape.IntegrateVolume().Value;
        foreach (double x in new[] { 20.0, 50 })
        {
            Judged(o => two.Chamfer([Near(two, x, 0, 12)], 8, o), null, whole, 1e-5);
        }

        // And the seam makes no room: a slot that takes most of the whole edge has run both pieces out
        Shape narrow = two.Cut(Block(5, 4, -1, 45, 9, 13), new BooleanOptions { Simplify = false }).Value.Shape;
        Edge[] pieces = [Near(narrow, 20, 0, 12), Near(narrow, 50, 0, 12)];
        Assert.Equal(FilletDiagnostics.TooLarge, narrow.Chamfer(pieces, 6).Error?.Code);
        Face[] tops = [.. pieces.Select(e => narrow.AllFaces().First(f => f.AllEdges().Any(g => g.IsSame(e)) && f.AllVertices().All(static v => v.Point.Z > 11)))];
        FilletLimits.Narrow? found = FilletLimits.NarrowFaces(narrow, [.. pieces.Select(static e => EdgeChamfer.Symmetric(e, 6))], tops, ChamferOptions.Default)?.Narrow;
        Assert.Equal(4, found!.Limit, 1e-9);
    }

    // All of a top's edges but its left end's: the front corner's contact crosses the back's only where the back corner's chamfer has taken the face already
    [Fact]
    public void Contacts_that_cross_in_what_a_third_chamfer_takes_have_room()
    {
        Shape part = Prism(12, (5, 0), (35, 0), (40, 5), (40, 15), (35, 20), (5, 20), (0, 15), (0, 5));
        Edge[] edges = [.. part.AllEdges().Where(static e => e.AllVertices() is var v && v.All(static p => p.Point.Z > 11) && !v.All(static p => p.Point.X < 0.1))];
        Assert.Equal(7, edges.Length);
        Judged(o => part.Chamfer(edges, 9.5, o), null, part.IntegrateVolume().Value - 3869.037, 1e-3);
    }

    // A notch in the end of the top, 1.5 to 3 from the edge and over 22 of its 40, and a pin that a chamfer of 4 reaches: 2 keeps clear of the pin, but the notch has run the top out at 1.5
    [Fact]
    public void A_size_that_keeps_clear_of_a_feature_is_one_the_faces_have_room_for()
    {
        Shape part = Block(0, 0, 0, 40, 30, 20).Cut(Block(18, 1.5, -1, 41, 3, 21)).Value.Shape.Fuse(Solid.Cylinder(1, 5, new Frame3D(new Point3D(9, 3, 20), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, 20, 0, 20)], 4);
        Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error?.Code);
        Assert.True(made.Error!.TryGetValue(DiagnosticValue.Limit, out double most), made.Error.Message);
        Assert.Equal(1.5, most, 1e-9);
        Assert.True(part.Chamfer([Near(part, 20, 0, 20)], most).IsSuccess);
    }

    // What a chamfer takes along y = 0 of a plate this long, its two front corners cut by 5, and with a hole: (d - y) over what there is of the top below d
    private static double TakenByHole(double length, double x, double y, double radius, double d)
    {
        const int n = 200000;
        double taken = 0;
        for (int i = 0; i < n; i++)
        {
            double at = d * (i + 0.5) / n, cut = Math.Max(0, 5 - at), half = Math.Sqrt(Math.Max(0, (radius * radius) - ((at - y) * (at - y))));
            taken += (d - at) * (length - (2 * cut) - Math.Max(0, x + half - Math.Max(cut, x - half))) * d / n;
        }
        return taken;
    }

    private static Shape CutPlate(double length, double x, double y, double radius) =>
        Prism(12, (5, 0), (length - 5, 0), (length, 5), (length, 40), (0, 40), (0, 5)).Cut(Bore(x, y, radius)).Value.Shape;

    // A hole at the edge's end, its rim closed inside the top: the contact comes back onto the top past the end, so the hole counts by the half. The first is off for
    // 6.464 of 50; the second for exactly half, 8 of 16, at 5, and for more past that
    [Theory]
    [InlineData(60, 8, 4, 6, null)]
    [InlineData(26, 9, 5, 5, null)]
    [InlineData(26, 9, 5, 5.2, 5.0)]
    public void A_hole_closed_inside_the_face_counts_by_the_half_at_the_edges_end_too(double length, double x, double radius, double d, double? limit)
    {
        Shape part = CutPlate(length, x, 8, radius);
        Edge front = Near(part, length / 2, 0, 12);
        Judged(o => part.Chamfer([front], d, o), limit, part.IntegrateVolume().Value - TakenByHole(length, x, 8, radius, d), 1e-4);
    }

    // The same hole nearer the end, where it opens through the side: it has run the top out from where its rim meets the end, 5 along, 8 - sqrt(16 - 4) deep
    [Fact]
    public void A_hole_that_opens_through_the_end_runs_the_face_out()
    {
        Shape part = CutPlate(60, 3, 8, 4);
        Shape made = NoSizeSaid(o => part.Chamfer([Near(part, 30, 0, 12)], 6, o), 8 - Math.Sqrt(12));
        Assert.Equal(part.IntegrateVolume().Value - TakenByHole(60, 3, 8, 4, 6), made.IntegrateVolume().Value, 1e-4);
    }

    // A plate with one corner rounded, and a hole by it
    private static Shape RoundedPlate(double length, double width, double corner, double x, double y, double radius)
    {
        Shape plate = Block(0, 0, 0, length, width, 12);
        return plate.Fillet([Near(plate, 0, 0, 6)], corner).Value.Shape.Cut(Bore(x, y, radius)).Value.Shape;
    }

    // What a chamfer takes along its front, the corner's arc and its left side, which are one smooth run: the band's section round the whole of it, less what of it the hole has
    private static double TakenRound(double length, double width, double corner, double x, double y, double radius, double d)
    {
        const int n = 2000;
        double whole = (d * d / 2 * (length + width - (2 * corner))) + (Math.PI / 2 * ((corner * d * d / 2) - (d * d * d / 6))), hole = 0, cell = 2 * radius / n;
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                double u = ((i + 0.5) * cell) - radius, v = ((j + 0.5) * cell) - radius, px = x + u, py = y + v;
                double deep = px < corner && py < corner ? corner - Math.Sqrt(((px - corner) * (px - corner)) + ((py - corner) * (py - corner))) : Math.Min(px, py);
                hole += (u * u) + (v * v) < radius * radius ? Math.Max(0, d - deep) * cell * cell : 0;
            }
        }
        return whole - hole;
    }

    // Edges that go on smoothly one from another are one run, and a hole closed inside the face counts by the half of it: more than half of the arc's contact, and the whole of it
    [Theory]
    [InlineData(8, 7, 4, 5)]
    [InlineData(8, 9, 6, 6)]
    public void A_hole_by_a_rounded_corner_counts_by_the_half_of_the_whole_run(double x, double y, double radius, double d)
    {
        Shape part = RoundedPlate(60, 40, 8, x, y, radius);
        Judged(o => part.Chamfer([Near(part, 34, 0, 12)], d, o), null, part.IntegrateVolume().Value - TakenRound(60, 40, 8, x, y, radius, d), 1e-2);
    }

    // Trays with walls x and y thick, their inside corners rounded by r, the whole of the top's outline chamfered by one length. Just under what the walls take, the
    // chamfer doesn't end within minutes: the refusal does
    [Theory]
    [InlineData(90, 40, 4, 5, 3, 5, 2, 5, 3)]
    [InlineData(90, 40, 4, 5, 3, 5, 2, 4.5, 3)]
    public void A_refusal_doesnt_wait_for_a_build_that_doesnt_end(double length, double width, double height, double corner, double x, double y, double r, double asked, double most)
    {
        Diagnostic refused = RefusedTray(length, width, height, corner, x, y, r, asked);
        Assert.True(refused.TryGetValue(DiagnosticValue.Bound, out double said) || refused.TryGetValue(DiagnosticValue.Limit, out said), refused.Message);
        Assert.Equal(most, said, 1e-6);
    }

    // Where the count of work stops the trial, nobody knows whether the size builds: it's said as no more than a bound, never as the most that fits. These trays go on far past the count
    [Theory]
    [InlineData(90, 50, 4, 8, 1.5, 5, 0, 2, 1.5)]
    [InlineData(55, 35, 10, 8, 5, 2, 2, 5, 2)]
    [InlineData(52, 30, 10.5, 7, 4, 3, 0, 5, 3)]
    public void A_trial_stopped_by_its_work_gives_a_bound_and_not_the_most(double length, double width, double height, double corner, double x, double y, double r, double asked, double bound)
    {
        int work = 0;
        ChamferMeet.TrialWorkForTests.Value = w => Interlocked.Add(ref work, w);
        try
        {
            Diagnostic refused = RefusedTray(length, width, height, corner, x, y, r, asked);
            Assert.True(work > ChamferMeet.MostTrialWork, $"The trial ended by itself, after {work}."); // else this shows nothing
            Assert.True(refused.TryGetValue(DiagnosticValue.Bound, out double said), refused.Message);
            Assert.Equal(bound, said, 1e-6);
            Assert.False(refused.TryGetValue(DiagnosticValue.Limit, out _), refused.Message);
            Assert.Contains("no more than", refused.Message, StringComparison.OrdinalIgnoreCase);
            Assert.DoesNotContain("the most that fits", refused.Message, StringComparison.OrdinalIgnoreCase);
        }
        finally
        {
            ChamferMeet.TrialWorkForTests.Value = null;
        }
    }

    private static Diagnostic RefusedTray(double length, double width, double height, double corner, double x, double y, double r, double asked)
    {
        Shape tray = Upright(Block(0, 0, 0, length, width, height), corner).Cut(Upright(Block(x, y, 1, length - x, width - y, height + 1), r)).Value.Shape;
        Edge[] outline = [.. tray.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - height) < 1e-9 && (Math.Min(v.Point.X, length - v.Point.X) < 1e-9 || Math.Min(v.Point.Y, width - v.Point.Y) < 1e-9)))];
        Assert.Equal(8, outline.Length);
        using Cancellation.Scope limit = Cancellation.Within(TimeSpan.FromSeconds(60));
        Diagnostic refused = tray.Chamfer(outline, asked).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        return refused;
    }

    // Built past a face's end as asked, and through what lies behind it: both are said. Grooves in the side, 1 deep and under it 3 deep; and a hole with a counterbore, 8 being the
    // plate's thickness. Volumes: by integral over the drawing
    [Theory]
    [InlineData("grooves", 5, 2.5, 787.5)]
    [InlineData("grooves", 6, 2.5, 1115.625)]
    [InlineData("counterbore", 10, 8, 3331.788)]
    public void Going_on_past_a_face_through_a_wall_says_both(string which, double length, double most, double taken)
    {
        Shape part = which == "grooves" ? Block(0, 0, 0, 75, 50, 10).Cut(Block(-1, -1, 5.5, 76, 1, 7.5)).Value.Shape.Cut(Block(-1, -1, 2.5, 76, 3, 5.5)).Value.Shape
            : Block(0, 0, 0, 70, 50, 8).Cut(Bore(34.5, 5.5, 1)).Value.Shape.Cut(Solid.Cylinder(1.8, 5, new Frame3D(new Point3D(34.5, 5.5, 6), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, which == "grooves" ? 37.5 : 35, 0, which == "grooves" ? 10 : 8)], length, GoOn);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(taken, part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-3);
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.ThroughWall);
        Assert.True(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd).TryGetValue(DiagnosticValue.Limit, out double said));
        Assert.Equal(most, said, 1e-6);
    }

    // Past the end of the side of a plain block there is no wall to go through
    [Fact]
    public void Going_on_past_a_plain_side_says_no_wall()
    {
        Shape part = Block(0, 0, 0, 30, 20, 4);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, 15, 0, 4)], 6, GoOn);
        Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.ThroughWall);
    }

    // A pocket's own depth, asked exactly, uses its wall up to a line: the message says a little under it, and the size carried is the depth. A boss's height isn't that
    [Fact]
    public void A_pockets_depth_is_said_as_that()
    {
        Shape part = Block(0, 0, 0, 60, 50, 20).Cut(Upright(Block(18, 17, 16, 42, 33, 21), 5)).Value.Shape;
        Diagnostic refused = part.Chamfer([Near(part, 30, 17, 20)], 5).Error!;
        Assert.Contains("is a little under 4 (the pocket's depth)", refused.Message, StringComparison.Ordinal);
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(4, most, 1e-6);
        Shape boss = Block(0, 0, 0, 60, 50, 16).Fuse(Block(18, 17, 16, 42, 33, 20)).Value.Shape;
        Assert.DoesNotContain("pocket", boss.Chamfer([Near(boss, 30, 17, 20)], 5).Error!.Message, StringComparison.Ordinal);
    }

    // A whole circle runs out all the way round, not from a point to the same point
    [Fact]
    public void A_rim_runs_out_all_the_way_round()
    {
        Shape pin = Solid.Cylinder(6, 10).Value.Shape;
        string said = pin.Chamfer([.. pin.AllEdges().Where(static e => e.AllVertices().All(static v => v.Point.Z > 9))], 7).Error!.Message;
        Assert.Contains("runs out all the way round.", said, StringComparison.Ordinal);
        Assert.DoesNotContain("runs out from", said, StringComparison.Ordinal);
    }

    // A plate whose front edge ends at a side that an opening goes through: a hole or a slot, the side square or slanted
    private static Shape OpenedPlate(string which)
    {
        Shape Plate(double height, params Point3D[] corners) => Face.FromWire(Wire.Polygon(corners, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;
        Shape Hole(double x, double y, double radius, double floor) => Solid.Cylinder(radius, 60, new Frame3D(new Point3D(x, y, floor), new Direction3D(0, 0, 1))).Value.Shape;
        return which switch
        {
            "hexagon" => Plate(20, new(0, 0, 0), new(23.333, 0, 0), new(35, 20.207, 0), new(23.333, 40.415, 0), new(0, 40.415, 0), new(-11.667, 20.207, 0)).Cut(Hole(23.5, 4.3, 3.3, -20)).Value.Shape,
            "blind hole" => Block(0, 0, 0, 60, 20, 10).Cut(Hole(60.9, 3.5, 1.5, 8)).Value.Shape,
            "square" => Block(0, 0, 0, 45, 60, 4).Cut(Hole(45.5, 3.25, 2.25, -1)).Value.Shape,
            "square, at the start" => Block(0, 0, 0, 45, 60, 4).Cut(Hole(-0.5, 3.25, 2.25, -1)).Value.Shape,
            "slanted" => Plate(4, new(0, 0, 0), new(80, 0, 0), new(80 - (0.57735 * 60), 60, 0), new(0, 60, 0)).Cut(Hole(77.5, 4, 1.5, -1)).Value.Shape,
            "slot" => Block(0, 0, 0, 60, 35, 10).Cut(Block(57, 2.5, 9, 61, 4.5, 11)).Value.Shape,
            "slot over 71 %" => Block(0, 0, 0, 30, 60, 12).Cut(Block(11.5, 0.5, 9, 31, 7, 13)).Value.Shape,
            "slot over 60 %, square" => Block(0, 0, 0, 30, 60, 12).Cut(Block(12, 1, 9, 31, 7, 13)).Value.Shape,
            _ => throw new ArgumentOutOfRangeException(nameof(which)),
        };
    }

    // An opening through the side at the edge's end is judged as one in the middle: over no more than half of the edge the chamfer is built, one flat along the whole edge, the tip
    // between the opening and the side as well. Volumes: by integral over the drawing
    [Theory]
    [InlineData("hexagon", 1, 11.858958)]
    [InlineData("hexagon", 1.1, 14.368659)]
    [InlineData("hexagon", 2, 47.245577)]
    [InlineData("hexagon", 4, 184.986025)]
    [InlineData("blind hole", 3, 269.944)]
    [InlineData("square", 3, 200.60793)]
    [InlineData("square, at the start", 3, 200.60793)]
    [InlineData("slanted", 3, 357.24716)]
    [InlineData("slot", 3, 269.625)]
    public void An_opening_through_the_side_at_the_edges_end_counts_by_the_half(string which, double length, double taken)
    {
        Shape part = OpenedPlate(which);
        Edge edge = part.AllEdges().Where(static e => e.AllVertices() is [var v, var w] && Math.Abs(v.Point.Y) + Math.Abs(w.Point.Y) < 1e-9).MaxBy(static e => e.AllVertices().Sum(static v => v.Point.Z) + (1e-3 * e.AllVertices().Max(static v => v.Point.X)));
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([edge], length);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
        Assert.Equal(taken, part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-3);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Equal(which == "slot", made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.ThroughWall)); // a round hole's wall isn't said, as in the middle (3178)
    }

    // The same on the land beside a straight inside edge, whose chamfer adds: a step the part's whole length, an opening in the land through the part's end. A hole of radius 1.5, or a
    // slot 8 long and 2 wide, 1 from the riser. What is added: the section, less where the opening is
    [Theory]
    [InlineData(8, 8, false, 2)]
    [InlineData(8, 8, false, 3.5)]
    [InlineData(10, 3, false, 2.5)]
    [InlineData(8, 8, true, 2)]
    [InlineData(10, 3, true, 2.5)]
    public void An_opening_at_the_end_of_an_inside_edge_counts_by_the_half(double land, double riser, bool slot, double length)
    {
        Shape step = Block(0, 0, 0, 60, 30, 6).Fuse(Block(0, land, 0, 60, 30, 6 + riser)).Value.Shape;
        Shape part = step.Cut(slot ? Block(52, land - 3, -1, 61, land - 1, 60) : Bore(60.4, land - 2.75, 1.5)).Value.Shape;
        double Across(double t) => slot ? (t is > 1 and < 3 ? 52 : 60) : Math.Abs(t - 2.75) < 1.5 ? Math.Min(60, 60.4 - Math.Sqrt((1.5 * 1.5) - ((t - 2.75) * (t - 2.75)))) : 60;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, 26, land, 6)], length);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
        Assert.Equal(Beside(length, Across), made.Value.Shape.IntegrateVolume().Value - part.IntegrateVolume().Value, 1e-3);
    }

    // The foot of a half round post of radius 6, flush with the bar's end, and a slot in the land round it, 1 to 3 from the post and open through that end, over this much of the half
    // turn: refused over no more than half of it too, as an opening at an arc's end isn't told from a face that ends there. What the chamfer of 2 adds for each radian is (2 - t)(6 + t) over t from 0 to 2, 40/3, and where the slot is from 0 to 1, 29/3
    [Theory]
    [InlineData(60)]
    [InlineData(120)]
    public void The_foot_of_a_post_whose_land_is_opened_by_a_slot(double turn)
    {
        double at = turn * Math.PI / 180;
        Shape ring = Solid.Cylinder(9, 30, new Frame3D(new Point3D(40, 15, 3), new Direction3D(0, 0, 1))).Value.Shape
            .Cut(Solid.Cylinder(7, 40, new Frame3D(new Point3D(40, 15, -1), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        (double, double) To(double angle) => (40 + (30 * Math.Cos(angle)), 15 + (30 * Math.Sin(angle)));
        Shape wedge = turn > 90 ? Prism(40, (40, 15), To(Math.PI / 2), To(Math.PI), To((Math.PI / 2) + at)) : Prism(40, (40, 15), To(Math.PI / 2), To((Math.PI / 2) + at));
        Shape post = Solid.Cylinder(6, 20, new Frame3D(new Point3D(40, 15, 0), new Direction3D(0, 0, 1))).Value.Shape.Intersect(Block(0, 0, -1, 40, 30, 21)).Value.Shape;
        Shape part = Block(0, 0, 0, 40, 30, 10).Cut(ring.Intersect(wedge).Value.Shape).Value.Shape.Fuse(post).Value.Shape;
        Edge[] foot = [.. part.AllEdges().Where(static e => new EdgeCurveAdaptor(e) is var curve && curve.GetType() == CurveKind.Circle && Math.Abs(curve.Circle().Radius - 6) < 1e-9
            && e.AllVertices().All(static v => Math.Abs(v.Point.Z - 10) < 1e-9))];
        Assert.NotEmpty(foot);
        Judged(o => part.Chamfer(foot, 2, o), 1, part.IntegrateVolume().Value + (at * 29 / 3) + ((Math.PI - at) * 40 / 3), 1e-4);
    }

    // On the land beside a straight inside edge 60 long, 1 to 3 from it: a slot over 40 of it, which is over more than half, and a lug that stands there flush with the end, over 10. A lug
    // is no opening, and has no half. The chamfer of 2 adds 2 a unit of length, and 1.5 beside the slot or the lug
    [Theory]
    [InlineData(true, 20 * 2 + 40 * 1.5)]
    [InlineData(false, 50 * 2 + 10 * 1.5)]
    public void A_slot_over_more_than_half_of_an_inside_edge_and_a_lug_at_its_end_run_its_land_out(bool slot, double added)
    {
        Shape step = Block(0, 0, 0, 60, 30, 6).Fuse(Block(0, 8, 0, 60, 30, 14)).Value.Shape;
        Shape part = slot ? step.Cut(Block(20, 5, -1, 61, 7, 30)).Value.Shape : step.Fuse(Block(50, 5, 0, 60, 7, 11)).Value.Shape;
        Judged(o => part.Chamfer([Near(part, 30, 8, 6)], 2, o), 1, part.IntegrateVolume().Value + added, 1e-4);
    }

    // The contact past a slot at the edge's end: where some of the slot is left it has been opened to the chamfer, which is said; where all of it goes nothing is left to say
    [Theory]
    [InlineData(75, 16, 58, 0.5, 4, 13, 6, 1180, true)]
    [InlineData(60, 12, 50, 1.5, 3, -1, 4, 453.75, true)]
    [InlineData(60, 12, 50, 1.5, 3, 6, 4, 453.75, true)]
    [InlineData(60, 12, 50, 1.5, 3, 10, 4, 455, true)]
    [InlineData(60, 12, 50, 1.5, 3, 10.5, 5, 727.5, false)]
    [InlineData(85, 10, 81.5, 1, 3, 7, 6, 1509, false)]
    [InlineData(60, 10, 57, 2.5, 4.5, 9, 6, 1074, false)]
    public void A_slot_at_the_edges_end_nearer_than_the_contact(double length, double height, double x, double y0, double y1, double floor, double size, double taken, bool said)
    {
        Shape part = Block(0, 0, 0, length, 35, height).Cut(Block(x, y0, floor, length + 1, y1, height + 1)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([part.AllEdges().Single(e => e.AllVertices().All(v => Math.Abs(v.Point.Y) + Math.Abs(v.Point.Z - height) < 1e-9))], size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(taken, part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-5);
        Assert.Equal(said, made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.ThroughWall));
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    // Over more than half it's refused, as in the middle
    [Theory]
    [InlineData("slot over 71 %", 2, 0.5)]
    [InlineData("slot over 60 %, square", 2, 1)]
    public void An_opening_through_the_side_over_more_than_half_is_refused(string which, double length, double most)
    {
        Shape part = OpenedPlate(which);
        Diagnostic refused = part.Chamfer([Near(part, 15, 0, 12)], length).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double said), refused.Message);
        Assert.Equal(most, said, 1e-6);
    }

    // Between a slot in the top and a groove in the front, both open through the end, a bar 3 by 3 is left along the last 20 of the edge. A chamfer that takes it whole would leave
    // nothing of the end's face beside the edge and make the part shorter there: 1307.5, 1027.7 and 1022.3 would be taken. The end square, and leaning out and in by 6 over 30
    [Theory]
    [InlineData(60, 7.5)]
    [InlineData(66, 6.5)]
    [InlineData(54, 6.5)]
    public void A_chamfer_that_would_take_the_whole_of_what_openings_leave_at_the_end_is_refused(double far, double length)
    {
        Shape part = Prism(10, (0, 0), (60, 0), (far, 30), (0, 30)).Cut(Block(40, 3, 3, 70, 9, 11)).Value.Shape.Cut(Block(40, -1, 3, 70, 9, 7)).Value.Shape;
        Diagnostic refused = part.Chamfer([Near(part, 30, 0, 10)], length).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        Assert.Contains("it would take the whole of a face the edge ends at", refused.Message, StringComparison.Ordinal);
    }

    // What of an opening is past the side's own line isn't off the face, as beyond an acute corner there is no contact: a triangle's edge of 20, a hole of radius 5.6 half in the part,
    // its middle on the slanted side. By integral
    [Fact]
    public void What_an_opening_takes_past_the_sides_line_doesnt_count()
    {
        Shape part = Prism(10, (0, 0), (20, 0), (0, 20)).Cut(Bore(14, 6, 5.6)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, 10, 0, 10)], 8);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(371.09861, part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-3);
    }

    // An opening through the end that cuts into a boss's foot further in: the outline goes over the foot on its way back to the side, which the contact doesn't come to, so it's an
    // opening like any other. A round hole, by integral over the drawing; a slot 5 long, 1 to 5 from the edge, by hand: the edge's 40 at half of 2 by 2, less 5 by half of 1 by 1. The
    // boss of radius 3 is 3 from the edge at its nearest, between the slot's corners and the rest of the foot
    [Theory]
    [InlineData("hole", 1.17, 26.7084814)]
    [InlineData("slot", 2, 77.5)]
    [InlineData("slot", 3, 170)]
    public void An_opening_that_cuts_into_a_bosss_foot_past_the_contact_is_one_all_the_same(string which, double length, double taken)
    {
        Shape part = Bitten(which);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([Near(part, 15, 0, 10)], length);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Kerf.Engine.Healing.Checks.Analyzer(made.Value.Shape).IsValid());
        Assert.Equal(taken, part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-3);
        Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
    }

    private static Shape Bitten(string which)
    {
        Shape Rod(double x, double y, double radius, double from, double to) => Solid.Cylinder(radius, to - from, new Frame3D(new Point3D(x, y, from), new Direction3D(0, 0, 1))).Value.Shape;
        Shape plate = Block(0, 0, 0, 40, 30, 10);
        return which == "hole"
            ? plate.Fuse(Rod(37.27828409298243, 4.0917159070175675, 2.421715907017568, 9, 16)).Value.Shape.Cut(Rod(38.91025269555378, 2.2061634328245012, 1.9061634328245014, -1, 10.5)).Value.Shape
            : plate.Fuse(Rod(33, 6, 3, 9, 16)).Value.Shape.Cut(Block(35, 1, -1, 41, 5, 20)).Value.Shape;
    }

    // Where the contact does come to what stands there it's no opening: the boss's foot above, and a lug flush with the end, 10 long and 2 from the edge. Refused with Continue as well
    [Theory]
    [InlineData("boss", 3.5, 1)]
    [InlineData("lug", 3, 2)]
    public void What_the_contact_comes_to_beside_an_edges_end_is_no_opening(string which, double length, double most)
    {
        Shape part = which == "boss" ? Bitten("slot") : Block(0, 0, 0, 40, 30, 10).Fuse(Block(30, 2, 0, 40, 6, 14)).Value.Shape;
        foreach (NarrowFaceChamfer way in which == "boss" ? new[] { NarrowFaceChamfer.Refuse } : [NarrowFaceChamfer.Refuse, NarrowFaceChamfer.Continue])
        {
            Diagnostic refused = part.Chamfer([Near(part, 15, 0, 10)], length, new ChamferOptions { NarrowFaces = way }).Error!;
            Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
            Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double said), refused.Message);
            Assert.Equal(most, said, 1e-6);
        }
    }

    // Two slots with a tab between them that stands out past the side: the outline comes back onto the side's line, but not by going into the face all the way, so it's no opening
    [Fact]
    public void Slots_with_a_tab_between_them_that_stands_out_are_no_opening()
    {
        Shape part = Block(0, 0, 0, 40, 30, 10).Fuse(Block(39, 3, 0, 44, 6, 10)).Value.Shape.Cut(Block(34, 6, -1, 50, 8, 11)).Value.Shape.Cut(Block(34, 1, -1, 50, 2.5, 11)).Value.Shape;
        Diagnostic refused = part.Chamfer([Near(part, 20, 0, 10)], 7).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double said), refused.Message);
        Assert.Equal(6, said, 1e-6);
    }

    // What openings at both ends take, and a hole between them, is added up and held to half together. A plate 60 long with slots 2 wide and 4 deep, 3 behind the edge, chamfered 4
    [Theory]
    [InlineData(15, 0, 15, true)]
    [InlineData(16, 0, 15, false)]
    [InlineData(10, 8, 10, true)]
    [InlineData(10, 12, 10, false)]
    public void Openings_at_both_ends_and_a_hole_between_are_held_to_half_together(double left, double middle, double right, bool fits)
    {
        Shape part = Block(0, 0, 0, 60, 30, 12).Cut(Block(60 - right, 3, 8, 61, 5, 13)).Value.Shape.Cut(Block(-1, 3, 8, left, 5, 13)).Value.Shape;
        part = middle > 0 ? part.Cut(Block(25, 3, 8, 25 + middle, 5, 13)).Value.Shape : part;
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([FrontTop(part)], 4);
        if (!fits)
        {
            Assert.Equal(FilletDiagnostics.TooLarge, made.Error?.Code);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(480 - ((left + middle + right) / 2), part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-5);
    }

    // Openings in both faces beside the edge, at the same end: each face is held to its own half; and where the two leave a bar along the edge, 3 by 3, the chamfer mustn't take it whole
    [Theory]
    [InlineData("apart", 4, 460)]
    [InlineData("front over half", 4, 0)]
    [InlineData("a bar", 4, 460)]
    [InlineData("a bar", 6.5, 0)]
    public void Openings_in_both_faces_leave_something_of_the_edges_end(string which, double length, double taken)
    {
        Shape plate = Block(0, 0, 0, 60, 30, 12);
        Shape part = which switch
        {
            "apart" => plate.Cut(Block(40, 3, 8, 61, 5, 13)).Value.Shape.Cut(Block(40, -1, 7, 61, 2, 9)).Value.Shape,
            "front over half" => plate.Cut(Block(40, 3, 8, 61, 5, 13)).Value.Shape.Cut(Block(29, -1, 7, 61, 2, 9)).Value.Shape,
            _ => plate.Cut(Block(40, 3, 3, 61, 9, 13)).Value.Shape.Cut(Block(40, -1, 3, 61, 9, 9)).Value.Shape,
        };
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([FrontTop(part)], length);
        if (taken == 0)
        {
            Assert.Equal(FilletDiagnostics.TooLarge, made.Error?.Code);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(taken, part.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-5);
    }

    private static Edge FrontTop(Shape part) => part.AllEdges().Single(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Y) + Math.Abs(v.Point.Z - 12) < 1e-9));

    // A face that ends beside the edge has no opening, though its outline turns in there: it doesn't come back onto the side's line. A plate with a foot, and one with its corner gone
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_side_that_doesnt_come_back_is_the_faces_end(bool slanted)
    {
        Shape part = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(40, 0, 0), new(40, 2, 0), new(slanted ? 34 : 36, 2, 0), new(slanted ? 30 : 36, 30, 0), new(0, 30, 0)], closed: true).Value, planarOnly: true)
                         .Value.Extrude(new Vector3D(0, 0, 12)).Value.Shape;
        Diagnostic refused = part.Chamfer([Near(part, 20, 0, 12)], 3).Error!;
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
        Assert.True(refused.TryGetValue(DiagnosticValue.Limit, out double said), refused.Message);
        Assert.Equal(2, said, 1e-6);
    }

    // A hole beside the edge's end that opens through the next side, which steps back beyond it, so the top has run out there: a hair under the most that fits, 1.0042, the chamfer isn't
    // valid, so no size is said, but where the top runs out, over what, and that it can be built on past that. Volume by integral, as "hexagon" above
    [Fact]
    public void Where_no_size_is_known_a_refusal_says_where_the_face_runs_out_and_over_what()
    {
        Shape part = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(23.333, 0, 0), new(25.8157, 4.3, 0), new(25.3157, 4.3, 0), new(34.5, 20.207, 0), new(23.333, 40.415, 0), new(0, 40.415, 0), new(-11.667, 20.207, 0)], closed: true).Value,
                                   planarOnly: true).Value.Extrude(new Vector3D(0, 0, 20)).Value.Shape.Cut(Bore(23.5, 4.3, 3.3)).Value.Shape;
        Edge edge = Near(part, 23.333 / 2, 0, 20);
        Result<ShapeWithHistory<Shape>> made = part.Chamfer([edge], 2);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error?.Code);
        Assert.False(made.Error!.TryGetValue(DiagnosticValue.Limit, out double _));
        Assert.False(made.Error.TryGetValue(DiagnosticValue.Bound, out double _));
        Assert.Contains("the flat face facing (0, 0, 1) runs out from (21.1336, 0, 20) to (23.333, 0, 20)", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains("There the chamfer leaves that face over the edge at (", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains("beside the round face of radius 3.3. Try a smaller length. ChamferOptions.", made.Error.Message, StringComparison.Ordinal);
        Assert.Contains("ChamferOptions.NarrowFaces = Continue builds it", made.Error.Message, StringComparison.Ordinal);
        Result<ShapeWithHistory<Shape>> on = part.Chamfer([edge], 2, GoOn);
        Assert.True(on.IsSuccess, on.Error?.Message);
        Assert.Equal(47.245577, part.IntegrateVolume().Value - on.Value.Shape.IntegrateVolume().Value, 1e-5);
    }

    // A shaft with a slot for a key, its rim chamfered past its radius: at a hair under 5.5 the chamfer fails, after a time
    [Fact]
    public void A_refusal_doesnt_wait_for_a_long_failure()
    {
        Shape Rod(double radius, double height) => Solid.Cylinder(radius, height, new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value.Shape;
        Shape shaft = Rod(17, 7).Fuse(Rod(5.5, 15)).Value.Shape.Cut(Block(4, -2, 7.5, 30, 2, 12.5)).Value.Shape;
        Edge rim = shaft.AllEdges().Single(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z - 15) < 1e-9));
        int work = 0;
        ChamferMeet.TrialWorkForTests.Value = w => Interlocked.Add(ref work, w);
        try
        {
            Diagnostic refused = shaft.Chamfer([rim], 6).Error!;
            Assert.Equal(FilletDiagnostics.TooLarge, refused.Code);
            Assert.False(refused.TryGetValue(DiagnosticValue.Limit, out _), refused.Message);
            Assert.Contains("runs out all the way round", refused.Message, StringComparison.Ordinal);
            Assert.InRange(work, 0, ChamferMeet.MostTrialWork + 100_000);
        }
        finally
        {
            ChamferMeet.TrialWorkForTests.Value = null;
        }
    }

    // What a trial's constructions take is counted, not timed: the same however many threads, and again; and well within what it may take, so that the size is told
    [Fact]
    public void The_work_of_a_trial_is_the_same_on_any_number_of_threads()
    {
        Shape part = CutPlate(26, 9, 8, 5);
        long[] totals = [.. new[] { 1, 1, 4, 16 }.Select(threads =>
        {
            long work = 0;
            using IDisposable degree = OsdParallel.MaxDegreeOfParallelismScope(threads);
            ChamferMeet.TrialWorkForTests.Value = w => Interlocked.Add(ref work, w);
            try
            {
                Assert.True(part.Chamfer([Near(part, 13, 0, 12)], 5.2).Error!.TryGetValue(DiagnosticValue.Limit, out double most));
                Assert.Equal(5, most, 1e-6);
            }
            finally
            {
                ChamferMeet.TrialWorkForTests.Value = null;
            }
            return work;
        })];
        Assert.Single(totals.Distinct());
        Assert.InRange(totals[0], 1000, ChamferMeet.MostTrialWork * 3 / 4);
    }

    // A caller's cancel in a trial comes out as one, a time limit as that, and a trial that has used up its work as neither
    [Fact]
    public void A_cancel_in_a_trial_is_told_from_its_limit()
    {
        Shape part = CutPlate(26, 9, 8, 5);
        Edge edge = Near(part, 13, 0, 12);
        using var stop = new CancellationTokenSource();
        long work = 0;
        ChamferMeet.TrialWorkForTests.Value = w =>
        {
            if (Interlocked.Add(ref work, w) > 500)
            {
                stop.Cancel();
            }
        };
        try
        {
            OperationCanceledException thrown = Assert.ThrowsAny<OperationCanceledException>(() => part.Chamfer([edge], 5.2, cancellationToken: stop.Token));
            Assert.IsNotType<TimeLimitExceededException>(thrown);
            using (Cancellation.Use(stop.Token))
            {
                Assert.ThrowsAny<OperationCanceledException>(() => part.Chamfer([edge], 5.2));
            }

            // A trial given more work than it has, as by a part that needs it
            var trial = new ChamferMeet.Trial();
            using var budget = new ChamferMeet.Budget(10);
            ChamferMeet.TrialWorkForTests.Value = null;
            trial.Took((int)ChamferMeet.MostTrialWork, budget);
            Assert.False(budget.Spent);
            trial.Took(1, budget);
            Assert.True(budget.Spent);
        }
        finally
        {
            ChamferMeet.TrialWorkForTests.Value = null;
        }
    }

    // A caller's time limit that runs out in a trial stops the call as that: not a size, nor a bound
    [Fact]
    public void A_time_limit_that_runs_out_in_a_trial_is_said_as_that()
    {
        Shape part = CutPlate(26, 9, 8, 5);
        Edge edge = Near(part, 13, 0, 12);
        var clock = new LateClock();
        long work = 0;
        ChamferMeet.TrialWorkForTests.Value = w => clock.Past |= Interlocked.Add(ref work, w) > 500;
        try
        {
            using Cancellation.Scope limit = Cancellation.WithinOn(TimeSpan.FromHours(1), clock);
            Assert.Throws<TimeLimitExceededException>(() => part.Chamfer([edge], 5.2));
            Assert.InRange(work, 501, 5000);
        }
        finally
        {
            ChamferMeet.TrialWorkForTests.Value = null;
        }
    }

    // A clock that stands still until its time is said to be past
    private sealed class LateClock : TimeProvider
    {
        public volatile bool Past;

        public override long TimestampFrequency => TimeSpan.TicksPerSecond;

        public override long GetTimestamp() => Past ? TimeSpan.FromHours(2).Ticks : 0;
    }

    // Outside a trial nothing is counted
    [Fact]
    public void A_chamfer_that_fits_isnt_counted()
    {
        Shape part = CutPlate(26, 9, 8, 5);
        long work = 0;
        ChamferMeet.TrialWorkForTests.Value = w => Interlocked.Add(ref work, w);
        try
        {
            Assert.True(part.Chamfer([Near(part, 13, 0, 12)], 4.9).IsSuccess);
            Assert.Equal(0, work);
        }
        finally
        {
            ChamferMeet.TrialWorkForTests.Value = null;
        }
    }

    // A block, its upright edges rounded
    private static Shape Upright(Shape block, double radius) => radius == 0 ? block
        : block.Fillet([.. block.AllEdges().Where(static e => e.AllVertices() is [var v, var w] && Math.Abs(v.Point.Z - w.Point.Z) > 1)], radius).Value.Shape;

    // A tray 90 x 50 x 4, its floor 1 thick, its outer upright edges rounded, and the top's outer edges with 4 on the top and 1 down
    private static (Shape Tray, EdgeChamfer[] Outline) Tray(double corner, Shape hole, double length = 4)
    {
        Shape tray = Upright(Block(0, 0, 0, 90, 50, 4), corner).Cut(hole).Value.Shape;
        Face top = tray.AllFaces().Single(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z - 4) < 1e-9));
        return (tray, [.. top.AllEdges().Where(static e => e.AllVertices().All(static v => v.Point.X is < 1e-9 or > 90 - 1e-9 || v.Point.Y is < 1e-9 or > 50 - 1e-9)).Select(e => EdgeChamfer.Distances(e, length, 1, top))]);
    }

    // A straight edge is judged by the half of its own contact, in a smooth run too: rounding a tray's outer corners doesn't let its thin walls be chamfered away. Walls of 3 at both
    // ends, or at the one, and 5 along the sides, the inside corners sharp or rounded. Taken: by integral over the drawing, within the corners' squares by Simpson's rule
    [Theory]
    [InlineData(8, 87, 0, 504.4436)]
    [InlineData(8, 87, 2, 505.5090)]
    [InlineData(8, 87, 5, null)]
    [InlineData(8, 87, 7, null)]
    [InlineData(0, 87, 0, null)]
    [InlineData(8, 85, 0, null)]
    [InlineData(0, 85, 0, null)]
    public void A_trays_thin_wall_is_refused_whatever_its_corners(double corner, double end, double inside, double? taken)
    {
        Shape hollow = Upright(Block(3, 5, 1, end, 45, 6), inside);
        (Shape tray, EdgeChamfer[] outline) = Tray(corner, hollow);
        Result<ShapeWithHistory<Shape>> refused = tray.Chamfer(outline), made = tray.Chamfer(outline, GoOn);
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Error?.Code);
        Assert.True(refused.Error!.TryGetValue(DiagnosticValue.Limit, out double most), refused.Error.Message);
        Assert.Equal(3, most, 1e-6);
        (Shape same, EdgeChamfer[] less) = Tray(corner, hollow, 2.9999);
        Assert.True(same.Chamfer(less).IsSuccess);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastFaceEnd);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.ThroughWall);
        if (taken is { } volume)
        {
            Assert.Equal(volume, tray.IntegrateVolume().Value - made.Value.Shape.IntegrateVolume().Value, 1e-3);
        }
    }

    // A slot 3 behind the long edge, over a share of its straight 74 between the rounded corners, in the middle or at an end: the half itself is not more than half
    [Theory]
    [InlineData(0.45, false)]
    [InlineData(0.5, false)]
    [InlineData(0.55, true)]
    [InlineData(0.9, true)]
    public void A_slot_beside_a_straight_edge_counts_by_the_half_of_that_edge(double share, bool runsOut)
    {
        foreach (double from in new[] { 45 - (37 * share), 8.5 })
        {
            (Shape plate, EdgeChamfer[] outline) = Tray(8, Block(from, 3, 1, from + (74 * share), 9, 6));
            Result<ShapeWithHistory<Shape>> made = plate.Chamfer(outline);
            Assert.Equal(runsOut, made.IsFailure);
            if (runsOut)
            {
                Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
                Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double most), made.Error.Message);
                Assert.Equal(3, most, 1e-6);
            }
        }
    }

    // And with more than half of the run it has run the face out. The most: the two straights' chords and the arc's contact, u about the corner's centre, are half of the run's
    [Fact]
    public void A_hole_with_more_than_half_of_a_smooth_run_runs_the_face_out()
    {
        double low = 5, high = 6;
        for (int k = 0; k < 60; k++)
        {
            double u = (low + high) / 2;
            (low, high) = (2 * Math.Sqrt(36 - (u * u))) + (Math.PI / 4 * u) > 8 ? (u, high) : (low, u);
        }
        Shape part = RoundedPlate(16, 16, 8, 8, 8, 6);
        Edge front = Near(part, 12, 0, 12);
        Face top = part.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(front)) && f.AllVertices().All(static v => v.Point.Z > 11));
        Assert.Equal(8 - low, FilletLimits.NarrowFaces(part, [EdgeChamfer.Symmetric(front, 4)], [top], ChamferOptions.Default)?.Narrow?.Limit ?? 0, 1e-6);
        Assert.Equal(FilletDiagnostics.TooLarge, part.Chamfer([front], 4).Error?.Code);
    }

    // The face's own outline is judged edge by edge: a top that tapers has run out on its straight edge, however long the rounded corner's run is
    [Fact]
    public void A_top_that_tapers_beside_a_rounded_corner_has_run_out()
    {
        Shape wedge = Prism(12, (0, 0), (40, 0), (40, 2), (0, 12));
        Shape part = wedge.Fillet([Near(wedge, 0, 0, 6)], 5).Value.Shape;
        Result<ShapeWithHistory<Shape>> refused = part.Chamfer([Near(part, 22.5, 0, 12)], 4);
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Error?.Code);
        Assert.Contains("runs out from", refused.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(2, refused.Error.TryGetValue(DiagnosticValue.Limit, out double most) ? most : 2, 1e-6);
    }

    // The most that fits is said where a hair under it builds, though it doesn't itself: at the pocket's 3, its depth, the chamfer went on for minutes; at the plates' 5 and the disc's
    // 4 / tan 60 it fails. The pads' side takes 6, but the arcs of 3 at their corners don't.
    [Theory]
    [InlineData("pocket", 3)]
    [InlineData("holes", 5)]
    [InlineData("two lengths", 5)]
    [InlineData("two lengths all round", 5)]
    [InlineData("rib", 2)]
    [InlineData("rib by an angle", 2)]
    [InlineData("six sides by an angle", 5.1106)]
    [InlineData("disc", 2.309401076758503)]
    [InlineData("pad", 3)]
    public void The_most_that_fits_is_said_where_it_builds_only_just_under(string which, double most)
    {
        Shape Rounded(double length, double width, double height, double radius)
        {
            Shape plate = Block(0, 0, 0, length, width, height);
            return plate.Fillet([.. plate.AllEdges().Where(static e => e.AllVertices() is [var v, var w] && Math.Abs(v.Point.Z - w.Point.Z) > 1)], radius).Value.Shape;
        }
        Face Top(Shape shape, Edge edge) => shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - edge.AllVertices()[0].Point.Z) < 1e-6));
        Shape Rod(double x, double y, double z, double radius, double height) => Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), new Direction3D(0, 0, 1))).Value.Shape;
        Shape part;
        Func<double, EdgeChamfer[]> chamfers;
        double asked;
        switch (which)
        {
            case "pocket":
                part = Block(0, 0, 0, 40, 25, 20).Cut(Block(16, 9.5, 17, 27, 21.5, 21)).Value.Shape.Cut(Rod(16, 15.5, 17, 6, 4)).Value.Shape.Cut(Rod(27, 15.5, 17, 6, 4)).Value.Shape;
                (chamfers, asked) = (d => [EdgeChamfer.Symmetric(Near(part, 21.5, 9.5, 20), d)], 6);
                break;
            case "holes":
                part = Block(0, 0, 0, 90, 60, 5);
                foreach ((double x, double y) in new[] { (3.25, 3.25), (86.75, 3.25), (86.75, 56.75), (3.25, 56.75) })
                {
                    part = part.Cut(Rod(x, y, -1, 2.25, 9)).Value.Shape;
                }
                (chamfers, asked) = (d => [EdgeChamfer.Symmetric(Near(part, 45, 0, 5), d), EdgeChamfer.Symmetric(Near(part, 90, 30, 5), d)], 8);
                break;
            case "two lengths":
                part = Rounded(60, 40, 5, 6);
                (chamfers, asked) = (d => [EdgeChamfer.Distances(Near(part, 30, 0, 5), 3, d, Top(part, Near(part, 30, 0, 5)))], 6);
                break;
            case "two lengths all round": // four edges of the same two lengths: all are tried under the most, not the first alone
                part = Block(0, 0, 0, 60, 40, 5);
                (chamfers, asked) = (d => [.. new[] { Near(part, 30, 0, 5), Near(part, 60, 20, 5), Near(part, 30, 40, 5), Near(part, 0, 20, 5) }.Select(e => EdgeChamfer.Distances(e, 3, d, Top(part, e)))], 6);
                break;
            case "rib": // 4 wide, both edges chamfered: 2 each, not 3 on the one and 1 on the other
                part = Block(0, 0, 0, 60, 40, 12).Fuse(Block(0, 18, 12, 60, 22, 20)).Value.Shape;
                (chamfers, asked) = (d => [.. new[] { Near(part, 30, 18, 20), Near(part, 30, 22, 20) }.Select(e => EdgeChamfer.Distances(e, d, 1, Top(part, e)))], 3);
                break;
            case "rib by an angle":
                part = Block(0, 0, 0, 60, 40, 12).Fuse(Block(0, 18, 12, 60, 22, 20)).Value.Shape;
                (chamfers, asked) = (d => [.. new[] { Near(part, 30, 18, 20), Near(part, 30, 22, 20) }.Select(e => EdgeChamfer.DistanceAngle(e, d, Angle.FromDegrees(20), Top(part, e)))], 3);
                break;
            case "six sides by an angle": // the first edge alone has room for 6.0236, the three together for less
                part = Prism(8, (8.7, 2.5), (3.2, 4.7), (-8.6, 2.6), (-9.1, -2), (0.6, -5), (8.9, -2.3)).Cut(Bore(0.6, 0.1, 1.5)).Value.Shape;
                (chamfers, asked) = (d => [.. new[] { Near(part, 5.95, 3.6, 8), Near(part, -2.7, 3.65, 8), Near(part, -8.85, 0.3, 8) }.Select(e => EdgeChamfer.DistanceAngle(e, d, Angle.FromDegrees(40), Top(part, e)))], 8);
                break;
            case "disc":
                part = Rod(0, 0, 0, 18, 4);
                Edge rim = part.AllEdges().First(static e => e.AllVertices().All(static v => v.Point.Z > 3.9));
                (chamfers, asked) = (d => [EdgeChamfer.DistanceAngle(rim, d, Angle.FromDegrees(60), Top(part, rim))], 8);
                break;
            default:
                part = Rounded(40, 30, 6, 3);
                (chamfers, asked) = (d => [EdgeChamfer.Symmetric(Near(part, 20, 0, 6), d)], 7);
                break;
        }
        using Cancellation.Scope limit = Cancellation.Within(TimeSpan.FromSeconds(60)); // it hung
        Result<ShapeWithHistory<Shape>> refused = part.Chamfer(chamfers(asked));
        Assert.Equal(FilletDiagnostics.TooLarge, refused.Error?.Code);
        Assert.Single(refused.Diagnostics); // nothing said of the trial's own build
        Assert.True(refused.Error!.TryGetValue(DiagnosticValue.Limit, out double said), refused.Error.Message);
        Assert.Equal(most, said, which == "six sides by an angle" ? 5e-5 : 1e-6);
        Assert.True(part.Chamfer(chamfers(said * (1 - 1e-5))).IsSuccess);
    }

    // Two bores of radius 50 with a web of 6 between them: their rims' contacts meet at 3, at one place of each
    [Theory]
    [InlineData(50, 6)]
    [InlineData(100, 1)]
    public void Facing_arcs_meet_where_they_come_closest(double radius, double web)
    {
        double apart = (2 * radius) + web;
        Shape part = Block(-radius - 20, -radius - 20, 0, apart + radius + 20, radius + 20, 12).Cut(Solid.Cylinder(radius, 60, new Frame3D(new Point3D(0, 0, -20), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape
            .Cut(Solid.Cylinder(radius, 60, new Frame3D(new Point3D(apart, 0, -20), new Direction3D(0, 0, 1))).Value.Shape).Value.Shape;
        Edge[] rims = [.. part.AllEdges().Where(static e => e.AllVertices() is [var v] && v.Point.Z > 11)];
        Assert.Equal(2, rims.Length);
        Judged(o => part.Chamfer(rims, 0.499 * web, o), null);
        foreach (double d in new[] { 0.501, 0.6 })
        {
            Result<ShapeWithHistory<Shape>> refused = part.Chamfer(rims, d * web);
            Assert.Equal(FilletDiagnostics.TooLarge, refused.Error?.Code);
            Assert.True(refused.Error!.TryGetValue(DiagnosticValue.Limit, out double most), refused.Error.Message);
            Assert.Equal(web / 2, most, 1e-6);
        }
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
